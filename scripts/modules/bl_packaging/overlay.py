# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""UID-backed viewport overlays. No role or display geometry is written into a sketch."""

from copy import deepcopy

import bpy

from . import compensation, folding, softbag, structures, templates, thickness, visualization

HANDLES = []
GENERATION = 0
TRACKING = set()
MOUSE = {}
DRAW_ERRORS = []
_ACTIVE = False
_EDITING = False


def payloads(context):
    from . import blender as adapter, preview
    if not getattr(context.space_data, 'overlay', None) or not context.space_data.overlay.show_overlays:
        return []
    result = []
    visible = set(context.visible_objects)
    for root in context.scene.objects:
        if adapter.DOCUMENT_KEY not in root or not root.get(preview.ENABLED, False):
            continue
        try:
            document = preview.valid_document(root)
            objects = adapter.owners(root, document)
            # Read actual current line coordinates by UID; the document remains unchanged.
            live = deepcopy(document)
            snapshots = {role: adapter._snapshot(obj) for role, obj in objects.items()}
            for boundary in live.boundaries.values():
                a, b, _flag = snapshots[boundary.owner_role][boundary.entity_uids[0]]
                if not adapter.near(a, boundary.start_mm):
                    a, b = b, a
                boundary.start_mm, boundary.end_mm = a, b
            business = visualization.build(live)
            for owner, obj in objects.items():
                if obj not in visible:
                    continue
                result.append({'object': obj, 'root': root, 'preview': False,
                               'business': {key: [item for item in values if item['owner'] == owner]
                                            for key, values in business.items()}})
            shown = preview.find(root)
            if (shown is not None and shown in visible and softbag.is_film(document) and
                    not root.get(preview.ERROR)):
                from . import pouch, tube
                film_mapper = tube.mapper(live) if tube.selected(live) else (
                    softbag.mapper(live) if softbag.selected(live) else pouch.mapper(live))
                result.append({'object': shown, 'root': root, 'preview': True,
                               'native_film_surface': softbag.selected(live) or tube.selected(live),
                               'business': visualization.build(live, mapper=film_mapper)})
            if (shown is not None and shown in visible and (document.template_id in templates.CARTON_TEMPLATES or structures.selected(document)) and
                    not root.get(preview.ERROR)):
                t = float(shown['packaging_fold_t_displayed'])
                if structures.selected(live) or compensation.selected(live):
                    from . import finite_crease
                    mapped = visualization.build(live, mapper=finite_crease.mapper(live, t))
                else:
                    thick = shown.get('packaging_preview_kind') == 'RIGID_THICKNESS_FOLD'
                    transform = thickness.transforms if thick else folding.transforms
                    mapped = visualization.build(live, transform(live, t))
                result.append({'object': shown, 'root': root, 'preview': True, 'business': mapped})
        except (ValueError, KeyError, RuntimeError, ReferenceError):
            continue
    return result


def _world(obj, points, lift=0.):
    from mathutils import Vector
    # Camera-facing display bias also works for vertical folded faces. It never changes mesh data.
    bias = Vector((0., 0., 0.))
    if lift and bpy.context.region_data:
        scale = obj.matrix_world.to_scale().length/(3.**.5)
        bias = bpy.context.region_data.view_rotation @ Vector((0., 0., lift*scale))
    return [obj.matrix_world @ Vector(p)+bias for p in points]


def draw_view():
    import gpu
    from gpu_extras.batch import batch_for_shader
    context = bpy.context
    if not context.region_data:
        return
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    line_shader = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
    editing = bpy.ops.curve.sketch_constrain.poll()

    def lines(obj, points, color, dash=False, lift=.035):
        parts = [segment for a, b in zip(points, points[1:])
                 for segment in (visualization.dashed(a, b) if dash else [(a, b)])]
        vertices = [p for segment in parts for p in _world(obj, segment, lift)]
        if vertices:
            line_shader.bind()
            line_shader.uniform_float('viewportSize', gpu.state.viewport_get()[2:])
            # A wider semantic stroke remains visible on both sides of native selection strokes.
            line_shader.uniform_float('lineWidth', 4. if editing and obj.type == 'CURVE' else 2.)
            line_shader.uniform_float('color', color)
            batch_for_shader(line_shader, 'LINES', {'pos': vertices}).draw(line_shader)

    def fill(obj, points, color, lift=.015):
        vertices = _world(obj, points, lift)
        indices = [(0, i, i+1) for i in range(1, len(vertices)-1)]
        shader.bind()
        shader.uniform_float('color', color)
        batch_for_shader(shader, 'TRIS', {'pos': vertices}, indices=indices).draw(shader)

    try:
        gpu.state.blend_set('ALPHA')
        gpu.state.depth_mask_set(False)
        for payload in payloads(context):
            obj, business = payload['object'], payload['business']
            gpu.state.depth_test_set('LESS_EQUAL' if payload['preview'] else 'NONE')
            if not payload['preview']:
                for region in business['regions']:
                    for points in region.get('fill_parts', [region['points']]):
                        fill(obj, points, region['color'])
            for mark in business['marks']:
                if not mark['segments']:
                    if payload.get('native_film_surface') and mark['kind'] in {'SEAL', 'DESIGNED_LAYER_STACK'}:
                        # Actual native triangles already carry these bands. A fan of the mapped
                        # curved rectangle perimeter can cross the film or z-fight against it.
                        continue
                    fill(obj, mark['points'], mark['color'])
            # Native modal editing owns per-entity selection and draws it above this overlay.
            # Object selection must not paint every entity orange inside that session.
            selected = obj.select_get() and not payload['preview'] and not editing
            selection_color = (*context.preferences.themes[0].view_3d.object_selected, 1.)
            for edge in business['edges']:
                color = selection_color if selected else edge['color']
                lines(obj, edge['points'], color, edge['dashed'])
            for mark in business['marks']:
                if mark['segments']:
                    color = selection_color if selected and mark['kind'] == 'FOLD_TICK' else mark['color']
                    lines(obj, mark['points'], color, mark.get('dashed', False), .045)
    except Exception as error:
        message = str(error)
        if message not in DRAW_ERRORS:
            DRAW_ERRORS.append(message)
            print('PACKAGING OVERLAY:', message)
    finally:
        gpu.state.depth_mask_set(True)
        gpu.state.depth_test_set('NONE')
        gpu.state.blend_set('NONE')


def _inside_2d(position, vertices):
    from .validation import _inside
    return _inside(position, vertices)


def draw_pixel():
    import blf
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    context = bpy.context
    if not context.region_data:
        return
    try:
        mouse = MOUSE.get(context.area.as_pointer())
        hover = None
        for payload in payloads(context):
            obj, business = payload['object'], payload['business']
            for region in business['regions']:
                projected = [location_3d_to_region_2d(context.region, context.region_data, p)
                             for p in _world(obj, region['points'])]
                if any(p is None for p in projected):
                    continue
                if mouse and _inside_2d(mouse, projected):
                    hover = region['role']+' · '+', '.join(region['business'] or ['FILM'])
                if payload['preview']:
                    continue
                center = tuple(sum(p[i] for p in projected)/len(projected) for i in (0, 1))
                width = max(p.x for p in projected)-min(p.x for p in projected)
                height = max(p.y for p in projected)-min(p.y for p in projected)
                if min(width, height) < 18:
                    continue
                text = region['role']+('  ['+str(region['order'])+']' if region['order'] else '')
                blf.size(0, 11)
                if blf.dimensions(0, text)[0] > width-4:
                    continue
                blf.color(0, .82, .9, 1., 1.)
                blf.position(0, center[0]-blf.dimensions(0, text)[0]/2, center[1], 0)
                blf.draw(0, text)
            if not payload['preview'] and any(mark['kind'] == 'NOMINAL' for mark in business['marks']):
                from . import blender as adapter
                doc = adapter.load(payload['root'])
                p = doc.parameters
                center = _world(obj, [(p['POUCH_WIDTH'].value/2, p['POUCH_HEIGHT'].value*.4, 0.)])[0]
                location = location_3d_to_region_2d(context.region, context.region_data, center)
                if location:
                    text = '{:g} × {:g} mm · 未封名义区域 / 非容量'.format(
                        p['UNSEALED_NOMINAL_WIDTH'].value, p['UNSEALED_NOMINAL_HEIGHT'].value)
                    blf.size(0, 11)
                    blf.color(0, .85, .88, .9, 1.)
                    blf.position(0, location.x-blf.dimensions(0, text)[0]/2, location.y, 0)
                    blf.draw(0, text)
        if hover and mouse:
            blf.size(0, 13)
            blf.color(0, 1., .84, .4, 1.)
            blf.position(0, min(mouse[0]+15, context.region.width-blf.dimensions(0, hover)[0]-10), mouse[1]+18, 0)
            blf.draw(0, hover)
    except Exception as error:
        if str(error) not in DRAW_ERRORS:
            DRAW_ERRORS.append(str(error))


def record(context, event):
    # A single pass-through tracker serves every 3D region in this window, including split views.
    for area in context.window.screen.areas:
        if area.type != 'VIEW_3D':
            continue
        region = next((item for item in area.regions if item.type == 'WINDOW'), None)
        key = area.as_pointer()
        if (region and region.x <= event.mouse_x < region.x+region.width and
                region.y <= event.mouse_y < region.y+region.height):
            MOUSE[key] = (event.mouse_x-region.x, event.mouse_y-region.y)
        else:
            MOUSE.pop(key, None)
        area.tag_redraw()


def _tracking_timer():
    global GENERATION, _EDITING
    if not _ACTIVE:
        return None
    editing = bpy.ops.curve.sketch_constrain.poll()
    if editing != _EDITING:
        # The sketch modal consumes mouse moves. Put a fresh pass-through tracker above it.
        GENERATION += 1
        TRACKING.clear()
        _EDITING = editing
    from .blender import DOCUMENT_KEY
    if any(DOCUMENT_KEY in obj for obj in bpy.context.scene.objects):
        for window in bpy.context.window_manager.windows:
            if window.as_pointer() in TRACKING:
                continue
            area = next((area for area in window.screen.areas if area.type == 'VIEW_3D'), None)
            if area:
                region = next(region for region in area.regions if region.type == 'WINDOW')
                with bpy.context.temp_override(window=window, area=area, region=region):
                    try:
                        bpy.ops.packaging.business_hover('INVOKE_DEFAULT')
                    except RuntimeError:
                        pass
    return .5


def register():
    global _ACTIVE, GENERATION
    if _ACTIVE:
        return
    _ACTIVE = True
    GENERATION += 1
    if not bpy.app.background:
        HANDLES.extend((bpy.types.SpaceView3D.draw_handler_add(draw_view, (), 'WINDOW', 'POST_VIEW'),
                        bpy.types.SpaceView3D.draw_handler_add(draw_pixel, (), 'WINDOW', 'POST_PIXEL')))
        if not bpy.app.timers.is_registered(_tracking_timer):
            bpy.app.timers.register(_tracking_timer, first_interval=.5, persistent=True)


def unregister():
    global _ACTIVE, _EDITING, GENERATION
    _ACTIVE = False
    _EDITING = False
    GENERATION += 1
    for handle in HANDLES:
        bpy.types.SpaceView3D.draw_handler_remove(handle, 'WINDOW')
    HANDLES.clear()
    TRACKING.clear()
    MOUSE.clear()
    if bpy.app.timers.is_registered(_tracking_timer):
        bpy.app.timers.unregister(_tracking_timer)
