# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Shared, transient business marks for the flat sketches and the folded preview."""

import math

from . import easy_open
from .folding import IDENTITY, child_side, point
from .templates import CARTON_TEMPLATES, POUCH, tuck_target
from .validation import polygon

COLORS = {'CUT': (.055, .065, .08, 1.), 'INNER': (.07, .34, .88, 1.), 'OUTER': (.88, .12, .10, 1.),
          'ROOT': (.69, .72, .73, .28), 'FOLD': (.26, .61, .96, .30), 'FILM': (.76, .85, .89, .18),
          'SEAL': (.95, .61, .10, .42), 'HATCH': (.25, .26, .33, .85), 'INSERT': (.14, .39, .64, 1.),
          'NOMINAL': (.36, .49, .56, .9), 'SELECTED': (1., .50, .075, 1.),
          'COLLISION': (.9, .16, .10, 1.), 'TAPE': (.25, .74, .40, .28)}

LEGEND = ('切边：深色实线', '内折：蓝色虚线与内侧短划', '外折：红色虚线（本盒型不用）',
          '浅蓝：折起区域；数字：折起顺序', '斜线：糊口源 / 左侧接触块', '箭头：插舌；缺口标记：开口',
          '金色：热封；交叠：设计焊区', '虚框：未封名义区域，不是容量', '红色实体面：当前姿态穿透（纸厚模式）',
          '双排槽：真实去料；短桥：保留材料', '绿色：内面胶带位置指南；箭头：起拉片（无撕裂动画）')


def rectangle(rect):
    x0, y0, x1, y1 = rect
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def hatch(vertices, spacing=3.):
    low = min(p[1]-p[0] for p in vertices)
    high = max(p[1]-p[0] for p in vertices)
    result = []
    for index in range(math.floor(low/spacing)+1, math.ceil(high/spacing)):
        level, hits = index*spacing, []
        for i, a in enumerate(vertices):
            b = vertices[(i+1) % len(vertices)]
            fa, fb = a[1]-a[0]-level, b[1]-b[0]-level
            if abs(fa) < 1e-9:
                hits.append(a)
            if fa*fb < 0:
                t = fa/(fa-fb)
                hits.append(tuple(a[j]+t*(b[j]-a[j]) for j in (0, 1)))
        unique = sorted(set(hits))
        if len(unique) >= 2 and math.dist(unique[0], unique[-1]) > 1e-6:
            result.append((unique[0], unique[-1]))
    return result


def dashed(a, b, dash=2., gap=1.):
    length = math.dist(a, b)
    if length < 1e-10:
        return []
    result = []
    offset = 0.
    while offset < length:
        result.append(tuple(tuple(a[j]+(b[j]-a[j])*value/length for j in range(len(a)))
                            for value in (offset, min(length, offset+dash))))
        offset += dash+gap
    return result


def build(document, matrices=None, *, mapper=None):
    from . import connections, softbag, structures
    matrices = matrices or {}
    regions, edges, marks = [], [], []
    hinges = {joint.region_roles[1]: joint for joint in document.joints.values() if joint.kind == 'HINGE'}
    crease_joints = {joint.boundary_roles[0]: joint for joint in hinges.values()}

    def mapped(role, vertices):
        if mapper is not None:
            return mapper(role, vertices)
        return [point(matrices.get(role, IDENTITY), p) for p in vertices]

    def mark(kind, role, vertices, color, segments=False, **extras):
        item = {'kind': kind, 'region': role, 'owner': document.regions[role].owner_role,
                'points': mapped(role, vertices), 'color': COLORS[color], 'segments': segments, **extras}
        marks.append(item)

    for role in sorted(document.regions, key=lambda key: (key != 'FRONT', key)):
        region = document.regions[role]
        vertices = polygon(document, role)
        order = hinges[role].metadata['order'] if role in hinges else None
        is_root = ((document.template_id in CARTON_TEMPLATES and role == 'FRONT') or
                   structures.selected(document) and role == structures.root_role(document))
        business = ['ROOT'] if is_root else []
        if softbag.selected(document):
            business.append('REFERENCE_FILM')
        if role in hinges and hinges[role].metadata.get('purpose') == 'REFERENCE_PLEAT':
            business.append('REFERENCE_PLEAT')
            order = None
        elif role in hinges:
            business += ['FOLD', 'ORDER_'+str(order)]
        if role == 'GLUE_FLAP':
            business.append('GLUE_SOURCE')
            for segment in hatch(vertices):
                mark('GLUE_HATCH', role, segment, 'HATCH', True)
        if role in {'TUCK_TOP', 'TUCK_BOTTOM'}:
            business.append('INSERT_'+tuck_target(document.template_id, role)+'_INNER')
            cx = sum(p[0] for p in vertices)/len(vertices)
            cy = sum(p[1] for p in vertices)/len(vertices)
            sign = 1 if role == 'TUCK_TOP' else -1
            for segment in (((cx, cy-4*sign), (cx, cy+4*sign)),
                            ((cx-2, cy+sign), (cx, cy+4*sign)), ((cx+2, cy+sign), (cx, cy+4*sign))):
                mark('INSERT', role, segment, 'INSERT', True)
        color = 'ROOT' if business == ['ROOT'] else 'FOLD' if role in hinges and order else 'FILM'
        regions.append({'role': role, 'owner': region.owner_role, 'points': mapped(role, vertices),
                        'business': business, 'order': order, 'color': COLORS[color]})
        if connections.selected(document):
            from .folding import _native
            if role == 'T_TAB':
                p = connections.values(document)
                parts = [rectangle((-p['HEAD_WIDTH']/2, 0., p['HEAD_WIDTH']/2, p['HEAD_DEPTH'])),
                         rectangle((-p['NECK_WIDTH']/2, p['HEAD_DEPTH'], p['NECK_WIDTH']/2,
                                    p['HEAD_DEPTH']+p['NECK_HEIGHT']))]
            else:
                from .validation import cutouts
                parts = _native.subtract_polygons([[(*q, 0.) for q in vertices]],
                    [[(*q, 0.) for q in ring] for ring in cutouts(document, role)])
            regions[-1]['fill_parts'] = [mapped(role, part) for part in parts]
            from . import mounted
            business.append('MOUNTED_TRAY_CONNECTION' if mounted.selected(document) else 'INDEPENDENT_CONNECTION_COUPON')
        if role == 'LID_TOP' and easy_open.selected(document):
            from . import finite_crease
            # The source overlay must leave exactly the same voids as the derived solid.
            parts = finite_crease.rigid_polygons(document, role, document.parameters['BEND_WIDTH'].value)
            regions[-1]['fill_parts'] = [mapped(role, part) for part in parts]
            business.extend(('PERFORATED_TEAR_STRIP', 'RETAINED_STARTER_TAB', 'INNER_TAPE_PLACEMENT_ONLY'))
        if document.template_id == structures.MAILER:
            if region.metadata.get('cutout_loops'):
                from . import finite_crease
                parts=finite_crease.rigid_polygons(document,role,document.parameters['BEND_WIDTH'].value)
                regions[-1]['fill_parts']=[mapped(role,part) for part in parts]
                business.append('REAL_EAR_SLOT')
            if role.startswith('EAR_'):
                business.append('INSERT_'+region.metadata['mechanical_target'])
                cx=sum(p[0] for p in vertices)/len(vertices)
                cy=sum(p[1] for p in vertices)/len(vertices)
                direction=1 if role=='EAR_LEFT' else -1
                for segment in (((cx-3*direction,cy),(cx+3*direction,cy)),
                                ((cx+direction,cy-2),(cx+3*direction,cy)),
                                ((cx+direction,cy+2),(cx+3*direction,cy))):
                    mark('INSERT',role,segment,'INSERT',True)
        if document.template_id == softbag.SPOUT and region.metadata.get('cutout_loops'):
            from .folding import _native
            from .validation import cutouts
            parts = _native.subtract_polygons([[(*q, 0.) for q in vertices]],
                    [[(*q, 0.) for q in loop] for loop in cutouts(document, role)])
            regions[-1]['fill_parts'] = [mapped(role, part) for part in parts]
            business.append('REAL_BORE' if role == 'SPOUT' else 'REAL_FRONT_HOLE')
    if document.template_id in CARTON_TEMPLATES or document.template_id == structures.SLEEVE:
        shift = document.parameters['X_END'].value
        contact = [(p[0]+shift, p[1]) for p in polygon(document, 'GLUE_FLAP')]
        for segment in hatch(contact):
            mark('GLUE_CONTACT', 'LEFT', segment, 'HATCH', True)
        next(item for item in regions if item['role'] == 'LEFT')['business'].append('GLUE_TARGET_PATCH')
    if easy_open.selected(document):
        guides = easy_open.guides(document)
        mark('TAPE_GUIDE', 'LID_TOP', rectangle(guides['tape_rect_mm']), 'TAPE', side='INNER',
             placement_only=True)
        x0, y0, x1, y1 = guides['tab_rect_mm']
        mid = (y0+y1)/2
        for segment in (((x0, mid), (x1+2, mid)), ((x1, mid-1), (x1+2, mid)),
                        ((x1, mid+1), (x1+2, mid))):
            mark('PULL_TAB_GUIDE', 'LID_TOP', segment, 'INSERT', True, retained_material=True)
    for boundary in document.boundaries.values():
        joint = crease_joints.get(boundary.role)
        role = joint.region_roles[0] if joint else boundary.region_roles[0]
        style = joint.metadata['fold_side'] if joint else 'CUT'
        edges.append({'role': boundary.role, 'region': role, 'owner': boundary.owner_role,
                      'points': mapped(role, (boundary.start_mm, boundary.end_mm)),
                      'style': style, 'color': COLORS[style], 'dashed': joint is not None,
                      'entity_uids': boundary.entity_uids})
        if joint:
            a, b = boundary.start_mm, boundary.end_mm
            length = math.dist(a, b)
            normal = (-(b[1]-a[1])/length, (b[0]-a[0])/length)
            side = child_side(document, joint)*(1 if style == 'INNER' else -1)
            for i in range(1, max(2, int(length/10))):
                t = i/max(2, int(length/10))
                start = tuple(a[j]+t*(b[j]-a[j]) for j in (0, 1))
                end = tuple(start[j]+2.3*side*normal[j] for j in (0, 1))
                mark('FOLD_TICK', joint.region_roles[1], (start, end), style, True)
        if boundary.is_opening:
            a, b = boundary.start_mm, boundary.end_mm
            cx, cy = (a[0]+b[0])/2, (a[1]+b[1])/2
            for segment in (((cx-3, cy-2), (cx, cy+2)), ((cx, cy+2), (cx+3, cy-2))):
                mark('OPENING', role, segment, 'CUT', True)
    for joint in document.joints.values():
        if joint.kind != 'HEAT_SEAL':
            continue
        if joint.metadata.get('schema') == 'SPOUT_ANNULAR_INSTALL_V1':
            from . import spout
            c = spout.config(document)
            for role in joint.region_roles:
                for patch in spout.annulus(document, c['flange_radius'], c['outer_radius']+c['clearance']):
                    mark('SEAL', role, patch, 'SEAL', joint=joint.role)
            continue
        if joint.metadata.get('schema') == 'ARC_BAND_PAIR_V1':
            for role, band in zip(joint.region_roles, joint.metadata['bands_mm']):
                mark('SEAL', role, band, 'SEAL', joint=joint.role)
            continue
        for role, rect in zip(joint.region_roles, joint.areas_mm):
            mark('SEAL', role, rectangle(rect), 'SEAL', joint=joint.role)
    if document.template_id == POUCH:
        p = document.parameters
        w, h, s = (p[key].value for key in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))
        for role in document.regions:
            box = rectangle((s, s, w-s, h))
            for i in range(4):
                mark('NOMINAL', role, (box[i], box[(i+1) % 4]), 'NOMINAL', True, dashed=True)
            for x in (s/2, w-s/2):
                mark('DESIGNED_OVERLAP', role, rectangle((x-s/2, 0, x+s/2, s)), 'SEAL')
    from . import roll_top, zipper
    if zipper.selected(document):
        c = zipper.config(document)
        y = c['height']-c['margin']
        for role in zipper.OWNERS[2:]:
            mark('ZIPPER_PATH', role, [(c['seal']+c['end'], y), (c['width']-c['seal']-c['end'], y)],
                 'INSERT', True, dashed=True)
    if roll_top.selected(document):
        for role in ('FRONT', 'BACK'):
            box = rectangle(roll_top.guides(document)['ROLL_ZONE'])
            for i in range(4):
                mark('ROLL_ZONE', role, (box[i], box[(i+1)%4]), 'NOMINAL', True, dashed=True)
        if mapper is None:
            box = rectangle(roll_top.guides(document)['TIN_TIE_PLACEMENT'])
            for i in range(4):
                mark('TIN_TIE_PLACEMENT', 'FRONT', (box[i], box[(i+1)%4]), 'HATCH', True)
    return {'regions': regions, 'edges': edges, 'marks': marks}
