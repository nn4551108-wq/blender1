# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Two-film appearance conditions; source membranes, seals and UVs are never deformed."""

from collections import Counter
import math

from . import folding, softbag, templates
from .validation import validate

MODEL = 'CPP_THREE_SIDE_SEAL_APPEARANCE_V1'
SEGMENTS = 48


def dimensions(document):
    if document.template_id != templates.POUCH:
        raise ValueError('POUCH_TEMPLATE_UNSUPPORTED')
    if document.status != 'SOLVED_2D' or any(row.severity == 'ERROR' for row in validate(document)):
        raise ValueError('POUCH_STRUCTURE_INVALID')
    if folding._native is None or not hasattr(folding._native, 'pouch_preview'):
        raise ValueError('PACKAGING_CPP_POUCH_KERNEL_UNAVAILABLE')
    return tuple(document.parameters[k].value for k in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))


def points(document, role, samples):
    from . import roll_top
    if roll_top.selected(document):
        return roll_top.points(document, role, samples)
    if role not in {'FRONT', 'BACK'}:
        raise ValueError('POUCH_OWNER_INVALID')
    w, h, s = dimensions(document)
    cfg = softbag.configuration(document)
    return folding._native.pouch_points(w, h, s, int(role == 'BACK'), [(*p[:2], 0.) for p in samples],
                                        softbag.CONDITIONS.index(cfg['condition']), cfg['amount'])


def geometry(document, segments=SEGMENTS):
    from . import roll_top
    if roll_top.selected(document):
        return roll_top.geometry(document, min(segments, 32))
    w, h, s = dimensions(document)
    cfg = softbag.configuration(document)
    state = folding._native.pouch_preview(w, h, s, segments, segments,
                                          softbag.CONDITIONS.index(cfg['condition']), cfg['amount'])
    for key in ('owners', 'seal_masks'):
        state[key] = [v for v in state[key] for _ in range(2)]
    state['faces'] = state['triangles']
    if state['self_intersections']:
        raise ValueError('POUCH_APPEARANCE_INTERSECTION')
    return state


def report(document, state):
    """Measure paired seams, opening, source mapping and disclosed geometric strain."""
    from . import roll_top
    if roll_top.selected(document):
        return roll_top.report(document, state)
    w, h, s = dimensions(document)
    samples = [(rect[0]+(rect[2]-rect[0])*i/4, rect[1]+(rect[3]-rect[1])*k/8)
               for j in document.joints.values() for rect in j.areas_mm[:1]
               for i in range(5) for k in range(9)]
    a, b = points(document, 'FRONT', samples), points(document, 'BACK', samples)
    seam_error = max(math.dist(p, q) for p, q in zip(a, b))
    lips = [points(document, role, [(w/2, h)])[0] for role in ('FRONT', 'BACK')]
    top_gap = math.dist(*lips)
    section = points(document, 'FRONT', [(x, h) for x in state['grid_x'][1:-1]])
    sampled_arc = sum(math.dist(p, q) for p, q in zip(section, section[1:]))
    edges = Counter(tuple(sorted((face[i], face[(i+1) % len(face)])))
                    for face in state['faces'] for i in range(len(face)))
    rim_edges = [edge for edge, count in edges.items() if count == 1]
    # A three-sided weld has a visible outer flange rim as well as the two unclosed top lips.
    top_rim = [edge for edge in rim_edges if all(abs(state['source_mm'][i][1]-h) < 1e-8 for i in edge)]
    stretch = 0.
    for i, j in edges:
        p, q = state['source_mm'][i], state['source_mm'][j]
        if abs(p[0]-q[0]) < 1e-9 and math.dist(p, q) > 1e-9:
            stretch = max(stretch, math.dist(state['vertices'][i], state['vertices'][j])/math.dist(p, q)-1)
    cfg = softbag.configuration(document)
    return {'model': MODEL, 'backend': 'CPP_POUCH_LENS_V1', 'appearance_preview': True,
            'material_calibration': 'UNCALIBRATED', 'thin_shell_solved': False,
            'manufacturing_validated': False, 'film_caliper_mm': None,
            'weld_display': 'ONE_TWO_SIDED_SHEET_FOR_TWO_PAIRED_FILMS',
            'reference_size_mm': [w, h], 'seal_width_mm': s,
            'unsealed_nominal_mm': [w-2*s, h-s], 'unsealed_is_capacity': False,
            'paired_seal_max_distance_mm': seam_error, 'open_top_center_gap_mm': top_gap,
            'open_top_edge_count': len(top_rim), 'top_cap_faces': 0,
            'cross_section_arc_mm': None if cfg['condition'] == 'VACUUM_APPEARANCE' else w-2*s,
            'cross_section_polyline_mm': sampled_arc,
            'max_sampled_longitudinal_stretch_ratio': stretch,
            'inextensibility_proven': False, 'volume_mm3': None, 'fill_capacity': None,
            'vertex_count': len(state['vertices']), 'face_count': len(state['faces']),
            'designed_corner_weld_mm': [s, s], 'condition': cfg['condition'], 'appearance_amount': cfg['amount'],
            'discrete_triangle_intersections': state['self_intersections'],
            'appearance_geometry_passed': seam_error <= 1e-4 and top_gap > 1e-4 and state['self_intersections'] == 0,
            'continuous_surface_certified': False, 'wrinkles_in_reference': False,
            'pressure_pa': None, 'gas_quantity': None}


def mapper(document):
    """Subdivide marks in the reference plane before mapping onto the native appearance."""
    w, h, s = dimensions(document)

    def mapped(role, vertices):
        samples = []
        pairs = list(zip(vertices, vertices[1:]))
        closed = len(vertices) > 2
        if closed:
            pairs.append((vertices[-1], vertices[0]))
        for a, b in pairs:
            count = max(1, math.ceil(math.dist(a[:2], b[:2])/2.))
            samples.extend(tuple(a[k]+(b[k]-a[k])*i/count for k in (0, 1)) for i in range(count))
        if not closed:
            samples.append(vertices[-1][:2])
        return points(document, role, [(max(0., min(w, x)), max(0., min(h, y))) for x, y in samples])
    return mapped
