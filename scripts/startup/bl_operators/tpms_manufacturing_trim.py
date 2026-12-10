# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Current CurveSheet domains, rational evaluation and shared trim triangulation.

Curved trimming is a numerical, independently sampled contract. It deliberately
does not claim a continuous Hausdorff bound or global injectivity certificate.
"""

from collections import defaultdict
import json
import math

import numpy as np
from mathutils import Vector
from mathutils.geometry import delaunay_2d_cdt


def snapshot(obj):
    data = obj.data
    if obj.modifiers or data.sheet_kind != 2 or not len(data.sheet_faces):
        raise ValueError('受控制造需要无修改器的闭合 CurveSheet 实体')
    if not hasattr(data, 'manufacturing_parameters'):
        raise ValueError('请使用含 manufacturing_parameters 接口的新构建')
    native = json.loads(data.manufacturing_parameters())
    if native.get('version') != 1:
        raise ValueError('不支持的原生制造快照版本')
    splines = []
    for index, spline in enumerate(data.splines):
        if spline.type != 'NURBS' or spline.point_count_v < 2:
            splines.append(None)
            continue
        points = np.asarray([tuple(point.co) for point in spline.points])
        trims = native['splines'][index].get('trims', [])
        if len(trims) != len(spline.trims) or any(not row['from_sheet'] for row in trims):
            raise ValueError('修剪缓存需由当前 CurveSheet 环生成；独立手工修剪需先更新实体拓扑')
        ku, kv = (np.asarray(native['splines'][index][key]) for key in ('knots_u', 'knots_v'))
        if (not np.isfinite(points).all() or np.any(points[:, 3] <= 0) or
                any(not np.isfinite(k).all() or np.any(np.diff(k) < 0) for k in (ku, kv))):
            raise ValueError('NURBS 权重、控制点或节点向量无效')
        nu = spline.point_count_u+(spline.order_u-1 if spline.use_cyclic_u else 0)
        nv = spline.point_count_v+(spline.order_v-1 if spline.use_cyclic_v else 0)
        if len(ku) != nu+spline.order_u or len(kv) != nv+spline.order_v:
            raise ValueError('原生 NURBS 节点数量无效')
        splines.append({'points': points.reshape(spline.point_count_v, spline.point_count_u, 4).tolist(),
                        'ku': ku.tolist(), 'kv': kv.tolist(), 'ou': spline.order_u, 'ov': spline.order_v,
                        'cyclic_u': spline.use_cyclic_u, 'cyclic_v': spline.use_cyclic_v,
                        'reverse': spline.is_face_reversed, 'material': spline.material_index,
                        'trims': trims})
    faces = [{'id': f.face_id, 'spline': f.spline_index, 'sense': f.sense} for f in data.sheet_faces]
    loops = [{'id': l.loop_id, 'face': l.face_id, 'kind': l.kind} for l in data.sheet_loops]
    edge_native = {row['id']: row for row in native['edges']}
    edges = [{'id': e.edge_id, 'face': e.face_id, 'loop': e.loop_id, 'order': e.loop_order,
              'partner': e.partner_edge_id, 'curve': e.curve_id, 'side': e.side,
              'a': e.vert_a_id, 'b': e.vert_b_id, 'reversed': e.reversed, **edge_native[e.edge_id]}
             for e in data.sheet_edges]
    curves = {c.curve_id: c for c in data.sheet_curves}
    shared = []
    for row in native['curves']:
        curve = curves.get(row['id'])
        if curve is None:
            raise ValueError('共享曲线快照身份缺失')
        shared.append({**row, 'points': [list(p) for p in curve.points],
                       'a': curve.vert_a_id, 'b': curve.vert_b_id})
    result = {'splines': splines, 'faces': faces, 'loops': loops, 'edges': edges, 'curves': shared,
              'vertices': [{'id': v.vert_id, 'co': list(v.co)} for v in data.sheet_verts],
              'history': [(s.type, s.step_id, s.suppressed, s.failed) for s in data.hist_steps],
              'native_volume': float(data.sheet_volume)}
    topology(result)
    return result


def topology(sheet):
    faces = {f['id']: f for f in sheet['faces']}
    edges = {e['id']: e for e in sheet['edges']}
    loops = {l['id']: l for l in sheet['loops']}
    if len(faces) != len(sheet['faces']) or len(edges) != len(sheet['edges']) or len(loops) != len(sheet['loops']):
        raise ValueError('CurveSheet 拓扑身份不唯一')
    by_loop, neighbours = defaultdict(list), defaultdict(set)
    for edge in edges.values():
        partner = edges.get(edge['partner'])
        if (partner is None or partner['partner'] != edge['id'] or partner['curve'] != edge['curve'] or
                (partner['a'], partner['b']) != (edge['b'], edge['a']) or edge['face'] not in faces or
                edge['loop'] not in loops or loops[edge['loop']]['face'] != edge['face']):
            raise ValueError('修剪共同边、端点或环引用不一致')
        by_loop[edge['loop']].append(edge)
        neighbours[edge['face']].add(partner['face'])
    for face in faces.values():
        if (face['sense'] not in {-1, 1} or not 0 <= face['spline'] < len(sheet['splines']) or
                sheet['splines'][face['spline']] is None):
            raise ValueError('制造面必须引用有效的有向 NURBS')
        owned = [l for l in loops.values() if l['face'] == face['id']]
        if sum(l['kind'] == 0 for l in owned) != 1 or any(l['kind'] not in {0, 1} for l in owned):
            raise ValueError('制造面需要一个外环和明确的孔洞环')
    for loop in loops.values():
        rows = sorted(by_loop[loop['id']], key=lambda e: e['order'])
        if not rows or [e['order'] for e in rows] != list(range(len(rows))):
            raise ValueError('修剪环顺序不完整')
        if any(e['b'] != rows[(i+1) % len(rows)]['a'] for i, e in enumerate(rows)):
            raise ValueError('修剪环端点不能闭合')
    unseen, result = set(faces), []
    while unseen:
        stack, group = [min(unseen)], set()
        while stack:
            f = stack.pop()
            if f in group:
                continue
            group.add(f)
            unseen.discard(f)
            stack.extend(neighbours[f]-group)
        own = [e for e in edges.values() if e['face'] in group]
        vertices = {e[k] for e in own for k in ('a', 'b')}
        holes = sum(l['kind'] == 1 for l in loops.values() if l['face'] in group)
        chi = len(vertices)-len(own)//2+len(group)-holes
        if chi > 2 or chi % 2:
            raise ValueError('修剪实体的 Euler 拓扑无效')
        result.append({'euler': chi, 'genus': (2-chi)//2, 'closed': True})
    return sorted(result, key=lambda row: (row['euler'], row['genus']))


def basis(t, knots, order):
    """Cox-de Boor basis and analytic first derivative in normalized UV."""
    knots = np.asarray(knots, dtype=float)
    t = np.asarray(t, dtype=float)
    low, high = knots[order-1], knots[-order]
    if high <= low or np.any(t < -1e-7) or np.any(t > 1+1e-7):
        raise ValueError('修剪 UV 或节点域无效')
    x = low+np.clip(t, 0, 1)*(high-low)
    x = np.minimum(x, np.nextafter(high, low))
    values = ((x[:, None] >= knots[:-1]) & (x[:, None] < knots[1:])).astype(float)
    before = values
    for degree in range(1, order):
        n = len(knots)-degree-1
        left, right = knots[degree:degree+n]-knots[:n], knots[degree+1:degree+1+n]-knots[1:1+n]
        before = values
        values = (np.divide(x[:, None]-knots[:n], left, out=np.zeros((len(t), n)), where=left != 0)*before[:, :n]+
                  np.divide(knots[degree+1:degree+1+n]-x[:, None], right,
                            out=np.zeros((len(t), n)), where=right != 0)*before[:, 1:n+1])
    degree, n = order-1, len(values[0])
    left, right = knots[degree:degree+n]-knots[:n], knots[degree+1:degree+1+n]-knots[1:1+n]
    derivative = (np.divide(degree*before[:, :n], left, out=np.zeros_like(values), where=left != 0)-
                  np.divide(degree*before[:, 1:n+1], right, out=np.zeros_like(values), where=right != 0))*(high-low)
    return values, derivative


def evaluate(spline, uv):
    uv = np.asarray(uv, dtype=float).reshape(-1, 2)
    points = np.asarray(spline['points'])
    if spline['cyclic_u']:
        points = np.concatenate((points, points[:, :spline['ou']-1]), axis=1)
    if spline['cyclic_v']:
        points = np.concatenate((points, points[:spline['ov']-1]), axis=0)
    homogeneous = points.copy()
    homogeneous[:, :, :3] *= points[:, :, 3:4]
    bu, du = basis(uv[:, 0], spline['ku'], spline['ou'])
    bv, dv = basis(uv[:, 1], spline['kv'], spline['ov'])
    h = np.einsum('si,sj,jic->sc', bu, bv, homogeneous)
    hu = np.einsum('si,sj,jic->sc', du, bv, homogeneous)
    hv = np.einsum('si,sj,jic->sc', bu, dv, homogeneous)
    p = h[:, :3]/h[:, 3:4]
    return p, (hu[:, :3]-p*hu[:, 3:4])/h[:, 3:4], (hv[:, :3]-p*hv[:, 3:4])/h[:, 3:4]


def _inside(point, polygon):
    x, y = point
    inside = False
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        if (a[1] > y) != (b[1] > y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            inside = not inside
    return inside


def _seam_mid(splines, uva, uvb, target, tangent, metric, tolerance):
    uv = np.concatenate((uva, uvb)).astype(float)
    for _ in range(16):
        pa, au, av = [a[0] for a in evaluate(splines[0], [uv[:2]])]
        pb, bu, bv = [a[0] for a in evaluate(splines[1], [uv[2:]])]
        residual = (pa-pb)@metric
        if np.linalg.norm(residual) <= tolerance:
            return uv[:2], uv[2:], (pa+pb)*.5, float(np.linalg.norm(residual))
        jacobian = np.column_stack((au@metric, av@metric, -bu@metric, -bv@metric))
        plane = np.array([np.dot(v@metric, tangent)*.5 for v in (au, av, bu, bv)])
        jacobian = np.vstack((jacobian, plane))
        rhs = np.append(residual, np.dot(((pa+pb)*.5-target)@metric, tangent))
        delta = np.linalg.lstsq(jacobian, rhs, rcond=None)[0]
        uv = np.clip(uv-delta, 0, 1)
    raise ValueError('修剪交线投影未在预算内收敛')


def _condition_triangles(uvs, rows, points):
    """Flip interior diagonals, retaining all native boundary vertices/edges.

    CDT accepts float UVs. Nearly collinear boundary samples can leave a
    triangle whose spatial image is exactly collinear in storage. A convex
    diagonal flip repairs the triangulation without deleting or welding data.
    """
    def quality(row):
        p = points[row]
        return float(np.linalg.norm(np.cross(p[1]-p[0], p[2]-p[0]))/max(
            np.sum((p[1]-p[0])**2), np.sum((p[2]-p[0])**2), np.sum((p[2]-p[1])**2), 1e-30))

    for _ in range(8):
        bad = [i for i, row in enumerate(rows) if quality(row) < 1e-5]
        if not bad:
            break
        adjacency = defaultdict(list)
        for index, row in enumerate(rows):
            for a, b in zip(row, np.roll(row, -1)):
                adjacency[tuple(sorted((int(a), int(b))))].append(index)
        changed = False
        for index in bad:
            row = rows[index]
            if quality(row) >= 1e-5:
                continue
            for a, b in zip(row, np.roll(row, -1)):
                pair = adjacency[tuple(sorted((int(a), int(b))))]
                if len(pair) != 2:
                    continue
                other = pair[0] if pair[1] == index else pair[1]
                c = next(i for i in row if i not in (a, b))
                d = next((i for i in rows[other] if i not in (a, b)), None)
                if d is None or c == d:
                    continue
                replacements = [[c, a, d], [c, d, b]]
                positive = True
                for triangle in replacements:
                    p = uvs[triangle]
                    x, y = p[1]-p[0], p[2]-p[0]
                    positive &= x[0]*y[1]-x[1]*y[0] > 0
                if positive and min(map(quality, replacements)) > max(1e-8, quality(row)*2):
                    rows[index], rows[other] = replacements
                    changed = True
                    break
            if changed:
                # Rebuild adjacency after a flip; never use stale neighbours.
                break
        if not changed:
            break
    return rows


def _validate_domains(sheet, shared, edges, budget):
    """Check the current display trim cache against authoritative face loops.

    This is a disagreement detector, not a continuous trim-domain certificate.
    User trim entries without current sheet topology are rejected in snapshot.
    """
    by_loop = defaultdict(list)
    for edge in edges.values():
        by_loop[edge['loop']].append(edge)
    by_spline = defaultdict(list)
    for face in sheet['faces']:
        polygons = []
        for loop in (l for l in sheet['loops'] if l['face'] == face['id']):
            outline = []
            for edge in sorted(by_loop[loop['id']], key=lambda e: e['order']):
                curve, samples = shared[edge['curve']]
                slot = 0 if curve['coedge_a'] == edge['id'] else 1
                sequence = samples[::-1] if edge['reversed'] else samples
                outline.extend(row[slot] for row in sequence[:-1])
            polygons.append((loop['kind'], np.asarray(outline)))
        by_spline[face['spline']].append(polygons)
    for index, domains in by_spline.items():
        budget.check()
        spline = sheet['splines'][index]
        trims = [(row['type'], np.asarray(row['uv']).reshape(-1, 2)) for row in spline['trims']]
        if any(kind not in {1, 2} or len(poly) < 3 or not np.isfinite(poly).all() for kind, poly in trims):
            raise ValueError('当前修剪缓存的类型或多边形无效')
        all_polys = [poly for domain in domains for _kind, poly in domain]+[poly for _kind, poly in trims]
        segments = [(poly, np.roll(poly, -1, axis=0)) for poly in all_polys]
        seeds = [(u, v) for u in np.linspace(.037, .963, 9) for v in np.linspace(.053, .947, 9)]
        for poly in all_polys:
            for p, q in zip(poly[::max(1, len(poly)//32)], np.roll(poly, -1, axis=0)[::max(1, len(poly)//32)]):
                middle = (p+q)*.5
                delta = q-p
                normal = np.array((-delta[1], delta[0]))/max(float(np.linalg.norm(delta)), 1e-30)*.001
                seeds.extend((middle+normal, middle-normal))
        for point in seeds:
            point = np.asarray(point)
            if np.any(point <= 0) or np.any(point >= 1):
                continue
            distance = math.inf
            for a, b in segments:
                d = b-a
                t = np.divide(np.sum((point-a)*d, axis=1), np.sum(d*d, axis=1),
                              out=np.zeros(len(a)), where=np.sum(d*d, axis=1) > 0)
                distance = min(distance, float(np.linalg.norm(point-(a+np.clip(t, 0, 1)[:, None]*d), axis=1).min()))
            if distance < 1e-4:
                continue
            current = any(any(kind == 0 and _inside(point, p) for kind, p in domain) and not any(
                kind == 1 and _inside(point, p) for kind, p in domain) for domain in domains)
            exteriors = [p for kind, p in trims if kind == 2]
            cached = (not exteriors or any(_inside(point, p) for p in exteriors)) and not any(
                kind == 1 and _inside(point, p) for kind, p in trims)
            if current != cached:
                raise ValueError('当前修剪缓存与 CurveSheet 面域不一致，请先更新实体拓扑')


def triangulate(sheet, prepared, budget):
    from . import tpms_manufacturing_tessellate as tess
    settings, metric = prepared['settings'], tess.world_metric(prepared)
    tolerance = settings['position_tolerance_mm']
    faces_by_id = {f['id']: f for f in sheet['faces']}
    edges = {e['id']: e for e in sheet['edges']}
    vertices = {v['id']: np.asarray(v['co']) for v in sheet['vertices']}
    shared, seam_error, chord_error = {}, 0.0, 0.0
    used_curves = {e['curve'] for e in edges.values()}
    for curve in sheet['curves']:
        if curve['id'] not in used_curves:
            continue
        budget.check()
        ea, eb = (edges.get(curve[key]) for key in ('coedge_a', 'coedge_b'))
        if ea is None or eb is None or ea['partner'] != eb['id'] or ea['curve'] != curve['id']:
            raise ValueError('修剪曲线没有成对的共同边')
        uv_a, uv_b = (np.asarray(curve[key], dtype=float).reshape(-1, 2) for key in ('uv_a', 'uv_b'))
        if len(uv_a) < 2 or len(uv_a) != len(uv_b) or not np.isfinite(uv_a).all() or not np.isfinite(uv_b).all():
            raise ValueError('修剪共同边缺少两侧 UV 参数')
        splines = [sheet['splines'][faces_by_id[e['face']]['spline']] for e in (ea, eb)]
        pa, pb = evaluate(splines[0], uv_a)[0], evaluate(splines[1], uv_b)[0]
        gap = np.linalg.norm((pa-pb)@metric, axis=1)
        if gap.max() > tolerance*.25:
            raise ValueError('当前修剪共同边与两侧曲面的间隙超过位置预算')
        seam_error = max(seam_error, float(gap.max()))
        samples = []
        positions = (pa+pb)*.5
        # Simplify only inside ONE native shared curve. Native intersection
        # caches contain almost-collinear float samples; preserving their UV
        # jitter creates sliver triangles after Float32 storage. Both pcurves
        # and both surface images must meet the explicit sampling allowance.
        retained = {0, len(positions)-1}
        pending = [(0, len(positions)-1)]
        while pending:
            first, last = pending.pop()
            if last-first < 2:
                continue
            chord = (positions[last]-positions[first])@metric
            length2 = float(chord@chord)
            if length2 < 1e-28:
                middle = (first+last)//2
            else:
                weights = np.clip(((positions[first+1:last]-positions[first])@metric)@chord/length2, 0, 1)
                qa = uv_a[first]+weights[:, None]*(uv_a[last]-uv_a[first])
                qb = uv_b[first]+weights[:, None]*(uv_b[last]-uv_b[first])
                straight = positions[first]+weights[:, None]*(positions[last]-positions[first])
                error = np.maximum.reduce([np.linalg.norm((value-straight)@metric, axis=1) for value in
                    (positions[first+1:last], evaluate(splines[0], qa)[0], evaluate(splines[1], qb)[0])])
                if error.max() <= tolerance*.01 and np.all(np.diff(weights) >= 0):
                    chord_error = max(chord_error, float(error.max()))
                    continue
                middle = first+1+int(np.argmax(error))
            retained.add(middle)
            pending.extend(((first, middle), (middle, last)))
        selected = sorted(retained)
        uv_a, uv_b, positions = uv_a[selected], uv_b[selected], positions[selected]

        def subdivide(a0, b0, p0, a1, b1, p1, depth):
            nonlocal seam_error, chord_error
            budget.check(len(samples))
            tangent = (p1-p0)@metric
            length = float(np.linalg.norm(tangent))
            if length < 1e-14:
                raise ValueError('共同边存在零长度样本，不能以焊接修复')
            am, bm, pm, residual = _seam_mid(splines, (a0+a1)*.5, (b0+b1)*.5,
                                             (p0+p1)*.5, tangent/length, metric, tolerance*.01)
            error = float(np.linalg.norm((pm-(p0+p1)*.5)@metric))
            if error > tolerance*.2 or length > settings['max_edge_mm']*.8:
                if depth >= settings['max_depth']:
                    raise ValueError('修剪共同边在细分上限内不能满足制造目标')
                subdivide(a0, b0, p0, am, bm, pm, depth+1)
                subdivide(am, bm, pm, a1, b1, p1, depth+1)
            else:
                samples.append((a0, b0, p0))
                seam_error, chord_error = max(seam_error, residual), max(chord_error, error)

        for i in range(len(uv_a)-1):
            # A repeated cache point is skipped only when BOTH UV parameters
            # and the spatial point are identical, never by spatial proximity.
            if np.array_equal(uv_a[i], uv_a[i+1]) and np.array_equal(uv_b[i], uv_b[i+1]):
                continue
            subdivide(uv_a[i], uv_b[i], positions[i], uv_a[i+1], uv_b[i+1], positions[i+1], 0)
        samples.append((uv_a[-1], uv_b[-1], positions[-1]))
        if len(samples) < 2:
            raise ValueError('共同边采样为空')
        # Endpoints are shared by native vertex ID, not a nearest-point weld.
        for i, identity in ((0, curve['a']), (-1, curve['b'])):
            value = vertices.get(identity)
            if value is None or np.linalg.norm((value-samples[i][2])@metric) > tolerance*.25:
                raise ValueError('共同边与实体端点身份/位置不一致')
            a, b, _p = samples[i]
            samples[i] = a, b, value
        shared[curve['id']] = (curve, samples)

    _validate_domains(sheet, shared, edges, budget)
    points, keys, triangles, owners = [], {}, [], []
    worst_position, worst_normal, max_depth_used = 0.0, 0.0, 0
    by_loop = defaultdict(list)
    for edge in edges.values():
        by_loop[edge['loop']].append(edge)
    for face_index, face in enumerate(sheet['faces']):
        budget.check(len(triangles))
        spline = sheet['splines'][face['spline']]
        coordinates, boundary_indices, boundary_points, loops, constraints = [], {}, {}, [], []
        for loop in (l for l in sheet['loops'] if l['face'] == face['id']):
            walk = []
            for edge in sorted(by_loop[loop['id']], key=lambda e: e['order']):
                curve, samples = shared[edge['curve']]
                slot = 0 if curve['coedge_a'] == edge['id'] else 1
                indexed = list(enumerate(samples))
                if edge['reversed']:
                    indexed.reverse()
                for j, sample in indexed[:-1]:
                    if j == 0:
                        key = ('V', curve['a'])
                    elif j == len(samples)-1:
                        key = ('V', curve['b'])
                    else:
                        key = ('C', curve['id'], j)
                    index = len(coordinates)
                    coordinates.append(sample[slot])
                    boundary_indices[index] = key
                    boundary_points[index] = sample[2]
                    walk.append(index)
            if len(walk) < 3:
                raise ValueError('修剪面环少于三个参数点')
            loops.append((loop['kind'], walk))
            constraints.extend((walk[i], walk[(i+1) % len(walk)]) for i in range(len(walk)))
        polygons = [(kind, np.asarray(coordinates)[indices]) for kind, indices in loops]

        def in_domain(uv):
            return any(kind == 0 and _inside(uv, poly) for kind, poly in polygons) and not any(
                kind == 1 and _inside(uv, poly) for kind, poly in polygons)

        for depth in range(settings['max_depth']+1):
            budget.check(len(triangles)+2*len(coordinates))
            uv_out, _edges, rows, orig, _oe, _of = delaunay_2d_cdt(
                [Vector(p) for p in coordinates], constraints, [walk for kind, walk in loops if kind == 0], 1, 1e-7, True)
            # Use CDT's explicit inside-face mode: centroid filtering alone can
            # misclassify a Float32 sliver just outside a nearly straight edge.
            uvs = np.asarray(uv_out)
            rows = np.asarray([row for row in rows if in_domain(uvs[row].mean(axis=0))], dtype=np.int32)
            if not len(rows):
                raise ValueError('修剪面域三角化为空')
            values, _du, _dv = evaluate(spline, uvs)
            global_keys = []
            for index, original in enumerate(orig):
                boundary = [i for i in original if i in boundary_indices]
                if len({boundary_indices[i] for i in boundary}) > 1:
                    raise ValueError('修剪参数域出现不同共同边顶点合并')
                if boundary:
                    values[index] = boundary_points[boundary[0]]
                    global_keys.append(boundary_indices[boundary[0]])
                else:
                    global_keys.append(('F', face['id'], float(uvs[index, 0]), float(uvs[index, 1])))
            values = values.astype(np.float32).astype(float)
            rows = _condition_triangles(uvs, rows, values@metric)
            # CDT's UV orientation is positive; orient by the current face sense.
            if face['sense'] < 0:
                rows = rows[:, ::-1]
            tri_uv, tri_pos = uvs[rows], values[rows]
            normals = tess.triangle_normals(values@metric, rows)
            errors, angles = np.zeros(len(rows)), np.zeros(len(rows))
            for bary in ((1/3,)*3, (.6, .2, .2), (.2, .6, .2), (.2, .2, .6),
                         (.5, .5, 0), (.5, 0, .5), (0, .5, .5)):
                q = np.einsum('i,tij->tj', bary, tri_uv)
                actual, du, dv = evaluate(spline, q)
                interpolated = np.einsum('i,tij->tj', bary, tri_pos)
                errors = np.maximum(errors, np.linalg.norm((actual-interpolated)@metric, axis=1))
                n = np.cross(du@metric, dv@metric)*face['sense']
                lengths = np.linalg.norm(n, axis=1)
                if np.any(lengths <= 1e-30):
                    raise ValueError('修剪面存在退化微分法向')
                dots = np.einsum('ij,ij->i', n/lengths[:, None], normals)
                angles = np.maximum(angles, np.degrees(np.arccos(np.clip(dots, -1, 1))))
            longest = np.max(np.stack([np.linalg.norm((tri_pos[:, a]-tri_pos[:, b])@metric, axis=1)
                                      for a, b in ((0, 1), (1, 2), (2, 0))]), axis=0)
            failed = (errors+seam_error+chord_error > tolerance*.95) | (angles > settings['normal_tolerance_degrees']*.9) | (
                longest > settings['max_edge_mm'])
            if not failed.any():
                worst_position = max(worst_position, float(errors.max()))
                worst_normal = max(worst_normal, float(angles.max()))
                max_depth_used = max(max_depth_used, depth)
                break
            if depth == settings['max_depth']:
                raise ValueError(f"修剪面 {face['id']} 在细分上限内不能满足目标："
                                 f"位置 {errors.max():.6g} mm，法向 {angles.max():.6g}°，边长 {longest.max():.6g} mm")
            coordinates.extend(tri_uv[failed].mean(axis=1))
            for a, b in ((0, 1), (1, 2), (2, 0)):
                long = np.linalg.norm((tri_pos[:, a]-tri_pos[:, b])@metric, axis=1) > settings['max_edge_mm']
                coordinates.extend((tri_uv[long, a]+tri_uv[long, b])*.5)
        original_to_output = {identity: index for index, originals in enumerate(orig) for identity in originals}
        edge_counts = defaultdict(int)
        for row in rows:
            for a, b in zip(row, np.roll(row, -1)):
                edge_counts[tuple(sorted((int(a), int(b))))] += 1
        for a, b in constraints:
            if (a not in original_to_output or b not in original_to_output or edge_counts[tuple(sorted(
                    (original_to_output[a], original_to_output[b])))] != 1):
                raise ValueError('修剪三角化未完整保留当前共同边/孔洞约束')
        local_to_global = {}
        for index in np.unique(rows):
            key = global_keys[index]
            if key not in keys:
                keys[key] = len(points)
                points.append(values[index])
            elif np.linalg.norm((points[keys[key]]-values[index])@metric) > tolerance*.25:
                raise ValueError('修剪共同端点发布位置不一致')
            local_to_global[index] = keys[key]
        triangles.extend(tuple(local_to_global[i] for i in row) for row in rows)
        owners.extend([face_index]*len(rows))
    budget.check(len(triangles))
    worst_position += seam_error+chord_error
    points, triangles = np.asarray(points), np.asarray(triangles, dtype=np.int32)
    return points, triangles, np.asarray(owners, dtype=np.int32), {
        'reference': 'CURRENT_TRIMMED_RATIONAL_CURVESHEET', 'precision_kind': 'SAMPLED_ESTIMATE',
        'position_bound_mm': worst_position, 'normal_bound_degrees': worst_normal,
        'position_error_estimate_mm': worst_position, 'normal_error_estimate_degrees': worst_normal,
        'shared_surface_gap_mm': seam_error, 'shared_chord_error_estimate_mm': chord_error,
        'max_edge_mm': tess.max_edge(points@metric, triangles), 'patches': len(sheet['faces']),
        'shared_edges': len(shared), 'max_refinement_round': max_depth_used,
        'samples_per_triangle': 7, 'continuous_error_certified': False,
        'position_method': 'INDEPENDENT_UV_TRIANGLE_SAMPLES', 'proximity_welding': False,
        'trim_domain': 'CURRENT_SHARED_COEDGE_LOOPS', 'intersection_refinement': 'COUPLED_SURFACE_NEWTON'}
