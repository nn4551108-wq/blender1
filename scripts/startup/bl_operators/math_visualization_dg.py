# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Differential geometry workflows for formula, NURBS, implicit and mesh surfaces."""

import json
import hashlib
import math
import time
import uuid

import bpy
import blf
import gpu
from bpy.props import EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import GizmoGroup, Operator, Panel
from mathutils import Matrix, Quaternion, Vector, geometry
from mathutils.kdtree import KDTree
from mathutils.bvhtree import BVHTree
from bpy_extras.view3d_utils import location_3d_to_region_2d
from gpu_extras.batch import batch_for_shader

from . import math_visualization as mv


_SECOND_DERIVATIVE_SOURCE = "finite_difference_of_analytic_jacobian"
_INTEGRATION_STEP_LIMIT = 4096
_INTEGRATION_SAMPLE_LIMIT = 262144
_ENUM_ITEMS_CACHE = {}


def _retain_enum_items(items):
    # RNA may still reference strings returned by an earlier callback invocation.
    return [_ENUM_ITEMS_CACHE.setdefault(item, item) for item in items]


def _surface_source_items(_self, _context):
    items = [(obj.name, obj.name, f"{obj.type} DG surface source")
            for obj in bpy.data.objects
            if obj.type in {'MESH', 'SURFACE'} and
            (obj.type == 'MESH' or len(obj.data.splines) > 0)] or [("", "", "No surface objects")]
    return _retain_enum_items(items)


def _path_result_items(_self, _context):
    items = [(obj.name, obj.name, f"{obj.get('math_dg_source_object', 'DG path')} · path result")
            for obj in bpy.data.objects if "math_dg_path_result" in obj] or [
                ("", "", "No saved DG paths")]
    return _retain_enum_items(items)


def _surface_coordinates(definition, uv):
    if definition["mode"] == "FUNCTION_SURFACE":
        return {"x": uv[0], "y": uv[1]}
    return {"u": uv[0], "v": uv[1]}


def _surface_domain(definition, axis):
    if definition.get("_nurbs_object") is not None:
        return 0.0, 1.0
    prefix = "u" if axis == 0 else "v"
    return definition[prefix + "_min"], definition[prefix + "_max"]


def _path_surface_definition(source, spline_index=0):
    if source.type == 'MESH' and "math_plot_definition" not in source:
        return {"mode": "POLYGON_MESH", "_mesh_object": source,
                "_periodic_u": False, "_periodic_v": False}
    definition = (mv._current_math_definition(source) if "math_plot_definition" in source else
                  {"mode": "PARAMETRIC_SURFACE", "u_min": 0.0, "u_max": 1.0,
                   "v_min": 0.0, "v_max": 1.0})
    if source.type == 'SURFACE':
        definition["_nurbs_object"] = source
        definition["_nurbs_spline"] = int(spline_index)
        try:
            spline = source.data.splines[int(spline_index)]
            definition["_periodic_u"] = bool(spline.use_cyclic_u)
            definition["_periodic_v"] = bool(spline.use_cyclic_v)
        except (IndexError, AttributeError):
            definition["_periodic_u"] = False
            definition["_periodic_v"] = False
    else:
        definition["_formula_object"] = source
        definition["_periodic_u"] = bool(source.get("math_plot_periodic_u", False))
        definition["_periodic_v"] = bool(source.get("math_plot_periodic_v", False))
    return definition


def _wrap_surface_uv(definition, uv):
    wrapped = list(uv)
    for axis, key in enumerate(("_periodic_u", "_periodic_v")):
        if definition.get(key):
            lower, upper = _surface_domain(definition, axis)
            span = upper - lower
            if span > 0.0:
                wrapped[axis] = lower + ((wrapped[axis] - lower) % span)
    return tuple(wrapped)


def _surface_dg(definition, uv):
    uv = _wrap_surface_uv(definition, uv)
    cache = definition.get('_dg_query_cache')
    key = tuple(float(value) for value in uv)
    if cache is not None and key in cache:
        return cache[key]
    result = _surface_dg_uncached(definition, uv)
    if cache is not None:
        if len(cache) >= 8192:
            cache.clear()
        cache[key] = result
    return result


def _surface_dg_uncached(definition, uv):
    source = definition.get("_nurbs_object")
    if source is not None:
        result = query_surface_dg(
            source, coordinates=_wrap_surface_uv(definition, uv),
            spline=int(definition.get("_nurbs_spline", 0)))
        return {
            "point": tuple(result["point"]), "du": tuple(result["du"]),
            "dv": tuple(result["dv"]), "normal": tuple(result["normal"]),
            "area_element": float(result["area_element"]),
            "first_fundamental_form": result["first_fundamental_form"],
            "second_fundamental_form": result["second_fundamental_form"],
            "second_derivatives": result["second_derivatives"],
            "gaussian_curvature": float(result["gaussian_curvature"]),
            "mean_curvature": float(result["mean_curvature"]),
            "principal_curvatures": tuple(result["principal_curvatures"]),
            "principal_directions": tuple(result["principal_directions"]),
            "derivative_source": "native_cpp_nurbs",
            "second_derivative_source": "native_cpp_nurbs",
            "second_derivative_error_estimate": 0.0,
            "curvature_error_estimate": 0.0,
        }
    coordinates = _wrap_surface_uv(definition, uv)
    if definition.get("_formula_object") is not None:
        return query_surface_dg(definition["_formula_object"], coordinates=coordinates,
                                _definition=definition)
    return mv.evaluate_surface_differential_geometry(
        definition, _surface_coordinates(definition, coordinates), second_order=True,
        _prepared=definition.get('_dg_prepared'))


def _picked_formula_surface_seed(source, definition):
    """Use a current viewport U/V pick, falling back to the domain midpoint."""
    default = (0.5 * (definition["u_min"] + definition["u_max"]),
               0.5 * (definition["v_min"] + definition["v_max"]))
    if source.get("math_plot_picked_parameter_name") != "u,v":
        return default
    source_id = source.get("math_plot_id", "")
    picked_source_id = source.get("math_plot_picked_source_id")
    if picked_source_id is not None and picked_source_id != source_id:
        return default
    try:
        u, v = float(source["math_plot_picked_u"]), float(source["math_plot_picked_v"])
    except (KeyError, TypeError, ValueError):
        return default
    if (not math.isfinite(u) or not math.isfinite(v) or
            not definition["u_min"] <= u <= definition["u_max"] or
            not definition["v_min"] <= v <= definition["v_max"]):
        return default
    return u, v


def _metric_inner(coeff_a, coeff_b, metric):
    return (metric["E"] * coeff_a[0] * coeff_b[0] +
            metric["F"] * (coeff_a[0] * coeff_b[1] + coeff_a[1] * coeff_b[0]) +
            metric["G"] * coeff_a[1] * coeff_b[1])


def _normalize_coefficients(coefficients, metric):
    length = math.sqrt(max(0.0, _metric_inner(coefficients, coefficients, metric)))
    if not math.isfinite(length) or length <= 1.0e-12:
        raise mv.MathPlotError("切向方向退化或未定义")
    return tuple(value / length for value in coefficients)


def _world_direction_to_parameters(direction, dg):
    vector = tuple(float(value) for value in direction)
    if len(vector) != 3 or not all(math.isfinite(value) for value in vector):
        raise mv.MathPlotError("初始方向必须由三个有限数字组成")
    du, dv = dg["du"], dg["dv"]
    metric = dg["first_fundamental_form"]
    determinant = metric["E"] * metric["G"] - metric["F"] ** 2
    if determinant <= 1.0e-24:
        raise mv.MathPlotError("曲面切平面参数化退化")
    first, second = mv._vector_dot(vector, du), mv._vector_dot(vector, dv)
    return _normalize_coefficients(((metric["G"] * first - metric["F"] * second) / determinant,
                                    (metric["E"] * second - metric["F"] * first) / determinant), metric)


def _principal_parameters(dg, index):
    direction = dg["principal_directions"][index]
    if direction is None:
        raise mv.MathPlotError("脐点或退化点处主方向不唯一")
    return _world_direction_to_parameters(direction, dg)


def _asymptotic_parameters(dg, branch):
    second = dg["second_fundamental_form"]
    e, f, g = second["e"], second["f"], second["g"]
    discriminant = f * f - e * g
    scale = max(1.0, abs(e), abs(f), abs(g))
    if discriminant < -1.0e-10 * scale * scale:
        raise mv.MathPlotError("此区域没有实渐近方向（局部为椭圆型）")
    root = math.sqrt(max(0.0, discriminant))
    if abs(g) > 1.0e-12 * scale:
        coefficients = ((1.0, (-f - root) / g), (1.0, (-f + root) / g))
    elif abs(f) > 1.0e-12 * scale:
        coefficients = ((1.0, -e / (2.0 * f)), (0.0, 1.0))
    elif abs(e) <= 1.0e-12 * scale:
        raise mv.MathPlotError("曲面在此处退化，渐近方向不唯一")
    else:
        coefficients = ((0.0, 1.0), (0.0, 1.0))
    return _normalize_coefficients(coefficients[branch], dg["first_fundamental_form"])


def _align_direction(direction, reference, metric):
    if reference is not None and _metric_inner(direction, reference, metric) < 0.0:
        return (-direction[0], -direction[1])
    return direction


def _stream_rhs(definition, uv, kind, branch, reference):
    dg = _surface_dg(definition, uv)
    direction = (_principal_parameters(dg, branch) if kind == "PRINCIPAL" else
                 _asymptotic_parameters(dg, branch))
    return _align_direction(direction, reference, dg["first_fundamental_form"]), dg


def _stream_rk4(definition, uv, step, kind, branch, reference):
    def rhs(point):
        return _stream_rhs(definition, point, kind, branch, reference)[0]

    k1 = rhs(uv)
    q2 = tuple(uv[index] + step * k1[index] * 0.5 for index in range(2))
    k2 = rhs(q2)
    q3 = tuple(uv[index] + step * k2[index] * 0.5 for index in range(2))
    k3 = rhs(q3)
    q4 = tuple(uv[index] + step * k3[index] for index in range(2))
    k4 = rhs(q4)
    return tuple(uv[index] + step * (k1[index] + 2.0 * k2[index] + 2.0 * k3[index] + k4[index]) / 6.0
                 for index in range(2))


def _christoffel_symbols(dg):
    metric = dg["first_fundamental_form"]
    determinant = metric["E"] * metric["G"] - metric["F"] ** 2
    if determinant <= 1.0e-24:
        raise mv.MathPlotError("第一基本形式退化，测地线积分停止")
    inverse = ((metric["G"] / determinant, -metric["F"] / determinant),
               (-metric["F"] / determinant, metric["E"] / determinant))
    basis = (dg["du"], dg["dv"])
    second = dg["second_derivatives"]
    second_vectors = ((second["uu"], second["uv"]), (second["uv"], second["vv"]))
    symbols = [[[0.0, 0.0] for _j in range(2)] for _k in range(2)]
    for k in range(2):
        for i in range(2):
            for j in range(2):
                for ell in range(2):
                    symbols[k][i][j] += inverse[k][ell] * mv._vector_dot(
                        second_vectors[i][j], basis[ell])
    return symbols


def _geodesic_rhs(definition, state):
    uv = state[:2]
    tangent = state[2:]
    dg = _surface_dg(definition, uv)
    symbols = _christoffel_symbols(dg)
    acceleration = []
    for k in range(2):
        acceleration.append(-sum(symbols[k][i][j] * tangent[i] * tangent[j]
                                 for i in range(2) for j in range(2)))
    return tuple(tangent) + tuple(acceleration), dg


def _geodesic_rk4(definition, state, step):
    k1 = _geodesic_rhs(definition, state)[0]
    s2 = tuple(state[i] + step * k1[i] * 0.5 for i in range(4))
    k2 = _geodesic_rhs(definition, s2)[0]
    s3 = tuple(state[i] + step * k2[i] * 0.5 for i in range(4))
    k3 = _geodesic_rhs(definition, s3)[0]
    s4 = tuple(state[i] + step * k3[i] for i in range(4))
    k4 = _geodesic_rhs(definition, s4)[0]
    return tuple(state[i] + step * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) / 6.0
                 for i in range(4))


def _inside_domain(definition, uv):
    u_min, u_max = _surface_domain(definition, 0)
    v_min, v_max = _surface_domain(definition, 1)
    return ((definition.get("_periodic_u") or u_min <= uv[0] <= u_max) and
            (definition.get("_periodic_v") or v_min <= uv[1] <= v_max))


def _trace_surface_branch_steps(definition, seed, mode, branch, *, step, tolerance, max_steps,
                          initial_direction=None, direction_sign=1.0):
    dg0 = _surface_dg(definition, seed)
    if mode == "GEODESIC":
        tangent = _world_direction_to_parameters(initial_direction, dg0)
        tangent = tuple(value * direction_sign for value in tangent)
        state = tuple(seed) + tangent
        initial_field = tangent
    else:
        initial_field, _ = _stream_rhs(definition, seed, mode, branch, None)
        initial_field = tuple(value * direction_sign for value in initial_field)
        state = tuple(seed)

    samples = [{"uv": _wrap_surface_uv(definition, seed), "point": dg0["point"],
                "normal": dg0["normal"],
                "principal_curvatures": list(dg0["principal_curvatures"]),
                "gaussian_curvature": dg0["gaussian_curvature"],
                "mean_curvature": dg0["mean_curvature"]}]
    current_step = float(step)
    chord_error = 0.0
    stop_reason = "step_limit"
    reference = initial_field
    for iteration in range(max_steps):
        yield {"iteration": iteration, "samples": len(samples)}
        if mode == "GEODESIC":
            signed_step = current_step
            try:
                full = _geodesic_rk4(definition, state, signed_step)
                half = _geodesic_rk4(definition, state, signed_step * 0.5)
                fine = _geodesic_rk4(definition, half, signed_step * 0.5)
            except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
                stop_reason = "singularity_or_boundary"
                break
            point_full, point_fine = full[:2], fine[:2]
        else:
            signed_step = current_step
            try:
                full = _stream_rk4(definition, state, signed_step, mode, branch, reference)
                half = _stream_rk4(definition, state, signed_step * 0.5, mode, branch, reference)
                fine = _stream_rk4(definition, half, signed_step * 0.5, mode, branch, reference)
            except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
                stop_reason = "singularity_or_boundary"
                break
            point_full, point_fine = full, fine
        error = math.hypot(point_full[0] - point_fine[0], point_full[1] - point_fine[1])
        if not _inside_domain(definition, point_fine):
            stop_reason = "parameter_boundary"
            break
        try:
            next_dg = _surface_dg(definition, point_fine)
        except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
            stop_reason = "singularity_or_boundary"
            break
        world_a = samples[-1]["point"]
        world_b = next_dg["point"]
        world_chord = mv._point_distance(world_a, world_b)
        chord_error = max(chord_error, error * max(mv._vector_length(next_dg["du"]),
                                                    mv._vector_length(next_dg["dv"])))
        if error > tolerance and current_step > step * 1.0e-4:
            current_step *= max(0.25, min(0.8, 0.8 * math.sqrt(tolerance / error)))
            continue
        samples.append({"uv": _wrap_surface_uv(definition, point_fine),
                        "point": next_dg["point"], "normal": next_dg["normal"],
                        "principal_curvatures": list(next_dg["principal_curvatures"]),
                        "gaussian_curvature": next_dg["gaussian_curvature"],
                        "mean_curvature": next_dg["mean_curvature"]})
        state = fine if mode == "GEODESIC" else point_fine
        if mode != "GEODESIC":
            reference, _ = _stream_rhs(definition, point_fine, mode, branch, reference)
        if world_chord <= max(1.0e-12, step * 1.0e-8):
            stop_reason = "stagnation"
            break
        if len(samples) > 8 and mv._point_distance(samples[0]["point"], next_dg["point"]) < step * 0.35:
            stop_reason = "closed_loop"
            break
        if error < tolerance * 0.1:
            current_step = min(step, current_step * 1.35)
        if iteration + 1 == max_steps:
            stop_reason = "step_limit"

    return {"samples": samples, "stop_reason": stop_reason, "estimated_error": chord_error,
            "length": sum(mv._point_distance(first["point"], second["point"])
                          for first, second in zip(samples, samples[1:]))}


def _implicit_project(definition, point, *, iterations=8):
    prepared = definition.get('_dg_prepared')
    if prepared is None:
        prepared = mv._compile_definition(mv.migrate_definition(definition))
    physical = Vector(point)
    length_scale = prepared["length_scale"]
    raw = tuple(value / length_scale for value in physical)
    parameters = prepared["parameters"]
    expression = prepared["compiled"]["F"]

    def value_at(raw_point):
        value = float(mv.evaluate_expression(expression, {
            **parameters, "x": raw_point[0], "y": raw_point[1], "z": raw_point[2]}))
        return value - prepared["level"]

    for _iteration in range(iterations):
        residual = value_at(raw)
        if abs(residual) <= 1.0e-9:
            break
        h = max(1.0e-6, max(abs(value) for value in raw) * 1.0e-6)
        gradient = []
        for axis in range(3):
            plus = list(raw)
            minus = list(raw)
            plus[axis] += h
            minus[axis] -= h
            gradient.append((value_at(plus) - value_at(minus)) / (2.0 * h))
        magnitude_sq = sum(value * value for value in gradient)
        if magnitude_sq <= 1.0e-24 or not math.isfinite(magnitude_sq):
            raise mv.MathPlotError("隐式曲面投影遇到梯度奇点")
        raw = tuple(raw[index] - residual * gradient[index] / magnitude_sq for index in range(3))
    return Vector(tuple(value * length_scale for value in raw))


def _query_implicit_path_dg(definition, point):
    source = definition.get('_formula_object')
    return (query_surface_dg(source, point=point, _definition=definition) if source is not None else
            _implicit_surface_dg(definition, point))


def _implicit_rhs(definition, state, mode, branch, reference):
    point = Vector(state[:3])
    dg = _query_implicit_path_dg(definition, point)
    normal = Vector(dg["normal"])
    if mode == "GEODESIC":
        tangent = Vector(state[3:])
        tangent -= normal * tangent.dot(normal)
        tangent = _safe_normalized(tangent, "测地线切向在隐式曲面上退化")
        directions = dg["principal_directions"]
        k1, k2 = dg["principal_curvatures"]
        if abs(k1 - k2) <= 1.0e-8 * max(1.0, abs(k1), abs(k2)):
            normal_curvature = 0.5 * (k1 + k2)
        elif directions[0] is None or directions[1] is None:
            raise mv.MathPlotError("奇异点处无法确定测地线法曲率")
        else:
            principal_1, principal_2 = Vector(directions[0]), Vector(directions[1])
            normal_curvature = k1 * tangent.dot(principal_1) ** 2 + k2 * tangent.dot(principal_2) ** 2
        return tuple(tangent) + tuple(normal * normal_curvature), dg
    directions = dg["principal_directions"]
    curvatures = dg["principal_curvatures"]
    if mode == "PRINCIPAL" and abs(curvatures[0] - curvatures[1]) <= \
            1.0e-8 * max(1.0, abs(curvatures[0]), abs(curvatures[1])):
        raise mv.MathPlotError("隐式曲面脐点处主方向不唯一")
    if directions[0] is None or directions[1] is None:
        raise mv.MathPlotError("脐点处主方向不唯一")
    first, second = Vector(directions[0]), Vector(directions[1])
    if mode == "PRINCIPAL":
        direction = (first, second)[branch]
    else:
        k1, k2 = curvatures
        scale = max(1.0, abs(k1), abs(k2))
        if k1 * k2 > 1.0e-10 * scale * scale:
            raise mv.MathPlotError("此区域没有实渐近方向")
        if abs(k1) <= 1.0e-10 * scale:
            direction = first
        elif abs(k2) <= 1.0e-10 * scale:
            direction = second
        else:
            denominator = k1 - k2
            if abs(denominator) <= 1.0e-12 * scale:
                raise mv.MathPlotError("此处渐近方向未定义")
            c1 = math.sqrt(max(0.0, -k2 / denominator))
            c2 = math.sqrt(max(0.0, k1 / denominator)) * (-1.0 if branch else 1.0)
            direction = first * c1 + second * c2
    direction = _safe_normalized(direction, "隐式曲面方向场退化")
    if reference is not None and direction.dot(Vector(reference)) < 0.0:
        direction.negate()
    return tuple(direction), dg


def _implicit_rk4(definition, state, step, mode, branch, reference):
    def rhs(value):
        return _implicit_rhs(definition, value, mode, branch, reference)[0]

    k1 = rhs(state)
    s2 = tuple(state[index] + step * k1[index] * 0.5 for index in range(len(state)))
    k2 = rhs(s2)
    s3 = tuple(state[index] + step * k2[index] * 0.5 for index in range(len(state)))
    k3 = rhs(s3)
    s4 = tuple(state[index] + step * k3[index] for index in range(len(state)))
    k4 = rhs(s4)
    return tuple(state[index] + step * (k1[index] + 2.0 * k2[index] + 2.0 * k3[index] + k4[index]) / 6.0
                 for index in range(len(state)))


def _implicit_inside_domain(definition, point):
    length_scale = float(definition.get("length_scale", 1.0))
    return (definition["u_min"] * length_scale <= point[0] <= definition["u_max"] * length_scale and
            definition["v_min"] * length_scale <= point[1] <= definition["v_max"] * length_scale and
            definition["w_min"] * length_scale <= point[2] <= definition["w_max"] * length_scale)


def _trace_implicit_branch_steps(definition, seed, mode, branch, *, step, tolerance, max_steps,
                           direction=None, direction_sign=1.0):
    point = _implicit_project(definition, seed)
    dg0 = _query_implicit_path_dg(definition, point)
    if mode == "GEODESIC":
        tangent = Vector(direction)
        tangent -= Vector(dg0["normal"]) * tangent.dot(Vector(dg0["normal"]))
        tangent = _safe_normalized(tangent, "测地线初始方向在切平面上的投影为零") * direction_sign
        state = tuple(point) + tuple(tangent)
        reference = None
    else:
        field = Vector(_implicit_rhs(definition, point, mode, branch, None)[0])
        state = tuple(point)
        reference = field * direction_sign
    samples = [{"uv": list(point), "point": tuple(point), "normal": dg0["normal"],
                "principal_curvatures": list(dg0["principal_curvatures"]),
                "gaussian_curvature": dg0["gaussian_curvature"],
                "mean_curvature": dg0["mean_curvature"]}]
    current_step = float(step)
    stop_reason = "step_limit"
    estimated_error = 0.0
    for iteration in range(max_steps):
        yield {"iteration": iteration, "samples": len(samples)}
        try:
            full = _implicit_rk4(definition, state, current_step, mode, branch, reference)
            half = _implicit_rk4(definition, state, current_step * 0.5, mode, branch, reference)
            fine = _implicit_rk4(definition, half, current_step * 0.5, mode, branch, reference)
        except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
            stop_reason = "singularity_or_direction_failure"
            break
        error = mv._point_distance(full[:3], fine[:3])
        if not _implicit_inside_domain(definition, fine[:3]):
            stop_reason = "bounding_box_boundary"
            break
        try:
            next_point = _implicit_project(definition, fine[:3])
            next_dg = _query_implicit_path_dg(definition, next_point)
        except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
            stop_reason = "singularity_or_projection_failure"
            break
        if error > tolerance and current_step > step * 1.0e-4:
            current_step *= max(0.25, min(0.8, 0.8 * math.sqrt(tolerance / error)))
            continue
        estimated_error = max(estimated_error, error)
        samples.append({"uv": list(next_point), "point": tuple(next_point),
                        "normal": next_dg["normal"],
                        "principal_curvatures": list(next_dg["principal_curvatures"]),
                        "gaussian_curvature": next_dg["gaussian_curvature"],
                        "mean_curvature": next_dg["mean_curvature"]})
        if mode == "GEODESIC":
            normal = Vector(next_dg["normal"])
            tangent = Vector(fine[3:])
            tangent -= normal * tangent.dot(normal)
            tangent = _safe_normalized(tangent, "测地线切向退化")
            state = tuple(next_point) + tuple(tangent)
        else:
            state = tuple(next_point)
            reference = Vector(_implicit_rhs(definition, next_point, mode, branch, reference)[0])
        chord = mv._point_distance(samples[-2]["point"], samples[-1]["point"])
        if chord <= max(1.0e-12, step * 1.0e-8):
            stop_reason = "stagnation"
            break
        if len(samples) > 8 and mv._point_distance(samples[0]["point"], next_point) < step * 0.35:
            stop_reason = "closed_loop"
            break
        if error < tolerance * 0.1:
            current_step = min(step, current_step * 1.35)
        if iteration + 1 == max_steps:
            stop_reason = "step_limit"
    return {"samples": samples, "stop_reason": stop_reason,
            "estimated_error": estimated_error,
            "length": sum(mv._point_distance(first["point"], second["point"])
                          for first, second in zip(samples, samples[1:]))}


def _trace_implicit_surface_path_steps(definition, seed, mode, *, step, tolerance, max_steps,
                                 direction):
    branches = []
    if mode == "GEODESIC":
        branches = [
            (yield from _trace_implicit_branch_steps(
                definition, seed, mode, 0, step=step, tolerance=tolerance,
                max_steps=max_steps, direction=direction, direction_sign=-1.0)),
            (yield from _trace_implicit_branch_steps(
                definition, seed, mode, 0, step=step, tolerance=tolerance,
                max_steps=max_steps, direction=direction, direction_sign=1.0)),
        ]
    else:
        branch_count = 2 if mode in {"PRINCIPAL", "ASYMPTOTIC"} else 0
        if branch_count == 0:
            raise mv.MathPlotError("隐式曲面线积分类型无效")
        for branch in range(branch_count):
            backward = yield from _trace_implicit_branch_steps(
                definition, seed, mode, branch, step=step, tolerance=tolerance,
                max_steps=max_steps, direction_sign=-1.0)
            forward = yield from _trace_implicit_branch_steps(
                definition, seed, mode, branch, step=step, tolerance=tolerance,
                max_steps=max_steps, direction_sign=1.0)
            samples = list(reversed(backward["samples"][1:])) + forward["samples"]
            branches.append({"samples": samples,
                             "stop_reason": f"{backward['stop_reason']} / {forward['stop_reason']}",
                             "estimated_error": max(backward["estimated_error"],
                                                     forward["estimated_error"]),
                             "length": backward["length"] + forward["length"]})
    if mode == "GEODESIC":
        branches = [{**branch, "stop_reason": branch["stop_reason"]} for branch in branches]
    result = {"mode": mode, "seed": list(seed), "step": step, "tolerance": tolerance,
              "branches": [], "derivative_source": "finite_difference_field_gradient_hessian",
              "coordinate_space": "object_local", "periodic_axes": []}
    for branch in branches:
        samples = branch["samples"]
        if len(samples) < 2:
            raise mv.MathPlotError(f"隐式曲面路径未产生有效步进：{branch['stop_reason']}")
        frames = _parallel_transport_frames(samples)
        cumulative = [0.0]
        for first, second in zip(samples, samples[1:]):
            cumulative.append(cumulative[-1] + mv._point_distance(first["point"], second["point"]))
        total = cumulative[-1]
        curvature_profile, torsion_profile = _discrete_path_profiles(
            [sample["point"] for sample in samples])
        result["branches"].append({
            "uv": [sample["uv"] for sample in samples],
            "points": [list(sample["point"]) for sample in samples],
            "normals": [list(sample["normal"]) for sample in samples],
            "arc_length": cumulative,
            "arc_fraction": [value / total if total else 0.0 for value in cumulative],
            "principal_curvature_profile": [sample["principal_curvatures"] for sample in samples],
            "gaussian_curvature_profile": [sample["gaussian_curvature"] for sample in samples],
            "mean_curvature_profile": [sample["mean_curvature"] for sample in samples],
            "curvature_profile_estimate": curvature_profile,
            "torsion_profile_estimate": torsion_profile,
            "curve_profile_method": "discrete_arc_length_frenet_estimate",
            "parallel_frames": frames,
            "length_estimate": branch["length"],
            "chord_error_estimate": branch["estimated_error"],
            "stop_reason": branch["stop_reason"],
            "chord_to_path_ratio": (mv._point_distance(samples[0]["point"], samples[-1]["point"])
                                     / branch["length"] if branch["length"] else 0.0),
        })
    return _attach_geodesic_deviation(result)


def _triangle_barycentric(point, triangle_points):
    a, b, c = triangle_points
    edge_0, edge_1, offset = b - a, c - a, point - a
    d00, d01, d11 = edge_0.dot(edge_0), edge_0.dot(edge_1), edge_1.dot(edge_1)
    d20, d21 = offset.dot(edge_0), offset.dot(edge_1)
    denominator = d00 * d11 - d01 * d01
    if abs(denominator) <= 1.0e-20:
        return None
    second = (d11 * d20 - d01 * d21) / denominator
    third = (d00 * d21 - d01 * d20) / denominator
    return (1.0 - second - third, second, third)


def _mesh_triangle_points(obj, topology, triangle_index):
    return tuple(Vector(obj.data.vertices[index].co)
                 for index in topology["triangles"][triangle_index])


def _mesh_project_to_triangle_mesh(obj, topology, point):
    point = Vector(point)
    closest = None
    for triangle_index in range(len(topology["triangles"])):
        triangle_points = _mesh_triangle_points(obj, topology, triangle_index)
        projected = geometry.closest_point_on_tri(point, *triangle_points)
        distance = (projected - point).length_squared
        if closest is None or distance < closest[0]:
            closest = (distance, triangle_index, Vector(projected), triangle_points)
    if closest is None:
        raise mv.MathPlotError("网格没有可追踪的三角形")
    return closest[1], closest[2], closest[3]


def _mesh_direction_field(obj, topology, triangle_index, mode, family, cache):
    triangle = topology["triangles"][triangle_index]
    center = sum((Vector(obj.data.vertices[index].co) for index in triangle), Vector()) / 3.0
    vertex_index = min(triangle, key=lambda index:
                       (Vector(obj.data.vertices[index].co) - center).length_squared)
    if vertex_index not in cache:
        cache[vertex_index] = query_surface_dg(
            obj, vertex_index=vertex_index, neighborhood_rings=2, _topology=topology)
    dg = cache[vertex_index]
    if dg is None:
        raise mv.MathPlotError("网格此邻域无法拟合有效主方向")
    directions = dg["principal_directions"]
    k1, k2 = dg["principal_curvatures"]
    if mode == "PRINCIPAL":
        direction = directions[family]
        if direction is None:
            raise mv.MathPlotError("网格脐点处主方向不唯一")
        return Vector(direction), dg
    scale = max(1.0, abs(k1), abs(k2))
    if k1 * k2 > 1.0e-10 * scale * scale:
        raise mv.MathPlotError("网格此区域没有实渐近方向")
    if directions[0] is None or directions[1] is None:
        raise mv.MathPlotError("网格脐点处渐近方向不唯一")
    first, second = Vector(directions[0]), Vector(directions[1])
    if abs(k1) <= 1.0e-10 * scale:
        return first, dg
    if abs(k2) <= 1.0e-10 * scale:
        return second, dg
    denominator = k1 - k2
    if abs(denominator) <= 1.0e-12 * scale:
        raise mv.MathPlotError("网格此处渐近方向未定义")
    c1 = math.sqrt(max(0.0, -k2 / denominator))
    c2 = math.sqrt(max(0.0, k1 / denominator)) * (-1.0 if family else 1.0)
    return first * c1 + second * c2, dg


def _mesh_sample(obj, topology, triangle_index, point, normal, cache):
    triangle = topology["triangles"][triangle_index]
    triangle_points = _mesh_triangle_points(obj, topology, triangle_index)
    barycentric = _triangle_barycentric(point, triangle_points)
    vertex_index = triangle[max(range(3), key=lambda index: barycentric[index])]
    if vertex_index not in cache:
        try:
            cache[vertex_index] = query_surface_dg(
                obj, vertex_index=vertex_index, neighborhood_rings=2, _topology=topology)
        except mv.MathPlotError:
            cache[vertex_index] = None
    dg = cache[vertex_index]
    principal = dg["principal_curvatures"] if dg else (None, None)
    return {"uv": list(point), "point": tuple(point), "normal": tuple(normal),
            "principal_curvatures": list(principal),
            "gaussian_curvature": dg["gaussian_curvature"] if dg else None,
            "mean_curvature": dg["mean_curvature"] if dg else None,
            "vertex_index": vertex_index}


def _trace_mesh_branch_steps(obj, topology, seed, mode, family, *, step, max_steps,
                       direction, direction_sign, dg_cache):
    triangle_index, point, triangle_points = _mesh_project_to_triangle_mesh(obj, topology, seed)
    normal = _safe_normalized((triangle_points[1] - triangle_points[0]).cross(
        triangle_points[2] - triangle_points[0]), "网格三角形退化")
    if mode == "GEODESIC":
        tangent = Vector(direction)
    else:
        tangent, _dg = _mesh_direction_field(obj, topology, triangle_index, mode, family, dg_cache)
    tangent -= normal * tangent.dot(normal)
    tangent = _safe_normalized(tangent, "网格路径初始切向退化") * direction_sign
    samples = [_mesh_sample(obj, topology, triangle_index, point, normal, dg_cache)]
    stop_reason = "step_limit"
    length = 0.0

    for step_index in range(max_steps):
        yield {"iteration": step_index, "samples": len(samples)}
        remaining = step
        crossed = 0
        while remaining > max(1.0e-12, step * 1.0e-9):
            yield {"iteration": step_index, "samples": len(samples)}
            if len(samples) >= _INTEGRATION_SAMPLE_LIMIT:
                stop_reason = "sample_budget"
                break
            triangle = topology["triangles"][triangle_index]
            triangle_points = _mesh_triangle_points(obj, topology, triangle_index)
            barycentric = _triangle_barycentric(point, triangle_points)
            if barycentric is None:
                stop_reason = "degenerate_triangle"
                break
            shifted = _triangle_barycentric(point + tangent, triangle_points)
            if shifted is None:
                stop_reason = "degenerate_triangle"
                break
            derivatives = [shifted[index] - barycentric[index] for index in range(3)]
            exits = [(max(0.0, -barycentric[index] / derivative), index)
                     for index, derivative in enumerate(derivatives)
                     if derivative < -1.0e-12 and barycentric[index] >= -1.0e-7]
            if not exits:
                point += tangent * remaining
                length += remaining
                remaining = 0.0
                samples.append(_mesh_sample(obj, topology, triangle_index, point, normal, dg_cache))
                break
            exit_distance, opposite = min(exits)
            if exit_distance >= remaining - 1.0e-10:
                point += tangent * remaining
                length += remaining
                remaining = 0.0
                samples.append(_mesh_sample(obj, topology, triangle_index, point, normal, dg_cache))
                break
            exit_distance = max(0.0, exit_distance)
            point += tangent * exit_distance
            length += exit_distance
            remaining -= exit_distance
            if mv._point_distance(samples[-1]["point"], point) > max(1.0e-10, step * 1.0e-8):
                samples.append(_mesh_sample(obj, topology, triangle_index, point, normal, dg_cache))
            edge_vertices = tuple(sorted(triangle[index] for index in range(3) if index != opposite))
            adjacent = topology["edge_triangles"].get(edge_vertices, [])
            if len(adjacent) == 1:
                stop_reason = "mesh_boundary"
                remaining = 0.0
                break
            if len(adjacent) != 2:
                stop_reason = "nonmanifold_edge"
                remaining = 0.0
                break
            next_triangle_index = adjacent[0] if adjacent[1] == triangle_index else adjacent[1]
            next_points = _mesh_triangle_points(obj, topology, next_triangle_index)
            next_normal = _safe_normalized((next_points[1] - next_points[0]).cross(
                next_points[2] - next_points[0]), "相邻网格三角形退化")
            if normal.dot(next_normal) < 0.0:
                next_normal.negate()
            edge_a = Vector(obj.data.vertices[edge_vertices[0]].co)
            edge_b = Vector(obj.data.vertices[edge_vertices[1]].co)
            edge_axis = _safe_normalized(edge_b - edge_a, "网格共享边退化")
            angle = math.atan2(edge_axis.dot(normal.cross(next_normal)),
                               max(-1.0, min(1.0, normal.dot(next_normal))))
            tangent = Quaternion(edge_axis, angle) @ tangent
            tangent -= next_normal * tangent.dot(next_normal)
            if tangent.length <= 1.0e-12:
                stop_reason = "direction_failure"
                remaining = 0.0
                break
            tangent.normalize()
            if mode != "GEODESIC":
                field_direction, _dg = _mesh_direction_field(
                    obj, topology, next_triangle_index, mode, family, dg_cache)
                field_direction -= next_normal * field_direction.dot(next_normal)
                if field_direction.length <= 1.0e-12:
                    stop_reason = "direction_failure"
                    remaining = 0.0
                    break
                field_direction.normalize()
                if field_direction.dot(tangent) < 0.0:
                    field_direction.negate()
                tangent = field_direction
            triangle_index = next_triangle_index
            normal = next_normal
            crossed += 1
            if crossed > len(topology["triangles"]):
                stop_reason = "edge_walk_budget"
                remaining = 0.0
                break
        if stop_reason != "step_limit":
            break
        if len(samples) > 8 and mv._point_distance(samples[0]["point"], point) < step * 0.35:
            stop_reason = "closed_loop"
            break
        if step_index + 1 == max_steps:
            stop_reason = "step_limit"
    return {"samples": samples, "stop_reason": stop_reason, "length": length,
            "estimated_error": max((dg["error_estimate"] for dg in dg_cache.values() if dg), default=0.0)}


def _trace_mesh_surface_path_steps(obj, seed, mode, *, step, tolerance, max_steps, direction):
    if mode not in {"PRINCIPAL", "ASYMPTOTIC", "GEODESIC"}:
        raise mv.MathPlotError("普通网格路径仅支持主曲率线、渐近线和测地线")
    topology = _mesh_path_topology(obj)
    if not topology["triangles"]:
        raise mv.MathPlotError("网格没有有效三角面")
    triangle_index, projected_seed, _points = _mesh_project_to_triangle_mesh(obj, topology, seed)
    dg_cache = {}
    if mode == "GEODESIC":
        direction_vector = Vector(direction)
        triangle_points = _mesh_triangle_points(obj, topology, triangle_index)
        normal = _safe_normalized((triangle_points[1] - triangle_points[0]).cross(
            triangle_points[2] - triangle_points[0]), "网格三角形退化")
        direction_vector -= normal * direction_vector.dot(normal)
        _safe_normalized(direction_vector, "测地线初始方向在网格切平面上的投影为零")
        branch_specs = ((0, -1.0), (0, 1.0))
    else:
        branch_specs = tuple((family, sign) for family in range(2) for sign in (-1.0, 1.0))
    integrated = []
    for family, sign in branch_specs:
        branch = yield from _trace_mesh_branch_steps(
            obj, topology, projected_seed, mode, family, step=step, max_steps=max_steps,
            direction=direction, direction_sign=sign, dg_cache=dg_cache)
        integrated.append((family, sign, branch))
    branches = []
    if mode == "GEODESIC":
        branch_results = [item[2] for item in integrated]
    else:
        branch_results = []
        for family in range(2):
            backward = next(item[2] for item in integrated if item[0] == family and item[1] < 0.0)
            forward = next(item[2] for item in integrated if item[0] == family and item[1] > 0.0)
            combined = list(reversed(backward["samples"][1:])) + forward["samples"]
            branch_results.append({"samples": combined,
                                   "stop_reason": f"{backward['stop_reason']} / {forward['stop_reason']}",
                                   "estimated_error": max(backward["estimated_error"],
                                                           forward["estimated_error"]),
                                   "length": backward["length"] + forward["length"]})
    result = {"mode": mode, "seed": list(projected_seed), "step": step, "tolerance": tolerance,
              "branches": [], "derivative_source": "local_monge_fit_polyhedral_walk",
              "coordinate_space": "object_local", "periodic_axes": [], "source_type": "polygon_mesh",
              "error_control": "polyhedral_face_walk_with_fitted_piecewise_directions",
              "tolerance_applied": False}
    for branch in branch_results:
        samples = branch["samples"]
        if len(samples) < 2:
            raise mv.MathPlotError(f"网格路径没有产生有效步进：{branch['stop_reason']}")
        frames = _parallel_transport_frames(samples)
        cumulative = [0.0]
        for first, second in zip(samples, samples[1:]):
            cumulative.append(cumulative[-1] + mv._point_distance(first["point"], second["point"]))
        total = cumulative[-1]
        curvature, torsion = _discrete_path_profiles([sample["point"] for sample in samples])
        result["branches"].append({
            "uv": [sample["uv"] for sample in samples],
            "points": [list(sample["point"]) for sample in samples],
            "normals": [list(sample["normal"]) for sample in samples],
            "arc_length": cumulative,
            "arc_fraction": [value / total if total else 0.0 for value in cumulative],
            "principal_curvature_profile": [sample["principal_curvatures"] for sample in samples],
            "gaussian_curvature_profile": [sample["gaussian_curvature"] for sample in samples],
            "mean_curvature_profile": [sample["mean_curvature"] for sample in samples],
            "curvature_profile_estimate": curvature,
            "torsion_profile_estimate": torsion,
            "curve_profile_method": "discrete_arc_length_frenet_estimate",
            "parallel_frames": frames,
            "length_estimate": branch["length"],
            "chord_error_estimate": None,
            "path_error_estimate_status": "NOT_ESTIMATED_POLYHEDRAL_WALK",
            "curvature_error_estimate": branch["estimated_error"],
            "stop_reason": branch["stop_reason"],
            "chord_to_path_ratio": (mv._point_distance(samples[0]["point"], samples[-1]["point"])
                                     / branch["length"] if branch["length"] else 0.0),
        })
    return _attach_geodesic_deviation(result)


def _consume_path_steps(steps):
    while True:
        try:
            next(steps)
        except StopIteration as completed:
            return completed.value


def _trace_surface_path(definition, seed, mode, **settings):
    return _consume_path_steps(_trace_surface_path_steps(definition, seed, mode, **settings))


def _trace_surface_path_steps(definition, seed, mode, *, step=0.05, tolerance=1.0e-4,
                        max_steps=256, direction=(1.0, 0.0, 0.0), branch=0):
    definition = dict(definition)
    definition['_dg_query_cache'] = {}
    if definition.get('mode') != 'POLYGON_MESH' and definition.get('_nurbs_object') is None:
        definition['_dg_prepared'] = mv._compile_definition(definition)
    if mode not in {"PRINCIPAL", "ASYMPTOTIC", "GEODESIC"}:
        raise mv.MathPlotError("未知的曲面线积分类型")
    if step <= 0.0 or not math.isfinite(step) or tolerance <= 0.0 or not math.isfinite(tolerance):
        raise mv.MathPlotError("步长和误差容差必须为正的有限数")
    if not 1 <= max_steps <= _INTEGRATION_STEP_LIMIT:
        raise mv.MathPlotError(f"最大步数必须在 1 到 {_INTEGRATION_STEP_LIMIT} 之间")
    if definition.get("mode") == "IMPLICIT_SURFACE":
        if mode != "GEODESIC" and mode not in {"PRINCIPAL", "ASYMPTOTIC"}:
            raise mv.MathPlotError("隐式曲面线积分类型无效")
        if len(seed) != 3 or not all(math.isfinite(float(value)) for value in seed):
            raise mv.MathPlotError("隐式曲面种子需要三个有限 XYZ 坐标")
        return (yield from _trace_implicit_surface_path_steps(
            definition, seed, mode, step=step, tolerance=tolerance,
            max_steps=max_steps, direction=direction))
    if definition.get("mode") == "POLYGON_MESH":
        return (yield from _trace_mesh_surface_path_steps(
            definition["_mesh_object"], seed, mode, step=step, tolerance=tolerance,
            max_steps=max_steps, direction=direction))
    if not _inside_domain(definition, seed):
        raise mv.MathPlotError("种子参数超出曲面定义域")

    if mode == "GEODESIC":
        backward = yield from _trace_surface_branch_steps(definition, seed, mode, branch, step=step,
                                         tolerance=tolerance, max_steps=max_steps,
                                         initial_direction=direction, direction_sign=-1.0)
        forward = yield from _trace_surface_branch_steps(definition, seed, mode, branch, step=step,
                                        tolerance=tolerance, max_steps=max_steps,
                                        initial_direction=direction, direction_sign=1.0)
        branches = [backward, forward]
    else:
        branch_count = 2 if mode == "ASYMPTOTIC" else 1
        branches = []
        for branch_index in range(branch_count):
            backward = yield from _trace_surface_branch_steps(definition, seed, mode, branch_index, step=step,
                                             tolerance=tolerance, max_steps=max_steps,
                                             direction_sign=-1.0)
            forward = yield from _trace_surface_branch_steps(definition, seed, mode, branch_index, step=step,
                                            tolerance=tolerance, max_steps=max_steps,
                                            direction_sign=1.0)
            combined = list(reversed(backward["samples"][1:])) + forward["samples"]
            branches.append({"samples": combined,
                             "stop_reason": f"{backward['stop_reason']} / {forward['stop_reason']}",
                             "estimated_error": max(backward["estimated_error"], forward["estimated_error"]),
                             "length": backward["length"] + forward["length"]})
    for branch_result in branches:
        if len(branch_result["samples"]) < 2:
            raise mv.MathPlotError(f"曲面线没有产生有效步进：{branch_result['stop_reason']}")
    result = {"mode": mode, "seed": list(seed), "step": step, "tolerance": tolerance,
              "branches": [], "derivative_source": _SECOND_DERIVATIVE_SOURCE,
              "periodic_axes": [axis for axis, key in (("u", "_periodic_u"),
                                                        ("v", "_periodic_v"))
                                if definition.get(key)]}
    if definition.get("_nurbs_object") is not None:
        result["derivative_source"] = "native_cpp_nurbs"
    for branch_result in branches:
        samples = branch_result["samples"]
        frames = _parallel_transport_frames(samples)
        cumulative = [0.0]
        for first, second in zip(samples, samples[1:]):
            cumulative.append(cumulative[-1] + mv._point_distance(first["point"], second["point"]))
        total_length = cumulative[-1] if cumulative else 0.0
        curvature_profile, torsion_profile = _discrete_path_profiles(
            [sample["point"] for sample in samples])
        result["branches"].append({
            "uv": [list(sample["uv"]) for sample in samples],
            "points": [list(sample["point"]) for sample in samples],
            "normals": [list(sample["normal"]) for sample in samples],
            "arc_length": cumulative,
            "arc_fraction": [value / total_length if total_length else 0.0 for value in cumulative],
            "principal_curvature_profile": [sample["principal_curvatures"] for sample in samples],
            "gaussian_curvature_profile": [sample["gaussian_curvature"] for sample in samples],
            "mean_curvature_profile": [sample["mean_curvature"] for sample in samples],
            "curvature_profile_estimate": curvature_profile,
            "torsion_profile_estimate": torsion_profile,
            "curve_profile_method": "discrete_arc_length_frenet_estimate",
            "parallel_frames": frames,
            "length_estimate": branch_result["length"],
            "chord_error_estimate": branch_result["estimated_error"],
            "stop_reason": branch_result["stop_reason"],
            "chord_to_path_ratio": (mv._point_distance(samples[0]["point"], samples[-1]["point"]) /
                                     branch_result["length"] if branch_result["length"] else 0.0),
        })
    return _attach_geodesic_deviation(result)


def _parallel_transport_frames(samples):
    if not samples:
        return []
    normal = Vector(samples[0]["normal"])
    tangent = Vector(samples[1]["point"]) - Vector(samples[0]["point"])
    tangent -= normal * tangent.dot(normal)
    if tangent.length <= 1.0e-12:
        return []
    tangent.normalize()
    frames = []
    for index, sample in enumerate(samples):
        next_normal = Vector(sample["normal"]).normalized()
        if index:
            cross = normal.cross(next_normal)
            sine = cross.length
            cosine = max(-1.0, min(1.0, normal.dot(next_normal)))
            if sine > 1.0e-12:
                tangent.rotate(Quaternion(cross.normalized(), math.atan2(sine, cosine)))
            tangent -= next_normal * tangent.dot(next_normal)
            if tangent.length <= 1.0e-12 and index + 1 < len(samples):
                tangent = Vector(samples[index + 1]["point"]) - Vector(sample["point"])
                tangent -= next_normal * tangent.dot(next_normal)
            if tangent.length > 1.0e-12:
                tangent.normalize()
        binormal = next_normal.cross(tangent)
        if binormal.length > 1.0e-12:
            binormal.normalize()
        frames.append({"tangent": list(tangent), "normal": list(next_normal),
                       "binormal": list(binormal)})
        normal = next_normal
    return frames


def _discrete_path_profiles(points):
    """Estimate ambient curve curvature and torsion from a sampled path."""
    points = [Vector(point) for point in points]
    count = len(points)
    curvature = [0.0] * count
    torsion = [0.0] * count
    if count < 3:
        return curvature, torsion

    segments = [points[index + 1] - points[index] for index in range(count - 1)]
    lengths = [segment.length for segment in segments]
    tangents = [segment.normalized() if length > 1.0e-14 else Vector((0.0, 0.0, 0.0))
                for segment, length in zip(segments, lengths)]
    binormals = [None] * count
    vertex_tangents = [None] * count
    for index in range(1, count - 1):
        previous_length, next_length = lengths[index - 1], lengths[index]
        if min(previous_length, next_length) <= 1.0e-14:
            continue
        previous_tangent, next_tangent = tangents[index - 1], tangents[index]
        angle = math.atan2(previous_tangent.cross(next_tangent).length,
                           max(-1.0, min(1.0, previous_tangent.dot(next_tangent))))
        curvature[index] = angle / (0.5 * (previous_length + next_length))
        cross = previous_tangent.cross(next_tangent)
        if cross.length > 1.0e-12:
            binormals[index] = cross.normalized()
        tangent = previous_tangent + next_tangent
        if tangent.length > 1.0e-12:
            vertex_tangents[index] = tangent.normalized()

    # Endpoint values repeat the nearest interior curvature estimate for a stable chart.
    curvature[0], curvature[-1] = curvature[1], curvature[-2]
    for index in range(2, count - 2):
        before, after = binormals[index - 1], binormals[index + 1]
        tangent = vertex_tangents[index]
        if before is None or after is None or tangent is None:
            continue
        distance = 0.5 * (lengths[index - 1] + 2.0 * lengths[index] + lengths[index + 1])
        if distance <= 1.0e-14:
            continue
        signed_angle = math.atan2(before.cross(after).dot(tangent), before.dot(after))
        torsion[index] = signed_angle / distance
    torsion[0], torsion[-1] = torsion[1], torsion[-2]
    return curvature, torsion


def _geodesic_deviation_profile(arc_length, gaussian_curvature):
    """Integrate the scalar Jacobi equation j'' + K j = 0 along a geodesic."""
    arc_length = [float(value) for value in arc_length]
    curvature = [float(value) for value in gaussian_curvature]
    if len(arc_length) != len(curvature) or not arc_length:
        return []
    values = [0.0]
    displacement, velocity = 0.0, 1.0
    for index in range(len(arc_length) - 1):
        distance = max(0.0, arc_length[index + 1] - arc_length[index])
        if distance <= 1.0e-14:
            values.append(displacement)
            continue
        k0, k1 = curvature[index], curvature[index + 1]
        frequency = math.sqrt(max(abs(k0), abs(k1)))
        subdivisions = min(256, max(1, math.ceil(distance / 0.05),
                                   math.ceil(distance * frequency / 0.5)))
        h = distance / subdivisions
        for substep in range(subdivisions):
            f0 = substep / subdivisions
            fm = (substep + 0.5) / subdivisions
            f1 = (substep + 1.0) / subdivisions
            ka = k0 + f0 * (k1 - k0)
            km = k0 + fm * (k1 - k0)
            kb = k0 + f1 * (k1 - k0)

            def derivative(value, slope, gaussian):
                return slope, -gaussian * value

            first = derivative(displacement, velocity, ka)
            second = derivative(displacement + 0.5 * h * first[0],
                                velocity + 0.5 * h * first[1], km)
            third = derivative(displacement + 0.5 * h * second[0],
                               velocity + 0.5 * h * second[1], km)
            fourth = derivative(displacement + h * third[0], velocity + h * third[1], kb)
            displacement += h * (first[0] + 2.0 * second[0] +
                                 2.0 * third[0] + fourth[0]) / 6.0
            velocity += h * (first[1] + 2.0 * second[1] +
                             2.0 * third[1] + fourth[1]) / 6.0
        values.append(displacement)
    return values


def _attach_geodesic_deviation(result):
    for branch in result.get("branches", ()):
        curvature = branch.get('gaussian_curvature_profile', ())
        if (result.get("mode") == "GEODESIC" and curvature and
                all(isinstance(value, (int, float)) and math.isfinite(value) for value in curvature)):
            branch["geodesic_deviation_profile"] = _geodesic_deviation_profile(
                branch.get("arc_length", ()), branch.get("gaussian_curvature_profile", ()))
            branch["geodesic_deviation_method"] = "scalar_jacobi_equation_rk4"
            branch["geodesic_deviation_initial_conditions"] = {"J": 0.0, "dJ_ds": 1.0}
            branch["geodesic_deviation_status"] = "NUMERICAL_ESTIMATE"
        else:
            branch["geodesic_deviation_profile"] = []
            branch["geodesic_deviation_status"] = "UNAVAILABLE"
    return result


def _curve_speed(prepared, parameter):
    mode = prepared["mode"]
    variables = {"x": parameter} if mode == "Y_FUNCTION" else {"t": parameter}
    result = mv._evaluate_point_prepared(prepared, variables, with_derivatives=True)
    if not result["valid"]:
        raise mv.MathPlotError(result.get("diagnostic") or "曲线长度积分遇到无效采样")
    jacobian = result.get("jacobian") or {}
    derivatives = ([jacobian.get("x"), jacobian.get("y")] if mode == "Y_FUNCTION" else
                   [jacobian.get("t")])
    if any(value is None for value in derivatives):
        raise mv.MathPlotError("曲线长度积分需要可用的一阶导数")
    return math.sqrt(sum(sum(component * component for component in derivative)
                         for derivative in derivatives))


def _curve_length_quadrature(definition, intervals):
    prepared = mv._compile_definition(mv.migrate_definition(definition))
    if prepared["mode"] not in {"Y_FUNCTION", "PARAMETRIC_CURVE"}:
        raise mv.MathPlotError("曲线长度积分只支持显式函数曲线或参数曲线")
    nodes = (0.0, -0.5384693101056831, 0.5384693101056831,
             -0.9061798459386640, 0.9061798459386640)
    weights = (0.5688888888888889, 0.4786286704993665, 0.4786286704993665,
               0.2369268850561891, 0.2369268850561891)
    lower, upper = prepared["u_min"], prepared["u_max"]
    total = 0.0
    step = (upper - lower) / intervals
    evaluations = 0
    for index in range(intervals):
        a, b = lower + index * step, lower + (index + 1) * step
        middle, half = (a + b) * 0.5, (b - a) * 0.5
        total += half * sum(weight * _curve_speed(prepared, middle + half * node)
                             for node, weight in zip(nodes, weights))
        evaluations += len(nodes)
    return total, evaluations


def _surface_area_quadrature(definition, resolution):
    prepared = mv._compile_definition(mv.migrate_definition(definition))
    if prepared["mode"] not in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
        raise mv.MathPlotError("曲面积分只支持显式函数曲面或参数曲面")
    du = (prepared["u_max"] - prepared["u_min"]) / resolution
    dv = (prepared["v_max"] - prepared["v_min"]) / resolution
    area = 0.0
    valid = 0
    for i in range(resolution):
        u = prepared["u_min"] + (i + 0.5) * du
        for j in range(resolution):
            v = prepared["v_min"] + (j + 0.5) * dv
            result = mv._evaluate_point_prepared(
                prepared, _surface_coordinates(definition, (u, v)), with_derivatives=True)
            if not result["valid"] or not result.get("jacobian"):
                continue
            keys = ("x", "y") if prepared["mode"] == "FUNCTION_SURFACE" else ("u", "v")
            first, second = result["jacobian"].get(keys[0]), result["jacobian"].get(keys[1])
            if first is None or second is None:
                continue
            area += mv._vector_length(mv._vector_cross(first, second))
            valid += 1
    return area * du * dv, valid


def estimate_integral(definition, kind, *, tolerance=1.0e-4, initial_resolution=16,
                      max_resolution=256):
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise mv.MathPlotError("积分容差必须是正的有限数")
    if kind == "CURVE_LENGTH":
        resolution = max(8, int(initial_resolution))
        previous, evaluations = _curve_length_quadrature(definition, resolution)
        error = math.inf
        while evaluations + resolution * 2 * 5 <= _INTEGRATION_SAMPLE_LIMIT:
            resolution *= 2
            current, count = _curve_length_quadrature(definition, resolution)
            evaluations += count
            error = abs(current - previous) / 15.0
            if error <= tolerance:
                return {"kind": kind, "value": current, "error_estimate": error,
                        "evaluations": evaluations, "resolution": resolution,
                        "converged": True, "method": "composite_gauss_legendre_5"}
            previous = current
        return {"kind": kind, "value": previous, "error_estimate": error,
                "evaluations": evaluations, "resolution": resolution,
                "converged": error <= tolerance, "method": "composite_gauss_legendre_5"}
    if kind != "SURFACE_AREA":
        raise mv.MathPlotError("积分类型必须是曲线长度或曲面面积")
    resolution = max(4, int(initial_resolution))
    if resolution * resolution > _INTEGRATION_SAMPLE_LIMIT:
        raise mv.MathPlotError("积分采样超出预算")
    if int(max_resolution) < resolution * 2:
        raise mv.MathPlotError("最大曲面分辨率至少为初始分辨率的两倍")
    previous, valid = _surface_area_quadrature(definition, resolution)
    evaluations = resolution * resolution
    error = math.inf
    while resolution * 2 <= max_resolution and evaluations + (resolution * 2) ** 2 <= \
            _INTEGRATION_SAMPLE_LIMIT:
        resolution *= 2
        current, current_valid = _surface_area_quadrature(definition, resolution)
        evaluations += resolution * resolution
        valid = current_valid
        error = abs(current - previous) / 3.0
        if error <= tolerance:
            return {"kind": kind, "value": current, "error_estimate": error,
                    "evaluations": evaluations, "valid_samples": valid,
                    "resolution": resolution, "converged": True,
                    "method": "composite_midpoint_refinement"}
        previous = current
    return {"kind": kind, "value": previous, "error_estimate": error,
            "evaluations": evaluations, "valid_samples": valid,
            "resolution": resolution, "converged": error <= tolerance,
            "method": "composite_midpoint_refinement"}


_FIELD_VARIABLES = {
    "SCALAR_LINE": {"x", "y", "z", "t"},
    "VECTOR_LINE": {"x", "y", "z", "t"},
    "SCALAR_SURFACE": {"x", "y", "z", "u", "v"},
    "VECTOR_FLUX": {"x", "y", "z", "u", "v"},
}


def _compile_integral_field(prepared, kind, expressions):
    if kind not in _FIELD_VARIABLES:
        raise mv.MathPlotError("积分类型必须是标量线积分、向量功积分、标量面积积分或向量通量")
    variables = _FIELD_VARIABLES[kind] | prepared["parameters"].keys()
    components = ("scalar",) if kind in {"SCALAR_LINE", "SCALAR_SURFACE"} else ("x", "y", "z")
    compiled = {}
    for component in components:
        source = expressions.get(component, "")
        compiled[component] = mv.compile_expression(
            source, variables, field=f"积分场 {component}")
    return compiled


def _evaluate_integral_field(compiled, prepared, coordinates):
    environment = {**prepared["parameters"], **coordinates}
    values = {}
    for component, expression in compiled.items():
        value = float(mv.evaluate_expression(expression, environment))
        if not math.isfinite(value):
            raise mv.MathPlotError("积分场在采样点产生非有限值")
        values[component] = value
    return values


def _curve_integral_sample(prepared, compiled, kind, parameter):
    variables = {"x": parameter} if prepared["mode"] == "Y_FUNCTION" else {"t": parameter}
    point_result = mv._evaluate_point_prepared(prepared, variables, with_derivatives=True)
    if not point_result["valid"]:
        raise mv.MathPlotError(point_result.get("diagnostic") or "线积分遇到无效曲线点")
    jacobian = point_result.get("jacobian") or {}
    if prepared["mode"] == "Y_FUNCTION":
        derivative_x = jacobian.get("x")
        derivative_y = jacobian.get("y")
        if derivative_x is None or derivative_y is None:
            raise mv.MathPlotError("线积分需要有效的一阶导数")
        tangent = (derivative_x[0] + derivative_y[0],
                   derivative_x[1] + derivative_y[1],
                   derivative_x[2] + derivative_y[2])
    else:
        tangent = jacobian.get("t")
        if tangent is None:
            raise mv.MathPlotError("线积分需要有效的一阶导数")
    speed = math.sqrt(sum(component * component for component in tangent))
    point = point_result["point"]
    field = _evaluate_integral_field(
        compiled, prepared, {"x": point[0], "y": point[1], "z": point[2], "t": parameter})
    if kind == "SCALAR_LINE":
        return field["scalar"] * speed
    return sum(field[axis] * tangent[index] for index, axis in enumerate(("x", "y", "z")))


def _curve_field_quadrature(prepared, compiled, kind, intervals):
    nodes = (0.0, -0.5384693101056831, 0.5384693101056831,
             -0.9061798459386640, 0.9061798459386640)
    weights = (0.5688888888888889, 0.4786286704993665, 0.4786286704993665,
               0.2369268850561891, 0.2369268850561891)
    lower, upper = prepared["u_min"], prepared["u_max"]
    width = (upper - lower) / intervals
    total = 0.0
    for index in range(intervals):
        a, b = lower + index * width, lower + (index + 1) * width
        middle, half = (a + b) * 0.5, (b - a) * 0.5
        total += half * sum(weight * _curve_integral_sample(
            prepared, compiled, kind, middle + half * node)
                            for node, weight in zip(nodes, weights))
    return total, intervals * len(nodes)


def _surface_integral_sample(prepared, compiled, kind, uv):
    result = mv._evaluate_point_prepared(
        prepared, _surface_coordinates(prepared, uv), with_derivatives=True)
    if not result["valid"]:
        raise mv.MathPlotError(result.get("diagnostic") or "曲面积分遇到无效曲面点")
    keys = ("x", "y") if prepared["mode"] == "FUNCTION_SURFACE" else ("u", "v")
    jacobian = result.get("jacobian") or {}
    first, second = jacobian.get(keys[0]), jacobian.get(keys[1])
    if first is None or second is None:
        raise mv.MathPlotError("曲面积分需要有效的一阶导数")
    oriented_area = mv._vector_cross(first, second)
    point = result["point"]
    coordinates = {"x": point[0], "y": point[1], "z": point[2],
                   "u": uv[0], "v": uv[1]}
    field = _evaluate_integral_field(compiled, prepared, coordinates)
    if kind == "SCALAR_SURFACE":
        return field["scalar"] * mv._vector_length(oriented_area)
    return sum(field[axis] * oriented_area[index]
               for index, axis in enumerate(("x", "y", "z")))


def _surface_field_quadrature(prepared, compiled, kind, resolution):
    nodes = (0.0, -0.5384693101056831, 0.5384693101056831,
             -0.9061798459386640, 0.9061798459386640)
    weights = (0.5688888888888889, 0.4786286704993665, 0.4786286704993665,
               0.2369268850561891, 0.2369268850561891)
    du = (prepared["u_max"] - prepared["u_min"]) / resolution
    dv = (prepared["v_max"] - prepared["v_min"]) / resolution
    total = 0.0
    for i in range(resolution):
        ua, ub = prepared["u_min"] + i * du, prepared["u_min"] + (i + 1) * du
        umid, uhalf = (ua + ub) * 0.5, (ub - ua) * 0.5
        for j in range(resolution):
            va, vb = prepared["v_min"] + j * dv, prepared["v_min"] + (j + 1) * dv
            vmid, vhalf = (va + vb) * 0.5, (vb - va) * 0.5
            cell = 0.0
            for unode, uweight in zip(nodes, weights):
                u = umid + uhalf * unode
                for vnode, vweight in zip(nodes, weights):
                    v = vmid + vhalf * vnode
                    cell += uweight * vweight * _surface_integral_sample(
                        prepared, compiled, kind, (u, v))
            total += cell * uhalf * vhalf
    return total, resolution * resolution * len(nodes) ** 2


def estimate_field_integral(definition, kind, expressions, *, tolerance=1.0e-4,
                            initial_resolution=16, max_resolution=256):
    """Integrate user scalar/vector fields over an explicit formula curve or surface."""
    if not math.isfinite(float(tolerance)) or tolerance <= 0.0:
        raise mv.MathPlotError("积分容差必须是正的有限数")
    prepared = mv._compile_definition(mv.migrate_definition(definition))
    curve_kinds = {"SCALAR_LINE", "VECTOR_LINE"}
    expected_modes = ({"Y_FUNCTION", "PARAMETRIC_CURVE"} if kind in curve_kinds else
                      {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"})
    if prepared["mode"] not in expected_modes:
        raise mv.MathPlotError("该积分类型与公式对象的曲线/曲面模式不匹配")
    compiled = _compile_integral_field(prepared, kind, expressions)
    resolution = max(8 if kind in curve_kinds else 4, int(initial_resolution))
    maximum = int(max_resolution)
    if maximum < resolution * 2:
        raise mv.MathPlotError("最大分辨率必须至少是初始分辨率的两倍")
    if kind in curve_kinds:
        if resolution * 5 > _INTEGRATION_SAMPLE_LIMIT:
            raise mv.MathPlotError("积分采样超出预算")
        previous, evaluations = _curve_field_quadrature(prepared, compiled, kind, resolution)
        error = math.inf
        while resolution * 2 <= maximum and evaluations + resolution * 10 <= _INTEGRATION_SAMPLE_LIMIT:
            resolution *= 2
            current, count = _curve_field_quadrature(prepared, compiled, kind, resolution)
            evaluations += count
            error = abs(current - previous) / 15.0
            if error <= tolerance:
                return {"kind": kind, "value": current, "error_estimate": error,
                        "evaluations": evaluations, "resolution": resolution,
                        "converged": True, "method": "composite_gauss_legendre_5",
                        "coordinate_space": "formula_local", "field": dict(expressions)}
            previous = current
        return {"kind": kind, "value": previous, "error_estimate": error,
                "evaluations": evaluations, "resolution": resolution,
                "converged": error <= tolerance, "method": "composite_gauss_legendre_5",
                "coordinate_space": "formula_local", "field": dict(expressions)}

    if resolution * resolution * 25 > _INTEGRATION_SAMPLE_LIMIT:
        raise mv.MathPlotError("积分采样超出预算")
    previous, evaluations = _surface_field_quadrature(prepared, compiled, kind, resolution)
    error = math.inf
    while resolution * 2 <= maximum and evaluations + (resolution * 2) ** 2 * 25 <= \
            _INTEGRATION_SAMPLE_LIMIT:
        resolution *= 2
        current, count = _surface_field_quadrature(prepared, compiled, kind, resolution)
        evaluations += count
        error = abs(current - previous) / 1023.0
        if error <= tolerance:
            return {"kind": kind, "value": current, "error_estimate": error,
                    "evaluations": evaluations, "resolution": resolution,
                    "converged": True, "method": "tensor_composite_gauss_legendre_5",
                    "coordinate_space": "formula_local", "field": dict(expressions)}
        previous = current
    return {"kind": kind, "value": previous, "error_estimate": error,
            "evaluations": evaluations, "resolution": resolution,
            "converged": error <= tolerance, "method": "tensor_composite_gauss_legendre_5",
            "coordinate_space": "formula_local", "field": dict(expressions)}


def _safe_normalized(vector, message):
    vector = Vector(vector)
    if not all(math.isfinite(value) for value in vector) or vector.length <= 1.0e-14:
        raise mv.MathPlotError(message)
    return vector.normalized()


def _implicit_surface_dg(definition, point, *, resolution=None):
    prepared = definition.get('_dg_prepared')
    if prepared is None:
        prepared = mv._compile_definition(mv.migrate_definition(definition))
    if prepared["mode"] != "IMPLICIT_SURFACE":
        raise mv.MathPlotError("隐式曲面查询需要 IMPLICIT_SURFACE 公式")
    physical_point = tuple(float(value) for value in point)
    if len(physical_point) != 3 or not all(math.isfinite(value) for value in physical_point):
        raise mv.MathPlotError("隐式曲面查询点必须由三个有限数值组成")
    length_scale = prepared["length_scale"]
    point = tuple(value / length_scale for value in physical_point)
    scale = max(1.0, *(abs(value) for value in point),
                prepared["u_max"] - prepared["u_min"],
                prepared["v_max"] - prepared["v_min"],
                prepared["w_max"] - prepared["w_min"])
    if resolution is None:
        resolution = max(prepared["resolution_u"], prepared["resolution_v"],
                         prepared["resolution_w"])
    step = max(scale * 1.0e-6, scale / max(100.0, float(resolution) * 64.0))
    parameters = prepared["parameters"]

    def field(coordinates):
        environment = {**parameters, "x": coordinates[0], "y": coordinates[1],
                       "z": coordinates[2]}
        value = float(mv.evaluate_expression(prepared["compiled"]["F"], environment))
        if not math.isfinite(value):
            raise mv.MathPlotError("隐式场在查询邻域产生非有限值")
        return value - prepared["level"]

    def derivatives(h):
        center = field(point)
        gradient = [0.0, 0.0, 0.0]
        hessian = [[0.0] * 3 for _ in range(3)]
        axes = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        plus_minus = []
        for i, axis in enumerate(axes):
            plus = tuple(point[k] + h * axis[k] for k in range(3))
            minus = tuple(point[k] - h * axis[k] for k in range(3))
            fp, fm = field(plus), field(minus)
            plus_minus.append((fp, fm))
            gradient[i] = (fp - fm) / (2.0 * h)
            hessian[i][i] = (fp - 2.0 * center + fm) / (h * h)
        for i in range(3):
            for j in range(i + 1, 3):
                pp = tuple(point[k] + h * axes[i][k] + h * axes[j][k] for k in range(3))
                pm = tuple(point[k] + h * axes[i][k] - h * axes[j][k] for k in range(3))
                mp = tuple(point[k] - h * axes[i][k] + h * axes[j][k] for k in range(3))
                mm = tuple(point[k] - h * axes[i][k] - h * axes[j][k] for k in range(3))
                value = (field(pp) - field(pm) - field(mp) + field(mm)) / (4.0 * h * h)
                hessian[i][j] = hessian[j][i] = value
        return Vector(gradient), hessian

    gradient_coarse, hessian_coarse = derivatives(step)
    gradient, hessian = derivatives(step * 0.5)
    normal_length = gradient.length
    if not math.isfinite(normal_length) or normal_length <= 1.0e-12:
        raise mv.MathPlotError("隐式曲面奇点处梯度为零，法向和曲率未定义")
    normal = gradient / normal_length
    reference = min((Vector((1.0, 0.0, 0.0)), Vector((0.0, 1.0, 0.0)),
                     Vector((0.0, 0.0, 1.0))), key=lambda axis: abs(axis.dot(normal)))
    tangent_1 = _safe_normalized(normal.cross(reference), "无法建立隐式曲面的切向基")
    tangent_2 = _safe_normalized(normal.cross(tangent_1), "无法建立隐式曲面的切向基")

    def shape_entry(first, second, matrix):
        return -sum(first[i] * matrix[i][j] * second[j]
                    for i in range(3) for j in range(3)) / normal_length

    a = shape_entry(tangent_1, tangent_1, hessian)
    b = shape_entry(tangent_1, tangent_2, hessian)
    c = shape_entry(tangent_2, tangent_2, hessian)
    mean = 0.5 * (a + c)
    root = math.sqrt(max(0.0, 0.25 * (a - c) ** 2 + b * b))
    k1, k2 = mean + root, mean - root
    angle = 0.5 * math.atan2(2.0 * b, a - c)
    principal_1 = (math.cos(angle) * tangent_1 + math.sin(angle) * tangent_2).normalized()
    principal_2 = (-math.sin(angle) * tangent_1 + math.cos(angle) * tangent_2).normalized()
    second_error = max(abs(hessian[i][j] - hessian_coarse[i][j])
                       for i in range(3) for j in range(3)) / normal_length
    output = {
        "source_type": "implicit_formula",
        "source_method": "finite_difference_field_gradient_hessian",
        "coordinate_space": "object_local",
        "point": physical_point,
        "normal": tuple(normal),
        "gaussian_curvature": k1 * k2 / (length_scale * length_scale),
        "mean_curvature": mean / length_scale,
        "principal_curvatures": (k1 / length_scale, k2 / length_scale),
        "principal_directions": (tuple(principal_1), tuple(principal_2)),
        "first_fundamental_form": {"E": 1.0, "F": 0.0, "G": 1.0},
        "second_fundamental_form": {"e": a / length_scale, "f": b / length_scale,
                                    "g": c / length_scale},
        "derivative_order": 2,
        "valid": True,
        "confidence": "APPROXIMATE",
        "gradient_magnitude": normal_length / length_scale,
        "error_estimate": second_error / length_scale,
        "finite_difference_step": step * 0.5 * length_scale,
        "field_residual": field(point),
    }
    output["K"] = output["gaussian_curvature"]
    output["H"] = output["mean_curvature"]
    output["k1"], output["k2"] = output["principal_curvatures"]
    return output


def _solve_dense(matrix, rhs):
    """Small pivoted solver for the six-term mesh Monge-patch fit."""
    size = len(rhs)
    rows = [list(matrix[index]) + [float(rhs[index])] for index in range(size)]
    for column in range(size):
        pivot = max(range(column, size), key=lambda row: abs(rows[row][column]))
        if abs(rows[pivot][column]) <= 1.0e-12:
            return None
        rows[column], rows[pivot] = rows[pivot], rows[column]
        scale = rows[column][column]
        rows[column] = [value / scale for value in rows[column]]
        for row in range(size):
            if row == column:
                continue
            factor = rows[row][column]
            rows[row] = [rows[row][index] - factor * rows[column][index]
                         for index in range(size + 1)]
    return [rows[index][-1] for index in range(size)]


def _mesh_path_topology(obj):
    mesh = obj.data
    mesh.update()
    adjacency = [set() for _vertex in mesh.vertices]
    edge_face_count = {}
    for edge in mesh.edges:
        a, b = edge.vertices
        adjacency[a].add(b)
        adjacency[b].add(a)
        edge_face_count[tuple(sorted((a, b)))] = 0
    for polygon in mesh.polygons:
        for a, b in zip(polygon.vertices, tuple(polygon.vertices[1:]) + (polygon.vertices[0],)):
            key = tuple(sorted((a, b)))
            edge_face_count[key] = edge_face_count.get(key, 0) + 1
    mesh.calc_loop_triangles()
    triangles = [tuple(loop_triangle.vertices) for loop_triangle in mesh.loop_triangles]
    triangle_polygons = [int(loop_triangle.polygon_index) for loop_triangle in mesh.loop_triangles]
    edge_triangles = {}
    for triangle_index, triangle in enumerate(triangles):
        for a, b in ((triangle[0], triangle[1]), (triangle[1], triangle[2]),
                     (triangle[2], triangle[0])):
            edge_triangles.setdefault(tuple(sorted((a, b))), []).append(triangle_index)
    return {"adjacency": adjacency, "edge_face_count": edge_face_count,
            "triangles": triangles, "triangle_polygons": triangle_polygons,
            "edge_triangles": edge_triangles}


def estimate_mesh_surface_dg(obj, vertex_index, *, neighborhood_rings=2, _topology=None):
    """Estimate a local Monge patch on an arbitrary triangle/quad mesh vertex."""
    if not obj or obj.type != 'MESH':
        raise mv.MathPlotError("一般网格 DG 查询需要网格对象")
    mesh = obj.data
    index = int(vertex_index)
    if not 0 <= index < len(mesh.vertices):
        raise mv.MathPlotError("网格顶点序号超出范围")
    if len(mesh.vertices) < 7:
        raise mv.MathPlotError("局部二次拟合至少需要七个网格顶点")
    mesh.update()
    center_vertex = mesh.vertices[index]
    center = Vector(center_vertex.co)
    topology = _topology or _mesh_path_topology(obj)
    adjacency = topology["adjacency"]
    edge_face_count = topology["edge_face_count"]
    if not adjacency[index]:
        raise mv.MathPlotError("孤立顶点没有可拟合的局部邻域")
    normal = _safe_normalized(center_vertex.normal, "退化顶点没有有效顶点法向")
    rings = max(1, min(8, int(neighborhood_rings)))
    visited = {index}
    frontier = {index}
    effective_rings = 0
    while effective_rings < rings or (len(visited) < 7 and frontier and effective_rings < 8):
        following = {neighbor for vertex in frontier for neighbor in adjacency[vertex]
                     if neighbor not in visited}
        visited.update(following)
        frontier = following
        effective_rings += 1
        if not frontier:
            break
    neighbors = sorted(visited - {index})
    if len(neighbors) < 6:
        raise mv.MathPlotError("局部邻域点数不足，至少需要六个邻点")
    reference = min((Vector((1.0, 0.0, 0.0)), Vector((0.0, 1.0, 0.0)),
                     Vector((0.0, 0.0, 1.0))), key=lambda axis: abs(axis.dot(normal)))
    tangent_1 = _safe_normalized(normal.cross(reference), "无法建立网格顶点切向基")
    tangent_2 = _safe_normalized(normal.cross(tangent_1), "无法建立网格顶点切向基")
    samples = []
    radius = 0.0
    for neighbor_index in neighbors:
        delta = Vector(mesh.vertices[neighbor_index].co) - center
        x, y, z = delta.dot(tangent_1), delta.dot(tangent_2), delta.dot(normal)
        radius = max(radius, math.hypot(x, y))
        samples.append((x, y, z))
    if radius <= 1.0e-12:
        raise mv.MathPlotError("网格局部邻域退化，无法估计曲率")
    # Scale the fit coordinates to make its normal equations stable across mesh units.
    design = [(1.0, x / radius, y / radius, 0.5 * (x / radius) ** 2,
               (x / radius) * (y / radius), 0.5 * (y / radius) ** 2)
              for x, y, _z in samples]
    design.append((1.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    target = [z for _x, _y, z in samples] + [0.0]
    normal_matrix = [[sum(row[i] * row[j] for row in design) for j in range(6)]
                     for i in range(6)]
    normal_rhs = [sum(row[i] * value for row, value in zip(design, target)) for i in range(6)]
    coefficients = _solve_dense(normal_matrix, normal_rhs)
    if coefficients is None:
        raise mv.MathPlotError("网格邻域的二次拟合矩阵秩亏")
    intercept, p_scaled, q_scaled, a_scaled, b_scaled, c_scaled = coefficients
    p, q = p_scaled / radius, q_scaled / radius
    a, b, c = a_scaled / (radius * radius), b_scaled / (radius * radius), c_scaled / (radius * radius)
    rms = math.sqrt(sum((sum(row[i] * coefficients[i] for i in range(6)) - value) ** 2
                        for row, value in zip(design, target)) / len(target))
    normal_factor = math.sqrt(1.0 + p * p + q * q)
    e, f, g = a / normal_factor, b / normal_factor, c / normal_factor
    E, F, G = 1.0 + p * p, p * q, 1.0 + q * q
    determinant = E * G - F * F
    gaussian = (e * g - f * f) / determinant
    mean = (G * e - 2.0 * F * f + E * g) / (2.0 * determinant)
    root = math.sqrt(max(0.0, mean * mean - gaussian))
    k1, k2 = mean + root, mean - root

    def principal_direction(curvature):
        if abs(k1 - k2) <= 1.0e-10 * max(1.0, abs(k1), abs(k2)):
            return None
        aa, bb, cc = e - curvature * E, f - curvature * F, g - curvature * G
        coeff = (-bb, aa) if abs(aa) + abs(bb) >= abs(bb) + abs(cc) else (-cc, bb)
        tangent = (tangent_1 * coeff[0] + tangent_2 * coeff[1] +
                   normal * (p * coeff[0] + q * coeff[1]))
        return tuple(_safe_normalized(tangent, "网格主方向退化"))

    nonmanifold = any(edge_face_count.get(tuple(sorted((index, neighbor))), 0) > 2
                      for neighbor in adjacency[index])
    boundary = any(edge_face_count.get(tuple(sorted((index, neighbor))), 0) == 1
                   for neighbor in adjacency[index])
    confidence = "LOW" if nonmanifold or boundary or len(neighbors) < 10 else (
        "MEDIUM" if rms > radius * 1.0e-3 else "HIGH")
    result = {
        "source_type": "polygon_mesh_fit",
        "source_method": "local_weighted_monge_quadratic_fit",
        "coordinate_space": "object_local",
        "point": tuple(center),
        "normal": tuple(normal),
        "gaussian_curvature": gaussian,
        "mean_curvature": mean,
        "principal_curvatures": (k1, k2),
        "principal_directions": (principal_direction(k1), principal_direction(k2)),
        "first_fundamental_form": {"E": E, "F": F, "G": G},
        "second_fundamental_form": {"e": e, "f": f, "g": g},
        "vertex_index": index,
        "neighborhood_rings": effective_rings,
        "neighborhood_vertices": len(neighbors),
        "neighborhood_scale": radius,
        "fit_rms_error": rms,
        "boundary": boundary,
        "nonmanifold": nonmanifold,
        "derivative_order": 2,
        "valid": True,
        "confidence": confidence,
        "error_estimate": rms / max(radius * radius, 1.0e-30),
    }
    result["K"], result["H"], result["k1"], result["k2"] = gaussian, mean, k1, k2
    return result


def query_surface_dg(obj, *, coordinates=None, point=None, vertex_index=None,
                     spline=0, neighborhood_rings=2, _topology=None, _definition=None):
    """Common DG query contract for formula, implicit, native NURBS and mesh sources."""
    if not obj:
        raise mv.MathPlotError("没有可查询的曲面来源")
    if 'tpms_definition' in obj:
        from . import tpms_analysis
        return tpms_analysis.query(obj, coordinates=coordinates, point=point, vertex_index=vertex_index,
                                   neighborhood_rings=neighborhood_rings, _topology=_topology)
    if ("math_plot_definition" in obj and
            obj.get("math_plot_output_representation") != "NURBS_FIT"):
        definition = _definition if _definition is not None else mv._current_math_definition(obj)
        mode = definition["mode"]
        if mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
            if coordinates is None and vertex_index is not None and obj.type == 'MESH':
                if ("math_u" in obj.data.attributes and "math_v" in obj.data.attributes and
                        0 <= int(vertex_index) < len(obj.data.vertices)):
                    coordinates = (obj.data.attributes["math_u"].data[int(vertex_index)].value,
                                   obj.data.attributes["math_v"].data[int(vertex_index)].value)
            if coordinates is None or len(coordinates) != 2:
                raise mv.MathPlotError("显式公式曲面查询需要 U/V 或 X/Y 参数")
            query = ({"x": coordinates[0], "y": coordinates[1]} if mode == "FUNCTION_SURFACE" else
                     {"u": coordinates[0], "v": coordinates[1]})
            result = mv.evaluate_surface_differential_geometry(
                definition, query, second_order=True, _prepared=definition.get('_dg_prepared'))
            output = dict(result)
            output.update({"source_type": "explicit_formula", "source_method": result["second_derivative_source"],
                           "valid": True, "confidence": "APPROXIMATE",
                           "error_estimate": result["curvature_error_estimate"], "derivative_order": 2,
                           "coordinate_space": "object_local"})
            output["K"], output["H"] = result["gaussian_curvature"], result["mean_curvature"]
            output["k1"], output["k2"] = result["principal_curvatures"]
            return output
        if mode == "IMPLICIT_SURFACE":
            if point is None and vertex_index is not None and 0 <= int(vertex_index) < len(obj.data.vertices):
                point = obj.data.vertices[int(vertex_index)].co
            if point is None:
                raise mv.MathPlotError("隐式曲面查询需要三维点坐标")
            return _implicit_surface_dg(definition, point)
    if obj.type == 'MESH':
        if not obj.data.vertices:
            raise mv.MathPlotError("网格来源没有可查询顶点")
        if vertex_index is None:
            if point is None:
                raise mv.MathPlotError("一般网格查询需要顶点序号或查询点")
            query = Vector(point)
            vertex_index = min(range(len(obj.data.vertices)),
                               key=lambda index: (obj.data.vertices[index].co - query).length_squared)
        return estimate_mesh_surface_dg(obj, vertex_index, neighborhood_rings=neighborhood_rings,
                                        _topology=_topology)
    if obj.type in {'CURVE', 'SURFACE'}:
        if coordinates is None or len(coordinates) not in {1, 2}:
            raise mv.MathPlotError("NURBS 查詢需要归一化 U/V 参数")
        context = bpy.context
        previous_active = context.view_layer.objects.active
        try:
            context.view_layer.objects.active = obj
            bpy.ops.surface.differential_geometry(
                spline=int(spline), u=float(coordinates[0]),
                v=float(coordinates[1]) if len(coordinates) > 1 else 0.5,
                world_space=False, reverse_normal=False, display_scale=1.0,
                measure_length=False, show_field=False, show_curve_plot=False)
            native = context.window_manager.get("differential_geometry")
            if not native or native.get("source_object") != obj:
                raise mv.MathPlotError("原生 NURBS 微分几何采样没有返回结果")
            if not native.get("regular", False) or not native.get("is_surface", False):
                raise mv.MathPlotError(native.get("status", "NURBS 曲面采样点退化"))
            result = {key: native[key] for key in (
                "point", "normal", "E", "F", "G", "e", "f", "g", "K", "H", "k1", "k2",
                "principal_1", "principal_2", "du", "dv", "duu", "duv", "dvv") if key in native}
            result.update({"source_type": "native_nurbs", "source_method": "native_cpp_derivatives",
                           "valid": True, "confidence": "ANALYTIC", "error_estimate": 0.0,
                           "derivative_order": 2, "principal_directions": (
                               tuple(native["principal_1"]), tuple(native["principal_2"])),
                           "coordinate_space": "object_local",
                           "first_fundamental_form": {"E": result["E"], "F": result["F"],
                                                       "G": result["G"]},
                           "second_fundamental_form": {"e": result["e"], "f": result["f"],
                                                        "g": result["g"]},
                           "second_derivatives": {"uu": tuple(result["duu"]),
                                                  "uv": tuple(result["duv"]),
                                                  "vv": tuple(result["dvv"])},
                           "derivative_source": "native_cpp_derivatives",
                           "area_element": (Vector(result["du"]).cross(Vector(result["dv"]))).length})
            result["gaussian_curvature"], result["mean_curvature"] = result["K"], result["H"]
            result["principal_curvatures"] = (result["k1"], result["k2"])
            return result
        finally:
            context.view_layer.objects.active = previous_active
    raise mv.MathPlotError("此对象类型没有可用的曲面 DG 来源适配器")


def compare_formula_surface_sources(formula_obj, nurbs_obj, coordinates, *,
                                    neighborhood_rings=2):
    """Compare formula, fitted NURBS and sampled mesh at corresponding U/V locations."""
    if not formula_obj or "math_plot_definition" not in formula_obj:
        raise mv.MathPlotError("来源对象必须是显式公式曲面")
    definition = mv._current_math_definition(formula_obj)
    if definition["mode"] not in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
        raise mv.MathPlotError("来源对照当前只支持显式函数/参数曲面")
    if not nurbs_obj or nurbs_obj.type != 'SURFACE' or \
            nurbs_obj.get("math_plot_output_representation") != "NURBS_FIT":
        raise mv.MathPlotError("对照对象必须是公式生成的 NURBS 拟合副本")
    u, v = (float(coordinates[0]), float(coordinates[1]))
    if not definition["u_min"] <= u <= definition["u_max"] or \
            not definition["v_min"] <= v <= definition["v_max"]:
        raise mv.MathPlotError("对照参数超出公式曲面定义域")
    normalized = ((u - definition["u_min"]) / (definition["u_max"] - definition["u_min"]),
                  (v - definition["v_min"]) / (definition["v_max"] - definition["v_min"]))
    formula = query_surface_dg(formula_obj, coordinates=(u, v))
    nurbs = query_surface_dg(nurbs_obj, coordinates=normalized)
    formula_point, nurbs_point = Vector(formula["point"]), Vector(nurbs["point"])
    formula_normal, nurbs_normal = Vector(formula["normal"]).normalized(), Vector(nurbs["normal"]).normalized()
    normal_angle = math.degrees(math.acos(max(-1.0, min(1.0, formula_normal.dot(nurbs_normal)))))
    formula_k = formula["principal_curvatures"]
    nurbs_k = nurbs["principal_curvatures"]
    output = {
        "schema": 1,
        "source_method": "corresponding_formula_parameter",
        "formula_source": formula_obj.name,
        "nurbs_source": nurbs_obj.name,
        "formula_coordinates": [u, v],
        "nurbs_normalized_coordinates": list(normalized),
        "formula_vs_nurbs": {
            "position_error": (formula_point - nurbs_point).length,
            "normal_angle_degrees": normal_angle,
            "gaussian_curvature_difference": abs(
                formula["gaussian_curvature"] - nurbs["gaussian_curvature"]),
            "mean_curvature_difference": abs(
                formula["mean_curvature"] - nurbs["mean_curvature"]),
            "principal_curvature_differences": [abs(formula_k[index] - nurbs_k[index])
                                                for index in range(2)],
            "formula_error_estimate": formula.get("error_estimate", 0.0),
            "nurbs_error_estimate": nurbs.get("error_estimate", 0.0),
            "nurbs_fit_error": float(nurbs_obj.get("math_nurbs_fit_max_error", 0.0)),
            "source_sampling_error": float(
                nurbs_obj.get("math_nurbs_fit_source_sampling_error", 0.0)),
        },
        "methods": {"formula": formula.get("source_method", "unknown"),
                    "nurbs": nurbs.get("source_method", "unknown")},
    }
    attributes = formula_obj.data.attributes
    if "math_u" in attributes and "math_v" in attributes and len(formula_obj.data.vertices):
        parameter_u = attributes["math_u"].data
        parameter_v = attributes["math_v"].data
        nearest = min(range(len(formula_obj.data.vertices)), key=lambda index:
                      (parameter_u[index].value - u) ** 2 + (parameter_v[index].value - v) ** 2)
        sampled = estimate_mesh_surface_dg(
            formula_obj, nearest, neighborhood_rings=neighborhood_rings)
        sampled_point = Vector(sampled["point"])
        sampled_normal = Vector(sampled["normal"]).normalized()
        output["formula_vs_sampled_mesh"] = {
            "vertex_index": nearest,
            "sampled_coordinates": [parameter_u[nearest].value, parameter_v[nearest].value],
            "position_error": (formula_point - sampled_point).length,
            "normal_angle_degrees": math.degrees(math.acos(max(
                -1.0, min(1.0, formula_normal.dot(sampled_normal))))),
            "gaussian_curvature_difference": abs(
                formula["gaussian_curvature"] - sampled["gaussian_curvature"]),
            "mean_curvature_difference": abs(
                formula["mean_curvature"] - sampled["mean_curvature"]),
            "principal_curvature_differences": [abs(
                formula_k[index] - sampled["principal_curvatures"][index]) for index in range(2)],
            "fit_rms_error": sampled["fit_rms_error"],
            "neighborhood_scale": sampled["neighborhood_scale"],
            "confidence": sampled["confidence"],
            "source_method": sampled["source_method"],
        }
    return output


def _source_query_dg_at_normalized_coordinate(obj, uv, *, neighborhood_rings=2):
    """Query a supported surface source at a unit-square coordinate or its nearest mesh point."""
    u, v = (min(1.0, max(0.0, float(value))) for value in uv)
    if "math_plot_definition" in obj and obj.get("math_plot_output_representation") != "NURBS_FIT":
        definition = mv._current_math_definition(obj)
        if definition["mode"] in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
            actual_u = definition["u_min"] + u * (definition["u_max"] - definition["u_min"])
            actual_v = definition["v_min"] + v * (definition["v_max"] - definition["v_min"])
            coordinates = ((actual_u, actual_v) if definition["mode"] == "PARAMETRIC_SURFACE"
                           else (actual_u, actual_v))
            return query_surface_dg(obj, coordinates=coordinates)
        if definition["mode"] == "IMPLICIT_SURFACE":
            query_point = Vector(_mesh_bounds_coordinate(obj, (u, v, 0.5)))
            vertex_index = min(range(len(obj.data.vertices)), key=lambda index:
                               (obj.data.vertices[index].co - query_point).length_squared)
            return query_surface_dg(obj, vertex_index=vertex_index,
                                    neighborhood_rings=neighborhood_rings)
    if obj.type == 'SURFACE':
        return query_surface_dg(obj, coordinates=(u, v))
    if obj.type == 'MESH':
        point = _mesh_bounds_coordinate(obj, (u, v, 0.5))
        return query_surface_dg(obj, point=point, neighborhood_rings=neighborhood_rings)
    raise mv.MathPlotError("来源对照只支持公式曲面、NURBS 曲面和网格")


def _mesh_bounds_coordinate(obj, coordinate):
    if obj.type != 'MESH' or not obj.data.vertices:
        raise mv.MathPlotError("网格来源没有可查询顶点")
    lower = Vector(tuple(min(vertex.co[axis] for vertex in obj.data.vertices) for axis in range(3)))
    upper = Vector(tuple(max(vertex.co[axis] for vertex in obj.data.vertices) for axis in range(3)))
    return tuple(lower[axis] + float(coordinate[axis]) * (upper[axis] - lower[axis])
                 for axis in range(3))


def _closest_surface_query(obj, world_point, *, neighborhood_rings=2):
    """Bounded spatial correspondence. Parametric searches report a numerical local minimum."""
    target = Vector(world_point)
    if obj.type == 'MESH':
        if not obj.data.polygons:
            raise mv.MathPlotError("对应来源没有可投影的面")
        tree = BVHTree.FromPolygons([obj.matrix_world @ vertex.co for vertex in obj.data.vertices],
                                   [tuple(face.vertices) for face in obj.data.polygons])
        location, _normal, face_index, distance = tree.find_nearest(target)
        if location is None:
            raise mv.MathPlotError("找不到来源网格上的对应点")
        local = obj.matrix_world.inverted_safe() @ location
        vertex_index = min(obj.data.polygons[face_index].vertices,
                           key=lambda index: (obj.matrix_world @ obj.data.vertices[index].co - location).length_squared)
        if ("math_plot_definition" in obj and
                mv._current_math_definition(obj)['mode'] in {'FUNCTION_SURFACE', 'PARAMETRIC_SURFACE'}):
            # Refine on the formula rather than comparing to its tessellation.
            pass
        else:
            if ('math_plot_definition' in obj and
                    mv._current_math_definition(obj)['mode'] == 'IMPLICIT_SURFACE'):
                local = _implicit_project(mv._current_math_definition(obj), local)
            query = query_surface_dg(obj, point=local, vertex_index=vertex_index,
                                     neighborhood_rings=neighborhood_rings)
            if query['source_type'] == 'polygon_mesh_fit':
                query['point'] = tuple(local)
            return query, {"method": "world_mesh_bvh_nearest_surface", "face": face_index,
                           "vertex": vertex_index, "world_distance": distance,
                           "status": "POLYHEDRAL_NEAREST" if query['source_type'] == 'polygon_mesh_fit'
                           else "IMPLICIT_FIELD_PROJECTION",
                           "curvature_sample": ("nearest_face_vertex"
                                                if query['source_type'] == 'polygon_mesh_fit' else
                                                "projected_implicit_field")}

    definition = _path_surface_definition(obj)
    if definition.get('mode') not in {'FUNCTION_SURFACE', 'PARAMETRIC_SURFACE'}:
        raise mv.MathPlotError("对应来源需要参数曲面、隐式面或多边形网格")
    spline_indices = ([index for index, spline in enumerate(obj.data.splines)
                       if spline.type == 'NURBS' and spline.point_count_v > 1]
                      if obj.type == 'SURFACE' else [0])
    best = None
    evaluations = 0
    for spline_index in spline_indices:
        candidate_definition = _path_surface_definition(obj, spline_index)
        domains = [_surface_domain(candidate_definition, axis) for axis in range(2)]
        for i in range(9):
            for j in range(9):
                uv = (domains[0][0] + (domains[0][1] - domains[0][0]) * i / 8.0,
                      domains[1][0] + (domains[1][1] - domains[1][0]) * j / 8.0)
                try:
                    dg = _surface_dg(candidate_definition, uv)
                except mv.MathPlotError:
                    continue
                evaluations += 1
                error = (obj.matrix_world @ Vector(dg['point']) - target).length_squared
                if best is None or error < best[0]:
                    best = (error, uv, dg, candidate_definition, spline_index)
    if best is None:
        raise mv.MathPlotError("对应搜索没有找到非退化的曲面点")
    error, uv, dg, definition, spline_index = best
    transform = obj.matrix_world.to_3x3()
    status, iterations = "ITERATION_LIMIT", 0
    for iterations in range(24):
        delta = obj.matrix_world @ Vector(dg['point']) - target
        du, dv = transform @ Vector(dg['du']), transform @ Vector(dg['dv'])
        e, f, g = du.dot(du), du.dot(dv), dv.dot(dv)
        determinant = e * g - f * f
        if determinant <= 1.0e-20:
            status = "DEGENERATE_METRIC"
            break
        gu, gv = du.dot(delta), dv.dot(delta)
        change = ((g * gu - f * gv) / determinant, (e * gv - f * gu) / determinant)
        accepted = False
        for trial in range(10):
            factor = 0.5 ** trial
            next_uv = [uv[axis] - factor * change[axis] for axis in range(2)]
            next_uv = list(_wrap_surface_uv(definition, next_uv))
            for axis in range(2):
                if not definition.get('_periodic_u' if axis == 0 else '_periodic_v'):
                    lower, upper = _surface_domain(definition, axis)
                    next_uv[axis] = max(lower, min(upper, next_uv[axis]))
            try:
                next_dg = _surface_dg(definition, next_uv)
            except mv.MathPlotError:
                continue
            evaluations += 1
            next_error = (obj.matrix_world @ Vector(next_dg['point']) - target).length_squared
            if next_error < error - max(1.0e-18, error * 1.0e-12):
                error, uv, dg = next_error, tuple(next_uv), next_dg
                accepted = True
                break
        if not accepted:
            status = "NUMERICAL_STATIONARY_OR_BOUNDARY"
            break
    query = query_surface_dg(obj, coordinates=uv, spline=spline_index)
    return query, {"method": "coarse_grid_world_metric_gauss_newton", "coordinates": list(uv),
                   "spline": spline_index, "world_distance": math.sqrt(error),
                   "status": status, "iterations": iterations + 1, "evaluations": evaluations,
                   "global_minimum_certified": False}


def compare_surface_sources(source_a, source_b, coordinates_a=(0.5, 0.5),
                            coordinates_b=(0.5, 0.5), *, neighborhood_rings=2, matching='NEAREST'):
    """Compare DG using automatic spatial correspondence or manually paired coordinates."""
    first = _source_query_dg_at_normalized_coordinate(
        source_a, coordinates_a, neighborhood_rings=neighborhood_rings)
    point_a = source_a.matrix_world @ Vector(first["point"])
    if matching == 'NEAREST':
        second, correspondence = _closest_surface_query(source_b, point_a,
                                                        neighborhood_rings=neighborhood_rings)
    elif matching == 'PARAMETERS':
        second = _source_query_dg_at_normalized_coordinate(
            source_b, coordinates_b, neighborhood_rings=neighborhood_rings)
        correspondence = {"method": "user_paired_normalized_coordinates", "status": "MANUAL"}
    else:
        raise mv.MathPlotError("未知的对应点匹配策略")
    point_b = source_b.matrix_world @ Vector(second["point"])
    normal_a = source_a.matrix_world.to_3x3().inverted_safe().transposed() @ Vector(first["normal"])
    normal_b = source_b.matrix_world.to_3x3().inverted_safe().transposed() @ Vector(second["normal"])
    normal_a = _safe_normalized(normal_a, "第一个来源的世界法向退化")
    normal_b = _safe_normalized(normal_b, "第二个来源的世界法向退化")
    angle = math.degrees(math.acos(max(-1.0, min(1.0, normal_a.dot(normal_b)))))
    return {
        "schema": 1,
        "method": "common_surface_dg_adapter",
        "correspondence": correspondence,
        "source_a": source_a.name,
        "source_b": source_b.name,
        "coordinate_a": list(coordinates_a),
        "coordinate_b": list(coordinates_b),
        "query_a": {"type": first["source_type"], "method": first["source_method"],
                    "confidence": first.get("confidence", "UNKNOWN")},
        "query_b": {"type": second["source_type"], "method": second["source_method"],
                    "confidence": second.get("confidence", "UNKNOWN")},
        "world_position_error": (point_a - point_b).length,
        "world_normal_angle_degrees": angle,
        "local_gaussian_curvature_difference": abs(
            first["gaussian_curvature"] - second["gaussian_curvature"]),
        "local_mean_curvature_difference": abs(
            first["mean_curvature"] - second["mean_curvature"]),
        "local_principal_curvature_differences": [
            abs(first["principal_curvatures"][index] - second["principal_curvatures"][index])
            for index in range(2)],
        "coordinate_space": "positions/normals in world space; curvatures in each source local space",
    }


class OBJECT_OT_math_visualization_compare_dg_sources(Operator):
    bl_idname = "object.math_visualization_compare_dg_sources"
    bl_label = "对照公式与 NURBS 微分几何"
    bl_description = "在对应公式参数处比较解析来源、NURBS 拟合和采样网格的误差"
    bl_options = {'REGISTER', 'UNDO'}
    u: FloatProperty(name="公式 U / X", default=0.0, precision=6)
    v: FloatProperty(name="公式 V / Y", default=0.0, precision=6)
    neighborhood_rings: IntProperty(name="网格拟合邻域环数", default=2, min=1, max=8)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'SURFACE' and
                    obj.get("math_plot_output_representation") == "NURBS_FIT" and
                    obj.get("math_plot_source_object"))

    def invoke(self, context, _event):
        source = bpy.data.objects.get(context.active_object.get("math_plot_source_object", ""))
        if source and "math_plot_definition" in source:
            definition = mv._current_math_definition(source)
            self.u = 0.5 * (definition["u_min"] + definition["u_max"])
            self.v = 0.5 * (definition["v_min"] + definition["v_max"])
            if "math_plot_picked_u" in source:
                self.u, self.v = source["math_plot_picked_u"], source["math_plot_picked_v"]
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        self.layout.prop(self, "u")
        self.layout.prop(self, "v")
        self.layout.prop(self, "neighborhood_rings")

    def execute(self, context):
        nurbs = context.active_object
        source = bpy.data.objects.get(nurbs.get("math_plot_source_object", ""))
        try:
            result = compare_formula_surface_sources(
                source, nurbs, (self.u, self.v), neighborhood_rings=self.neighborhood_rings)
            nurbs["math_dg_source_comparison"] = json.dumps(
                result, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        comparison = result["formula_vs_nurbs"]
        self.report({'INFO'}, f"位置 {comparison['position_error']:.3g} · "
                    f"法向 {comparison['normal_angle_degrees']:.3g}° · "
                    f"DG 差异 K {comparison['gaussian_curvature_difference']:.3g}")
        return {'FINISHED'}


class OBJECT_OT_math_visualization_compare_dg_objects(Operator):
    bl_idname = "object.math_visualization_compare_dg_objects"
    bl_label = "对照两个曲面来源"
    bl_description = "自动寻找空间对应点或手工匹配坐标，比较公式、NURBS 和网格的 DG 查询"
    bl_options = {'REGISTER', 'UNDO'}
    source_a_name: EnumProperty(name="来源 A", items=_surface_source_items)
    source_b_name: EnumProperty(name="来源 B", items=_surface_source_items)
    u_a: FloatProperty(name="A 的 U", default=0.5, min=0.0, max=1.0, precision=4)
    v_a: FloatProperty(name="A 的 V", default=0.5, min=0.0, max=1.0, precision=4)
    u_b: FloatProperty(name="B 的 U", default=0.5, min=0.0, max=1.0, precision=4)
    v_b: FloatProperty(name="B 的 V", default=0.5, min=0.0, max=1.0, precision=4)
    neighborhood_rings: IntProperty(name="网格拟合邻域环数", default=2, min=1, max=8)
    matching: EnumProperty(name="对应方式", items=(
        ('NEAREST', "自动空间对应", "在 B 上寻找接近 A 的曲面点，参数曲面为有限数值搜索"),
        ('PARAMETERS', "手工坐标配对", "使用各自归一化 U/V；网格定位至最近顶点")), default='NEAREST')

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and (obj.type in {'MESH', 'SURFACE'} or
                             "math_plot_definition" in obj))

    def invoke(self, context, _event):
        source_a = context.active_object
        self.source_a_name = source_a.name
        selected = [obj for obj in context.selected_objects if obj != source_a and
                    obj.type in {'MESH', 'SURFACE'}]
        if selected:
            self.source_b_name = selected[0].name
        return context.window_manager.invoke_props_dialog(self, width=500)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "source_a_name")
        layout.prop(self, "source_b_name")
        layout.prop(self, "matching")
        for label, u_name, v_name in (("A", "u_a", "v_a"), ("B", "u_b", "v_b")):
            row = layout.row(align=True)
            row.enabled = label == 'A' or self.matching == 'PARAMETERS'
            row.label(text=f"来源 {label} 归一化位置")
            row.prop(self, u_name)
            row.prop(self, v_name)
        layout.prop(self, "neighborhood_rings")
        layout.label(text="自动对应使用世界距离；曲率在各自对象局部单位下比较")

    def execute(self, _context):
        source_a = bpy.data.objects.get(self.source_a_name)
        source_b = bpy.data.objects.get(self.source_b_name)
        if not source_a or not source_b or source_a == source_b:
            self.report({'ERROR'}, "请选择两个不同的曲面来源")
            return {'CANCELLED'}
        try:
            result = compare_surface_sources(
                source_a, source_b, (self.u_a, self.v_a), (self.u_b, self.v_b),
                neighborhood_rings=self.neighborhood_rings, matching=self.matching)
            payload = json.dumps(result, ensure_ascii=False, sort_keys=True,
                                 separators=(",", ":"), allow_nan=False)
            source_a["math_dg_source_comparison"] = payload
            source_a["math_dg_source_comparison_other"] = source_b.name
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, f"位置差 {result['world_position_error']:.4g} · "
                    f"法向差 {result['world_normal_angle_degrees']:.3g}° · "
                    f"K 差 {result['local_gaussian_curvature_difference']:.3g}")
        return {'FINISHED'}


class OBJECT_OT_math_visualization_surface_integrate(Operator):
    bl_idname = "object.math_visualization_surface_integrate"
    bl_label = "追踪曲面的特征线"
    bl_description = "积分主曲率线、渐近线或初值测地线，并计算平行移动标架"
    bl_options = {'REGISTER', 'UNDO'}
    mode: EnumProperty(name="曲面线", items=(
        ('PRINCIPAL', "主曲率线", "主曲率方向的积分曲线"),
        ('ASYMPTOTIC', "渐近线", "第二基本形式为零的方向场"),
        ('GEODESIC', "测地线", "在曲面上给定初值的测地线")), default='PRINCIPAL')
    u: FloatProperty(name="种子 U / X", default=0.0, precision=5)
    v: FloatProperty(name="种子 V / Y", default=0.0, precision=5)
    seed_x: FloatProperty(name="种子 X", default=0.0, precision=5)
    seed_y: FloatProperty(name="种子 Y", default=0.0, precision=5)
    seed_z: FloatProperty(name="种子 Z", default=0.0, precision=5)
    direction_x: FloatProperty(name="初始方向 X", default=1.0, precision=5)
    direction_y: FloatProperty(name="初始方向 Y", default=0.0, precision=5)
    direction_z: FloatProperty(name="初始方向 Z", default=0.0, precision=5)
    step: FloatProperty(name="弧长步长", default=0.03, min=1.0e-5, max=10.0, precision=5)
    tolerance: FloatProperty(name="参数步长误差", default=1.0e-4, min=1.0e-8, max=0.1, precision=6)
    max_steps: IntProperty(name="单向最大步数", default=128, min=2, max=_INTEGRATION_STEP_LIMIT)
    spline: IntProperty(name="NURBS 样条", default=0, min=0, max=32767)
    create_preview: bpy.props.BoolProperty(name="先生成预览", default=False,
                                            description="创建可确认或取消的路径预览记录")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if not obj or obj.type not in {'MESH', 'SURFACE'}:
            return False
        if obj.type == 'MESH' and "math_plot_definition" not in obj:
            return bool(len(obj.data.polygons))
        if obj.type == 'SURFACE':
            return any(spline.type == 'NURBS' and spline.point_count_v > 1
                       for spline in obj.data.splines)
        if "math_plot_definition" not in obj:
            return False
        try:
            mode = json.loads(obj["math_plot_definition"]).get("mode")
            if obj.type == 'SURFACE':
                return (obj.get("math_plot_output_representation") == "NURBS_FIT" and mode in {
                    "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"})
            return mode == "IMPLICIT_SURFACE" or mode in {
                "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}
        except (ValueError, TypeError):
            return False

    def invoke(self, context, _event):
        source = context.active_object
        definition = _path_surface_definition(source, self.spline)
        if definition.get("mode") in {"IMPLICIT_SURFACE", "POLYGON_MESH"}:
            self.mode = 'GEODESIC'
            if "math_plot_picked_position" in source:
                try:
                    position = json.loads(source["math_plot_picked_position"])
                    self.seed_x, self.seed_y, self.seed_z = source.matrix_world.inverted_safe() @ Vector(position)
                except (ValueError, TypeError):
                    pass
            elif source.data.vertices:
                self.seed_x, self.seed_y, self.seed_z = _default_xyz_path_seed(source, definition)
        elif definition.get("_nurbs_object") is not None:
            self.u = self.v = 0.5
            native = context.window_manager.get("differential_geometry")
            if native and native.get("source_object") == source and native.get("is_surface"):
                self.u, self.v = float(native.get("u", 0.5)), float(native.get("v", 0.5))
        else:
            self.u, self.v = _picked_formula_surface_seed(source, definition)
        return context.window_manager.invoke_props_dialog(self, width=500)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "mode")
        definition = _path_surface_definition(_context.active_object, self.spline)
        if definition.get("mode") in {"IMPLICIT_SURFACE", "POLYGON_MESH"}:
            row = layout.row(align=True)
            row.prop(self, "seed_x")
            row.prop(self, "seed_y")
            layout.prop(self, "seed_z")
            layout.label(text=("XYZ 种子会投影到 F(x,y,z)=level" if
                               definition["mode"] == "IMPLICIT_SURFACE" else
                               "XYZ 种子投影到最近三角面；边界/非流形处停止"))
        else:
            row = layout.row(align=True)
            row.prop(self, "u")
            row.prop(self, "v")
        if self.mode == 'GEODESIC':
            layout.label(text="测地线初始方向（局部 XYZ）")
            row = layout.row(align=True)
            row.prop(self, "direction_x")
            row.prop(self, "direction_y")
            row.prop(self, "direction_z")
        row = layout.row(align=True)
        row.prop(self, "step")
        tolerance_row = row.row(align=True)
        tolerance_row.enabled = definition.get('mode') != 'POLYGON_MESH'
        tolerance_row.prop(self, "tolerance")
        if definition.get('mode') == 'POLYGON_MESH':
            layout.label(text="网格步进不应用误差容差；路径误差尚未估计", icon='INFO')
        layout.prop(self, "max_steps")
        if _context.active_object.type == 'SURFACE':
            layout.prop(self, "spline")
        layout.prop(self, "create_preview")

    def execute(self, context):
        source = context.active_object
        definition = _path_surface_definition(source, self.spline)
        mode = self.mode
        xyz_seed = definition.get("mode") in {"IMPLICIT_SURFACE", "POLYGON_MESH"}
        seed = ((self.seed_x, self.seed_y, self.seed_z) if xyz_seed else (self.u, self.v))
        try:
            result = _trace_surface_path(
                definition, seed, mode,
                step=self.step, tolerance=self.tolerance, max_steps=self.max_steps,
                direction=(self.direction_x, self.direction_y, self.direction_z))
            settings = {"mode": mode, "seed": list(seed),
                        "seed_space": "object_local_xyz" if xyz_seed else "surface_parameters",
                        "step": self.step,
                        "tolerance": self.tolerance, "max_steps": self.max_steps,
                        "direction": [self.direction_x, self.direction_y, self.direction_z],
                        "spline": self.spline}
            path_object = _store_path_object(context, source, definition, result, settings,
                                             preview=self.create_preview)
            context.view_layer.objects.active = path_object
            action = "路径预览已生成，可在 DG 面板确认或取消" if self.create_preview else "路径已提交"
            self.report({'INFO'}, f"{action}；{len(result['branches'])} 条分支")
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_math_visualization_surface_measure(Operator):
    bl_idname = "object.math_visualization_surface_measure"
    bl_label = "估计公式曲线长度或曲面面积"
    bl_description = "用递进数值积分估计曲线长度或曲面面积并记录收敛误差"
    bl_options = {'REGISTER', 'UNDO'}
    kind: EnumProperty(name="测量量", items=(
        ('CURVE_LENGTH', "曲线长度", "对显式公式曲线积分速度"),
        ('SURFACE_AREA', "曲面面积", "对显式公式曲面面积元积分")), default='SURFACE_AREA')
    tolerance: FloatProperty(name="误差容差", default=1.0e-4, min=1.0e-9, max=1.0, precision=7)
    initial_resolution: IntProperty(name="初始分辨率", default=16, min=4, max=128)
    max_resolution: IntProperty(name="最大曲面分辨率", default=128, min=8, max=512)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if not obj or "math_plot_definition" not in obj:
            return False
        try:
            mode = json.loads(obj["math_plot_definition"]).get("mode")
            return mode in {"Y_FUNCTION", "PARAMETRIC_CURVE", "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}
        except (ValueError, TypeError):
            return False

    def execute(self, context):
        obj = context.active_object
        definition = mv._current_math_definition(obj)
        mode = definition["mode"]
        kind = ("CURVE_LENGTH" if mode in {"Y_FUNCTION", "PARAMETRIC_CURVE"} else "SURFACE_AREA")
        try:
            result = estimate_integral(definition, kind, tolerance=self.tolerance,
                                       initial_resolution=self.initial_resolution,
                                       max_resolution=self.max_resolution)
        except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        obj["math_dg_last_integral"] = json.dumps(
            result, sort_keys=True, separators=(",", ":"), allow_nan=False)
        obj["math_dg_integral_derivative_source"] = "analytic_forward_mode"
        status = "已收敛" if result["converged"] else "达到预算上限，未满足容差"
        self.report({'INFO'}, f"{kind} {result['value']:.8g} ± {result['error_estimate']:.3g}（{status}）")
        return {'FINISHED'}


class OBJECT_OT_math_visualization_field_integral(Operator):
    bl_idname = "object.math_visualization_field_integral"
    bl_label = "计算公式场积分"
    bl_description = "对显式公式曲线或曲面计算标量积分、向量功积分或通量"
    bl_options = {'REGISTER', 'UNDO'}
    kind: EnumProperty(name="积分类型", items=(
        ('SCALAR_LINE', "标量线积分 ∫f ds", "沿曲线对标量场按弧长积分"),
        ('VECTOR_LINE', "向量功积分 ∫F·dr", "沿曲线计算向量场功"),
        ('SCALAR_SURFACE', "标量曲面积分 ∫f dA", "曲面上的标量面积积分"),
        ('VECTOR_FLUX', "向量通量 ∫F·n dA", "按参数化定向计算向量场通量")), default='SCALAR_SURFACE')
    scalar_expression: StringProperty(name="标量场 f(x,y,z)", default="1", maxlen=2048)
    field_x: StringProperty(name="F x / P", default="0", maxlen=2048)
    field_y: StringProperty(name="F y / Q", default="0", maxlen=2048)
    field_z: StringProperty(name="F z / R", default="1", maxlen=2048)
    tolerance: FloatProperty(name="误差容差", default=1.0e-4, min=1.0e-9, max=1.0, precision=7)
    initial_resolution: IntProperty(name="初始分辨率", default=16, min=4, max=128)
    max_resolution: IntProperty(name="最大分辨率", default=128, min=8, max=512)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if not obj or "math_plot_definition" not in obj:
            return False
        try:
            return json.loads(obj["math_plot_definition"]).get("mode") in {
                "Y_FUNCTION", "PARAMETRIC_CURVE", "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}
        except (ValueError, TypeError):
            return False

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "kind")
        if self.kind in {"SCALAR_LINE", "SCALAR_SURFACE"}:
            layout.prop(self, "scalar_expression")
        else:
            row = layout.row(align=True)
            row.prop(self, "field_x")
            row.prop(self, "field_y")
            layout.prop(self, "field_z")
        row = layout.row(align=True)
        row.prop(self, "tolerance")
        row.prop(self, "initial_resolution")
        layout.prop(self, "max_resolution")
        layout.label(text="场坐标与公式对象局部坐标一致")

    def execute(self, context):
        obj = context.active_object
        try:
            definition = mv._current_math_definition(obj)
            expressions = ({"scalar": self.scalar_expression} if self.kind in {
                "SCALAR_LINE", "SCALAR_SURFACE"} else
                {"x": self.field_x, "y": self.field_y, "z": self.field_z})
            result = estimate_field_integral(
                definition, self.kind, expressions, tolerance=self.tolerance,
                initial_resolution=self.initial_resolution, max_resolution=self.max_resolution)
        except (mv.MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        obj["math_dg_last_integral"] = json.dumps(
            result, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
        self.report({'INFO'}, f"{self.kind}: {result['value']:.8g} ± "
                    f"{result['error_estimate']:.3g}；"
                    f"{'已收敛' if result['converged'] else '分辨率/采样预算已用尽'}")
        return {'FINISHED'}


def _definition_signature(definition):
    stable = {key: value for key, value in definition.items() if not key.startswith("_")}
    payload = json.dumps(stable, ensure_ascii=False, sort_keys=True,
                         separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _source_identifier(source, *, create=True):
    if source.type == 'SURFACE':
        if not source.get("math_dg_object_id"):
            if not create:
                return ""
            source["math_dg_object_id"] = str(uuid.uuid4())
        return "NURBS:" + str(source["math_dg_object_id"])
    object_id = source.get("math_plot_id", "")
    if object_id:
        return "FORMULA:" + str(object_id)
    if source.type == 'MESH':
        if not source.get("math_dg_object_id"):
            if not create:
                return ""
            source["math_dg_object_id"] = str(uuid.uuid4())
        return "MESH:" + str(source["math_dg_object_id"])
    return ""


def _source_signature(source, definition):
    stable = ({key: value for key, value in definition.items() if not key.startswith("_")}
              if definition else {})
    record = {"definition": stable, "source_type": source.type}
    if source.type == 'SURFACE':
        splines = []
        for spline in source.data.splines:
            splines.append({
                "type": spline.type,
                "order_u": int(spline.order_u),
                "order_v": int(spline.order_v),
                "cyclic_u": bool(spline.use_cyclic_u),
                "cyclic_v": bool(spline.use_cyclic_v),
                "points": [list(point.co) for point in spline.points],
            })
        record["nurbs_splines"] = splines
    elif source.type == 'MESH' and definition and definition.get("mode") == "POLYGON_MESH":
        record["mesh_vertices"] = [tuple(vertex.co) for vertex in source.data.vertices]
        record["mesh_faces"] = [tuple(polygon.vertices) for polygon in source.data.polygons]
    payload = json.dumps(record, ensure_ascii=False, sort_keys=True,
                         separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _path_source(source_id):
    if source_id.startswith("NURBS:"):
        object_id = source_id.removeprefix("NURBS:")
        return next((obj for obj in bpy.data.objects
                     if obj.type == 'SURFACE' and obj.get("math_dg_object_id", "") == object_id), None)
    if source_id.startswith("FORMULA:"):
        object_id = source_id.removeprefix("FORMULA:")
        return next((obj for obj in bpy.data.objects
                     if obj.get("math_plot_id", "") == object_id and
                     obj.get("math_plot_output_representation") != "NURBS_FIT" and
                     "math_plot_definition" in obj), None)
    if source_id.startswith("MESH:"):
        object_id = source_id.removeprefix("MESH:")
        return next((obj for obj in bpy.data.objects
                     if obj.type == 'MESH' and obj.get("math_dg_object_id", "") == object_id), None)
    return None


def _path_is_stale(path):
    source = _path_source(path.get("math_dg_source_id", ""))
    if source is None:
        return True
    try:
        definition = _path_surface_definition(source)
        signature = _source_signature(source, definition)
    except (ValueError, TypeError, mv.MathPlotError):
        return True
    return signature != path.get("math_dg_source_signature", "")


def compare_path_objects(path_a, path_b):
    """Compare two saved path geometries in world space using symmetric sampled distance."""
    if not path_a or not path_b or path_a == path_b:
        raise mv.MathPlotError("路径对照需要两个不同的路径对象")
    try:
        result_a = json.loads(path_a["math_dg_path_result"])
        result_b = json.loads(path_b["math_dg_path_result"])
    except (KeyError, ValueError, TypeError) as exc:
        raise mv.MathPlotError("选中的对象缺少有效路径结果") from exc

    def world_branches(path, result):
        return [[path.matrix_world @ Vector(point) for point in branch.get("points", ())]
                for branch in result.get("branches", ())]

    branches_a, branches_b = world_branches(path_a, result_a), world_branches(path_b, result_b)
    points_a = [point for branch in branches_a for point in branch]
    points_b = [point for branch in branches_b for point in branch]
    if not points_a or not points_b:
        raise mv.MathPlotError("路径没有可比较的采样点")
    tree_a, tree_b = KDTree(len(points_a)), KDTree(len(points_b))
    for index, point in enumerate(points_a):
        tree_a.insert(point, index)
    for index, point in enumerate(points_b):
        tree_b.insert(point, index)
    tree_a.balance()
    tree_b.balance()
    distances_a = [tree_b.find(point)[2] for point in points_a]
    distances_b = [tree_a.find(point)[2] for point in points_b]
    all_distances = distances_a + distances_b
    length_a = sum((branch[index + 1] - branch[index]).length
                   for branch in branches_a for index in range(len(branch) - 1))
    length_b = sum((branch[index + 1] - branch[index]).length
                   for branch in branches_b for index in range(len(branch) - 1))
    return {
        "schema": 1,
        "method": "symmetric_nearest_sample_world_space",
        "path_a": path_a.name,
        "path_b": path_b.name,
        "source_a": path_a.get("math_dg_source_object", ""),
        "source_b": path_b.get("math_dg_source_object", ""),
        "mode_a": result_a.get("mode", ""),
        "mode_b": result_b.get("mode", ""),
        "branch_count_a": len(branches_a),
        "branch_count_b": len(branches_b),
        "sample_count_a": len(points_a),
        "sample_count_b": len(points_b),
        "mean_symmetric_distance": sum(all_distances) / len(all_distances),
        "sampled_hausdorff_distance": max(all_distances),
        "hausdorff_is_sampled_estimate": True,
        "length_a": length_a,
        "length_b": length_b,
        "length_difference": abs(length_a - length_b),
        "distance_space": "world",
    }


def mark_source_paths_stale(source):
    """Refresh persisted stale flags whenever a formula source is rebuilt."""
    source_id = _source_identifier(source) if source else ""
    if not source_id:
        return
    signature = _source_signature(source, _path_surface_definition(source))
    for path in bpy.data.objects:
        if path.get("math_dg_source_id") == source_id and "math_dg_path_result" in path:
            path["math_dg_stale"] = signature != path.get("math_dg_source_signature", "")


def _path_seed_sample(definition, result):
    seed = result["seed"]
    if definition.get("mode") in {"IMPLICIT_SURFACE", "POLYGON_MESH"}:
        distance = lambda point, uv: mv._point_distance(point, seed)
    else:
        def distance(_point, uv):
            total = 0.0
            for axis, key in enumerate(("_periodic_u", "_periodic_v")):
                delta = float(uv[axis]) - float(seed[axis])
                if definition.get(key):
                    lower, upper = _surface_domain(definition, axis)
                    span = upper - lower
                    if span > 0.0:
                        delta = (delta + 0.5 * span) % span - 0.5 * span
                total += delta * delta
            return total

    branches = result["branches"]
    if result.get("mode") == "GEODESIC" and len(branches) > 1:
        return branches[1], 0
    return min(((branch, index) for branch in branches
                for index, (point, uv) in enumerate(zip(branch["points"], branch["uv"]))),
               key=lambda item: distance(item[0]["points"][item[1]], item[0]["uv"][item[1]]))


def _store_path_object(context, source, definition, result, settings, *, preview=False, target=None):
    lines = [[(None, tuple(point)) for point in branch["points"]]
             for branch in result["branches"]]
    seed_branch, seed_index = _path_seed_sample(definition, result)
    seed = Vector(seed_branch["points"][seed_index])
    seed_normal = Vector(seed_branch["normals"][seed_index]).normalized()
    first_points = seed_branch["points"]
    if result.get("mode") == "GEODESIC" and len(result["branches"]) > 1:
        seed_tangent = Vector(first_points[min(seed_index + 1, len(first_points) - 1)]) - seed
    elif seed_index > 0 and seed_index + 1 < len(first_points):
        seed_tangent = Vector(first_points[seed_index + 1]) - Vector(first_points[seed_index - 1])
    elif seed_index + 1 < len(first_points):
        seed_tangent = Vector(first_points[seed_index + 1]) - seed
    elif seed_index > 0:
        seed_tangent = seed - Vector(first_points[seed_index - 1])
    else:
        seed_tangent = Vector((0.0, 0.0, 0.0))
    if seed_tangent.length > 1.0e-12:
        seed_tangent.normalize()
        seed_tangent -= seed_normal * seed_tangent.dot(seed_normal)
    if seed_tangent.length > 1.0e-12:
        seed_tangent.normalize()
        side = seed_normal.cross(seed_tangent)
        radius = max(0.01, min(float(settings["step"]) * 0.18, 0.08))
        marker = [tuple(seed + radius * (math.cos(index * math.tau / 32.0) * seed_tangent +
                                math.sin(index * math.tau / 32.0) * side))
                  for index in range(33)]
        lines.append([(None, point) for point in marker])
        arrow_tip = seed + radius * 3.0 * seed_tangent
        arrow_base = arrow_tip - radius * 0.8 * seed_tangent
        arrow_side = radius * 0.45 * side
        lines.append([(None, tuple(seed)), (None, tuple(arrow_tip))])
        lines.append([(None, tuple(arrow_base - arrow_side),),
                      (None, tuple(arrow_tip)),
                      (None, tuple(arrow_base + arrow_side))])
    geometry = {"kind": "CURVE", "lines": lines, "closed_lines": [False] * len(lines)}
    curve_data = mv._make_geometry_data(source.name + " DG Path", definition, geometry)
    curve_data.bevel_depth = 0.002
    curve_data.bevel_resolution = 2
    if target is None:
        path = bpy.data.objects.new(source.name + " " + settings["mode"].title(), curve_data)
        context.collection.objects.link(path)
    else:
        path = target
        path.data = curve_data
    path.parent = source
    path.matrix_parent_inverse = Matrix.Identity(4)
    path.location = (0.0, 0.0, 0.0)
    path.rotation_euler = (0.0, 0.0, 0.0)
    path.scale = (1.0, 1.0, 1.0)
    path["math_dg_source_object"] = source.name
    path["math_dg_source_id"] = _source_identifier(source)
    path["math_dg_source_signature"] = _source_signature(source, definition)
    path["math_dg_definition_snapshot"] = json.dumps(
        {key: value for key, value in definition.items() if not key.startswith("_")},
        ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
    path["math_dg_settings"] = json.dumps(
        settings, sort_keys=True, separators=(",", ":"), allow_nan=False)
    path["math_dg_path_result"] = json.dumps(
        result, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
    path["math_dg_derivative_source"] = result["derivative_source"]
    path["math_dg_preview"] = bool(preview)
    path["math_dg_stale"] = False
    path["math_dg_visible"] = True
    path.hide_render = bool(preview)
    path.color = (1.0, 0.32, 0.06, 1.0) if preview else (0.12, 0.75, 0.95, 1.0)
    mv._ensure_math_pick_draw_handler()
    return path


def _default_xyz_path_seed(source, definition):
    if definition.get('mode') == 'POLYGON_MESH':
        topology = _mesh_path_topology(source)
        center = sum((vertex.co for vertex in source.data.vertices), Vector()) / len(source.data.vertices)
        candidates = []
        for triangle in topology['triangles']:
            a, b, c = (source.data.vertices[index].co for index in triangle)
            if (b - a).cross(c - a).length_squared > 1e-20:
                candidates.append((a + b + c) / 3.0)
        if not candidates:
            raise mv.MathPlotError("网格没有非退化三角面可作为路径种子")
        return min(candidates, key=lambda point: (point - center).length_squared)
    return source.data.vertices[0].co.copy()


def _path_chip_source_and_defaults(obj):
    source = obj
    saved_settings = None
    if obj and "math_dg_path_result" in obj:
        source = _path_source(obj.get("math_dg_source_id", ""))
        try:
            saved_settings = json.loads(obj.get("math_dg_settings", "{}"))
        except (ValueError, TypeError):
            saved_settings = None
    if source is None:
        raise mv.MathPlotError("路径来源对象已经删除")
    definition = _path_surface_definition(source)
    if saved_settings is not None:
        return source, definition, saved_settings
    xyz_seed = definition.get("mode") in {"IMPLICIT_SURFACE", "POLYGON_MESH"}
    if xyz_seed:
        position = None
        if "math_plot_picked_position" in source:
            try:
                position = json.loads(source["math_plot_picked_position"])
                position = source.matrix_world.inverted_safe() @ Vector(position)
            except (ValueError, TypeError, RuntimeError):
                position = None
        if position is None and source.data.vertices:
            position = _default_xyz_path_seed(source, definition)
        if position is None:
            raise mv.MathPlotError("曲面网格没有可用的种子点")
        seed = list(position)
        mode = "GEODESIC"
    elif definition.get("_nurbs_object") is not None:
        seed = [0.5, 0.5]
        mode = "GEODESIC"
    else:
        seed = list(_picked_formula_surface_seed(source, definition))
        mode = "GEODESIC"
    settings = {"mode": mode, "seed": seed,
                "seed_space": "object_local_xyz" if xyz_seed else "surface_parameters",
                "step": 0.03, "tolerance": 1.0e-4, "max_steps": 128,
                "direction": [1.0, 0.0, 0.0], "spline": 0}
    return source, definition, settings


def _path_chip_fields(settings):
    xyz = settings.get("seed_space") == "object_local_xyz"
    fields = [{"label": "路径类型", "kind": "mode"}]
    seed_labels = ("X", "Y", "Z") if xyz else ("U", "V")
    for index, label in enumerate(seed_labels):
        fields.append({"label": f"种子 {label}", "kind": "seed", "index": index})
    if settings.get("mode") == "GEODESIC":
        for index, label in enumerate("XYZ"):
            fields.append({"label": f"切向 {label}", "kind": "direction", "index": index})
    fields.extend(({"label": "弧长步长", "kind": "step"},
                   {"label": "误差容差", "kind": "tolerance"},
                   {"label": "单向步数", "kind": "max_steps"}))
    return fields


def _path_chip_field_value(settings, field):
    kind = field["kind"]
    if kind == "mode":
        return settings["mode"]
    if kind == "seed":
        return settings["seed"][field["index"]]
    if kind == "direction":
        return settings["direction"][field["index"]]
    return settings[kind]


class VIEW3D_GGT_math_dg_path_chips(GizmoGroup):
    bl_idname = "VIEW3D_GGT_math_dg_path_chips"
    bl_label = "Differential Geometry View Chips"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'PERSISTENT', 'SHOW_MODAL_ALL'}

    @classmethod
    def poll(cls, context):
        return bool(_MATH_DG_ACTIVE_CHIPS.get(mv._math_pick_viewport_key(context.window, context.area)))

    def setup(self, _context):
        self._chips = []
        for _index in range(10):
            chip = self.gizmos.new("GIZMO_GT_view_chip")
            chip.use_script_text = True
            chip.hide_select = True
            chip.use_draw_modal = True
            self._chips.append(chip)

    def draw_prepare(self, context):
        operator = _MATH_DG_ACTIVE_CHIPS.get(mv._math_pick_viewport_key(context.window, context.area))
        if operator is None:
            return
        fields = _path_chip_fields(operator._settings)
        x0, _bottom, width, _height, ytop = operator._chip_bounds
        for index, chip in enumerate(self._chips):
            chip.hide = index >= len(fields)
            if chip.hide:
                continue
            field = fields[index]
            value = _path_chip_field_value(operator._settings, field)
            selected = index == operator._selected_field
            mesh_tolerance = (field['kind'] == 'tolerance' and
                              operator._definition.get('mode') == 'POLYGON_MESH')
            text = (operator._number_buffer if selected and operator._number_buffer else
                    (str(value) if field['kind'] in {'mode', 'max_steps'} else f"{value:.6g}"))
            chip.text = ("容差：网格不应用" if mesh_tolerance else f"{field['label']}   {text}")
            chip.enabled = not mesh_tolerance
            chip.active = selected
            chip.editing = selected and bool(operator._number_buffer)
            chip.warn = selected and operator._error
            chip.matrix_basis.translation = (x0 + width * 0.5, ytop - 42.0 - index * 24.0, 0.0)
        operator._native_chip_count = len(fields)


def _draw_math_dg_path_chip(operator):
    context = bpy.context
    area, region = context.area, context.region
    if (not area or area.type != 'VIEW_3D' or not region or region.type != 'WINDOW' or
            area.as_pointer() != operator._area_pointer):
        return
    try:
        settings = operator._settings
        fields = _path_chip_fields(settings)
        width, row_height = 292.0, 24.0
        x0, ytop = max(10.0, region.width - width - 110.0), region.height - 24.0
        height = 38.0 + row_height * len(fields) + 42.0
        y0 = ytop - height
        gpu.state.blend_set('ALPHA')
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')

        def rectangle(left, bottom, right, top, color):
            batch = batch_for_shader(shader, 'TRIS', {"pos": [
                (left, bottom), (right, bottom), (right, top),
                (left, bottom), (right, top), (left, top)]})
            shader.bind()
            shader.uniform_float("color", color)
            batch.draw(shader)

        # Native gizmos draw before POST_PIXEL callbacks; keep their rows uncovered.
        rectangle(x0, y0, x0 + width, y0 + 42.0, (0.025, 0.035, 0.05, 0.95))
        rectangle(x0, ytop - 28.0, x0 + width, ytop,
                  (0.10, 0.24, 0.34, 0.98))
        blf.size(0, 11)
        blf.color(0, 0.95, 0.98, 1.0, 1.0)
        blf.position(0, x0 + 10.0, ytop - 19.0, 0.0)
        blf.draw(0, "DG View Chip · 点击字段后拖动或输入")
        blf.size(0, 10)
        blf.color(0, 0.70, 0.78, 0.84, 1.0)
        blf.position(0, x0 + 9.0, y0 + 26.0, 0.0)
        blf.draw(0, "↑/↓ 选字段 · ←/→ 微调 · Enter 确认 · Esc 取消")
        status = operator._status or "路径预览会随字段变化更新"
        blf.color(0, 1.0, 0.62 if operator._error else 0.82, 0.30 if operator._error else 0.48, 1.0)
        blf.position(0, x0 + 9.0, y0 + 10.0, 0.0)
        while len(status) > 1 and blf.dimensions(0, status)[0] > width - 18.0:
            status = status[:-2] + '…'
        blf.draw(0, status)
        operator._chip_bounds = (x0, y0, width, height, ytop)
    except (RuntimeError, ValueError, TypeError, KeyError, AttributeError, IndexError):
        pass
    finally:
        try:
            gpu.state.blend_set('NONE')
        except RuntimeError:
            pass


class OBJECT_OT_math_dg_path_chip(Operator):
    bl_idname = "object.math_dg_path_chip"
    bl_label = "交互编辑 DG 路径"
    bl_description = "在 3D 视口以浮动 Chip 交互编辑种子、切向和积分精度"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(context.area and context.area.type == 'VIEW_3D' and obj and
                    ("math_dg_path_result" in obj or obj.type in {'MESH', 'SURFACE'}))

    def invoke(self, context, _event):
        global _MATH_DG_ACTIVE_CHIP
        try:
            self._source, self._definition, self._settings = _path_chip_source_and_defaults(
                context.active_object)
            if self._definition.get("mode") not in {
                    "FUNCTION_SURFACE", "PARAMETRIC_SURFACE", "IMPLICIT_SURFACE", "POLYGON_MESH"}:
                raise mv.MathPlotError("DG View Chip 需要可查询的曲面来源")
            self._source_name = self._source.name
            self._source_id = _source_identifier(self._source)
            self._preview = None
            self._area = context.area
            self._area_pointer = context.area.as_pointer()
            self._viewport_key = mv._math_pick_viewport_key(context.window, context.area)
            if self._viewport_key in _MATH_DG_ACTIVE_CHIPS:
                raise mv.MathPlotError("当前视口已有 DG Chip 编辑器")
            self._region = next((region for region in context.area.regions
                                 if region.type == 'WINDOW'), None)
            if self._region is None:
                raise mv.MathPlotError("找不到 3D 视口窗口区域")
            self._selected_field = 0
            self._number_buffer = ""
            self._drag_origin = None
            self._dirty = False
            self._generation = 0
            self._error = False
            self._status = ""
            self._trace_steps = None
            self._trace_signature = ""
            self._confirm_requested = False
            self._chip_bounds = (0.0, 0.0, 0.0, 0.0, 0.0)
            self._draw_handle = bpy.types.SpaceView3D.draw_handler_add(
                _draw_math_dg_path_chip, (self,), 'WINDOW', 'POST_PIXEL')
            self._native_chip_count = 0
            _MATH_DG_ACTIVE_CHIPS[self._viewport_key] = self
            _MATH_DG_ACTIVE_CHIP = self
            self._timer = context.window_manager.event_timer_add(0.08, window=context.window)
            if not self._begin_rebuild():
                self._close(context, cancel=True)
                return {'CANCELLED'}
            context.workspace.status_text_set("DG View Chip：选择字段并编辑；Enter 确认，Esc 取消")
            context.window_manager.modal_handler_add(self)
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, KeyError) as exc:
            if getattr(self, "_draw_handle", None) is not None:
                self._close(context, cancel=True)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}

    def _selected(self):
        fields = _path_chip_fields(self._settings)
        return fields[min(self._selected_field, len(fields) - 1)]

    def _set_field(self, field, value):
        if not math.isfinite(value):
            raise mv.MathPlotError("字段必须是有限数值")
        kind = field["kind"]
        if kind == "mode":
            modes = ("GEODESIC", "PRINCIPAL", "ASYMPTOTIC")
            old = self._settings["mode"]
            self._settings["mode"] = modes[(modes.index(old) + int(value)) % len(modes)]
        elif kind == "seed":
            self._settings["seed"][field["index"]] = float(value)
        elif kind == "direction":
            self._settings["direction"][field["index"]] = float(value)
        elif kind == "max_steps":
            self._settings[kind] = max(2, min(_INTEGRATION_STEP_LIMIT, int(round(value))))
        elif kind == "step":
            self._settings[kind] = max(1.0e-5, min(10.0, float(value)))
        elif kind == "tolerance":
            if self._definition.get('mode') == 'POLYGON_MESH':
                self._number_buffer = ""
                self._status = "网格步进不应用容差；路径误差未估计"
                return
            self._settings[kind] = max(1.0e-8, min(0.1, float(value)))
        self._number_buffer = ""
        self._generation += 1
        self._dirty = True
        self._error = False

    def _adjust_selected(self, amount):
        field = self._selected()
        if field["kind"] == "mode":
            self._set_field(field, amount)
            return
        current = float(_path_chip_field_value(self._settings, field))
        if field["kind"] == "max_steps":
            delta = int(amount)
        elif field["kind"] == "step":
            delta = amount * max(0.001, current * 0.05)
        elif field["kind"] == "tolerance":
            delta = amount * max(1.0e-6, current * 0.1)
        elif field["kind"] == "direction":
            delta = amount * 0.05
        else:
            delta = amount * max(0.001, float(self._settings["step"]) * 0.1)
        self._set_field(field, current + delta)

    def _begin_rebuild(self):
        generation = self._generation
        source = bpy.data.objects.get(self._source_name)
        if source is None or _source_identifier(source) != self._source_id:
            self._status, self._error = "来源已删除或替换", True
            return False
        try:
            definition = _path_surface_definition(source, self._settings.get("spline", 0))
            self._trace_signature = _source_signature(source, definition)
            self._trace_definition = definition
            self._trace_seed = tuple(self._settings["seed"])
            self._trace_generation = generation
            self._trace_steps = _trace_surface_path_steps(
                definition, self._trace_seed, self._settings["mode"], step=self._settings["step"],
                tolerance=self._settings["tolerance"], max_steps=self._settings["max_steps"],
                direction=tuple(self._settings["direction"]))
            self._status, self._error = "路径增量计算中…", False
            self._dirty = False
            return True
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self._trace_steps = None
            self._status, self._error = str(exc), True
            self._dirty = False
            return False

    def _advance_rebuild(self, context):
        if self._trace_steps is None:
            return False
        start_time = time.perf_counter()
        try:
            while time.perf_counter() - start_time < 0.012:
                next(self._trace_steps)
            return True
        except StopIteration as completed:
            result = completed.value
            self._trace_steps = None
            if self._trace_generation != self._generation:
                return False
            source = bpy.data.objects.get(self._source_name)
            if source is None or _source_identifier(source) != self._source_id:
                self._status, self._error = "来源已删除或替换", True
                return False
            current_definition = _path_surface_definition(source, self._settings.get("spline", 0))
            if self._trace_signature != _source_signature(source, current_definition):
                self._status, self._dirty = "来源变化，丢弃旧代次并重算", True
                return False
            settings = dict(self._settings)
            settings["seed"] = list(self._trace_seed)
            try:
                old_curve = self._preview.data if self._preview is not None else None
            except ReferenceError:
                self._preview, old_curve = None, None
            self._preview = _store_path_object(
                context, source, self._trace_definition, result, settings,
                preview=True, target=self._preview)
            if old_curve and old_curve.users == 0:
                bpy.data.curves.remove(old_curve)
            self._settings = settings
            self._status = f"{len(result['branches'])} 分支 · " + ", ".join(
                branch["stop_reason"] for branch in result["branches"][:2])
            self._error = False
            self._dirty = False
            return False
        except (mv.MathPlotError, RuntimeError, ReferenceError, ValueError,
                TypeError, OverflowError, KeyError) as exc:
            self._trace_steps = None
            self._status, self._error = str(exc), True
            self._dirty = False
            return False

    def _close(self, context, *, cancel):
        global _MATH_DG_ACTIVE_CHIP
        if getattr(self, "_timer", None) is not None:
            try:
                context.window_manager.event_timer_remove(self._timer)
            except (RuntimeError, ValueError):
                pass
            self._timer = None
        if getattr(self, "_draw_handle", None) is not None:
            try:
                bpy.types.SpaceView3D.draw_handler_remove(self._draw_handle, 'WINDOW')
            except (RuntimeError, ValueError):
                pass
            self._draw_handle = None
        if _MATH_DG_ACTIVE_CHIP is self:
            _MATH_DG_ACTIVE_CHIP = None
        _MATH_DG_ACTIVE_CHIPS.pop(getattr(self, "_viewport_key", None), None)
        self._trace_steps = None
        if self._preview is not None:
            try:
                if self._preview.name not in bpy.data.objects:
                    self._preview = None
            except ReferenceError:
                self._preview = None
        if cancel and self._preview is not None:
            curve_data = self._preview.data
            bpy.data.objects.remove(self._preview, do_unlink=True)
            if curve_data and curve_data.users == 0:
                bpy.data.curves.remove(curve_data)
        elif self._preview is not None:
            self._preview["math_dg_preview"] = False
            self._preview.hide_render = False
            self._preview.color = (0.12, 0.75, 0.95, 1.0)
            context.view_layer.objects.active = self._preview
            self._preview.select_set(True)
        context.workspace.status_text_set(None)
        if context.area:
            context.area.tag_redraw()

    def modal(self, context, event):
        # Modal handlers belong to a window; leave input in other areas available
        # to their own tools and Chip sessions.
        if event.type not in {'TIMER', 'WINDOW_DEACTIVATE'}:
            try:
                in_area = (self._area.x <= event.mouse_x < self._area.x + self._area.width and
                           self._area.y <= event.mouse_y < self._area.y + self._area.height)
            except ReferenceError:
                self._close(context, cancel=True)
                return {'CANCELLED'}
            if not in_area and self._drag_origin is None:
                return {'PASS_THROUGH'}
        if event.type in {'ESC', 'RIGHTMOUSE'} and event.value == 'PRESS':
            self._close(context, cancel=True)
            return {'CANCELLED'}
        if event.type == 'TIMER':
            if (context.area is None or context.area.type != 'VIEW_3D' or
                    bpy.data.objects.get(self._source_name) is None):
                self._close(context, cancel=True)
                return {'CANCELLED'}
            if self._dirty:
                self._begin_rebuild()
            if self._trace_steps is not None:
                self._advance_rebuild(context)
            if (self._confirm_requested and self._trace_steps is None and not self._dirty and
                    not self._error and self._preview is not None):
                self._close(context, cancel=False)
                return {'FINISHED'}
            context.area.tag_redraw()
            return {'RUNNING_MODAL', 'PASS_THROUGH'}
        if event.type == 'MOUSEMOVE':
            x = event.mouse_x - self._region.x
            y = event.mouse_y - self._region.y
            if self._drag_origin is not None:
                delta_x = x - self._drag_origin[0]
                self._drag_origin = (x, self._drag_origin[1])
                if delta_x:
                    self._adjust_selected(delta_x)
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type == 'LEFTMOUSE' and event.value == 'PRESS':
            x = event.mouse_x - self._region.x
            y = event.mouse_y - self._region.y
            x0, y0, width, height, ytop = self._chip_bounds
            if x0 <= x <= x0 + width and y0 <= y <= ytop:
                fields = _path_chip_fields(self._settings)
                index = int((ytop - y - 31.0) / 24.0)
                if 0 <= index < len(fields):
                    self._selected_field = index
                    self._number_buffer = ""
                    self._drag_origin = (x, y)
                    context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            self._drag_origin = None
            return {'RUNNING_MODAL'}
        if event.type in {'DOWN_ARROW', 'UP_ARROW', 'TAB'} and event.value == 'PRESS':
            delta = -1 if event.type == 'UP_ARROW' or event.shift else 1
            self._selected_field = (self._selected_field + delta) % len(_path_chip_fields(self._settings))
            self._number_buffer = ""
        elif event.type == 'LEFT_ARROW' and event.value == 'PRESS':
            self._adjust_selected(-1)
        elif event.type == 'RIGHT_ARROW' and event.value == 'PRESS':
            self._adjust_selected(1)
        elif event.type in {'BACK_SPACE', 'DEL'} and event.value == 'PRESS':
            self._number_buffer = self._number_buffer[:-1]
        elif event.type in {'RET', 'NUMPAD_ENTER'} and event.value == 'PRESS':
            if self._number_buffer:
                try:
                    self._set_field(self._selected(), float(self._number_buffer))
                except (ValueError, mv.MathPlotError):
                    self._number_buffer = ""
                    self._status, self._error = "数字格式无效", True
                return {'RUNNING_MODAL'}
            if self._dirty:
                self._begin_rebuild()
            if self._trace_steps is not None:
                self._confirm_requested = True
                return {'RUNNING_MODAL'}
            if self._error or self._preview is None:
                context.area.tag_redraw()
                return {'RUNNING_MODAL'}
            self._close(context, cancel=False)
            return {'FINISHED'}
        elif event.type == 'WINDOW_DEACTIVATE':
            self._close(context, cancel=True)
            return {'CANCELLED'}
        elif event.value == 'PRESS' and event.unicode and (
                event.unicode.isdigit() or event.unicode in ".-+eE"):
            self._number_buffer = (self._number_buffer + event.unicode)[-24:]
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}


class OBJECT_OT_math_dg_path_action(Operator):
    bl_idname = "object.math_dg_path_action"
    bl_label = "管理 DG 路径"
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(name="操作", items=(
        ('CONFIRM', "确认预览", "把预览路径提交为正式结果"),
        ('CANCEL', "取消预览", "删除未确认的预览路径"),
        ('HIDE', "隐藏", "在视口隐藏路径"),
        ('SHOW', "显示", "在视口显示路径"),
        ('DELETE', "删除", "删除路径结果"),
        ('RECOMPUTE', "重算", "使用当前来源定义和原设置重新计算路径")), default='CONFIRM')
    path_name: StringProperty(name="路径对象", default="", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool((obj and "math_dg_path_result" in obj) or
                    (obj and "math_plot_id" in obj and "math_plot_definition" in obj))

    def execute(self, context):
        active = context.active_object
        path = bpy.data.objects.get(self.path_name) if self.path_name else active
        if self.action in {'CONFIRM', 'CANCEL', 'HIDE', 'SHOW', 'DELETE', 'RECOMPUTE'} and (
                path is None or "math_dg_path_result" not in path):
            self.report({'ERROR'}, "找不到 DG 路径对象")
            return {'CANCELLED'}
        if self.action == 'CONFIRM':
            if not path.get("math_dg_preview", False):
                self.report({'WARNING'}, "此路径不是待确认预览")
                return {'CANCELLED'}
            path["math_dg_preview"] = False
            path.hide_render = False
            path.color = (0.12, 0.75, 0.95, 1.0)
            return {'FINISHED'}
        if self.action == 'CANCEL':
            if not path.get("math_dg_preview", False):
                self.report({'WARNING'}, "只能取消尚未确认的预览路径")
                return {'CANCELLED'}
            bpy.data.objects.remove(path, do_unlink=True)
            return {'FINISHED'}
        if self.action == 'HIDE':
            path.hide_set(True)
            path["math_dg_visible"] = False
            return {'FINISHED'}
        if self.action == 'SHOW':
            path.hide_set(False)
            path["math_dg_visible"] = True
            return {'FINISHED'}
        if self.action == 'DELETE':
            bpy.data.objects.remove(path, do_unlink=True)
            return {'FINISHED'}
        source = _path_source(path.get("math_dg_source_id", ""))
        if source is None:
            self.report({'ERROR'}, "路径的公式来源已经删除")
            return {'CANCELLED'}
        try:
            settings = json.loads(path["math_dg_settings"])
            definition = _path_surface_definition(source, settings.get("spline", 0))
            result = _trace_surface_path(
                definition, tuple(settings["seed"]), settings["mode"],
                step=settings["step"], tolerance=settings["tolerance"],
                max_steps=settings["max_steps"], direction=tuple(settings["direction"]))
            _store_path_object(context, source, definition, result, settings,
                               preview=path.get("math_dg_preview", False), target=path)
            path["math_dg_stale"] = False
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_math_dg_path_export(Operator):
    bl_idname = "object.math_dg_path_export"
    bl_label = "导出 DG 路径快照"
    bl_description = "导出来源定义、路径设置、采样曲率与误差诊断 JSON"
    bl_options = {'REGISTER'}
    filepath: StringProperty(name="JSON 文件", subtype='FILE_PATH', default="//dg_path.json")
    path_name: StringProperty(name="路径对象", default="", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        return bool((context.active_object and "math_dg_path_result" in context.active_object) or
                    (context.active_object and "math_plot_id" in context.active_object))

    def execute(self, context):
        path = bpy.data.objects.get(self.path_name) if self.path_name else context.active_object
        if not path or "math_dg_path_result" not in path:
            self.report({'ERROR'}, "找不到 DG 路径对象")
            return {'CANCELLED'}
        try:
            snapshot = {
                "schema": 1,
                "source_id": path.get("math_dg_source_id", ""),
                "source_object": path.get("math_dg_source_object", ""),
                "source_signature": path.get("math_dg_source_signature", ""),
                "source_definition": json.loads(path.get("math_dg_definition_snapshot", "{}")),
                "settings": json.loads(path["math_dg_settings"]),
                "path": json.loads(path["math_dg_path_result"]),
                "stale": _path_is_stale(path),
                "preview": bool(path.get("math_dg_preview", False)),
            }
            target = bpy.path.abspath(self.filepath)
            with open(target, "w", encoding="utf-8", newline="\n") as stream:
                json.dump(snapshot, stream, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
                stream.write("\n")
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self.report({'ERROR'}, f"无法导出路径快照：{exc}")
            return {'CANCELLED'}
        self.report({'INFO'}, f"已导出 {bpy.path.abspath(self.filepath)}")
        return {'FINISHED'}


class OBJECT_OT_math_dg_path_compare(Operator):
    bl_idname = "object.math_dg_path_compare"
    bl_label = "对照两条 DG 路径"
    bl_description = "比较任意来源路径在世界坐标中的长度和对称最近采样距离"
    bl_options = {'REGISTER', 'UNDO'}
    other_path_name: EnumProperty(name="对照路径", items=_path_result_items)
    path_a_name: StringProperty(name="路径 A", default="", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_dg_path_result" in obj)

    def invoke(self, context, _event):
        self.path_a_name = context.active_object.name
        selected = [obj for obj in context.selected_objects
                    if obj != context.active_object and "math_dg_path_result" in obj]
        candidates = [obj for obj in bpy.data.objects
                      if obj != context.active_object and "math_dg_path_result" in obj]
        if selected:
            self.other_path_name = selected[0].name
        elif candidates:
            self.other_path_name = candidates[0].name
        return context.window_manager.invoke_props_dialog(self, width=420)

    def draw(self, _context):
        self.layout.label(text=f"路径 A：{self.path_a_name}")
        self.layout.prop(self, "other_path_name")
        self.layout.label(text="两条路径均变换到世界坐标后比较采样点")

    def execute(self, _context):
        path_a = bpy.data.objects.get(self.path_a_name)
        path_b = bpy.data.objects.get(self.other_path_name)
        try:
            result = compare_path_objects(path_a, path_b)
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        path_a["math_dg_path_comparison"] = json.dumps(
            result, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
        self.report({'INFO'}, f"对称距离 {result['mean_symmetric_distance']:.4g}；"
                    f"采样 Hausdorff 估计 {result['sampled_hausdorff_distance']:.4g}；"
                    f"长度差 {result['length_difference']:.4g}")
        return {'FINISHED'}


class OBJECT_OT_math_visualization_surface_source_probe(Operator):
    bl_idname = "object.math_visualization_surface_source_probe"
    bl_label = "查询统一曲面 DG 来源"
    bl_description = "按隐式场、原生 NURBS 或普通网格来源计算并记录曲率与误差类型"
    bl_options = {'REGISTER', 'UNDO'}
    u: FloatProperty(name="归一化 U", default=0.5, min=0.0, max=1.0, precision=6)
    v: FloatProperty(name="归一化 V", default=0.5, min=0.0, max=1.0, precision=6)
    vertex_index: IntProperty(name="网格顶点", default=0, min=0)
    spline: IntProperty(name="NURBS 样条", default=0, min=0, max=32767)
    neighborhood_rings: IntProperty(name="拟合邻域环数", default=2, min=1, max=8)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and (obj.type == 'MESH' or obj.type == 'SURFACE'))

    def invoke(self, context, _event):
        obj = context.active_object
        if obj.type == 'MESH':
            selected = [vertex.index for vertex in obj.data.vertices if vertex.select]
            if selected:
                self.vertex_index = selected[0]
        return context.window_manager.invoke_props_dialog(self, width=420)

    def draw(self, context):
        obj = context.active_object
        layout = self.layout
        if obj and obj.type in {'CURVE', 'SURFACE'}:
            layout.prop(self, "spline")
            row = layout.row(align=True)
            row.prop(self, "u")
            row.prop(self, "v")
        else:
            layout.prop(self, "vertex_index")
            layout.prop(self, "neighborhood_rings")
            layout.label(text="参数为对象局部坐标；拟合结果含邻域误差")

    def execute(self, context):
        obj = context.active_object
        try:
            if obj.type in {'CURVE', 'SURFACE'}:
                result = query_surface_dg(obj, coordinates=(self.u, self.v), spline=self.spline)
            else:
                result = query_surface_dg(
                    obj, vertex_index=self.vertex_index, neighborhood_rings=self.neighborhood_rings)
            obj["math_dg_source_probe_result"] = json.dumps(
                result, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, f"{result['source_type']} · K {result['gaussian_curvature']:.6g} · "
                    f"H {result['mean_curvature']:.6g} · {result['confidence']}")
        return {'FINISHED'}


def _profile_sparkline(values, count=18):
    values = [float(value) for value in values if math.isfinite(float(value))]
    if not values:
        return "—"
    if len(values) > count:
        values = [values[round(index * (len(values) - 1) / (count - 1))] for index in range(count)]
    minimum, maximum = min(values), max(values)
    glyphs = "▁▂▃▄▅▆▇█"
    if maximum - minimum <= 1.0e-15:
        return glyphs[3] * len(values)
    return "".join(glyphs[max(0, min(7, int((value - minimum) / (maximum - minimum) * 7.0)))]
                   for value in values)


def _profile_values(branch, key, component=None):
    values = branch.get(key, [])
    if component is not None:
        return [sample[component] for sample in values if len(sample) > component]
    return values


_PATH_PROFILE_KEYS = {
    "CURVATURE": ("曲率 κ", "curvature_profile_estimate", "1 / length"),
    "TORSION": ("挠率 τ", "torsion_profile_estimate", "1 / length"),
    "GEODESIC_DEVIATION": ("测地偏差 J", "geodesic_deviation_profile", "length"),
}


def _path_profile_series(paths, profile):
    """Return plot-ready local arc-length series with shared axes."""
    if profile not in _PATH_PROFILE_KEYS:
        raise mv.MathPlotError("未知的路径图表量")
    _label, key, _unit = _PATH_PROFILE_KEYS[profile]
    series = []
    for path in paths:
        try:
            result = json.loads(path["math_dg_path_result"])
        except (KeyError, ValueError, TypeError, ReferenceError):
            continue
        for branch_index, branch in enumerate(result.get("branches", ())):
            values = [float(value) for value in branch.get(key, ())
                      if isinstance(value, (int, float)) and math.isfinite(float(value))]
            lengths = branch.get("arc_length")
            if lengths is None:
                lengths = [float(value) * branch.get('length_estimate', 0.0)
                           for value in branch.get('arc_fraction', ())]
            if len(values) != len(lengths) or not values:
                continue
            series.append({"label": f"{path.name} · {branch_index + 1}",
                           "x": [float(value) for value in lengths], "y": values})
    scale = max((abs(value) for line in series for value in line["y"]), default=0.0)
    return {"profile": profile, "label": _PATH_PROFILE_KEYS[profile][0],
            "unit": _PATH_PROFILE_KEYS[profile][2], "scale": scale, "series": series,
            "x_max": max((value for line in series for value in line['x']), default=0.0),
            "coordinate_space": "source_object_local_arc_length"}


_MATH_DG_CHART_HANDLE = None
_MATH_DG_ACTIVE_CHIP = None
_MATH_DG_ACTIVE_CHIPS = {}


def _draw_math_dg_chart(operator):
    context = bpy.context
    area, region = context.area, context.region
    if (not area or area.type != 'VIEW_3D' or not region or region.type != 'WINDOW' or
            area.as_pointer() != operator._area_pointer):
        return
    try:
        chart = _path_profile_series(operator._paths, operator.profile)
        series = chart["series"]
        if not series:
            return
        width = min(580.0, max(240.0, region.width - 40.0))
        height = min(250.0, max(180.0, region.height * 0.34))
        x0, y0 = 20.0, 24.0
        x1, y1 = x0 + width, y0 + height
        gpu.state.blend_set('ALPHA')
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        background = batch_for_shader(shader, 'TRIS', {"pos": [
            (x0, y0), (x1, y0), (x1, y1), (x0, y0), (x1, y1), (x0, y1)]})
        shader.bind()
        shader.uniform_float("color", (0.035, 0.045, 0.06, 0.91))
        background.draw(shader)

        plot_left, plot_right = x0 + 48.0, x1 - 14.0
        plot_bottom, plot_top = y0 + 30.0, y1 - 52.0
        zero_y = 0.5 * (plot_bottom + plot_top)
        axes = batch_for_shader(shader, 'LINES', {"pos": [
            (plot_left, plot_bottom), (plot_left, plot_top),
            (plot_left, zero_y), (plot_right, zero_y),
            (plot_right, plot_bottom), (plot_right, plot_top)]})
        shader.bind()
        shader.uniform_float("color", (0.55, 0.62, 0.72, 0.75))
        axes.draw(shader)

        colors = ((0.20, 0.78, 1.0, 1.0), (1.0, 0.52, 0.18, 1.0),
                  (0.58, 0.92, 0.34, 1.0), (0.9, 0.48, 0.9, 1.0),
                  (1.0, 0.84, 0.24, 1.0), (0.35, 0.88, 0.78, 1.0))
        scale = chart["scale"] or 1.0
        gpu.state.line_width_set(2.0)
        for series_index, line in enumerate(series):
            indices = range(len(line["y"]))
            if len(line["y"]) > 700:
                stride = math.ceil(len(line["y"]) / 700)
                indices = list(range(0, len(line["y"]), stride)) + [len(line["y"]) - 1]
            positions = []
            for index in indices:
                fraction = min(1.0, max(0.0, line["x"][index] / (chart['x_max'] or 1.0)))
                normalized = max(-1.0, min(1.0, line["y"][index] / scale))
                positions.append((plot_left + fraction * (plot_right - plot_left),
                                  zero_y + normalized * 0.47 * (plot_top - plot_bottom)))
            if len(positions) < 2:
                continue
            line_shader = gpu.shader.from_builtin('UNIFORM_COLOR')
            line_shader.bind()
            line_shader.uniform_float("color", colors[series_index % len(colors)])
            batch_for_shader(line_shader, 'LINE_STRIP', {"pos": positions}).draw(line_shader)
        gpu.state.line_width_set(1.0)

        blf.size(0, 12)
        blf.color(0, 0.92, 0.95, 1.0, 1.0)
        blf.position(0, x0 + 12.0, y1 - 22.0, 0.0)
        blf.draw(0, f"{chart['label']} · 共用纵轴 ±{chart['scale']:.4g} {chart['unit']}   "
                    "1 κ  /  2 τ  /  3 J  /  Esc 关闭")
        blf.size(0, 10)
        blf.position(0, plot_left, plot_top + 10.0, 0.0)
        blf.draw(0, f"弧长 s：0–{chart['x_max']:.5g}（各来源局部长度）· 颜色对应路径")
        legend_x, legend_y = plot_left, y0 + 8.0
        for index, line in enumerate(series[:6]):
            color = colors[index % len(colors)]
            blf.color(0, *color)
            blf.position(0, legend_x + (index % 3) * 175.0,
                         legend_y + (index // 3) * 14.0, 0.0)
            blf.draw(0, line["label"][:25])

        if operator._hover_fraction is not None:
            fraction = operator._hover_fraction
            arc = fraction * chart['x_max']
            sample_lines = []
            for line in series:
                if arc > line['x'][-1]:
                    continue
                index = min(range(len(line["x"])), key=lambda item: abs(line["x"][item] - arc))
                sample_lines.append(f"{line['label']}: {line['y'][index]:.5g}")
            screen_x = plot_left + fraction * (plot_right - plot_left)
            cursor = batch_for_shader(shader, 'LINES', {"pos": [
                (screen_x, plot_bottom), (screen_x, plot_top)]})
            shader.bind()
            shader.uniform_float("color", (1.0, 1.0, 1.0, 0.7))
            cursor.draw(shader)
            blf.color(0, 1.0, 1.0, 1.0, 1.0)
            blf.position(0, plot_left + 5.0, plot_top - 18.0, 0.0)
            blf.draw(0, f"s={arc:.5g}  " + " | ".join(sample_lines[:3]))
        operator._chart_bounds = (plot_left, plot_right, plot_bottom, plot_top)
    except (RuntimeError, ValueError, TypeError, KeyError, AttributeError, IndexError):
        pass
    finally:
        try:
            gpu.state.line_width_set(1.0)
            gpu.state.blend_set('NONE')
        except RuntimeError:
            pass


class OBJECT_OT_math_dg_path_chart(Operator):
    bl_idname = "object.math_dg_path_chart"
    bl_label = "查看路径剖面图"
    bl_description = "在 3D 视口显示多路径曲率、挠率或测地偏差共享色标图"
    bl_options = {'REGISTER'}
    profile: EnumProperty(name="曲线量", items=(
        ('CURVATURE', "曲率 κ", "按弧长显示空间曲率"),
        ('TORSION', "挠率 τ", "按弧长显示空间挠率"),
        ('GEODESIC_DEVIATION', "测地偏差 J", "显示高斯曲率驱动的 Jacobi 偏差")),
        default='CURVATURE')

    @classmethod
    def poll(cls, context):
        return bool(context.area and context.area.type == 'VIEW_3D' and context.active_object and
                    ("math_dg_path_result" in context.active_object or
                     "math_dg_source_id" in context.active_object))

    def invoke(self, context, _event):
        global _MATH_DG_CHART_HANDLE
        active = context.active_object
        source_id = active.get("math_dg_source_id", "")
        if not source_id and "math_dg_path_result" not in active:
            source_id = _source_identifier(active)
        if "math_dg_path_result" in active:
            source_id = active.get("math_dg_source_id", "")
        self._paths = sorted((obj for obj in bpy.data.objects
                              if obj.get("math_dg_source_id", "") == source_id and
                              "math_dg_path_result" in obj and not obj.hide_get()),
                             key=lambda obj: obj.name)
        selected_paths = [obj for obj in context.selected_objects if 'math_dg_path_result' in obj]
        if len(selected_paths) > 1:
            self._paths = sorted(selected_paths, key=lambda obj: obj.name)
        if not self._paths:
            self.report({'ERROR'}, "当前来源没有可显示的路径结果")
            return {'CANCELLED'}
        self._area_pointer = context.area.as_pointer()
        self._hover_fraction = None
        self._chart_bounds = (0.0, 0.0, 0.0, 0.0)
        self._draw_handle = bpy.types.SpaceView3D.draw_handler_add(
            _draw_math_dg_chart, (self,), 'WINDOW', 'POST_PIXEL')
        _MATH_DG_CHART_HANDLE = self._draw_handle
        context.workspace.status_text_set("路径图：1 曲率 · 2 挠率 · 3 测地偏差 · Esc 关闭")
        context.window_manager.modal_handler_add(self)
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def _close(self, context):
        global _MATH_DG_CHART_HANDLE
        if self._draw_handle is not None:
            try:
                bpy.types.SpaceView3D.draw_handler_remove(self._draw_handle, 'WINDOW')
            except (RuntimeError, ValueError):
                pass
            self._draw_handle = None
        if _MATH_DG_CHART_HANDLE is not None:
            _MATH_DG_CHART_HANDLE = None
        context.workspace.status_text_set(None)
        if context.area:
            context.area.tag_redraw()

    def modal(self, context, event):
        if event.type in {'ESC', 'RIGHTMOUSE'} and event.value == 'PRESS':
            self._close(context)
            return {'CANCELLED'}
        if event.value == 'PRESS' and event.type in {'ONE', 'NUMPAD_1'}:
            self.profile = 'CURVATURE'
        elif event.value == 'PRESS' and event.type in {'TWO', 'NUMPAD_2'}:
            self.profile = 'TORSION'
        elif event.value == 'PRESS' and event.type in {'THREE', 'NUMPAD_3'}:
            self.profile = 'GEODESIC_DEVIATION'
        elif event.type == 'MOUSEMOVE':
            left, right, _bottom, _top = self._chart_bounds
            x = event.mouse_x - context.region.x
            self._hover_fraction = ((x - left) / (right - left)
                                    if right > left and left <= x <= right else None)
        elif event.type == 'WINDOW_DEACTIVATE':
            self._close(context)
            return {'CANCELLED'}
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}


class VIEW3D_PT_math_visualization_dg_path(Panel):
    bl_label = "微分几何路径与曲率图"
    bl_idname = "VIEW3D_PT_math_visualization_dg_path"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Math"

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if not obj:
            return False
        if ("math_dg_path_result" in obj or "math_plot_id" in obj or
                obj.type in {'MESH', 'SURFACE'}):
            return True
        return False

    def draw(self, context):
        layout = self.layout
        active = context.active_object
        if "math_dg_path_result" in active:
            source = _path_source(active.get("math_dg_source_id", ""))
        else:
            source = active if ("math_plot_id" in active or active.type in {'MESH', 'SURFACE'}) else None
        source_id = _source_identifier(source, create=False) if source else active.get("math_dg_source_id", "")
        if source:
            layout.operator_context = 'INVOKE_REGION_WIN'
            layout.operator("object.math_dg_path_chip", text="DG View Chip 编辑…", icon='HANDLETYPE_FREE_VEC')
            layout.operator("object.math_visualization_compare_dg_objects",
                            text="对照两个曲面来源…", icon='DRIVER_DISTANCE')
        if source and "math_plot_definition" in source:
            try:
                definition = json.loads(source["math_plot_definition"])
            except (ValueError, TypeError):
                definition = {}
            if definition.get("mode") in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
                layout.label(text="曲面路径控制 · 种子 / 曲线 / 精度", icon='CURVE_DATA')
                row = layout.row(align=True)
                row.operator_context = 'INVOKE_REGION_WIN'
                preview = row.operator("object.math_visualization_surface_integrate",
                                       text="预览路径…", icon='HIDE_OFF')
                preview.create_preview = True
                commit = row.operator("object.math_visualization_surface_integrate",
                                      text="提交路径…", icon='ADD')
                commit.create_preview = False
                if source.get("math_plot_output_representation") == "NURBS_FIT":
                    layout.label(text="原生 NURBS 导数；参数 U/V 归一化到 0–1", icon='INFO')
                    layout.operator("object.math_visualization_surface_source_probe",
                                    text="NURBS DG 查询…", icon='NORMALS_FACE')
                    layout.operator("object.math_visualization_compare_dg_sources",
                                    text="对照公式源 / NURBS / 网格…", icon='DRIVER_DISTANCE')
                else:
                    layout.operator("object.math_visualization_field_integral",
                                    text="公式场积分 / 通量…", icon='DRIVER_DISTANCE')
            elif definition.get("mode") in {"IMPLICIT_SURFACE"}:
                layout.operator("object.math_visualization_surface_source_probe",
                                text="隐式场 DG / 曲率查询…", icon='NORMALS_FACE')
                row = layout.row(align=True)
                row.operator_context = 'INVOKE_REGION_WIN'
                preview = row.operator("object.math_visualization_surface_integrate",
                                       text="预览隐式路径…", icon='HIDE_OFF')
                preview.create_preview = True
                commit = row.operator("object.math_visualization_surface_integrate",
                                      text="提交隐式路径…", icon='ADD')
                commit.create_preview = False
                layout.label(text="隐式曲面在 XYZ 中追踪；XYZ 种子先投影到等值面")
            if (source.get("math_plot_output_representation") != "NURBS_FIT" and
                    definition.get("mode") in {
                        "Y_FUNCTION", "PARAMETRIC_CURVE", "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}):
                if definition.get("mode") not in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
                    layout.operator("object.math_visualization_field_integral",
                                    text="公式场积分…", icon='DRIVER_DISTANCE')
        elif active.type == 'SURFACE':
            layout.operator_context = 'INVOKE_REGION_WIN'
            layout.operator("object.math_visualization_surface_integrate",
                            text="NURBS 特征路径 / 测地线…", icon='CURVE_DATA')
            layout.operator("object.math_visualization_surface_source_probe",
                            text="原生 NURBS DG 查询…", icon='NORMALS_FACE')
            if active.get("math_plot_output_representation") == "NURBS_FIT":
                layout.operator("object.math_visualization_compare_dg_sources",
                                text="对照公式源 / NURBS / 网格…", icon='DRIVER_DISTANCE')
        elif active.type == 'MESH' and "math_plot_definition" not in active:
            layout.operator_context = 'INVOKE_REGION_WIN'
            layout.operator("object.math_visualization_surface_source_probe",
                            text="网格局部 DG / 曲率查询…", icon='NORMALS_FACE')
            path = layout.operator("object.math_visualization_surface_integrate",
                                   text="网格特征路径 / 测地线…", icon='CURVE_DATA')
            path.mode = 'GEODESIC'
            layout.label(text="沿三角面片积分；边界/非流形边处停止")
        if "math_dg_source_probe_result" in active:
            try:
                probe = json.loads(active["math_dg_source_probe_result"])
            except (ValueError, TypeError):
                probe = {}
            if probe:
                layout.label(text=f"来源 {probe.get('source_type', '?')} · "
                                  f"K {probe.get('gaussian_curvature', 0.0):.6g} · "
                                  f"H {probe.get('mean_curvature', 0.0):.6g}")
                values = probe.get("principal_curvatures", (0.0, 0.0))
                layout.label(text=f"k1 {values[0]:.6g} · k2 {values[1]:.6g} · "
                                  f"{probe.get('confidence', 'UNKNOWN')}")
                layout.label(text=f"误差/拟合残差 {probe.get('error_estimate', 0.0):.3g} · "
                                  f"{probe.get('source_method', 'unknown')}")
        if "math_dg_source_comparison" in active:
            try:
                comparison = json.loads(active["math_dg_source_comparison"])
            except (ValueError, TypeError):
                comparison = {}
            if comparison:
                if "formula_vs_nurbs" in comparison:
                    report = comparison["formula_vs_nurbs"]
                    layout.label(text=f"公式 ↔ NURBS：位置 {report['position_error']:.3g} · "
                                      f"法向 {report['normal_angle_degrees']:.3g}°")
                    layout.label(text=f"曲率差：K {report['gaussian_curvature_difference']:.3g} · "
                                      f"H {report['mean_curvature_difference']:.3g}")
                    if "formula_vs_sampled_mesh" in comparison:
                        mesh_report = comparison["formula_vs_sampled_mesh"]
                        layout.label(text=f"公式 ↔ 采样网格：位置 {mesh_report['position_error']:.3g} · "
                                          f"法向 {mesh_report['normal_angle_degrees']:.3g}° · "
                                          f"{mesh_report['confidence']}")
                else:
                    layout.label(text=f"A ↔ B：位置 {comparison['world_position_error']:.3g} · "
                                      f"法向 {comparison['world_normal_angle_degrees']:.3g}°")
                    layout.label(text=f"局部曲率差：K {comparison['local_gaussian_curvature_difference']:.3g} · "
                                      f"H {comparison['local_mean_curvature_difference']:.3g}")
        paths = sorted((obj for obj in bpy.data.objects
                        if obj.get("math_dg_source_id") == source_id and
                        "math_dg_path_result" in obj), key=lambda obj: obj.name)
        if not paths:
            layout.label(text="尚无已保存路径")
            return
        layout.label(text=f"{len(paths)} 条路径 · 每条可独立显隐、重算和导出")
        layout.operator_context = 'INVOKE_REGION_WIN'
        layout.operator("object.math_dg_path_chart", text="打开路径剖面图…", icon='GRAPH')
        for path in paths:
            try:
                result = json.loads(path["math_dg_path_result"])
            except (ValueError, TypeError):
                layout.label(text=f"{path.name}：路径记录损坏", icon='ERROR')
                continue
            stale = _path_is_stale(path)
            box = layout.box()
            header = box.row(align=True)
            header.label(text=f"{path.name} · {result['mode']}", icon='CURVE_DATA')
            if path.get("math_dg_preview", False):
                header.label(text="预览", icon='TIME')
            if stale:
                box.label(text="来源定义已变化；路径过期", icon='ERROR')
            elif path.get("math_dg_preview", False):
                box.label(text="预览记录尚未提交", icon='INFO')
            for index, branch in enumerate(result["branches"]):
                box.label(text=f"分支 {index + 1} · 长度 {branch['length_estimate']:.5g} · "
                               f"停止：{branch['stop_reason']}")
                box.label(text=f"k1 {_profile_sparkline(_profile_values(branch, 'principal_curvature_profile', 0))}  "
                               f"k2 {_profile_sparkline(_profile_values(branch, 'principal_curvature_profile', 1))}")
                box.label(text=f"κ {_profile_sparkline(branch.get('curvature_profile_estimate', []))}  "
                               f"τ {_profile_sparkline(branch.get('torsion_profile_estimate', []))}")
                path_error = branch.get('chord_error_estimate')
                error_text = (f"步长误差 {path_error:.2g}" if path_error is not None else
                              "网格步进：路径误差未估计")
                box.label(text=f"弧长采样 {len(branch.get('arc_length', []))} · "
                               f"{error_text} · "
                               f"平行标架 {len(branch['parallel_frames'])}")
            controls = box.row(align=True)
            compare = controls.operator("object.math_dg_path_compare", text="路径对照…",
                                        icon='DRIVER_DISTANCE')
            compare.path_a_name = path.name
            visibility = controls.operator(
                "object.math_dg_path_action", text="显示/隐藏",
                icon='HIDE_OFF' if not path.hide_get() else 'HIDE_ON')
            visibility.action = 'SHOW' if path.hide_get() else 'HIDE'
            visibility.path_name = path.name
            recalc = controls.operator("object.math_dg_path_action", text="重算", icon='FILE_REFRESH')
            recalc.action = 'RECOMPUTE'
            recalc.path_name = path.name
            export = controls.operator("object.math_dg_path_export", text="JSON", icon='EXPORT')
            export.path_name = path.name
            if path.get("math_dg_preview", False):
                confirm = controls.operator("object.math_dg_path_action", text="确认", icon='CHECKMARK')
                confirm.action = 'CONFIRM'
                confirm.path_name = path.name
                cancel = controls.operator("object.math_dg_path_action", text="取消", icon='CANCEL')
                cancel.action = 'CANCEL'
                cancel.path_name = path.name
            else:
                delete = controls.operator("object.math_dg_path_action", text="删除", icon='TRASH')
                delete.action = 'DELETE'
                delete.path_name = path.name
            box.label(text=f"来源 {path.get('math_dg_source_object', '未知')} · "
                           f"二阶导数 {result['derivative_source']}")
            if "math_dg_path_comparison" in path:
                try:
                    comparison = json.loads(path["math_dg_path_comparison"])
                    box.label(text=f"↔ {comparison['path_b']}：平均差 "
                                  f"{comparison['mean_symmetric_distance']:.3g} · "
                                  f"Hausdorff {comparison['sampled_hausdorff_distance']:.3g}")
                except (ValueError, TypeError, KeyError):
                    box.label(text="路径对照快照无效", icon='ERROR')


class VIEW3D_PT_math_visualization_dg_mesh(Panel):
    bl_label = "网格微分几何"
    bl_idname = "VIEW3D_PT_math_visualization_dg_mesh"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Math"

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and "math_plot_definition" not in obj)

    def draw(self, context):
        layout = self.layout
        layout.operator("object.math_visualization_surface_source_probe",
                        text="局部曲率 / 主方向查询…", icon='NORMALS_FACE')
        obj = context.active_object
        if "math_dg_source_probe_result" not in obj:
            layout.label(text="使用顶点序号；选中顶点时会自动预填")
            return
        try:
            probe = json.loads(obj["math_dg_source_probe_result"])
        except (ValueError, TypeError):
            layout.label(text="DG 查询记录不可解析", icon='ERROR')
            return
        values = probe.get("principal_curvatures", (0.0, 0.0))
        layout.label(text=f"K {probe.get('gaussian_curvature', 0.0):.6g} · "
                          f"H {probe.get('mean_curvature', 0.0):.6g}")
        layout.label(text=f"k1 {values[0]:.6g} · k2 {values[1]:.6g} · "
                          f"{probe.get('confidence', 'UNKNOWN')}")
        layout.label(text=f"邻域 {probe.get('neighborhood_vertices', 0)} 点 / "
                          f"{probe.get('neighborhood_scale', 0.0):.4g} 单位")
        if probe.get("boundary") or probe.get("nonmanifold"):
            layout.label(text="边界或非流形邻域：结果置信度已降级", icon='ERROR')


classes = (OBJECT_OT_math_visualization_surface_integrate,
           OBJECT_OT_math_visualization_surface_measure,
           OBJECT_OT_math_visualization_field_integral,
           OBJECT_OT_math_visualization_compare_dg_objects,
           OBJECT_OT_math_dg_path_action,
           OBJECT_OT_math_dg_path_export,
           OBJECT_OT_math_dg_path_compare,
           OBJECT_OT_math_dg_path_chart,
           OBJECT_OT_math_dg_path_chip,
           VIEW3D_GGT_math_dg_path_chips,
           OBJECT_OT_math_visualization_surface_source_probe,
           OBJECT_OT_math_visualization_compare_dg_sources,
           VIEW3D_PT_math_visualization_dg_path,
           VIEW3D_PT_math_visualization_dg_mesh)
