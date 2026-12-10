# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Formula-backed curve and surface objects with bounded, safe expression evaluation."""

import ast
import bisect
import blf
import gpu
import json
import math
import os
import re
import time
import uuid

import bpy
from bpy.app.handlers import persistent
from bpy_extras.view3d_utils import (location_3d_to_region_2d, region_2d_to_origin_3d,
                                    region_2d_to_vector_3d)
from mathutils import Vector
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Operator, Panel
from gpu_extras.batch import batch_for_shader


SCHEMA_VERSION = 3
_MAX_EXPRESSION_LENGTH = 2048
_MAX_EXPRESSION_NODES = 128
_BUILTIN_EXPRESSION_NODES = {}
_MAX_CURVE_EVALUATIONS = 16384
_MAX_SURFACE_SAMPLES = 65536
_MAX_IMPLICIT_VOLUME_SAMPLES = 262144
_MAX_IMPLICIT_SURFACE_VERTICES = 200000
_MAX_IMPLICIT_SURFACE_FACES = 250000
_MAX_IMPLICIT_STATIONARY_CANDIDATES = 128
_MAX_IMPLICIT_STATIONARY_EVALUATIONS = 8192
_CURVE_STEPS_PER_TICK = 64
_SURFACE_STEPS_PER_TICK = 96
_MAX_COORDINATE = 1.0e9
_MAX_DOMAIN = 1.0e6
_MAX_EXCLUDED_INTERVALS = 256
_GEOMETRY_JOB_GENERATIONS = {}


class MathPlotError(ValueError):
    """A user-facing formula or sampling error."""

    def __init__(self, message, *, field=None, line=None, column=None):
        self.message = str(message)
        self.field = field
        self.line = line
        self.column = column
        location = ""
        if field:
            location += f"{field}: "
        if line is not None and column is not None:
            location += f"第 {line} 行第 {column + 1} 列："
        super().__init__(location + self.message)


def _expression_error(node, message):
    return MathPlotError(
        message,
        line=getattr(node, "lineno", None),
        column=getattr(node, "col_offset", None),
    )


_FUNCTIONS = {
    name: getattr(math, name)
    for name in (
        "sin", "cos", "tan", "asin", "acos", "atan", "atan2",
        "sinh", "cosh", "tanh", "asinh", "acosh", "atanh",
        "exp", "log", "log2", "log10", "sqrt", "fabs", "floor", "ceil",
        "degrees", "radians", "hypot", "erf", "gamma",
    )
}
_FUNCTIONS.update({"abs": abs, "min": min, "max": max})
_CONSTANTS = {"pi": math.pi, "e": math.e}
_BINOP_TYPES = (ast.Add, ast.Sub, ast.Mult, ast.Div, ast.FloorDiv, ast.Mod, ast.Pow)
_UNARY_TYPES = (ast.UAdd, ast.USub, ast.Not)
_COMPARE_TYPES = (ast.Eq, ast.NotEq, ast.Lt, ast.LtE, ast.Gt, ast.GtE)
_RESERVED_PARAMETER_NAMES = set(_FUNCTIONS) | set(_CONSTANTS) | {"t", "u", "v", "x", "y", "z"}


def _validate_expression_node(node, allowed_names, depth=0):
    if depth > 32:
        raise _expression_error(node, "公式嵌套过深（最多 32 层）")
    if isinstance(node, ast.Expression):
        _validate_expression_node(node.body, allowed_names, depth + 1)
    elif isinstance(node, ast.Constant):
        if isinstance(node.value, bool) or not isinstance(node.value, (int, float)):
            raise _expression_error(node, "公式只允许实数常量")
        try:
            if not math.isfinite(float(node.value)):
                raise _expression_error(node, "公式常量必须是有限实数")
        except OverflowError as exc:
            raise _expression_error(node, "公式常量超出数值范围") from exc
    elif isinstance(node, ast.Name):
        if node.id not in allowed_names and node.id not in _CONSTANTS:
            raise _expression_error(node, f"未定义的变量：{node.id}")
    elif isinstance(node, ast.BinOp) and isinstance(node.op, _BINOP_TYPES):
        _validate_expression_node(node.left, allowed_names, depth + 1)
        _validate_expression_node(node.right, allowed_names, depth + 1)
    elif isinstance(node, ast.UnaryOp) and isinstance(node.op, _UNARY_TYPES):
        _validate_expression_node(node.operand, allowed_names, depth + 1)
    elif isinstance(node, ast.Call):
        if (not isinstance(node.func, ast.Name) or node.func.id not in _FUNCTIONS or
                node.keywords):
            raise _expression_error(node, "只能调用白名单中的数学函数，不能使用属性或关键字调用")
        if len(node.args) > 8:
            raise _expression_error(node, "单个数学函数最多接受 8 个参数")
        for arg in node.args:
            _validate_expression_node(arg, allowed_names, depth + 1)
    elif isinstance(node, ast.Compare):
        if not node.ops or any(not isinstance(op, _COMPARE_TYPES) for op in node.ops):
            raise _expression_error(node, "公式包含不支持的比较运算")
        _validate_expression_node(node.left, allowed_names, depth + 1)
        for comparator in node.comparators:
            _validate_expression_node(comparator, allowed_names, depth + 1)
    elif isinstance(node, ast.BoolOp) and isinstance(node.op, (ast.And, ast.Or)):
        for value in node.values:
            _validate_expression_node(value, allowed_names, depth + 1)
    elif isinstance(node, ast.IfExp):
        _validate_expression_node(node.test, allowed_names, depth + 1)
        _validate_expression_node(node.body, allowed_names, depth + 1)
        _validate_expression_node(node.orelse, allowed_names, depth + 1)
    else:
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.BitXor):
            raise _expression_error(node, "幂请使用 **；^ 不会被静默解释为幂")
        raise _expression_error(node, f"公式包含不支持的语法：{type(node).__name__}")


def compile_expression(source, allowed_names, field=None):
    """Parse and validate an expression without compiling or executing Python code."""
    source = str(source).strip()
    if not source:
        raise MathPlotError("公式不能为空", field=field)
    if len(source) > _MAX_EXPRESSION_LENGTH:
        raise MathPlotError(f"公式过长（最多 {_MAX_EXPRESSION_LENGTH} 个字符）", field=field)
    try:
        tree = ast.parse(source, mode="eval")
    except SyntaxError as exc:
        raise MathPlotError(exc.msg, field=field, line=exc.lineno,
                            column=(exc.offset - 1) if exc.offset else None) from exc
    node_limit = _BUILTIN_EXPRESSION_NODES.get(source, _MAX_EXPRESSION_NODES)
    if sum(1 for _ in ast.walk(tree)) > node_limit:
        raise MathPlotError(f"公式结构过大（最多 {node_limit} 个语法节点）", field=field)
    try:
        _validate_expression_node(tree, set(allowed_names))
    except MathPlotError as exc:
        if field:
            raise MathPlotError(exc.message, field=field, line=exc.line, column=exc.column) from exc
        raise
    return tree.body


def register_builtin_expressions(expressions):
    """Admit fixed application presets without widening the custom-expression budget.

    The exact literal is the key. Modified user text still uses the normal limit,
    and all literals remain subject to the same names, depth and syntax checks.
    """
    for source in expressions:
        source = source.strip()
        size = sum(1 for _ in ast.walk(ast.parse(source, mode='eval')))
        if size > 512:
            raise MathPlotError('Built-in expression exceeds its fixed 512-node budget')
        _BUILTIN_EXPRESSION_NODES[source] = max(_MAX_EXPRESSION_NODES, size)
        try:
            compile_expression(source, {'x', 'y', 'z'})
        except Exception:
            _BUILTIN_EXPRESSION_NODES.pop(source, None)
            raise


def _eval_node_unchecked(node, environment):
    if isinstance(node, ast.Constant):
        return float(node.value)
    if isinstance(node, ast.Name):
        if node.id in environment:
            return environment[node.id]
        return _CONSTANTS[node.id]
    if isinstance(node, ast.BinOp):
        left = _eval_node(node.left, environment)
        right = _eval_node(node.right, environment)
        if isinstance(node.op, ast.Add):
            value = left + right
        elif isinstance(node.op, ast.Sub):
            value = left - right
        elif isinstance(node.op, ast.Mult):
            value = left * right
        elif isinstance(node.op, ast.Div):
            value = left / right
        elif isinstance(node.op, ast.FloorDiv):
            value = left // right
        elif isinstance(node.op, ast.Mod):
            value = left % right
        else:
            if abs(float(right)) > 10000.0:
                raise MathPlotError("幂指数超出资源限制")
            value = math.pow(float(left), float(right))
        if isinstance(value, complex) or not math.isfinite(float(value)):
            raise MathPlotError("公式结果不是有限实数")
        return value
    if isinstance(node, ast.UnaryOp):
        value = _eval_node(node.operand, environment)
        if isinstance(node.op, ast.UAdd):
            return +value
        if isinstance(node.op, ast.USub):
            return -value
        return not value
    if isinstance(node, ast.Call):
        function = _FUNCTIONS[node.func.id]
        return function(*(_eval_node(arg, environment) for arg in node.args))
    if isinstance(node, ast.Compare):
        left = _eval_node(node.left, environment)
        for op, comparator in zip(node.ops, node.comparators):
            right = _eval_node(comparator, environment)
            if isinstance(op, ast.Eq):
                result = left == right
            elif isinstance(op, ast.NotEq):
                result = left != right
            elif isinstance(op, ast.Lt):
                result = left < right
            elif isinstance(op, ast.LtE):
                result = left <= right
            elif isinstance(op, ast.Gt):
                result = left > right
            else:
                result = left >= right
            if not result:
                return False
            left = right
        return True
    if isinstance(node, ast.BoolOp):
        if isinstance(node.op, ast.And):
            for value in node.values:
                result = _eval_node(value, environment)
                if not result:
                    return result
            return result
        for value in node.values:
            result = _eval_node(value, environment)
            if result:
                return result
        return result
    if isinstance(node, ast.IfExp):
        branch = node.body if _eval_node(node.test, environment) else node.orelse
        return _eval_node(branch, environment)
    raise MathPlotError("内部错误：未处理的公式语法")


def _eval_node(node, environment):
    try:
        return _eval_node_unchecked(node, environment)
    except MathPlotError:
        raise
    except (ArithmeticError, ValueError, TypeError, OverflowError) as exc:
        raise _expression_error(node, str(exc)) from exc


def _dual_function_partials(name, values):
    if name == "sin":
        return [math.cos(values[0])], True
    if name == "cos":
        return [-math.sin(values[0])], True
    if name == "tan":
        return [1.0 / math.cos(values[0]) ** 2], True
    if name == "asin":
        return [1.0 / math.sqrt(1.0 - values[0] ** 2)], True
    if name == "acos":
        return [-1.0 / math.sqrt(1.0 - values[0] ** 2)], True
    if name == "atan":
        return [1.0 / (1.0 + values[0] ** 2)], True
    if name == "atan2":
        y, x = values
        denominator = x * x + y * y
        return [x / denominator, -y / denominator], True
    if name == "sinh":
        return [math.cosh(values[0])], True
    if name == "cosh":
        return [math.sinh(values[0])], True
    if name == "tanh":
        return [1.0 - math.tanh(values[0]) ** 2], True
    if name == "asinh":
        return [1.0 / math.sqrt(values[0] ** 2 + 1.0)], True
    if name == "acosh":
        return [1.0 / math.sqrt(values[0] ** 2 - 1.0)], True
    if name == "atanh":
        return [1.0 / (1.0 - values[0] ** 2)], True
    if name == "exp":
        return [math.exp(values[0])], True
    if name in {"log", "log2", "log10"}:
        if name == "log" and len(values) == 2:
            x, base = values
            log_base = math.log(base)
            return [1.0 / (x * log_base),
                    -math.log(x) / (base * log_base * log_base)], True
        factor = {"log": 1.0, "log2": 1.0 / math.log(2.0),
                  "log10": 1.0 / math.log(10.0)}[name]
        return [factor / values[0]], True
    if name == "sqrt":
        return [0.5 / math.sqrt(values[0])], values[0] > 0.0
    if name in {"abs", "fabs"}:
        if values[0] == 0.0:
            return [None], False
        return [1.0 if values[0] > 0.0 else -1.0], True
    if name == "floor":
        return [0.0], values[0] != math.floor(values[0])
    if name == "ceil":
        return [0.0], values[0] != math.ceil(values[0])
    if name == "degrees":
        return [180.0 / math.pi], True
    if name == "radians":
        return [math.pi / 180.0], True
    if name == "hypot":
        value = math.hypot(*values)
        if value == 0.0:
            return [None] * len(values), False
        return [item / value for item in values], True
    if name == "erf":
        return [2.0 / math.sqrt(math.pi) * math.exp(-values[0] ** 2)], True
    if name in {"min", "max"}:
        selected = min(range(len(values)), key=values.__getitem__) if name == "min" else max(
            range(len(values)), key=values.__getitem__)
        if sum(value == values[selected] for value in values) > 1:
            return [None] * len(values), False
        return [1.0 if index == selected else 0.0 for index in range(len(values))], True
    # math.gamma is available in the value evaluator, but its derivative is not
    # included in the MVP API. Keep the point valid and report unavailable data.
    return [None] * len(values), False


def _eval_node_with_gradient(node, environment, variable_names):
    width = len(variable_names)
    zeros = (0.0,) * width
    if isinstance(node, ast.Constant):
        return float(node.value), zeros, True
    if isinstance(node, ast.Name):
        value = environment.get(node.id, _CONSTANTS.get(node.id))
        gradient = tuple(1.0 if name == node.id else 0.0 for name in variable_names)
        return value, gradient, True
    if isinstance(node, ast.BinOp):
        left, left_gradient, left_smooth = _eval_node_with_gradient(node.left, environment, variable_names)
        right, right_gradient, right_smooth = _eval_node_with_gradient(node.right, environment, variable_names)
        smooth = left_smooth and right_smooth
        if isinstance(node.op, ast.Add):
            return left + right, tuple(a + b for a, b in zip(left_gradient, right_gradient)), smooth
        if isinstance(node.op, ast.Sub):
            return left - right, tuple(a - b for a, b in zip(left_gradient, right_gradient)), smooth
        if isinstance(node.op, ast.Mult):
            gradient = tuple(a * right + left * b for a, b in zip(left_gradient, right_gradient))
            return left * right, gradient, smooth
        if isinstance(node.op, ast.Div):
            gradient = tuple((a * right - left * b) / (right * right)
                             for a, b in zip(left_gradient, right_gradient))
            return left / right, gradient, smooth
        if isinstance(node.op, ast.FloorDiv):
            return left // right, zeros, False
        if isinstance(node.op, ast.Mod):
            quotient = left // right
            gradient = tuple(a - quotient * b for a, b in zip(left_gradient, right_gradient))
            return left % right, gradient, False
        value = math.pow(float(left), float(right))
        if abs(float(right)) > 10000.0:
            raise MathPlotError("Power exponent exceeds the expression resource limit")
        if left > 0.0:
            gradient = tuple(value * (b * math.log(left) + right * a / left)
                             for a, b in zip(left_gradient, right_gradient))
            return value, gradient, smooth
        if all(item == 0.0 for item in right_gradient) and float(right).is_integer():
            if left == 0.0 and right < 1.0:
                return value, (None,) * width, False
            factor = right * math.pow(left, right - 1.0) if right != 0.0 else 0.0
            return value, tuple(factor * item for item in left_gradient), smooth
        return value, (None,) * width, False
    if isinstance(node, ast.UnaryOp):
        value, gradient, smooth = _eval_node_with_gradient(node.operand, environment, variable_names)
        if isinstance(node.op, ast.UAdd):
            return +value, gradient, smooth
        if isinstance(node.op, ast.USub):
            return -value, tuple(-item for item in gradient), smooth
        return not value, zeros, False
    if isinstance(node, ast.Call):
        values = [_eval_node_with_gradient(arg, environment, variable_names) for arg in node.args]
        arguments = [item[0] for item in values]
        value = _FUNCTIONS[node.func.id](*arguments)
        partials, function_smooth = _dual_function_partials(node.func.id, arguments)
        gradients = [item[1] for item in values]
        if any(partial is None for partial in partials):
            gradient = (None,) * width
        else:
            gradient = tuple(sum(partials[arg] * gradients[arg][axis]
                                 for arg in range(len(gradients)))
                             for axis in range(width))
        return value, gradient, function_smooth and all(item[2] for item in values)
    if isinstance(node, ast.Compare):
        return _eval_node(node, environment), zeros, False
    if isinstance(node, ast.BoolOp):
        return _eval_node(node, environment), zeros, False
    if isinstance(node, ast.IfExp):
        branch = node.body if _eval_node(node.test, environment) else node.orelse
        value, gradient, smooth = _eval_node_with_gradient(branch, environment, variable_names)
        return value, gradient, False and smooth
    raise MathPlotError("Cannot differentiate this expression node")


def differentiate_expression(compiled, environment, variable_names):
    """Return a forward-mode gradient and a flag for local smoothness."""
    value, gradient, smooth = _eval_node_with_gradient(compiled, environment, variable_names)
    if isinstance(value, bool) or isinstance(value, complex):
        raise MathPlotError("Coordinate expressions must return real scalars")
    value = float(value)
    if not math.isfinite(value):
        raise MathPlotError("Expression result is not finite")
    if any(item is None or not math.isfinite(float(item)) for item in gradient):
        return value, None, False
    return value, tuple(float(item) for item in gradient), smooth


def evaluate_expression(compiled, environment):
    value = _eval_node(compiled, environment)
    if isinstance(value, bool) or isinstance(value, complex):
        raise MathPlotError("坐标公式必须返回实数")
    value = float(value)
    if not math.isfinite(value):
        raise MathPlotError("公式结果不是有限实数")
    return value


def _parameter_expression_data(source):
    definitions = {}
    for item in str(source).split(";"):
        item = item.strip()
        if not item:
            continue
        name, separator, expression = item.partition("=")
        name = name.strip()
        if (not separator or len(name) > 32 or
                not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name)):
            raise MathPlotError(f"参数格式应为 name=expression：{item}")
        if name in _RESERVED_PARAMETER_NAMES:
            raise MathPlotError(f"参数名是保留字：{name}")
        if name in definitions:
            raise MathPlotError(f"参数重复定义：{name}")
        definitions[name] = expression.strip()
    if len(definitions) > 32:
        raise MathPlotError("首版最多支持 32 个命名参数")

    compiled = {
        name: compile_expression(expression, definitions.keys(), field=f"参数 {name}")
        for name, expression in definitions.items()
    }
    dependencies = {
        name: {
            node.id for node in ast.walk(expression)
            if isinstance(node, ast.Name) and node.id in definitions
        }
        for name, expression in compiled.items()
    }
    return definitions, compiled, dependencies


def parameter_control_values(source, overrides=None):
    """Return independent parameter values, derived values, and the full resolution."""
    definitions, _compiled, dependencies = _parameter_expression_data(source)
    resolved = resolve_parameters(source, overrides)
    independent = {name: resolved[name] for name in definitions if not dependencies[name]}
    derived = {name: resolved[name] for name in definitions if dependencies[name]}
    return independent, derived, resolved


def resolve_parameters(source, overrides=None):
    """Resolve named scalar definitions and optional values for independent parameters."""
    definitions, compiled, dependencies = _parameter_expression_data(source)
    overrides = dict(overrides or {})
    independent_names = {name for name in definitions if not dependencies[name]}
    invalid_overrides = set(overrides) - independent_names
    if invalid_overrides:
        names = ", ".join(sorted(invalid_overrides))
        raise MathPlotError(f"只能直接控制独立参数；无效覆盖项：{names}")
    for name, value in overrides.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise MathPlotError(f"参数 {name} 的控制值必须是实数")
        value = float(value)
        if not math.isfinite(value) or abs(value) > 1.0e12:
            raise MathPlotError(f"参数 {name} 超出首版数值范围")
        overrides[name] = value

    resolved = {}
    visiting = []

    def resolve(name):
        if name in resolved:
            return resolved[name]
        if name in overrides:
            resolved[name] = overrides[name]
            return resolved[name]
        if name in visiting:
            cycle = " → ".join(visiting[visiting.index(name):] + [name])
            raise MathPlotError(f"参数存在循环依赖：{cycle}")
        visiting.append(name)
        environment = {dependency: resolve(dependency) for dependency in dependencies[name]}
        try:
            value = evaluate_expression(compiled[name], environment)
        except (ArithmeticError, ValueError, TypeError, OverflowError) as exc:
            if isinstance(exc, MathPlotError):
                raise
            raise MathPlotError(f"参数 {name} 无法求值：{exc}") from exc
        if abs(value) > 1.0e12:
            raise MathPlotError(f"参数 {name} 超出首版数值范围")
        visiting.pop()
        resolved[name] = value
        return value

    for parameter_name in definitions:
        resolve(parameter_name)
    return resolved


def _finite_domain(minimum, maximum, label):
    try:
        minimum = float(minimum)
        maximum = float(maximum)
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError(f"{label} 定义域必须使用有限数字") from exc
    if not (math.isfinite(minimum) and math.isfinite(maximum) and minimum < maximum):
        raise MathPlotError(f"{label} 定义域必须是有限且递增的区间")
    if max(abs(minimum), abs(maximum)) > _MAX_DOMAIN:
        raise MathPlotError(f"{label} 定义域超出首版限制 ±{_MAX_DOMAIN:g}")
    return minimum, maximum


def migrate_definition(definition, legacy_object_id=None):
    """Return a current schema definition while preserving a legacy object's identity."""
    if not isinstance(definition, dict):
        raise MathPlotError("公式定义必须是 JSON 对象")
    migrated = dict(definition)
    version = migrated.get("schema_version", 1)
    if version == 1:
        migrated["schema_version"] = 2
        migrated.setdefault("parameter_overrides", {})
        migrated["length_scale"] = 1.0
        migrated["dependencies"] = []
        migrated["max_segment_length"] = 0.0
        migrated["excluded_intervals"] = []
        migrated["auto_close"] = True
        migrated["closure_tolerance"] = 1.0e-6
    elif version not in {2, SCHEMA_VERSION}:
        raise MathPlotError(f"公式对象 schema v{version} 不受支持")
    migrated["schema_version"] = SCHEMA_VERSION
    migrated.setdefault("length_scale", 1.0)
    migrated.setdefault("dependencies", [])
    migrated.setdefault("max_segment_length", 0.0)
    migrated.setdefault("excluded_intervals", [])
    migrated.setdefault("auto_close", True)
    migrated.setdefault("closure_tolerance", 1.0e-6)
    migrated.setdefault("surface_tolerance", migrated.get("tolerance", 0.01))
    migrated.setdefault("w_min", -math.pi)
    migrated.setdefault("w_max", math.pi)
    migrated.setdefault("resolution_w", 24)
    object_id = legacy_object_id or migrated.get("object_id")
    try:
        object_id = str(uuid.UUID(str(object_id))) if object_id else str(uuid.uuid4())
    except (ValueError, AttributeError, TypeError):
        object_id = str(uuid.uuid4())
    migrated["object_id"] = object_id
    return migrated


def _compile_definition(definition):
    definition = migrate_definition(definition)
    if definition.get("schema_version") != SCHEMA_VERSION:
        raise MathPlotError("公式对象版本不受支持")
    if definition.get("dependencies") != []:
        raise MathPlotError("首版公式对象不支持跨对象依赖")
    mode = definition.get("mode")
    if mode not in {"Y_FUNCTION", "PARAMETRIC_CURVE", "FUNCTION_SURFACE", "PARAMETRIC_SURFACE",
                    "IMPLICIT_CURVE", "IMPLICIT_SURFACE"}:
        raise MathPlotError("未知的公式绘图类型")
    overrides = definition.get("parameter_overrides", {})
    if not isinstance(overrides, dict):
        raise MathPlotError("参数覆盖必须是 JSON 对象")
    parameters = resolve_parameters(definition.get("parameters", ""), overrides)
    expressions = definition.get("expressions", {})
    if not isinstance(expressions, dict):
        raise MathPlotError("公式分量必须是 JSON 对象")
    variables = {
        "Y_FUNCTION": {"y": {"x"}},
        "PARAMETRIC_CURVE": {"x": {"t"}, "y": {"t"}, "z": {"t"}},
        "FUNCTION_SURFACE": {"z": {"x", "y"}},
        "PARAMETRIC_SURFACE": {"x": {"u", "v"}, "y": {"u", "v"}, "z": {"u", "v"}},
        "IMPLICIT_CURVE": {"F": {"x", "y"}},
        "IMPLICIT_SURFACE": {"F": {"x", "y", "z"}},
    }[mode]
    compiled = {}
    component_fields = {
        "Y_FUNCTION": {"y": "y=f(x)"},
        "PARAMETRIC_CURVE": {"x": "x(t)", "y": "y(t)", "z": "z(t)"},
        "FUNCTION_SURFACE": {"z": "z=f(x,y)"},
        "PARAMETRIC_SURFACE": {"x": "x(u,v)", "y": "y(u,v)", "z": "z(u,v)"},
        "IMPLICIT_CURVE": {"F": "F(x,y)"},
        "IMPLICIT_SURFACE": {"F": "F(x,y,z)"},
    }[mode]
    for component, allowed in variables.items():
        source = expressions.get(component, "")
        compiled[component] = compile_expression(
            source, allowed | parameters.keys(), field=component_fields[component])

    u_min, u_max = _finite_domain(definition.get("u_min", -math.pi),
                                  definition.get("u_max", math.pi), "U / X")
    v_min, v_max = _finite_domain(definition.get("v_min", -math.pi),
                                  definition.get("v_max", math.pi), "V / Y")
    try:
        resolution_u = int(definition.get("resolution_u", 64))
        resolution_v = int(definition.get("resolution_v", 64))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("采样分辨率必须是整数") from exc
    minimum_resolution = 4 if definition.get("_preview_sampling") else 8
    if not (minimum_resolution <= resolution_u <= 512 and minimum_resolution <= resolution_v <= 512):
        raise MathPlotError(f"采样分辨率必须在 {minimum_resolution} 到 512 之间")
    if mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE", "IMPLICIT_CURVE"} and (
            (resolution_u + 1) * (resolution_v + 1) > _MAX_SURFACE_SAMPLES):
        raise MathPlotError(f"网格超过首版采样上限 {_MAX_SURFACE_SAMPLES} 个点")
    w_min, w_max = _finite_domain(definition.get("w_min", -math.pi),
                                  definition.get("w_max", math.pi), "W / Z")
    try:
        resolution_w = int(definition.get("resolution_w", 24))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("W / Z 分辨率必须是整数") from exc
    if not 4 <= resolution_w <= 256:
        raise MathPlotError("W / Z 分辨率必须在 4 到 256 之间")
    if mode == "IMPLICIT_SURFACE" and (resolution_u + 1) * (resolution_v + 1) * (resolution_w + 1) > \
            _MAX_IMPLICIT_VOLUME_SAMPLES:
        raise MathPlotError(f"隐式体采样超过上限 {_MAX_IMPLICIT_VOLUME_SAMPLES} 个点")
    try:
        length_scale = float(definition.get("length_scale", 1.0))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("长度比例必须是有限正数") from exc
    if not math.isfinite(length_scale) or not 1.0e-9 <= length_scale <= 1.0e9:
        raise MathPlotError("长度比例必须是 1e-9 到 1e9 之间的有限正数")
    try:
        tolerance = float(definition.get("tolerance", 0.01))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("弦误差容差必须是有限正数") from exc
    if not math.isfinite(tolerance) or tolerance <= 0.0 or tolerance > 1.0e6:
        raise MathPlotError("弦误差容差必须是 0 到 1e6 之间的有限正数")
    try:
        surface_tolerance = float(definition.get("surface_tolerance", tolerance))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("曲面三角形误差容差必须是有限正数") from exc
    if not math.isfinite(surface_tolerance) or surface_tolerance <= 0.0 or surface_tolerance > 1.0e6:
        raise MathPlotError("曲面三角形误差容差必须大于 0 且不超过 1e6")
    try:
        max_segment_length = float(definition.get("max_segment_length", 0.0))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("Maximum segment length must be finite and non-negative") from exc
    if not math.isfinite(max_segment_length) or not 0.0 <= max_segment_length <= 1.0e6:
        raise MathPlotError("Maximum segment length must be 0 (disabled) or between 0 and 1e6")
    try:
        max_depth = int(definition.get("max_depth", 8))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("曲线局部细分深度必须是整数") from exc
    if not 1 <= max_depth <= 12:
        raise MathPlotError("曲线局部细分深度必须在 1 到 12 之间")
    excluded_intervals = definition.get("excluded_intervals", [])
    if not isinstance(excluded_intervals, (list, tuple)):
        raise MathPlotError("excluded_intervals must be a list of [min, max] pairs")
    if len(excluded_intervals) > _MAX_EXCLUDED_INTERVALS:
        raise MathPlotError(f"At most {_MAX_EXCLUDED_INTERVALS} excluded intervals are supported")
    normalized_exclusions = []
    for index, interval in enumerate(excluded_intervals):
        if not isinstance(interval, (list, tuple)) or len(interval) != 2:
            raise MathPlotError(f"Excluded interval {index + 1} must contain two numbers")
        lower, upper = interval
        if isinstance(lower, bool) or isinstance(upper, bool):
            raise MathPlotError(f"Excluded interval {index + 1} must contain finite numbers")
        try:
            lower, upper = float(lower), float(upper)
        except (TypeError, ValueError, OverflowError) as exc:
            raise MathPlotError(f"Excluded interval {index + 1} must contain finite numbers") from exc
        if not (math.isfinite(lower) and math.isfinite(upper) and u_min <= lower < upper <= u_max):
            raise MathPlotError(f"Excluded interval {index + 1} must be increasing and inside the domain")
        if normalized_exclusions and lower < normalized_exclusions[-1][1]:
            raise MathPlotError("Excluded intervals must be sorted and non-overlapping")
        normalized_exclusions.append((lower, upper))
    if mode not in {"Y_FUNCTION", "PARAMETRIC_CURVE"} and normalized_exclusions:
        raise MathPlotError("Excluded intervals are only supported for explicit curves")
    auto_close = definition.get("auto_close", True)
    if not isinstance(auto_close, bool):
        raise MathPlotError("auto_close must be a boolean")
    try:
        closure_tolerance = float(definition.get("closure_tolerance", 1.0e-6))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("Closure tolerance must be finite and positive") from exc
    if not math.isfinite(closure_tolerance) or not 1.0e-12 <= closure_tolerance <= 1.0e6:
        raise MathPlotError("Closure tolerance must be between 1e-12 and 1e6")
    try:
        level = float(definition.get("level", 0.0))
    except (TypeError, ValueError, OverflowError) as exc:
        raise MathPlotError("等值线数值必须是有限实数") from exc
    if not math.isfinite(level):
        raise MathPlotError("等值线数值必须是有限实数")
    return {
        "mode": mode,
        "compiled": compiled,
        "parameters": parameters,
        "u_min": u_min,
        "u_max": u_max,
        "v_min": v_min,
        "v_max": v_max,
        "w_min": w_min,
        "w_max": w_max,
        "resolution_u": resolution_u,
        "resolution_v": resolution_v,
        "resolution_w": resolution_w,
        "length_scale": length_scale,
        "tolerance": tolerance,
        "surface_tolerance": surface_tolerance,
        "max_segment_length": max_segment_length,
        "max_depth": max_depth,
        "excluded_intervals": normalized_exclusions,
        "auto_close": auto_close,
        "closure_tolerance": closure_tolerance,
        "level": level,
    }


def _eval_component(compiled, parameters, variables):
    return evaluate_expression(compiled, {**parameters, **variables})


_MODE_COORDINATES = {
    "Y_FUNCTION": ("x",),
    "PARAMETRIC_CURVE": ("t",),
    "FUNCTION_SURFACE": ("x", "y"),
    "PARAMETRIC_SURFACE": ("u", "v"),
    "IMPLICIT_CURVE": ("x", "y"),
    "IMPLICIT_SURFACE": ("x", "y", "z"),
}


def _scaled_point(point, length_scale):
    scaled = tuple(float(component) * length_scale for component in point)
    if any(not math.isfinite(value) or abs(value) > _MAX_COORDINATE for value in scaled):
        raise MathPlotError("缩放后的坐标超出首版范围")
    return scaled


def _evaluate_point_prepared(prepared, coordinates, with_derivatives=False):
    mode = prepared["mode"]
    variable_names = _MODE_COORDINATES[mode]
    expected = set(variable_names)
    if not isinstance(coordinates, dict) or set(coordinates) != expected:
        names = ", ".join(variable_names)
        raise MathPlotError(f"{mode} requires exactly these coordinates: {names}")
    environment = {}
    for name, value in coordinates.items():
        if isinstance(value, bool):
            raise MathPlotError(f"Coordinate {name} must be a finite real number")
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise MathPlotError(f"Coordinate {name} must be a finite real number") from exc
        if not math.isfinite(value) or abs(value) > _MAX_DOMAIN:
            raise MathPlotError(f"Coordinate {name} is outside the supported range")
        environment[name] = value
    bounds = {
        "x": (prepared["u_min"], prepared["u_max"]),
        "t": (prepared["u_min"], prepared["u_max"]),
        "u": (prepared["u_min"], prepared["u_max"]),
        "y": (prepared["v_min"], prepared["v_max"]),
        "v": (prepared["v_min"], prepared["v_max"]),
        "z": (prepared["w_min"], prepared["w_max"]),
    }
    for name, value in environment.items():
        minimum, maximum = bounds[name]
        if value < minimum or value > maximum:
            return {
                "point": None, "value": None, "residual": None, "valid": False,
                "diagnostic": f"Coordinate {name} is outside the formula domain",
                "coordinates": environment, "mode": mode,
                "jacobian": None, "field_gradient": None,
                "derivative_valid": False, "derivative_smooth": False,
                "derivative_diagnostic": "Coordinate is outside the formula domain",
            }

    def evaluate_component(component):
        try:
            return _eval_component(prepared["compiled"][component], prepared["parameters"], environment)
        except MathPlotError as exc:
            if exc.field:
                raise
            fields = {
                "y": "y=f(x)", "F": "F(x,y)", "z": "z=f(x,y)",
                "x": "x(t/u,v)",
            }
            raise MathPlotError(exc.message, field=fields.get(component, f"{component} formula"),
                                line=exc.line, column=exc.column) from exc
        except (ArithmeticError, ValueError, TypeError, OverflowError) as exc:
            fields = {"y": "y=f(x)", "F": "F(x,y)", "z": "z=f(x,y)",
                      "x": "x(t/u,v)"}
            raise MathPlotError(str(exc), field=fields.get(component, f"{component} formula")) from exc

    try:
        compiled = prepared["compiled"]
        parameters = prepared["parameters"]
        if mode == "Y_FUNCTION":
            raw_point = (environment["x"], evaluate_component("y"), 0.0)
            value = residual = None
        elif mode == "PARAMETRIC_CURVE":
            raw_point = tuple(evaluate_component(axis) for axis in ("x", "y", "z"))
            value = residual = None
        elif mode == "FUNCTION_SURFACE":
            raw_point = (environment["x"], environment["y"], evaluate_component("z"))
            value = residual = None
        elif mode == "IMPLICIT_SURFACE":
            raw_point = tuple(environment[axis] for axis in ("x", "y", "z"))
            value = evaluate_component("F")
            residual = value - prepared["level"]
        elif mode == "PARAMETRIC_SURFACE":
            raw_point = tuple(evaluate_component(axis) for axis in ("x", "y", "z"))
            value = residual = None
        else:
            value = evaluate_component("F")
            residual = value - prepared["level"]
            raw_point = (environment["x"], environment["y"], 0.0)
        result = {
            "point": _scaled_point(raw_point, prepared["length_scale"]),
            "value": value,
            "residual": residual,
            "valid": True,
            "diagnostic": None,
            "coordinates": environment,
            "mode": mode,
            "jacobian": None,
            "field_gradient": None,
            "derivative_valid": False,
            "derivative_smooth": False,
            "derivative_diagnostic": "Derivatives were not requested",
        }
        if not with_derivatives:
            return result

        component_names = ("y",) if mode == "Y_FUNCTION" else (
            ("x", "y", "z") if mode in {"PARAMETRIC_CURVE", "PARAMETRIC_SURFACE"} else
            ("z",) if mode == "FUNCTION_SURFACE" else ("F",))
        gradients = {}
        smooth_values = []
        for component in component_names:
            try:
                _value, gradient, smooth = differentiate_expression(
                    compiled[component], {**parameters, **environment}, variable_names)
            except (ArithmeticError, ValueError, TypeError, OverflowError, MathPlotError):
                gradient, smooth = None, False
            gradients[component] = gradient
            smooth_values.append(smooth)
        scale = prepared["length_scale"]
        if mode == "Y_FUNCTION":
            gradient = gradients["y"]
            result["jacobian"] = None if gradient is None else {
                "x": (scale, scale * gradient[0], 0.0)}
        elif mode == "PARAMETRIC_CURVE":
            if all(gradients[axis] is not None for axis in ("x", "y", "z")):
                result["jacobian"] = {
                    "t": tuple(scale * gradients[axis][0] for axis in ("x", "y", "z"))}
        elif mode == "FUNCTION_SURFACE":
            gradient = gradients["z"]
            if gradient is not None:
                result["jacobian"] = {
                    "x": (scale, 0.0, scale * gradient[0]),
                    "y": (0.0, scale, scale * gradient[1]),
                }
        elif mode == "PARAMETRIC_SURFACE":
            if all(gradients[axis] is not None for axis in ("x", "y", "z")):
                result["jacobian"] = {
                    name: tuple(scale * gradients[axis][index] for axis in ("x", "y", "z"))
                    for index, name in enumerate(("u", "v"))
                }
        elif mode == "IMPLICIT_CURVE":
            gradient = gradients["F"]
            result["field_gradient"] = None if gradient is None else {
                "x": gradient[0], "y": gradient[1]}
            result["jacobian"] = {"x": (scale, 0.0, 0.0), "y": (0.0, scale, 0.0)}
        else:
            gradient = gradients["F"]
            result["field_gradient"] = None if gradient is None else {
                "x": gradient[0], "y": gradient[1], "z": gradient[2]}
            result["jacobian"] = {axis: tuple(scale if index == axis_index else 0.0
                                              for index in range(3))
                                   for axis_index, axis in enumerate(("x", "y", "z"))}

        result["derivative_valid"] = (
            result["jacobian"] is not None and
            (not mode.startswith("IMPLICIT_") or result["field_gradient"] is not None))
        result["derivative_smooth"] = result["derivative_valid"] and all(smooth_values)
        result["derivative_diagnostic"] = (
            None if result["derivative_valid"] and result["derivative_smooth"] else
            "Derivative is unavailable at this point or the expression is not smooth there")
        return result
    except (ArithmeticError, ValueError, TypeError, OverflowError, MathPlotError) as exc:
        return {
            "point": None,
            "value": None,
            "residual": None,
            "valid": False,
            "diagnostic": str(exc),
            "field": getattr(exc, "field", None),
            "line": getattr(exc, "line", None),
            "column": getattr(exc, "column", None),
            "coordinates": environment,
            "mode": mode,
            "jacobian": None,
            "field_gradient": None,
            "derivative_valid": False,
            "derivative_smooth": False,
            "derivative_diagnostic": str(exc),
        }

def evaluate_point(definition, coordinates, *, with_derivatives=True):
    """Evaluate a formula point and optionally return its forward-mode Jacobian."""
    prepared = _compile_definition(migrate_definition(definition))
    return _evaluate_point_prepared(prepared, coordinates, with_derivatives=with_derivatives)


def _point_distance(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def _vector_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _vector_dot(a, b):
    return sum(a[index] * b[index] for index in range(3))


def _vector_length(value):
    return math.sqrt(_vector_dot(value, value))


def _drain_geometry_steps(generator):
    while True:
        try:
            next(generator)
        except StopIteration as result:
            return result.value


def _curve_geometry_steps(definition, prepared):
    mode = prepared["mode"]
    xmin, xmax = prepared["u_min"], prepared["u_max"]
    cache = {}
    diagnostics = {}
    budget_hit = False

    def point_at(parameter):
        nonlocal budget_hit
        if parameter in cache:
            return cache[parameter]
        if len(cache) >= _MAX_CURVE_EVALUATIONS:
            budget_hit = True
            diagnostics[parameter] = "curve evaluation budget reached"
            return None
        try:
            coordinate = {"x": parameter} if mode == "Y_FUNCTION" else {"t": parameter}
            result = _evaluate_point_prepared(prepared, coordinate)
            point = result["point"] if result["valid"] else None
            if point is None:
                diagnostics[parameter] = result["diagnostic"] or "undefined formula value"
        except (ArithmeticError, ValueError, TypeError, OverflowError) as exc:
            point = None
            diagnostics[parameter] = str(exc)
        cache[parameter] = point
        return point

    max_depth = prepared["max_depth"]
    tolerance = prepared["tolerance"]
    max_segment_length = prepared["max_segment_length"]
    cosine_limit = math.cos(math.radians(10.0))
    unresolved = 0
    max_error = 0.0
    observed_max_segment_length = 0.0
    processed_cells = 0

    def merge(pieces):
        result = []
        for piece in pieces:
            if not piece:
                continue
            if result and abs(result[-1][-1][0] - piece[0][0]) <= 1.0e-14:
                result[-1].extend(piece[1:])
            else:
                result.append(piece)
        return result

    def valid_runs(samples):
        runs = []
        current = []
        for sample in samples:
            if sample[1] is None:
                if len(current) >= 2:
                    runs.append(current)
                current = []
            elif current and abs(current[-1][0] - sample[0]) <= 1.0e-14:
                current[-1] = sample
            else:
                current.append(sample)
        if len(current) >= 2:
            runs.append(current)
        return runs

    def refine(a, b, pa, pb, depth):
        nonlocal unresolved, max_error, observed_max_segment_length, processed_cells
        width = b - a
        parameters = (a, a + width * 0.25, a + width * 0.5,
                      a + width * 0.75, b)
        points = (pa, point_at(parameters[1]), point_at(parameters[2]),
                  point_at(parameters[3]), pb)
        samples = list(zip(parameters, points))
        if all(point is not None for point in points):
            deviations = []
            for fraction, point in zip((0.25, 0.5, 0.75), points[1:-1]):
                chord_point = tuple(pa[axis] * (1.0 - fraction) + pb[axis] * fraction
                                    for axis in range(3))
                deviations.append(_point_distance(point, chord_point))
            error = max(deviations)
            segment_lengths = [_point_distance(points[index], points[index + 1])
                               for index in range(4)]
            segment_length = max(segment_lengths)
            observed_max_segment_length = max(observed_max_segment_length, segment_length)
            turn_ok = True
            for index in range(1, 4):
                first = tuple(points[index][axis] - points[index - 1][axis] for axis in range(3))
                second = tuple(points[index + 1][axis] - points[index][axis] for axis in range(3))
                first_length = math.sqrt(sum(value * value for value in first))
                second_length = math.sqrt(sum(value * value for value in second))
                if first_length > 1.0e-15 and second_length > 1.0e-15:
                    cosine = sum(first[axis] * second[axis] for axis in range(3)) / (
                        first_length * second_length)
                    if cosine < cosine_limit:
                        turn_ok = False
            length_ok = max_segment_length == 0.0 or segment_length <= max_segment_length
            if error <= tolerance and turn_ok and length_ok:
                max_error = max(max_error, error)
                processed_cells += 1
                if processed_cells % _CURVE_STEPS_PER_TICK == 0:
                    yield {"phase": "curve", "samples": len(cache), "cells": processed_cells}
                return [samples]
            if depth >= max_depth or budget_hit:
                unresolved += 1
                max_error = max(max_error, error)
                processed_cells += 1
                if processed_cells % _CURVE_STEPS_PER_TICK == 0:
                    yield {"phase": "curve", "samples": len(cache), "cells": processed_cells}
                return [samples]
        elif depth >= max_depth or budget_hit:
            processed_cells += 1
            if processed_cells % _CURVE_STEPS_PER_TICK == 0:
                yield {"phase": "curve", "samples": len(cache), "cells": processed_cells}
            if budget_hit and pa is not None and pb is not None:
                unresolved += 1
                return [[(a, pa), (b, pb)]]
            return valid_runs(samples)

        q1, midpoint, q3 = parameters[1:4]
        p1, pm, p3 = points[1:4]
        pieces = []
        pieces.extend((yield from refine(a, q1, pa, p1, depth + 1)))
        pieces.extend((yield from refine(q1, midpoint, p1, pm, depth + 1)))
        pieces.extend((yield from refine(midpoint, q3, pm, p3, depth + 1)))
        pieces.extend((yield from refine(q3, b, p3, pb, depth + 1)))
        return merge(pieces)

    exclusions = prepared["excluded_intervals"]
    allowed_spans = []
    cursor = xmin
    for lower, upper in exclusions:
        if lower > cursor:
            allowed_spans.append((cursor, lower))
        cursor = upper
    if cursor < xmax:
        allowed_spans.append((cursor, xmax))

    segments = []
    total_width = xmax - xmin
    for span_start, span_end in allowed_spans:
        if budget_hit:
            break
        span_width = span_end - span_start
        seed_segments = max(1, math.ceil(prepared["resolution_u"] * span_width / total_width))
        span_segments = []
        for index in range(seed_segments):
            a = span_start if index == 0 else span_start + span_width * index / seed_segments
            b = span_end if index == seed_segments - 1 else span_start + span_width * (index + 1) / seed_segments
            span_segments.extend((yield from refine(a, b, point_at(a), point_at(b), 0)))
            if budget_hit:
                break
        segments.extend(merge(span_segments))
    if not segments:
        raise MathPlotError("No valid curve samples were found in the defined domain")

    closed_lines = []
    seam_errors = []
    seam_angles = []
    for line in segments:
        first, last = line[0][1], line[-1][1]
        position_error = _point_distance(first, last)
        scale = max(1.0, math.sqrt(sum(value * value for value in first)),
                    math.sqrt(sum(value * value for value in last)))
        close_threshold = max(prepared["closure_tolerance"], scale * 1.0e-9)
        is_closed = prepared["auto_close"] and len(line) >= 3 and position_error <= close_threshold
        closed_lines.append(is_closed)
        seam_errors.append(position_error)
        if is_closed and len(line) >= 4:
            start_tangent = tuple(line[1][1][axis] - first[axis] for axis in range(3))
            end_tangent = tuple(last[axis] - line[-2][1][axis] for axis in range(3))
            start_length = math.sqrt(sum(value * value for value in start_tangent))
            end_length = math.sqrt(sum(value * value for value in end_tangent))
            if start_length > 1.0e-15 and end_length > 1.0e-15:
                cosine = max(-1.0, min(1.0, sum(start_tangent[axis] * end_tangent[axis]
                                               for axis in range(3)) /
                                        (start_length * end_length)))
                seam_angles.append(math.degrees(math.acos(cosine)))
            else:
                seam_angles.append(None)
        else:
            seam_angles.append(None)

    valid_samples = sum(1 for point in cache.values() if point is not None)
    retained_max_segment_length = max(
        (_point_distance(first[1], second[1])
         for line in segments for first, second in zip(line, line[1:])),
        default=0.0)
    open_endpoint_diagnostics = [
        {"parameter": parameter, "diagnostic": diagnostic}
        for parameter, diagnostic in sorted(diagnostics.items())[:16]
    ]
    return {
        "kind": "CURVE",
        "lines": segments,
        "sample_parameters": [[sample[0] for sample in line] for line in segments],
        "closed_lines": closed_lines,
        "seam_position_errors": seam_errors,
        "seam_tangent_angles": seam_angles,
        "valid_samples": valid_samples,
        "invalid_samples": sum(1 for point in cache.values() if point is None),
        "evaluations": len(cache),
        "max_chord_error": max_error,
        "max_segment_length_observed": observed_max_segment_length,
        "max_retained_segment_length": retained_max_segment_length,
        "error_estimate_kind": "SAMPLED",
        "excluded_intervals": [list(interval) for interval in exclusions],
        "open_endpoint_diagnostics": open_endpoint_diagnostics,
        "unresolved_intervals": unresolved,
        "budget_hit": budget_hit,
        "tolerance_satisfied": unresolved == 0 and not budget_hit,
        "face_count": 0,
    }


def _curve_geometry(definition, prepared):
    return _drain_geometry_steps(_curve_geometry_steps(definition, prepared))


def _surface_geometry_steps(prepared):
    """Yield bounded chunks while refining, then return an adaptive triangle mesh."""
    mode = prepared["mode"]
    u_count, v_count = prepared["resolution_u"], prepared["resolution_v"]
    u_min, u_max = prepared["u_min"], prepared["u_max"]
    v_min, v_max = prepared["v_min"], prepared["v_max"]
    tolerance = prepared["surface_tolerance"]
    max_depth = prepared["max_depth"]
    cache = {}
    evaluations = 0
    invalid_samples = 0
    budget_hit = False
    unresolved_cells = 0
    max_error = 0.0
    max_reached_depth = 0
    leaves = []

    def sample(u, v):
        nonlocal evaluations, invalid_samples, budget_hit
        key = (round(u, 14), round(v, 14))
        if key in cache:
            return cache[key]
        if evaluations >= _MAX_SURFACE_SAMPLES:
            budget_hit = True
            return None
        coordinates = {"x": u, "y": v} if mode == "FUNCTION_SURFACE" else {"u": u, "v": v}
        result = _evaluate_point_prepared(prepared, coordinates)
        evaluations += 1
        point = result["point"] if result["valid"] else None
        if point is None:
            invalid_samples += 1
        sample_value = {"point": point, "uv": (u, v), "diagnostic": result.get("diagnostic")}
        cache[key] = sample_value
        return sample_value

    def refine(u0, u1, v0, v1, depth, corners):
        nonlocal unresolved_cells, max_error, max_reached_depth
        max_reached_depth = max(max_reached_depth, depth)
        um, vm = (u0 + u1) * 0.5, (v0 + v1) * 0.5
        bottom = sample(um, v0)
        right = sample(u1, vm)
        top = sample(um, v1)
        left = sample(u0, vm)
        center = sample(um, vm)
        probes = (bottom, right, top, left, center)
        all_values = (*corners, *probes)
        valid = all(item is not None and item["point"] is not None for item in all_values)
        error = math.inf
        if valid:
            p00, p10, p11, p01 = (item["point"] for item in corners)
            expected = (
                tuple((p00[k] + p10[k]) * 0.5 for k in range(3)),
                tuple((p10[k] + p11[k]) * 0.5 for k in range(3)),
                tuple((p01[k] + p11[k]) * 0.5 for k in range(3)),
                tuple((p00[k] + p01[k]) * 0.5 for k in range(3)),
                tuple((p00[k] + p11[k]) * 0.5 for k in range(3)),
                tuple((p10[k] + p01[k]) * 0.5 for k in range(3)),
            )
            error = max(_point_distance(item["point"], estimate)
                        for item, estimate in zip((*probes[:4], center, center), expected))
        needs_refine = not valid or error > tolerance
        if needs_refine and depth < max_depth and not budget_hit:
            yield from refine(u0, um, v0, vm, depth + 1,
                              (corners[0], bottom, center, left))
            yield from refine(um, u1, v0, vm, depth + 1,
                              (bottom, corners[1], right, center))
            yield from refine(um, u1, vm, v1, depth + 1,
                              (center, right, corners[2], top))
            yield from refine(u0, um, vm, v1, depth + 1,
                              (left, center, top, corners[3]))
        else:
            leaves.append((u0, u1, v0, v1, depth, center))
            if math.isfinite(error):
                max_error = max(max_error, error)
            if needs_refine:
                unresolved_cells += 1
        if budget_hit and needs_refine:
            unresolved_cells += 1
        if len(leaves) % _SURFACE_STEPS_PER_TICK == 0:
            yield {"phase": "refine", "samples": evaluations, "cells": len(leaves)}

    processed_base_cells = 0
    for i in range(u_count):
        u0 = u_min + (u_max - u_min) * i / u_count
        u1 = u_min + (u_max - u_min) * (i + 1) / u_count
        for j in range(v_count):
            v0 = v_min + (v_max - v_min) * j / v_count
            v1 = v_min + (v_max - v_min) * (j + 1) / v_count
            corners = (sample(u0, v0), sample(u1, v0), sample(u1, v1), sample(u0, v1))
            if any(item is None for item in corners):
                unresolved_cells += 1
                budget_hit = True
                break
            yield from refine(u0, u1, v0, v1, 0, corners)
            processed_base_cells += 1
            if processed_base_cells % _SURFACE_STEPS_PER_TICK == 0:
                yield {"phase": "seed", "samples": evaluations, "cells": processed_base_cells}
            if budget_hit:
                break
        if budget_hit:
            break
    total_base_cells = u_count * v_count
    if processed_base_cells < total_base_cells:
        unresolved_cells += total_base_cells - processed_base_cells

    # Collect every leaf corner along each parameter-space line so finer neighbors
    # contribute matching vertices to the coarse side and leave no T-junction cracks.
    horizontal = {}
    vertical = {}
    for u0, u1, v0, v1, _depth, _center in leaves:
        for v in (v0, v1):
            horizontal.setdefault(v, set()).update((u0, u1))
        for u in (u0, u1):
            vertical.setdefault(u, set()).update((v0, v1))

    # Periodic edges are welded only when their sampled boundary positions agree.
    periodic_u_pairs = {}
    periodic_v_pairs = {}
    valid_points = [item["point"] for item in cache.values() if item["point"] is not None]
    if valid_points:
        bounds = [max(point[axis] for point in valid_points) -
                  min(point[axis] for point in valid_points) for axis in range(3)]
        coordinate_scale = max(math.sqrt(sum(value * value for value in bounds)), 1.0e-12)
    else:
        coordinate_scale = 1.0
    seam_tolerance = max(1.0e-12, coordinate_scale * 1.0e-8)
    u_edge_values = sorted(set(vertical.get(u_min, ())) | set(vertical.get(u_max, ())))
    if len(u_edge_values) >= 2 and u_min in vertical and u_max in vertical:
        matched = 0
        for v in u_edge_values:
            a, b = sample(u_min, v), sample(u_max, v)
            if a is not None and b is not None and a["point"] is not None and b["point"] is not None:
                if _point_distance(a["point"], b["point"]) <= seam_tolerance:
                    periodic_u_pairs[(u_max, v)] = (u_min, v)
                    matched += 1
        if matched / len(u_edge_values) < 0.9:
            periodic_u_pairs.clear()
        else:
            for v in u_edge_values:
                horizontal.setdefault(v_min, set()).add(u_min)
                horizontal.setdefault(v_max, set()).add(u_max)
    v_edge_values = sorted(set(horizontal.get(v_min, ())) | set(horizontal.get(v_max, ())))
    if len(v_edge_values) >= 2 and v_min in horizontal and v_max in horizontal:
        matched = 0
        for u in v_edge_values:
            a, b = sample(u, v_min), sample(u, v_max)
            if a is not None and b is not None and a["point"] is not None and b["point"] is not None:
                if _point_distance(a["point"], b["point"]) <= seam_tolerance:
                    periodic_v_pairs[(u, v_max)] = (u, v_min)
                    matched += 1
        if matched / len(v_edge_values) < 0.9:
            periodic_v_pairs.clear()

    # Add newly sampled seam points to edge maps before triangulation.
    for u, v in tuple(periodic_u_pairs) + tuple(periodic_u_pairs.values()):
        horizontal.setdefault(v, set()).add(u)
        vertical.setdefault(u, set()).add(v)
    for u, v in tuple(periodic_v_pairs) + tuple(periodic_v_pairs.values()):
        horizontal.setdefault(v, set()).add(u)
        vertical.setdefault(u, set()).add(v)

    values = []
    parameter_values = []
    sample_indices = {}

    def vertex_index(key):
        while key in periodic_u_pairs or key in periodic_v_pairs:
            key = periodic_u_pairs.get(key, periodic_v_pairs.get(key, key))
        if key not in sample_indices:
            value = sample(*key)
            if value is None or value["point"] is None:
                return -1
            sample_indices[key] = len(values)
            values.append(value["point"])
            parameter_values.append(value["uv"])
        return sample_indices[key]

    faces = []
    invalid_cells = 0
    degenerate_cells = 0
    winding_flips = 0

    def edge_values(line_map, fixed, low, high, reverse=False):
        values_on_line = sorted(value for value in line_map.get(fixed, ())
                                if low - 1.0e-14 <= value <= high + 1.0e-14)
        return list(reversed(values_on_line)) if reverse else values_on_line

    processed_leaves = 0
    for u0, u1, v0, v1, _depth, center in leaves:
        ring = []
        ring.extend((u, v0) for u in edge_values(horizontal, v0, u0, u1))
        ring.extend((u1, v) for v in edge_values(vertical, u1, v0, v1)[1:])
        ring.extend((u, v1) for u in edge_values(horizontal, v1, u0, u1, reverse=True)[1:])
        ring.extend((u0, v) for v in edge_values(vertical, u0, v0, v1, reverse=True)[1:-1])
        center_key = (round((u0 + u1) * 0.5, 14), round((v0 + v1) * 0.5, 14))
        center_index = vertex_index(center_key)
        indices = [vertex_index(key) for key in ring]
        if center_index < 0 or len(indices) < 3:
            invalid_cells += 1
            continue
        before = len(faces)
        cell_invalid = False
        derivative_coords = ({"x": center_key[0], "y": center_key[1]}
                             if mode == "FUNCTION_SURFACE" else
                             {"u": center_key[0], "v": center_key[1]})
        derivative_result = _evaluate_point_prepared(prepared, derivative_coords,
                                                     with_derivatives=True)
        jacobian = derivative_result.get("jacobian") or {}
        du, dv = jacobian.get("x" if mode == "FUNCTION_SURFACE" else "u"), \
            jacobian.get("y" if mode == "FUNCTION_SURFACE" else "v")
        desired_normal = _vector_cross(du, dv) if du is not None and dv is not None else None
        for index, current in enumerate(indices):
            following = indices[(index + 1) % len(indices)]
            if current < 0 or following < 0 or current == following:
                cell_invalid = True
                continue
            a, b, c = values[center_index], values[current], values[following]
            edge_ab = tuple(b[k] - a[k] for k in range(3))
            edge_ac = tuple(c[k] - a[k] for k in range(3))
            cross = _vector_cross(edge_ab, edge_ac)
            area_twice = _vector_length(cross)
            local_scale = max(_point_distance(a, b), _point_distance(a, c), 1.0e-15)
            if area_twice <= max(1.0e-30, local_scale * local_scale * 1.0e-12):
                degenerate_cells += 1
                continue
            face = (center_index, current, following)
            if desired_normal is not None and _vector_dot(cross, desired_normal) < 0.0:
                face = (center_index, following, current)
                winding_flips += 1
            faces.append(face)
        if len(faces) == before:
            degenerate_cells += 1
        if cell_invalid:
            invalid_cells += 1
        processed_leaves += 1
        if processed_leaves % _SURFACE_STEPS_PER_TICK == 0:
            yield {"phase": "mesh", "samples": evaluations, "cells": processed_leaves}

    if not faces:
        raise MathPlotError("曲面没有有效网格面；请检查公式和参数定义域")
    referenced = sorted({index for face in faces for index in face})
    remap = {old: new for new, old in enumerate(referenced)}
    vertices = [values[index] for index in referenced]
    parameters = [parameter_values[index] for index in referenced]
    faces = [tuple(remap[index] for index in face) for face in faces]
    return {
        "kind": "MESH",
        "vertices": vertices,
        "parameters": parameters,
        "faces": faces,
        "valid_samples": len(cache) - invalid_samples,
        "invalid_samples": invalid_samples,
        "evaluations": evaluations,
        "invalid_cells": invalid_cells,
        "degenerate_cells": degenerate_cells,
        "face_count": len(faces),
        "max_triangle_error": 0.0 if not math.isfinite(max_error) else max_error,
        "error_estimate_kind": "SAMPLED",
        "unresolved_cells": unresolved_cells,
        "budget_hit": budget_hit,
        "max_depth_reached": max_reached_depth,
        "tolerance_satisfied": unresolved_cells == 0 and not budget_hit,
        "periodic_u": bool(periodic_u_pairs),
        "periodic_v": bool(periodic_v_pairs),
        "periodic_u_welded_vertices": len(periodic_u_pairs),
        "periodic_v_welded_vertices": len(periodic_v_pairs),
        "winding_flips": winding_flips,
        "leaf_cells": len(leaves),
    }


def _grid_surface_geometry(definition, prepared):
    return _drain_geometry_steps(_surface_geometry_steps(prepared))


def _refine_implicit_stationary_zero(prepared, seed, steps, bounds, local_scale, sample):
    """Refine a sampled non-degenerate field extremum and accept it only at the requested level."""
    dimension = len(seed)
    axes = ("x", "y", "z")[:dimension]
    point = [float(value) for value in seed]
    seed = tuple(point)
    gradient_tolerance = max(1.0e-12, local_scale / min(steps) * 1.0e-8)
    residual_tolerance = max(1.0e-12, local_scale * 1.0e-10)

    for _iteration in range(8):
        try:
            center = sample(*point, derivatives=True)
        except (ArithmeticError, ValueError, TypeError, OverflowError):
            return None
        if center is None or not center["valid"]:
            return None
        center_gradient = center.get("field_gradient")
        if center_gradient is None:
            return None
        gradient = [center_gradient[axis] for axis in axes]

        hessian = [[0.0] * dimension for _ in range(dimension)]
        for axis_index in range(dimension):
            h = min(steps[axis_index] * 0.125,
                    max(1.0e-7, abs(point[axis_index]) * 1.0e-6))
            if h <= 0.0:
                return None
            before, after = list(point), list(point)
            before[axis_index] -= h
            after[axis_index] += h
            if before[axis_index] < bounds[axis_index][0] or after[axis_index] > bounds[axis_index][1]:
                return None
            try:
                gradient_before = sample(*before, derivatives=True)
                gradient_after = sample(*after, derivatives=True)
            except (ArithmeticError, ValueError, TypeError, OverflowError):
                return None
            if (gradient_before is None or gradient_after is None or
                    not gradient_before["valid"] or not gradient_after["valid"]):
                return None
            for row, axis in enumerate(axes):
                hessian[row][axis_index] = (
                    gradient_after["field_gradient"][axis] -
                    gradient_before["field_gradient"][axis]) / (2.0 * h)

        for row in range(dimension):
            for column in range(row + 1, dimension):
                symmetric = 0.5 * (hessian[row][column] + hessian[column][row])
                hessian[row][column] = hessian[column][row] = symmetric

        matrix_scale = max(abs(value) for row in hessian for value in row)
        if not math.isfinite(matrix_scale) or matrix_scale <= 1.0e-30:
            return None
        normalized = [[value / matrix_scale for value in row] for row in hessian]
        if dimension == 2:
            minor_2 = normalized[0][0] * normalized[1][1] - normalized[0][1] * normalized[1][0]
            definite = minor_2 > 1.0e-12 and abs(normalized[0][0]) > 1.0e-12
        else:
            minor_2 = normalized[0][0] * normalized[1][1] - normalized[0][1] * normalized[1][0]
            minor_3 = (
                normalized[0][0] * (normalized[1][1] * normalized[2][2] -
                                    normalized[1][2] * normalized[2][1]) -
                normalized[0][1] * (normalized[1][0] * normalized[2][2] -
                                    normalized[1][2] * normalized[2][0]) +
                normalized[0][2] * (normalized[1][0] * normalized[2][1] -
                                    normalized[1][1] * normalized[2][0]))
            positive = (normalized[0][0] > 1.0e-12 and minor_2 > 1.0e-12 and
                        minor_3 > 1.0e-12)
            negative = (normalized[0][0] < -1.0e-12 and minor_2 > 1.0e-12 and
                        minor_3 < -1.0e-12)
            definite = positive or negative
        if not definite:
            return None

        if math.sqrt(sum(value * value for value in gradient)) <= gradient_tolerance:
            if abs(center["residual"]) <= residual_tolerance:
                return tuple(point), center["residual"]
            return None

        augmented = [normalized[row][:] + [-gradient[row] / matrix_scale]
                     for row in range(dimension)]
        for column in range(dimension):
            pivot = max(range(column, dimension), key=lambda row: abs(augmented[row][column]))
            if abs(augmented[pivot][column]) <= 1.0e-12:
                return None
            augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
            divisor = augmented[column][column]
            augmented[column] = [value / divisor for value in augmented[column]]
            for row in range(dimension):
                if row == column:
                    continue
                factor = augmented[row][column]
                augmented[row] = [value - factor * pivot_value
                                  for value, pivot_value in zip(augmented[row], augmented[column])]
        delta = [augmented[row][-1] for row in range(dimension)]
        if not all(math.isfinite(value) for value in delta):
            return None
        damping = min([1.0] + [0.75 * steps[index] / abs(value)
                               for index, value in enumerate(delta) if abs(value) > 0.0])
        proposal = [point[index] + damping * delta[index] for index in range(dimension)]
        if any(abs(proposal[index] - seed[index]) > 0.75 * steps[index] or
               proposal[index] < bounds[index][0] or proposal[index] > bounds[index][1]
               for index in range(dimension)):
            return None
        point = proposal

    return None


def _implicit_curve_geometry_steps(definition, prepared):
    """Refined marching squares with edge root solves and an asymptotic saddle decider."""
    base_u_count, base_v_count = prepared["resolution_u"], prepared["resolution_v"]
    refinement = (2 if (2 * base_u_count + 1) * (2 * base_v_count + 1) <= _MAX_SURFACE_SAMPLES
                  else 1)
    u_count, v_count = base_u_count * refinement, base_v_count * refinement
    x_min, x_max = prepared["u_min"], prepared["u_max"]
    y_min, y_max = prepared["v_min"], prepared["v_max"]
    level = prepared["level"]
    grid = [[None] * (v_count + 1) for _ in range(u_count + 1)]
    valid_samples = 0
    evaluations = 0

    def sample(x, y, derivatives=False):
        nonlocal evaluations
        if evaluations >= _MAX_SURFACE_SAMPLES:
            return None
        evaluations += 1
        try:
            result = _evaluate_point_prepared(
                prepared, {"x": x, "y": y}, with_derivatives=derivatives)
        except (MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
            return None
        return result if result["valid"] else None
    for i in range(u_count + 1):
        x = x_min + (x_max - x_min) * i / u_count
        for j in range(v_count + 1):
            y = y_min + (y_max - y_min) * j / v_count
            try:
                result = sample(x, y)
                if result is None:
                    raise MathPlotError("undefined field sample")
                value = result["residual"]
                grid[i][j] = value
                valid_samples += 1
            except (ArithmeticError, ValueError, TypeError, OverflowError):
                pass
            if evaluations and evaluations % _SURFACE_STEPS_PER_TICK == 0:
                yield {"phase": "implicit-grid", "samples": evaluations, "cells": 0}

    touch_points = []
    dx = (x_max - x_min) / u_count
    dy = (y_max - y_min) / v_count
    for i in range(u_count + 1):
        x = x_min + dx * i
        for j in range(v_count + 1):
            if grid[i][j] != 0.0:
                continue
            y = y_min + dy * j
            result = sample(x, y, derivatives=True)
            gradient = result.get("field_gradient") if result else None
            if gradient is None:
                continue
            neighborhood = [abs(grid[ii][jj]) for ii in range(max(0, i - 1), min(u_count, i + 1) + 1)
                            for jj in range(max(0, j - 1), min(v_count, j + 1) + 1)
                            if grid[ii][jj] is not None]
            local_scale = max((value for value in neighborhood), default=1.0)
            local_values = [grid[ii][jj] for ii in range(max(0, i - 1), min(u_count, i + 1) + 1)
                            for jj in range(max(0, j - 1), min(v_count, j + 1) + 1)
                            if grid[ii][jj] is not None and (ii, jj) != (i, j)]
            isolated_sign = local_values and (all(value > 0.0 for value in local_values) or
                                               all(value < 0.0 for value in local_values))
            if isolated_sign and math.hypot(gradient["x"], gradient["y"]) <= \
                    max(1.0e-12, local_scale / min(dx, dy) * 1.0e-8):
                touch_points.append((x, y))

    stationary_candidates = 0
    stationary_search_budget_hit = False
    touch_residuals = []
    checked_samples = 0
    for i in range(1, u_count):
        for j in range(1, v_count):
            checked_samples += 1
            value = grid[i][j]
            if value is not None and value != 0.0:
                neighborhood = [grid[ii][jj]
                                for ii in range(i - 1, i + 2)
                                for jj in range(j - 1, j + 2)]
                if all(sample_value is not None for sample_value in neighborhood):
                    neighbors = [grid[i + offset_i][j + offset_j]
                                 for offset_i, offset_j in
                                 ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1),
                                  (1, -1), (1, 0), (1, 1))]
                    same_sign = (value > 0.0 and all(sample_value >= 0.0 for sample_value in neighbors) or
                                 value < 0.0 and all(sample_value <= 0.0 for sample_value in neighbors))
                    local_minimum = value <= min(neighbors) if value > 0.0 else value >= max(neighbors)
                    local_scale = max(abs(sample_value) for sample_value in neighborhood)
                    if same_sign and local_minimum and local_scale > 0.0 and abs(value) <= 0.9 * local_scale:
                        if stationary_candidates >= _MAX_IMPLICIT_STATIONARY_CANDIDATES:
                            stationary_search_budget_hit = True
                        else:
                            stationary_candidates += 1
                            seed = (x_min + dx * i, y_min + dy * j)
                            stationary = _refine_implicit_stationary_zero(
                                prepared, seed, (dx, dy), ((x_min, x_max), (y_min, y_max)),
                                local_scale, sample)
                            if stationary is not None and all(math.hypot(stationary[0][0] - point[0],
                                                                         stationary[0][1] - point[1]) >
                                                              min(dx, dy) * 1.0e-5
                                                              for point in touch_points):
                                touch_points.append(stationary[0])
                                touch_residuals.append(stationary[1])
            if checked_samples % 512 == 0:
                yield {"phase": "implicit-stationary-search", "samples": evaluations,
                       "cells": checked_samples}

    segments = []
    isolated_points = {}
    max_root_residual = 0.0
    unresolved_cells = 0
    processed_cells = 0
    for i in range(u_count):
        x0 = x_min + (x_max - x_min) * i / u_count
        x1 = x_min + (x_max - x_min) * (i + 1) / u_count
        for j in range(v_count):
            processed_cells += 1
            y0 = y_min + (y_max - y_min) * j / v_count
            y1 = y_min + (y_max - y_min) * (j + 1) / v_count
            corners = (grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1])
            if any(value is None for value in corners):
                if processed_cells % _SURFACE_STEPS_PER_TICK == 0:
                    yield {"phase": "implicit-contour", "samples": evaluations,
                           "cells": processed_cells}
                continue
            points = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
            edge_corners = ((0, 1), (1, 2), (2, 3), (3, 0))
            crossings = {}
            for edge, (first, second) in enumerate(edge_corners):
                value_a, value_b = corners[first], corners[second]
                if value_a == 0.0:
                    crossings[edge] = points[first]
                elif value_b == 0.0:
                    crossings[edge] = points[second]
                elif (value_a < 0.0) != (value_b < 0.0):
                    low, high = points[first], points[second]
                    low_value, high_value = value_a, value_b
                    for _iteration in range(10):
                        middle = tuple((low[axis] + high[axis]) * 0.5 for axis in range(2))
                        result = sample(*middle)
                        if result is None:
                            unresolved_cells += 1
                            break
                        middle_value = result["residual"]
                        if abs(middle_value) <= 1.0e-12:
                            low = high = middle
                            low_value = high_value = middle_value
                            break
                        if (low_value < 0.0) != (middle_value < 0.0):
                            high, high_value = middle, middle_value
                        else:
                            low, low_value = middle, middle_value
                    point = tuple((low[axis] + high[axis]) * 0.5 for axis in range(2))
                    crossings[edge] = point
                    max_root_residual = max(max_root_residual, abs((low_value + high_value) * 0.5))
            unique_crossings = {}
            for edge, point in crossings.items():
                unique_crossings.setdefault(tuple(round(value, 14) for value in point), (edge, point))
            crossings = {edge: point for edge, point in unique_crossings.values()}
            if len(crossings) == 2:
                first, second = crossings.keys()
                segments.append((crossings[first], crossings[second]))
            elif len(crossings) == 4:
                center_x, center_y = (x0 + x1) * 0.5, (y0 + y1) * 0.5
                center_result = sample(center_x, center_y)
                center_value = center_result["residual"] if center_result else None
                scale = max(1.0, *(abs(value) for value in corners))
                if center_value is not None and abs(center_value) <= 1.0e-12 * scale:
                    center = (center_x, center_y)
                    segments.extend((crossings[edge], center) for edge in crossings)
                elif (corners[0] * corners[2] - corners[1] * corners[3]) >= 0.0:
                    edge_pairs = ((0, 1), (2, 3))
                else:
                    edge_pairs = ((3, 0), (1, 2))
                if center_value is None or abs(center_value) > 1.0e-12 * scale:
                    for edge_a, edge_b in edge_pairs:
                        segments.append((crossings[edge_a], crossings[edge_b]))
            if processed_cells % _SURFACE_STEPS_PER_TICK == 0:
                yield {"phase": "implicit-contour", "samples": evaluations,
                       "cells": processed_cells}

    if not segments and not touch_points:
        raise MathPlotError("当前窗口和分辨率没有检测到等值线")
    quantization = max(min(dx, dy) * 1e-8, 1e-12)

    def point_key(point):
        return (round(point[0] / quantization), round(point[1] / quantization))

    adjacency = {}
    normalized_segments = []
    seen_segments = set()
    for point_a, point_b in segments:
        key_a, key_b = point_key(point_a), point_key(point_b)
        if key_a == key_b:
            continue
        edge_key = tuple(sorted((key_a, key_b)))
        if edge_key in seen_segments:
            continue
        seen_segments.add(edge_key)
        index = len(normalized_segments)
        normalized_segments.append((point_a, point_b, key_a, key_b))
        adjacency.setdefault(key_a, []).append(index)
        adjacency.setdefault(key_b, []).append(index)

    max_chord_error = 0.0
    for point_a, point_b, _key_a, _key_b in normalized_segments:
        midpoint = ((point_a[0] + point_b[0]) * 0.5, (point_a[1] + point_b[1]) * 0.5)
        result = sample(*midpoint, derivatives=True)
        if result is None:
            unresolved_cells += 1
            continue
        gradient = result.get("field_gradient")
        if gradient:
            gradient_length = math.hypot(gradient["x"], gradient["y"])
            if gradient_length > 1.0e-15:
                max_chord_error = max(max_chord_error,
                                      abs(result["residual"]) / gradient_length * prepared["length_scale"])

    unused = set(range(len(normalized_segments)))
    polylines = []

    def trace(start_key, first_edge):
        line = []
        current_key = start_key
        edge = first_edge
        while edge in unused:
            unused.remove(edge)
            point_a, point_b, key_a, key_b = normalized_segments[edge]
            if not line:
                line.append(point_a if key_a == current_key else point_b)
            if key_a == current_key:
                line.append(point_b)
                current_key = key_b
            else:
                line.append(point_a)
                current_key = key_a
            next_edges = [item for item in adjacency[current_key] if item in unused]
            if not next_edges:
                break
            edge = next_edges[0]
            if current_key == start_key:
                break
        if len(line) >= 2:
            polylines.append([(None, _scaled_point((point[0], point[1], 0.0), prepared["length_scale"]))
                              for point in line])

    for key, edges in adjacency.items():
        if len(edges) != 2:
            for edge in edges:
                if edge in unused:
                    trace(key, edge)
    while unused:
        edge = next(iter(unused))
        trace(normalized_segments[edge][2], edge)
    marker_radius = min(dx, dy) * 0.04
    for x, y in touch_points:
        for point_a, point_b in (((x - marker_radius, y), (x + marker_radius, y)),
                                 ((x, y - marker_radius), (x, y + marker_radius))):
            polylines.append([(None, _scaled_point((point[0], point[1], 0.0), prepared["length_scale"]))
                              for point in (point_a, point_b)])
    return {
        "kind": "CURVE",
        "lines": polylines,
        "valid_samples": valid_samples,
        "invalid_samples": (u_count + 1) * (v_count + 1) - valid_samples,
        "evaluations": evaluations,
        "max_chord_error": max_chord_error,
        "max_root_residual": max_root_residual,
        "max_touch_residual": max((abs(value) for value in touch_residuals), default=0.0),
        "unresolved_intervals": unresolved_cells,
        "budget_hit": evaluations >= _MAX_SURFACE_SAMPLES or stationary_search_budget_hit,
        "error_estimate_kind": "SAMPLED_FIELD_DISTANCE",
        "isolated_touch_points": len(touch_points),
        "branch_count": len(polylines) - 2 * len(touch_points),
        "sampling_refinement": refinement,
        "stationary_search_candidates": stationary_candidates,
        "stationary_search_budget_hit": stationary_search_budget_hit,
        "face_count": 0,
    }


def _implicit_curve_geometry(definition, prepared):
    return _drain_geometry_steps(_implicit_curve_geometry_steps(definition, prepared))


def _implicit_surface_geometry_steps(definition, prepared, *, zero_tolerance=0.0):
    """Extract a bounded level set with a conforming six-tetrahedra cube split."""
    counts = (prepared["resolution_u"], prepared["resolution_v"], prepared["resolution_w"])
    bounds = ((prepared["u_min"], prepared["u_max"]),
              (prepared["v_min"], prepared["v_max"]),
              (prepared["w_min"], prepared["w_max"]))
    axes = [tuple(low + (high - low) * i / count for i in range(count + 1))
            for (low, high), count in zip(bounds, counts)]
    nu, nv, nw = counts
    grid = {}
    valid_samples = 0
    evaluations = 0

    def grid_index(i, j, k):
        return (i * (nv + 1) + j) * (nw + 1) + k

    for i, x in enumerate(axes[0]):
        for j, y in enumerate(axes[1]):
            for k, z in enumerate(axes[2]):
                result = _evaluate_point_prepared(prepared, {"x": x, "y": y, "z": z})
                grid[grid_index(i, j, k)] = (x, y, z, result["residual"] if result["valid"] else None)
                evaluations += 1
                valid_samples += int(result["valid"])
            if j % 8 == 0:
                yield {"phase": "implicit-volume", "samples": evaluations, "cells": i * nv * nw}
    grid_evaluations = evaluations
    stationary_evaluations = 0
    # Shared lattice zeros need one sign decision. Round-off at trigonometric zeros can
    # otherwise create sliver triangles and cracks along an edge of the tetrahedral split.
    # Callers must supply an absolute residual tolerance for a known field scale.
    # Keep the default exact comparison for arbitrary, possibly ill-scaled formulas.
    if not math.isfinite(zero_tolerance) or zero_tolerance < 0.0:
        raise MathPlotError("Lattice zero tolerance must be finite and non-negative")
    if zero_tolerance:
        for index, item in grid.items():
            if item[3] is not None and abs(item[3]) <= zero_tolerance:
                grid[index] = (*item[:3], 0.0)

    def sample(x, y, z, derivatives=False):
        nonlocal stationary_evaluations
        if stationary_evaluations >= _MAX_IMPLICIT_STATIONARY_EVALUATIONS:
            return None
        stationary_evaluations += 1
        try:
            result = _evaluate_point_prepared(
                prepared, {"x": x, "y": y, "z": z}, with_derivatives=derivatives)
        except (MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
            return None
        return result if result["valid"] else None

    corners = ((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0),
               (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))
    tetrahedra = ((0, 1, 2, 6), (0, 2, 3, 6), (0, 3, 7, 6),
                  (0, 7, 4, 6), (0, 4, 5, 6), (0, 5, 1, 6))
    tetra_edges = ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))
    edge_vertices = {}
    vertices, field_values, faces = [], [], []
    budget_hit = False

    def edge_vertex(first, second):
        nonlocal budget_hit
        a, b = grid[first], grid[second]
        if a[3] == 0.0:
            key = ("node", first)
        elif b[3] == 0.0:
            key = ("node", second)
        else:
            key = tuple(sorted((first, second)))
        if key in edge_vertices:
            return edge_vertices[key]
        if len(vertices) >= _MAX_IMPLICIT_SURFACE_VERTICES:
            budget_hit = True
            return -1
        factor = 0.5 if a[3] == b[3] else min(1.0, max(0.0, a[3] / (a[3] - b[3])))
        raw_point = tuple(a[axis] + factor * (b[axis] - a[axis]) for axis in range(3))
        variables = dict(zip(("x", "y", "z"), raw_point))
        residual = _eval_component(prepared["compiled"]["F"], prepared["parameters"], variables) - prepared["level"]
        edge_vertices[key] = len(vertices)
        vertices.append(_scaled_point(raw_point, prepared["length_scale"]))
        field_values.append(residual)
        return edge_vertices[key]

    processed_cells = 0
    for i in range(nu):
        for j in range(nv):
            for k in range(nw):
                lattice = [grid_index(i + dx, j + dy, k + dz) for dx, dy, dz in corners]
                if any(grid[item][3] is None for item in lattice):
                    continue
                for tetra in tetrahedra:
                    ids = [lattice[item] for item in tetra]
                    inside = [grid[item][3] < 0.0 for item in ids]
                    if all(inside) or not any(inside):
                        continue
                    crossings = {}
                    for a, b in tetra_edges:
                        if inside[a] != inside[b]:
                            crossings[(min(a, b), max(a, b))] = edge_vertex(ids[a], ids[b])
                    if any(vertex < 0 for vertex in crossings.values()):
                        break
                    if len(crossings) == 3:
                        faces.append(tuple(crossings.values()))
                    elif len(crossings) == 4:
                        inside_pair = [slot for slot, state in enumerate(inside) if state]
                        outside_pair = [slot for slot, state in enumerate(inside) if not state]
                        ia, ib = inside_pair
                        oa, ob = outside_pair
                        p0 = crossings[tuple(sorted((ia, oa)))]
                        p1 = crossings[tuple(sorted((ia, ob)))]
                        p2 = crossings[tuple(sorted((ib, oa)))]
                        p3 = crossings[tuple(sorted((ib, ob)))]
                        faces.extend(((p0, p1, p3), (p0, p3, p2)))
                    if len(faces) >= _MAX_IMPLICIT_SURFACE_FACES:
                        budget_hit = True
                        break
                processed_cells += 1
                if processed_cells % 512 == 0:
                    yield {"phase": "implicit-mesh", "samples": evaluations, "cells": processed_cells}
                if budget_hit:
                    break
            if budget_hit:
                break
        yield {"phase": "implicit-mesh", "samples": evaluations, "cells": processed_cells}
        if budget_hit:
            break

    steps = tuple((high - low) / count for (low, high), count in zip(bounds, counts))
    field_scale = max((abs(value[3]) for value in grid.values() if value[3] is not None), default=1.0)
    touch_points = []
    touch_residuals = []
    for x, y, z, value in grid.values():
        if value != 0.0:
            continue
        result = sample(x, y, z, derivatives=True)
        gradient = result.get("field_gradient") if result else None
        if gradient and _vector_length(tuple(gradient[axis] for axis in ("x", "y", "z"))) <= \
                max(1.0e-12, field_scale / min(steps) * 1.0e-10):
            touch_points.append(tuple(value * prepared["length_scale"] for value in (x, y, z)))

    stationary_candidates = 0
    checked_samples = 0
    stationary_budget_hit = False
    for i in range(1, nu):
        if stationary_budget_hit:
            break
        for j in range(1, nv):
            if stationary_budget_hit:
                break
            for k in range(1, nw):
                checked_samples += 1
                grid_value = grid[grid_index(i, j, k)][3]
                if grid_value is not None and grid_value != 0.0:
                    neighborhood = [grid[grid_index(i + di, j + dj, k + dk)][3]
                                    for di in (-1, 0, 1)
                                    for dj in (-1, 0, 1)
                                    for dk in (-1, 0, 1)]
                    if all(value is not None for value in neighborhood):
                        neighbors = [grid[grid_index(i + di, j + dj, k + dk)][3]
                                     for di, dj, dk in ((di, dj, dk)
                                                        for di in (-1, 0, 1)
                                                        for dj in (-1, 0, 1)
                                                        for dk in (-1, 0, 1)
                                                        if (di, dj, dk) != (0, 0, 0))]
                        same_sign = (grid_value > 0.0 and all(value >= 0.0 for value in neighbors) or
                                     grid_value < 0.0 and all(value <= 0.0 for value in neighbors))
                        local_extremum = (grid_value <= min(neighbors) if grid_value > 0.0 else
                                          grid_value >= max(neighbors))
                        local_scale = max(abs(value) for value in neighborhood)
                        if same_sign and local_extremum and local_scale > 0.0 and \
                                abs(grid_value) <= 0.9 * local_scale:
                            if stationary_candidates >= _MAX_IMPLICIT_STATIONARY_CANDIDATES:
                                stationary_budget_hit = True
                            else:
                                stationary_candidates += 1
                                seed = (axes[0][i], axes[1][j], axes[2][k])
                                stationary = _refine_implicit_stationary_zero(
                                    prepared, seed, steps, bounds, local_scale, sample)
                                if stationary is not None:
                                    raw_point, residual = stationary
                                    scaled = tuple(value * prepared["length_scale"] for value in raw_point)
                                    if all(_point_distance(scaled, previous) > min(steps) *
                                           prepared["length_scale"] * 1.0e-5
                                           for previous in touch_points):
                                        touch_points.append(scaled)
                                        touch_residuals.append(residual)
                if stationary_evaluations >= _MAX_IMPLICIT_STATIONARY_EVALUATIONS:
                    stationary_budget_hit = True
                if checked_samples % 4096 == 0:
                    yield {"phase": "implicit-singularity-search",
                           "samples": grid_evaluations + stationary_evaluations,
                           "cells": checked_samples}
                if stationary_budget_hit:
                    break
    budget_hit |= stationary_budget_hit
    if not faces and not touch_points:
        raise MathPlotError("当前包围盒和分辨率没有检测到三维等值面")

    marker_radius = min(steps) * prepared["length_scale"] * 0.05
    for center in touch_points:
        offset = len(vertices)
        marker_vertices = [tuple(center[axis] + (marker_radius * sign if axis == direction else 0.0)
                                 for axis in range(3))
                           for direction, sign in ((0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1))]
        vertices.extend(marker_vertices)
        for point in marker_vertices:
            raw_point = tuple(value / prepared["length_scale"] for value in point)
            variables = dict(zip(("x", "y", "z"), raw_point))
            field_values.append(
                _eval_component(prepared["compiled"]["F"], prepared["parameters"], variables) -
                prepared["level"])
        faces.extend(tuple(offset + item for item in face)
                     for face in ((0, 2, 4), (2, 1, 4), (1, 3, 4), (3, 0, 4),
                                  (2, 0, 5), (1, 2, 5), (3, 1, 5), (0, 3, 5)))

    gradients = []
    gradient_lengths = []
    for point in vertices:
        coordinates = {axis: point[index] / prepared["length_scale"]
                       for index, axis in enumerate(("x", "y", "z"))}
        result = _evaluate_point_prepared(prepared, coordinates, with_derivatives=True)
        gradient = result.get("field_gradient")
        gradients.append(gradient)
        gradient_lengths.append(_vector_length(tuple(gradient[axis] for axis in ("x", "y", "z")))
                                if gradient else 0.0)
    singular_threshold = max(1.0e-12, max(gradient_lengths, default=0.0) * 1.0e-6)
    singular_samples = sum(value <= singular_threshold for value in gradient_lengths)

    oriented_faces = []
    degenerate_faces = 0
    for face in faces:
        a, b, c = (vertices[item] for item in face)
        cross = _vector_cross(tuple(b[axis] - a[axis] for axis in range(3)),
                              tuple(c[axis] - a[axis] for axis in range(3)))
        if _vector_length(cross) <= 1.0e-24:
            degenerate_faces += 1
            continue
        normals = [gradients[item] for item in face]
        if all(normal for normal in normals):
            target = tuple(sum(normal[axis] for normal in normals) for axis in ("x", "y", "z"))
            if _vector_dot(cross, target) < 0.0:
                face = (face[0], face[2], face[1])
        oriented_faces.append(face)

    vertex_normals = []
    for gradient, gradient_length in zip(gradients, gradient_lengths):
        if gradient is None or gradient_length <= singular_threshold:
            vertex_normals.append((0.0, 0.0, 0.0))
        else:
            vertex_normals.append(tuple(gradient[axis] / gradient_length
                                        for axis in ("x", "y", "z")))

    parent = list(range(len(vertices)))

    def find(item):
        while parent[item] != item:
            parent[item] = parent[parent[item]]
            item = parent[item]
        return item

    edge_counts = {}
    for face in oriented_faces:
        for item in face[1:]:
            parent[find(item)] = find(face[0])
        for a, b in ((face[0], face[1]), (face[1], face[2]), (face[2], face[0])):
            edge = tuple(sorted((a, b)))
            edge_counts[edge] = edge_counts.get(edge, 0) + 1
    components = len({find(face[0]) for face in oriented_faces})
    boundary_edges = sum(count == 1 for count in edge_counts.values())
    max_residual = max((abs(value) for value in field_values), default=0.0)
    total_evaluations = grid_evaluations + stationary_evaluations + len(vertices)
    yield {"phase": "implicit-diagnostics", "samples": total_evaluations,
           "cells": processed_cells}
    return {
        "kind": "MESH", "vertices": vertices, "faces": oriented_faces,
        "field_values": field_values, "vertex_normals": vertex_normals,
        "valid_samples": valid_samples, "invalid_samples": grid_evaluations - valid_samples,
        "evaluations": total_evaluations, "invalid_cells": 0,
        "degenerate_cells": degenerate_faces, "face_count": len(oriented_faces),
        "max_triangle_error": max_residual, "error_estimate_kind": "LINEAR_FIELD_RESIDUAL",
        "unresolved_cells": nu * nv * nw - processed_cells,
        "budget_hit": budget_hit, "max_depth_reached": 0,
        "tolerance_satisfied": not budget_hit, "periodic_u": False, "periodic_v": False,
        "periodic_u_welded_vertices": 0, "periodic_v_welded_vertices": 0,
        "winding_flips": 0, "leaf_cells": processed_cells,
        "connected_components": components, "singular_samples": singular_samples + len(touch_points),
        "boundary_edges": boundary_edges, "max_field_residual": max_residual,
        "singularity_search_candidates": stationary_candidates,
        "singularity_search_budget_hit": stationary_budget_hit,
        "max_singular_point_residual": max((abs(value) for value in touch_residuals), default=0.0),
    }


def build_geometry(definition):
    """Validate a persisted definition and produce bounded geometry data in memory."""
    definition = migrate_definition(definition)
    prepared = _compile_definition(definition)
    if prepared["mode"] in {"Y_FUNCTION", "PARAMETRIC_CURVE"}:
        return _curve_geometry(definition, prepared)
    if prepared["mode"] == "IMPLICIT_CURVE":
        return _implicit_curve_geometry(definition, prepared)
    if prepared["mode"] == "IMPLICIT_SURFACE":
        return _drain_geometry_steps(_implicit_surface_geometry_steps(definition, prepared))
    return _grid_surface_geometry(definition, prepared)


def build_geometry_steps(definition):
    """Incremental main-thread sampling iterator; StopIteration.value is geometry data."""
    definition = migrate_definition(definition)
    prepared = _compile_definition(definition)
    if prepared["mode"] in {"Y_FUNCTION", "PARAMETRIC_CURVE"}:
        return (yield from _curve_geometry_steps(definition, prepared))
    if prepared["mode"] == "IMPLICIT_CURVE":
        return (yield from _implicit_curve_geometry_steps(definition, prepared))
    if prepared["mode"] == "IMPLICIT_SURFACE":
        return (yield from _implicit_surface_geometry_steps(definition, prepared))
    return (yield from _surface_geometry_steps(prepared))


def _preview_sampling_definition(definition):
    """Return temporary coarse sampling settings without changing the saved target."""
    preview = dict(definition)
    preview["_preview_sampling"] = True
    preview["resolution_u"] = max(4, int(definition.get("resolution_u", 64)) // 4)
    if definition.get("mode") in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE", "IMPLICIT_CURVE",
                                   "IMPLICIT_SURFACE"}:
        preview["resolution_v"] = max(4, int(definition.get("resolution_v", 64)) // 4)
    if definition.get("mode") == "IMPLICIT_SURFACE":
        preview["resolution_w"] = max(4, int(definition.get("resolution_w", 24)) // 4)
    if definition.get("mode") in {"Y_FUNCTION", "PARAMETRIC_CURVE"}:
        preview["tolerance"] = min(1.0e6, float(definition.get("tolerance", 0.01)) * 4.0)
        preview["max_depth"] = max(1, int(definition.get("max_depth", 8)) - 2)
    else:
        preview["surface_tolerance"] = min(
            1.0e6, float(definition.get("surface_tolerance", definition.get("tolerance", 0.01))) * 4.0)
        preview["max_depth"] = max(1, int(definition.get("max_depth", 8)) - 2)
    return preview


def _properties_to_definition(operator):
    mode = operator.mode
    if mode == "Y_FUNCTION":
        expressions = {"y": operator.expression_y}
    elif mode == "PARAMETRIC_CURVE":
        expressions = {axis: getattr(operator, f"expression_{axis}") for axis in ("x", "y", "z")}
    elif mode == "FUNCTION_SURFACE":
        expressions = {"z": operator.expression_z}
    elif mode == "PARAMETRIC_SURFACE":
        expressions = {axis: getattr(operator, f"expression_{axis}") for axis in ("x", "y", "z")}
    else:
        expressions = {"F": operator.expression_f}
    try:
        previous_overrides = json.loads(operator.parameter_overrides or "{}")
    except (ValueError, TypeError) as exc:
        raise MathPlotError(f"参数滑块状态无效：{exc}") from exc
    if not isinstance(previous_overrides, dict):
        raise MathPlotError("参数滑块状态必须是 JSON 对象")
    definitions, _compiled, dependencies = _parameter_expression_data(operator.parameter_definitions)
    independent_names = {name for name in definitions if not dependencies[name]}
    parameter_overrides = {name: value for name, value in previous_overrides.items()
                           if name in independent_names}
    return {
        "schema_version": SCHEMA_VERSION,
        "object_id": operator.object_id or str(uuid.uuid4()),
        "dependencies": [],
        "mode": mode,
        "expressions": expressions,
        "parameters": operator.parameter_definitions,
        "parameter_overrides": parameter_overrides,
        "u_min": operator.u_min,
        "u_max": operator.u_max,
        "v_min": operator.v_min,
        "v_max": operator.v_max,
        "w_min": operator.w_min,
        "w_max": operator.w_max,
        "resolution_u": operator.resolution_u,
        "resolution_v": operator.resolution_v,
        "resolution_w": operator.resolution_w,
        "length_scale": operator.length_scale,
        "tolerance": operator.chord_tolerance,
        "surface_tolerance": operator.surface_tolerance,
        "max_segment_length": operator.max_segment_length,
        "max_depth": operator.max_depth,
        "excluded_intervals": _parse_excluded_intervals(operator.excluded_intervals),
        "auto_close": operator.auto_close,
        "closure_tolerance": operator.closure_tolerance,
        "level": operator.level,
    }


def _parse_excluded_intervals(source):
    intervals = []
    for index, item in enumerate(str(source).split(";")):
        item = item.strip()
        if not item:
            continue
        lower, separator, upper = item.partition(":")
        if not separator:
            raise MathPlotError(
                f"Excluded interval {index + 1} must use min:max syntax",
                field="Excluded intervals")
        try:
            intervals.append([float(lower.strip()), float(upper.strip())])
        except (TypeError, ValueError, OverflowError) as exc:
            raise MathPlotError(
                f"Excluded interval {index + 1} must contain finite numbers",
                field="Excluded intervals") from exc
    return intervals


def _format_excluded_intervals(intervals):
    return "; ".join(f"{float(lower):g}:{float(upper):g}" for lower, upper in intervals)


def _geometry_status(geometry, mode, tolerance):
    if geometry["kind"] == "MESH":
        if mode == "IMPLICIT_SURFACE":
            return (f"{mode}: {geometry['face_count']:,} triangles, "
                    f"{geometry['connected_components']} components, "
                    f"{geometry['singular_samples']} singular samples, "
                    f"{geometry['boundary_edges']} boundary edges; "
                    f"sampled field residual {geometry['max_field_residual']:g}")
        return (f"{mode}: {geometry['valid_samples']:,} valid samples, "
                f"{geometry['invalid_samples']:,} undefined, {geometry['face_count']:,} triangles; "
                f"{geometry['invalid_cells']:,} invalid and {geometry['degenerate_cells']:,} degenerate triangles; "
                f"sampled triangle error {geometry.get('max_triangle_error', 0.0):g} / {tolerance:g}; "
                f"{geometry.get('unresolved_cells', 0):,} unresolved cells, "
                f"{geometry.get('evaluations', 0):,} evaluations")
    if mode == "IMPLICIT_CURVE":
        message = (f"{mode}: {geometry['valid_samples']:,} valid field samples, "
                   f"{geometry['branch_count']} branches, {geometry['isolated_touch_points']} isolated touches; "
                   f"sampled distance error {geometry['max_chord_error']:g}, "
                   f"root residual {geometry['max_root_residual']:g}, "
                   f"touch residual {geometry.get('max_touch_residual', 0.0):g}")
        if geometry.get("budget_hit"):
            message += "; contour/stationary search budget reached"
        return message
    message = (f"{mode}: {geometry['valid_samples']:,} valid, {geometry['invalid_samples']:,} undefined samples; "
               f"sampled adaptive chord-error estimate {geometry['max_chord_error']:g} / {tolerance:g}")
    if geometry["unresolved_intervals"]:
        message += f"; {geometry['unresolved_intervals']} intervals reached subdivision limit"
    if geometry["budget_hit"]:
        message += "; evaluation budget reached"
    if geometry.get("excluded_intervals"):
        message += f"; {len(geometry['excluded_intervals'])} parameter intervals excluded"
    closed_count = sum(geometry.get("closed_lines", ()))
    if closed_count:
        smooth_count = sum(angle is not None and angle <= 10.0
                           for angle in geometry.get("seam_tangent_angles", ()))
        message += f"; {closed_count} closed branches, {smooth_count} smooth seams"
    return message


def _make_geometry_data(name, definition, geometry):
    if geometry["kind"] == "CURVE":
        data = bpy.data.curves.new(name=name, type='CURVE')
        data.dimensions = '3D'
        closed_lines = geometry.get("closed_lines", ())
        for line_index, line in enumerate(geometry["lines"]):
            samples = list(line)
            if len(samples) < 2:
                continue
            first, last = samples[0][1], samples[-1][1]
            scale = max(1.0, _point_distance(first, (0.0, 0.0, 0.0)),
                        _point_distance(last, (0.0, 0.0, 0.0)))
            cyclic = (closed_lines[line_index] if line_index < len(closed_lines) else
                      len(samples) > 2 and _point_distance(first, last) <= max(1e-8, scale * 1e-7))
            if cyclic:
                samples.pop()
            if len(samples) < 2:
                continue
            spline = data.splines.new(type='POLY')
            spline.points.add(len(samples) - 1)
            spline.points.foreach_set("co", [component for _, point in samples for component in (*point, 1.0)])
            spline.use_cyclic_u = cyclic
        return data

    data = bpy.data.meshes.new(name=name)
    data.from_pydata(geometry["vertices"], [], geometry["faces"])
    data.update()
    if data.polygons:
        data.polygons.foreach_set("use_smooth", [True] * len(data.polygons))
    vertex_normals = geometry.get("vertex_normals")
    if vertex_normals is not None and len(vertex_normals) == len(data.vertices):
        normal_attribute = data.attributes.new(name="math_field_normal", type='FLOAT_VECTOR', domain='POINT')
        normal_attribute.data.foreach_set("vector", [component for normal in vertex_normals for component in normal])
        loop_normals = []
        for polygon in data.polygons:
            for vertex_index in polygon.vertices:
                normal = vertex_normals[vertex_index]
                if _vector_length(normal) <= 1.0e-12:
                    normal = polygon.normal[:]
                loop_normals.append(normal)
        if loop_normals:
            data.normals_split_custom_set(loop_normals)
    if geometry.get("parameters") is not None:
        for attribute_name, component in (("math_u", 0), ("math_v", 1)):
            attribute = data.attributes.new(name=attribute_name, type='FLOAT', domain='POINT')
            attribute.data.foreach_set("value", [value[component] for value in geometry["parameters"]])
    if geometry.get("field_values") is not None:
        attribute = data.attributes.new(name="math_field_residual", type='FLOAT', domain='POINT')
        attribute.data.foreach_set("value", geometry["field_values"])
    return data


def _surface_parameter_jacobian(prepared, u, v, cache):
    key = (round(u, 14), round(v, 14))
    if key not in cache:
        mode = prepared["mode"]
        query = {"x": u, "y": v} if mode == "FUNCTION_SURFACE" else {"u": u, "v": v}
        result = _evaluate_point_prepared(prepared, query, with_derivatives=True)
        if not result["valid"] or not result.get("jacobian"):
            raise MathPlotError(result.get("diagnostic") or "曲面偏导在此处不可用")
        keys = ("x", "y") if mode == "FUNCTION_SURFACE" else ("u", "v")
        cache[key] = (result["jacobian"][keys[0]], result["jacobian"][keys[1]])
    return cache[key]


def _differentiate_surface_jacobian(prepared, u, v, target_index, axis_index, cache):
    limits = ((prepared["u_min"], prepared["u_max"]),
              (prepared["v_min"], prepared["v_max"]))
    value = (u, v)[axis_index]
    low, high = limits[axis_index]
    base_step = min((high - low) * 1.0e-3, max((high - low) * 1.0e-4, 1.0e-7))

    def estimate(step):
        if value - 2.0 * step >= low and value + 2.0 * step <= high:
            offsets = (-2.0, -1.0, 1.0, 2.0)
            weights = (1.0, -8.0, 8.0, -1.0)
            denominator = 12.0 * step
        elif value + 2.0 * step <= high:
            offsets = (0.0, 1.0, 2.0)
            weights = (-3.0, 4.0, -1.0)
            denominator = 2.0 * step
        elif value - 2.0 * step >= low:
            offsets = (0.0, -1.0, -2.0)
            weights = (3.0, -4.0, 1.0)
            denominator = 2.0 * step
        else:
            raise MathPlotError("定義域太窄，無法估計曲面二階導數")
        accumulated = [0.0, 0.0, 0.0]
        for offset, weight in zip(offsets, weights):
            sample = [u, v]
            sample[axis_index] += offset * step
            partials = _surface_parameter_jacobian(prepared, sample[0], sample[1], cache)
            for component in range(3):
                accumulated[component] += weight * partials[target_index][component]
        return tuple(value / denominator for value in accumulated)

    coarse = estimate(base_step)
    fine = estimate(base_step * 0.5)
    error = max(abs(a - b) for a, b in zip(coarse, fine))
    return fine, error


def evaluate_surface_differential_geometry(definition, coordinates, *, direction=None, second_order=False,
                                          _prepared=None):
    """Formula-surface differential geometry; second derivatives carry a finite-difference estimate."""
    prepared = _prepared if _prepared is not None else _compile_definition(migrate_definition(definition))
    if prepared["mode"] not in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
        raise MathPlotError("微分几何需要函数曲面或参数曲面公式")
    if prepared["mode"] == "FUNCTION_SURFACE":
        u = float(coordinates.get("x", coordinates.get("u")))
        v = float(coordinates.get("y", coordinates.get("v")))
        query = {"x": u, "y": v}
    else:
        u = float(coordinates.get("u"))
        v = float(coordinates.get("v"))
        query = {"u": u, "v": v}
    result = _evaluate_point_prepared(prepared, query, with_derivatives=True)
    if not result["valid"]:
        raise MathPlotError(result.get("diagnostic") or "曲面点无效")
    jacobian = result.get("jacobian") or {}
    du = jacobian.get("x" if prepared["mode"] == "FUNCTION_SURFACE" else "u")
    dv = jacobian.get("y" if prepared["mode"] == "FUNCTION_SURFACE" else "v")
    if du is None or dv is None:
        raise MathPlotError(result.get("derivative_diagnostic") or "该点的一阶导数不可用")
    normal_raw = _vector_cross(du, dv)
    area_element = _vector_length(normal_raw)
    if not math.isfinite(area_element) or area_element <= 1.0e-30:
        raise MathPlotError("曲面参数化在此点秩亏，法向未定义")
    normal = tuple(value / area_element for value in normal_raw)
    metric = {
        "E": _vector_dot(du, du),
        "F": _vector_dot(du, dv),
        "G": _vector_dot(dv, dv),
    }
    output = {
        "point": result["point"],
        "u": u,
        "v": v,
        "du": du,
        "dv": dv,
        "normal": normal,
        "area_element": area_element,
        "first_fundamental_form": metric,
        "derivative_smooth": result["derivative_smooth"],
        "derivative_diagnostic": result["derivative_diagnostic"],
        "derivative_source": "analytic_forward_mode",
    }
    if not second_order and direction is None:
        return output

    cache = {(round(u, 14), round(v, 14)): (du, dv)}
    suu, error_uu = _differentiate_surface_jacobian(prepared, u, v, 0, 0, cache)
    suv_u, error_uv_u = _differentiate_surface_jacobian(prepared, u, v, 0, 1, cache)
    suv_v, error_uv_v = _differentiate_surface_jacobian(prepared, u, v, 1, 0, cache)
    svv, error_vv = _differentiate_surface_jacobian(prepared, u, v, 1, 1, cache)
    suv = tuple((a + b) * 0.5 for a, b in zip(suv_u, suv_v))
    error = max(error_uu, error_uv_u, error_uv_v, error_vv,
                *(abs(a - b) * 0.5 for a, b in zip(suv_u, suv_v)))
    second_form = {
        "e": _vector_dot(normal, suu),
        "f": _vector_dot(normal, suv),
        "g": _vector_dot(normal, svv),
    }
    metric = output["first_fundamental_form"]
    determinant = metric["E"] * metric["G"] - metric["F"] ** 2
    if determinant <= 1.0e-24:
        raise MathPlotError("曲面第一基本形式退化，曲率未定义")
    gaussian = (second_form["e"] * second_form["g"] - second_form["f"] ** 2) / determinant
    mean = (metric["G"] * second_form["e"] - 2.0 * metric["F"] * second_form["f"] +
            metric["E"] * second_form["g"]) / (2.0 * determinant)
    discriminant = mean * mean - gaussian
    if discriminant < -1.0e-8 * max(1.0, mean * mean, abs(gaussian)):
        raise MathPlotError("数值误差导致主曲率判别式为负")
    root = math.sqrt(max(0.0, discriminant))
    principal_curvatures = (mean + root, mean - root)

    def principal_direction(curvature):
        a = second_form["e"] - curvature * metric["E"]
        b = second_form["f"] - curvature * metric["F"]
        d = second_form["g"] - curvature * metric["G"]
        if abs(a) + abs(b) >= abs(b) + abs(d):
            coefficients = (-b, a)
        else:
            coefficients = (-d, b)
        tangent = tuple(coefficients[0] * du[index] + coefficients[1] * dv[index]
                        for index in range(3))
        length = _vector_length(tangent)
        if length <= 1.0e-12:
            return None
        return tuple(value / length for value in tangent)

    output.update({
        "second_fundamental_form": second_form,
        "gaussian_curvature": gaussian,
        "mean_curvature": mean,
        "principal_curvatures": principal_curvatures,
        "principal_directions": tuple(principal_direction(value) for value in principal_curvatures),
        "second_derivatives": {"uu": suu, "uv": suv, "vv": svv},
        "second_derivative_source": "finite_difference_of_analytic_jacobian",
        "second_derivative_error_estimate": error,
        "curvature_error_estimate": error / max(area_element, 1.0e-30),
    })
    if direction is not None:
        vector = tuple(float(value) for value in direction)
        if len(vector) != 3 or not all(math.isfinite(value) for value in vector):
            raise MathPlotError("法曲率方向必须是三个有限坐标")
        projection = tuple(value - _vector_dot(tuple(vector), normal) * normal[index]
                           for index, value in enumerate(vector))
        pdu, pdv = _vector_dot(projection, du), _vector_dot(projection, dv)
        alpha = (metric["G"] * pdu - metric["F"] * pdv) / determinant
        beta = (metric["E"] * pdv - metric["F"] * pdu) / determinant
        tangent = tuple(alpha * du[index] + beta * dv[index] for index in range(3))
        tangent_length = _vector_length(tangent)
        if tangent_length <= 1.0e-12:
            raise MathPlotError("法曲率方向在切平面上的投影为零")
        alpha /= tangent_length
        beta /= tangent_length
        normal_curvature = (second_form["e"] * alpha * alpha + 2.0 * second_form["f"] * alpha * beta +
                            second_form["g"] * beta * beta) / (
                                metric["E"] * alpha * alpha + 2.0 * metric["F"] * alpha * beta +
                                metric["G"] * beta * beta)
        output["normal_curvature"] = normal_curvature
        output["normal_curvature_direction"] = tuple(value / tangent_length for value in tangent)
    return output


def _unique_object_id(obj, definition):
    candidate = definition.get("object_id") or obj.get("math_plot_id")
    try:
        candidate = str(uuid.UUID(str(candidate))) if candidate else str(uuid.uuid4())
    except (ValueError, AttributeError, TypeError):
        candidate = str(uuid.uuid4())
    if any(other is not obj and other.get("math_plot_id") == candidate for other in bpy.data.objects):
        candidate = str(uuid.uuid4())
    definition["object_id"] = candidate
    obj["math_plot_id"] = candidate
    return candidate


def _set_object_metadata(obj, definition, geometry, quality, sampling_definition):
    _unique_object_id(obj, definition)
    for key in ("math_plot_picked_parameter", "math_plot_picked_parameter_name",
                "math_plot_picked_branch", "math_plot_picked_position",
                "math_plot_pick_distance_px", "math_plot_picked_u", "math_plot_picked_v",
                "math_plot_picked_face", "math_plot_picked_normal",
                "math_plot_picked_source_id"):
        if key in obj:
            del obj[key]
    if "math_plot_error_state" in obj:
        del obj["math_plot_error_state"]
    independent, derived, resolved = parameter_control_values(
        definition.get("parameters", ""), definition.get("parameter_overrides", {}))
    serialized = json.dumps(definition, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
    obj["math_plot_schema"] = SCHEMA_VERSION
    obj["math_plot_definition"] = serialized
    tolerance = (sampling_definition["surface_tolerance"] if geometry["kind"] == "MESH" else
                sampling_definition["tolerance"])
    status = _geometry_status(geometry, definition["mode"], tolerance)
    if quality == "PREVIEW":
        status = f"Coarse preview; final target retained. {status}"
    else:
        status = f"Final sampling. {status}"
    obj["math_plot_status"] = status
    obj["math_plot_quality"] = quality
    obj["math_plot_current_resolution_u"] = int(sampling_definition["resolution_u"])
    obj["math_plot_current_resolution_v"] = int(sampling_definition["resolution_v"])
    if "math_plot_show_coordinate_ticks" not in obj:
        obj["math_plot_show_coordinate_ticks"] = True
    obj["math_plot_valid_samples"] = int(geometry["valid_samples"])
    obj["math_plot_invalid_samples"] = int(geometry["invalid_samples"])
    obj["math_plot_face_count"] = int(geometry["face_count"])
    obj["math_plot_evaluations"] = int(geometry["evaluations"])
    try:
        old_parameter_names = json.loads(obj.get("math_plot_parameter_names", "[]"))
    except (ValueError, TypeError):
        old_parameter_names = []
    current_parameter_names = list(independent)
    for old_name in old_parameter_names:
        if old_name not in independent:
            key = f"math_parameter_{old_name}"
            if key in obj:
                del obj[key]
    for name, value in independent.items():
        key = f"math_parameter_{name}"
        is_new = key not in obj
        obj[key] = float(value)
        if is_new:
            span = max(10.0, abs(value) * 10.0)
            obj.id_properties_ui(key).update(
                default=float(value), min=-1.0e12, max=1.0e12,
                soft_min=max(-1.0e12, value - span), soft_max=min(1.0e12, value + span),
                precision=4)
    obj["math_plot_parameter_names"] = json.dumps(current_parameter_names, separators=(",", ":"))
    obj["math_plot_parameter_values"] = json.dumps(independent, sort_keys=True, separators=(",", ":"))
    obj["math_plot_derived_parameters"] = json.dumps(derived, sort_keys=True, separators=(",", ":"))
    obj["math_plot_resolved_parameters"] = json.dumps(resolved, sort_keys=True, separators=(",", ":"))
    if geometry["kind"] == "MESH":
        obj["math_plot_invalid_cells"] = int(geometry["invalid_cells"])
        obj["math_plot_degenerate_cells"] = int(geometry["degenerate_cells"])
        obj["math_plot_max_triangle_error"] = float(geometry.get("max_triangle_error", 0.0))
        obj["math_plot_error_estimate_kind"] = geometry.get("error_estimate_kind", "SAMPLED")
        obj["math_plot_unresolved_cells"] = int(geometry.get("unresolved_cells", 0))
        obj["math_plot_tolerance_satisfied"] = bool(geometry.get("tolerance_satisfied", False))
        obj["math_plot_sampling_budget_hit"] = bool(geometry.get("budget_hit", False))
        obj["math_plot_max_depth_reached"] = int(geometry.get("max_depth_reached", 0))
        obj["math_plot_periodic_u"] = bool(geometry.get("periodic_u", False))
        obj["math_plot_periodic_v"] = bool(geometry.get("periodic_v", False))
        obj["math_plot_winding_flips"] = int(geometry.get("winding_flips", 0))
        obj["math_plot_leaf_cells"] = int(geometry.get("leaf_cells", 0))
        if definition["mode"] == "IMPLICIT_SURFACE":
            obj["math_plot_connected_components"] = int(geometry["connected_components"])
            obj["math_plot_singular_samples"] = int(geometry["singular_samples"])
            obj["math_plot_boundary_edges"] = int(geometry["boundary_edges"])
            obj["math_plot_max_field_residual"] = float(geometry["max_field_residual"])
            obj["math_plot_singularity_search_candidates"] = int(
                geometry.get("singularity_search_candidates", 0))
            obj["math_plot_singularity_search_budget_hit"] = bool(
                geometry.get("singularity_search_budget_hit", False))
            obj["math_plot_max_singular_point_residual"] = float(
                geometry.get("max_singular_point_residual", 0.0))
        else:
            for key in ("math_plot_connected_components", "math_plot_singular_samples",
                        "math_plot_boundary_edges", "math_plot_max_field_residual",
                        "math_plot_singularity_search_candidates",
                        "math_plot_singularity_search_budget_hit",
                        "math_plot_max_singular_point_residual"):
                if key in obj:
                    del obj[key]
    else:
        for key in ("math_plot_invalid_cells", "math_plot_degenerate_cells"):
            if key in obj:
                del obj[key]
    if geometry["kind"] == "CURVE":
        obj["math_plot_isolated_touch_points"] = int(geometry.get("isolated_touch_points", 0))
        obj["math_plot_branch_count"] = int(geometry.get("branch_count", 0))
        obj["math_plot_max_root_residual"] = float(geometry.get("max_root_residual", 0.0))
        obj["math_plot_max_touch_residual"] = float(geometry.get("max_touch_residual", 0.0))
        obj["math_plot_stationary_search_candidates"] = int(
            geometry.get("stationary_search_candidates", 0))
        obj["math_plot_stationary_search_budget_hit"] = bool(
            geometry.get("stationary_search_budget_hit", False))
        if geometry.get("sample_parameters") is not None:
            parameters = geometry["sample_parameters"]
            obj["math_plot_sample_parameters"] = json.dumps(parameters, separators=(",", ":"), allow_nan=False)
        elif "math_plot_sample_parameters" in obj:
            del obj["math_plot_sample_parameters"]
        if geometry.get("max_chord_error") is not None:
            obj["math_plot_max_chord_error"] = float(geometry["max_chord_error"])
        elif "math_plot_max_chord_error" in obj:
            del obj["math_plot_max_chord_error"]
        obj["math_plot_error_estimate_kind"] = geometry.get("error_estimate_kind", "SAMPLED")
        obj["math_plot_max_retained_segment_length"] = float(
            geometry.get("max_retained_segment_length", 0.0))
        obj["math_plot_tolerance_satisfied"] = bool(geometry.get("tolerance_satisfied", False))
        obj["math_plot_unresolved_intervals"] = int(geometry.get("unresolved_intervals", 0))
        obj["math_plot_open_endpoint_diagnostics"] = json.dumps(
            geometry.get("open_endpoint_diagnostics", []), ensure_ascii=False,
            sort_keys=True, separators=(",", ":"))
        obj["math_plot_excluded_intervals"] = json.dumps(
            geometry.get("excluded_intervals", []), separators=(",", ":"))
        closed_lines = geometry.get("closed_lines", ())
        seam_angles = geometry.get("seam_tangent_angles", ())
        obj["math_plot_closed_branches"] = sum(bool(value) for value in closed_lines)
        obj["math_plot_smooth_seams"] = sum(
            angle is not None and angle <= 10.0 for angle in seam_angles)
        obj["math_plot_seam_tangent_angles"] = json.dumps(
            seam_angles, separators=(",", ":"), allow_nan=False)
        obj["math_plot_seam_position_errors"] = json.dumps(
            geometry.get("seam_position_errors", []), separators=(",", ":"), allow_nan=False)


def _record_error_state(obj, error):
    if obj is None or "math_plot_definition" not in obj:
        return
    if not isinstance(error, MathPlotError):
        error = MathPlotError(str(error))
    state = {
        "status": "ERROR",
        "message": error.message,
        "field": error.field,
        "line": error.line,
        "column": error.column,
    }
    obj["math_plot_error_state"] = json.dumps(
        state, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    obj["math_plot_status"] = f"Previous geometry retained; last formula operation failed: {error}"


def _replace_object_geometry(context, definition, obj=None, quality="FINAL", sampling_definition=None,
                             geometry=None, select_object=True, remove_old_data=False):
    sampling_definition = sampling_definition or definition
    geometry = geometry if geometry is not None else build_geometry(sampling_definition)
    if obj is not None:
        expected_type = 'CURVE' if geometry["kind"] == "CURVE" else 'MESH'
        if obj.type != expected_type:
            raise MathPlotError("编辑时不能在曲线和曲面网格之间切换；请新建另一种图形")
    name = obj.name if obj else "Math Plot"
    new_data = _make_geometry_data(name + " Data", definition, geometry)
    if obj is None:
        try:
            obj = bpy.data.objects.new(name, new_data)
            context.collection.objects.link(obj)
            _set_object_metadata(obj, definition, geometry, quality, sampling_definition)
        except Exception:
            if obj is not None and obj.name in bpy.data.objects:
                bpy.data.objects.remove(obj, do_unlink=True)
            if new_data.users == 0:
                (bpy.data.curves if geometry["kind"] == "CURVE" else bpy.data.meshes).remove(new_data)
            raise
    else:
        old_data = obj.data
        obj.data = new_data
        try:
            _set_object_metadata(obj, definition, geometry, quality, sampling_definition)
        except Exception:
            obj.data = old_data
            if new_data.users == 0:
                (bpy.data.curves if geometry["kind"] == "CURVE" else bpy.data.meshes).remove(new_data)
            raise
        # Keep the old datablock available to Blender's global undo snapshot.
        if remove_old_data and old_data.users == 0:
            collection = bpy.data.curves if geometry["kind"] == "CURVE" else bpy.data.meshes
            collection.remove(old_data)
    if obj is not None and "math_plot_definition" in obj:
        try:
            from .math_visualization_dg import mark_source_paths_stale
            mark_source_paths_stale(obj)
        except ImportError:
            # The DG module may not be loaded while Blender registers startup scripts.
            pass
    # Any successful replacement supersedes pending work, including edits and animation.
    object_id = obj["math_plot_id"]
    _GEOMETRY_JOB_GENERATIONS[object_id] = _GEOMETRY_JOB_GENERATIONS.get(object_id, 0) + 1
    if select_object:
        for selected in context.selected_objects:
            selected.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
    return obj, geometry


def _operator_annotations():
    return {
        "mode": EnumProperty(name="绘图类型", items=(
            ('Y_FUNCTION', "函数曲线 y=f(x)", "在 x 定义域内绘制 y=f(x)"),
            ('PARAMETRIC_CURVE', "三维参数曲线 r(t)", "按 x(t)、y(t)、z(t) 生成曲线"),
            ('FUNCTION_SURFACE', "函数曲面 z=f(x,y)", "在矩形定义域内生成三角网格"),
            ('PARAMETRIC_SURFACE', "参数曲面 r(u,v)", "按 x(u,v)、y(u,v)、z(u,v) 生成三角网格"),
            ('IMPLICIT_CURVE', "隐式曲线 F(x,y)=c", "用 marching squares 提取二维等值线"),
            ('IMPLICIT_SURFACE', "隐式曲面 F(x,y,z)=c", "在有限三维包围盒内提取等值三角网格"),
        ), default='Y_FUNCTION'),
        "expression_x": StringProperty(name="x(t/u,v)", default="cos(t)", maxlen=2048),
        "expression_y": StringProperty(name="y(x/t,u,v)", default="sin(x)", maxlen=2048),
        "expression_z": StringProperty(name="z / z(u,v)", default="0", maxlen=2048),
        "expression_f": StringProperty(name="F(x,y,z)", default="x**2 + y**2 + z**2", maxlen=2048),
        "parameter_definitions": StringProperty(
            name="命名参数", description="分号分隔，例如 R=2; r=R/3；只允许依赖前述标量参数",
            default="", maxlen=4096),
        "parameter_overrides": StringProperty(name="参数控制值", default="{}", options={'HIDDEN'}),
        "u_min": FloatProperty(name="x / t / u 最小值", default=-math.pi, min=-_MAX_DOMAIN, max=_MAX_DOMAIN, precision=4),
        "u_max": FloatProperty(name="x / t / u 最大值", default=math.pi, min=-_MAX_DOMAIN, max=_MAX_DOMAIN, precision=4),
        "v_min": FloatProperty(name="y / v 最小值", default=-math.pi, min=-_MAX_DOMAIN, max=_MAX_DOMAIN, precision=4),
        "v_max": FloatProperty(name="y / v 最大值", default=math.pi, min=-_MAX_DOMAIN, max=_MAX_DOMAIN, precision=4),
        "w_min": FloatProperty(name="z 最小值", default=-math.pi, min=-_MAX_DOMAIN, max=_MAX_DOMAIN, precision=4),
        "w_max": FloatProperty(name="z 最大值", default=math.pi, min=-_MAX_DOMAIN, max=_MAX_DOMAIN, precision=4),
        "resolution_u": IntProperty(name="U / X 基础分段", default=64, min=8, max=512),
        "resolution_v": IntProperty(name="V / Y 分段", default=64, min=8, max=512),
        "resolution_w": IntProperty(name="Z 分段", default=24, min=4, max=256),
        "chord_tolerance": FloatProperty(name="弦误差容差", default=0.01, min=1e-6, max=1e6, precision=5),
        "surface_tolerance": FloatProperty(
            name="曲面三角形误差", description="中点相对邻接线性三角形的采样偏差",
            default=0.01, min=1.0e-6, max=1.0e6, precision=5),
        "max_segment_length": FloatProperty(
            name="Maximum segment length", description="Scene-space limit between retained curve points; 0 disables it",
            default=0.0, min=0.0, max=1e6, precision=5),
        "excluded_intervals": StringProperty(
            name="Excluded parameter intervals",
            description="Semicolon-separated min:max ranges, for example -0.2:0.2; 1:1.5",
            default="", maxlen=4096),
        "auto_close": BoolProperty(name="Auto close matching endpoints", default=True),
        "closure_tolerance": FloatProperty(
            name="Closure position tolerance", description="Absolute Blender scene-space tolerance",
            default=1.0e-6, min=1.0e-12, max=1.0e6, precision=8),
        "max_depth": IntProperty(name="局部细分深度", default=8, min=1, max=12),
        "level": FloatProperty(name="等值 c", default=1.0, precision=5),
        "length_scale": FloatProperty(
            name="长度比例", description="把公式坐标乘以该值转换为 Blender 场景单位",
            default=1.0, min=1.0e-9, max=1.0e9, precision=6),
        "object_id": StringProperty(name="对象 ID", default="", options={'HIDDEN'}),
    }


def _draw_plot_properties(layout, operator):
    layout.use_property_split = True
    layout.prop(operator, "mode")
    mode = operator.mode
    if mode == "Y_FUNCTION":
        layout.prop(operator, "expression_y", text="y=f(x)")
    elif mode == "PARAMETRIC_CURVE":
        for axis in ("x", "y", "z"):
            layout.prop(operator, f"expression_{axis}", text=f"{axis}(t)")
    elif mode == "FUNCTION_SURFACE":
        layout.prop(operator, "expression_z", text="z=f(x,y)")
    elif mode == "PARAMETRIC_SURFACE":
        for axis in ("x", "y", "z"):
            layout.prop(operator, f"expression_{axis}", text=f"{axis}(u,v)")
    elif mode == "IMPLICIT_CURVE":
        layout.prop(operator, "expression_f", text="F(x,y)")
        layout.prop(operator, "level")
    else:
        layout.prop(operator, "expression_f", text="F(x,y,z)")
        layout.prop(operator, "level")
    layout.prop(operator, "parameter_definitions")
    row = layout.row(align=True)
    row.prop(operator, "u_min", text="x/t/u min")
    row.prop(operator, "u_max", text="max")
    if mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE", "IMPLICIT_CURVE", "IMPLICIT_SURFACE"}:
        row = layout.row(align=True)
        row.prop(operator, "v_min", text="y/v min")
        row.prop(operator, "v_max", text="max")
    row = layout.row(align=True)
    row.prop(operator, "resolution_u")
    if mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE", "IMPLICIT_CURVE", "IMPLICIT_SURFACE"}:
        row.prop(operator, "resolution_v")
    if mode == "IMPLICIT_SURFACE":
        row = layout.row(align=True)
        row.prop(operator, "w_min", text="z min")
        row.prop(operator, "w_max", text="max")
        layout.prop(operator, "resolution_w")
    layout.prop(operator, "length_scale")
    if mode in {"Y_FUNCTION", "PARAMETRIC_CURVE"}:
        row = layout.row(align=True)
        row.prop(operator, "chord_tolerance")
        row.prop(operator, "max_depth")
        layout.prop(operator, "max_segment_length")
        layout.prop(operator, "excluded_intervals")
        row = layout.row(align=True)
        row.prop(operator, "auto_close")
        row.prop(operator, "closure_tolerance")
    elif mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
        layout.prop(operator, "surface_tolerance")
        layout.prop(operator, "max_depth")


def _read_parameter_overrides(obj):
    try:
        names = json.loads(obj.get("math_plot_parameter_names", "[]"))
    except (ValueError, TypeError) as exc:
        raise MathPlotError(f"参数控件状态无效：{exc}") from exc
    overrides = {}
    for name in names:
        key = f"math_parameter_{name}"
        if key in obj:
            overrides[name] = float(obj[key])
    return overrides


def _closest_projected_curve_parameter(lines, cursor, max_distance):
    """Return the closest sampled curve segment and its linearly mapped parameter."""
    best = None
    cursor_x, cursor_y = cursor
    for line_index, line in enumerate(lines):
        screen_points = line["screen_points"]
        world_points = line["world_points"]
        parameters = line["parameters"]
        cyclic = line["cyclic"]
        point_count = len(screen_points)
        if point_count < 2 or len(world_points) != point_count:
            continue
        if len(parameters) != point_count + int(cyclic):
            continue
        segment_count = point_count if cyclic else point_count - 1
        for segment_index in range(segment_count):
            next_index = (segment_index + 1) % point_count
            screen_a = screen_points[segment_index]
            screen_b = screen_points[next_index]
            world_a = world_points[segment_index]
            world_b = world_points[next_index]
            if screen_a is None or screen_b is None or world_a is None or world_b is None:
                continue
            dx = screen_b[0] - screen_a[0]
            dy = screen_b[1] - screen_a[1]
            length_squared = dx * dx + dy * dy
            if length_squared <= 1.0e-20:
                fraction = 0.0
            else:
                fraction = max(0.0, min(1.0,
                                        ((cursor_x - screen_a[0]) * dx +
                                         (cursor_y - screen_a[1]) * dy) / length_squared))
            nearest_x = screen_a[0] + fraction * dx
            nearest_y = screen_a[1] + fraction * dy
            distance = math.hypot(cursor_x - nearest_x, cursor_y - nearest_y)
            if distance > max_distance:
                continue
            parameter = parameters[segment_index] + fraction * (
                parameters[segment_index + 1] - parameters[segment_index])
            world_point = tuple(world_a[axis] + fraction * (world_b[axis] - world_a[axis])
                                for axis in range(3))
            candidate = {
                "parameter": parameter,
                "branch_index": line_index,
                "segment_index": segment_index,
                "distance_px": distance,
                "screen_point": (nearest_x, nearest_y),
                "world_point": world_point,
            }
            if best is None or (distance, line_index, segment_index) < (
                    best["distance_px"], best["branch_index"], best["segment_index"]):
                best = candidate
    return best


def _closest_point_triangle_2d(point, triangle):
    """Return closest screen point, barycentrics, distance and whether it is inside."""
    a, b, c = triangle
    v0 = (b[0] - a[0], b[1] - a[1])
    v1 = (c[0] - a[0], c[1] - a[1])
    v2 = (point[0] - a[0], point[1] - a[1])
    denominator = v0[0] * v1[1] - v1[0] * v0[1]
    if abs(denominator) > 1.0e-12:
        wb = (v2[0] * v1[1] - v1[0] * v2[1]) / denominator
        wc = (v0[0] * v2[1] - v2[0] * v0[1]) / denominator
        wa = 1.0 - wb - wc
        if min(wa, wb, wc) >= 0.0:
            return point, (wa, wb, wc), 0.0, True

    best = None
    for edge_index, (start, end) in enumerate(((0, 1), (1, 2), (2, 0))):
        first, second = triangle[start], triangle[end]
        dx, dy = second[0] - first[0], second[1] - first[1]
        length_squared = dx * dx + dy * dy
        fraction = (0.0 if length_squared <= 1.0e-20 else
                    max(0.0, min(1.0, ((point[0] - first[0]) * dx +
                                       (point[1] - first[1]) * dy) / length_squared)))
        nearest = (first[0] + fraction * dx, first[1] + fraction * dy)
        distance = math.hypot(point[0] - nearest[0], point[1] - nearest[1])
        weights = [0.0, 0.0, 0.0]
        weights[start] = 1.0 - fraction
        weights[end] = fraction
        candidate = (nearest, tuple(weights), distance, False)
        if best is None or distance < best[2]:
            best = candidate
    return best


def _project_surface_for_parameter_pick(obj, region, region_3d):
    mesh = obj.data
    attribute_u = mesh.attributes.get("math_u")
    attribute_v = mesh.attributes.get("math_v")
    if attribute_u is None or attribute_v is None or len(attribute_u.data) != len(mesh.vertices) or \
            len(attribute_v.data) != len(mesh.vertices):
        raise MathPlotError("曲面缺少 U/V 参数映射；请先重算公式")
    u_values = [0.0] * len(mesh.vertices)
    v_values = [0.0] * len(mesh.vertices)
    attribute_u.data.foreach_get("value", u_values)
    attribute_v.data.foreach_get("value", v_values)
    world_points = []
    screen_points = []
    depths = []
    for vertex in mesh.vertices:
        world = obj.matrix_world @ vertex.co
        projected = location_3d_to_region_2d(region, region_3d, world)
        world_points.append(tuple(world))
        screen_points.append(tuple(projected) if projected is not None else None)
        depths.append(-(region_3d.view_matrix @ world).z)

    tile_size = 64.0
    buckets = {}
    face_records = []
    for polygon in mesh.polygons:
        indices = list(polygon.vertices)
        if len(indices) < 3:
            continue
        for triangle_index in range(1, len(indices) - 1):
            triangle_indices = (indices[0], indices[triangle_index], indices[triangle_index + 1])
            screen = tuple(screen_points[index] for index in triangle_indices)
            if any(point is None for point in screen):
                continue
            minimum_x = max(0.0, min(point[0] for point in screen))
            maximum_x = min(float(region.width - 1), max(point[0] for point in screen))
            minimum_y = max(0.0, min(point[1] for point in screen))
            maximum_y = min(float(region.height - 1), max(point[1] for point in screen))
            if minimum_x > maximum_x or minimum_y > maximum_y:
                continue
            first_tile = (int(minimum_x // tile_size), int(minimum_y // tile_size))
            last_tile = (int(maximum_x // tile_size), int(maximum_y // tile_size))
            if (last_tile[0] - first_tile[0] + 1) * (last_tile[1] - first_tile[1] + 1) > 256:
                continue
            record_index = len(face_records)
            face_records.append({
                "indices": triangle_indices,
                "screen": screen,
                "world": tuple(world_points[index] for index in triangle_indices),
                "uv": tuple((u_values[index], v_values[index]) for index in triangle_indices),
                "depth": tuple(depths[index] for index in triangle_indices),
                "face": polygon.index,
            })
            for tile_x in range(first_tile[0], last_tile[0] + 1):
                for tile_y in range(first_tile[1], last_tile[1] + 1):
                    buckets.setdefault((tile_x, tile_y), []).append(record_index)
    return {"buckets": buckets, "faces": face_records, "tile_size": tile_size}


def _closest_projected_surface_parameter(index, cursor, max_distance, definition, periodic_u, periodic_v):
    tile_size = index["tile_size"]
    tile_x, tile_y = int(cursor[0] // tile_size), int(cursor[1] // tile_size)
    radius = int(math.ceil(max_distance / tile_size)) + 1
    candidates = set()
    for x in range(tile_x - radius, tile_x + radius + 1):
        for y in range(tile_y - radius, tile_y + radius + 1):
            candidates.update(index["buckets"].get((x, y), ()))
    u_min, u_max = float(definition["u_min"]), float(definition["u_max"])
    v_min, v_max = float(definition["v_min"]), float(definition["v_max"])
    u_span, v_span = u_max - u_min, v_max - v_min
    best = None
    for candidate_index in candidates:
        triangle = index["faces"][candidate_index]
        screen_point, weights, distance, inside = _closest_point_triangle_2d(cursor, triangle["screen"])
        if distance > max_distance:
            continue
        depth = sum(weights[i] * triangle["depth"][i] for i in range(3))
        parameters = [list(pair) for pair in triangle["uv"]]
        for axis, periodic, span in ((0, periodic_u, u_span), (1, periodic_v, v_span)):
            if periodic and span > 0.0:
                reference = parameters[0][axis]
                for value in parameters[1:]:
                    if value[axis] - reference > span * 0.5:
                        value[axis] -= span
                    elif value[axis] - reference < -span * 0.5:
                        value[axis] += span
        u = sum(weights[i] * parameters[i][0] for i in range(3))
        v = sum(weights[i] * parameters[i][1] for i in range(3))
        if periodic_u and u_span > 0.0:
            u = u_min + (u - u_min) % u_span
        if periodic_v and v_span > 0.0:
            v = v_min + (v - v_min) % v_span
        world = tuple(sum(weights[i] * triangle["world"][i][axis] for i in range(3))
                      for axis in range(3))
        key = (0 if inside else 1, depth, distance, triangle["face"])
        if best is None or key < best[0]:
            best = (key, {
                "u": u,
                "v": v,
                "world_point": world,
                "distance_px": distance,
                "face_index": triangle["face"],
                "screen_point": screen_point,
            })
    return None if best is None else best[1]


def _project_curve_for_parameter_pick(obj, region, region_3d):
    try:
        parameter_lines = json.loads(obj["math_plot_sample_parameters"])
    except (KeyError, ValueError, TypeError) as exc:
        raise MathPlotError(f"曲线采样参数数据无效：{exc}") from exc
    if not isinstance(parameter_lines, list) or len(parameter_lines) != len(obj.data.splines):
        raise MathPlotError("公式曲线的采样参数与当前样条不匹配；请先重算公式")

    lines = []
    for spline_index, spline in enumerate(obj.data.splines):
        parameters = parameter_lines[spline_index]
        expected_count = len(spline.points) + int(spline.use_cyclic_u)
        if (not isinstance(parameters, list) or len(parameters) != expected_count or
                any(not isinstance(value, (int, float)) or not math.isfinite(value)
                    for value in parameters)):
            raise MathPlotError("公式曲线采样参数与样条点数不匹配；请先重算公式")
        world_points = []
        screen_points = []
        for point in spline.points:
            world_point = obj.matrix_world @ Vector(point.co[:3])
            projected = location_3d_to_region_2d(region, region_3d, world_point)
            world_points.append(tuple(world_point))
            screen_points.append(tuple(projected) if projected is not None else None)
        lines.append({
            "screen_points": screen_points,
            "world_points": world_points,
            "parameters": parameters,
            "cyclic": spline.use_cyclic_u,
        })
    return lines


def _event_region_coordinates(event, region):
    """Convert window-relative mouse coordinates to the target 3D region."""
    x = event.mouse_x - region.x
    y = event.mouse_y - region.y
    if not (0.0 <= x < region.width and 0.0 <= y < region.height):
        return None
    return x, y


class OBJECT_OT_math_visualization_pick_parameter(Operator):
    bl_idname = "object.math_visualization_pick_parameter"
    bl_label = "视图取点参数"
    bl_description = "在视图中点击公式曲线或曲面，查询最近采样几何上的参数值"
    bl_options = {'REGISTER', 'UNDO'}
    __annotations__ = {
        "object_name": StringProperty(name="对象", options={'HIDDEN'}),
        "object_id": StringProperty(name="对象 ID", options={'HIDDEN'}),
    }
    _pick_radius = 18.0

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type in {'CURVE', 'MESH'} and
                    "math_plot_definition" in obj and
                    ((obj.type == 'CURVE' and "math_plot_sample_parameters" in obj) or
                     (obj.type == 'MESH' and "math_u" in obj.data.attributes and
                      "math_v" in obj.data.attributes)) and
                    context.mode == 'OBJECT' and context.area and context.area.type == 'VIEW_3D')

    def invoke(self, context, _event):
        obj = context.active_object
        self.object_name = obj.name
        self.object_id = obj.get("math_plot_id", "")
        self._area = context.area
        self._window = context.window
        self._hover_keys = set()
        self._region = next((region for region in self._area.regions if region.type == 'WINDOW'), None)
        if self._region is None or context.space_data is None:
            self.report({'ERROR'}, "找不到 3D 视图窗口区域")
            return {'CANCELLED'}
        self._region_3d = context.space_data.region_3d
        self._view_signature = None
        self._surface_index = None
        if obj.type == 'MESH':
            try:
                self._surface_index = _project_surface_for_parameter_pick(
                    obj, self._region, self._region_3d)
                self._view_signature = self._current_view_signature()
            except MathPlotError as exc:
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
        context.workspace.status_text_set("移动到公式曲线或曲面上查看参数，左键记录；Esc 或右键取消")
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def _closest_at_event(self, event):
        obj = bpy.data.objects.get(self.object_name)
        if obj is None or (self.object_id and obj.get("math_plot_id") != self.object_id):
            raise MathPlotError("公式曲线已删除或被替换")
        # Route one picking session through all 3D areas in its window. Each area keeps its
        # own projection cache and hover snapshot; switching areas never copies the cursor.
        area = next((area for area in self._window.screen.areas if area.type == 'VIEW_3D' and
                     area.x <= event.mouse_x < area.x + area.width and
                     area.y <= event.mouse_y < area.y + area.height), None)
        if area is None:
            return obj, None
        if area != self._area:
            self._area = area
            self._region = next((region for region in area.regions if region.type == 'WINDOW'), None)
            self._region_3d = area.spaces.active.region_3d
            self._view_signature = None
        if self._region is None:
            return obj, None
        self._hover_keys.add(_math_pick_viewport_key(self._window, self._area))
        cursor = _event_region_coordinates(event, self._region)
        if cursor is None:
            return obj, None
        if obj.type == 'MESH':
            signature = self._current_view_signature()
            if signature != self._view_signature:
                self._surface_index = _project_surface_for_parameter_pick(
                    obj, self._region, self._region_3d)
                self._view_signature = signature
            definition = json.loads(obj["math_plot_definition"])
            closest = _closest_projected_surface_parameter(
                self._surface_index, cursor, self._pick_radius, definition,
                bool(obj.get("math_plot_periodic_u", False)),
                bool(obj.get("math_plot_periodic_v", False)))
        else:
            lines = _project_curve_for_parameter_pick(obj, self._region, self._region_3d)
            closest = _closest_projected_curve_parameter(lines, cursor, self._pick_radius)
        if (closest is not None and
                _math_pick_is_occluded(bpy.context, obj, self._region, self._region_3d,
                                       cursor, closest["world_point"])):
            closest = None
        return obj, closest

    def _current_view_signature(self):
        return (self._region.width, self._region.height,
                tuple(round(float(value), 6)
                      for row in self._region_3d.perspective_matrix for value in row))

    def _clear_hover(self):
        for key in self._hover_keys:
            _MATH_PICK_VIEWPORT_HOVER.pop(key, None)
        for area in self._window.screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()

    def modal(self, context, event):
        if event.type in {'ESC', 'RIGHTMOUSE'} and event.value == 'PRESS':
            self._clear_hover()
            context.workspace.status_text_set(None)
            self._area.tag_redraw()
            return {'CANCELLED'}
        if event.type == 'MOUSEMOVE':
            try:
                _obj, closest = self._closest_at_event(event)
            except MathPlotError as exc:
                self._clear_hover()
                context.workspace.status_text_set(None)
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
            if closest is None:
                _math_pick_set_viewport_hover(self._window, self._area, None)
                context.workspace.status_text_set("靠近公式图形 18 px 内以预览参数；左键记录，Esc 取消")
            else:
                definition = json.loads(_obj["math_plot_definition"])
                if _obj.type == 'MESH':
                    parameter_display = f"u={closest['u']:.6g}, v={closest['v']:.6g}"
                    context.workspace.status_text_set(
                        f"左键记录 u={closest['u']:.6g}, v={closest['v']:.6g}；"
                        f"面 {closest['face_index'] + 1}，偏差 {closest['distance_px']:.1f} px；Esc 取消")
                else:
                    variable = "x" if definition.get("mode") == "Y_FUNCTION" else "t"
                    parameter_display = f"{variable}={closest['parameter']:.7g} · 分支 {closest['branch_index'] + 1}"
                    context.workspace.status_text_set(
                        f"左键记录 {variable}={closest['parameter']:.7g}，"
                        f"分支 {closest['branch_index'] + 1}，偏差 {closest['distance_px']:.1f} px；Esc 取消")
                _math_pick_set_viewport_hover(self._window, self._area, {
                    "object_name": _obj.name, "position": list(closest["world_point"]),
                    "label": parameter_display})
            self._area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type == 'LEFTMOUSE' and event.value == 'PRESS':
            try:
                obj, closest = self._closest_at_event(event)
            except MathPlotError as exc:
                self._clear_hover()
                context.workspace.status_text_set(None)
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
            if closest is None:
                self.report({'WARNING'}, "点击位置不在公式曲线或曲面 18 px 范围内")
                return {'RUNNING_MODAL'}
            try:
                definition = json.loads(obj["math_plot_definition"])
            except (KeyError, ValueError, TypeError):
                definition = {}
            if obj.type == 'MESH':
                picked_dg = evaluate_surface_differential_geometry(
                    definition, {"u": closest["u"], "v": closest["v"]})
                obj["math_plot_picked_u"] = float(closest["u"])
                obj["math_plot_picked_v"] = float(closest["v"])
                obj["math_plot_picked_parameter_name"] = "u,v"
                obj["math_plot_picked_source_id"] = obj.get("math_plot_id", "")
                obj["math_plot_picked_face"] = int(closest["face_index"])
                obj["math_plot_picked_normal"] = json.dumps(
                    picked_dg["normal"], separators=(",", ":"), allow_nan=False)
                variable = "u,v"
                parameter_display = f"u={closest['u']:.6g}, v={closest['v']:.6g}"
            else:
                variable = "x" if definition.get("mode") == "Y_FUNCTION" else "t"
                obj["math_plot_picked_parameter"] = float(closest["parameter"])
                obj["math_plot_picked_parameter_name"] = variable
                obj["math_plot_picked_branch"] = int(closest["branch_index"])
                parameter_display = f"{variable}={closest['parameter']:.7g}"
            obj["math_plot_picked_position"] = json.dumps(
                closest["world_point"], separators=(",", ":"), allow_nan=False)
            obj["math_plot_pick_distance_px"] = float(closest["distance_px"])
            self._clear_hover()
            context.workspace.status_text_set(None)
            context.view_layer.update()
            self._area.tag_redraw()
            self.report({'INFO'}, f"已记录 {parameter_display}")
            return {'FINISHED'}
        return {'RUNNING_MODAL'}


class OBJECT_OT_math_visualization_add(Operator):
    bl_idname = "object.math_visualization_add"
    bl_label = "创建数学公式图形"
    bl_description = "输入受限数学公式，生成可保存、可编辑并可重算的曲线或曲面"
    bl_options = {'REGISTER', 'UNDO'}
    __annotations__ = _operator_annotations()

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.collection is not None

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=520)

    def draw(self, _context):
        _draw_plot_properties(self.layout, self)

    def execute(self, context):
        obj = None
        try:
            definition = _properties_to_definition(self)
            obj, geometry = _replace_object_geometry(context, definition)
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error_state(obj, exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj.get("math_plot_status", "数学图形已创建"))
        return {'FINISHED'}


class OBJECT_OT_math_visualization_edit(Operator):
    bl_idname = "object.math_visualization_edit"
    bl_label = "编辑数学公式图形"
    bl_description = "读取对象中保存的公式和定义域；验证成功后再替换几何"
    bl_options = {'REGISTER', 'UNDO'}
    __annotations__ = {
        **_operator_annotations(),
        "object_name": StringProperty(name="对象", options={'HIDDEN'}),
    }

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and context.mode == 'OBJECT')

    def invoke(self, context, _event):
        obj = context.active_object
        try:
            definition = migrate_definition(json.loads(obj["math_plot_definition"]),
                                            obj.get("math_plot_id"))
        except (KeyError, ValueError, TypeError) as exc:
            self.report({'ERROR'}, f"无法读取公式定义：{exc}")
            return {'CANCELLED'}
        self.object_name = obj.name
        self.object_id = definition["object_id"]
        self.mode = definition.get("mode", "Y_FUNCTION")
        self.parameter_overrides = json.dumps(_read_parameter_overrides(obj), separators=(",", ":"))
        self.parameter_definitions = definition.get("parameters", "")
        self.u_min = definition.get("u_min", -math.pi)
        self.u_max = definition.get("u_max", math.pi)
        self.v_min = definition.get("v_min", -math.pi)
        self.v_max = definition.get("v_max", math.pi)
        self.w_min = definition.get("w_min", -math.pi)
        self.w_max = definition.get("w_max", math.pi)
        self.resolution_u = definition.get("resolution_u", 64)
        self.resolution_v = definition.get("resolution_v", 64)
        self.resolution_w = definition.get("resolution_w", 24)
        self.length_scale = definition.get("length_scale", 1.0)
        self.chord_tolerance = definition.get("tolerance", 0.01)
        self.surface_tolerance = definition.get("surface_tolerance", definition.get("tolerance", 0.01))
        self.max_segment_length = definition.get("max_segment_length", 0.0)
        self.max_depth = definition.get("max_depth", 8)
        self.excluded_intervals = _format_excluded_intervals(definition.get("excluded_intervals", []))
        self.auto_close = definition.get("auto_close", True)
        self.closure_tolerance = definition.get("closure_tolerance", 1.0e-6)
        self.level = definition.get("level", 1.0)
        expressions = definition.get("expressions", {})
        for key in ("x", "y", "z"):
            setattr(self, f"expression_{key}", expressions.get(key, getattr(self, f"expression_{key}")))
        self.expression_f = expressions.get("F", self.expression_f)
        return context.window_manager.invoke_props_dialog(self, width=520)

    def draw(self, _context):
        _draw_plot_properties(self.layout, self)

    def execute(self, _context):
        obj = bpy.data.objects.get(self.object_name)
        if obj is None or "math_plot_definition" not in obj:
            self.report({'ERROR'}, "公式图形对象已删除或定义丢失")
            return {'CANCELLED'}
        try:
            current_definition = migrate_definition(json.loads(obj["math_plot_definition"]),
                                                    obj.get("math_plot_id"))
            if not self.object_id:
                self.object_id = current_definition["object_id"]
            definition = _properties_to_definition(self)
            _replace_object_geometry(bpy.context, definition, obj)
            bpy.context.view_layer.update()
            if bpy.context.window is not None:
                bpy.ops.ed.undo_push(message="Edit math formula")
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error_state(obj, exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj.get("math_plot_status", "数学图形已更新"))
        return {'FINISHED'}


class OBJECT_OT_math_visualization_update(Operator):
    bl_idname = "object.math_visualization_update"
    bl_label = "重算最终精度"
    bl_description = "按公式定义中保存的目标分辨率和容差重建几何"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and context.mode == 'OBJECT')

    def execute(self, context):
        obj = context.active_object
        try:
            definition = migrate_definition(json.loads(obj["math_plot_definition"]),
                                            obj.get("math_plot_id"))
            definition["parameter_overrides"] = _read_parameter_overrides(obj)
            _replace_object_geometry(context, definition, obj, quality="FINAL")
            context.view_layer.update()
            if context.window is not None:
                bpy.ops.ed.undo_push(message="Update math formula geometry")
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error_state(obj, exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj.get("math_plot_status", "数学图形已重算"))
        return {'FINISHED'}


class OBJECT_OT_math_visualization_preview(Operator):
    bl_idname = "object.math_visualization_preview"
    bl_label = "预览数学公式图形"
    bl_description = "用临时较低分辨率查看形状；保留最终目标精度设置"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and context.mode == 'OBJECT')

    def execute(self, context):
        obj = context.active_object
        try:
            definition = migrate_definition(json.loads(obj["math_plot_definition"]),
                                            obj.get("math_plot_id"))
            definition["parameter_overrides"] = _read_parameter_overrides(obj)
            sampling_definition = _preview_sampling_definition(definition)
            _replace_object_geometry(context, definition, obj, quality="PREVIEW",
                                     sampling_definition=sampling_definition)
            context.view_layer.update()
            if context.window is not None:
                bpy.ops.ed.undo_push(message="Preview math formula geometry")
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error_state(obj, exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj.get("math_plot_status", "预览已更新"))
        return {'FINISHED'}


def _current_math_definition(obj):
    definition = migrate_definition(json.loads(obj["math_plot_definition"]),
                                    obj.get("math_plot_id"))
    definition["parameter_overrides"] = _read_parameter_overrides(obj)
    return definition


def _fit_surface_periodicity(prepared, axis, scale):
    coordinate_names = (("x", "y") if prepared["mode"] == "FUNCTION_SURFACE" else ("u", "v"))
    axis_index = 0 if axis == "u" else 1
    axis_name = coordinate_names[axis_index]
    other_name = coordinate_names[1 - axis_index]
    low, high = ((prepared["u_min"], prepared["u_max"]) if axis == "u" else
                 (prepared["v_min"], prepared["v_max"]))
    other_low, other_high = ((prepared["v_min"], prepared["v_max"]) if axis == "u" else
                             (prepared["u_min"], prepared["u_max"]))
    tolerance = max(1.0e-7, scale * 1.0e-6)
    for index in range(9):
        fraction = index / 8.0
        other_value = other_low + fraction * (other_high - other_low)
        low_coordinates = {axis_name: low, other_name: other_value}
        high_coordinates = {axis_name: high, other_name: other_value}
        first = _evaluate_point_prepared(prepared, low_coordinates, with_derivatives=True)
        last = _evaluate_point_prepared(prepared, high_coordinates, with_derivatives=True)
        if not first["valid"] or not last["valid"]:
            return False
        if _point_distance(first["point"], last["point"]) > tolerance:
            return False
        first_jacobian, last_jacobian = first.get("jacobian"), last.get("jacobian")
        if not first_jacobian or not last_jacobian:
            return False
        for parameter in coordinate_names:
            if _point_distance(first_jacobian[parameter], last_jacobian[parameter]) > tolerance:
                return False
    return True


def _sample_formula_surface_grid(definition, resolution):
    prepared = _compile_definition(definition)
    if prepared["mode"] not in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
        raise MathPlotError("NURBS 面拟合需要显式函数曲面或参数曲面；隐式曲面保留为三角网格")
    periodic_u = _fit_surface_periodicity(prepared, "u", max(1.0, definition["length_scale"]))
    periodic_v = _fit_surface_periodicity(prepared, "v", max(1.0, definition["length_scale"]))
    count_u = resolution if periodic_u else resolution + 1
    count_v = resolution if periodic_v else resolution + 1
    points = []
    for j in range(count_v):
        fraction_v = j / count_v if periodic_v else j / (count_v - 1)
        v = prepared["v_min"] + fraction_v * (prepared["v_max"] - prepared["v_min"])
        for i in range(count_u):
            fraction_u = i / count_u if periodic_u else i / (count_u - 1)
            u = prepared["u_min"] + fraction_u * (prepared["u_max"] - prepared["u_min"])
            coordinates = ({"x": u, "y": v} if prepared["mode"] == "FUNCTION_SURFACE" else
                           {"u": u, "v": v})
            sample = _evaluate_point_prepared(prepared, coordinates, with_derivatives=False)
            if not sample["valid"]:
                raise MathPlotError(sample.get("diagnostic") or
                                    f"曲面在 U={u:g}, V={v:g} 处无法采样")
            points.append(sample["point"])
    return {"points": points, "count_u": count_u, "count_v": count_v,
            "cyclic_u": periodic_u, "cyclic_v": periodic_v,
            "sampled_resolution": resolution}


def _math_nurbs_output_object(context, source, definition, surface):
    data_type = 'SURFACE' if surface else 'CURVE'
    data = bpy.data.curves.new(name=source.name + " NURBS Data", type=data_type)
    data.dimensions = '3D'
    output = bpy.data.objects.new(source.name + " NURBS", data)
    try:
        context.collection.objects.link(output)
        output.matrix_world = source.matrix_world.copy()
        for key in source.keys():
            if key.startswith(("math_plot_", "math_parameter_", "math_symbolic_")):
                value = source.get(key)
                if isinstance(value, (str, int, float, bool)):
                    output[key] = value
        output["math_plot_source_object"] = source.name
        output["math_nurbs_fit_update_policy"] = "INDEPENDENT_SNAPSHOT_REFIT_EXPLICITLY"
        definition = dict(definition)
        definition["object_id"] = str(uuid.uuid4())
        _unique_object_id(output, definition)
        output["math_plot_definition"] = json.dumps(
            definition, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)
        output["math_plot_output_representation"] = "NURBS_FIT"
        output["math_plot_quality"] = "NURBS_FIT"
    except Exception:
        if output.name in bpy.data.objects:
            bpy.data.objects.remove(output, do_unlink=True)
        if data.users == 0:
            bpy.data.curves.remove(data)
        raise
    for selected in context.selected_objects:
        selected.select_set(False)
    output.select_set(True)
    context.view_layer.objects.active = output
    return output


def _math_nurbs_sample_object(name, points, parameters=None):
    mesh = bpy.data.meshes.new(name + " Samples")
    mesh.from_pydata(points, [], [])
    mesh.update()
    if parameters is not None and len(parameters) == len(points):
        attribute = mesh.attributes.new(name="math_parameter", type='FLOAT', domain='POINT')
        attribute.data.foreach_set("value", parameters)
    return bpy.data.objects.new(name + " Sample Object", mesh)


class OBJECT_OT_math_visualization_fit_nurbs(Operator):
    bl_idname = "object.math_visualization_fit_nurbs"
    bl_label = "拟合为 NURBS"
    bl_description = "把公式曲线或规则参数曲面拟合成可编辑的 Blender NURBS，并保留拟合误差"
    bl_options = {'REGISTER', 'UNDO'}
    sample_resolution: IntProperty(name="拟合采样分辨率", default=48, min=8, max=256)
    order: IntProperty(name="NURBS 阶数", default=4, min=2, max=6)
    tolerance: FloatProperty(name="拟合误差容差", default=0.001, min=0.0, max=1.0e6, precision=6)

    @classmethod
    def poll(cls, context):
        return bool(context.mode == 'OBJECT' and context.active_object and
                    "math_plot_definition" in context.active_object)

    def invoke(self, context, _event):
        try:
            definition = _current_math_definition(context.active_object)
            if definition["mode"] in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
                self.sample_resolution = max(16, min(128, int(max(
                    definition["resolution_u"], definition["resolution_v"]))))
            else:
                self.sample_resolution = max(24, min(256, int(definition["resolution_u"])))
        except (MathPlotError, ValueError, TypeError, KeyError):
            self.sample_resolution = 48
        return context.window_manager.invoke_props_dialog(self, width=440)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "sample_resolution")
        layout.prop(self, "order")
        layout.prop(self, "tolerance")
        layout.label(text="容差使用 Blender 场景单位；0 表示按模型尺度自动设置")

    def execute(self, context):
        source = context.active_object
        output = None
        created_samples = []
        try:
            definition = _current_math_definition(source)
            mode = definition["mode"]
            surface = mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}
            if mode not in {"Y_FUNCTION", "PARAMETRIC_CURVE", "IMPLICIT_CURVE",
                            "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
                raise MathPlotError("当前绘图类型暂不支持 NURBS 拟合")
            output = _math_nurbs_output_object(context, source, definition, surface)
            fit_reports = []
            if surface:
                grid = _sample_formula_surface_grid(definition, self.sample_resolution)
                sample_ob = _math_nurbs_sample_object(output.name, grid["points"])
                created_samples.append(sample_ob)
                with context.temp_override(active_object=output, object=output):
                    status = bpy.ops.curve.math_visualization_fit_nurbs(
                        samples_object_name=sample_ob.name, fit_kind='SURFACE',
                        sample_u=grid["count_u"], sample_v=grid["count_v"],
                        order=self.order, tolerance=self.tolerance,
                        cyclic_u=grid["cyclic_u"], cyclic_v=grid["cyclic_v"])
                if status != {'FINISHED'}:
                    raise MathPlotError("Blender 原生 NURBS 曲面拟合失败")
                fit_reports.append({
                    "kind": "SURFACE", "samples": output.get("math_nurbs_fit_samples", 0),
                    "control_points": output.get("math_nurbs_fit_control_points", 0),
                    "order": output.get("math_nurbs_fit_order", self.order),
                    "max_error": output.get("math_nurbs_fit_max_error", 0.0),
                    "tolerance": output.get("math_nurbs_fit_tolerance", self.tolerance),
                    "satisfied": bool(output.get("math_nurbs_fit_satisfied", False)),
                    "parameterization": output.get("math_nurbs_fit_parameterization",
                                                    "UNIFORM_NORMALIZED_UV"),
                    "cyclic_u": grid["cyclic_u"], "cyclic_v": grid["cyclic_v"],
                })
            else:
                geometry = build_geometry(definition)
                for index, line in enumerate(geometry["lines"]):
                    records = list(line)
                    cyclic = (index < len(geometry.get("closed_lines", ())) and
                              geometry["closed_lines"][index])
                    if cyclic and len(records) > 2:
                        first, last = records[0][1], records[-1][1]
                        scale = max(1.0,
                                    math.sqrt(sum(value * value for value in first)),
                                    math.sqrt(sum(value * value for value in last)))
                        seam_tolerance = max(float(definition["closure_tolerance"]),
                                             scale * 1.0e-9)
                        if _point_distance(first, last) <= seam_tolerance:
                            records.pop()
                    deduplicated, sample_parameters = [], []
                    for parameter, point in records:
                        point = tuple(point)
                        if not deduplicated or _point_distance(point, deduplicated[-1]) > 1.0e-10:
                            deduplicated.append(point)
                            sample_parameters.append(parameter)
                    if len(deduplicated) < (3 if cyclic else 2):
                        continue
                    normalized_parameters = None
                    source_parameter_range = None
                    if all(isinstance(parameter, (int, float)) and math.isfinite(parameter)
                           for parameter in sample_parameters):
                        domain_start, domain_end = ((definition["u_min"], definition["u_max"])
                                                    if cyclic else
                                                    (sample_parameters[0], sample_parameters[-1]))
                        if domain_end > domain_start:
                            source_parameter_range = [domain_start, domain_end]
                            normalized_parameters = [
                                (parameter - domain_start) / (domain_end - domain_start)
                                for parameter in sample_parameters]
                    sample_ob = _math_nurbs_sample_object(
                        f"{output.name} Branch {index + 1}", deduplicated, normalized_parameters)
                    created_samples.append(sample_ob)
                    with context.temp_override(active_object=output, object=output):
                        status = bpy.ops.curve.math_visualization_fit_nurbs(
                            samples_object_name=sample_ob.name, fit_kind='CURVE', order=self.order,
                            tolerance=self.tolerance, cyclic_u=cyclic)
                    if status != {'FINISHED'}:
                        raise MathPlotError(f"第 {index + 1} 条曲线分支 NURBS 拟合失败")
                    fit_reports.append({
                        "kind": "CURVE", "samples": output.get("math_nurbs_fit_samples", 0),
                        "control_points": output.get("math_nurbs_fit_control_points", 0),
                        "order": output.get("math_nurbs_fit_order", self.order),
                        "max_error": output.get("math_nurbs_fit_max_error", 0.0),
                        "tolerance": output.get("math_nurbs_fit_tolerance", self.tolerance),
                        "satisfied": bool(output.get("math_nurbs_fit_satisfied", False)),
                        "parameterization": output.get("math_nurbs_fit_parameterization", "CHORD_LENGTH"),
                        "source_parameter_range": source_parameter_range,
                        "cyclic_u": cyclic, "cyclic_v": False,
                    })
                if not fit_reports:
                    raise MathPlotError("公式曲线没有足够的连续采样点可供拟合")
            output["math_nurbs_fit_report"] = json.dumps(
                fit_reports, sort_keys=True, separators=(",", ":"), allow_nan=False)
            output["math_nurbs_fit_max_error"] = max(report["max_error"] for report in fit_reports)
            output["math_nurbs_fit_tolerance"] = self.tolerance
            output["math_nurbs_fit_satisfied"] = all(report["satisfied"] for report in fit_reports)
            source_sampling_error = (source.get("math_plot_max_triangle_error", 0.0) if surface else
                                     source.get("math_plot_max_chord_error", 0.0))
            output["math_nurbs_fit_source_sampling_error"] = float(source_sampling_error)
            output["math_nurbs_fit_parameter_map"] = json.dumps({
                "source_mode": mode,
                "u_domain": [definition["u_min"], definition["u_max"]],
                "v_domain": [definition["v_min"], definition["v_max"]] if surface else None,
                "fit_parameterization": [report["parameterization"] for report in fit_reports],
            }, sort_keys=True, separators=(",", ":"))
            output["math_plot_status"] = (
                f"NURBS 拟合：{sum(report['samples'] for report in fit_reports)} 个样本，"
                f"{sum(report['control_points'] for report in fit_reports)} 个控制点；"
                f"最大误差估计 {output['math_nurbs_fit_max_error']:.4g} / "
                f"容差 {self.tolerance:.4g}"
            )
            self.report({'INFO'}, output["math_plot_status"])
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            if output is not None and output.name in bpy.data.objects:
                data = output.data
                bpy.data.objects.remove(output, do_unlink=True)
                if data.users == 0:
                    bpy.data.curves.remove(data)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            for sample_ob in created_samples:
                mesh = sample_ob.data
                bpy.data.objects.remove(sample_ob, do_unlink=True)
                if mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
        return {'FINISHED'}


class OBJECT_OT_math_visualization_recompute_async(Operator):
    bl_idname = "object.math_visualization_recompute_async"
    bl_label = "分步重算最终精度"
    bl_description = "在视口事件循环中分片采样曲面，可用 Esc 取消"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and context.mode == 'OBJECT' and
                    context.window is not None)

    def invoke(self, context, _event):
        obj = context.active_object
        try:
            self._definition = _current_math_definition(obj)
            self._sampling_definition = self._definition
            self._generator = build_geometry_steps(self._sampling_definition)
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self._object_name = obj.name
        self._object_id = obj.get("math_plot_id", "")
        self._parameter_signature = tuple(sorted(_read_parameter_overrides(obj).items()))
        self._window = context.window
        self._workspace = context.workspace
        self._wm = context.window_manager
        self._generation = _GEOMETRY_JOB_GENERATIONS.get(self._object_id, 0) + 1
        _GEOMETRY_JOB_GENERATIONS[self._object_id] = self._generation
        self._timer = self._wm.event_timer_add(0.01, window=self._window)
        self._wm.modal_handler_add(self)
        self._workspace.status_text_set("正在分步重算数学图形；Esc 取消")
        return {'RUNNING_MODAL'}

    def _finish(self, context, *, cancelled=False):
        if self._timer is not None:
            self._wm.event_timer_remove(self._timer)
            self._timer = None
        if self._workspace is not None:
            self._workspace.status_text_set(None)
        if cancelled:
            self.report({'INFO'}, "数学图形重算已取消；原几何保留")
            return {'CANCELLED'}
        return {'FINISHED'}

    def modal(self, context, event):
        if _GEOMETRY_JOB_GENERATIONS.get(self._object_id) != self._generation:
            return self._finish(context, cancelled=True)
        if event.type == 'ESC' and event.value == 'PRESS':
            _GEOMETRY_JOB_GENERATIONS[self._object_id] = self._generation + 1
            return self._finish(context, cancelled=True)
        if event.type != 'TIMER':
            return {'PASS_THROUGH'}
        obj = bpy.data.objects.get(self._object_name)
        if obj is None or obj.get("math_plot_id", "") != self._object_id:
            return self._finish(context, cancelled=True)
        if tuple(sorted(_read_parameter_overrides(obj).items())) != self._parameter_signature:
            _GEOMETRY_JOB_GENERATIONS[self._object_id] = self._generation + 1
            return self._finish(context, cancelled=True)
        try:
            progress = next(self._generator)
        except StopIteration as result:
            try:
                _replace_object_geometry(context, self._definition, obj, quality="FINAL",
                                         sampling_definition=self._sampling_definition,
                                         geometry=result.value, select_object=False)
                context.view_layer.update()
                bpy.ops.ed.undo_push(message="Recompute math formula geometry")
            except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
                _record_error_state(obj, exc)
                self.report({'ERROR'}, str(exc))
                return self._finish(context, cancelled=True)
            self.report({'INFO'}, obj.get("math_plot_status", "数学图形已重算"))
            return self._finish(context)
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error_state(obj, exc)
            self.report({'ERROR'}, str(exc))
            return self._finish(context, cancelled=True)
        if isinstance(progress, dict):
            self._workspace.status_text_set(
                f"分步重算：{progress.get('phase', 'sampling')}，"
                f"{progress.get('samples', 0):,} samples，"
                f"{progress.get('cells', 0):,} cells；Esc 取消")
        return {'RUNNING_MODAL'}


class OBJECT_OT_math_visualization_live_preview(Operator):
    bl_idname = "object.math_visualization_live_preview"
    bl_label = "交互预览参数"
    bl_description = "拖动公式参数时延迟更新预览；回车保留，Esc 恢复原几何"
    bl_options = {'REGISTER', 'UNDO'}
    _debounce_seconds = 0.18

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and context.mode == 'OBJECT' and
                    context.window is not None)

    def invoke(self, context, _event):
        obj = context.active_object
        try:
            self._definition = migrate_definition(json.loads(obj["math_plot_definition"]),
                                                  obj.get("math_plot_id"))
            self._last_signature = None
            self._original_metadata = {key: obj[key] for key in obj.keys()
                                       if key.startswith("math_plot_")}
        except (KeyError, ValueError, TypeError) as exc:
            self.report({'ERROR'}, f"无法读取公式定义：{exc}")
            return {'CANCELLED'}
        self._object_name = obj.name
        self._object_id = obj.get("math_plot_id", "")
        self._original_data = obj.data
        self._requested_signature = self._signature(obj)
        self._generator = None
        self._job_signature = None
        self._pending_since = time.monotonic()
        self._confirm_requested = False
        self._window = context.window
        self._workspace = context.workspace
        self._wm = context.window_manager
        self._generation = _GEOMETRY_JOB_GENERATIONS.get(self._object_id, 0) + 1
        _GEOMETRY_JOB_GENERATIONS[self._object_id] = self._generation
        self._timer = self._wm.event_timer_add(0.05, window=self._window)
        self._wm.modal_handler_add(self)
        self._workspace.status_text_set("拖动 Math 参数以预览；回车确认，Esc 恢复原几何")
        return {'RUNNING_MODAL'}

    def _signature(self, obj):
        return tuple(sorted(_read_parameter_overrides(obj).items()))

    def _restore_original(self, obj):
        current_data = obj.data
        obj.data = self._original_data
        for key in tuple(obj.keys()):
            if key.startswith("math_plot_"):
                del obj[key]
        for key, value in self._original_metadata.items():
            obj[key] = value
        if current_data is not self._original_data and current_data.users == 0:
            (bpy.data.curves if obj.type == 'CURVE' else bpy.data.meshes).remove(current_data)

    def _finish(self, context, obj, *, cancelled=False, restore=True):
        if self._timer is not None:
            self._wm.event_timer_remove(self._timer)
            self._timer = None
        if cancelled and obj is not None and restore:
            self._restore_original(obj)
            context.view_layer.update()
            self.report({'INFO'}, "交互预览已取消；原几何恢复，参数值保留")
        elif cancelled:
            self.report({'INFO'}, "交互预览已被较新的重算任务取代")
        elif not cancelled:
            context.view_layer.update()
            bpy.ops.ed.undo_push(message="Live preview math formula geometry")
            self.report({'INFO'}, "交互预览已确认")
        self._workspace.status_text_set(None)
        return {'CANCELLED'} if cancelled else {'FINISHED'}

    def modal(self, context, event):
        obj = bpy.data.objects.get(self._object_name)
        if obj is None or obj.get("math_plot_id", "") != self._object_id:
            return self._finish(context, None, cancelled=True)
        if _GEOMETRY_JOB_GENERATIONS.get(self._object_id) != self._generation:
            return self._finish(context, obj, cancelled=True, restore=False)
        if (event.type == 'TIMER' and
                getattr(event, "timer", self._timer) != self._timer):
            return {'PASS_THROUGH'}
        if event.type == 'ESC' and event.value == 'PRESS':
            _GEOMETRY_JOB_GENERATIONS[self._object_id] = self._generation + 1
            return self._finish(context, obj, cancelled=True)
        if event.type in {'RET', 'NUMPAD_ENTER'} and event.value == 'PRESS':
            self._confirm_requested = True
            self._pending_since = time.monotonic() - self._debounce_seconds
        signature = self._signature(obj)
        if signature != self._requested_signature:
            self._requested_signature = signature
            self._pending_since = time.monotonic()
            self._generator = None  # A newer parameter state supersedes the stale iterator.
            self._job_signature = None
        if self._confirm_requested and self._generator is None and self._last_signature == signature:
            return self._finish(context, obj)
        if event.type == 'TIMER':
            if (self._generator is None and self._last_signature != signature and
                    time.monotonic() - self._pending_since >= self._debounce_seconds):
                try:
                    definition = dict(self._definition)
                    definition["parameter_overrides"] = dict(signature)
                    sampling_definition = _preview_sampling_definition(definition)
                    self._sampling_definition = sampling_definition
                    self._job_definition = definition
                    self._generator = build_geometry_steps(sampling_definition)
                    self._job_signature = signature
                except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
                    _record_error_state(obj, exc)
                    self.report({'ERROR'}, str(exc))
                    return self._finish(context, obj, cancelled=True)
            if self._generator is not None:
                try:
                    progress = next(self._generator)
                except StopIteration as result:
                    if self._signature(obj) != self._job_signature:
                        self._generator = None
                        self._job_signature = None
                        self._pending_since = time.monotonic()
                        return {'RUNNING_MODAL'}
                    prior_data = obj.data
                    try:
                        _replace_object_geometry(context, self._job_definition, obj, quality="PREVIEW",
                                                 sampling_definition=self._sampling_definition,
                                                 geometry=result.value, select_object=False)
                        self._generation = _GEOMETRY_JOB_GENERATIONS[self._object_id]
                        if prior_data is not self._original_data and prior_data.users == 0:
                            (bpy.data.curves if obj.type == 'CURVE' else bpy.data.meshes).remove(prior_data)
                    except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
                        _record_error_state(obj, exc)
                        self.report({'ERROR'}, str(exc))
                        return self._finish(context, obj, cancelled=True)
                    self._last_signature = self._job_signature
                    self._generator = None
                    self._job_signature = None
                    if self._confirm_requested and self._last_signature == self._signature(obj):
                        return self._finish(context, obj)
                except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
                    _record_error_state(obj, exc)
                    self.report({'ERROR'}, str(exc))
                    return self._finish(context, obj, cancelled=True)
                else:
                    if isinstance(progress, dict):
                        self._workspace.status_text_set(
                            f"实时预览：{progress.get('samples', 0):,} samples，"
                            f"{progress.get('cells', 0):,} cells；回车确认，Esc 取消")
            return {'RUNNING_MODAL'}
        return {'PASS_THROUGH'}


_MATH_ANIMATION_LAST_STATE = {}


@persistent
def _math_visualization_frame_change(scene, _depsgraph=None):
    for obj in scene.objects:
        if "math_plot_animation_enabled" not in obj or not bool(obj["math_plot_animation_enabled"]):
            continue
        object_id = obj.get("math_plot_id", "")
        if not object_id or "math_plot_definition" not in obj:
            continue
        try:
            overrides = _read_parameter_overrides(obj)
            signature = (scene.frame_current, tuple(sorted(overrides.items())))
            if _MATH_ANIMATION_LAST_STATE.get(object_id) == signature:
                continue
            definition = _current_math_definition(obj)
            sampling_definition = _preview_sampling_definition(definition)
            geometry = build_geometry(sampling_definition)
            _replace_object_geometry(bpy.context, definition, obj, quality="PREVIEW",
                                     sampling_definition=sampling_definition, geometry=geometry,
                                     select_object=False, remove_old_data=True)
            _MATH_ANIMATION_LAST_STATE[object_id] = signature
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error_state(obj, exc)
            _MATH_ANIMATION_LAST_STATE[object_id] = (scene.frame_current, "ERROR")


def _ensure_math_animation_handler():
    handlers = bpy.app.handlers.frame_change_post
    for handler in tuple(handlers):
        if (getattr(handler, "__name__", None) == "_math_visualization_frame_change" and
                getattr(handler, "__module__", None) == __name__):
            handlers.remove(handler)
    handlers.append(_math_visualization_frame_change)


_MATH_PICK_DRAW_HANDLE = None
_MATH_PICK_VIEWPORT_HOVER = {}


def _math_pick_viewport_key(window, area):
    if not window or not area:
        return None
    return window.as_pointer(), area.as_pointer()


def _math_pick_set_viewport_hover(window, area, hover):
    key = _math_pick_viewport_key(window, area)
    if key is None:
        return
    if hover is None:
        _MATH_PICK_VIEWPORT_HOVER.pop(key, None)
    else:
        _MATH_PICK_VIEWPORT_HOVER[key] = dict(hover)


def _math_pick_is_occluded(context, target, region, region_3d, cursor, world_point):
    """Reject screen-space candidates hidden behind another evaluated scene object."""
    origin = region_2d_to_origin_3d(region, region_3d, Vector(cursor))
    direction = region_2d_to_vector_3d(region, region_3d, Vector(cursor)).normalized()
    candidate_distance = (Vector(world_point) - origin).dot(direction)
    if candidate_distance <= 0.0:
        return True
    hit, _location, _normal, _face, hit_object, _matrix = context.scene.ray_cast(
        context.evaluated_depsgraph_get(), origin, direction,
        distance=max(candidate_distance + 1.0e-4, 1.0e-4))
    return bool(hit and hit_object != target and
                (Vector(_location) - origin).dot(direction) < candidate_distance - 1.0e-4)


def _coordinate_tick_values(minimum, maximum):
    """Choose a bounded set of readable world-coordinate values for an axis."""
    span = maximum - minimum
    if not math.isfinite(span) or span <= 0.0:
        return []
    magnitude = 10.0 ** math.floor(math.log10(span / 4.0))
    fraction = span / (4.0 * magnitude)
    step = next(value for value in (1.0, 2.0, 5.0, 10.0) if value >= fraction) * magnitude
    first = math.ceil(minimum / step)
    last = math.floor(maximum / step)
    return [0.0 if abs(index * step) < step * 1.0e-10 else index * step
            for index in range(first, last + 1)]


def _draw_math_coordinate_ticks(obj, region, region_3d):
    """Draw labelled world axes along the lower edges of the object's bounds."""
    corners = [obj.matrix_world @ Vector(corner) for corner in obj.bound_box]
    lower = Vector(tuple(min(corner[axis] for corner in corners) for axis in range(3)))
    upper = Vector(tuple(max(corner[axis] for corner in corners) for axis in range(3)))
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    colors = ((1.0, 0.4, 0.35, 0.9), (0.4, 0.9, 0.45, 0.9), (0.4, 0.65, 1.0, 0.9))
    blf.size(0, 11)
    for axis, (name, color) in enumerate(zip("XYZ", colors)):
        endpoint = lower.copy()
        endpoint[axis] = upper[axis]
        start = location_3d_to_region_2d(region, region_3d, lower)
        end = location_3d_to_region_2d(region, region_3d, endpoint)
        if start is None or end is None or (end - start).length < 45.0:
            continue
        direction = (end - start).normalized()
        perpendicular = Vector((-direction.y, direction.x))
        lines = [tuple(start), tuple(end)]
        labels = [(end + direction * 10.0, name)]
        for value in _coordinate_tick_values(lower[axis], upper[axis]):
            point = lower.copy()
            point[axis] = value
            screen = location_3d_to_region_2d(region, region_3d, point)
            if screen is None or not (0 <= screen.x < region.width and 0 <= screen.y < region.height):
                continue
            lines.extend((tuple(screen - perpendicular * 3.0), tuple(screen + perpendicular * 3.0)))
            labels.append((screen + perpendicular * 8.0, f"{value:.6g}"))
        shader.bind()
        shader.uniform_float("color", color)
        batch_for_shader(shader, 'LINES', {"pos": lines}).draw(shader)
        blf.color(0, *color)
        for position, label in labels:
            if 0 <= position.x < region.width - 25 and 0 <= position.y < region.height - 15:
                blf.position(0, position.x, position.y, 0.0)
                blf.draw(0, label)


def _math_pick_overlay_markers(context):
    """Shared persisted probes and path endpoints, independent of the active object."""
    markers = []
    endpoints_seen = set()
    for obj in context.visible_objects:
        try:
            if 'math_plot_picked_position' in obj:
                position = json.loads(obj['math_plot_picked_position'])
                if obj.type == 'MESH' and 'math_plot_picked_u' in obj:
                    value = f"u={obj['math_plot_picked_u']:.5g} v={obj['math_plot_picked_v']:.5g}"
                else:
                    value = f"{obj.get('math_plot_picked_parameter_name', 't')}=" \
                            f"{obj.get('math_plot_picked_parameter', 0.0):.5g}"
                markers.append({'position': position, 'label': f"{obj.name} · {value}",
                                'color': (1.0, 0.55, 0.08, 1.0)})
            if 'math_dg_path_result' in obj:
                result = json.loads(obj['math_dg_path_result'])
                source = obj.get('math_dg_source_object', '?')
                for index, branch in enumerate(result.get('branches', ())):
                    if not branch.get('points'):
                        continue
                    endpoints = (branch['points'][0], branch['points'][-1])
                    for endpoint, point in enumerate(endpoints):
                        key = (obj.name, *(round(value, 7) for value in point))
                        if key in endpoints_seen:
                            continue
                        endpoints_seen.add(key)
                        markers.append({'position': list(obj.matrix_world @ Vector(point)),
                                        'label': f"{obj.name} [{index + 1}:{endpoint + 1}] ← {source} · "
                                                 f"{branch.get('stop_reason', '?')}",
                                        'color': (0.25, 0.8, 1.0, 1.0)})
        except (RuntimeError, ReferenceError, TypeError, ValueError, KeyError):
            continue
    return markers


def _draw_math_pick_overlay():
    context = bpy.context
    area, region, region_3d = context.area, context.region, context.region_data
    if not area or area.type != 'VIEW_3D' or not region or region.type != 'WINDOW' or not region_3d:
        return
    obj = context.active_object
    hover = _MATH_PICK_VIEWPORT_HOVER.get(_math_pick_viewport_key(context.window, area))
    if not context.space_data.overlay.show_overlays:
        return
    try:
        gpu.state.blend_set('ALPHA')
        if obj and "math_plot_definition" in obj and obj.get("math_plot_show_coordinate_ticks", False):
            _draw_math_coordinate_ticks(obj, region, region_3d)
        markers = _math_pick_overlay_markers(context)
        if hover:
            markers.append({**hover, 'color': (0.30, 1.0, 0.62, 1.0)})
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        blf.enable(0, blf.CLIPPING)
        blf.clipping(0, 8.0, 8.0, region.width - 8.0, region.height - 8.0)
        label_boxes = []
        for marker in markers:
            position = marker.get('position')
            if not isinstance(position, (list, tuple)) or len(position) != 3:
                continue
            screen = location_3d_to_region_2d(region, region_3d, Vector(position))
            if screen is None or not (0 <= screen.x < region.width and 0 <= screen.y < region.height):
                continue
            label = (f"{marker.get('label', '')}   X={position[0]:.5g}  "
                     f"Y={position[1]:.5g}  Z={position[2]:.5g}")
            batch = batch_for_shader(shader, 'POINTS', {"pos": [(screen.x, screen.y)]})
            gpu.state.point_size_set(7.0)
            shader.bind()
            shader.uniform_float('color', marker['color'])
            batch.draw(shader)
            blf.size(0, 11)
            while len(label) > 20 and blf.dimensions(0, label)[0] > region.width - 24.0:
                label = label[:-3] + '…'
            blf.color(0, *marker['color'])
            label_width = blf.dimensions(0, label)[0]
            label_x = min(screen.x + 9.0, max(8.0, region.width - label_width - 8.0))
            label_y = min(screen.y + 9.0, region.height - 18.0)
            for _attempt in range(len(label_boxes) + 1):
                if not any(abs(label_y - bottom) < 15.0 and label_x < right and
                           label_x + label_width > left for left, right, bottom in label_boxes):
                    break
                label_y -= 17.0
            if label_y < 8.0:
                continue
            label_boxes.append((label_x, label_x + label_width, label_y))
            blf.position(0, label_x, label_y, 0.0)
            blf.draw(0, label)
    except (RuntimeError, ValueError, TypeError, KeyError, AttributeError):
        pass
    finally:
        try:
            blf.disable(0, blf.CLIPPING)
            gpu.state.point_size_set(1.0)
            gpu.state.blend_set('NONE')
        except RuntimeError:
            pass


def _ensure_math_pick_draw_handler():
    global _MATH_PICK_DRAW_HANDLE
    namespace_key = "_math_visualization_pick_draw_handle"
    if _MATH_PICK_DRAW_HANDLE is None:
        old_handle = bpy.app.driver_namespace.pop(namespace_key, None)
        if old_handle is not None:
            try:
                bpy.types.SpaceView3D.draw_handler_remove(old_handle, 'WINDOW')
            except (RuntimeError, ValueError):
                pass
        try:
            _MATH_PICK_DRAW_HANDLE = bpy.types.SpaceView3D.draw_handler_add(
                _draw_math_pick_overlay, (), 'WINDOW', 'POST_PIXEL')
            bpy.app.driver_namespace[namespace_key] = _MATH_PICK_DRAW_HANDLE
        except RuntimeError:
            _MATH_PICK_DRAW_HANDLE = None


def _animation_action_fcurves(obj):
    action = obj.animation_data.action if obj.animation_data else None
    if action is None:
        return []
    legacy = getattr(action, "fcurves", None)
    if legacy is not None:
        return list(legacy)
    curves = []
    for layer in action.layers:
        for strip in layer.strips:
            for channelbag in strip.channelbags:
                curves.extend(channelbag.fcurves)
    return curves


class OBJECT_OT_math_visualization_keyframe_animation(Operator):
    bl_idname = "object.math_visualization_keyframe_animation"
    bl_label = "生成参数动画关键帧"
    bl_description = "为独立公式参数插入线性关键帧，并在时间轴变化时更新预览几何"
    bl_options = {'REGISTER', 'UNDO'}

    parameter_names: StringProperty(
        name="动画参数", description="逗号分隔的独立参数名；留空时使用目标值中的全部参数",
        default="", maxlen=512)
    end_values: StringProperty(
        name="结束参数值", description="例如 R=4; h=0.3；未指定的参数保持不变",
        default="", maxlen=2048)
    frame_start: IntProperty(name="开始帧", default=1, min=-100000, max=100000)
    frame_end: IntProperty(name="结束帧", default=25, min=-100000, max=100000)
    frame_step: IntProperty(name="关键帧间隔", default=1, min=1, max=250)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and "math_plot_parameter_names" in obj and
                    context.mode == 'OBJECT')

    def invoke(self, context, _event):
        self.frame_start = context.scene.frame_current
        self.frame_end = self.frame_start + 24
        try:
            names = json.loads(context.active_object.get("math_plot_parameter_names", "[]"))
            current = _read_parameter_overrides(context.active_object)
            if not self.parameter_names:
                self.parameter_names = ", ".join(names)
            if not self.end_values and names:
                self.end_values = "; ".join(f"{name}={current[name]:g}" for name in names)
        except (ValueError, TypeError, MathPlotError, KeyError):
            pass
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "parameter_names")
        layout.prop(self, "end_values")
        row = layout.row(align=True)
        row.prop(self, "frame_start")
        row.prop(self, "frame_end")
        layout.prop(self, "frame_step")

    def execute(self, context):
        obj = context.active_object
        try:
            definition = _current_math_definition(obj)
            independent, _compiled, dependencies = _parameter_expression_data(definition.get("parameters", ""))
            available = {name for name in independent if not dependencies[name]}
            try:
                end_values = resolve_parameters(self.end_values)
            except MathPlotError:
                raise
            names = [name.strip() for name in re.split(r"[,;]", self.parameter_names) if name.strip()]
            if not names:
                names = list(end_values)
            if len(set(names)) != len(names) or any(name not in available for name in names):
                raise MathPlotError("动画参数必须是对象中存在的独立参数，且不能重复")
            if not names or any(name not in end_values for name in names):
                raise MathPlotError("请为每个动画参数提供结束值")
            if self.frame_end <= self.frame_start:
                raise MathPlotError("结束帧必须大于开始帧")
            frame_count = (self.frame_end - self.frame_start + self.frame_step - 1) // self.frame_step + 1
            if frame_count > 1000:
                raise MathPlotError("一次最多输出 1000 个关键帧")
            start_values = _read_parameter_overrides(obj)
            frames = list(range(self.frame_start, self.frame_end + 1, self.frame_step))
            if frames[-1] != self.frame_end:
                frames.append(self.frame_end)
            for name in names:
                key = f"math_parameter_{name}"
                start_value = float(start_values[name])
                end_value = float(end_values[name])
                for frame in frames:
                    factor = (frame - self.frame_start) / (self.frame_end - self.frame_start)
                    obj[key] = start_value + factor * (end_value - start_value)
                    obj.keyframe_insert(data_path=f'["{key}"]', frame=frame, group="Math Parameters")
                obj[key] = start_value
            for fcurve in _animation_action_fcurves(obj):
                if any(fcurve.data_path == f'["math_parameter_{name}"]' for name in names):
                    for keyframe in fcurve.keyframe_points:
                        keyframe.interpolation = 'LINEAR'
            obj["math_plot_animation_enabled"] = True
            obj["math_plot_animation_range"] = json.dumps(
                {"start": self.frame_start, "end": self.frame_end, "step": self.frame_step,
                 "parameters": names}, separators=(",", ":"))
            _MATH_ANIMATION_LAST_STATE.pop(obj.get("math_plot_id", ""), None)
            _ensure_math_animation_handler()
            context.scene.frame_set(context.scene.frame_current)
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, f"已为 {len(names)} 个参数插入 {len(frames)} 帧；时间轴播放时更新预览网格")
        return {'FINISHED'}


def _math_object_export_snapshot(obj, scene):
    definition = migrate_definition(json.loads(obj["math_plot_definition"]), obj.get("math_plot_id"))
    snapshot = {
        "format": "blender.math_visualization",
        "format_version": 1,
        "blender_version": bpy.app.version_string,
        "scene_frame": int(scene.frame_current),
        "coordinate_space": "WORLD",
        "object_name": obj.name,
        "object_id": obj.get("math_plot_id", ""),
        "definition": definition,
        "quality": obj.get("math_plot_quality", "FINAL"),
        "status": obj.get("math_plot_status", ""),
        "diagnostics": {},
        "geometry": {},
        "differential_geometry": {},
    }
    for key in ("math_plot_valid_samples", "math_plot_invalid_samples", "math_plot_evaluations",
                "math_plot_face_count", "math_plot_max_chord_error", "math_plot_max_triangle_error",
        "math_plot_max_field_residual", "math_plot_max_singular_point_residual",
                "math_plot_connected_components", "math_plot_singularity_search_budget_hit",
                "math_plot_singularity_search_candidates",
        "math_plot_isolated_touch_points", "math_plot_branch_count", "math_plot_max_root_residual",
        "math_plot_max_touch_residual", "math_plot_stationary_search_budget_hit",
        "math_plot_stationary_search_candidates",
                "math_plot_singular_samples", "math_plot_boundary_edges", "math_plot_unresolved_cells",
                "math_plot_unresolved_intervals", "math_plot_sampling_budget_hit",
                "math_plot_tolerance_satisfied", "math_plot_periodic_u", "math_plot_periodic_v",
                "math_plot_winding_flips", "math_plot_error_estimate_kind"):
        if key in obj:
            snapshot["diagnostics"][key.removeprefix("math_plot_")] = obj[key]
    for key in ("math_dg_probe_result", "math_dg_field_info",
                "math_dg_source_probe_result", "math_dg_source_comparison",
                "math_dg_last_integral"):
        if key in obj:
            snapshot["differential_geometry"][key.removeprefix("math_dg_")] = json.loads(obj[key])
    if obj.get("math_plot_output_representation") == "NURBS_FIT":
        snapshot["nurbs_fit"] = {
            "kind": obj.get("math_nurbs_fit_kind", ""),
            "samples": obj.get("math_nurbs_fit_samples", 0),
            "control_points": obj.get("math_nurbs_fit_control_points", 0),
            "order": obj.get("math_nurbs_fit_order", 0),
            "max_error_estimate": obj.get("math_nurbs_fit_max_error", 0.0),
            "fit_tolerance": obj.get("math_nurbs_fit_tolerance", 0.0),
            "source_sampling_error_estimate": obj.get("math_nurbs_fit_source_sampling_error", 0.0),
            "satisfied": bool(obj.get("math_nurbs_fit_satisfied", False)),
            "update_policy": obj.get("math_nurbs_fit_update_policy", "INDEPENDENT_SNAPSHOT_REFIT_EXPLICITLY"),
            "parameterization": json.loads(obj.get("math_nurbs_fit_parameter_map", "{}")),
            "parts": json.loads(obj.get("math_nurbs_fit_report", "[]")),
        }
    if obj.type == 'MESH':
        snapshot["geometry"]["vertices"] = [list(obj.matrix_world @ vertex.co) for vertex in obj.data.vertices]
        snapshot["geometry"]["faces"] = [list(polygon.vertices) for polygon in obj.data.polygons]
        for name in ("math_u", "math_v", "math_field_residual", "math_field_normal",
                     "math_dg_field", "math_dg_valid", "math_dg_color"):
            attribute = obj.data.attributes.get(name)
            if attribute is None or attribute.domain != 'POINT':
                continue
            if attribute.data_type == 'FLOAT':
                snapshot["geometry"][name] = [item.value for item in attribute.data]
            elif attribute.data_type == 'INT':
                snapshot["geometry"][name] = [item.value for item in attribute.data]
            elif attribute.data_type == 'FLOAT_COLOR':
                snapshot["geometry"][name] = [list(item.color) for item in attribute.data]
            elif attribute.data_type == 'FLOAT_VECTOR':
                snapshot["geometry"][name] = [list(item.vector) for item in attribute.data]
    elif obj.type == 'CURVE':
        lines = []
        nurbs_control_nets = []
        if any(spline.type == 'NURBS' for spline in obj.data.splines):
            depsgraph = bpy.context.evaluated_depsgraph_get()
            evaluated_object = obj.evaluated_get(depsgraph)
            evaluated_mesh = evaluated_object.to_mesh()
            if evaluated_mesh is None:
                raise MathPlotError("NURBS 曲线无法评估为导出线段")
            try:
                adjacency = [[] for _vertex in evaluated_mesh.vertices]
                remaining_edges = set()
                for edge in evaluated_mesh.edges:
                    first, second = edge.vertices
                    key = (min(first, second), max(first, second))
                    remaining_edges.add(key)
                    adjacency[first].append(second)
                    adjacency[second].append(first)
                while remaining_edges:
                    unused_degree = {
                        vertex: sum((min(vertex, neighbor), max(vertex, neighbor)) in remaining_edges
                                    for neighbor in neighbors)
                        for vertex, neighbors in enumerate(adjacency)
                    }
                    endpoints = [vertex for vertex, degree in unused_degree.items() if degree == 1]
                    start = min(endpoints) if endpoints else min(
                        vertex for vertex, degree in unused_degree.items() if degree > 0)
                    ordered_vertices = [start]
                    current = start
                    cyclic = False
                    while True:
                        next_vertices = sorted(
                            neighbor for neighbor in adjacency[current]
                            if (min(current, neighbor), max(current, neighbor)) in remaining_edges)
                        if not next_vertices:
                            break
                        following = next_vertices[0]
                        remaining_edges.remove((min(current, following), max(current, following)))
                        if following == start:
                            cyclic = True
                            break
                        ordered_vertices.append(following)
                        current = following
                    if len(ordered_vertices) >= 2:
                        points = [list(evaluated_object.matrix_world @
                                       evaluated_mesh.vertices[index].co)
                                  for index in ordered_vertices]
                        if cyclic:
                            points.append(points[0])
                        lines.append({"cyclic": cyclic, "points": points,
                                      "nurbs_order": max((spline.order_u
                                                           for spline in obj.data.splines
                                                           if spline.type == 'NURBS'), default=None)})
            finally:
                evaluated_object.to_mesh_clear()
            nurbs_control_nets = [{
                "type": spline.type,
                "order": spline.order_u,
                "cyclic": bool(spline.use_cyclic_u),
                "control_points_homogeneous": [list(point.co) for point in spline.points],
            } for spline in obj.data.splines if spline.type == 'NURBS']
        else:
            for spline in obj.data.splines:
                points = [list(obj.matrix_world @ Vector(point.co[:3])) for point in spline.points]
                if spline.use_cyclic_u and points:
                    points.append(points[0])
                lines.append({"cyclic": bool(spline.use_cyclic_u), "points": points,
                              "nurbs_order": None})
        snapshot["geometry"]["lines"] = lines
        if nurbs_control_nets:
            snapshot["geometry"]["nurbs_control_nets"] = nurbs_control_nets
    elif obj.type == 'SURFACE':
        control_nets = []
        for spline in obj.data.splines:
            control_nets.append({
                "type": spline.type,
                "count_u": spline.point_count_u,
                "count_v": spline.point_count_v,
                "order_u": spline.order_u,
                "order_v": spline.order_v,
                "cyclic_u": bool(spline.use_cyclic_u),
                "cyclic_v": bool(spline.use_cyclic_v),
                "control_points_homogeneous": [list(point.co) for point in spline.points],
            })
        depsgraph = bpy.context.evaluated_depsgraph_get()
        evaluated_object = obj.evaluated_get(depsgraph)
        evaluated_mesh = evaluated_object.to_mesh()
        if evaluated_mesh is None:
            raise MathPlotError("NURBS 曲面无法评估为导出网格")
        try:
            snapshot["geometry"]["vertices"] = [
                list(evaluated_object.matrix_world @ vertex.co) for vertex in evaluated_mesh.vertices]
            snapshot["geometry"]["faces"] = [
                list(polygon.vertices) for polygon in evaluated_mesh.polygons]
        finally:
            evaluated_object.to_mesh_clear()
        snapshot["geometry"]["nurbs_control_nets"] = control_nets
    else:
        raise MathPlotError("只支持导出公式曲线和网格")
    return snapshot


def _export_math_object(obj, scene, filepath, export_format):
    snapshot = _math_object_export_snapshot(obj, scene)
    base, _extension = os.path.splitext(filepath)
    extension = {"JSON": ".json", "OBJ": ".obj", "PLY": ".ply"}[export_format]
    filepath = base + extension
    if export_format == "JSON":
        with open(filepath, "w", encoding="utf-8", newline="\n") as stream:
            json.dump(snapshot, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
    elif export_format == "OBJ":
        geometry = snapshot["geometry"]
        lines = ["# Blender mathematical visualization export", f"o {obj.name.replace(' ', '_')}"]
        lines.extend("v {:.17g} {:.17g} {:.17g}".format(*point) for point in geometry.get("vertices", ()))
        for face in geometry.get("faces", ()):
            lines.append("f " + " ".join(str(index + 1) for index in face))
        for line in geometry.get("lines", ()):
            if len(line["points"]) < 2:
                continue
            lines.extend("v {:.17g} {:.17g} {:.17g}".format(*point) for point in line["points"])
            first = len([item for item in lines if item.startswith("v ")]) - len(line["points"]) + 1
            lines.append("l " + " ".join(str(index) for index in range(first, first + len(line["points"]))))
        with open(filepath, "w", encoding="utf-8", newline="\n") as stream:
            stream.write("\n".join(lines) + "\n")
    else:
        if obj.type != 'MESH':
            raise MathPlotError("PLY 导出需要网格公式对象")
        vertices = snapshot["geometry"]["vertices"]
        faces = snapshot["geometry"]["faces"]
        with open(filepath, "w", encoding="ascii", newline="\n") as stream:
            stream.write("ply\nformat ascii 1.0\n")
            stream.write(f"element vertex {len(vertices)}\nproperty double x\nproperty double y\nproperty double z\n")
            stream.write(f"element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n")
            for point in vertices:
                stream.write("{:.17g} {:.17g} {:.17g}\n".format(*point))
            for face in faces:
                stream.write(str(len(face)) + " " + " ".join(str(index) for index in face) + "\n")
    return filepath


class OBJECT_OT_math_visualization_export(Operator):
    bl_idname = "object.math_visualization_export"
    bl_label = "导出数学图形数据"
    bl_description = "保存带公式和诊断快照的 JSON，或导出 OBJ/PLY 网格"
    filename_ext = ".json"
    filter_glob: StringProperty(default="*.json;*.obj;*.ply", options={'HIDDEN'})
    filepath: StringProperty(name="文件路径", subtype='FILE_PATH')
    export_format: EnumProperty(name="格式", items=(
        ('JSON', "JSON 实验记录", "包含公式、场景帧、几何和诊断，可复现采样设置"),
        ('OBJ', "Wavefront OBJ", "导出网格面或曲线折线"),
        ('PLY', "PLY 网格", "导出三角网格和世界坐标"),
    ), default='JSON')

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and "math_plot_definition" in obj and context.mode == 'OBJECT')

    def invoke(self, context, _event):
        if not self.filepath:
            safe_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", context.active_object.name).strip("_.") or "math_plot"
            self.filepath = os.path.join(bpy.app.tempdir, safe_name + self.filename_ext)
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        try:
            filepath = _export_math_object(context.active_object, context.scene,
                                           self.filepath, self.export_format)
        except (OSError, MathPlotError, ValueError, TypeError, OverflowError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, f"已导出 {filepath}")
        return {'FINISHED'}


class OBJECT_OT_math_visualization_capture_view(Operator):
    bl_idname = "object.math_visualization_capture_view"
    bl_label = "保存数学图形视口图片"
    bl_description = "将当前 3D 视口截图保存为 PNG"
    filepath: StringProperty(name="PNG 文件", subtype='FILE_PATH', default="//math_plot.png")

    @classmethod
    def poll(cls, context):
        return bool(context.area and context.area.type == 'VIEW_3D' and
                    context.active_object and "math_plot_definition" in context.active_object)

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=520)

    def draw(self, _context):
        self.layout.prop(self, "filepath")

    def execute(self, context):
        region = next((item for item in context.area.regions if item.type == 'WINDOW'), None)
        if region is None:
            return {'CANCELLED'}
        try:
            filepath = bpy.path.abspath(self.filepath)
            os.makedirs(os.path.dirname(filepath) or ".", exist_ok=True)
            with context.temp_override(window=context.window, area=context.area, region=region):
                bpy.ops.screen.screenshot_area(filepath=filepath)
        except (OSError, RuntimeError, ValueError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, f"视口图片已保存：{filepath}")
        return {'FINISHED'}


def _curvature_field_color(value, minimum, maximum):
    factor = min(1.0, max(0.0, (value - minimum) / (maximum - minimum)))
    low, middle, high = (0.05, 0.15, 0.85), (0.96, 0.96, 0.96), (0.8, 0.04, 0.02)
    first, second, weight = (low, middle, factor * 2.0) if factor < 0.5 else (middle, high, (factor - 0.5) * 2.0)
    return tuple(first[index] * (1.0 - weight) + second[index] * weight for index in range(3)) + (1.0,)


def _ensure_math_curvature_material():
    material = bpy.data.materials.get("Math DG Curvature Field") or bpy.data.materials.new(
        "Math DG Curvature Field")
    material.use_nodes = True
    nodes, links = material.node_tree.nodes, material.node_tree.links
    attribute = nodes.get("Math DG Color") or nodes.new("ShaderNodeVertexColor")
    attribute.name = "Math DG Color"
    attribute.layer_name = "math_dg_color"
    principled = nodes.get("Principled BSDF")
    if principled is not None:
        color_output = attribute.outputs.get("Color")
        base_color = principled.inputs.get("Base Color")
        if color_output and base_color:
            for link in tuple(links):
                if link.to_socket == base_color:
                    links.remove(link)
            links.new(color_output, base_color)
    return material


class OBJECT_OT_math_visualization_differential_probe(Operator):
    bl_idname = "object.math_visualization_differential_probe"
    bl_label = "分析公式曲面微分几何"
    bl_description = "计算公式曲面的基本形式、主曲率和任意方向法曲率；可生成采样色图"
    bl_options = {'REGISTER', 'UNDO'}
    u: FloatProperty(name="U / X", default=0.0, precision=6)
    v: FloatProperty(name="V / Y", default=0.0, precision=6)
    direction_x: FloatProperty(name="方向 X", default=1.0, precision=5)
    direction_y: FloatProperty(name="方向 Y", default=0.0, precision=5)
    direction_z: FloatProperty(name="方向 Z", default=0.0, precision=5)
    show_field: BoolProperty(name="生成曲率色图", default=False)
    field_metric: EnumProperty(name="色图标量", items=(
        ('K', "Gaussian K", "Gaussian curvature"), ('H', "Mean H", "Mean curvature"),
        ('k1', "Principal k1", "Maximum principal curvature"),
        ('k2', "Principal k2", "Minimum principal curvature")), default='K')
    field_range_fixed: BoolProperty(name="固定色标范围", default=False)
    field_min: FloatProperty(name="色标最小值", default=-1.0, precision=5)
    field_max: FloatProperty(name="色标最大值", default=1.0, precision=5)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if not obj or obj.type != 'MESH' or "math_plot_definition" not in obj:
            return False
        try:
            return json.loads(obj["math_plot_definition"]).get("mode") in {
                "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}
        except (ValueError, TypeError):
            return False

    def invoke(self, context, _event):
        obj = context.active_object
        definition = _current_math_definition(obj)
        self.u = 0.5 * (definition["u_min"] + definition["u_max"])
        self.v = 0.5 * (definition["v_min"] + definition["v_max"])
        if "math_plot_picked_u" in obj:
            self.u, self.v = obj["math_plot_picked_u"], obj["math_plot_picked_v"]
        shared = context.window_manager.get("math_dg_shared_field_range")
        if shared:
            try:
                shared = json.loads(shared)
                if shared.get("metric") == self.field_metric:
                    self.field_range_fixed = True
                    self.field_min, self.field_max = shared["minimum"], shared["maximum"]
            except (ValueError, TypeError, KeyError):
                pass
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "u")
        layout.prop(self, "v")
        layout.label(text="输入方向会投影到曲面切平面")
        row = layout.row(align=True)
        row.prop(self, "direction_x")
        row.prop(self, "direction_y")
        row.prop(self, "direction_z")
        layout.separator()
        layout.prop(self, "show_field")
        if self.show_field:
            layout.prop(self, "field_metric")
            layout.prop(self, "field_range_fixed")
            row = layout.row(align=True)
            row.enabled = self.field_range_fixed
            row.prop(self, "field_min")
            row.prop(self, "field_max")

    def execute(self, context):
        obj = context.active_object
        try:
            definition = _current_math_definition(obj)
            is_function = definition["mode"] == "FUNCTION_SURFACE"
            coordinates = ({"x": self.u, "y": self.v} if is_function else
                           {"u": self.u, "v": self.v})
            result = evaluate_surface_differential_geometry(
                definition, coordinates,
                direction=(self.direction_x, self.direction_y, self.direction_z), second_order=True)
            if self.show_field:
                if len(obj.data.vertices) > 10000:
                    raise MathPlotError("曲率色图最多处理 10000 个曲面顶点")
                if self.field_range_fixed and not self.field_min < self.field_max:
                    raise MathPlotError("固定色标范围必须满足最小值小于最大值")
                values, valid = [], []
                for vertex in obj.data.vertices:
                    uv = (obj.data.attributes["math_u"].data[vertex.index].value,
                          obj.data.attributes["math_v"].data[vertex.index].value)
                    query = {"x": uv[0], "y": uv[1]} if is_function else {"u": uv[0], "v": uv[1]}
                    try:
                        sample = evaluate_surface_differential_geometry(
                            definition, query, second_order=True)
                        values.append(sample[{"K": "gaussian_curvature", "H": "mean_curvature",
                                              "k1": "principal_curvatures", "k2": "principal_curvatures"}
                                             [self.field_metric]])
                        if self.field_metric in {"k1", "k2"}:
                            values[-1] = values[-1][0 if self.field_metric == "k1" else 1]
                        valid.append(1)
                    except (MathPlotError, ArithmeticError, ValueError, TypeError, OverflowError):
                        values.append(0.0)
                        valid.append(0)
                valid_values = [value for value, mask in zip(values, valid) if mask]
                if not valid_values:
                    raise MathPlotError("曲率色图没有有效采样")
                if self.field_range_fixed:
                    minimum, maximum = self.field_min, self.field_max
                    context.window_manager["math_dg_shared_field_range"] = json.dumps(
                        {"metric": self.field_metric, "minimum": minimum, "maximum": maximum},
                        separators=(",", ":"))
                else:
                    magnitude = max(abs(min(valid_values)), abs(max(valid_values)), 1.0e-12)
                    minimum, maximum = -magnitude, magnitude
                scalar = obj.data.attributes.get("math_dg_field")
                color = obj.data.color_attributes.get("math_dg_color")
                mask = obj.data.attributes.get("math_dg_valid")
                if scalar:
                    obj.data.attributes.remove(scalar)
                if color:
                    obj.data.color_attributes.remove(color)
                if mask:
                    obj.data.attributes.remove(mask)
                scalar = obj.data.attributes.new(name="math_dg_field", type='FLOAT', domain='POINT')
                scalar.data.foreach_set("value", values)
                mask = obj.data.attributes.new(name="math_dg_valid", type='INT', domain='POINT')
                mask.data.foreach_set("value", valid)
                color = obj.data.color_attributes.new(name="math_dg_color", type='FLOAT_COLOR', domain='POINT')
                colors = [component for value, enabled in zip(values, valid)
                          for component in (_curvature_field_color(value, minimum, maximum) if enabled else
                                            (0.3, 0.3, 0.3, 1.0))]
                color.data.foreach_set("color", colors)
                material = _ensure_math_curvature_material()
                obj.data.materials.append(material)
                material_index = len(obj.data.materials) - 1
                for polygon in obj.data.polygons:
                    polygon.material_index = material_index
                obj["math_dg_field_info"] = json.dumps({
                    "metric": self.field_metric, "minimum": minimum, "maximum": maximum,
                    "range_fixed": self.field_range_fixed, "valid_samples": sum(valid),
                    "invalid_samples": len(valid) - sum(valid),
                    "source": "finite_difference_of_analytic_jacobian",
                    "error_estimate": max(result["curvature_error_estimate"], 0.0),
                }, separators=(",", ":"))
            obj["math_dg_probe_result"] = json.dumps(result, ensure_ascii=False,
                                                      sort_keys=True, separators=(",", ":"), allow_nan=False)
            obj["math_dg_probe_coordinates"] = json.dumps(coordinates, sort_keys=True, separators=(",", ":"))
        except (MathPlotError, RuntimeError, ValueError, TypeError, OverflowError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, "公式曲面微分几何结果已更新")
        return {'FINISHED'}


class VIEW3D_PT_math_visualization(Panel):
    bl_label = "数学公式图形"
    bl_idname = "VIEW3D_PT_math_visualization"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Math"

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def draw(self, context):
        layout = self.layout
        obj = context.active_object
        if obj and "math_plot_definition" in obj:
            is_nurbs_fit = obj.get("math_plot_output_representation") == "NURBS_FIT"
            try:
                error_state = json.loads(obj.get("math_plot_error_state", "{}"))
            except (ValueError, TypeError):
                error_state = {}
            if error_state.get("status") == "ERROR":
                layout.label(text="Last formula operation failed; previous geometry retained", icon='ERROR')
                if error_state.get("field"):
                    layout.label(text=f"Field: {error_state['field']}")
                if error_state.get("line") is not None and error_state.get("column") is not None:
                    layout.label(text=f"Line {error_state['line']}, column {error_state['column'] + 1}")
                layout.label(text=error_state.get("message", "Unknown formula error"))
            try:
                mode = json.loads(obj["math_plot_definition"]).get("mode", "Math Plot")
            except (ValueError, TypeError):
                mode = "Math Plot"
            mode_label = {
                "Y_FUNCTION": "函数曲线",
                "PARAMETRIC_CURVE": "参数曲线",
                "FUNCTION_SURFACE": "函数曲面",
                "PARAMETRIC_SURFACE": "参数曲面",
                "IMPLICIT_CURVE": "隐式曲线",
                "IMPLICIT_SURFACE": "隐式曲面",
            }.get(mode, "数学图形")
            layout.label(text=f"{mode_label}: {obj.get('math_plot_valid_samples', 0)} 有效 / "
                         f"{obj.get('math_plot_invalid_samples', 0)} 未定义", icon='DRIVER')
            status = obj.get("math_plot_status", "")
            if status:
                layout.label(text=status)
            layout.operator("object.math_visualization_symbolic",
                            text="符号运算 / 语法转换…", icon='CONSOLE')
            if obj.get("math_symbolic_status"):
                layout.label(text=f"符号结果：{obj['math_symbolic_status']}")
            if (not is_nurbs_fit and mode in {"Y_FUNCTION", "PARAMETRIC_CURVE", "IMPLICIT_CURVE",
                                               "FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}):
                layout.operator("object.math_visualization_fit_nurbs",
                                text="生成 NURBS 拟合副本…", icon='SURFACE_DATA')
            elif mode == "IMPLICIT_SURFACE":
                layout.label(text="隐式面由三角网格提取，使用平滑法线；尚无规则 U/V 参数网格",
                             icon='INFO')
                layout.operator("object.math_visualization_surface_integrate",
                                text="隐式曲面特征线 / 测地线…", icon='CURVE_DATA')
            if mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}:
                if is_nurbs_fit:
                    layout.label(text="这是独立 NURBS 拟合副本；可在此对拟合曲面运行原生 DG 探针",
                                 icon='INFO')
                    layout.operator("surface.differential_geometry",
                                    text="原生 NURBS 微分几何探针", icon='NORMALS_FACE')
                    layout.operator("object.math_visualization_surface_integrate",
                                    text="NURBS 特征线 / 测地线…", icon='CURVE_DATA')
                    layout.operator("object.math_visualization_surface_measure",
                                    text="估计公式曲面面积", icon='DRIVER_DISTANCE')
                else:
                    layout.operator("object.math_visualization_differential_probe",
                                    text="微分几何探针 / 曲率场", icon='NORMALS_FACE')
                    row = layout.row(align=True)
                    row.operator("object.math_visualization_pick_parameter",
                                 text="拾取路径种子", icon='EYEDROPPER')
                    row.operator("object.math_visualization_surface_integrate",
                                 text="路径参数…", icon='CURVE_DATA')
                    layout.operator("object.math_visualization_surface_measure",
                                    text="估计面积", icon='DRIVER_DISTANCE')
                try:
                    probe = json.loads(obj.get("math_dg_probe_result", "{}"))
                    field_info = json.loads(obj.get("math_dg_field_info", "{}"))
                except (ValueError, TypeError):
                    probe, field_info = {}, {}
                if probe:
                    curvature = probe.get("principal_curvatures", (0.0, 0.0))
                    layout.label(text=f"DG K {probe.get('gaussian_curvature', 0.0):.5g}; "
                                      f"H {probe.get('mean_curvature', 0.0):.5g}")
                    layout.label(text=f"k1 {curvature[0]:.5g}; k2 {curvature[1]:.5g}; "
                                      f"kn {probe.get('normal_curvature', 0.0):.5g}")
                    layout.label(text=f"二阶差分误差估计 {probe.get('curvature_error_estimate', 0.0):.3g}")
                if field_info:
                    layout.label(text=f"曲率色图 {field_info['metric']} · "
                                      f"{field_info['valid_samples']} 有效采样")
                    layout.label(text=f"色标 [{field_info['minimum']:.5g}, {field_info['maximum']:.5g}]" +
                                      (" · 固定对照范围" if field_info['range_fixed'] else " · 自动范围"))
                    layout.label(text="材质预览/渲染使用 math_dg_color 顶点色属性")
            try:
                integral = json.loads(obj.get("math_dg_last_integral", "{}"))
            except (ValueError, TypeError):
                integral = {}
            if integral:
                layout.label(text=f"{integral['kind']}: {integral['value']:.7g} ± "
                                  f"{integral['error_estimate']:.2g} "
                                  f"({'收敛' if integral['converged'] else '未满足容差'})")
            try:
                endpoint_diagnostics = json.loads(
                    obj.get("math_plot_open_endpoint_diagnostics", "[]"))
            except (ValueError, TypeError):
                endpoint_diagnostics = []
            if endpoint_diagnostics:
                first_diagnostic = endpoint_diagnostics[0]
                layout.label(text=f"Open sample at {first_diagnostic['parameter']:.6g}: "
                                  f"{first_diagnostic['diagnostic']}", icon='INFO')
            quality = obj.get("math_plot_quality", "FINAL")
            if is_nurbs_fit:
                fit_satisfied = obj.get("math_nurbs_fit_satisfied", False)
                layout.label(text=f"NURBS 拟合误差 {obj.get('math_nurbs_fit_max_error', 0.0):.4g} / "
                                  f"{obj.get('math_nurbs_fit_tolerance', 0.0):.4g}; "
                                  f"源采样误差 {obj.get('math_nurbs_fit_source_sampling_error', 0.0):.4g}",
                             icon='CHECKMARK' if fit_satisfied else 'ERROR')
            else:
                layout.label(text="采样状态：低精度预览" if quality == "PREVIEW" else "采样状态：最终精度",
                             icon='TIME' if quality == "PREVIEW" else 'CHECKMARK')
            if "math_plot_show_coordinate_ticks" in obj:
                layout.prop(obj, '["math_plot_show_coordinate_ticks"]', text="世界坐标刻度")
            if obj.type == 'MESH':
                if mode == "IMPLICIT_SURFACE":
                    layout.label(text=f"{obj.get('math_plot_face_count', 0)} triangles; "
                                      f"field residual {obj.get('math_plot_max_field_residual', 0.0):.4g}; "
                                      f"singular point residual "
                                      f"{obj.get('math_plot_max_singular_point_residual', 0.0):.3g}")
                    layout.label(text=f"{obj.get('math_plot_connected_components', 0)} components; "
                                      f"{obj.get('math_plot_singular_samples', 0)} singular; "
                                      f"{obj.get('math_plot_boundary_edges', 0)} boundary edges")
                    if obj.get("math_plot_singularity_search_budget_hit", False):
                        layout.label(text="Singularity search budget reached; diagnostics are incomplete",
                                     icon='ERROR')
                else:
                    layout.label(text=f"{obj.get('math_plot_face_count', 0)} triangles; "
                                      f"sampled error {obj.get('math_plot_max_triangle_error', 0.0):.4g}")
                unresolved = obj.get("math_plot_unresolved_cells", 0)
                invalid = obj.get("math_plot_invalid_cells", 0)
                degenerate = obj.get("math_plot_degenerate_cells", 0)
                layout.label(text=f"{unresolved} unresolved; {invalid} invalid; "
                                  f"{degenerate} degenerate cells",
                             icon='ERROR' if unresolved or invalid or degenerate else 'INFO')
                if obj.get("math_plot_sampling_budget_hit", False):
                    layout.label(text="Surface sample budget reached; tolerance not guaranteed",
                                 icon='ERROR')
                seams = []
                if obj.get("math_plot_periodic_u", False):
                    seams.append("U")
                if obj.get("math_plot_periodic_v", False):
                    seams.append("V")
                layout.label(text=f"Welded periodic seam: {', '.join(seams) if seams else 'none'}; "
                                  f"winding corrected {obj.get('math_plot_winding_flips', 0)}")
            elif "math_plot_max_chord_error" in obj:
                layout.label(text=f"Observed chord error {obj['math_plot_max_chord_error']:.4g}")
                if mode in {"Y_FUNCTION", "PARAMETRIC_CURVE"}:
                    layout.operator("object.math_visualization_surface_measure",
                                    text="估计曲线长度", icon='DRIVER_DISTANCE')
                if mode == "IMPLICIT_CURVE":
                    layout.label(text=f"{obj.get('math_plot_branch_count', 0)} branches; "
                                      f"{obj.get('math_plot_isolated_touch_points', 0)} isolated touches; "
                                      f"root residual {obj.get('math_plot_max_root_residual', 0.0):.3g}")
                    if obj.get("math_plot_stationary_search_budget_hit", False):
                        layout.label(text="Stationary point search budget reached; diagnostics are incomplete",
                                     icon='ERROR')
            if is_nurbs_fit:
                layout.label(text=f"NURBS 控制点：{obj.get('math_nurbs_fit_control_points', 0)}；"
                                  f"阶数 {obj.get('math_nurbs_fit_order', 0)}")
            try:
                names = json.loads(obj.get("math_plot_parameter_names", "[]"))
                stored_values = json.loads(obj.get("math_plot_parameter_values", "{}"))
                derived = json.loads(obj.get("math_plot_derived_parameters", "{}"))
                current_values = _read_parameter_overrides(obj)
            except (ValueError, TypeError, MathPlotError):
                names, stored_values, derived, current_values = [], {}, {}, {}
            if names:
                box = layout.box()
                box.label(text="公式参数")
                if is_nurbs_fit:
                    box.label(text=f"拟合时公式来源：{obj.get('math_plot_source_object', '未知对象')}")
                    for name in names:
                        if name in current_values:
                            box.label(text=f"{name} = {current_values[name]:.6g}（副本不会随参数自动更新）")
                else:
                    for name in names:
                        key = f"math_parameter_{name}"
                        if key in obj:
                            box.prop(obj, f'["{key}"]', text=name, slider=True)
                    for name, value in derived.items():
                        box.label(text=f"{name} = {value:.6g}")
                    if any(current_values.get(name) != stored_values.get(name) for name in names):
                        box.label(text="参数已修改；可开始交互预览或重算", icon='INFO')
                    row = box.row(align=True)
                    row.operator_context = 'INVOKE_REGION_WIN'
                    row.operator("object.math_visualization_live_preview", text="拖动即预览", icon='TIME')
                    row.operator("object.math_visualization_keyframe_animation", text="参数动画…",
                                 icon='KEY_HLT')
            if ((obj.type == 'CURVE' and "math_plot_sample_parameters" in obj) or
                    (obj.type == 'MESH' and "math_u" in obj.data.attributes)):
                pick_box = layout.box()
                if not (obj.type == 'MESH' and mode in {"FUNCTION_SURFACE", "PARAMETRIC_SURFACE"}):
                    pick_box.operator("object.math_visualization_pick_parameter",
                                      text="视图取点参数", icon='EYEDROPPER')
                elif "math_plot_picked_u" in obj:
                    pick_box.label(text="路径种子已从视口记录")
                if obj.type == 'CURVE' and "math_plot_picked_parameter" in obj:
                    parameter_name = obj.get("math_plot_picked_parameter_name", "t")
                    pick_box.label(
                        text=f"最近记录：{parameter_name}="
                             f"{obj['math_plot_picked_parameter']:.7g}")
                    pick_box.label(
                        text=f"分支 {obj.get('math_plot_picked_branch', 0) + 1}；"
                             f"屏幕距离 {obj.get('math_plot_pick_distance_px', 0.0):.1f} px")
                elif obj.type == 'MESH' and "math_plot_picked_u" in obj:
                    pick_box.label(text=f"最近参数：u={obj['math_plot_picked_u']:.6g}, "
                                         f"v={obj['math_plot_picked_v']:.6g}")
                    try:
                        position = json.loads(obj.get("math_plot_picked_position", "[]"))
                        normal = json.loads(obj.get("math_plot_picked_normal", "[]"))
                    except (ValueError, TypeError):
                        position, normal = [], []
                    if len(position) == 3:
                        pick_box.label(text=f"X  {position[0]:.6g}")
                        pick_box.label(text=f"Y  {position[1]:.6g}")
                        pick_box.label(text=f"Z  {position[2]:.6g}")
                    if len(normal) == 3:
                        pick_box.label(text=f"法向：({normal[0]:.3f}, "
                                             f"{normal[1]:.3f}, {normal[2]:.3f})")
                    pick_box.label(text=f"面 {obj.get('math_plot_picked_face', 0) + 1}；"
                                         f"屏幕距离 {obj.get('math_plot_pick_distance_px', 0.0):.1f} px")
            if not is_nurbs_fit:
                layout.operator("object.math_visualization_edit", icon='GREASEPENCIL')
                row = layout.row(align=True)
                row.operator("object.math_visualization_preview", text="预览", icon='HIDE_OFF')
                row.operator_context = 'INVOKE_REGION_WIN'
                row.operator("object.math_visualization_recompute_async", text="分步重算最终精度",
                             icon='FILE_REFRESH')
            row = layout.row(align=True)
            row.operator("object.math_visualization_export", text="导出数据 / 网格", icon='EXPORT')
            row.operator("object.math_visualization_capture_view", text="保存视口 PNG", icon='IMAGE')
        layout.operator("object.math_visualization_add", icon='CURVE_DATA')


classes = (
    OBJECT_OT_math_visualization_add,
    OBJECT_OT_math_visualization_fit_nurbs,
    OBJECT_OT_math_visualization_edit,
    OBJECT_OT_math_visualization_update,
    OBJECT_OT_math_visualization_preview,
    OBJECT_OT_math_visualization_recompute_async,
    OBJECT_OT_math_visualization_live_preview,
    OBJECT_OT_math_visualization_keyframe_animation,
    OBJECT_OT_math_visualization_export,
    OBJECT_OT_math_visualization_capture_view,
    OBJECT_OT_math_visualization_differential_probe,
    OBJECT_OT_math_visualization_pick_parameter,
    VIEW3D_PT_math_visualization,
)


_ensure_math_animation_handler()
_ensure_math_pick_draw_handler()
