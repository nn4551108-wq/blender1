# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Optional symbolic operations and explicit scalar formula syntax conversion."""

import ast
import json
import re

import bpy
from bpy.props import EnumProperty, StringProperty
from bpy.types import Operator

from . import math_visualization as mv


_FUNCTION_NAMES = {
    "sin": "Sin", "cos": "Cos", "tan": "Tan", "asin": "ArcSin", "acos": "ArcCos",
    "atan": "ArcTan", "sinh": "Sinh", "cosh": "Cosh", "tanh": "Tanh", "exp": "Exp",
    "log": "Log", "log2": "Log", "log10": "Log10", "sqrt": "Sqrt", "abs": "Abs",
    "fabs": "Abs", "floor": "Floor", "ceil": "Ceiling", "gamma": "Gamma",
}
_CONSTANT_NAMES = {"pi": {"BLENDER": "pi", "MAPLE": "Pi", "MATHEMATICA": "Pi", "MATLAB": "pi"},
                   "e": {"BLENDER": "e", "MAPLE": "exp(1)", "MATHEMATICA": "E", "MATLAB": "exp(1)"}}
_FUNCTION_NAMES_BY_FORMAT = {
    format_name: {internal: (external if format_name == "MATHEMATICA" else internal)
                  for internal, external in _FUNCTION_NAMES.items()}
    for format_name in ("BLENDER", "MAPLE", "MATHEMATICA", "MATLAB")
}


def _compile_scalar_expression(source):
    try:
        tree = ast.parse(str(source), mode="eval")
    except SyntaxError as exc:
        raise mv.MathPlotError(exc.msg, line=exc.lineno,
                               column=(exc.offset - 1) if exc.offset else None) from exc
    called = {item.func.id for item in ast.walk(tree)
              if isinstance(item, ast.Call) and isinstance(item.func, ast.Name)}
    names = {item.id for item in ast.walk(tree) if isinstance(item, ast.Name)}
    allowed = names - called - set(mv._FUNCTIONS) - set(mv._CONSTANTS)
    return mv.compile_expression(source, allowed)


def _external_to_blender(source, syntax):
    source = str(source).strip()
    syntax = str(syntax).upper()
    if syntax == "BLENDER":
        _compile_scalar_expression(source)
        return source
    if syntax not in {"MAPLE", "MATHEMATICA", "MATLAB"}:
        raise mv.MathPlotError("未知的外部公式语法")
    if syntax == "MATHEMATICA":
        source = source.replace("^", "**")
        for internal, external in sorted(_FUNCTION_NAMES.items(), key=lambda item: -len(item[1])):
            source = re.sub(rf"\b{re.escape(external)}\s*\[", internal + "(", source)
        source = source.replace("[", "(").replace("]", ")")
        source = re.sub(r"\bPi\b", "pi", source)
        source = re.sub(r"\bE\b", "e", source)
    else:
        source = source.replace(".^", "**").replace(".*", "*").replace("./", "/")
        source = source.replace("^", "**")
        source = re.sub(r"\bPi\b", "pi", source)
        if syntax == "MATLAB":
            source = re.sub(r"\bpi\b", "pi", source, flags=re.IGNORECASE)
        else:
            source = re.sub(r"\bln\b", "log", source, flags=re.IGNORECASE)
            source = re.sub(r"\bPi\b", "pi", source, flags=re.IGNORECASE)
    aliases = {external: internal for internal, external in _FUNCTION_NAMES.items()}
    for external, internal in sorted(aliases.items(), key=lambda item: -len(item[0])):
        if syntax == "MAPLE":
            pattern = rf"\b{re.escape(external)}\s*(?=\()"
            source = re.sub(pattern, internal, source, flags=re.IGNORECASE)
        elif syntax == "MATLAB":
            source = re.sub(rf"\b{re.escape(internal)}\s*(?=\()", internal, source, flags=re.IGNORECASE)
    _compile_scalar_expression(source)
    return source


class _BlenderExpressionPrinter:
    _BINARY = {ast.Add: "+", ast.Sub: "-", ast.Mult: "*", ast.Div: "/", ast.Pow: "^"}
    _UNARY = {ast.UAdd: "+", ast.USub: "-"}

    def __init__(self, syntax):
        self.syntax = syntax

    def visit(self, node):
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return repr(node.value)
        if isinstance(node, ast.Name):
            return _CONSTANT_NAMES.get(node.id, {}).get(self.syntax, node.id)
        if isinstance(node, ast.BinOp) and type(node.op) in self._BINARY:
            operation = "**" if isinstance(node.op, ast.Pow) and self.syntax == "BLENDER" else \
                self._BINARY[type(node.op)]
            return f"({self.visit(node.left)} {operation} {self.visit(node.right)})"
        if isinstance(node, ast.UnaryOp) and type(node.op) in self._UNARY:
            return f"({self._UNARY[type(node.op)]}{self.visit(node.operand)})"
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            function = _FUNCTION_NAMES.get(node.func.id, node.func.id)
            function = function if self.syntax == "MATHEMATICA" else node.func.id
            opening, closing = ("[", "]") if self.syntax == "MATHEMATICA" else ("(", ")")
            return function + opening + ", ".join(self.visit(value) for value in node.args) + closing
        raise mv.MathPlotError(f"语法转换不支持 {type(node).__name__} 结构")


def convert_expression(source, source_syntax, target_syntax):
    """Convert the scalar expression subset explicitly; no external code is evaluated."""
    source_syntax, target_syntax = source_syntax.upper(), target_syntax.upper()
    blender_source = _external_to_blender(source, source_syntax)
    node = _compile_scalar_expression(blender_source)
    if target_syntax == "BLENDER":
        return blender_source
    if target_syntax not in {"MAPLE", "MATHEMATICA", "MATLAB"}:
        raise mv.MathPlotError("未知的目标公式语法")
    return _BlenderExpressionPrinter(target_syntax).visit(node)


def _sympy_expression(source, syntax):
    try:
        import sympy as sp
    except ImportError as exc:
        raise mv.MathPlotError(
            "符号运算需要可选 SymPy；请在当前 Blender Python 环境安装 sympy，或只用外部语法转换") from exc
    blender_source = _external_to_blender(source, syntax)
    node = _compile_scalar_expression(blender_source)
    symbols = {}

    def build(item):
        if isinstance(item, ast.Constant) and isinstance(item.value, (int, float)):
            return sp.Integer(item.value) if isinstance(item.value, int) else sp.Float(repr(item.value))
        if isinstance(item, ast.Name):
            if item.id == "pi":
                return sp.pi
            if item.id == "e":
                return sp.E
            return symbols.setdefault(item.id, sp.Symbol(item.id, real=True))
        if isinstance(item, ast.BinOp):
            left, right = build(item.left), build(item.right)
            operation = {ast.Add: lambda: left + right, ast.Sub: lambda: left - right,
                         ast.Mult: lambda: left * right, ast.Div: lambda: left / right,
                         ast.Pow: lambda: left ** right}.get(type(item.op))
            if operation is None:
                raise mv.MathPlotError("符号运算暂不支持整除和取模")
            return operation()
        if isinstance(item, ast.UnaryOp) and isinstance(item.op, (ast.UAdd, ast.USub)):
            value = build(item.operand)
            return value if isinstance(item.op, ast.UAdd) else -value
        if isinstance(item, ast.Call) and isinstance(item.func, ast.Name):
            name = item.func.id
            functions = {"abs": sp.Abs, "fabs": sp.Abs, "min": sp.Min, "max": sp.Max,
                         "atan2": sp.atan2, "gamma": sp.gamma}
            function = functions.get(name) or getattr(sp, name, None)
            if function is None:
                raise mv.MathPlotError(f"SymPy 不支持函数 {name}")
            return function(*(build(argument) for argument in item.args))
        raise mv.MathPlotError(f"符号运算暂不支持 {type(item).__name__} 结构")

    return sp, build(node), symbols, blender_source


def _sympy_to_syntax(expression, syntax):
    import sympy as sp
    syntax = syntax.upper()
    if syntax == "BLENDER":
        text = sp.sstr(expression)
        if "**" not in text and "^" not in text:
            return text
        return text
    if syntax == "MAPLE":
        from sympy.printing.maple import maple_code
        return maple_code(expression)
    if syntax == "MATHEMATICA":
        from sympy.printing.mathematica import mathematica_code
        return mathematica_code(expression)
    if syntax == "MATLAB":
        from sympy.printing.octave import octave_code
        return octave_code(expression)
    raise mv.MathPlotError("未知的目标公式语法")


def symbolic_operation(source, operation, variable, syntax="BLENDER", target_syntax="BLENDER"):
    if operation == "CONVERT":
        return {"operation": operation, "input_syntax": syntax, "output_syntax": target_syntax,
                "result": convert_expression(source, syntax, target_syntax), "backend": "scalar-syntax-converter"}
    sp, expression, symbols, blender_source = _sympy_expression(source, syntax)
    variable = str(variable).strip()
    if not variable.isidentifier() or variable in {"pi", "e"}:
        raise mv.MathPlotError("符号变量必须是普通变量名")
    symbol = symbols.setdefault(variable, sp.Symbol(variable, real=True))
    if operation == "DERIVATIVE":
        value = sp.diff(expression, symbol)
    elif operation == "SIMPLIFY":
        value = sp.simplify(expression)
    elif operation == "INTEGRATE":
        value = sp.integrate(expression, symbol)
    elif operation == "SOLVE":
        value = sp.solve(expression, symbol)
    else:
        raise mv.MathPlotError("未知符号操作")
    rendered = ("[" + ", ".join(_sympy_to_syntax(item, target_syntax) for item in value) + "]"
                if operation == "SOLVE" else _sympy_to_syntax(value, target_syntax))
    return {"operation": operation, "input_syntax": syntax, "output_syntax": target_syntax,
            "variable": variable, "source": blender_source, "result": rendered,
            "backend": f"SymPy {sp.__version__}", "unevaluated": bool(value.has(sp.Integral))
            if isinstance(value, sp.Basic) else False}


def validate_symbolic_backend():
    """Run the optional SymPy contract in the active Blender Python runtime."""
    cases = (
        ("DERIVATIVE", "x**3 + sin(x)", "x", "3*x**2 + cos(x)"),
        ("SIMPLIFY", "sin(x)**2 + cos(x)**2", "x", "1"),
        ("INTEGRATE", "x", "x", "x**2/2"),
        ("SOLVE", "x**2 - 1", "x", "[-1, 1]"),
    )
    results = []
    for operation, source, variable, expected in cases:
        output = symbolic_operation(source, operation, variable)
        if operation == "SOLVE":
            try:
                actual_values = ast.literal_eval(output["result"])
            except (ValueError, SyntaxError) as exc:
                raise mv.MathPlotError(f"SymPy 解方程没有返回有限实数列表：{output['result']}") from exc
            passed = set(actual_values) == {-1, 1}
        else:
            sp, expected_expr, _symbols, _source = _sympy_expression(expected, "BLENDER")
            _sp, actual_expr, _actual_symbols, _actual_source = _sympy_expression(
                output["result"], "BLENDER")
            passed = sp.simplify(actual_expr - expected_expr) == 0
        if not passed:
            raise mv.MathPlotError(f"SymPy {operation} 验证失败：{output['result']} != {expected}")
        results.append({"operation": operation, "result": output["result"], "passed": True})
    return {"backend": results and symbolic_operation(
        "x", "DERIVATIVE", "x")["backend"], "cases": results}


class OBJECT_OT_math_visualization_symbolic(Operator):
    bl_idname = "object.math_visualization_symbolic"
    bl_label = "符号运算或公式语法转换"
    bl_description = "可选 SymPy 符号运算；转换器只处理标量公式子集，不运行外部代码"
    bl_options = {'REGISTER', 'UNDO'}
    operation: EnumProperty(name="操作", items=(
        ('DERIVATIVE', "求导", "对变量求符号导数"), ('SIMPLIFY', "化简", "符号化简"),
        ('INTEGRATE', "积分", "对变量求不定积分"), ('SOLVE', "解方程", "求表达式等于零的解"),
        ('CONVERT', "语法转换", "在 Blender、Maple、Mathematica 和 MATLAB 标量语法间显式转换")),
        default='DERIVATIVE')
    expression: StringProperty(name="表达式", default="")
    variable: StringProperty(name="变量", default="x")
    input_syntax: EnumProperty(name="输入语法", items=(
        ('BLENDER', "Blender", "幂写 **，函数使用圆括号"), ('MAPLE', "Maple", "幂写 ^"),
        ('MATHEMATICA', "Mathematica", "函数使用方括号"), ('MATLAB', "MATLAB", "按标量表达式解释幂")),
        default='BLENDER')
    output_syntax: EnumProperty(name="输出语法", items=(
        ('BLENDER', "Blender", "可直接用于数学公式对象"), ('MAPLE', "Maple", "Maple 标量表达式"),
        ('MATHEMATICA', "Mathematica", "Mathematica 标量表达式"), ('MATLAB', "MATLAB", "MATLAB 标量表达式")),
        default='BLENDER')

    @classmethod
    def poll(cls, context):
        return bool(context.active_object and "math_plot_definition" in context.active_object)

    def invoke(self, context, _event):
        obj = context.active_object
        try:
            definition = mv._current_math_definition(obj)
            mode = definition["mode"]
            default_expression = (definition.get("expressions", {}).get("z") or
                                  definition.get("expressions", {}).get("y") or
                                  definition.get("expressions", {}).get("F") or
                                  definition.get("expressions", {}).get("x", ""))
            self.expression = self.expression or default_expression
            self.variable = "x" if mode in {"Y_FUNCTION", "FUNCTION_SURFACE"} else "t" if mode == \
                "PARAMETRIC_CURVE" else "u"
        except (mv.MathPlotError, ValueError, TypeError):
            self.expression = self.expression or ""
        return context.window_manager.invoke_props_dialog(self, width=620)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "operation")
        layout.prop(self, "input_syntax")
        layout.prop(self, "expression")
        if self.operation != 'CONVERT':
            layout.prop(self, "variable")
        layout.prop(self, "output_syntax")

    def execute(self, context):
        try:
            result = symbolic_operation(self.expression, self.operation, self.variable,
                                        self.input_syntax, self.output_syntax)
        except (mv.MathPlotError, RuntimeError, ValueError, TypeError, ImportError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        obj = context.active_object
        serialized = json.dumps(result, ensure_ascii=False, sort_keys=True,
                                 separators=(",", ":"), allow_nan=False)
        text = bpy.data.texts.get("Math Symbolic Result") or bpy.data.texts.new("Math Symbolic Result")
        text.clear()
        text.write(serialized + "\n")
        obj["math_symbolic_result"] = serialized
        obj["math_symbolic_text"] = text.name
        obj["math_symbolic_status"] = result["backend"]
        self.report({'INFO'}, f"结果已写入文本数据块 {text.name}")
        return {'FINISHED'}


classes = (OBJECT_OT_math_visualization_symbolic,)
