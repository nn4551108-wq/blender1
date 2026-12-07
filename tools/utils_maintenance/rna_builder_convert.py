#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
Convert RNA definitions using RNA_def_* functions to the builder API in RNA_builder.hh.

Runs of consecutive statements defining the same struct, function or property are merged into one
builder call chain. The order of calls is preserved since many RNA_def calls depend on each other
(for example DNA mapping sets ranges, array lengths and defaults). Comments are kept inside the
call chain. Statements that can't be converted are left as is.

By default only code in the non-runtime part of RNA files (`#ifndef RNA_RUNTIME`) is converted.
With `--runtime`, all code is converted, for runtime definitions like operator properties. There
properties of `ot->srna` and similar are defined through a local `srna` builder variable.

Array properties are converted to `add_*_array` calls by `rna_builder_arrays.py`. Lengths that
come implicitly from DNA are read from `--array-lengths`, as made by makesrna.

Usage:
   rna_builder_convert.py [--check] [--runtime] [--array-lengths JSON] FILES...

Run clang-format on the files afterwards.
"""

__all__ = (
    "main",
)

import argparse
import json
import os
import re
import sys
from dataclasses import dataclass, field

import rna_builder_arrays

# -----------------------------------------------------------------------------
# Tokenizer


@dataclass
class Token:
    kind: str  # 'ws', 'nl', 'comment', 'pp', 'str', 'chr', 'num', 'id', 'punct'.
    text: str
    start: int
    end: int


_PUNCT = (
    "<<=", ">>=", "...", "->*",
    "::", "->", "==", "!=", "<=", ">=", "&&", "||", "<<", ">>", "++", "--",
    "+=", "-=", "*=", "/=", "%=", "&=", "|=", "^=", ".*",
)

_RE_ID = re.compile(r"[A-Za-z_][A-Za-z_0-9]*")
_RE_NUM = re.compile(r"\.?[0-9](?:[eEpP][+-]|[A-Za-z0-9_.'])*")


def tokenize(text: str) -> list[Token]:
    tokens = []
    i = 0
    n = len(text)
    line_start = True
    while i < n:
        c = text[i]
        if c == "\n":
            tokens.append(Token("nl", c, i, i + 1))
            i += 1
            line_start = True
            continue
        if c in " \t\r\f\v":
            j = i
            while j < n and text[j] in " \t\r\f\v":
                j += 1
            tokens.append(Token("ws", text[i:j], i, j))
            i = j
            continue
        if c == "#" and line_start:
            # Preprocessor directive, including line continuations and comments.
            j = i
            while j < n:
                if text.startswith("/*", j):
                    k = text.find("*/", j + 2)
                    j = n if k == -1 else k + 2
                    continue
                if text[j] == "\\" and j + 1 < n and text[j + 1] == "\n":
                    j += 2
                    continue
                if text[j] == "\n":
                    break
                j += 1
            tokens.append(Token("pp", text[i:j], i, j))
            i = j
            continue
        line_start = False
        if text.startswith("//", i):
            j = text.find("\n", i)
            j = n if j == -1 else j
            tokens.append(Token("comment", text[i:j], i, j))
            i = j
            continue
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j == -1 else j + 2
            tokens.append(Token("comment", text[i:j], i, j))
            i = j
            continue
        m = _RE_ID.match(text, i)
        if m:
            j = m.end()
            # String literal prefixes.
            if j < n and text[j] in "\"'" and m.group(0) in {"u8", "u", "U", "L", "R", "u8R", "uR", "UR", "LR"}:
                if "R" in m.group(0) and text[j] == '"':
                    k = text.find("(", j)
                    delim = text[j + 1:k]
                    end = text.find(")" + delim + '"', k)
                    j = end + len(delim) + 2
                    tokens.append(Token("str", text[i:j], i, j))
                    i = j
                    continue
                i_prefix = i
                i = j
                c = text[i]
                j = _scan_quoted(text, i)
                tokens.append(Token("str" if c == '"' else "chr", text[i_prefix:j], i_prefix, j))
                i = j
                continue
            tokens.append(Token("id", m.group(0), i, j))
            i = j
            continue
        if c.isdigit() or (c == "." and i + 1 < n and text[i + 1].isdigit()):
            m = _RE_NUM.match(text, i)
            j = m.end()
            tokens.append(Token("num", text[i:j], i, j))
            i = j
            continue
        if c in "\"'":
            j = _scan_quoted(text, i)
            tokens.append(Token("str" if c == '"' else "chr", text[i:j], i, j))
            i = j
            continue
        for p in _PUNCT:
            if text.startswith(p, i):
                tokens.append(Token("punct", p, i, i + len(p)))
                i += len(p)
                break
        else:
            tokens.append(Token("punct", c, i, i + 1))
            i += 1
    return tokens


def find_dead_tokens(tokens: list[Token]) -> set[int]:
    """Indices of tokens in `#if 0` blocks."""
    dead = set()
    stack = []  # True for dead blocks.
    for i, tok in enumerate(tokens):
        if tok.kind == "pp":
            m = re.match(r"#\s*(\w+)\s*(.*)", tok.text, re.S)
            directive = m.group(1) if m else ""
            if directive in {"if", "ifdef", "ifndef"}:
                stack.append(directive == "if" and m.group(2).strip() == "0")
            elif directive in {"else", "elif"} and stack:
                stack[-1] = False
            elif directive == "endif" and stack:
                stack.pop()
            continue
        if any(stack):
            dead.add(i)
    return dead


def _scan_quoted(text: str, i: int) -> int:
    quote = text[i]
    j = i + 1
    while j < len(text):
        if text[j] == "\\":
            j += 2
            continue
        if text[j] == quote:
            return j + 1
        j += 1
    return j


# -----------------------------------------------------------------------------
# Statement Parser
#
# Splits function bodies into items: statements, standalone comments, blank lines and barriers
# (preprocessor lines, braces, control flow headers). Runs of items in the same block without
# barriers in between are candidates for merging.


@dataclass
class Item:
    kind: str  # 'stmt', 'comment', 'blank', 'barrier'.
    tok_begin: int  # First token index.
    tok_end: int  # One past last token index (including trailing comment for statements).
    block: int  # Block id.
    func: int  # Function id, -1 outside functions.
    runtime: bool  # In RNA_RUNTIME code.
    has_pp: bool = False  # Statement contains a preprocessor line.


@dataclass
class Function:
    header_begin: int  # Token index of function header start.
    body_begin: int  # Token index of '{'.
    body_end: int = -1  # Token index of '}'.


_BLOCK_KEYWORDS = {"else", "do", "try"}
_EXPR_BRACE_PREV = {"=", ",", "(", "[", "{", "return", "?", ":"}


def _is_sig(tok: Token) -> bool:
    return tok.kind not in {"ws", "nl", "comment"}


def parse_items(tokens: list[Token]) -> tuple[list[Item], list[Function]]:
    items: list[Item] = []
    functions: list[Function] = []

    # Stack of (kind, block_id). Kinds: 'ns', 'class', 'func', 'block', 'expr'.
    stack: list[tuple[str, int]] = []
    block_counter = 0
    cur_block = 0
    cur_func = -1

    # Preprocessor RNA_RUNTIME state stack: list of (is_rna_runtime_cond, runtime_value or None).
    pp_stack: list[object] = []

    def runtime_now() -> bool:
        for value in pp_stack:
            if value is True:
                return True
        return False

    def non_runtime_now() -> bool:
        return any(value is False for value in pp_stack)

    stmt_begin = -1
    stmt_has_pp = False
    depth = 0
    prev_sig: Token | None = None
    stmt_tokens: list[str] = []

    def flush_stmt_as(kind: str, end: int):
        nonlocal stmt_begin, stmt_has_pp, stmt_tokens
        if stmt_begin != -1:
            items.append(Item(kind, stmt_begin, end, cur_block, cur_func,
                              not non_runtime_now(), stmt_has_pp))
        stmt_begin = -1
        stmt_has_pp = False
        stmt_tokens = []

    i = 0
    n = len(tokens)
    nl_count = 0
    while i < n:
        tok = tokens[i]
        if tok.kind == "ws":
            i += 1
            continue
        if tok.kind == "nl":
            nl_count += 1
            if nl_count >= 2 and stmt_begin == -1 and cur_func != -1:
                items.append(Item("blank", i, i + 1, cur_block, cur_func, not non_runtime_now()))
            i += 1
            continue
        line_first = nl_count > 0 or i == 0
        nl_count = 0

        if tok.kind == "comment":
            if stmt_begin == -1 and cur_func != -1:
                items.append(Item("comment", i, i + 1, cur_block, cur_func, not non_runtime_now()))
            i += 1
            continue

        if tok.kind == "pp":
            m = re.match(r"#\s*(\w+)\s*(.*)", tok.text, re.S)
            directive = m.group(1) if m else ""
            arg = m.group(2).strip() if m else ""
            if directive in {"if", "ifdef", "ifndef"}:
                value = None
                if directive == "ifdef" and arg == "RNA_RUNTIME":
                    value = True
                elif directive == "ifndef" and arg == "RNA_RUNTIME":
                    value = False
                pp_stack.append(value)
            elif directive in {"else", "elif"}:
                if pp_stack and isinstance(pp_stack[-1], bool):
                    pp_stack[-1] = not pp_stack[-1] if directive == "else" else None
            elif directive == "endif":
                if pp_stack:
                    pp_stack.pop()
            if stmt_begin != -1:
                stmt_has_pp = True
            elif cur_func != -1:
                items.append(Item("barrier", i, i + 1, cur_block, cur_func, not non_runtime_now()))
            i += 1
            continue

        # Significant token.
        if stmt_begin == -1:
            stmt_begin = i
        stmt_tokens.append(tok.text)

        if tok.text in {"(", "["}:
            depth += 1
        elif tok.text in {")", "]"}:
            depth -= 1
        elif tok.text == "{":
            is_expr = False
            if depth > 0:
                is_expr = True
            elif prev_sig is not None and prev_sig.text in _EXPR_BRACE_PREV and \
                    stmt_tokens[:-1] and stmt_tokens[0] not in {"case", "default"}:
                is_expr = True
            elif prev_sig is not None and prev_sig.kind == "id" and prev_sig.text not in _BLOCK_KEYWORDS and \
                    "namespace" not in stmt_tokens and stmt_tokens[0] not in {"struct", "class", "union", "enum", "extern"} and \
                    len(stmt_tokens) > 2:
                # Like `float3 v{1, 2, 3}`.
                is_expr = True
            if is_expr:
                stack.append(("expr", -1))
                depth += 1
            else:
                kind = "block"
                if "namespace" in stmt_tokens or (stmt_tokens[0] == "extern" and len(stmt_tokens) <= 3):
                    kind = "ns"
                elif stmt_tokens[0] in {"struct", "class", "union", "enum"} and "(" not in stmt_tokens:
                    kind = "class"
                elif cur_func == -1:
                    kind = "func"
                # Header is a barrier.
                if cur_func != -1:
                    flush_stmt_as("barrier", i + 1)
                else:
                    if kind == "func":
                        functions.append(Function(stmt_begin, i))
                        cur_func = len(functions) - 1
                    stmt_begin = -1
                    stmt_tokens = []
                    stmt_has_pp = False
                block_counter += 1
                stack.append((kind, block_counter))
                cur_block = block_counter
            prev_sig = tok
            i += 1
            continue
        elif tok.text == "}":
            if stack and stack[-1][0] == "expr":
                stack.pop()
                depth -= 1
                prev_sig = tok
                i += 1
                continue
            # Close block.
            if stmt_begin != -1 and stmt_begin != i:
                flush_stmt_as("barrier", i)
            stmt_begin = -1
            stmt_tokens = []
            kind, _ = stack.pop() if stack else ("ns", 0)
            if cur_func != -1:
                items.append(Item("barrier", i, i + 1, cur_block, cur_func, not non_runtime_now()))
            if kind == "func":
                functions[cur_func].body_end = i
                cur_func = -1
            cur_block = stack[-1][1] if stack else 0
            prev_sig = tok
            i += 1
            continue
        elif tok.text == ";" and depth == 0:
            # Include trailing comments on the same line.
            j = i + 1
            end = i + 1
            while j < n and tokens[j].kind in {"ws", "comment"}:
                if tokens[j].kind == "comment":
                    end = j + 1
                j += 1
            if cur_func != -1:
                flush_stmt_as("stmt", end)
            else:
                stmt_begin = -1
                stmt_tokens = []
                stmt_has_pp = False
            prev_sig = tok
            i = end
            continue
        prev_sig = tok
        i += 1

    return items, functions


# -----------------------------------------------------------------------------
# Statement Classification


@dataclass
class Call:
    lhs_decl: str | None  # Declaration type like 'PropertyRNA *', or None.
    lhs: str | None  # Assigned variable.
    lhs_prefix: str  # Other assignment like `ot->prop = ` in `ot->prop = prop = ...`.
    name: str  # Function name.
    args: list[str]  # Argument source text.
    trailing_comments: list[str]


def split_args(tokens: list[Token], text: str) -> list[str] | None:
    """Split tokens of an argument list (without outer parens) into argument source text."""
    args = []
    depth = 0
    begin = None
    end = None
    for tok in tokens:
        if tok.kind in {"ws", "nl"}:
            continue
        if tok.kind == "pp":
            return None
        if tok.text in {"(", "[", "{"}:
            depth += 1
        elif tok.text in {")", "]", "}"}:
            depth -= 1
        elif tok.text == "," and depth == 0:
            if begin is None:
                return None
            args.append(text[begin:end])
            begin = None
            continue
        if begin is None:
            begin = tok.start
        end = tok.end
    if begin is not None:
        args.append(text[begin:end])
    return args


def parse_call(tokens: list[Token], text: str) -> Call | None:
    """Parse statement of form `[Type *]var = func(args); // comments` or `func(args);`."""
    sig = [t for t in tokens if t.kind not in {"ws", "nl"}]
    trailing = []
    while sig and sig[-1].kind == "comment":
        trailing.insert(0, sig.pop().text)
    if any(t.kind == "comment" for t in sig):
        # Comments inside the statement, would be lost in reformatting.
        return None
    sig_nc = [t for t in sig if t.kind != "comment"]
    if len(sig_nc) < 4 or sig_nc[-1].text != ";" or sig_nc[-2].text != ")":
        return None

    lhs_decl = None
    lhs = None
    k = 0
    # Optional declaration and assignment.
    eq = next((idx for idx, t in enumerate(sig_nc) if t.text == "="), None)
    first_paren = next((idx for idx, t in enumerate(sig_nc) if t.text == "("), None)
    if eq is not None and first_paren is not None and eq < first_paren:
        left = sig_nc[:eq]
        if not left or left[-1].kind != "id":
            return None
        lhs = left[-1].text
        if len(left) == 3 and left[0].kind == "id" and left[1].text in {"->", "."}:
            # Member like `ot->prop`.
            lhs = "".join(t.text for t in left)
        elif len(left) > 1:
            decl = left[:-1]
            if not all(t.kind == "id" or t.text == "*" for t in decl):
                return None
            lhs_decl = " ".join(t.text for t in decl if t.text != "*") + " *" * sum(t.text == "*" for t in decl)
            lhs_decl = lhs_decl.replace(" *", " *").strip()
            if not lhs_decl.endswith("*"):
                return None
            lhs_decl = lhs_decl.replace(" * *", " **")
        k = eq + 1
    lhs_prefix = ""
    if lhs is not None and lhs_decl is None and k + 2 < len(sig_nc) and sig_nc[k].kind == "id" and \
            sig_nc[k + 1].text == "=":
        # Double assignment like `ot->prop = prop = ...`.
        lhs_prefix = lhs + " = "
        lhs = sig_nc[k].text
        k += 2
    elif lhs is not None and lhs_decl is None and "->" not in lhs and k + 4 < len(sig_nc) and \
            sig_nc[k].kind == "id" and sig_nc[k + 1].text in {"->", "."} and \
            sig_nc[k + 2].kind == "id" and sig_nc[k + 3].text == "=":
        # Double assignment like `prop = ot->prop = ...`.
        lhs_prefix = "".join(t.text for t in sig_nc[k:k + 3]) + " = "
        k += 4
    if k >= len(sig_nc) or sig_nc[k].kind != "id" or sig_nc[k + 1].text != "(":
        return None
    name = sig_nc[k].text
    # Arguments are between sig_nc[k + 1] and sig_nc[-2], must be balanced.
    open_idx = sig_nc[k + 1].start
    close_idx = sig_nc[-2].start
    depth = 0
    for t in sig_nc[k + 1:-1]:
        if t.text in {"(", "[", "{"}:
            depth += 1
        elif t.text in {")", "]", "}"}:
            depth -= 1
            if depth == 0 and t is not sig_nc[-2]:
                return None
    inner = [t for t in tokens if t.start > open_idx and t.end <= close_idx]
    args = split_args(inner, text)
    if args is None:
        return None
    return Call(lhs_decl, lhs, lhs_prefix, name, args, trailing)


# -----------------------------------------------------------------------------
# Conversion


def strip_ws(s: str) -> str:
    return re.sub(r"\s+", " ", s).strip()


def is_null(s: str) -> bool:
    return strip_ws(s) in {"nullptr", "NULL"}


def is_zero(s: str) -> bool:
    return strip_ws(s) in {"0", "false", "PropertyFlag(0)", "ParameterFlag(0)", "PROP_NONE"}


def number_value(s: str) -> float | None:
    s = strip_ws(s)
    neg = False
    if s.startswith("-"):
        neg = True
        s = s[1:].strip()
    s = re.sub(r"(?<=[0-9.])[fFuUlL]+$", "", s)
    try:
        v = float(int(s, 0)) if re.fullmatch(r"(0[xX][0-9a-fA-F]+|[0-9]+)", s) else float(s)
    except ValueError:
        return None
    return -v if neg else v


def same_value(a: str, b: str) -> bool:
    if strip_ws(a) == strip_ws(b):
        return True
    va = number_value(a)
    vb = number_value(b)
    return va is not None and vb is not None and va == vb


PROP_SUBTYPES = {
    "PROP_NONE", "PROP_FILEPATH", "PROP_DIRPATH", "PROP_FILENAME", "PROP_BYTESTRING", "PROP_PASSWORD",
    "PROP_PIXEL", "PROP_UNSIGNED", "PROP_PERCENTAGE", "PROP_FACTOR", "PROP_ANGLE", "PROP_TIME",
    "PROP_TIME_ABSOLUTE", "PROP_DISTANCE", "PROP_DISTANCE_CAMERA", "PROP_COLOR", "PROP_TRANSLATION",
    "PROP_DIRECTION", "PROP_VELOCITY", "PROP_ACCELERATION", "PROP_MATRIX", "PROP_EULER",
    "PROP_QUATERNION", "PROP_AXISANGLE", "PROP_XYZ", "PROP_XYZ_LENGTH", "PROP_COLOR_GAMMA",
    "PROP_COORDS", "PROP_LAYER", "PROP_LAYER_MEMBER", "PROP_POWER", "PROP_TEMPERATURE",
    "PROP_WAVELENGTH", "PROP_COLOR_TEMPERATURE", "PROP_FREQUENCY", "PROP_PIXEL_DIAMETER",
    "PROP_DISTANCE_DIAMETER", "PROP_MASS", "PROP_WAVELENGTH_UM",
}


def is_valid_subtype(expr: str) -> bool:
    """Subtypes are sometimes mistakenly passed property flags or types, leave those as is."""
    if "|" in expr:
        return False
    for name in re.findall(r"\bPROP_\w+", expr):
        if name not in PROP_SUBTYPES and not name.startswith("PROP_UNIT_"):
            return False
    return True


RE_CALLBACK = re.compile(r"void \(\*\w*\)\(([^()]*)\)")


def normalize_params(params: str) -> str:
    """Parameter types without names and comments, like `BlenderRNA*,StructRNA*`."""
    params = re.sub(r"/\*.*?\*/", "", params)
    result = []
    for param in params.split(","):
        param = param.strip()
        param = re.sub(r"\s*\b\w+$", "", param) if re.search(r"[*&]\s*\w+$", param) else param
        result.append(re.sub(r"\s+", "", param))
    return ",".join(result)


PROP_TYPES = {
    "PROP_BOOLEAN": "bool",
    "PROP_INT": "int",
    "PROP_FLOAT": "float",
    "PROP_STRING": "string",
    "PROP_ENUM": "enum",
    "PROP_POINTER": "pointer",
    "PROP_COLLECTION": "collection",
}


@dataclass
class Chain:
    kind: str  # 'prop', 'struct', 'func'.
    var: str | None  # Variable holding the result.
    decl: str | None  # Declaration type of `var` in creation statement.
    head: str  # Expression creating the chain, like `srna.add_int("x")`.
    container: str | None = None  # For properties, the struct or function variable.
    ptype: str | None = None  # Property type.
    container_kind: str | None = None  # 'struct' or 'func'.
    parts: list[str] = field(default_factory=list)  # Method calls and comment lines.
    items: list[int] = field(default_factory=list)  # Indices of merged items.
    # Tracked state for removing redundant calls.
    step: str | None = None
    precision: str | None = None
    soft: tuple[str, str] | None = None
    has_description: bool = False
    is_creation: bool = True
    update_func: bool = False
    notifier: bool = False
    lhs_prefix: str = ""


def fmt_args(args: list[str]) -> str:
    return ", ".join(args)


def strip_trailing_nulls(args: list[str], required: int) -> list[str]:
    args = list(args)
    while len(args) > required and is_null(args[-1]):
        args.pop()
    return args


# Methods with arguments passed on as is, the first argument (property) is removed.
SIMPLE_PROP_METHODS = {
    "RNA_def_property_flag": ("flag", None),
    "RNA_def_property_clear_flag": ("clear_flag", None),
    "RNA_def_property_override_flag": ("override_flag", None),
    "RNA_def_property_override_clear_flag": ("clear_override_flag", None),
    "RNA_def_property_tags": ("tags", None),
    "RNA_def_property_subtype": ("subtype", None),
    "RNA_def_property_translation_context": ("translation_context", None),
    "RNA_def_property_path_template_type": ("path_template_type", None),
    "RNA_def_property_deprecated": ("deprecated", None),
    "RNA_def_property_editable_func": ("editable_func", None),
    "RNA_def_property_editable_array_func": ("editable_array_func", None),
    "RNA_def_property_ui_name_func": ("ui_name_func", None),
    "RNA_def_property_ui_description_func": ("ui_description_func", None),
    "RNA_def_property_override_funcs": ("override_funcs", None),
    "RNA_def_property_array": ("array", {"bool", "int", "float"}),
    "RNA_def_property_multi_array": ("multi_array", {"int", "float"}),
    "RNA_def_property_range": ("range", {"int", "float"}),
    "RNA_def_property_ui_scale_type": ("scale_type", {"int", "float"}),
    "RNA_def_property_dynamic_array_funcs": ("dynamic_array_funcs", {"bool", "int", "float"}),
    "RNA_def_property_enum_items": ("items", {"enum"}),
    "RNA_def_property_enum_native_type": ("native_type", {"enum"}),
    "RNA_def_property_string_maxlength": ("maxlength", {"string"}),
    "RNA_def_property_string_search_func": ("search_func", {"string"}),
    "RNA_def_property_string_filepath_filter_func": ("filepath_filter_func", {"string"}),
    "RNA_def_property_struct_type": ("struct_type", {"pointer", "collection"}),
    "RNA_def_property_srna": ("srna", {"pointer", "collection"}),
    "RNA_def_property_boolean_default": ("default_value", {"bool"}),
    "RNA_def_property_int_default": ("default_value", {"int"}),
    "RNA_def_property_float_default": ("default_value", {"float"}),
    "RNA_def_property_enum_default": ("default_value", {"enum"}),
    "RNA_def_property_string_default": ("default_value", {"string"}),
    "RNA_def_property_boolean_array_default": ("array_default", {"bool"}),
    "RNA_def_property_int_array_default": ("array_default", {"int"}),
    "RNA_def_property_float_array_default": ("array_default", {"float"}),
    "RNA_def_property_flag_hide_from_ui_workaround": ("hide_from_ui_workaround", None),
    "RNA_def_property_string_search_func_runtime": ("search_func", {"string"}),
    "RNA_def_property_pointer_default_runtime": ("default_session_uid", {"pointer"}),
    "RNA_def_enum_funcs": ("items_func", {"enum"}),
    "RNA_def_property_boolean_default_func": ("default_func", {"bool"}),
    "RNA_def_property_int_default_func": ("default_func", {"int"}),
    "RNA_def_property_float_default_func": ("default_func", {"float"}),
    "RNA_def_property_enum_default_func": ("default_func", {"enum"}),
    "RNA_def_property_string_default_func": ("default_func", {"string"}),
}

# Callback functions: (method, property type, required argument count).
FUNCS_METHODS = {
    "RNA_def_property_boolean_funcs": ("bool", 1),
    "RNA_def_property_int_funcs": ("int", 1),
    "RNA_def_property_float_funcs": ("float", 1),
    "RNA_def_property_string_funcs": ("string", 1),
    "RNA_def_property_enum_funcs": ("enum", 1),
    "RNA_def_property_pointer_funcs": ("pointer", 1),
    "RNA_def_property_collection_funcs": ("collection", 4),
}

# Runtime callback functions: (property type, method).
FUNCS_RUNTIME_METHODS = {
    "RNA_def_property_boolean_funcs_runtime": ("bool", "funcs"),
    "RNA_def_property_boolean_array_funcs_runtime": ("bool", "array_funcs"),
    "RNA_def_property_int_funcs_runtime": ("int", "funcs"),
    "RNA_def_property_int_array_funcs_runtime": ("int", "array_funcs"),
    "RNA_def_property_float_funcs_runtime": ("float", "funcs"),
    "RNA_def_property_float_array_funcs_runtime": ("float", "array_funcs"),
    "RNA_def_property_enum_funcs_runtime": ("enum", "funcs"),
    "RNA_def_property_string_funcs_runtime": ("string", "funcs"),
    "RNA_def_property_pointer_funcs_runtime": ("pointer", "funcs"),
}

# Node property helpers returning builders, kept as is: (property type).
NODE_DEFS = {
    "RNA_def_node_enum": "enum",
    "RNA_def_node_boolean": "bool",
}

SDNA_METHODS = {
    "RNA_def_property_boolean_sdna": "bool",
    "RNA_def_property_int_sdna": "int",
    "RNA_def_property_float_sdna": "float",
    "RNA_def_property_string_sdna": "string",
    "RNA_def_property_enum_sdna": "enum",
    "RNA_def_property_pointer_sdna": "pointer",
}

SIMPLE_STRUCT_METHODS = {
    "RNA_def_struct_sdna": "sdna",
    "RNA_def_struct_sdna_from": "sdna_from",
    "RNA_def_struct_ui_icon": "icon",
    "RNA_def_struct_translation_context": "translation_context",
    "RNA_def_struct_flag": "flag",
    "RNA_def_struct_clear_flag": "clear_flag",
    "RNA_def_struct_property_tags": "property_tags",
    "RNA_def_struct_refine_func": "refine_func",
    "RNA_def_struct_path_func": "path_func",
    "RNA_def_struct_idprops_func": "idprops_func",
    "RNA_def_struct_system_idprops_func": "system_idprops_func",
    "RNA_def_struct_register_funcs": "register_funcs",
    "RNA_def_struct_path_func_runtime": "path_func",
}

# Property flags with side effects in RNA_def_property_flag/clear_flag that
# RNA_def_parameter_flags does not have.
SPECIAL_PROP_FLAGS = {"PROP_ID_REFCOUNT", "PROP_ENUM_FLAG", "PROP_PTR_NO_OWNERSHIP"}

# Compact definition functions: (type, subtype).
COMPACT_DEFS = {
    "RNA_def_boolean": ("bool", None),
    "RNA_def_boolean_array": ("bool", None),
    "RNA_def_boolean_layer": ("bool", "PROP_LAYER"),
    "RNA_def_boolean_layer_member": ("bool", "PROP_LAYER_MEMBER"),
    "RNA_def_boolean_vector": ("bool", "PROP_XYZ"),
    "RNA_def_int": ("int", None),
    "RNA_def_int_vector": ("int", "PROP_XYZ"),
    "RNA_def_int_array": ("int", None),
    "RNA_def_float": ("float", None),
    "RNA_def_float_vector": ("float", "PROP_XYZ"),
    "RNA_def_float_vector_xyz": ("float", "PROP_XYZ_LENGTH"),
    "RNA_def_float_color": ("float", "PROP_COLOR"),
    "RNA_def_float_matrix": ("float", "PROP_MATRIX"),
    "RNA_def_float_translation": ("float", "PROP_TRANSLATION"),
    "RNA_def_float_rotation": ("float", None),
    "RNA_def_float_distance": ("float", "PROP_DISTANCE"),
    "RNA_def_float_array": ("float", None),
    "RNA_def_float_percentage": ("float", "PROP_PERCENTAGE"),
    "RNA_def_float_factor": ("float", "PROP_FACTOR"),
    "RNA_def_string": ("string", None),
    "RNA_def_string_file_path": ("string", "PROP_FILEPATH"),
    "RNA_def_string_dir_path": ("string", "PROP_DIRPATH"),
    "RNA_def_string_file_name": ("string", "PROP_FILENAME"),
    "RNA_def_enum": ("enum", None),
    "RNA_def_enum_flag": ("enum", None),
    "RNA_def_pointer": ("pointer", None),
    "RNA_def_collection": ("collection", None),
    "RNA_def_collection_runtime": ("collection", None),
    "RNA_def_pointer_runtime": ("pointer", None),
}

# Member expressions used as struct to define properties in, like `ot->srna`.
RE_MEMBER_SRNA = re.compile(r"^\w+->srna$")


class Converter:
    def __init__(self, text: str, filepath: str, runtime: bool = False):
        self.text = text
        self.filepath = filepath
        self.runtime = runtime
        self.tokens = tokenize(text)
        self.items, self.functions = parse_items(self.tokens)
        self.dead = find_dead_tokens(self.tokens)
        # Per function: variable name -> 'struct' / 'func' for variables that are builders.
        self.builder_vars: dict[int, dict[str, str]] = {}
        # Per function: variable name -> type for StructRNA/FunctionRNA variables.
        self.var_types: dict[int, dict[str, str]] = {}
        self.chains: list[Chain] = []
        # Functions with all StructRNA parameters changed to builders.
        self.forced_funcs: set[int] = set()
        self.stats: dict[str, int] = {}
        self.unconverted: list[tuple[int, str]] = []
        # Per function: member expression like `ot->srna` replaced by local `srna` builder.
        self.member_srna: dict[int, str] = {}
        # Functions where member expressions can't be replaced.
        self.member_srna_blocked: set[int] = set()

    def stat(self, key: str):
        self.stats[key] = self.stats.get(key, 0) + 1

    def item_text(self, item: Item) -> str:
        return self.text[self.tokens[item.tok_begin].start:self.tokens[item.tok_end - 1].end]

    def item_call(self, item: Item) -> Call | None:
        if item.kind != "stmt" or item.has_pp:
            return None
        return parse_call(self.tokens[item.tok_begin:item.tok_end], self.text)

    # -------------------------------------------------------------------------
    # Variable types

    def find_var_types(self):
        """Find StructRNA / FunctionRNA variables declared in each function (locals and params)."""
        # Callbacks taking a struct, like node definitions. All functions matching the callback
        # signature are changed to take a builder, so they can still be used as callbacks.
        callback_sigs = {normalize_params(m.group(1)) for m in RE_CALLBACK.finditer(self.text)
                         if "StructRNA" in m.group(1)}
        for func_index, func in enumerate(self.functions):
            types: dict[str, str] = {}
            begin = func.header_begin
            end = func.body_end
            toks = self.tokens
            for i in range(begin, end):
                t = toks[i]
                if t.kind == "id" and t.text in {"StructRNA", "FunctionRNA"}:
                    # Skip `const StructRNA *`, only plain pointers can become builders.
                    j = self.next_sig(i)
                    if j is None or toks[j].text != "*":
                        continue
                    k = self.next_sig(j)
                    if k is None or toks[k].kind != "id":
                        continue
                    p = self.prev_sig(i)
                    if p is not None and toks[p].text in {"const", "::", "<", "struct"}:
                        continue
                    after = self.next_sig(k)
                    if after is None or toks[after].text not in {";", "=", ",", ")"}:
                        continue
                    types[toks[k].text] = "struct" if t.text == "StructRNA" else "func"
            # Struct reference parameters of lambdas in the body.
            for i in range(func.body_begin, func.body_end):
                name = _lambda_structref_param(toks, i)
                if name:
                    types[name] = "structref"
            # Property parameters, for helpers like `RNA_def_property_srna(cprop, "...")`.
            # And struct reference parameters, used like `RNA_def_boolean(&srna, ...)`.
            for i in range(begin, func.body_begin):
                t = toks[i]
                if t.kind == "id" and t.text == "StructRNA":
                    j = self.next_sig(i)
                    k = self.next_sig(j) if j is not None else None
                    p = self.prev_sig(i)
                    if j is not None and toks[j].text == "&" and k is not None and \
                            toks[k].kind == "id" and (p is None or toks[p].text != "const"):
                        types[toks[k].text] = "structref"
                if t.kind == "id" and t.text == "PropertyRNA":
                    j = self.next_sig(i)
                    k = self.next_sig(j) if j is not None else None
                    if j is not None and toks[j].text == "*" and k is not None and toks[k].kind == "id":
                        after = self.next_sig(k)
                        if after is not None and toks[after].text in {",", ")"}:
                            types[toks[k].text] = "cprop"
            self.var_types[func_index] = types
            self.builder_vars[func_index] = {}
            header = "".join(t.text for t in toks[begin:func.body_begin] if t.kind != "comment")
            m = re.search(r"\(([^()]*)\)\s*$", header)
            if m and normalize_params(m.group(1)) in callback_sigs:
                self.forced_funcs.add(func_index)
                for name in re.findall(r"\bStructRNA\s*\*\s*(\w+)", m.group(1)):
                    self.builder_vars[func_index][name] = "struct"

    def next_sig(self, i: int) -> int | None:
        i += 1
        while i < len(self.tokens):
            if _is_sig(self.tokens[i]):
                return i
            i += 1
        return None

    def prev_sig(self, i: int) -> int | None:
        i -= 1
        while i >= 0:
            if _is_sig(self.tokens[i]):
                return i
            i -= 1
        return None

    # -------------------------------------------------------------------------
    # Creation

    def container_kind(self, func_index: int, name: str) -> str | None:
        name = strip_ws(name)
        if RE_MEMBER_SRNA.match(name):
            return "struct" if self.member_srna_ok(func_index, name) else None
        if name.startswith("&"):
            return "struct" if self.var_types[func_index].get(name[1:]) == "structref" else None
        if name in self.builder_vars[func_index]:
            return self.builder_vars[func_index][name]
        return self.var_types[func_index].get(name)

    def member_srna_ok(self, func_index: int, name: str) -> bool:
        """Can member expression `name` be replaced by a local `srna` builder in the function?"""
        if not self.runtime or func_index in self.member_srna_blocked:
            return False
        if func_index in self.member_srna:
            return self.member_srna[func_index] == name
        func = self.functions[func_index]
        toks = self.tokens
        body = [i for i in range(func.body_begin, func.body_end) if _is_sig(toks[i])]
        member = name.split("->")
        for n, i in enumerate(body):
            # Name conflict with existing variable.
            if toks[i].kind == "id" and toks[i].text == "srna" and \
                    not (n > 0 and toks[body[n - 1]].text in {"->", "."}):
                self.member_srna_blocked.add(func_index)
                return False
            # Member assigned in the function.
            if n + 3 < len(body) and toks[i].text == member[0] and toks[body[n + 1]].text == "->" and \
                    toks[body[n + 2]].text == member[1] and toks[body[n + 3]].text == "=":
                self.member_srna_blocked.add(func_index)
                return False
        return True

    def container_expr(self, func_index: int, name: str) -> str:
        """Expression to use for the container in builder calls."""
        name = strip_ws(name)
        if RE_MEMBER_SRNA.match(name):
            return "srna"
        if name.startswith("&"):
            return name[1:]
        return name

    def use_builder_var(self, func_index: int, name: str):
        name = strip_ws(name)
        if RE_MEMBER_SRNA.match(name):
            self.member_srna[func_index] = name
            return
        if name.startswith("&"):
            self.builder_vars[func_index][name[1:]] = "structref"
            return
        kind = self.container_kind(func_index, name)
        assert kind is not None
        self.builder_vars[func_index][name] = kind

    def create_chain(self, call: Call, func_index: int) -> Chain | None:
        name = call.name
        args = call.args

        if name == "RNA_def_struct" and len(args) == 3:
            if call.lhs is None or self.container_kind(func_index, call.lhs) != "struct":
                return None
            head_args = [args[0], args[1]] if is_null(args[2]) else args
            chain = Chain("struct", call.lhs, call.lhs_decl, f"rna::add_struct({fmt_args(head_args)})")
            self.use_builder_var(func_index, call.lhs)
            return chain

        if name == "RNA_def_function" and len(args) == 3:
            container = strip_ws(args[0])
            if self.container_kind(func_index, container) != "struct" or RE_MEMBER_SRNA.match(container):
                return None
            if call.lhs is not None and self.container_kind(func_index, call.lhs) != "func":
                return None
            self.use_builder_var(func_index, container)
            if call.lhs is not None:
                self.use_builder_var(func_index, call.lhs)
            head_args = [args[1]] if is_null(args[2]) else [args[1], args[2]]
            return Chain("func", call.lhs, call.lhs_decl,
                         f"{container}.add_function({fmt_args(head_args)})")

        if call.lhs is not None and call.lhs_decl not in {None, "PropertyRNA *"}:
            return None

        if name in NODE_DEFS and args:
            # Keep the helper call, only modifiers are chained.
            if call.lhs is not None and "->" in call.lhs:
                return None
            chain = Chain("prop", call.lhs, call.lhs_decl, f"{name}({fmt_args(args)})",
                          None, NODE_DEFS[name], None)
            chain.has_description = True
            self.init_state(chain)
            chain.step = chain.precision = None
            return chain

        if name == "RNA_def_property" and len(args) == 4:
            container = strip_ws(args[0])
            ckind = self.container_kind(func_index, container)
            ptype = PROP_TYPES.get(strip_ws(args[2]))
            if ckind not in {"struct", "func"} or ptype is None:
                return None
            self.use_builder_var(func_index, container)
            container = self.container_expr(func_index, container)
            subtype = strip_ws(args[3])
            if subtype != "PROP_BOOLEAN" and not is_valid_subtype(subtype):
                self.stat("invalid_subtype")
                return None
            # PROP_BOOLEAN is sometimes used by mistake, it has the same value as PROP_NONE.
            head_args = [args[1]] if subtype in {"PROP_NONE", "PROP_BOOLEAN"} else [args[1], args[3]]
            if subtype.startswith("PROP_UNIT_"):
                head_args[1] = f"PropertySubType({subtype})"
            chain = Chain("prop", call.lhs, call.lhs_decl, f"{container}.add_{ptype}({fmt_args(head_args)})",
                          container, ptype, ckind)
            self.init_state(chain)
            return chain

        if name in COMPACT_DEFS:
            container = strip_ws(args[0])
            ckind = self.container_kind(func_index, container)
            if ckind not in {"struct", "func"}:
                return None
            ptype, subtype = COMPACT_DEFS[name]
            parts = self.compact_parts(name, args, ptype)
            if parts is None:
                return None
            if name == "RNA_def_float_rotation":
                length = number_value(args[2])
                if length is None:
                    return None
                subtype = "PROP_EULER" if length >= 3 else "PROP_ANGLE"
            self.use_builder_var(func_index, container)
            container = self.container_expr(func_index, container)
            head_args = [args[1]] if subtype is None else [args[1], subtype]
            chain = Chain("prop", call.lhs, call.lhs_decl, f"{container}.add_{ptype}({fmt_args(head_args)})",
                          container, ptype, ckind)
            self.init_state(chain)
            chain.has_description = True
            chain.parts = parts[0]
            chain.step, chain.precision, chain.soft = parts[1]
            return chain

        return None

    def init_state(self, chain: Chain):
        if chain.ptype == "float":
            chain.step = "10"
            chain.precision = "3"
        elif chain.ptype == "int":
            chain.step = "1"

    def compact_parts(self, name: str, args: list[str], ptype: str):
        """Methods for compact definition functions, matching their implementation in rna_define.cc."""
        parts = []
        state = (None, None, None)

        def label_description(ui_name, ui_description):
            parts.append(f".label({ui_name})")
            if strip_ws(ui_description) != '""':
                parts.append(f".description({ui_description})")

        if name == "RNA_def_boolean":
            if len(args) != 5:
                return None
            label_description(args[3], args[4])
            if not is_zero(args[2]):
                parts.append(f".default_value({args[2]})")
            return parts, state

        if name in {"RNA_def_boolean_array", "RNA_def_boolean_layer",
                    "RNA_def_boolean_layer_member", "RNA_def_boolean_vector"}:
            if len(args) != 6:
                return None
            if not is_zero(args[2]):
                parts.append(f".array({args[2]})")
            label_description(args[4], args[5])
            if not is_null(args[3]):
                parts.append(f".array_default({args[3]})")
            return parts, state

        if name in {"RNA_def_int", "RNA_def_float", "RNA_def_float_distance",
                    "RNA_def_float_percentage", "RNA_def_float_factor"}:
            if len(args) != 9:
                return None
            default, hardmin, hardmax, ui_name, ui_description, softmin, softmax = args[2:9]
            label_description(ui_name, ui_description)
            if not (is_zero(default) or number_value(default) == 0.0):
                parts.append(f".default_value({default})")
            return self.range_parts(parts, ptype, hardmin, hardmax, softmin, softmax, name)

        if name in {"RNA_def_int_vector", "RNA_def_int_array", "RNA_def_float_vector",
                    "RNA_def_float_vector_xyz", "RNA_def_float_color", "RNA_def_float_translation",
                    "RNA_def_float_rotation", "RNA_def_float_array"}:
            if len(args) != 10:
                return None
            length, default, hardmin, hardmax, ui_name, ui_description, softmin, softmax = args[2:10]
            if not is_zero(length):
                parts.append(f".array({length})")
            elif name == "RNA_def_float_rotation" and not is_null(default):
                return None
            label_description(ui_name, ui_description)
            if not is_null(default):
                parts.append(f".array_default({default})")
            return self.range_parts(parts, ptype, hardmin, hardmax, softmin, softmax, name)

        if name == "RNA_def_float_matrix":
            if len(args) != 11:
                return None
            rows, columns, default, hardmin, hardmax, ui_name, ui_description, softmin, softmax = args[2:11]
            parts.append(f".multi_array({{{rows}, {columns}}})")
            label_description(ui_name, ui_description)
            if not is_null(default):
                parts.append(f".array_default({default})")
            return self.range_parts(parts, ptype, hardmin, hardmax, softmin, softmax, name)

        if name in {"RNA_def_string", "RNA_def_string_file_path", "RNA_def_string_dir_path",
                    "RNA_def_string_file_name"}:
            if len(args) != 6:
                return None
            default, maxlen, ui_name, ui_description = args[2:6]
            label_description(ui_name, ui_description)
            if not is_zero(maxlen):
                parts.append(f".maxlength({maxlen})")
            if not is_null(default):
                parts.append(f".default_value({default})")
            return parts, state

        if name in {"RNA_def_enum", "RNA_def_enum_flag"}:
            if len(args) != 6:
                return None
            items, default, ui_name, ui_description = args[2:6]
            if is_null(items):
                return None
            if name == "RNA_def_enum_flag":
                parts.append(".flag(PROP_ENUM_FLAG)")
            label_description(ui_name, ui_description)
            parts.append(f".items({items})")
            if not is_zero(default):
                parts.append(f".default_value({default})")
            return parts, state

        if name in {"RNA_def_pointer", "RNA_def_collection", "RNA_def_collection_runtime",
                    "RNA_def_pointer_runtime"}:
            if len(args) != 5:
                return None
            parts.append(f".struct_type({args[2]})")
            label_description(args[3], args[4])
            return parts, state

        return None

    def range_parts(self, parts, ptype, hardmin, hardmax, softmin, softmax, name):
        soft = None
        if not same_value(hardmin, hardmax):
            parts.append(f".range({hardmin}, {hardmax})")
            soft = (hardmin, hardmax)
        if soft is None or not (same_value(soft[0], softmin) and same_value(soft[1], softmax)):
            parts.append(f".soft_range({softmin}, {softmax})")
        soft = (softmin, softmax)

        step = "1"
        precision = "3" if ptype == "float" else None
        if name == "RNA_def_float_rotation":
            step = "10"
        if name == "RNA_def_float_translation":
            precision = "RNA_TRANSLATION_PREC_DEFAULT"

        initial_step = "10" if ptype == "float" else "1"
        if not same_value(step, initial_step):
            parts.append(f".step({step})")
        if ptype == "float" and precision != "3":
            parts.append(f".precision({precision})")
        return parts, (step, precision, soft)

    # -------------------------------------------------------------------------
    # Modifiers

    def modifier_target(self, call: Call) -> str | None:
        """Variable modified by the call."""
        name = call.name
        args = call.args
        if not args:
            return None
        if name in {"RNA_def_function_return", "RNA_def_function_output",
                    "RNA_def_struct_name_property"}:
            return strip_ws(args[1]) if len(args) >= 2 else None
        if name == "RNA_def_struct_nested":
            return strip_ws(args[1]) if len(args) == 3 else None
        if name == "RNA_def_property_struct_runtime":
            return strip_ws(args[1]) if len(args) == 3 else None
        if name.startswith(("RNA_def_property_", "RNA_def_parameter_", "RNA_def_struct_",
                            "RNA_def_function_")) or name == "RNA_def_enum_funcs":
            return strip_ws(args[0])
        return None

    def prop_modifier_parts(self, chain: Chain, call: Call) -> list[str] | None:
        name = call.name
        args = call.args[1:]
        ptype = chain.ptype

        if name in SIMPLE_PROP_METHODS:
            method, types = SIMPLE_PROP_METHODS[name]
            if types is not None and ptype not in types:
                return None
            if method in {"flag", "clear_flag"} and name.endswith(("_flag", "_clear_flag")):
                pass
            if method == "range":
                chain.soft = (args[0], args[1])
            if method == "multi_array" and len(args) == 2:
                pass
            return [f".{method}({fmt_args(args)})"]

        if name == "RNA_def_property_ui_text":
            if len(args) != 2:
                return None
            parts = [f".label({args[0]})"]
            if not (strip_ws(args[1]) == '""' and not chain.has_description):
                parts.append(f".description({args[1]})")
            chain.has_description = True
            return parts

        if name == "RNA_def_property_ui_icon":
            if len(args) != 2:
                return None
            if is_zero(args[1]):
                return [f".icon({args[0]})"]
            return [f".icon({fmt_args(args)})"]

        if name == "RNA_def_property_ui_range":
            if len(args) != 4 or ptype not in {"int", "float"}:
                return None
            softmin, softmax, step, precision = args
            parts = []
            if chain.soft is None or not (same_value(chain.soft[0], softmin) and
                                          same_value(chain.soft[1], softmax)):
                parts.append(f".soft_range({softmin}, {softmax})")
            chain.soft = (softmin, softmax)
            if chain.step is None or not same_value(chain.step, step):
                # Step is only stored, so drop an earlier one it overrides.
                prev = next((i for i in range(len(chain.parts) - 1, -1, -1)
                             if chain.parts[i].startswith(".step(")), None)
                if prev is not None:
                    del chain.parts[prev]
                parts.append(f".step({step})")
            chain.step = step
            if ptype == "float":
                if chain.precision is None or not same_value(chain.precision, precision):
                    parts.append(f".precision({precision})")
                chain.precision = precision
            return parts

        if name == "RNA_def_property_update":
            if len(args) != 2:
                return None
            noteflag, func = args
            if is_null(func):
                return [f".update({noteflag})"]
            if is_zero(noteflag):
                return [f".update({func})"]
            return [f".update({noteflag}, {func})"]

        if name in SDNA_METHODS:
            if SDNA_METHODS[name] != ptype:
                return None
            if ptype == "bool":
                if len(args) != 3:
                    return None
                member_args = [args[1]] if is_zero(args[2]) else [args[1], args[2]]
            else:
                if len(args) != 2:
                    return None
                member_args = [args[1]]
            if is_null(args[0]):
                return [f".sdna({fmt_args(member_args)})"]
            return [f".sdna_struct({fmt_args([args[0]] + member_args)})"]

        if name == "RNA_def_property_boolean_negative_sdna":
            if ptype != "bool" or len(args) != 3:
                return None
            member_args = [args[1]] if is_zero(args[2]) else [args[1], args[2]]
            if is_null(args[0]):
                return [f".sdna_negative({fmt_args(member_args)})"]
            return [f".sdna_negative_struct({fmt_args([args[0]] + member_args)})"]

        if name == "RNA_def_property_boolean_bitset_array_sdna":
            if ptype != "bool" or len(args) != 4 or not is_null(args[0]):
                return None
            return [f".sdna_bitset_array({fmt_args(args[1:])})"]

        if name == "RNA_def_property_enum_bitflag_sdna":
            if ptype != "enum" or len(args) != 2 or not is_null(args[0]):
                return None
            return [f".sdna_bitflag({args[1]})"]

        if name == "RNA_def_property_collection_sdna":
            if ptype != "collection" or len(args) != 3 or not is_null(args[0]):
                return None
            member_args = [args[1]] if is_null(args[2]) else [args[1], args[2]]
            return [f".sdna({fmt_args(member_args)})"]

        if name in FUNCS_RUNTIME_METHODS:
            ftype, method = FUNCS_RUNTIME_METHODS[name]
            if ftype != ptype or all(is_null(arg) for arg in args):
                return None
            return [f".{method}({fmt_args(strip_trailing_nulls(args, 1))})"]

        if name in {"RNA_def_property_update_runtime",
                    "RNA_def_property_update_runtime_with_context_and_property"}:
            if len(args) != 1:
                return None
            # Combine with notifier.
            for n, part in enumerate(chain.parts):
                m = re.fullmatch(r"\.update\(([^,()]+)\)", part)
                if m and name == "RNA_def_property_update_runtime" and not chain.update_func:
                    chain.parts[n] = f".update({m.group(1)}, {args[0]})"
                    chain.update_func = True
                    return []
            chain.update_func = True
            return [f".update({args[0]})"]

        if name == "RNA_def_property_update_notifier":
            if len(args) != 1 or chain.notifier:
                return None
            chain.notifier = True
            for n, part in enumerate(chain.parts):
                m = re.fullmatch(r"\.update\(([^,()]+)\)", part)
                if m and chain.update_func:
                    chain.parts[n] = f".update({args[0]}, {m.group(1)})"
                    return []
            return [f".update({args[0]})"]

        if name == "RNA_def_property_struct_runtime":
            if ptype not in {"pointer", "collection"} or len(call.args) != 3 or \
                    chain.container is None or \
                    self.container_expr(0, call.args[0]) != chain.container:
                return None
            return [f".struct_type({call.args[2]})"]

        if name in FUNCS_METHODS:
            ftype, required = FUNCS_METHODS[name]
            if ftype != ptype:
                return None
            if all(is_null(arg) for arg in args):
                # Does nothing.
                return []
            return [f".funcs({fmt_args(strip_trailing_nulls(args, required))})"]

        if name in {"RNA_def_parameter_flags", "RNA_def_parameter_clear_flags"}:
            if len(args) != 2:
                return None
            prop_flag, param_flag = args
            clear = name == "RNA_def_parameter_clear_flags"
            parts = []
            if not is_zero(prop_flag):
                if any(f in prop_flag for f in SPECIAL_PROP_FLAGS):
                    return None
                parts.append(f".{'clear_flag' if clear else 'flag'}({prop_flag})")
            if not is_zero(param_flag):
                parts.append(f".{'clear_parameter_flag' if clear else 'parameter_flag'}({param_flag})")
            return parts

        if name in {"RNA_def_function_return", "RNA_def_function_output"}:
            if len(call.args) != 2 or chain.container_kind != "func" or \
                    strip_ws(call.args[0]) != chain.container:
                return None
            return [".function_return()" if name == "RNA_def_function_return" else ".function_output()"]

        if name == "RNA_def_struct_name_property":
            if ptype != "string" or chain.container_kind != "struct" or \
                    strip_ws(call.args[0]) != chain.container:
                return None
            if len(call.args) == 2:
                return [".name_property()"]
            if len(call.args) == 3:
                return [f".name_property({call.args[2]})"]
            return None

        return None

    def struct_modifier_parts(self, chain: Chain, call: Call) -> list[str] | None:
        name = call.name
        args = call.args
        if name == "RNA_def_struct_ui_text":
            if len(args) != 3:
                return None
            parts = [f".label({args[1]})"]
            if strip_ws(args[2]) != '""' or chain.has_description:
                parts.append(f".description({args[2]})")
            chain.has_description = True
            return parts
        if name == "RNA_def_struct_nested":
            return [f".nested({args[0]}, {args[2]})"]
        if name in SIMPLE_STRUCT_METHODS:
            return [f".{SIMPLE_STRUCT_METHODS[name]}({fmt_args(args[1:])})"]
        return None

    def func_modifier_parts(self, chain: Chain, call: Call) -> list[str] | None:
        name = call.name
        args = call.args
        if name == "RNA_def_function_ui_description" and len(args) == 2:
            return [f".description({args[1]})"]
        if name == "RNA_def_function_flag" and len(args) == 2:
            return [f".flag({args[1]})"]
        return None

    def modifier_parts(self, chain: Chain, call: Call) -> list[str] | None:
        if chain.kind == "prop":
            return self.prop_modifier_parts(chain, call)
        if chain.kind == "struct":
            return self.struct_modifier_parts(chain, call)
        return self.func_modifier_parts(chain, call)

    def modifier_chain(self, call: Call, func_index: int) -> Chain | None:
        """Chain starting with a modifier on an existing struct or function variable."""
        target = self.modifier_target(call)
        if target is None:
            return None
        kind = self.container_kind(func_index, target)
        if kind is None:
            return None
        if kind == "cprop":
            # Property parameter of helper functions, like `RNA_def_property_srna(cprop, "...")`.
            if call.name != "RNA_def_property_srna":
                return None
            chain = Chain("prop", target, None, target, is_creation=False, ptype="collection")
            chain.has_description = True
            parts = self.modifier_parts(chain, call)
            if parts is None:
                return None
            self.use_builder_var(func_index, target)
            chain.parts = parts
            return chain
        if kind == "struct" and not (call.name.startswith("RNA_def_struct_") and
                                     call.name != "RNA_def_struct_name_property"):
            return None
        if kind == "func" and not call.name.startswith("RNA_def_function_"):
            return None
        if call.name in {"RNA_def_function_return", "RNA_def_function_output"}:
            return None
        chain = Chain(kind, target, None, self.container_expr(func_index, target), is_creation=False)
        chain.has_description = True
        parts = self.modifier_parts(chain, call)
        if parts is None:
            return None
        self.use_builder_var(func_index, target)
        chain.container = chain.head
        chain.parts = parts
        return chain

    def nested_return_chain(self, call: Call, func_index: int) -> Chain | None:
        """Like `RNA_def_function_return(func, RNA_def_boolean(func, ...))`."""
        if call.name not in {"RNA_def_function_return", "RNA_def_function_output"} or len(call.args) != 2:
            return None
        inner_text = call.args[1] + ";"
        inner = parse_call(tokenize(inner_text), inner_text)
        if inner is None or inner.lhs is not None or not inner.args or \
                strip_ws(inner.args[0]) != strip_ws(call.args[0]):
            return None
        chain = self.create_chain(inner, func_index)
        if chain is None or chain.kind != "prop" or chain.container_kind != "func":
            return None
        chain.parts.append(".function_return()" if call.name == "RNA_def_function_return" else
                           ".function_output()")
        return chain

    # -------------------------------------------------------------------------
    # Main conversion

    def convert_runs(self):
        self.find_var_types()

        items = self.items
        open_chain: Chain | None = None
        pending: list[int] = []  # Comment and blank items after the open chain.

        def close():
            nonlocal open_chain, pending
            if open_chain is not None and (open_chain.parts or open_chain.is_creation):
                self.chains.append(open_chain)
            open_chain = None
            pending = []

        prev_block = None
        for index, item in enumerate(items):
            skip = (item.runtime and not self.runtime) or \
                (self.runtime and item.tok_begin in self.dead)
            if item.block != prev_block or item.func == -1 or skip:
                close()
                prev_block = item.block
            if item.func == -1 or skip:
                continue

            if item.kind in {"comment", "blank"}:
                if open_chain is not None:
                    pending.append(index)
                continue
            if item.kind == "barrier":
                close()
                continue

            call = self.item_call(item)
            if call is None:
                close()
                continue

            # Continue open chain.
            if open_chain is not None and open_chain.var is not None and \
                    self.modifier_target(call) == open_chain.var and call.lhs is None:
                parts = self.modifier_parts(open_chain, call)
                if parts is not None:
                    for p in pending:
                        if items[p].kind == "comment":
                            open_chain.parts.append(self.item_text(items[p]))
                        open_chain.items.append(p)
                    pending = []
                    open_chain.parts.extend(parts)
                    open_chain.parts.extend(call.trailing_comments)
                    open_chain.items.append(index)
                    continue
                else:
                    self.unconverted.append((index, "modifier"))

            close()

            chain = self.create_chain(call, item.func)
            if chain is None and call.lhs is None:
                chain = self.modifier_chain(call, item.func)
            if chain is None and call.lhs is None:
                chain = self.nested_return_chain(call, item.func)
            if chain is not None:
                if call.lhs_prefix:
                    if not chain.is_creation:
                        close()
                        self.unconverted.append((index, "start"))
                        continue
                    chain.lhs_prefix = call.lhs_prefix
                chain.parts.extend(call.trailing_comments)
                chain.items.append(index)
                open_chain = chain
            elif call.name.startswith("RNA_def_"):
                self.unconverted.append((index, "start"))
        close()

    def line_indent(self, tok_index: int) -> str:
        start = self.tokens[tok_index].start
        line_begin = self.text.rfind("\n", 0, start) + 1
        prefix = self.text[line_begin:start]
        return prefix if prefix.strip() == "" else re.match(r"\s*", prefix).group(0)

    def var_read_after(self, chain: Chain, consumed: list[tuple[int, int]]) -> bool:
        """Is the variable assigned by the chain read after it?"""
        var = chain.var
        last_item = self.items[chain.items[-1]]
        func = self.functions[last_item.func]
        block_depth = 0
        pp_depth = 0
        i = last_item.tok_end
        ci = 0
        consumed = sorted(consumed)
        skip_dead = last_item.tok_begin not in self.dead
        decl_levels = None if chain.decl else self.decl_levels(chain)
        while i < func.body_end:
            if skip_dead and i in self.dead:
                i += 1
                continue
            while ci < len(consumed) and consumed[ci][1] <= i:
                ci += 1
            if ci < len(consumed) and consumed[ci][0] <= i < consumed[ci][1]:
                i = consumed[ci][1]
                continue
            t = self.tokens[i]
            if t.kind == "pp":
                if re.match(r"#\s*if", t.text):
                    pp_depth += 1
                elif re.match(r"#\s*(else|elif|endif)", t.text):
                    pp_depth += 1
            elif t.text == "{":
                block_depth += 1
            elif t.text == "}":
                block_depth -= 1
                if block_depth < 0:
                    if chain.decl or (decl_levels is not None and block_depth < -decl_levels):
                        # End of variable scope.
                        return False
                    if decl_levels is not None:
                        i += 1
                        continue
                    # Left the block, any later use may refer to this value.
                    block_depth = -1000
            elif t.kind == "id" and t.text == var and not self.is_member(i):
                p = self.prev_sig(i)
                nx = self.next_sig(i)
                at_stmt_start = p is None or self.tokens[p].text in {";", "{", "}", ":", "="} or \
                    self.tokens[p].kind == "pp"
                if at_stmt_start and nx is not None and self.tokens[nx].text == "=":
                    if block_depth == 0 and pp_depth == 0:
                        return False
                    # Assigned in another block, a later use may still read this value.
                    i += 1
                    continue
                return True
            elif t.kind == "pp" and re.search(r"\b" + var + r"\b", t.text):
                return True
            i += 1
        return False

    def decl_levels(self, chain: Chain) -> int | None:
        """Number of blocks the variable declaration is outside the chain block, if found."""
        first_item = self.items[chain.items[0]]
        func = self.functions[first_item.func]
        depth = 0
        for i in range(first_item.tok_begin - 1, func.body_begin, -1):
            t = self.tokens[i]
            if t.text == "}":
                depth += 1
            elif t.text == "{":
                depth -= 1
            elif depth <= 0 and t.kind == "id" and t.text == chain.var:
                p = self.prev_sig(i)
                if p is not None and self.tokens[p].text == "*":
                    pp = self.prev_sig(p)
                    if pp is not None and self.tokens[pp].kind == "id" and \
                            self.tokens[pp].text.endswith("RNA"):
                        return -depth
        return None

    def is_member(self, i: int) -> bool:
        """Is the identifier a member access like `ot->prop`?"""
        p = self.prev_sig(i)
        return p is not None and self.tokens[p].text in {"->", ".", "::"}

    def var_referenced_after(self, chain: Chain, skip: list[tuple[int, int]]) -> bool:
        last_item = self.items[chain.items[-1]]
        func = self.functions[last_item.func]
        skip_dead = last_item.tok_begin not in self.dead
        depth = 0
        for i in range(last_item.tok_end, func.body_end):
            if skip_dead and i in self.dead:
                continue
            t = self.tokens[i]
            # Stop at the end of the scope of the declaration.
            if t.text == "{":
                depth += 1
            elif t.text == "}":
                depth -= 1
                if depth < 0:
                    return False
            if not (t.kind == "id" and t.text == chain.var and not self.is_member(i)) and \
                    not (t.kind == "pp" and re.search(r"\b" + chain.var + r"\b", t.text)):
                continue
            if not any(begin <= i < end for begin, end in skip):
                return True
        return False

    def generate(self) -> str:
        self.convert_runs()

        # Token ranges of statements merged into chains, excluding the first statement.
        consumed = []
        for chain in self.chains:
            for idx in chain.items[1:]:
                consumed.append((self.items[idx].tok_begin, self.items[idx].tok_end))

        # Decide which chains keep assigning their variable.
        keep_vars = {}
        for chain in self.chains:
            if chain.var is not None and not chain.is_creation:
                keep_vars[id(chain)] = False
            elif chain.var is not None and not re.fullmatch(r"\w+", chain.var):
                keep_vars[id(chain)] = True
            elif chain.kind == "prop" and chain.var is not None:
                keep_vars[id(chain)] = self.var_read_after(chain, consumed)
            else:
                keep_vars[id(chain)] = chain.var is not None and chain.is_creation
        # Declarations must be kept if the variable is assigned later.
        dropped = list(consumed)
        for chain in self.chains:
            if not keep_vars[id(chain)]:
                item = self.items[chain.items[0]]
                dropped.append((item.tok_begin, item.tok_end))
        for chain in self.chains:
            if chain.decl and not keep_vars[id(chain)] and self.var_referenced_after(chain, dropped):
                keep_vars[id(chain)] = True

        replacements = []  # (start, end, text)
        for chain in self.chains:
            first = self.items[chain.items[0]]
            last = self.items[chain.items[-1]]
            start = self.tokens[first.tok_begin].start
            end = self.tokens[last.tok_end - 1].end
            indent = self.line_indent(first.tok_begin)

            # Split trailing comments of the last statement from the chain.
            parts = list(chain.parts)
            trailing = []
            while parts and not parts[-1].startswith("."):
                trailing.insert(0, parts.pop())

            # Struct and function definitions are split into a statement creating it, and one
            # setting its properties, to avoid deep indentation.
            split = chain.kind in {"struct", "func"} and chain.is_creation and chain.var and parts
            head = chain.var if split else chain.head
            expr = head + "".join("\n" + indent + "    " + p for p in parts)

            keep_var = keep_vars[id(chain)]

            if split:
                decl = chain.decl + " " if chain.decl else ""
                decl = decl.replace("* ", "*")
                if decl:
                    decl = "rna::StructBuilder " if chain.kind == "struct" else "rna::FunctionBuilder "
                stmt = f"{decl}{chain.var} = {chain.head};\n{indent}{expr};"
            elif keep_var:
                decl = chain.decl + " " if chain.decl else ""
                decl = chain.lhs_prefix + decl
                decl = decl.replace("* ", "*")
                if decl and chain.kind == "struct":
                    decl = "rna::StructBuilder "
                elif decl and chain.kind == "func":
                    decl = "rna::FunctionBuilder "
                stmt = f"{decl}{chain.var} = {expr};"
            else:
                stmt = f"{chain.lhs_prefix}{expr};"
            if trailing:
                stmt += " " + " ".join(trailing)
            replacements.append((start, end, stmt))
            self.stat(f"chain_{chain.kind}")
            self.stat("statements_merged")
            self.stats["statements_merged"] += len([i for i in chain.items[1:] if self.items[i].kind == "stmt"])

        replacements += self.member_srna_declarations(replacements)

        out = []
        pos = 0
        for start, end, new in sorted(replacements):
            out.append(self.text[pos:start])
            out.append(new)
            pos = end
        out.append(self.text[pos:])
        return "".join(out)

    def member_srna_declarations(self, replacements) -> list[tuple[int, int, str]]:
        """Declare local `srna` builders for member expressions like `ot->srna`, before the
        top-level statement containing the first use."""
        result = []
        for func_index, member in self.member_srna.items():
            starts = [self.items[c.items[0]].tok_begin for c in self.chains
                      if self.items[c.items[0]].func == func_index and c.container == "srna"]
            if not starts:
                continue
            first = min(starts)
            func = self.functions[func_index]
            depth = 0
            pp_depth = 0
            prev = "{"
            candidate = None
            for i in range(func.body_begin + 1, first + 1):
                t = self.tokens[i]
                if t.kind == "pp":
                    m = re.match(r"#\s*(\w+)", t.text)
                    directive = m.group(1) if m else ""
                    if directive in {"if", "ifdef", "ifndef"}:
                        if depth == 0 and pp_depth == 0:
                            candidate = i
                        pp_depth += 1
                    elif directive == "endif":
                        pp_depth -= 1
                    continue
                if not _is_sig(t):
                    continue
                if depth == 0 and pp_depth == 0 and prev in {";", "{", "}"} and \
                        t.text not in {";", "else", ")", "while"}:
                    candidate = i
                if t.text in {"(", "[", "{"}:
                    depth += 1
                elif t.text in {")", "]", "}"}:
                    depth -= 1
                prev = t.text
            assert candidate is not None
            pos = self.tokens[candidate].start
            line_begin = self.text.rfind("\n", 0, pos) + 1
            indent = self.text[line_begin:pos]
            if indent.strip():
                continue
            # Inside a merged statement, insert before it.
            for start, end, _new in replacements:
                if start < line_begin < end:
                    line_begin = self.text.rfind("\n", 0, start) + 1
                    indent = self.text[line_begin:start]
            result.append((line_begin, line_begin, f"{indent}rna::StructBuilder srna = {member};\n"))
        return result


# -----------------------------------------------------------------------------
# Post-processing of declarations
#
# Operates on the converted text: change types of variables that are now builders, merge
# declarations with the first assignment and remove unused variables.


def fix_declarations(text: str, builder_vars_by_func: list[dict[str, str]],
                     forced_funcs: set[int]) -> tuple[str, set[tuple[str, str]]]:
    """Returns new text and set of (function name, parameter name) changed to builders."""
    tokens = tokenize(text)
    _items, functions = parse_items(tokens)
    dead = find_dead_tokens(tokens)
    changed_params = set()
    replacements = []

    for func_index, func in enumerate(functions):
        builder_vars = builder_vars_by_func[func_index] if func_index < len(builder_vars_by_func) else {}
        body = range(func.body_begin + 1, func.body_end)

        def uses(name: str, begin: int, end: int) -> list[int]:
            # Identifiers, and also uses in macros defined in the function.
            return [i for i in range(begin, end) if i not in dead and
                    ((tokens[i].kind == "id" and tokens[i].text == name and
                     not (_prev_text(tokens, i) in {".", "->", "::"})) or
                    (tokens[i].kind == "pp" and re.search(r"\b" + name + r"\b", tokens[i].text)))]

        # Function name for parameter changes.
        header = [t for t in tokens[func.header_begin:func.body_begin] if _is_sig(t)]
        paren = next((k for k, t in enumerate(header) if t.text == "("), None)
        func_name = header[paren - 1].text if paren else None

        # Struct reference parameters, and uses that need no `&` with builders.
        structref_names = set()
        for i in range(func.body_begin, func.body_end):
            name = _lambda_structref_param(tokens, i)
            if name and builder_vars.get(name) == "structref":
                k = _next_sig_idx(tokens, _next_sig_idx(tokens, i))
                replacements.append((tokens[i].start, tokens[k].start, "rna::StructBuilder "))
                structref_names.add(name)

        # Parameters.
        for i in range(func.header_begin, func.body_begin):
            t = tokens[i]
            if t.kind != "id" or t.text not in {"StructRNA", "FunctionRNA", "PropertyRNA"}:
                continue
            j = _next_sig_idx(tokens, i)
            k = _next_sig_idx(tokens, j) if j is not None else None
            if j is not None and tokens[j].text == "&" and k is not None and tokens[k].kind == "id" and \
                    builder_vars.get(tokens[k].text) == "structref":
                name = tokens[k].text
                replacements.append((t.start, tokens[k].start, "rna::StructBuilder "))
                changed_params.add((func_name, name, "StructRNA&"))
                structref_names.add(name)
                continue
            if j is None or tokens[j].text != "*" or k is None:
                continue
            if tokens[k].kind != "id":
                # Unnamed parameter.
                if func_index in forced_funcs and t.text == "StructRNA":
                    replacements.append((t.start, tokens[j].end, "rna::StructBuilder"))
                continue
            name = tokens[k].text
            if name in builder_vars and (t.text == "PropertyRNA") == (builder_vars[name] == "cprop"):
                p = _prev_sig_idx(tokens, i)
                if p is not None and tokens[p].text == "const":
                    continue
                replacements.append((t.start, tokens[k].start, BUILDER_TYPES[t.text] + " "))
                changed_params.add((func_name, name, t.text))

        # Builders convert to pointers, so `&srna` becomes `srna`.
        for name in structref_names:
            for u in uses(name, func.body_begin, func.body_end):
                p = _prev_sig_idx(tokens, u)
                if tokens[p].text == "&":
                    replacements.append((tokens[p].start, tokens[p].end, ""))

        # Local declarations: `Type *a, *b;` at statement level.
        i = func.body_begin + 1
        while i < func.body_end:
            t = tokens[i]
            if t.kind == "id" and t.text in {"StructRNA", "FunctionRNA", "PropertyRNA"}:
                p = _prev_sig_idx(tokens, i)
                if p is not None and tokens[p].text in {";", "{", "}"} or (p is not None and tokens[p].kind == "pp"):
                    decl = _parse_decl(tokens, i)
                    if decl is not None:
                        names, end_tok, has_init = decl
                        if not has_init:
                            _fix_decl(text, tokens, t, i, end_tok, names, builder_vars, uses,
                                      func, replacements)
                        elif len(names) == 1 and builder_vars.get(names[0]) in {"struct", "func"} and \
                                t.text != "PropertyRNA":
                            # Like `StructRNA *srna = RNA_def_struct_ptr(...)`.
                            star = _next_sig_idx(tokens, i)
                            replacements.append((t.start, tokens[star + 1].start,
                                                 BUILDER_TYPES[t.text] + " "))
                        i = end_tok + 1
                        continue
            i += 1

    out = []
    pos = 0
    for start, end, new in sorted(replacements):
        if start < pos:
            continue
        out.append(text[pos:start])
        out.append(new)
        pos = end
    out.append(text[pos:])
    text = "".join(out)
    # Remove blank line after the opening brace if all declarations there were removed.
    text = re.sub(r"(\{\n)(?:" + REMOVED + r")+[ \t]*\n", r"\1", text)
    return text.replace(REMOVED, ""), changed_params


REMOVED = "\x00REMOVED\x00"

BUILDER_TYPES = {
    "StructRNA": "rna::StructBuilder",
    "FunctionRNA": "rna::FunctionBuilder",
    "PropertyRNA": "rna::CollectionPropertyBuilder",
    "StructRNA&": "rna::StructBuilder",
}


def _prev_text(tokens, i):
    p = _prev_sig_idx(tokens, i)
    return tokens[p].text if p is not None else None


def _lambda_structref_param(tokens, i) -> str | None:
    """Name of a `StructRNA &name` parameter starting at token i, like in a lambda."""
    if tokens[i].kind != "id" or tokens[i].text != "StructRNA":
        return None
    p = _prev_sig_idx(tokens, i)
    j = _next_sig_idx(tokens, i)
    k = _next_sig_idx(tokens, j) if j is not None else None
    after = _next_sig_idx(tokens, k) if k is not None else None
    if p is None or tokens[p].text not in {"(", ","} or tokens[j].text != "&" or \
            tokens[k].kind != "id" or after is None or tokens[after].text not in {",", ")"}:
        return None
    return tokens[k].text


def _next_sig_idx(tokens, i):
    i += 1
    while i < len(tokens):
        if _is_sig(tokens[i]):
            return i
        i += 1
    return None


def _prev_sig_idx(tokens, i):
    i -= 1
    while i >= 0:
        if _is_sig(tokens[i]):
            return i
        i -= 1
    return None


def _parse_decl(tokens, i):
    """Parse `Type *a, *b;` starting at type token. Returns (names, index of ';', has_init)."""
    names = []
    j = _next_sig_idx(tokens, i)
    while j is not None:
        if tokens[j].text != "*":
            return None
        k = _next_sig_idx(tokens, j)
        if k is None or tokens[k].kind != "id":
            return None
        names.append(tokens[k].text)
        nx = _next_sig_idx(tokens, k)
        if nx is None:
            return None
        if tokens[nx].text == ";":
            return names, nx, False
        if tokens[nx].text == "=":
            return names, nx, True
        if tokens[nx].text != ",":
            return None
        j = _next_sig_idx(tokens, nx)
    return None


def _fix_decl(text, tokens, type_tok, i, end_tok, names, builder_vars, uses, func, replacements):
    keep = []
    for name in names:
        refs = uses(name, end_tok + 1, func.body_end)
        if not refs:
            continue
        keep.append(name)

    builder_names = [n for n in keep if n in builder_vars and builder_vars[n] in {"struct", "func"}]
    plain_names = [n for n in keep if n not in builder_names]

    if keep == names and not builder_names:
        return

    # Declaration line range, including indentation and newline.
    line_begin = text.rfind("\n", 0, type_tok.start) + 1
    line_end = text.find("\n", tokens[end_tok].end)
    line_end = len(text) if line_end == -1 else line_end + 1
    indent = text[line_begin:type_tok.start]
    if indent.strip():
        return

    new_lines = []
    if plain_names:
        new_lines.append(indent + type_tok.text + " " + ", ".join("*" + n for n in plain_names) + ";\n")

    for name in builder_names:
        builder_type = "rna::StructBuilder" if type_tok.text == "StructRNA" else "rna::FunctionBuilder"
        # Merge with first assignment if it is at the start of a statement in the same block,
        # without preprocessor directives in between.
        refs = uses(name, end_tok + 1, func.body_end)
        first = refs[0]
        if tokens[first].kind == "pp":
            new_lines.append(f"{indent}{builder_type} {name};\n")
            continue
        p = _prev_sig_idx(tokens, first)
        nx = _next_sig_idx(tokens, first)
        mergeable = tokens[p].text in {";", "{", "}"} and tokens[nx].text == "=" and tokens[p].text != "}"
        if mergeable:
            depth = 0
            for k in range(end_tok + 1, first):
                if tokens[k].kind == "pp":
                    mergeable = False
                    break
                if tokens[k].text == "{":
                    depth += 1
                elif tokens[k].text == "}":
                    depth -= 1
            if depth != 0:
                mergeable = False
        if mergeable:
            replacements.append((tokens[first].start, tokens[first].start, builder_type + " "))
        else:
            new_lines.append(f"{indent}{builder_type} {name};\n")

    replacements.append((line_begin, line_end, "".join(new_lines) or REMOVED))


# -----------------------------------------------------------------------------
# Main


def update_declarations(filepath: str, changed_params: set, check: bool) -> bool:
    """Update declarations of functions with parameters changed to builders."""
    with open(filepath, encoding="utf-8") as fh:
        text = fh.read()
    new_text = text
    for func_name, param, type_name in changed_params:
        builder_type = BUILDER_TYPES[type_name]

        def replace_param(m):
            type_re = r"StructRNA\s*&" if type_name == "StructRNA&" else type_name + r"\s*\*"
            return re.sub(r"\b" + type_re + r"\s*" + param + r"\b",
                          builder_type + " " + param, m.group(0))
        new_text = re.sub(r"\b" + re.escape(func_name) + r"\s*\([^;{}()]*\)\s*;", replace_param, new_text)
    if new_text != text and not check:
        with open(filepath, "w", encoding="utf-8") as fh:
            fh.write(new_text)
    return new_text != text


def add_include(text: str) -> str:
    if '#include "RNA_builder.hh"' in text:
        return text
    m = re.search(r'^([ \t]*)#\s*include "RNA_define\.hh"\n', text, re.M)
    if m is None:
        return text
    return text[:m.start()] + m.group(1) + '#include "RNA_builder.hh"\n' + text[m.start():]


def convert_file(filepath: str, check: bool, runtime: bool,
                 array_lengths: dict) -> tuple[bool, dict, list[str], set]:
    with open(filepath, encoding="utf-8") as fh:
        text = fh.read()
    conv = Converter(text, filepath, runtime)
    new_text = conv.generate()

    builder_vars = [conv.builder_vars.get(i, {}) for i in range(len(conv.functions))]
    # Function indices must match after conversion, since no braces are added or removed.
    new_text, changed_params = fix_declarations(new_text, builder_vars, conv.forced_funcs)
    new_text = RE_CALLBACK.sub(lambda m: m.group(0).replace("StructRNA *", "rna::StructBuilder"), new_text)

    # Array lengths are keyed by path relative to the repository root.
    root = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", ".."))
    key = os.path.relpath(os.path.abspath(filepath), root)
    new_text, warnings = rna_builder_arrays.convert_text(key, new_text, array_lengths.get(key, ()))
    for warning in warnings:
        print(warning, file=sys.stderr)

    if new_text != text:
        new_text = add_include(new_text)
        if "namespace blender" not in new_text:
            new_text = re.sub(r"(?<![\w:])rna::", "blender::rna::", new_text)

    unconverted = []
    for index, kind in conv.unconverted:
        item = conv.items[index]
        line = text.count("\n", 0, conv.tokens[item.tok_begin].start) + 1
        unconverted.append(f"{filepath}:{line}: {kind}: {strip_ws(conv.item_text(item))[:100]}")

    changed = new_text != text
    if changed and not check:
        with open(filepath, "w", encoding="utf-8") as fh:
            fh.write(new_text)
    return changed, conv.stats, unconverted, changed_params


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="Don't write files")
    parser.add_argument("--report-unconverted", action="store_true", help="Print unconverted statements")
    parser.add_argument("--runtime", action="store_true", help="Convert runtime definitions")
    parser.add_argument("--headers", nargs="*", default=[],
                        help="Headers to update declarations of changed functions in")
    parser.add_argument("--array-lengths", help="JSON file with array lengths from DNA")
    parser.add_argument("files", nargs="+")
    args = parser.parse_args()

    array_lengths = {}
    if args.array_lengths:
        with open(args.array_lengths, encoding="utf-8") as fh:
            array_lengths = json.load(fh)

    total: dict[str, int] = {}
    all_params = set()
    for filepath in args.files:
        changed, stats, unconverted, changed_params = convert_file(
            filepath, args.check, args.runtime, array_lengths)
        for key, value in stats.items():
            total[key] = total.get(key, 0) + value
        all_params |= changed_params
        if args.report_unconverted:
            for line in unconverted:
                print(line)
        total["unconverted"] = total.get("unconverted", 0) + len(unconverted)

    for filepath in list(args.files) + list(args.headers):
        if update_declarations(filepath, all_params, args.check):
            print(f"updated declarations: {filepath}")
    for func_name, param, _type in sorted(all_params, key=lambda x: (x[0] or "", x[1])):
        print(f"builder parameter: {func_name}({param})")
    print(", ".join(f"{k}: {v}" for k, v in sorted(total.items())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
