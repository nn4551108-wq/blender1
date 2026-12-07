#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
Convert RNA builder array definitions to add_*_array calls.

  srna.add_float("location", PROP_TRANSLATION).array(3).array_default(values)
  ->
  srna.add_float_array("location", 3, PROP_TRANSLATION).default_value(values)

Array lengths that come implicitly from DNA are taken from a JSON file, mapping a file path to a
list of [identifier, occurrence, lengths, dynamic] entries. The occurrence counts boolean, int and
float property definitions with the same identifier in the file, starting from 0. These include
array and legacy RNA_def definitions, so the count is the same before and after conversion.

`rna_builder_array_lengths.json` was made with a makesrna build that reports boolean, int and
float properties added without array length, but mapped to a DNA array. Entries also replace
explicit lengths that DNA mapping overrides, like `.array(3)` before mapping to a `float[4]`.

Used by `rna_builder_convert.py`, or standalone on already converted files:
   rna_builder_arrays.py [--array-lengths JSON] FILES...

Run clang-format on the files afterwards.
"""

import argparse
import json
import os
import re
import sys

ARRAY_METHODS = {
    "array", "array_dynamic", "multi_array", "multi_array_dynamic", "sdna_bitset_array",
}

KNOWN_DIMSIZE = {
    "rna_matrix_dimsize_3x3": [3, 3],
    "rna_matrix_dimsize_4x4": [4, 4],
    "rna_matrix_dimsize_4x2": [4, 2],
}


def code_mask(text: str) -> list[bool]:
    """True for characters that are code, not inside comments, strings or char literals."""
    mask = [True] * len(text)
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c == "#" and text[text.rfind("\n", 0, i) + 1:i].strip() == "":
            # Preprocessor line, so call chains continue across #if blocks.
            j = i
            while True:
                j = text.find("\n", j)
                j = n if j == -1 else j
                if j == n or text[j - 1] != "\\":
                    break
                j += 1
            for k in range(i, j):
                mask[k] = False
            i = j
        elif text.startswith("//", i):
            j = text.find("\n", i)
            j = n if j == -1 else j
            for k in range(i, j):
                mask[k] = False
            i = j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j == -1 else j + 2
            for k in range(i, j):
                mask[k] = False
            i = j
        elif c == 'R' and text.startswith('R"', i) and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == '_')):
            k = text.find("(", i + 2)
            delim = text[i + 2:k]
            j = text.find(")" + delim + '"', k)
            j = n if j == -1 else j + len(delim) + 2
            for k2 in range(i, j):
                mask[k2] = False
            i = j
        elif c == '"' or (c == "'" and not (i > 0 and text[i - 1].isalnum())):
            j = i + 1
            while j < n and text[j] != c:
                if text[j] == "\\":
                    j += 1
                j += 1
            j += 1
            for k in range(i, min(j, n)):
                mask[k] = False
            i = j
        else:
            i += 1
    return mask


class Call:
    def __init__(self, name, start, name_start, args_start, end, args):
        # `start` is the position of the `.`, `end` is after the `)`.
        self.name = name
        self.start = start
        self.name_start = name_start
        self.args_start = args_start
        self.end = end
        self.args = args


def match_paren(text, mask, i):
    """Index after the `)` matching `(` at i."""
    depth = 0
    n = len(text)
    while i < n:
        if mask[i]:
            c = text[i]
            if c in "([{":
                depth += 1
            elif c in ")]}":
                depth -= 1
                if depth == 0:
                    return i + 1
        i += 1
    raise ValueError("unbalanced")


def split_args(text, mask, start, end):
    """Split arguments between `(` at start and `)` at end - 1."""
    args = []
    depth = 0
    cur = start + 1
    for i in range(start + 1, end - 1):
        if not mask[i]:
            continue
        c = text[i]
        if c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        elif c == "," and depth == 0:
            args.append(text[cur:i].strip())
            cur = i + 1
    last = text[cur:end - 1].strip()
    if last or args:
        args.append(last)
    return args


def skip_ws(text, mask, i):
    n = len(text)
    while i < n and (text[i].isspace() or not mask[i]):
        i += 1
    return i


IDENT_RE = re.compile(r"[A-Za-z_][A-Za-z_0-9]*")


def parse_chain(text, mask, i):
    """Parse `.method(args)` calls starting at i."""
    calls = []
    while True:
        j = skip_ws(text, mask, i)
        if j >= len(text) or text[j] != ".":
            break
        k = skip_ws(text, mask, j + 1)
        m = IDENT_RE.match(text, k)
        if not m:
            break
        p = skip_ws(text, mask, m.end())
        if p >= len(text) or text[p] != "(":
            break
        end = match_paren(text, mask, p)
        calls.append(Call(m.group(0), j, k, p, end, split_args(text, mask, p, end)))
        i = end
    return calls


def is_int_literal(s):
    return re.fullmatch(r"\d+", s) is not None


def lengths_expr(lengths):
    if len(lengths) == 1:
        return str(lengths[0])
    return "{" + ", ".join(str(x) for x in lengths) + "}"


def explicit_lengths(call, resolve=lambda name: None):
    """
    Return (expr, literal lengths or None, dynamic) for an array call. `resolve` returns the
    values of a local array variable.
    """
    name, args = call.name, call.args
    dynamic = name.endswith("_dynamic")
    if name in {"array", "array_dynamic"}:
        expr = args[0]
        return expr, ([int(expr)] if is_int_literal(expr) else None), dynamic
    if name == "sdna_bitset_array":
        expr = args[2]
        return expr, ([int(expr)] if is_int_literal(expr) else None), False
    # multi_array.
    if len(args) == 1:
        expr = args[0]
        m = re.fullmatch(r"\{([\d,\s]+)\}", expr)
        if m:
            lengths = [int(x) for x in m.group(1).split(",")]
            return lengths_expr(lengths), lengths, dynamic
        return expr, None, dynamic
    dim, ptr = args
    if ptr in {"nullptr", "NULL"} and is_int_literal(dim):
        lengths = [0] * int(dim)
        return lengths_expr(lengths), lengths, dynamic
    if ptr in KNOWN_DIMSIZE:
        lengths = KNOWN_DIMSIZE[ptr]
        return lengths_expr(lengths), lengths, dynamic
    lengths = resolve(ptr)
    if lengths is not None and is_int_literal(dim) and len(lengths) == int(dim):
        return lengths_expr(lengths), lengths, dynamic
    return f"Span<int>({ptr}, {dim})", None, dynamic


LOCAL_ARRAY_RE = r"^[ \t]*(?:static\s+)?(?:const\s+)?int\s+{name}\s*\[\s*\d*\s*\]\s*=\s*\{{([\d,\s]+)\}}\s*;[ \t]*\n"


ADD_RE = re.compile(r"\.\s*add_(bool|int|float)(_array)?\s*\(")
# Legacy definitions of the same property types, counted for occurrences so partially converted
# files match fully converted ones.
LEGACY_RE = re.compile(
    r"\bRNA_def_(?:property\s*\([^,]*,\s*(\"[^\"]*\")\s*,\s*PROP_(?:BOOLEAN|INT|FLOAT)\b|"
    r"(?:boolean|int|float)\w*\s*\([^,]*,\s*(\"[^\"]*\"))")


def property_occurrences(text, mask):
    """
    Yield (position, identifier, occurrence, match) for boolean, int and float property
    definitions. The match is None for legacy definitions.
    """
    found = []
    for m in ADD_RE.finditer(text):
        if mask[m.start()]:
            paren = m.end() - 1
            end = match_paren(text, mask, paren)
            args = split_args(text, mask, paren, end)
            found.append((m.start(), args[0][1:-1] if args[0].startswith('"') else args[0], m))
    for m in LEGACY_RE.finditer(text):
        if mask[m.start()]:
            found.append((m.start(), (m.group(1) or m.group(2))[1:-1], None))
    found.sort(key=lambda x: x[0])
    occ = {}
    for pos, ident, m in found:
        n = occ.get(ident, 0)
        occ[ident] = n + 1
        yield pos, ident, n, m


class Converter:
    def __init__(self, path, text, implicit):
        self.path = path
        self.text = text
        self.mask = code_mask(text)
        self.implicit = {(e[0], e[1]): e for e in implicit}
        self.edits = []
        self.warnings = []
        self.used_implicit = set()
        # Local array variables resolved to literal lengths, as {start: (end, name)}.
        self.resolved_locals = {}

    def warn(self, pos, msg):
        line = self.text.count("\n", 0, pos) + 1
        self.warnings.append(f"{self.path}:{line}: {msg}")

    def remove_call(self, call):
        """Remove a chain call including whitespace before it."""
        start = call.start
        while start > 0 and self.text[start - 1] in " \t\n":
            start -= 1
        self.edits.append((start, call.end, ""))

    def statement_start(self, pos):
        depth = 0
        i = pos - 1
        while i >= 0:
            if self.mask[i]:
                c = self.text[i]
                if c in ")]":
                    depth += 1
                elif c in "([":
                    if depth == 0:
                        return i + 1
                    depth -= 1
                elif c in ";{}" and depth == 0:
                    return i + 1
            i -= 1
        return 0

    def resolve_local(self, pos):
        """Resolver for local int array variables declared before pos."""
        def resolve(name):
            if not re.fullmatch(r"[A-Za-z_]\w*", name):
                return None
            found = None
            for m in re.finditer(LOCAL_ARRAY_RE.format(name=re.escape(name)), self.text[:pos],
                                 re.M):
                if self.mask[m.start(1)]:
                    found = m
            if found is None:
                return None
            self.resolved_locals[found.start()] = (found.end(), name)
            return [int(x) for x in found.group(1).split(",")]
        return resolve

    def remove_unused_locals(self, text):
        """Remove resolved local array declarations that are no longer used in their scope."""
        # Match declarations again in the converted text, from the end so positions stay valid.
        mask = code_mask(text)
        for _start, (_end, name) in sorted(self.resolved_locals.items(), reverse=True):
            for m in reversed(list(re.finditer(LOCAL_ARRAY_RE.format(name=re.escape(name)), text,
                                               re.M))):
                if not mask[m.start(1)]:
                    continue
                scope_end = self.scope_end(text, mask, m.end())
                uses = [u for u in re.finditer(r"(?<![\w.>])" + re.escape(name) + r"\b",
                                               text[m.end():scope_end]) if mask[m.end() + u.start()]]
                if not uses:
                    start, end = m.start(), m.end()
                    # Remove a blank line left at the start of a block or after a blank line.
                    before = text[:start].rstrip(" \t")
                    if text[end:end + 1] == "\n" and (before.endswith("{\n") or
                                                      before.endswith("\n\n")):
                        end += 1
                    text = text[:start] + text[end:]
                    mask = code_mask(text)
                break
        return text

    @staticmethod
    def scope_end(text, mask, pos):
        depth = 0
        for i in range(pos, len(text)):
            if not mask[i]:
                continue
            if text[i] == "{":
                depth += 1
            elif text[i] == "}":
                if depth == 0:
                    return i
                depth -= 1
        return len(text)

    def convert_default(self, call):
        args = call.args
        if len(args) != 1:
            self.warn(call.start, "array_default with unexpected arguments")
            return
        arg = args[0]
        m = re.fullmatch(r"(.+)\.data\(\)", arg)
        if m and "?" not in arg:
            arg = m.group(1)
        elif "?" in arg or "nullptr" in arg:
            self.warn(call.start, f"array_default({arg}) needs manual conversion")
        self.edits.append((call.name_start, call.end, f"default_value({arg})"))

    def run(self):
        text, mask = self.text, self.mask
        for _pos, ident_key, occ, m in list(property_occurrences(text, mask)):
            if m is None or m.group(2):
                continue
            ptype = m.group(1)
            paren = m.end() - 1
            end = match_paren(text, mask, paren)
            args = split_args(text, mask, paren, end)
            ident = args[0]

            chain = parse_chain(text, mask, end)
            array_calls = [c for c in chain if c.name in ARRAY_METHODS]
            flag_dynamic = [c for c in chain if c.name == "flag" and len(c.args) == 1 and
                            "PROP_DYNAMIC" in re.split(r"\s*\|\s*", c.args[0])]
            implicit = self.implicit.get((ident_key, occ))
            if implicit:
                self.used_implicit.add((ident_key, occ))

            if not array_calls and not implicit:
                continue
            dynamic = False
            if array_calls:
                # The last call defines the lengths, any dynamic call makes it dynamic.
                expr, literal, dynamic = explicit_lengths(array_calls[-1],
                                                          self.resolve_local(m.start()))
                dynamic = any(explicit_lengths(c)[2] for c in array_calls) or bool(flag_dynamic)
                if implicit:
                    # Final lengths from makesrna, DNA mapping may have overridden them.
                    lengths = implicit[2]
                    if literal is not None and literal != lengths and any(lengths):
                        self.warn(m.start(), f"{ident}: explicit {literal} differs from final "
                                  f"{lengths}, using final")
                        expr = lengths_expr(lengths)
                    elif literal is None and expr.startswith("Span<int>("):
                        expr = lengths_expr(lengths)
            else:
                expr = lengths_expr(implicit[2])
                dynamic = implicit[3]
                if dynamic:
                    self.warn(m.start(), f"{ident}: implicit dynamic array")

            # Add call.
            name_m = re.search(r"add_(bool|int|float)", text[m.start():m.end()])
            name_start = m.start() + name_m.start()
            self.edits.append((name_start, name_start + len(name_m.group(0)),
                               f"add_{ptype}_array"))
            self.edits.append((self.after_first_arg(paren, end), None, f", {expr}"))

            has_dynamic_funcs = any(c.name == "dynamic_array_funcs" for c in chain)
            has_dynamic = has_dynamic_funcs or any(c.name.endswith("_dynamic") for c in chain)
            for c in flag_dynamic:
                # Flag replaced by dynamic(), or removed when set by another call.
                terms = [t for t in re.split(r"\s*\|\s*", c.args[0]) if t != "PROP_DYNAMIC"]
                if terms:
                    self.edits.append((c.args_start, c.end, f"({' | '.join(terms)})"))
                    if not has_dynamic:
                        self.edits.append((c.end, None, ".dynamic()"))
                elif has_dynamic:
                    self.remove_call(c)
                else:
                    self.edits.append((c.name_start, c.end, "dynamic()"))
                has_dynamic = True
            for c in chain:
                if c.name in {"array", "multi_array"}:
                    self.remove_call(c)
                elif c.name in {"array_dynamic", "multi_array_dynamic"}:
                    if has_dynamic_funcs:
                        self.remove_call(c)
                    else:
                        self.edits.append((c.name_start, c.end, "dynamic()"))
                elif c.name == "sdna_bitset_array":
                    self.edits.append((c.name_start, c.end,
                                       f"sdna_bitset({c.args[0]}, {c.args[1]})"))
                elif c.name == "dynamic_array_funcs":
                    if not dynamic:
                        self.warn(c.start, "dynamic_array_funcs without dynamic array")
                    self.edits.append((c.name_start, c.args_start, "dynamic"))
                elif c.name == "array_default":
                    self.convert_default(c)
                elif c.name == "array_funcs":
                    self.edits.append((c.name_start, c.args_start, "funcs"))
                elif c.name == "editable_array_func":
                    self.edits.append((c.name_start, c.args_start, "editable_item_func"))

            # Typed builder variable declaration.
            stmt = self.statement_start(m.start())
            decl = re.match(r"(\s*)(rna::)(Bool|Int|Float)(PropertyBuilder)\b", text[stmt:m.start()])
            if decl:
                pos = stmt + decl.start(4)
                self.edits.append((pos, pos + len("PropertyBuilder"), "ArrayPropertyBuilder"))

        for key, entry in self.implicit.items():
            if key not in self.used_implicit:
                self.warnings.append(f"{self.path}: implicit array {key} not found")

        text = self.apply()
        if self.resolved_locals:
            text = self.remove_unused_locals(text)
        return text

    def after_first_arg(self, paren, end):
        """Position after the first argument of the call."""
        depth = 0
        for i in range(paren + 1, end - 1):
            if not self.mask[i]:
                continue
            c = self.text[i]
            if c in "([{":
                depth += 1
            elif c in ")]}":
                depth -= 1
            elif c == "," and depth == 0:
                return i
        return end - 1

    def apply(self):
        text = self.text
        edits = []
        for start, end, new in self.edits:
            edits.append((start, start if end is None else end, new))
        edits.sort(key=lambda e: (e[0], e[1]))
        out = []
        pos = 0
        for start, end, new in edits:
            if start < pos:
                raise ValueError(f"{self.path}: overlapping edits at {start}")
            out.append(text[pos:start])
            out.append(new)
            pos = end
        out.append(text[pos:])
        return "".join(out)


def convert_text(path, text, implicit=()):
    conv = Converter(path, text, implicit)
    return conv.run(), conv.warnings


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--array-lengths", help="JSON file with array lengths from DNA")
    parser.add_argument("files", nargs="+")
    args = parser.parse_args()

    array_lengths = {}
    if args.array_lengths:
        with open(args.array_lengths, encoding="utf-8") as fh:
            array_lengths = json.load(fh)

    # Array lengths are keyed by path relative to the repository root.
    root = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", ".."))
    for filepath in args.files:
        with open(filepath, encoding="utf-8") as fh:
            text = fh.read()
        key = os.path.relpath(os.path.abspath(filepath), root)
        new_text, warnings = convert_text(key, text, array_lengths.get(key, ()))
        for warning in warnings:
            print(warning, file=sys.stderr)
        if new_text != text:
            with open(filepath, "w", encoding="utf-8") as fh:
                fh.write(new_text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
