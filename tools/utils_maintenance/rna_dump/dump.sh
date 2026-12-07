#!/bin/bash
# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# Dump all RNA definitions, to verify refactoring doesn't change them.
#
# Usage: dump.sh BLENDER_BINARY OUTPUT_PREFIX
#
# Writes OUTPUT_PREFIX_startup.txt (RNA after startup, including operators), OUTPUT_PREFIX_gen.txt
# (RNA generated for node group interfaces) and OUTPUT_PREFIX_py.txt (RNA at exit, including
# Python defined properties). Compare the outputs of two builds with `diff`.
#
# Requires a build with rna_debug_dump.cc. Function pointers are written as symbol names, so the
# binary must not be stripped.

set -e

DIR=$(dirname "$(realpath "$0")")
BLENDER=$1
PREFIX=$2

nm -C --defined-only "$BLENDER" > "$PREFIX.nm"

BLENDER_RNA_DUMP="${PREFIX}_startup.raw" "$BLENDER" -b --factory-startup \
  --python-expr "import bpy" > "${PREFIX}_startup.log" 2>&1
BLENDER_RNA_DUMP_GEN="${PREFIX}_gen.raw" "$BLENDER" -b --factory-startup \
  --python "$DIR/node_trees.py" > "${PREFIX}_gen.log" 2>&1
BLENDER_RNA_DUMP_EXIT="${PREFIX}_py.raw" "$BLENDER" -b --factory-startup \
  --python "$DIR/python_props.py" > "${PREFIX}_py.log" 2>&1

for name in startup gen py; do
  python3 "$DIR/symbolize.py" "${PREFIX}_$name.raw" "$PREFIX.nm" > "${PREFIX}_$name.txt"
  rm "${PREFIX}_$name.raw"
  echo "${PREFIX}_$name.txt: $(grep -c '^struct' "${PREFIX}_$name.txt") structs"
done

rm "$PREFIX.nm"
