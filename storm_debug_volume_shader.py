#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
TEMPORARY: modify the Storm volume shader in a Blender install, to bisect GPU hangs.

USD loads `volume.glslfx` at runtime, so no rebuild is needed. The installed shader is
saved as `volume.glslfx.orig`, and every run starts from that.

Usage:
  python storm_debug_volume_shader.py <blender install dir> <operations>

Operations, comma separated:
  original      Restore the original shader.
  fix           Apply the usd_storm_volume_steps.diff fix (no-op if already in the shader).
  max_steps=N   Limit ray march steps (default 10000), for both camera and light rays.
  no_lighting   Skip light transmittance ray marching, keep camera ray marching.
  discard       Discard all volume fragments at the start of the shader.

Example:
  python storm_debug_volume_shader.py C:/blender-build/bin/Release fix,no_lighting
"""

import pathlib
import sys

# Appended to modified shaders, inside the last GLSL section.
MARKER = "\n// Modified by storm_debug_volume_shader.py\n"

FIX_REPLACEMENTS = (
    (
        "float resolvedStepSizeWorldLighting;\n",
        "float resolvedStepSizeWorldLighting;\n"
        "\n"
        "int\n"
        "computeNumSteps(float rayLength, float stepSize)\n"
        "{\n"
        "    const float numSteps = rayLength / stepSize;\n"
        "    if (!(numSteps > 0.0)) {\n"
        "        return 0;\n"
        "    }\n"
        "    return int(min(numSteps, float(maxNumSteps)));\n"
        "}\n",
    ),
    (
        "    const int numSteps =\n"
        "        int(floor(min(float(maxNumSteps), \n"
        "                      rayLength / resolvedStepSizeEyeLighting)));\n",
        "    const int numSteps =\n"
        "        computeNumSteps(rayLength, resolvedStepSizeEyeLighting);\n",
    ),
    (
        "    const int numSteps =\n"
        "        int(floor(min(float(maxNumSteps), rayLength / resolvedStepSizeEye)));\n",
        "    const int numSteps = computeNumSteps(rayLength, resolvedStepSizeEye);\n",
    ),
    (
        "        if (shadow > 0.0001) {\n",
        "        if (shadow > 0.0001 && atten > 0.0) {\n",
    ),
)


def replace_once(text, old, new, operation):
    if text.count(old) != 1:
        sys.exit(f"Error: '{operation}' could not find its code in volume.glslfx")
    return text.replace(old, new)


def apply_operation(text, operation):
    if operation == "original":
        return text
    if operation == "fix":
        if "computeNumSteps" in text:
            print("  fix: already in shader")
            return text
        for old, new in FIX_REPLACEMENTS:
            text = replace_once(text, old, new, operation)
        return text
    if operation.startswith("max_steps="):
        steps = int(operation.split("=", 1)[1])
        return replace_once(
            text,
            "const int maxNumSteps = 10000;",
            f"const int maxNumSteps = {steps};",
            operation)
    if operation == "no_lighting":
        return replace_once(text, "#if NUM_LIGHTS == 0\n", "#if 1\n", operation)
    if operation == "discard":
        return replace_once(
            text,
            "void main(void)\n{\n    instanceModelViewInverse =",
            "void main(void)\n{\n    discard;\n    instanceModelViewInverse =",
            operation)
    sys.exit(f"Error: unknown operation '{operation}'")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)

    install_dir = pathlib.Path(sys.argv[1])
    operations = [op.strip() for op in sys.argv[2].split(",") if op.strip()]

    shaders = sorted(install_dir.glob("**/hdSt/resources/shaders/volume.glslfx"))
    if not shaders:
        sys.exit(f"Error: no hdSt/resources/shaders/volume.glslfx found in {install_dir}")

    for shader in shaders:
        print(shader)
        # Back up the shader unless this script wrote it, so a reinstall refreshes the backup.
        backup = shader.with_name(shader.name + ".orig")
        if MARKER not in shader.read_text(encoding="utf-8"):
            backup.write_bytes(shader.read_bytes())

        # Universal newlines, so matching works for both LF and CRLF files.
        text = backup.read_text(encoding="utf-8")
        for operation in operations:
            print(f"  {operation}")
            text = apply_operation(text, operation)
        if operations != ["original"]:
            text += MARKER
        with open(shader, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)


if __name__ == "__main__":
    main()
