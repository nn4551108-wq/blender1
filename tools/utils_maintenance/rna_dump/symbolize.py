# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# Replace function pointer offsets in an RNA dump with symbol names from `nm` output.
import re
import sys

raw, nm = sys.argv[1:3]
symbols = {}
for line in open(nm, errors="replace"):
    parts = line.rstrip("\n").split(" ", 2)
    if len(parts) == 3 and parts[1] in "tTwW":
        symbols.setdefault(int(parts[0], 16), parts[2])


def sym(m):
    addr = int(m.group(1), 16)
    return symbols.get(addr, "?" + m.group(1))


for line in open(raw, errors="replace"):
    sys.stdout.write(re.sub(r"@([0-9a-f]+)", lambda m: sym(m), line))
