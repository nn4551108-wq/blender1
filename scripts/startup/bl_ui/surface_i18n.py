# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Simplified Chinese for the object and edit Surface menus.

Source strings in ``space_view3d.py`` stay English. This table is consulted
after the official catalogs, under the ``Surface`` context, so a short word
does not pick up a different Blender translation.
"""

import bpy

CTX = "Surface"

_PAIRS = (
    ("Surface", "曲面"),
    ("Create", "创建"),
    ("From Curves", "从曲线"),
    ("Patch", "补面"),
    ("Box", "方盒"),
    ("Modify", "修改"),
    ("Rebuild", "重建"),
    ("Boundary", "边界"),
    ("Trim", "修剪"),
    ("Fillet", "倒角"),
    ("Boolean", "布尔"),
    ("Continuity", "连续"),
    ("Sheet", "片体"),
    ("Select", "选择"),
    ("Face", "面"),
    ("Solid", "实体"),
    ("Check", "检查"),
    ("Control Rows", "控制行"),
    ("Slice (face / sheet / solid)", "Slice（面 / sheet / 实体）"),
    ("Trim (cut and keep a side)", "Trim（切开并留侧）"),
    ("Imprint Curve into Face", "曲线压进面"),
    ("Differential Geometry Probe", "微分几何交互探针"),
)


def _table():
    zh = {}
    for src, dst in _PAIRS:
        previous = zh.get(src)
        if previous is not None and previous != dst:
            raise RuntimeError(f"conflicting surface translation for {src!r}")
        zh[src] = dst
    return {(CTX, src): dst for src, dst in zh.items()}


_ZH = _table()
translations_dict = {
    "zh_HANS": _ZH,
    "zh_CN": _ZH,
    "zh": _ZH,
}


def register():
    unregister()
    bpy.app.translations.register(__name__, translations_dict)


def unregister():
    bpy.app.translations.unregister(__name__)
