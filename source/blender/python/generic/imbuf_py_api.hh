/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup pygen
 */

#include <Python.h>

namespace blender {

struct ImBuf;

[[nodiscard]] PyObject *BPyInit_imbuf();

extern PyTypeObject Py_ImBuf_Type;

/** Return the #ImBuf or null with an error set. */
[[nodiscard]] ImBuf *BPy_ImBuf_FromPyObject(PyObject *py_imbuf);

/**
 * For users that write to pixels without `ImBuf.with_buffer()`, to
 * indicate that they also may write to the pixels within begin/end.
 */
[[nodiscard]] ImBuf *BPy_ImBuf_write_export_begin(PyObject *py_imbuf);
void BPy_ImBuf_write_export_end(PyObject *py_imbuf);

}  // namespace blender
