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
 * Return true while there are users that may write to the image buffer.
 * Another user sharing the pixels must then copy them instead.
 */
[[nodiscard]] bool BPy_ImBuf_has_write_exports(PyObject *py_imbuf);

/**
 * For users that write to pixels without `ImBuf.with_buffer()`, to
 * indicate that they also may write to the pixels within begin/end.
 */
[[nodiscard]] ImBuf *BPy_ImBuf_write_export_begin(PyObject *py_imbuf);
void BPy_ImBuf_write_export_end(PyObject *py_imbuf);

/**
 * Wrap \a ibuf in a new Python #ImBuf object, taking ownership of it.
 * Return null with an error set on failure, freeing \a ibuf.
 */
[[nodiscard]] PyObject *BPy_ImBuf_CreatePyObject(ImBuf *ibuf);

}  // namespace blender
