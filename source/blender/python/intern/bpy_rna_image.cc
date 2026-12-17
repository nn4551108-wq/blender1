/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup pythonintern
 *
 * This file extends the Image data-block with C/Python API methods.
 */

#include <Python.h>

#include "DNA_image_types.h"

#include "BLI_utildefines.hh"

#include "BKE_image.hh"

#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"
#include "IMB_partial_update.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "../generic/imbuf_py_api.hh"
#include "../generic/py_capi_image_user.hh"
#include "../generic/py_capi_utils.hh"
#include "../generic/python_compat.hh" /* IWYU pragma: keep. */

#include "bpy_rna.hh"
#include "bpy_rna_image.hh"

namespace blender {

/* -------------------------------------------------------------------- */
/** \name Image.imbuf_get
 * \{ */

PyDoc_STRVAR(
    /* Wrap. */
    bpy_rna_image_imbuf_get_doc,
    ".. method:: imbuf_get(*, layer_name=None, pass_name=None, view_name=None, tile=1001, "
    "frame=None)\n"
    "\n"
    "   Get a copy of an image buffer. Pixels are shared with the image until either is "
    "modified, so this is cheap.\n"
    "\n" PYC_IMAGE_USER_ARGS_DOC
    "   :return: The image buffer, or ``None`` if it could not be loaded.\n"
    "   :rtype: :class:`imbuf.types.ImBuf` | None\n");
static PyObject *bpy_rna_image_imbuf_get(PyObject *self, PyObject *args, PyObject *kwds)
{
  BPy_StructRNA *pyrna = reinterpret_cast<BPy_StructRNA *>(self);
  Image *ima = static_cast<Image *>(pyrna->ptr->data);

  PyC_ImageUserArgs iuser_args;

  static const char *_keywords[] = {
      "layer_name", "pass_name", "view_name", "tile", "frame", nullptr};
  static _PyArg_Parser _parser = {
      "|$" /* Optional, keyword only arguments. */
      "z"  /* `layer_name` */
      "z"  /* `pass_name` */
      "z"  /* `view_name` */
      "i"  /* `tile` */
      "O&" /* `frame` */
      ":imbuf_get",
      _keywords,
      nullptr,
  };
  if (!_PyArg_ParseTupleAndKeywordsFast(args,
                                        kwds,
                                        &_parser,
                                        &iuser_args.layer_name,
                                        &iuser_args.pass_name,
                                        &iuser_args.view_name,
                                        &iuser_args.tile,
                                        PyC_ParseOptionalInt,
                                        &iuser_args.frame))
  {
    return nullptr;
  }

  ImageUser iuser;
  if (!PyC_ImageUser_FromArgs(ima, iuser_args, "Image.imbuf_get()", iuser)) {
    return nullptr;
  }

  void *lock;
  ImBuf *ibuf = BKE_image_acquire_ibuf(ima, &iuser, &lock);
  ImBuf *ibuf_copy = IMB_dupImBuf(ibuf);
  BKE_image_release_ibuf(ima, ibuf, lock);

  if (ibuf_copy == nullptr) {
    Py_RETURN_NONE;
  }

  return BPy_ImBuf_CreatePyObject(ibuf_copy);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Image.imbuf_set
 * \{ */

PyDoc_STRVAR(
    /* Wrap. */
    bpy_rna_image_imbuf_set_doc,
    ".. method:: imbuf_set(imbuf, /, *, layer_name=None, pass_name=None, view_name=None, "
    "tile=1001, frame=None)\n"
    "\n"
    "   Replace the pixels of an image buffer. Pixels are shared with ``imbuf`` until either "
    "is modified, so this is cheap.\n"
    "\n"
    "   :param imbuf: Image buffer of the same size and channels as the image buffer to "
    "replace.\n"
    "   :type imbuf: :class:`imbuf.types.ImBuf`\n" PYC_IMAGE_USER_ARGS_DOC);
static PyObject *bpy_rna_image_imbuf_set(PyObject *self, PyObject *args, PyObject *kwds)
{
  BPy_StructRNA *pyrna = reinterpret_cast<BPy_StructRNA *>(self);
  Image *ima = static_cast<Image *>(pyrna->ptr->data);

  PyObject *py_ibuf;
  PyC_ImageUserArgs iuser_args;

  static const char *_keywords[] = {
      "", "layer_name", "pass_name", "view_name", "tile", "frame", nullptr};
  static _PyArg_Parser _parser = {
      "O!" /* `imbuf` */
      "|$" /* Optional, keyword only arguments. */
      "z"  /* `layer_name` */
      "z"  /* `pass_name` */
      "z"  /* `view_name` */
      "i"  /* `tile` */
      "O&" /* `frame` */
      ":imbuf_set",
      _keywords,
      nullptr,
  };
  if (!_PyArg_ParseTupleAndKeywordsFast(args,
                                        kwds,
                                        &_parser,
                                        &Py_ImBuf_Type,
                                        &py_ibuf,
                                        &iuser_args.layer_name,
                                        &iuser_args.pass_name,
                                        &iuser_args.view_name,
                                        &iuser_args.tile,
                                        PyC_ParseOptionalInt,
                                        &iuser_args.frame))
  {
    return nullptr;
  }

  /* Render results and viewers are written by rendering and compositing only. */
  if (ELEM(ima->type, IMA_TYPE_R_RESULT, IMA_TYPE_COMPOSITE)) {
    PyErr_SetString(PyExc_ValueError,
                    "Image.imbuf_set(): render result and viewer images cannot be modified");
    return nullptr;
  }

  const ImBuf *src_ibuf = BPy_ImBuf_FromPyObject(py_ibuf);
  if (src_ibuf == nullptr) {
    return nullptr;
  }
  if (!src_ibuf->byte_data() && !src_ibuf->float_data()) {
    PyErr_SetString(PyExc_ValueError, "Image.imbuf_set(): imbuf has no pixels");
    return nullptr;
  }

  ImageUser iuser;
  if (!PyC_ImageUser_FromArgs(ima, iuser_args, "Image.imbuf_set()", iuser)) {
    return nullptr;
  }

  void *lock;
  ImBuf *ibuf = BKE_image_acquire_ibuf(ima, &iuser, &lock);
  if (ibuf == nullptr) {
    BKE_image_release_ibuf(ima, ibuf, lock);
    PyErr_SetString(PyExc_RuntimeError, "Image.imbuf_set(): image buffer could not be loaded");
    return nullptr;
  }
  if (ibuf->x != src_ibuf->x || ibuf->y != src_ibuf->y) {
    PyErr_Format(PyExc_ValueError,
                 "Image.imbuf_set(): imbuf size (%d, %d) does not match image buffer size "
                 "(%d, %d)",
                 src_ibuf->x,
                 src_ibuf->y,
                 ibuf->x,
                 ibuf->y);
    BKE_image_release_ibuf(ima, ibuf, lock);
    return nullptr;
  }

  /* Painting and saving rely on the channels and buffer type of the image buffer, e.g. four
   * channels for regular images and float passes for multi-layer images. */
  if (ibuf->channels != src_ibuf->channels) {
    PyErr_Format(PyExc_ValueError,
                 "Image.imbuf_set(): imbuf channels %d does not match image buffer channels %d",
                 src_ibuf->channels,
                 ibuf->channels);
    BKE_image_release_ibuf(ima, ibuf, lock);
    return nullptr;
  }
  if (BKE_image_is_multilayer(ima) && !src_ibuf->float_data()) {
    PyErr_SetString(PyExc_ValueError,
                    "Image.imbuf_set(): multi-layer image requires an imbuf with float pixels");
    BKE_image_release_ibuf(ima, ibuf, lock);
    return nullptr;
  }

  /* Share pixels, along with their color spaces. */
  IMB_free_byte_pixels(ibuf);
  IMB_free_float_pixels(ibuf);
  if (src_ibuf->byte_data()) {
    ibuf->assign_byte_data(src_ibuf->byte_data(), src_ibuf->byte_buffer.sharing_info);
  }
  ibuf->byte_buffer.colorspace = src_ibuf->byte_buffer.colorspace;
  if (src_ibuf->float_data()) {
    ibuf->assign_float_data(src_ibuf->float_data(), src_ibuf->float_buffer.sharing_info);
  }
  ibuf->float_buffer.colorspace = src_ibuf->float_buffer.colorspace;
  ibuf->channels = src_ibuf->channels;
  ibuf->color_mode = src_ibuf->color_mode;

  /* Must copy when a writer is currently active for this buffer. */
  if (BPy_ImBuf_has_write_exports(py_ibuf)) {
    ibuf->byte_data_for_write();
    ibuf->float_data_for_write();
  }

  IMB_partial_update_mark_full(ibuf);
  IMB_mark_dirty(ibuf);
  BKE_image_release_ibuf(ima, ibuf, lock);

  WM_main_add_notifier(NC_IMAGE | ND_DISPLAY, &ima->id);

  Py_RETURN_NONE;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Method Definitions
 * \{ */

#ifdef __GNUC__
#  ifdef __clang__
#    pragma clang diagnostic push
#    pragma clang diagnostic ignored "-Wcast-function-type"
#  else
#    pragma GCC diagnostic push
#    pragma GCC diagnostic ignored "-Wcast-function-type"
#  endif
#endif

PyMethodDef BPY_rna_image_imbuf_get_method_def = {
    "imbuf_get",
    reinterpret_cast<PyCFunction>(bpy_rna_image_imbuf_get),
    METH_VARARGS | METH_KEYWORDS,
    bpy_rna_image_imbuf_get_doc,
};

PyMethodDef BPY_rna_image_imbuf_set_method_def = {
    "imbuf_set",
    reinterpret_cast<PyCFunction>(bpy_rna_image_imbuf_set),
    METH_VARARGS | METH_KEYWORDS,
    bpy_rna_image_imbuf_set_doc,
};

#ifdef __GNUC__
#  ifdef __clang__
#    pragma clang diagnostic pop
#  else
#    pragma GCC diagnostic pop
#  endif
#endif

/** \} */

}  // namespace blender
