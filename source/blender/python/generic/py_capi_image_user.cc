/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup pygen
 */

#include <Python.h>

#include "DNA_image_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"

#include "BKE_image.hh"

#include "py_capi_image_user.hh"

namespace blender {

bool PyC_ImageUser_FromArgs(Image *ima,
                            const PyC_ImageUserArgs &args,
                            const char *func_name,
                            ImageUser &r_iuser)
{
  BKE_imageuser_default(&r_iuser);

  const ImageTile *tile = BKE_image_get_tile(ima, args.tile);
  if (tile == nullptr) {
    PyErr_Format(PyExc_ValueError, "%s: tile %d not found", func_name, args.tile);
    return false;
  }
  if (ima->source == IMA_SRC_TILED) {
    r_iuser.tile = tile->tile_number;
  }

  /* Same frame as used without an image user, e.g. by #Image.pixels. */
  r_iuser.framenr = args.frame.value_or(ima->lastframe);

  /* Layers and views must be known to validate names. */
  if (args.layer_name || args.pass_name || args.view_name) {
    BKE_image_ensure_layers(ima, &r_iuser);
  }

  /* Layer and pass, resolved by name when acquiring the buffer. */
  if (args.layer_name || args.pass_name) {
    const ListBaseT<ImageLayer> &layers = BKE_image_layers(ima);
    const ImageLayer *layer = args.layer_name ?
                                  static_cast<const ImageLayer *>(BLI_findstring(
                                      &layers, args.layer_name, offsetof(ImageLayer, name))) :
                                  layers.first();
    if (layer == nullptr) {
      if (args.layer_name) {
        PyErr_Format(PyExc_ValueError, "%s: layer \"%s\" not found", func_name, args.layer_name);
      }
      else {
        PyErr_Format(PyExc_ValueError, "%s: image has no layers", func_name);
      }
      return false;
    }
    if (args.pass_name &&
        !BLI_findstring(&layer->passes, args.pass_name, offsetof(ImagePass, name)))
    {
      PyErr_Format(PyExc_ValueError,
                   "%s: pass \"%s\" not found in layer \"%s\"",
                   func_name,
                   args.pass_name,
                   layer->name);
      return false;
    }
    STRNCPY(r_iuser.layer_name, layer->name);
    if (args.pass_name) {
      STRNCPY(r_iuser.pass_name, args.pass_name);
    }
  }

  if (args.view_name) {
    const int view = BLI_findstringindex(&ima->views, args.view_name, offsetof(ImageView, name));
    if (view == -1) {
      PyErr_Format(PyExc_ValueError, "%s: view \"%s\" not found", func_name, args.view_name);
      return false;
    }
    r_iuser.view = view;
  }

  return true;
}

}  // namespace blender
