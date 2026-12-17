/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup pygen
 *
 * Keyword arguments to select an image buffer of an #Image, shared by Python API functions.
 */

#include <optional>

namespace blender {

struct Image;
struct ImageUser;

#define PYC_IMAGE_USER_ARGS_DOC \
  "   :param layer_name: Name of a layer in :attr:`bpy.types.Image.layers`, or ``None`` for " \
  "the first layer.\n" \
  "   :type layer_name: str | None\n" \
  "   :param pass_name: Name of a pass in the layer, or ``None`` for the default pass.\n" \
  "   :type pass_name: str | None\n" \
  "   :param view_name: Multi-view name, or ``None`` for the first view.\n" \
  "   :type view_name: str | None\n" \
  "   :param tile: UDIM tile number.\n" \
  "   :type tile: int\n" \
  "   :param frame: Frame of an image sequence or movie, or ``None`` for the last loaded " \
  "frame.\n" \
  "   :type frame: int | None\n"

struct PyC_ImageUserArgs {
  const char *layer_name = nullptr;
  const char *pass_name = nullptr;
  const char *view_name = nullptr;
  int tile = 1001;
  std::optional<int> frame;
};

/**
 * Fill \a r_iuser from parsed arguments.
 * Return false with a Python error set when a name or tile is not found.
 */
[[nodiscard]] bool PyC_ImageUser_FromArgs(Image *ima,
                                          const PyC_ImageUserArgs &args,
                                          const char *func_name,
                                          ImageUser &r_iuser);

}  // namespace blender
