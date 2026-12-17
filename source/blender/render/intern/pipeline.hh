/* SPDX-FileCopyrightText: 2006 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup render
 */

#pragma once

#include <cstdint>

#include "BLI_vector_set.hh"

namespace blender {

namespace bke::compositor {
enum class ExecutionMode : uint8_t;
}

struct Render;
struct RenderData;
struct RenderLayer;
struct RenderResult;
struct Scene;

RenderLayer *render_get_single_layer(Render *re, RenderResult *rr);
void render_copy_renderdata(RenderData *to, const RenderData *from);

/* Get the set of all scenes that needs to be rendered by the compositor of the given pipeline
 * scene. */
VectorSet<const Scene *> get_scenes_that_need_render_by_compositor(
    const Scene &pipeline_scene, bke::compositor::ExecutionMode mode);

}  // namespace blender
