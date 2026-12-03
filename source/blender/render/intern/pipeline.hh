/* SPDX-FileCopyrightText: 2006 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup render
 */

#pragma once

namespace blender {

struct Render;
struct RenderData;
struct RenderLayer;
struct RenderResult;

RenderLayer *render_get_single_layer(Render *re, RenderResult *rr);
void render_copy_renderdata(RenderData *to, const RenderData *from);
/**
 * Whether only the render border is rendered, on top of the previous render result.
 * The render result then has the full (uncropped) resolution.
 */
bool render_use_border_overlay(const Render *re);

}  // namespace blender
