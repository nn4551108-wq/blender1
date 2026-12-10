/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 */

namespace blender {

struct AnalyticFeature;
struct AnalyticSolid;
struct Depsgraph;
struct Main;
struct Mesh;
struct Object;
struct Scene;

AnalyticSolid *BKE_solid_add(Main *bmain, const char *name);
AnalyticFeature *BKE_solid_feature_add(AnalyticSolid *solid, int type);

/** Display tessellation. The returned mesh is a cache, not the model. */
Mesh *BKE_solid_tessellate(const AnalyticSolid *solid);

/** Depsgraph entry: rebuild the display mesh into the object's geometry set. */
void BKE_solid_data_update(Depsgraph *depsgraph, Scene *scene, Object *object);

}  // namespace blender
