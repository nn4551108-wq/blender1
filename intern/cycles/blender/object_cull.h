/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "blender/sync.h"

#include "util/span.h"
#include "util/types.h"

CCL_NAMESPACE_BEGIN

class Scene;

class BlenderObjectCulling {
 public:
  BlenderObjectCulling(const Scene &scene, blender::Scene &b_scene);

  void init_object(Scene &scene, blender::Object &b_ob);
  bool test(const Scene &scene, const blender::Object &b_ob, const Transform &tfm) const;

 private:
  bool test_camera(const Scene &scene, span<const float3, 8> bb) const;
  bool test_distance(const Scene &scene, span<const float3, 8> bb) const;

  bool use_scene_camera_cull_;
  bool use_camera_cull_;
  float camera_cull_margin_;
  bool use_scene_distance_cull_;
  bool use_distance_cull_;
  float distance_cull_margin_;
};

CCL_NAMESPACE_END
