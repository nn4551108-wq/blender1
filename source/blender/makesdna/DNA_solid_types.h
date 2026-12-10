/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup DNA
 *
 * Analytic solid: a geometry ID beside #OB_SURF. The exact primitive and the
 * feature list are the model. Viewport meshes are a derived cache.
 */

#pragma once

#include "DNA_ID.h"
#include "DNA_defs.h"
#include "DNA_listBase.h"

namespace blender {

/** #AnalyticSolid.primitive */
enum AnalyticPrimitiveType : int {
  ANALYTIC_SOLID_PLANE = 0,
  ANALYTIC_SOLID_CYLINDER = 1,
  ANALYTIC_SOLID_SPHERE = 2,
  ANALYTIC_SOLID_TORUS = 3,
};

/** #AnalyticFeature.type */
enum AnalyticFeatureType : int {
  ANALYTIC_FEATURE_SHELL = 0,
  ANALYTIC_FEATURE_DRAFT = 1,
  ANALYTIC_FEATURE_HOLE = 2,
  ANALYTIC_FEATURE_PATTERN = 3,
};

/**
 * One stored feature. Rebuilding the display mesh applies every feature;
 * the feature list is the source of truth, not the tessellation.
 */
struct AnalyticFeature {
  struct AnalyticFeature *next = nullptr, *prev = nullptr;
  int type = 0;
  int flag = 0;
  /** Shell wall thickness. */
  float thickness = 0;
  /** Draft angle in radians. Positive opens toward +Z. */
  float angle = 0;
  /** Hole radius. */
  float radius = 0;
  /** Hole length along #axis. Large values pass through the primitive. */
  float depth = 0;
  /** Pattern copy count, including the original. */
  int count = 0;
  /** Distance between pattern copies. */
  float spacing = 0;
  float axis[3] = {};
  float center[3] = {};
};

struct AnalyticSolid {
#ifdef __cplusplus
  /** See #ID_Type comment for why this is here. */
  static constexpr ID_Type id_type = ID_AS;
#endif

  ID id;
  struct AnimData *adt = nullptr;

  int primitive = 0;
  int flag = 0;

  float radius = 0;
  float radius_minor = 0;
  float height = 0;
  float width = 0;
  float depth = 0;

  int tess_u = 0;
  int tess_v = 0;
  int _pad0 = 0;

  /** #AnalyticFeature list. Not a display mesh. */
  ListBaseT<AnalyticFeature> features = {nullptr, nullptr};
};

}  // namespace blender
