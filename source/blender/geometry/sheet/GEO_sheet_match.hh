/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * What editcurve_match.cc uses of sheet_match.cc: its types, and its functions, which are
 * documented where they are defined.
 */

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet.hh"

using blender::Vector;

namespace blender {

static constexpr int SIDE_U0 = 0;

static constexpr int SIDE_U1 = 1;

static constexpr int SIDE_V0 = 2;

static constexpr int SIDE_V1 = 3;

/* Exterior trim of a cut surface, not one of the four untrimmed parameter edges. */
static constexpr int SIDE_TRIM = 5;

struct Vec3 {
  float v[3];
  Vec3()
  {
    zero_v3(v);
  }
};

struct EdgeSample {
  float p[3];
  float d1[3];
  float d2[3];
  float d3[3];
  float uv[2];
  bool stock = false;
  bool has_d3 = false;
};

struct Jet {
  float p[3];
  float du[3];
  float dv[3];
  float duu[3];
  float duv[3];
  float dvv[3];
  float duuu[3];
  float duuv[3];
  float duvv[3];
  float dvvv[3];
  bool stock = false;
  bool has_d3 = false;
};

bool is_surface(const Nurb *nu);

bool eval_jet(Object *ob, const Nurb *nu, float u, float v, const bool want_d3, Jet &jet);

bool side_is_boundary(const Nurb *nu, const int side);

bool sample_boundary(Object *ob,
                     const Nurb *nu,
                     const int side,
                     const float t,
                     const bool want_d3,
                     EdgeSample &sample);

struct TrimUV {
  float x, y;
};

/* Exterior trim, in normalized UV. `pts` is the visible cut (not the untrimmed
 * parameter rectangle). `poly` is the whole trim, used to decide which way is
 * outside the kept region. */
struct TrimChain {
  bool valid = false;
  bool closed = false;
  /** Explicit coedge: use exact normalized endpoints and the owning loop's outward side. */
  bool logical_edge = false;
  float outward_sign = 0.0f;
  Vector<TrimUV> pts;
  Vector<TrimUV> poly;
};

void trim_chain_from_surface(const Nurb *nu, TrimChain &out);

/** Resolve exactly the selected coedge, never an automatically chosen trim or parameter side. */
bool trim_chain_from_logical_edge(
    const Curve &curve, const Nurb &surface, int edge_id, TrimChain &out, const char **r_err);

bool sample_visible(Object *ob,
                    const Nurb *nu,
                    const int side,
                    const TrimChain *chain,
                    const float t,
                    const bool want_d3,
                    EdgeSample &sample);

void curve_domain(const float *knots, const int knot_count, const int order, float &t0, float &t1);

float greville_norm(
    const float *knots, const int index, const int degree, const float t0, const float t1);

void reverse_knots(const float *U, const int count, Vector<float> &out);

/* Row k = 0 is the boundary. Higher k steps inward. Knot reversal for an end
 * edge is internal, so callers always pass derivatives aimed into the patch. */
bool fit_cross_rows(const Nurb *nu,
                    const bool cross_u,
                    const bool at_end,
                    const int continuity,
                    const Vec3 *pos,
                    const Vec3 *d1,
                    const Vec3 *d2,
                    const Vec3 *d3,
                    Vec3 *rows,
                    bool &approx,
                    const char **r_err);

}  // namespace blender
