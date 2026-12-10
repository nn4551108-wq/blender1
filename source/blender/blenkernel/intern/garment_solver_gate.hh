/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Frozen before the production solver was tuned.
 * The candidate numbers are the Cloth structural-spring law
 * (SIM_mass_spring stretch force k*(L-L0), k = tension/avg_spring_len,
 * sewing rest length 0 in cloth.cc) and XPBD's evaluate_distance_constraint
 * on the same rectangles. G2.6 has no measured batch, so every result is
 * uncalibrated.
 *
 * Decision: new path. Neither candidate evaluates stretch in the grain frame,
 * and neither keeps one stiffness across mesh sizes. Cloth sewing rest length
 * is 0 and a triangle mesh grows no shear springs. XPBD has no orthotropic
 * membrane; its compliance term is divided by dt^2.
 */

#pragma once

namespace blender::bke::garment_gate {

constexpr char GARMENT_SOLVER_GATE_DECISION[] = "new";
constexpr char GARMENT_SOLVER_GATE_CONCLUSION[] =
    "new path: Cloth and XPBD keep stretch on mesh edges, so one profile cannot follow the grain "
    "or stay mesh-independent; Cloth sewing rest length is 0 and triangle faces add no shear "
    "springs; XPBD has no orthotropic membrane and multiplies compliance by 1/dt^2.";

constexpr double GARMENT_SYNTH_WARP = 4000.0;
constexpr double GARMENT_SYNTH_WEFT = 1000.0;
constexpr double GARMENT_SYNTH_SHEAR = 400.0;
constexpr double GARMENT_SYNTH_BEND = 1.0e-3;
constexpr double GARMENT_SYNTH_DENSITY = 0.20;
constexpr double GARMENT_SYNTH_FRICTION = 0.30;
constexpr double GARMENT_SYNTH_THICKNESS_MM = 0.40;
constexpr double GARMENT_SYNTH_EXTENSION = 0.01;
constexpr double GARMENT_SYNTH_GREEN = 0.5 * ((1.0 + GARMENT_SYNTH_EXTENSION) *
                                              (1.0 + GARMENT_SYNTH_EXTENSION) - 1.0);
constexpr double GARMENT_SYNTH_GAMMA = 0.02;

constexpr double GARMENT_FROZEN_MESH_RATIO = 0.05;
constexpr double GARMENT_FROZEN_MEMBRANE_ABS = 1.0e-3;
constexpr double GARMENT_FROZEN_TIP_REL = 0.08;
constexpr double GARMENT_FROZEN_DT_RATIO = 0.05;
constexpr double GARMENT_FROZEN_ITER_RATIO = 0.05;
constexpr double GARMENT_FROZEN_UNIT_ABS = 1.0e-5;
constexpr double GARMENT_FROZEN_REST_REL = 1.0e-9;
constexpr double GARMENT_FROZEN_CREASE_OFF = 0.15;
constexpr double GARMENT_FROZEN_CREASE_ERR = 0.12;
constexpr double GARMENT_FROZEN_CREASE_RAD = 1.0;
constexpr int GARMENT_FROZEN_ITERS_A = 8;
constexpr int GARMENT_FROZEN_ITERS_B = 16;
constexpr double GARMENT_FROZEN_DT_A = 0.01;
constexpr double GARMENT_FROZEN_DT_B = 0.02;

constexpr double GARMENT_BEAM_LENGTH = 0.10;
constexpr double GARMENT_BEAM_WIDTH = 0.02;
constexpr double GARMENT_BEAM_CLAMP = 0.01;
constexpr double GARMENT_BEAM_FLEX = 0.09;
constexpr double GARMENT_BEAM_TIP = 0.004;
constexpr double GARMENT_BEAM_LOAD = GARMENT_BEAM_TIP * 3.0 * GARMENT_SYNTH_BEND * GARMENT_BEAM_WIDTH /
                                     (GARMENT_BEAM_FLEX * GARMENT_BEAM_FLEX * GARMENT_BEAM_FLEX);

constexpr double GARMENT_DRAPE_SIZE = 0.16;
constexpr double GARMENT_DRAPE_PIN = 0.02;

/** Cloth, tension = ClothSimSettings default, 1% X stretch, square 0.1 m. */
constexpr double GARMENT_GATE_CLOTH_Y_N4 = 940.8877796454809;
constexpr double GARMENT_GATE_CLOTH_Y_N16 = 3319.023976245502;
constexpr double GARMENT_GATE_CLOTH_Y_RATIO = 3.5275449931936453;
constexpr double GARMENT_GATE_CLOTH_GRAIN_RATIO = 1.0;
constexpr double GARMENT_GATE_CLOTH_SEW_REST_M = 0.0;
constexpr int GARMENT_GATE_CLOTH_SHEAR_SPRINGS = 0;
constexpr double GARMENT_GATE_CLOTH_REST_REL = 0.0;
constexpr double GARMENT_GATE_CLOTH_DT_STIFFNESS_RATIO = 1.0;
constexpr int GARMENT_GATE_CLOTH_CHANGE_SITES = 4;

/** XPBD distance constraint. Compliance 0.001 m/N, so the settled edge stiffness is 1000 N/m. */
constexpr double GARMENT_GATE_XPBD_Y_N4 = 1753.7312894092618;
constexpr double GARMENT_GATE_XPBD_Y_N16 = 1566.2312894092743;
constexpr double GARMENT_GATE_XPBD_Y_RATIO = 0.8930851030985789;
constexpr double GARMENT_GATE_XPBD_GRAIN_RATIO = 1.0;
constexpr double GARMENT_GATE_XPBD_FACTOR_RATIO = 4.0;
constexpr double GARMENT_GATE_XPBD_EXTENSION_RATIO = 1.0;
constexpr double GARMENT_GATE_XPBD_LAMBDA_RATIO = 4.0;
constexpr double GARMENT_GATE_XPBD_EXTENSION_M = 0.001;
constexpr int GARMENT_GATE_XPBD_MEMBRANE_CONSTRAINTS = 0;
constexpr int GARMENT_GATE_XPBD_CHANGE_SITES = 3;

/** Filled from the timed probe. Zero until that run is recorded. */
constexpr double GARMENT_GATE_CLOTH_EVAL_MS = 0.0;
constexpr double GARMENT_GATE_XPBD_EVAL_MS = 0.0;

}  // namespace blender::bke::garment_gate
