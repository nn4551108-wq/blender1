/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Diagnostic output of the NURBS trim tessellator and GridMesh. Silent unless
 * the environment variable `BLENDER_NURBS_DEBUG` is set, so a normal session or
 * a test run does not print per-cell and per-point traces.
 */

#include <cstdio>
#include <cstdlib>

inline bool nurbs_debug_enabled()
{
  static const bool enabled = std::getenv("BLENDER_NURBS_DEBUG") != nullptr;
  return enabled;
}

#define NURBS_DLOG(...) \
  do { \
    if (nurbs_debug_enabled()) { \
      std::fprintf(stderr, __VA_ARGS__); \
    } \
  } while (0)
