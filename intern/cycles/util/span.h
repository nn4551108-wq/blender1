/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

/* Host side only, GPU kernels can't use std::span. */

#include <span>

CCL_NAMESPACE_BEGIN

using std::span;

CCL_NAMESPACE_END
