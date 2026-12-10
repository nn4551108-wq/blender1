/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * A solved sketch in a geometry set (GN9 of memo/geometry_nodes_port_plan.md).
 */

#include <algorithm>

#include "DNA_curve_types.h"

#include "BKE_curve_geometry_io.hh"
#include "BKE_geometry_set.hh"
#include "BKE_lib_id.hh"

#include "BLI_listbase.hh"
#include "BLI_memory_counter.hh"

namespace blender::bke {

/* -------------------------------------------------------------------- */
/** \name Geometry Component Implementation
 * \{ */

/** A copy outside of Main, as an evaluated copy is made: it keeps the system properties. */
static Curve *sketch_curve_copy(const Curve *curve)
{
  return id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &curve->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
}

SketchComponent::SketchComponent() : GeometryComponent(GeometryComponent::Type::Sketch) {}

SketchComponent::~SketchComponent()
{
  this->clear();
}

GeometryComponentPtr SketchComponent::copy() const
{
  SketchComponent *new_component = new SketchComponent();
  if (curve_ != nullptr) {
    new_component->curve_ = sketch_curve_copy(curve_);
    new_component->transform_ = transform_;
    new_component->source_ = source_;
    new_component->ownership_ = GeometryOwnershipType::Owned;
  }
  return GeometryComponentPtr(new_component);
}

void SketchComponent::clear()
{
  BLI_assert(this->is_mutable() || this->is_expired());
  if (curve_ != nullptr && ownership_ == GeometryOwnershipType::Owned) {
    BKE_id_free(nullptr, curve_);
  }
  curve_ = nullptr;
  transform_ = float4x4::identity();
  source_ = nullptr;
}

bool SketchComponent::has_sketch() const
{
  return curve_ != nullptr;
}

void SketchComponent::replace(Curve *curve,
                              const float4x4 &transform,
                              const Object *source,
                              const GeometryOwnershipType ownership)
{
  BLI_assert(this->is_mutable());
  this->clear();
  curve_ = curve;
  transform_ = transform;
  source_ = source;
  ownership_ = ownership;
}

const Curve *SketchComponent::get() const
{
  return curve_;
}

const float4x4 &SketchComponent::transform() const
{
  return transform_;
}

void SketchComponent::transform_by(const float4x4 &matrix)
{
  BLI_assert(this->is_mutable());
  transform_ = matrix * transform_;
}

const Object *SketchComponent::source() const
{
  return source_;
}

bool SketchComponent::is_empty() const
{
  return curve_ == nullptr;
}

bool SketchComponent::owns_direct_data() const
{
  return curve_ == nullptr || ownership_ == GeometryOwnershipType::Owned;
}

void SketchComponent::ensure_owns_direct_data()
{
  BLI_assert(this->is_mutable());
  if (curve_ != nullptr && ownership_ != GeometryOwnershipType::Owned) {
    curve_ = sketch_curve_copy(curve_);
    ownership_ = GeometryOwnershipType::Owned;
  }
}

void SketchComponent::count_memory(MemoryCounter &memory) const
{
  if (curve_ == nullptr) {
    return;
  }
  memory.add(curve_io::memory_usage(*curve_));
}

/** \} */

}  // namespace blender::bke
