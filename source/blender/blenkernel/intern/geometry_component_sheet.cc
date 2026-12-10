/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Sheet bodies in a geometry set (GN1, GN4 of memo/geometry_nodes_port_plan.md).
 */

#include <atomic>
#include <cmath>
#include <limits>
#include <random>
#include <sstream>

#include "DNA_curve_types.h"

#include "BKE_anonymous_attribute_id.hh"
#include "BKE_curve_geometry_io.hh"
#include "BKE_geometry_set.hh"
#include "BKE_lib_id.hh"

#include "BLI_listbase.hh"
#include "BLI_memory_counter.hh"
#include "BLI_serialize.hh"
#include "attribute_storage_access.hh"

namespace blender::bke {

static uint64_t new_sheet_identity()
{
  static std::atomic<uint64_t> next{(uint64_t(std::random_device{}()) << 32) |
                                    uint64_t(std::random_device{}()) | 1};
  return next.fetch_add(1, std::memory_order_relaxed);
}

SheetBodyVersion::SheetBodyVersion() : token(std::to_string(new_sheet_identity())) {}

/* -------------------------------------------------------------------- */
/** \name Geometry Component Implementation
 * \{ */

/** A copy outside of Main, as an evaluated copy is made. */
static Curve *sheet_curve_copy(const Curve *curve)
{
  return id_cast<Curve *>(BKE_id_copy_ex(
      nullptr, &curve->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
}

SheetComponent::SheetComponent() : GeometryComponent(GeometryComponent::Type::Sheet) {}

SheetComponent::~SheetComponent()
{
  this->clear();
}

GeometryComponentPtr SheetComponent::copy() const
{
  SheetComponent *new_component = new SheetComponent();
  for (const Body &body : bodies_) {
    new_component->bodies_.append({sheet_curve_copy(body.curve),
                                   body.transform,
                                   GeometryOwnershipType::Owned,
                                   body.version,
                                   body.status,
                                   body.identity,
                                   body.path});
  }
  new_component->body_attributes_ = body_attributes_;
  new_component->empty_paths = empty_paths;
  return GeometryComponentPtr(new_component);
}

void SheetComponent::clear()
{
  BLI_assert(this->is_mutable() || this->is_expired());
  for (Body &body : bodies_) {
    if (body.ownership == GeometryOwnershipType::Owned) {
      BKE_id_free(nullptr, body.curve);
    }
  }
  bodies_.clear();
  body_attributes_ = AttributeStorage();
  empty_paths.clear();
}

bool SheetComponent::has_sheet() const
{
  return !bodies_.is_empty();
}

void SheetComponent::replace(Curve *curve,
                             const float4x4 &transform,
                             const GeometryOwnershipType ownership,
                             SheetBodyVersionPtr version)
{
  BLI_assert(this->is_mutable());
  this->clear();
  this->add(curve, transform, ownership, std::move(version));
}

void SheetComponent::add(Curve *curve,
                         const float4x4 &transform,
                         const GeometryOwnershipType ownership,
                         SheetBodyVersionPtr version)
{
  BLI_assert(this->is_mutable());
  if (curve != nullptr) {
    bodies_.append({curve,
                    transform,
                    ownership,
                    version ? std::move(version) : std::make_shared<const SheetBodyVersion>()});
    const uint64_t token = new_sheet_identity();
    bodies_.last().identity = {token, token, 0};
    for (auto domain : {AttrDomain::SheetBody,
                        AttrDomain::SheetFace,
                        AttrDomain::SheetEdge,
                        AttrDomain::SheetVertex})
    {
      body_attributes_.resize(domain, domain_size(domain));
    }
  }
}

void SheetComponent::add_copy(const Curve &curve,
                              const float4x4 &transform,
                              SheetBodyVersionPtr version)
{
  this->add(sheet_curve_copy(&curve), transform, GeometryOwnershipType::Owned, std::move(version));
}

const SheetBodyVersionPtr &SheetComponent::version(const int index) const
{
  static const SheetBodyVersionPtr empty;
  return bodies_.index_range().contains(index) ? bodies_[index].version : empty;
}

const SheetComponent::Status &SheetComponent::status(const int index) const
{
  static const Status empty;
  return bodies_.index_range().contains(index) ? bodies_[index].status : empty;
}

void SheetComponent::set_status(const int index, Status status)
{
  BLI_assert(this->is_mutable());
  if (bodies_.index_range().contains(index)) {
    bodies_[index].status = std::move(status);
  }
}

const SheetComponent::Identity &SheetComponent::identity(const int index) const
{
  static const Identity empty;
  return bodies_.index_range().contains(index) ? bodies_[index].identity : empty;
}
void SheetComponent::set_identity(const int index, Identity identity)
{
  BLI_assert(is_mutable());
  if (bodies_.index_range().contains(index)) {
    bodies_[index].identity = identity;
  }
}

Curve *SheetComponent::release()
{
  BLI_assert(this->is_mutable());
  if (bodies_.is_empty()) {
    return nullptr;
  }
  Body body = bodies_[0];
  Vector<int> remaining;
  for (const int i : IndexRange(1, bodies_.size() - 1)) {
    remaining.append(i);
  }
  SheetComponent attributes;
  /* Gather only the attributes: copying all remaining B-reps on every release is quadratic. */
  for (const int i : remaining) {
    Body ref = bodies_[i];
    ref.ownership = GeometryOwnershipType::ReadOnly;
    attributes.bodies_.append(std::move(ref));
  }
  attributes.transfer_attributes(*this, remaining);
  body_attributes_ = std::move(attributes.body_attributes_);
  attributes.bodies_.clear();
  bodies_.remove(0);
  return (body.ownership == GeometryOwnershipType::Owned) ? body.curve :
                                                            sheet_curve_copy(body.curve);
}

int SheetComponent::bodies_num() const
{
  return int(bodies_.size());
}

const Curve *SheetComponent::get(const int index) const
{
  return bodies_.index_range().contains(index) ? bodies_[index].curve : nullptr;
}

Curve *SheetComponent::get_for_write(const int index)
{
  BLI_assert(this->is_mutable());
  if (!bodies_.index_range().contains(index)) {
    return nullptr;
  }
  Body &body = bodies_[index];
  body.version = std::make_shared<const SheetBodyVersion>();
  if (body.ownership == GeometryOwnershipType::ReadOnly) {
    body.curve = sheet_curve_copy(body.curve);
    body.ownership = GeometryOwnershipType::Owned;
  }
  return body.curve;
}

const float4x4 &SheetComponent::transform(const int index) const
{
  static const float4x4 identity = float4x4::identity();
  return bodies_.index_range().contains(index) ? bodies_[index].transform : identity;
}

void SheetComponent::transform_all(const float4x4 &matrix)
{
  BLI_assert(this->is_mutable());
  for (Body &body : bodies_) {
    body.transform = matrix * body.transform;
  }
}

bool SheetComponent::is_empty() const
{
  /* An empty branch is data even when it contains no body. Native cleanup, Join and Bake
   * must not erase it just because there is nothing to draw. */
  if (!empty_paths.is_empty()) {
    return false;
  }
  for (const Body &body : bodies_) {
    if (!BLI_listbase_is_empty(&body.curve->sheet_faces)) {
      return false;
    }
  }
  return true;
}

bool SheetComponent::owns_direct_data() const
{
  for (const Body &body : bodies_) {
    if (body.ownership != GeometryOwnershipType::Owned) {
      return false;
    }
  }
  return true;
}

void SheetComponent::ensure_owns_direct_data()
{
  BLI_assert(this->is_mutable());
  for (Body &body : bodies_) {
    if (body.ownership != GeometryOwnershipType::Owned) {
      body.curve = sheet_curve_copy(body.curve);
      body.ownership = GeometryOwnershipType::Owned;
    }
  }
}

void SheetComponent::count_memory(MemoryCounter &memory) const
{
  body_attributes_.count_memory(memory);
  for (const Body &body : bodies_) {
    memory.add(curve_io::memory_usage(*body.curve));
  }
}

static const Map<StringRef, AttrBuiltinInfo> &builtin_attributes()
{
  static const Map<StringRef, AttrBuiltinInfo> values = [] {
    Map<StringRef, AttrBuiltinInfo> result;
    auto add = [&](StringRef name, AttrDomain domain) {
      AttrBuiltinInfo info(domain, AttrType::Int32);
      info.deletable = false;
      result.add(name, info);
    };
    for (StringRef name : {"sheet_owner_low",
                           "sheet_owner_high",
                           "sheet_occurrence_low",
                           "sheet_occurrence_high",
                           "sheet_parent_low",
                           "sheet_parent_high"})
    {
      add(name, AttrDomain::SheetBody);
    }
    add("sheet_face_id", AttrDomain::SheetFace);
    add("sheet_edge_id", AttrDomain::SheetEdge);
    add("sheet_vertex_id", AttrDomain::SheetVertex);
    return result;
  }();
  return values;
}
static GAttributeReader read_builtin(const SheetComponent &sheet, StringRef name)
{
  const auto *info = builtin_attributes().lookup_ptr(name);
  if (!info) {
    return {};
  }
  Array<int> values(sheet.domain_size(info->domain));
  for (const int body : IndexRange(sheet.bodies_num())) {
    const auto range = sheet.domain_range(info->domain, body);
    if (info->domain == AttrDomain::SheetBody) {
      const auto &id = sheet.identity(body);
      const uint64_t token = name.startswith("sheet_owner_")      ? id.owner :
                             name.startswith("sheet_occurrence_") ? id.occurrence :
                                                                    id.parent;
      values[body] = int32_t(uint32_t(token >> (name.endswith("_high") ? 32 : 0)));
    }
    else {
      values.as_mutable_span().slice(range).copy_from(sheet.domain_ids(info->domain, body));
    }
  }
  return {VArray<int>::from_container(std::move(values)), info->domain, nullptr};
}
static const Map<StringRef, AttrUpdateOnChange> &changed_tags()
{
  static const Map<StringRef, AttrUpdateOnChange> values;
  return values;
}
static const Set<StringRef> &array_storage_required()
{
  static const Set<StringRef> values;
  return values;
}
static constexpr AttributeAccessorFunctions get_sheet_accessor_functions()
{
  AttributeAccessorFunctions fn{};
  fn.domain_supported = [](const void * /*owner*/, const AttrDomain domain) {
    return ELEM(domain,
                AttrDomain::SheetBody,
                AttrDomain::SheetFace,
                AttrDomain::SheetEdge,
                AttrDomain::SheetVertex);
  };
  fn.domain_size = [](const void *owner, const AttrDomain domain) {
    return static_cast<const SheetComponent *>(owner)->domain_size(domain);
  };
  fn.builtin_domain_and_type = [](const void * /*owner*/,
                                  const StringRef name) -> std::optional<AttributeDomainAndType> {
    const AttrBuiltinInfo *info = builtin_attributes().lookup_ptr(name);
    if (!info) {
      return std::nullopt;
    }
    return AttributeDomainAndType{info->domain, info->type};
  };
  fn.get_builtin_default = [](const void * /*owner*/, StringRef name) -> GPointer {
    const AttrBuiltinInfo &info = builtin_attributes().lookup(name);
    return info.default_value;
  };
  fn.lookup_meta_data = [](const void *owner, StringRef name) -> std::optional<AttributeMetaData> {
    const SheetComponent &sheet = *static_cast<const SheetComponent *>(owner);
    const AttributeStorage &storage = sheet.body_attributes();
    if (const auto *info = builtin_attributes().lookup_ptr(name)) {
      return AttributeMetaData{info->domain, info->type};
    }
    const Attribute *attr = storage.lookup(name);
    if (!attr) {
      return std::nullopt;
    }
    return AttributeMetaData{attr->domain(), attr->data_type()};
  };
  fn.lookup = [](const void *owner, const StringRef name) -> GAttributeReader {
    const SheetComponent &sheet = *static_cast<const SheetComponent *>(owner);
    if (builtin_attributes().contains(name)) {
      return read_builtin(sheet, name);
    }
    const AttributeStorage &storage = sheet.body_attributes();
    const Attribute *attribute = storage.lookup(name);
    if (!attribute) {
      return {};
    }
    return attribute_to_reader(
        *attribute, attribute->domain(), sheet.domain_size(attribute->domain()));
  };
  fn.adapt_domain = [](const void *owner,
                       const GVArray &varray,
                       const AttrDomain from_domain,
                       const AttrDomain to_domain) {
    if (from_domain == to_domain) {
      return varray;
    }
    /* Body data has one unambiguous value on every owned logical element. Reverse or
     * incidence-based reductions need an explicit operation and are not guessed here. */
    if (from_domain == AttrDomain::SheetBody &&
        ELEM(to_domain, AttrDomain::SheetFace, AttrDomain::SheetEdge, AttrDomain::SheetVertex))
    {
      const SheetComponent &sheet = *static_cast<const SheetComponent *>(owner);
      GArray<> result(varray.type(), sheet.domain_size(to_domain));
      GArray<> value(varray.type(), 1);
      for (const int body : IndexRange(sheet.bodies_num())) {
        const auto range = sheet.domain_range(to_domain, body);
        if (!range.is_empty()) {
          varray.get(body, value[0]);
          varray.type().fill_assign_n(
              value[0], result.as_mutable_span().slice(range).data(), range.size());
        }
      }
      return GVArray::from_garray(std::move(result));
    }
    return GVArray{};
  };
  fn.foreach_attribute = [](const void *owner,
                            const FunctionRef<void(const AttributeIter &)> fn,
                            const AttributeAccessor &accessor) {
    const SheetComponent &sheet = *static_cast<const SheetComponent *>(owner);
    for (const auto item : builtin_attributes().items()) {
      AttributeIter iter(StringRefNull(item.key.data()),
                         item.value.domain,
                         item.value.type,
                         [&]() { return read_builtin(sheet, item.key); });
      iter.is_builtin = true;
      iter.accessor = &accessor;
      fn(iter);
      if (iter.is_stopped()) {
        return;
      }
    }
    const AttributeStorage &storage = sheet.body_attributes();
    for (const Attribute &attribute : storage) {
      const auto get_fn = [&]() {
        return attribute_to_reader(
            attribute, attribute.domain(), sheet.domain_size(attribute.domain()));
      };
      AttributeIter iter(attribute.name(), attribute.domain(), attribute.data_type(), get_fn);
      iter.is_builtin = builtin_attributes().contains(attribute.name());
      iter.storage_type = attribute.storage_type();
      iter.accessor = &accessor;
      fn(iter);
      if (iter.is_stopped()) {
        break;
      }
    }
  };
  fn.lookup_validator = [](const void * /*owner*/, const StringRef name) -> AttributeValidator {
    const AttrBuiltinInfo *info = builtin_attributes().lookup_ptr(name);
    if (!info) {
      return {};
    }
    return info->validator;
  };
  fn.lookup_for_write = [](void *owner, const StringRef name) -> GAttributeWriter {
    if (builtin_attributes().contains(name)) {
      return {};
    }
    SheetComponent &sheet = *static_cast<SheetComponent *>(owner);
    AttributeStorage &storage = sheet.body_attributes_for_write();
    Attribute *attribute = storage.lookup(name);
    if (!attribute) {
      return {};
    }
    return attribute_to_writer(
        &sheet, changed_tags(), sheet.domain_size(attribute->domain()), *attribute);
  };
  fn.remove = [](void *owner, const StringRef name) -> bool {
    SheetComponent &sheet = *static_cast<SheetComponent *>(owner);
    AttributeStorage &storage = sheet.body_attributes_for_write();
    if (const AttrBuiltinInfo *info = builtin_attributes().lookup_ptr(name)) {
      if (!info->deletable) {
        return false;
      }
    }
    const std::optional<AttrUpdateOnChange> fn = changed_tags().lookup_try(name);
    const bool removed = storage.remove(name);
    if (!removed) {
      return false;
    }
    if (fn) {
      (*fn)(owner);
    }
    return true;
  };
  fn.add = [](void *owner,
              const StringRef name,
              const AttrDomain domain,
              const AttrType type,
              const AttributeInit &initializer) {
    if (!ELEM(domain,
              AttrDomain::SheetBody,
              AttrDomain::SheetFace,
              AttrDomain::SheetEdge,
              AttrDomain::SheetVertex))
    {
      return false;
    }
    if (builtin_attributes().contains(name)) {
      return false;
    }
    SheetComponent &sheet = *static_cast<SheetComponent *>(owner);
    const int domain_size = sheet.domain_size(domain);
    AttributeStorage &storage = sheet.body_attributes_for_write();
    if (const AttrBuiltinInfo *info = builtin_attributes().lookup_ptr(name)) {
      if (info->domain != domain || info->type != type) {
        return false;
      }
    }
    if (storage.lookup(name)) {
      return false;
    }
    const bool array = array_storage_required().contains(name);
    GList data = attribute_init_to_list(type, domain_size, initializer, array);
    storage.add(name, domain, std::move(data));
    if (initializer.type != AttributeInit::Type::Construct) {
      if (const std::optional<AttrUpdateOnChange> fn = changed_tags().lookup_try(name)) {
        (*fn)(owner);
      }
    }
    return true;
  };
  fn.rename = [](void *owner,
                 const Map<StringRef, StringRef> &name_map,
                 bool overwrite) -> Set<StringRef> {
    SheetComponent &sheet = *static_cast<SheetComponent *>(owner);
    return rename_attributes(
        sheet.body_attributes_for_write(),
        name_map,
        overwrite,
        builtin_attributes(),
        array_storage_required(),
        [&](const bke::AttrDomain domain) { return sheet.domain_size(domain); },
        std::nullopt,
        {});
  };
  fn.assign_data = [](void *owner, StringRef name, const AttributeInit &initializer) {
    if (builtin_attributes().contains(name)) {
      return false;
    }
    SheetComponent &sheet = *static_cast<SheetComponent *>(owner);
    AttributeStorage &storage = sheet.body_attributes_for_write();
    Attribute *attr = storage.lookup(name);
    if (!attr) {
      return false;
    }
    GList data = attribute_init_to_list(attr->data_type(),
                                       sheet.domain_size(attr->domain()),
                                       initializer,
                                       array_storage_required().contains(name));
    attr->assign_data(std::move(data));
    if (initializer.type != AttributeInit::Type::Construct) {
      if (const std::optional<AttrUpdateOnChange> fn = changed_tags().lookup_try(name)) {
        (*fn)(owner);
      }
    }
    return true;
  };

  return fn;
}

std::optional<AttributeAccessor> SheetComponent::attributes() const
{
  static const AttributeAccessorFunctions functions = get_sheet_accessor_functions();
  return AttributeAccessor(this, functions);
}
std::optional<MutableAttributeAccessor> SheetComponent::attributes_for_write()
{
  static const AttributeAccessorFunctions functions = get_sheet_accessor_functions();
  return MutableAttributeAccessor(this, functions);
}
GeometryComponentPtr SheetComponent::gather_bodies(const Span<int> indices) const
{
  auto *result = new SheetComponent();
  result->empty_paths = empty_paths;
  for (const int i : IndexRange(bodies_num())) {
    if (!indices.contains(i)) {
      result->empty_paths.append_non_duplicates(path(i));
    }
  }
  Set<uint64_t> occurrences;
  for (const int index : indices) {
    BLI_assert(bodies_.index_range().contains(index));
    result->add_copy(*get(index), transform(index), version(index));
    result->set_status(result->bodies_num() - 1, status(index));
    auto copied_identity = identity(index);
    if (!occurrences.add(copied_identity.occurrence)) {
      copied_identity.parent = copied_identity.occurrence;
      copied_identity.occurrence = result->identity(result->bodies_num() - 1).occurrence;
    }
    result->set_identity(result->bodies_num() - 1, copied_identity);
    result->set_path(result->bodies_num() - 1, path(index));
  }
  result->transfer_attributes(*this, indices);
  result->empty_paths.remove_if([&](const Vector<int> &path) {
    for (const int body : IndexRange(result->bodies_num())) {
      if (result->path(body) == path) {
        return true;
      }
    }
    return false;
  });
  return GeometryComponentPtr(result);
}

Vector<int> SheetComponent::domain_ids(const AttrDomain domain, const int body) const
{
  Vector<int> ids;
  const Curve *curve = get(body);
  if (!curve) {
    return ids;
  }
  if (domain == AttrDomain::SheetBody) {
    return {body};
  }
  if (domain == AttrDomain::SheetFace) {
    for (const CurveSheetFace &face : curve->sheet_faces) {
      ids.append(face.face_id);
    }
  }
  else if (domain == AttrDomain::SheetEdge || domain == AttrDomain::SheetVertex) {
    Map<int, const CurveSheetEdge *> edges;
    Set<int> visited, vertices;
    for (const CurveSheetEdge &edge : curve->sheet_edges) {
      edges.add(edge.edge_id, &edge);
    }
    for (const CurveSheetEdge &edge : curve->sheet_edges) {
      vertices.add(edge.vert_a_id);
      vertices.add(edge.vert_b_id);
      if (!visited.add(edge.edge_id)) {
        continue;
      }
      const auto *partner = edges.lookup_default(edge.partner_edge_id, nullptr);
      if (partner && partner != &edge && partner->partner_edge_id == edge.edge_id) {
        visited.add(partner->edge_id);
      }
      if (domain == AttrDomain::SheetEdge) {
        ids.append(edge.edge_id);
      }
    }
    if (domain == AttrDomain::SheetVertex) {
      for (const CurveSheetVertex &v : curve->sheet_verts) {
        if (vertices.contains(v.vert_id)) {
          ids.append(v.vert_id);
        }
      }
    }
  }
  return ids;
}
IndexRange SheetComponent::domain_range(const AttrDomain domain, const int body) const
{
  if (domain == AttrDomain::SheetBody) {
    return IndexRange(body, 1);
  }
  int start = 0;
  for (int i = 0; i < body; i++) {
    start += domain_ids(domain, i).size();
  }
  return IndexRange(start, domain_ids(domain, body).size());
}
int SheetComponent::domain_size(const AttrDomain domain) const
{
  if (domain == AttrDomain::SheetBody) {
    return bodies_num();
  }
  if (!ELEM(domain, AttrDomain::SheetFace, AttrDomain::SheetEdge, AttrDomain::SheetVertex)) {
    return 0;
  }
  int total = 0;
  for (const int body : IndexRange(bodies_num())) {
    total += domain_ids(domain, body).size();
  }
  return total;
}
template<typename T>
static bool merge_attribute_values(const VArray<T> &values,
                                   const Span<int> sources,
                                   const SheetComponent::AttributeMerge merge,
                                   T &result)
{
  using Merge = SheetComponent::AttributeMerge;
  if constexpr (std::is_same_v<T, bool>) {
    if (!ELEM(merge, Merge::Minimum, Merge::Maximum)) {
      return false;
    }
    result = merge == Merge::Minimum;
    for (const int index : sources) {
      result = merge == Merge::Minimum ? result && values[index] : result || values[index];
    }
    return true;
  }
  else {
    /* A double accumulator makes the integer overflow check meaningful and avoids float
     * overflow during averaging. Vector policies are applied independently to each component. */
    auto component = [&](const int c, auto &destination) {
      using Scalar = std::remove_cvref_t<decltype(destination)>;
      double combined = 0;
      bool first = true;
      for (const int index : sources) {
        const T value = values[index];
        const double number = [&]() {
          if constexpr (std::is_arithmetic_v<T>) {
            return double(value);
          }
          else {
            return double(value[c]);
          }
        }();
        if (!std::isfinite(number)) {
          return false;
        }
        combined = first || merge == Merge::Minimum ?
                       (first ? number : std::min(combined, number)) :
                   merge == Merge::Maximum ? std::max(combined, number) :
                                             combined + number;
        first = false;
      }
      if (merge == Merge::Average) {
        combined /= sources.size();
        if constexpr (std::is_integral_v<Scalar>) {
          combined = std::round(combined);
        }
      }
      if (!std::isfinite(combined) || combined < std::numeric_limits<Scalar>::lowest() ||
          combined > std::numeric_limits<Scalar>::max())
      {
        return false;
      }
      destination = Scalar(combined);
      return true;
    };
    if constexpr (std::is_arithmetic_v<T>) {
      return component(0, result);
    }
    else {
      for (int c = 0; c < T::type_length; c++) {
        if (!component(c, result[c])) {
          return false;
        }
      }
      return true;
    }
  }
}

static bool merge_attribute_values(const GVArray &values,
                                   const Span<int> sources,
                                   const SheetComponent::AttributeMerge merge,
                                   void *destination)
{
  bool supported = false;
  values.type().to_static_type_try<float, float2, float3, float4, int, int2, int8_t, short2, bool>(
      [&]<typename T>() {
        T value{};
        supported = merge_attribute_values(values.typed<T>(), sources, merge, value);
        if (supported) {
          *static_cast<T *>(destination) = value;
        }
      });
  return supported;
}

SheetComponent::AttributeTransferResult SheetComponent::transfer_attributes(
    const SheetComponent &source,
    const Span<int> source_body_indices,
    const AttributeMerge merge,
    const StringRef name)
{
  BLI_assert(source_body_indices.size() == bodies_num());
  auto target = *attributes_for_write();
  const auto attrs = *source.attributes();
  AttributeTransferResult result;
  if (!name.is_empty()) {
    const auto metadata = attrs.lookup_meta_data(name);
    if (!metadata || attrs.is_builtin(name)) {
      result.rejected++;
      return result;
    }
  }
  for (const auto domain : {AttrDomain::SheetBody,
                            AttrDomain::SheetFace,
                            AttrDomain::SheetEdge,
                            AttrDomain::SheetVertex})
  {
    bool has_attributes = false;
    attrs.foreach_attribute([&](const AttributeIter &attribute) {
      has_attributes |= attribute.domain == domain && !attribute.is_builtin &&
                        (name.is_empty() || name == attribute.name);
    });
    if (!has_attributes) {
      continue;
    }
    Vector<Vector<int>> mapping;
    for (const int body : IndexRange(bodies_num())) {
      const int src_body = source_body_indices[body];
      if (src_body < 0 || src_body >= source.bodies_num()) {
        for ([[maybe_unused]] const int i : domain_range(domain, body)) {
          mapping.append({});
        }
        continue;
      }
      if (domain == AttrDomain::SheetBody) {
        mapping.append({src_body});
        continue;
      }
      const auto before = source.domain_ids(domain, src_body), after = domain_ids(domain, body);
      const auto src_range = source.domain_range(domain, src_body);
      const int lineage_domain = domain == AttrDomain::SheetEdge ? 0 :
                                 domain == AttrDomain::SheetFace ? 1 :
                                                                   2;
      const auto &v = version(body);
      Vector<SheetBodyVersionPtr> path;
      auto ancestor = v;
      while (ancestor && !sheet_versions_equal(ancestor, source.version(src_body)) &&
             path.size() < 1024)
      {
        path.append(ancestor);
        ancestor = ancestor->parent;
      }
      const bool changed = ancestor && !path.is_empty();
      for (const int id : after) {
        Vector<int> indices;
        if (changed) {
          Vector<int> parents{id};
          for (const auto &step : path) {
            Vector<int> next;
            for (const auto &[parent, child] : step->links[lineage_domain]) {
              if (parents.contains(child)) {
                next.append_non_duplicates(parent);
              }
            }
            parents = std::move(next);
          }
          for (const int parent : parents) {
            const int index = before.as_span().first_index_try(parent);
            if (index >= 0) {
              indices.append_non_duplicates(int(src_range.start()) + index);
            }
          }
        }
        else {
          const int index = before.as_span().first_index_try(id);
          if (index >= 0) {
            indices.append(int(src_range.start()) + index);
          }
        }
        std::sort(indices.begin(), indices.end());
        mapping.append(std::move(indices));
      }
    }
    for (const auto &indices : mapping) {
      result.conflicts += indices.size() > 1;
      result.unmapped += indices.is_empty();
    }
    attrs.foreach_attribute([&](const AttributeIter &attribute) {
      if (attribute.domain != domain || attribute.is_builtin ||
          (!name.is_empty() && name != attribute.name))
      {
        return;
      }
      const auto reader = attrs.lookup(attribute.name);
      auto writer = target.lookup_or_add_for_write_only_span(
          attribute.name, domain, attribute.data_type);
      if (!writer) {
        result.rejected++;
        return;
      }
      const CPPType &type = writer.span.type();
      for (const int i : mapping.index_range()) {
        const Span<int> indices = mapping[i];
        if (indices.size() == 1 ||
            (indices.size() > 1 && ELEM(merge, AttributeMerge::First, AttributeMerge::Last)))
        {
          reader.varray.get(merge == AttributeMerge::Last ? indices.last() : indices.first(),
                            writer.span[i]);
        }
        else {
          type.copy_assign(type.default_value(), writer.span[i]);
          if (indices.size() > 1 && merge != AttributeMerge::Default &&
              !merge_attribute_values(reader.varray, indices, merge, writer.span[i]))
          {
            result.rejected++;
          }
        }
      }
      writer.finish();
    });
  }
  return result;
}

void SheetComponent::copy_body_attributes(const SheetComponent &source,
                                          const int source_body,
                                          const int target_body)
{
  SheetComponent single;
  single.add(const_cast<Curve *>(get(target_body)),
             transform(target_body),
             GeometryOwnershipType::ReadOnly,
             version(target_body));
  single.transfer_attributes(source, Span<int>(&source_body, 1));
  auto target = *attributes_for_write();
  const auto attrs = *single.attributes();
  attrs.foreach_attribute([&](const AttributeIter &attribute) {
    if (attribute.is_builtin) {
      return;
    }
    auto writer = target.lookup_or_add_for_write_span(
        attribute.name, attribute.domain, attribute.data_type);
    if (!writer) {
      return;
    }
    const auto range = domain_range(attribute.domain, target_body);
    attrs.lookup(attribute.name).varray.materialize(writer.span.slice(range).data());
    writer.finish();
  });
}

std::string SheetComponent::export_body_data(const int index) const
{
  using namespace io::serialize;
  DictionaryValue result;
  result.append_int("schema", 1);
  result.append_str("encoding", "numeric-little-endian-hex");
  result.append_str("source_owner", std::to_string(identity(index).owner));
  result.append_str("source_occurrence", std::to_string(identity(index).occurrence));
  auto path = result.append_array("path");
  for (const int value : this->path(index)) {
    path->append_int(value);
  }
  auto records = result.append_array("attributes");
  const auto attributes = *this->attributes();
  bool valid = true;
  attributes.foreach_attribute([&](const AttributeIter &attribute) {
    if (attribute.is_builtin || attribute_name_is_anonymous(attribute.name)) {
      return;
    }
    if (attribute.data_type == AttrType::String) {
      valid = false;
      return;
    }
    const auto range = domain_range(attribute.domain, index);
    const GVArraySpan values(attribute.get().varray);
    const Span<uint8_t> bytes(static_cast<const uint8_t *>(values.slice(range).data()),
                              range.size() * values.type().size);
    static constexpr char digits[] = "0123456789abcdef";
    std::string hex;
    hex.reserve(bytes.size() * 2);
    for (const uint8_t byte : bytes) {
      hex += digits[byte >> 4];
      hex += digits[byte & 15];
    }
    auto record = records->append_dict();
    record->append_str("name", attribute.name);
    record->append_int("domain", int(attribute.domain));
    record->append_int("type", int(attribute.data_type));
    record->append_str("data", hex);
    auto ids = record->append_array("ids");
    for (const int id : domain_ids(attribute.domain, index)) {
      ids->append_int(attribute.domain == AttrDomain::SheetBody ? 0 : id);
    }
  });
  if (!valid) {
    return {};
  }
  std::ostringstream output;
  JsonFormatter().serialize(output, result);
  return output.str();
}

bool SheetComponent::import_body_data(const int index, const StringRef data)
{
  using namespace io::serialize;
  if (!curve_io::json_input_is_bounded(data) || !get(index)) {
    return false;
  }
  std::istringstream input{std::string(data)};
  const auto value = JsonFormatter().deserialize(input);
  const auto *root = value ? value->as_dictionary_value() : nullptr;
  if (!root || root->lookup_int("schema") != 1 ||
      root->lookup_str("encoding").value_or("") != "numeric-little-endian-hex")
  {
    return false;
  }
  const auto *path_data = root->lookup_array("path");
  const auto *records = root->lookup_array("attributes");
  if (!path_data || path_data->elements().size() > 64 || !records ||
      records->elements().size() > 10000)
  {
    return false;
  }
  Vector<int> path;
  for (const auto &v : path_data->elements()) {
    const auto *n = v->as_int_value();
    if (!n || n->value() < INT_MIN || n->value() > INT_MAX) {
      return false;
    }
    path.append(int(n->value()));
  }
  SheetComponent staging;
  staging.add(const_cast<Curve *>(get(index)),
              transform(index),
              GeometryOwnershipType::ReadOnly,
              version(index));
  auto attrs = *staging.attributes_for_write();
  Set<std::string> names;
  for (const auto &v : records->elements()) {
    const auto *record = v->as_dictionary_value();
    if (!record) {
      return false;
    }
    const auto name = record->lookup_str("name"), hex = record->lookup_str("data");
    const int64_t domain = record->lookup_int("domain").value_or(-1),
                  type = record->lookup_int("type").value_or(-1);
    if (!name || name->is_empty() || !hex || domain < int(AttrDomain::SheetBody) ||
        domain > int(AttrDomain::SheetVertex) || type < 0 || type > int(AttrType::Float4) ||
        type == int(AttrType::String) || builtin_attributes().contains(*name) ||
        !names.add(std::string(*name)))
    {
      return false;
    }
    const auto ids = staging.domain_ids(AttrDomain(domain), 0);
    const auto *stored_ids = record->lookup_array("ids");
    if (!stored_ids || stored_ids->elements().size() != ids.size()) {
      return false;
    }
    for (const int i : ids.index_range()) {
      const auto *id = stored_ids->elements()[i]->as_int_value();
      if (!id || id->value() != (domain == int(AttrDomain::SheetBody) ? 0 : ids[i])) {
        return false;
      }
    }
    auto writer = attrs.lookup_or_add_for_write_only_span(
        *name, AttrDomain(domain), AttrType(type));
    if (!writer || hex->size() != writer.span.size_in_bytes() * 2) {
      if (writer) {
        writer.finish();
      }
      return false;
    }
    const MutableSpan<uint8_t> bytes(static_cast<uint8_t *>(writer.span.data()),
                                     writer.span.size_in_bytes());
    auto digit = [](const char c) {
      return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
    };
    bool valid = true;
    for (const int i : bytes.index_range()) {
      const int high = digit((*hex)[i * 2]), low = digit((*hex)[i * 2 + 1]);
      if (high < 0 || low < 0) {
        valid = false;
        break;
      }
      bytes[i] = uint8_t((high << 4) | low);
    }
    writer.finish();
    if (!valid) {
      return false;
    }
  }
  copy_body_attributes(staging, 0, index);
  set_path(index, path);
  return true;
}

/** \} */

}  // namespace blender::bke
