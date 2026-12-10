/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * Exact legacy curve geometry shared by history bases and geometry-node disk bakes.
 * The schema contains named numeric fields, arrays and stable ID descriptors. Derived display
 * caches and runtime lineage are rebuilt. All allocations are bounded and failed reads are freed.
 */

#include <climits>
#include <cmath>
#include <limits>
#include <sstream>
#include <type_traits>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BKE_bake_data_block_map.hh"
#include "BKE_curve.hh"
#include "BKE_curve_geometry_io.hh"
#include "BKE_geometry_set.hh"
#include "BKE_idprop.hh"
#include "BKE_idtype.hh"
#include "BKE_lib_id.hh"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "DEG_depsgraph_query.hh"
#include "MEM_guardedalloc.h"

namespace blender::bke::curve_io {
using namespace io::serialize;

static constexpr int schema_version = 2;
static constexpr int64_t max_elements = 10000000;
static constexpr StringRefNull bake_property = ".sheet_bake_v1";
static constexpr StringRefNull base_property = ".sheet_history_base_v1";

struct Codec;
static void fields(Codec &a, BPoint &v);
static void fields(Codec &a, BezTriple &v);
static void fields(Codec &a, NurbTrim &v);
static void fields(Codec &a, CurveOnSurf &v);
static void fields(Codec &a, CurveSheetFace &v);
static void fields(Codec &a, CurveSheetLoop &v);
static void fields(Codec &a, CurveSheetEdge &v);
static void fields(Codec &a, CurveSheetVertex &v);
static void fields(Codec &a, CurveSheetCarrier &v);
static void fields(Codec &a, CurveSheetTag &v);
static void fields(Codec &a, CurveSharedEdge &v);
static void fields(Codec &a, CurveHistInput &v);
static void fields(Codec &a, CurveHistRef &v);
static void fields(Codec &a, CurveHistRegion &v);
static void fields(Codec &a, CurveHistArrayInstance &v);
static void fields(Codec &a, CurveHistStep &v);
static void fields(Codec &a, Nurb &v);
static void fields(Codec &a, CurveSheetCurve &v);
static void fields(Codec &a, Curve &v);

struct Codec {
  bool valid = true;
  int depth = 0;
  int64_t remaining = max_elements;
  DictionaryValue *output = nullptr;
  const DictionaryValue *input = nullptr;
  FunctionRef<void(ID &)> add_id;
  FunctionRef<ID *(const bake::BakeDataBlockID &)> resolve;

  bool consume(const int64_t count)
  {
    if (count < 0 || count > remaining) {
      valid = false;
      return false;
    }
    remaining -= count;
    return valid;
  }

  std::shared_ptr<Value> write_id(ID *id)
  {
    if (!id) {
      return std::make_shared<NullValue>();
    }
    add_id(*id);
    const bake::BakeDataBlockID key(*id);
    auto dict = std::make_shared<DictionaryValue>();
    dict->append_int("type", key.type);
    dict->append_str("name", key.id_name);
    dict->append_str("library", key.lib_name);
    return dict;
  }

  ID *read_id(const Value &data, const std::optional<ID_Type> expected = std::nullopt)
  {
    if (data.type() == eValueType::Null) {
      return nullptr;
    }
    const DictionaryValue *dict = data.as_dictionary_value();
    const auto type = dict ? dict->lookup_int("type") : std::nullopt;
    const auto name = dict ? dict->lookup_str("name") : std::nullopt;
    const auto library = dict ? dict->lookup_str("library") : std::nullopt;
    if (!type || *type < 0 || *type > SHRT_MAX || !BKE_idtype_idcode_is_valid(short(*type)) ||
        (expected && *expected != *type) || !name || !library || name->size() >= MAX_ID_NAME ||
        library->size() >= MAX_ID_NAME || name->find('\0') != StringRef::not_found ||
        library->find('\0') != StringRef::not_found)
    {
      valid = false;
      return nullptr;
    }
    ID *id = resolve(bake::BakeDataBlockID(ID_Type(*type), *name, *library));
    valid &= !id || GS(id->name) == *type;
    return valid ? id : nullptr;
  }

  void text(const char *name, char *&value)
  {
    if (output) {
      output->append(name,
                     value ? std::shared_ptr<Value>(std::make_shared<StringValue>(value)) :
                             std::shared_ptr<Value>(std::make_shared<NullValue>()));
      return;
    }
    const auto *data = input->lookup(name);
    if (!data) {
      valid = false;
      return;
    }
    if ((*data)->type() == eValueType::Null) {
      return;
    }
    const auto *str = (*data)->as_string_value();
    if (!str || str->value().find('\0') != std::string::npos || !consume(str->value().size())) {
      valid = false;
      return;
    }
    value = BLI_strdupn(str->value().data(), str->value().size());
  }

  template<typename T> std::shared_ptr<Value> write(T &value)
  {
    if constexpr (std::is_pointer_v<T>) {
      static_assert(std::is_same_v<std::remove_pointer_t<T>, Object> ||
                    std::is_same_v<std::remove_pointer_t<T>, Material>);
      return write_id(reinterpret_cast<ID *>(value));
    }
    else if constexpr (std::is_enum_v<T> || std::is_integral_v<T>) {
      return std::make_shared<IntValue>(int64_t(value));
    }
    else if constexpr (std::is_floating_point_v<T>) {
      valid &= std::isfinite(value);
      return std::make_shared<DoubleValue>(double(value));
    }
    else if constexpr (std::is_array_v<T>) {
      auto array = std::make_shared<ArrayValue>();
      for (auto &item : value) {
        array->append(write(item));
      }
      return array;
    }
    else {
      auto dict = std::make_shared<DictionaryValue>();
      DictionaryValue *previous = output;
      output = dict.get();
      fields(*this, value);
      output = previous;
      return dict;
    }
  }

  template<typename T> void read(const Value &data, T &value)
  {
    if (!valid) {
      return;
    }
    if constexpr (std::is_pointer_v<T>) {
      const ID_Type expected = std::is_same_v<std::remove_pointer_t<T>, Object> ? ID_OB : ID_MA;
      value = reinterpret_cast<T>(read_id(data, expected));
    }
    else if constexpr (std::is_enum_v<T> || std::is_integral_v<T>) {
      const IntValue *number = data.as_int_value();
      if (!number) {
        valid = false;
        return;
      }
      const int64_t n = number->value();
      value = T(n);
      valid &= int64_t(value) == n;
    }
    else if constexpr (std::is_floating_point_v<T>) {
      const DoubleValue *number = data.as_double_value();
      if (!number) {
        valid = false;
        return;
      }
      value = T(number->value());
      valid &= std::isfinite(value);
    }
    else if constexpr (std::is_array_v<T>) {
      const ArrayValue *array = data.as_array_value();
      if (!array || array->elements().size() != std::extent_v<T>) {
        valid = false;
        return;
      }
      int i = 0;
      for (auto &item : value) {
        read(*array->elements()[i++], item);
      }
    }
    else {
      const DictionaryValue *dict = data.as_dictionary_value();
      if (!dict || ++depth > 32) {
        valid = false;
        return;
      }
      const DictionaryValue *previous = input;
      input = dict;
      fields(*this, value);
      input = previous;
      depth--;
    }
  }

  template<typename T> void field(const char *name, T &value)
  {
    if (output) {
      output->append(name, write(value));
    }
    else if (const auto *data = input->lookup(name)) {
      const bool was_valid = valid;
      read(**data, value);
      if (was_valid && !valid && getenv("SHEET_IO_DEBUG")) {
        printf("SHEET_IO invalid field: %s\n", name);
      }
    }
    else {
      valid = false;
    }
  }

  template<typename T> void field(const char *name, ListBaseT<T> &list)
  {
    if (output) {
      auto array = output->append_array(name);
      for (T &item : list) {
        array->append(write(item));
      }
      return;
    }
    const ArrayValue *array = input->lookup_array(name);
    if (!valid || !array || array->elements().size() > remaining) {
      valid = false;
      return;
    }
    remaining -= array->elements().size();
    for (const auto &data : array->elements()) {
      T *item = MEM_new<T>(__func__);
      BLI_addtail(&list, item);
      read(*data, *item);
      if (!valid) {
        break;
      }
    }
  }

  template<typename T> void array(const char *name, T *&values, const int64_t size)
  {
    if (output) {
      if (!values) {
        output->append(name, std::make_shared<NullValue>());
        return;
      }
      auto array = output->append_array(name);
      for (int64_t i = 0; i < size; i++) {
        array->append(write(values[i]));
      }
      return;
    }
    const auto *data = input->lookup(name);
    if (!valid || !data || size < 0 || size > remaining) {
      valid = false;
      return;
    }
    if ((*data)->type() == eValueType::Null) {
      return;
    }
    const ArrayValue *array = (*data)->as_array_value();
    if (!array || array->elements().size() != size) {
      valid = false;
      return;
    }
    remaining -= size;
    values = MEM_new_array_zeroed<T>(size, __func__);
    for (int64_t i = 0; i < size && valid; i++) {
      read(*array->elements()[i], values[i]);
    }
  }
};

#define F(member) a.field(#member, v.member)
static void fields(Codec &a, BPoint &v)
{
  F(vec);
  F(tilt);
  F(weight);
  F(f1);
  F(hide);
  F(radius);
}

static void fields(Codec &a, BezTriple &v)
{
  F(vec);
  F(tilt);
  F(weight);
  F(radius);
  F(ipo);
  F(h1);
  F(h2);
  F(f1);
  F(f2);
  F(f3);
  F(hide);
  F(easing);
  F(back);
  F(amplitude);
  F(period);
  F(auto_handle_type);
}

static void fields(Codec &a, NurbTrim &v)
{
  F(type);
  F(flag);
  F(owner_id);
  F(surf_curve_id);
  F(nurb_list);
}

static void fields(Codec &a, CurveOnSurf &v)
{
  F(host_nu_index);
  F(curve_id);
  F(owner_id);
  F(flag);
  F(trim_type);
  F(name);
  F(host);
  F(nurb_list);
}

static void fields(Codec &a, CurveSheetFace &v)
{
  F(face_id);
  F(nu_index);
  F(flag);
  F(role);
  F(tolerance);
  F(carrier_id);
  F(sense);
}

static void fields(Codec &a, CurveSheetLoop &v)
{
  F(loop_id);
  F(face_id);
  F(kind);
  F(flag);
}

static void fields(Codec &a, CurveSheetEdge &v)
{
  F(edge_id);
  F(loop_id);
  F(face_id);
  F(nu_index);
  F(partner_edge_id);
  F(shared_edge_id);
  F(side);
  F(flag);
  F(tolerance);
  F(a);
  F(b);
  F(continuity);
  F(reversed);
  F(vert_a_id);
  F(vert_b_id);
  F(surf_curve_id);
  F(curve_id);
  F(t0);
  F(t1);
  F(loop_order);
  F(blend_kind);
  F(blend_radius);
  F(blend_distance_b);
  F(blend_setback);
}

static void fields(Codec &a, CurveSheetVertex &v)
{
  F(vert_id);
  F(flag);
  F(co);
  F(p);
  F(tol);
}

static void fields(Codec &a, CurveSheetCarrier &v)
{
  F(carrier_id);
  F(nu_index);
  F(kind);
  F(flag);
  F(origin);
  F(axis);
  F(normal);
  F(radius);
  F(radius2);
  F(angle);
  F(tol);
}

static void fields(Codec &a, CurveSheetTag &v)
{
  F(elem_id);
  F(elem_kind);
  F(role);
  F(step_id);
  F(source_kind);
  F(sub_depth);
  F(source_key);
  F(parent_elem);
  F(sub_path);
}

static void fields(Codec &a, CurveSharedEdge &v)
{
  F(edge_id);
  F(flag);
  F(nu_index_a);
  F(nu_index_b);
  F(trim_index_a);
  F(trim_index_b);
  F(trim_owner_a);
  F(trim_owner_b);
  F(from_edit_a);
  F(from_edit_b);
  F(radius);
  F(name);
  F(tolerance);
  F(face_id_a);
  F(face_id_b);
  F(ob_a);
  F(ob_b);
}

static void fields(Codec &a, CurveHistInput &v)
{
  F(nu_index);
  F(from_edit);
  F(continuity);
  F(role);
  F(sketch_uids);
  F(ob);
}

static void fields(Codec &a, CurveHistRef &v)
{
  F(elem_kind);
  F(role);
  F(fallback_id);
  F(source_kind);
  F(source_key);
  F(step_id);
  F(sub_depth);
  F(sub_path);
  F(probe);
}

static void fields(Codec &a, CurveHistRegion &v)
{
  F(keys_num);
  F(inside);
  F(keys);
}

static void fields(Codec &a, CurveHistArrayInstance &v)
{
  F(index);
  F(flag);
  F(object);
}

static void fields(Codec &a, CurveHistStep &v)
{
  F(type);
  F(flag);
  F(step_id);
  F(owner_id);
  F(out_trim_owner);
  F(out_nu_index);
  F(edge_id);
  F(param_count);
  F(param_radius);
  F(param_depth);
  F(param_angle);
  F(param_profile);
  F(param_operation);
  F(param_reverse);
  F(param_keep_original);
  F(dim_radius);
  F(dim_depth);
  F(dim_angle);
  F(dim_count);
  F(dim_flag);
  F(name_radius);
  F(name_depth);
  F(name_angle);
  F(name_count);
  F(expr_radius);
  F(expr_depth);
  F(expr_angle);
  F(expr_count);
  F(extrude_dir);
  F(revolve_axis);
  F(revolve_center);
  F(patch_tension);
  F(patch_tol_g0);
  F(patch_tol_g1);
  F(patch_uv_flow);
  F(patch_degree);
  F(patch_points_u);
  F(patch_points_v);
  F(patch_energy);
  F(patch_quad_corners);
  F(patch_planar);
  F(out_role);
  F(param_clamp_end);
  F(sheet_tol);
  F(sheet_radius_end);
  F(sheet_setback);
  F(sheet_distance_b);
  F(sheet_law_dir);
  F(sheet_extend_side);
  F(sheet_anchor);
  F(sheet_scale);
  F(sheet_center);
  F(sheet_height);
  F(sheet_blur);
  F(sheet_source);
  F(sheet_relief_flag);
  F(sheet_rise);
  F(sheet_width);
  F(sheet_base);
  F(sheet_profile);
  F(sheet_image);
  if (v.type == CU_HIST_SHEET_TRANSFORM) {
    F(sheet_transform);
  }
  if (v.type == CU_HIST_SHEET_ARRAY) {
    F(sheet_array_mode);
    F(sheet_array_count);
    F(sheet_array_count_b);
    F(sheet_array_flag);
    F(sheet_array_path_edge_id);
    F(sheet_array_spacing);
    F(sheet_array_angle);
    F(sheet_array_direction);
    F(sheet_array_direction_b);
    F(sheet_array_axis_point);
    F(sheet_array_axis);
    F(sheet_array_up);
    F(sheet_array_margin);
    F(sheet_array_instances);
  }
  F(inputs);
  F(refs);
  F(regions);
  F(out_surf);
}

static void fields(Codec &a, Nurb &v)
{
  F(type);
  F(mat_nr);
  F(hide);
  F(flag);
  F(pntsu);
  F(pntsv);
  F(flag2);
  F(resol_trim);
  F(resolu);
  F(resolv);
  F(orderu);
  F(orderv);
  F(flagu);
  F(flagv);
  F(tilt_interp);
  F(radius_interp);
  F(charidx);
  if (v.pntsu < 0 || v.pntsv < 0 || v.pntsu > max_elements || v.pntsv > max_elements ||
      v.orderu < 0 || v.orderv < 0 || v.orderu > 64 || v.orderv > 64)
  {
    a.valid = false;
    return;
  }
  a.array("bp", v.bp, int64_t(v.pntsu) * std::max(v.pntsv, 1));
  a.array("bezt", v.bezt, v.pntsu);
  a.array("knotsu", v.knotsu, KNOTSU(&v));
  a.array("knotsv", v.knotsv, KNOTSV(&v));
  F(trims);
  if (!a.output) {
    for (NurbTrim &trim : v.trims) {
      trim.parent_nurb = &v;
    }
  }
  if (!a.output && v.pntsu > 0 && !v.bp && !v.bezt) {
    a.valid = false;
  }
}

static void fields(Codec &a, CurveSheetCurve &v)
{
  F(curve_id);
  F(vert_a_id);
  F(vert_b_id);
  F(coedge_a);
  F(coedge_b);
  F(co_num);
  F(flag);
  F(tolerance);
  F(curve_kind);
  F(curve_flag);
  F(curve_origin);
  F(curve_dir);
  F(curve_radius);
  F(curve_t0);
  F(curve_t1);
  F(curve_tol);
  F(support_a);
  F(support_b);
  F(seed);
  /* Optional for bases serialized before exact wire geometry was retained. */
  if (a.output || a.input->lookup_array("geometry")) {
    F(geometry);
  }
  a.array("co", v.co, int64_t(v.co_num) * 3);
  a.array("uv_a", v.uv_a, int64_t(v.co_num) * 2);
  a.array("uv_b", v.uv_b, int64_t(v.co_num) * 2);
}

static void fields(Codec &a, Curve &v)
{
  F(flag);
  F(resolu);
  F(resolv);
  F(surf_role);
  F(fillet_owner);
  F(fillet_ob_a);
  F(fillet_ob_b);
  F(seam_tol);
  F(seam_tol_angle);
  F(nurb);
  F(curves_on_surf);
  F(shared_edges);
  F(hist_steps);
  F(sheet_faces);
  F(sheet_loops);
  F(sheet_edges);
  F(sheet_verts);
  F(sheet_curves);
  F(sheet_carriers);
  F(sheet_tags);
  F(sheet_tol);
  F(sheet_kind);
  F(sheet_next_id);
  F(sheet_flag);
  F(sheet_select_mode);
  F(totcol);
  a.array("materials", v.mat, v.totcol);
}
#undef F

#include "curve_geometry_properties.inc"

std::string serialize(const Curve &curve, const FunctionRef<void(ID &)> add_id)
{
  DictionaryValue dict;
  dict.append_int("schema", schema_version);
  Codec codec{
      true, 0, max_elements, &dict, nullptr, add_id, [](const bake::BakeDataBlockID &) -> ID * {
        return nullptr;
      }};
  fields(codec, const_cast<Curve &>(curve));
  /* Snapshot/bake metadata is not part of the geometry and must not recursively grow. */
  auto properties = [&](const char *name, const IDProperty *source) {
    if (!source) {
      dict.append(name, std::make_shared<NullValue>());
      return;
    }
    dict.append(name, write_property(codec, *source));
  };
  properties("properties", curve.id.properties);
  properties("system_properties", curve.id.system_properties);
  if (!codec.valid) {
    return {};
  }
  std::ostringstream stream;
  JsonFormatter().serialize(stream, dict);
  return stream.str();
}

bool json_input_is_bounded(const StringRef data)
{
  /* Bound the JSON parser too, before it allocates arrays or recurses. */
  if (data.size() > (1LL << 28)) {
    return false;
  }
  int nesting = 0;
  bool quoted = false, escaped = false;
  for (const char c : data) {
    if (quoted) {
      if (!escaped && c == '"') {
        quoted = false;
      }
      if (!escaped && c == '\\') {
        escaped = true;
      }
      else {
        escaped = false;
      }
    }
    else if (c == '"') {
      quoted = true;
    }
    else if (ELEM(c, '[', '{')) {
      if (++nesting > 96) {
        return false;
      }
    }
    else if (ELEM(c, ']', '}') && --nesting < 0) {
      return false;
    }
  }
  if (quoted || nesting) {
    return false;
  }
  return true;
}

Curve *deserialize(const StringRef data,
                   const FunctionRef<ID *(const bake::BakeDataBlockID &)> resolve)
{
  if (!json_input_is_bounded(data)) {
    return nullptr;
  }
  std::istringstream stream{std::string(data)};
  const std::unique_ptr<Value> value = JsonFormatter().deserialize(stream);
  const DictionaryValue *dict = value ? value->as_dictionary_value() : nullptr;
  const auto schema = dict ? dict->lookup_int("schema") : std::nullopt;
  /* V1 geometry fields are unchanged. Only its single-root property array needs migration.
   * Future schemas require an explicit reader; never guess or silently drop unknown values. */
  if (!schema || *schema < 1 || *schema > schema_version) {
    return nullptr;
  }
  Curve *curve = BKE_id_new_nomain<Curve>(nullptr);
  Codec codec{true, 0, max_elements, nullptr, dict, [](ID &) {}, resolve};
  fields(codec, *curve);
  auto properties = [&](const char *name, IDProperty *&target) {
    const auto *property = dict->lookup(name);
    if (!property) {
      codec.valid = false;
      return;
    }
    if ((*property)->type() != eValueType::Null) {
      const Value *root = property->get();
      if (*schema == 1) {
        const auto *array = root->as_array_value();
        if (!array || array->elements().size() != 1) {
          codec.valid = false;
          return;
        }
        root = array->elements()[0].get();
      }
      target = read_property(codec, *root, *schema == 1);
      codec.valid &= target && target->type == IDP_GROUP;
    }
  };
  properties("properties", curve->id.properties);
  properties("system_properties", curve->id.system_properties);
  if (!codec.valid) {
    if (getenv("SHEET_IO_DEBUG")) {
      printf("SHEET_IO invalid curve payload\n");
    }
    BKE_id_free(nullptr, curve);
    return nullptr;
  }
  return curve;
}

static void set_bake_data(Curve &curve, const StringRef data)
{
  IDProperty *properties = IDP_ID_system_properties_ensure(&curve.id);
  IDP_ReplaceInGroup(properties, idprop::create(bake_property, std::string(data)).release());
}

std::string bake_data(const Curve &curve)
{
  if (const IDProperty *properties = curve.id.system_properties) {
    if (const IDProperty *data = IDP_GetPropertyTypeFromGroup(
            properties, bake_property, IDP_STRING))
    {
      return IDP_string_get(data);
    }
  }
  return serialize(curve);
}

Curve *read_bake_data(const StringRef data)
{
  Curve *curve = deserialize(data);
  if (curve) {
    set_bake_data(*curve, data);
  }
  return curve;
}

static bool convert_bake(GeometrySet &geometry, bake::BakeDataBlockMap *map, const bool prepare)
{
  auto add_id = [&](ID &id) {
    if (map) {
      map->try_add(id);
    }
  };
  auto resolve = [&](const bake::BakeDataBlockID &id) -> ID * {
    ID *mapped = !prepare && map ? map->lookup_or_remember_missing(id) : nullptr;
    /* Legacy sheet references and SketchComponent::source use original objects, just like
     * their non-baked node inputs. The native bake mapping holds evaluated data-blocks. */
    return mapped ? DEG_get_original_id(mapped) : nullptr;
  };
  if (const auto *input = geometry.get_component<SheetComponent>()) {
    GeometrySet result;
    auto &output = result.get_component_for_write<SheetComponent>();
    Vector<int> source_indices;
    for (const int i : IndexRange(input->bodies_num())) {
      const std::string data = prepare ? serialize(*input->get(i), add_id) :
                                         bake_data(*input->get(i));
      Curve *curve = deserialize(data, resolve);
      if (!curve) {
        return false;
      }
      if (prepare) {
        set_bake_data(*curve, data);
      }
      source_indices.append(i);
      output.add(curve, input->transform(i), GeometryOwnershipType::Owned, input->version(i));
      output.set_status(output.bodies_num() - 1, input->status(i));
      output.set_identity(output.bodies_num() - 1, input->identity(i));
      output.set_path(output.bodies_num() - 1, input->path(i));
    }
    output.transfer_attributes(*input, source_indices);
    output.empty_paths = input->empty_paths;
    geometry.remove(GeometryComponent::Type::Sheet);
    geometry.add(output);
  }
  if (const auto *input = geometry.get_component<SketchComponent>()) {
    if (const Curve *original = input->get()) {
      std::string data = prepare ? serialize(*original, add_id) : bake_data(*original);
      Object *source = const_cast<Object *>(input->source());
      if (!json_input_is_bounded(data)) {
        return false;
      }
      std::istringstream stream(data);
      std::unique_ptr<Value> value = JsonFormatter().deserialize(stream);
      auto *dict = value ? const_cast<DictionaryValue *>(value->as_dictionary_value()) : nullptr;
      if (!dict) {
        return false;
      }
      Codec codec{true,
                  0,
                  max_elements,
                  prepare ? dict : nullptr,
                  prepare ? nullptr : dict,
                  add_id,
                  resolve};
      codec.field("sketch_source", source);
      if (!codec.valid) {
        return false;
      }
      if (prepare) {
        std::ostringstream stream;
        JsonFormatter().serialize(stream, *dict);
        data = stream.str();
        source = nullptr;
      }
      Curve *curve = deserialize(data, resolve);
      const float4x4 transform = input->transform();
      if (curve) {
        if (prepare) {
          set_bake_data(*curve, data);
        }
        geometry.get_component_for_write<SketchComponent>().replace(curve, transform, source);
      }
      else {
        return false;
      }
    }
  }
  return true;
}

void prepare_bake(GeometrySet &geometry, bake::BakeDataBlockMap *map)
{
  GeometrySet staged = geometry;
  if (convert_bake(staged, map, true)) {
    geometry = std::move(staged);
  }
  else {
    /* Reject the exact components together; no subset and no unresolved live pointers. */
    geometry.remove(GeometryComponent::Type::Sheet);
    geometry.remove(GeometryComponent::Type::Sketch);
    fprintf(stderr, "Sheet bake rejected invalid exact geometry or properties\n");
  }
}

void restore_bake(GeometrySet &geometry, bake::BakeDataBlockMap *map)
{
  GeometrySet staged = geometry;
  if (convert_bake(staged, map, false)) {
    geometry = std::move(staged);
  }
  else {
    geometry.remove(GeometryComponent::Type::Sheet);
    geometry.remove(GeometryComponent::Type::Sketch);
    fprintf(stderr, "Sheet bake rejected invalid exact geometry or properties\n");
  }
}

int64_t memory_usage(const Curve &curve)
{
  int64_t bytes = sizeof(Curve);
  auto allocation = [&](const void *data) {
    if (data) {
      bytes += MEM_allocN_len(data);
    }
  };
  auto properties =
      [&](auto &&self, const IDProperty *property, const bool embedded = false) -> void {
    if (!property) {
      return;
    }
    bytes += embedded ? 0 : sizeof(IDProperty);
    if (property->type == IDP_GROUP) {
      for (const IDProperty &child : property->data.group) {
        self(self, &child);
      }
    }
    else if (ELEM(property->type, IDP_STRING, IDP_ARRAY, IDP_IDPARRAY)) {
      allocation(property->data.pointer);
      if (property->type == IDP_IDPARRAY) {
        for (const int i : IndexRange(property->len)) {
          self(self, &IDP_property_array_get(property)[i], true);
        }
      }
      else if (property->type == IDP_ARRAY && property->subtype == IDP_GROUP) {
        for (const int i : IndexRange(property->len)) {
          self(self, static_cast<IDProperty **>(property->data.pointer)[i], false);
        }
      }
    }
    if (const auto *ui = property->ui_data) {
      allocation(ui);
      allocation(ui->description);
      switch (IDP_ui_data_type(property)) {
        case IDP_UI_DATA_TYPE_INT: {
          const auto &data = *reinterpret_cast<const IDPropertyUIDataInt *>(ui);
          allocation(data.default_array);
          allocation(data.enum_items);
          for (const int i : IndexRange(data.enum_items_num)) {
            allocation(data.enum_items[i].name);
            allocation(data.enum_items[i].identifier);
            allocation(data.enum_items[i].description);
          }
          break;
        }
        case IDP_UI_DATA_TYPE_BOOLEAN:
          allocation(reinterpret_cast<const IDPropertyUIDataBool *>(ui)->default_array);
          break;
        case IDP_UI_DATA_TYPE_FLOAT:
          allocation(reinterpret_cast<const IDPropertyUIDataFloat *>(ui)->default_array);
          break;
        case IDP_UI_DATA_TYPE_STRING:
          allocation(reinterpret_cast<const IDPropertyUIDataString *>(ui)->default_value);
          break;
        default:
          break;
      }
    }
  };
  properties(properties, curve.id.properties);
  properties(properties, curve.id.system_properties);
  auto nurbs = [&](auto &&self, const ListBaseT<Nurb> &list) -> void {
    for (const Nurb &nurb : list) {
      bytes += sizeof(Nurb);
      allocation(nurb.bp);
      allocation(nurb.bezt);
      allocation(nurb.knotsu);
      allocation(nurb.knotsv);
      allocation(nurb.UV_verts);
      allocation(nurb.UV_idxs);
      for (const NurbTrim &trim : nurb.trims) {
        bytes += sizeof(NurbTrim);
        self(self, trim.nurb_list);
      }
    }
  };
  nurbs(nurbs, curve.nurb);
  auto list = [&](const auto &items) {
    for (const auto &item : items) {
      bytes += sizeof(item);
    }
  };
  list(curve.sheet_faces);
  list(curve.sheet_loops);
  list(curve.sheet_edges);
  list(curve.sheet_verts);
  list(curve.sheet_carriers);
  list(curve.sheet_tags);
  list(curve.shared_edges);
  for (const CurveSheetCurve &edge : curve.sheet_curves) {
    bytes += sizeof(CurveSheetCurve);
    nurbs(nurbs, edge.geometry);
    allocation(edge.co);
    allocation(edge.uv_a);
    allocation(edge.uv_b);
  }
  for (const CurveOnSurf &pcurve : curve.curves_on_surf) {
    bytes += sizeof(CurveOnSurf);
    nurbs(nurbs, pcurve.nurb_list);
    allocation(pcurve.disp_co);
  }
  for (const CurveHistStep &step : curve.hist_steps) {
    bytes += sizeof(CurveHistStep);
    list(step.inputs);
    list(step.refs);
    list(step.regions);
    list(step.sheet_array_instances);
  }
  allocation(curve.mat);
  return bytes;
}
}  // namespace blender::bke::curve_io
