/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "usd_cycles_nodes.hh"

#include "BKE_node.hh"

#include "BLI_color_types.hh"
#include "BLI_math_vector_types.hh"

#include "DNA_node_types.h"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include <pxr/base/gf/vec2f.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/gf/vec4f.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/vt/array.h>

#include <cctype>

namespace blender::io::usd {

static Span<CyclesNodeMapping> node_mappings()
{
  static const Vector<CyclesNamePair> closures_in = {{"closure1", "Shader"},
                                                     {"closure2", "Shader_001"}};
  static const Vector<CyclesNamePair> closure_out = {{"closure", "Shader"}};
  static const Vector<CyclesNamePair> dimensions = {
      {"1D", "1D"}, {"2D", "2D"}, {"3D", "3D"}, {"4D", "4D"}};
  static const Vector<CyclesNamePair> phase_functions = {
      {"Henyey-Greenstein", "HENYEY_GREENSTEIN"},
      {"Fournier-Forand", "FOURNIER_FORAND"},
      {"Draine", "DRAINE"},
      {"Rayleigh", "RAYLEIGH"},
      {"Mie", "MIE"}};
  static const Vector<CyclesNamePair> rgb = {{"r", "Red"}, {"g", "Green"}, {"b", "Blue"}};

  static const Vector<CyclesNodeMapping> mappings = {
      {.cycles_name = "absorption_volume", .idname = "ShaderNodeVolumeAbsorption"},
      {.cycles_name = "add_closure",
       .idname = "ShaderNodeAddShader",
       .inputs = closures_in,
       .outputs = closure_out},
      {.cycles_name = "aov_output", .inputs = {{"name", "aov_name"}}},
      {.cycles_name = "attribute", .inputs = {{"attribute", "attribute_name"}}},
      {.cycles_name = "background_shader", .idname = "ShaderNodeBackground"},
      {.cycles_name = "bevel", .outputs = {{"bevel", "Normal"}}},
      {.cycles_name = "camera_info", .idname = "ShaderNodeCameraData"},
      {.cycles_name = "color", .idname = "ShaderNodeRGB", .output_value = "value"},
      {.cycles_name = "combine_color",
       .inputs = {{"color_type", "mode"}, {"r", "Red"}, {"g", "Green"}, {"b", "Blue"}}},
      {.cycles_name = "float_curve", .inputs = {{"fac", "Factor"}}},
      {.cycles_name = "gabor_texture",
       .inputs = {{"type", "gabor_type"}},
       .enum_items = dimensions},
      {.cycles_name = "hair_bsdf",
       .inputs = {{"roughness_u", "RoughnessU"}, {"roughness_v", "RoughnessV"}}},
      {.cycles_name = "hair_info",
       .idname = "ShaderNodeHairInfo",
       .outputs = {{"size", "Length"}, {"index", "Random"}}},
      {.cycles_name = "hsv", .idname = "ShaderNodeHueSaturation"},
      {.cycles_name = "ies_light",
       .idname = "ShaderNodeTexIES",
       .inputs = {{"filename", "filepath"}},
       .variant = {{"mode", "EXTERNAL"}}},
      {.cycles_name = "image_texture",
       .enum_items = {{"periodic", "REPEAT"}, {"clamp", "EXTEND"}, {"black", "CLIP"}}},
      {.cycles_name = "invert", .idname = "ShaderNodeInvert"},
      {.cycles_name = "magic_texture", .inputs = {{"depth", "turbulence_depth"}}},
      {.cycles_name = "map_range",
       .inputs = {{"range_type", "interpolation_type"}},
       .variant = {{"data_type", "FLOAT"}}},
      {.cycles_name = "mapping", .inputs = {{"mapping_type", "vector_type"}}},
      {.cycles_name = "math",
       .inputs = {{"math_type", "operation"},
                  {"value1", "Value"},
                  {"value2", "Value_001"},
                  {"value3", "Value_002"}},
       .enum_items = {{"fraction", "FRACT"},
                      {"inversesqrt", "INVERSE_SQRT"},
                      {"smoothmin", "SMOOTH_MIN"},
                      {"smoothmax", "SMOOTH_MAX"}}},
      {.cycles_name = "metallic_bsdf", .inputs = {{"color", "Base Color"}, {"k", "Extinction"}}},
      {.cycles_name = "mix",
       .idname = "ShaderNodeMixRGB",
       .inputs = {{"mix_type", "blend_type"}},
       .blender_only = {"use_alpha"}},
      {.cycles_name = "mix_closure",
       .idname = "ShaderNodeMixShader",
       .inputs = closures_in,
       .outputs = closure_out},
      {.cycles_name = "mix_color",
       .idname = "ShaderNodeMix",
       .inputs = {{"fac", "Factor_Float"},
                  {"a", "A_Color"},
                  {"b", "B_Color"},
                  {"use_clamp", "clamp_factor"},
                  {"use_clamp_result", "clamp_result"}},
       .outputs = {{"result", "Result_Color"}},
       .variant = {{"data_type", "RGBA"}},
       .blender_only = {"factor_mode"}},
      {.cycles_name = "mix_float",
       .idname = "ShaderNodeMix",
       .inputs = {{"fac", "Factor_Float"},
                  {"a", "A_Float"},
                  {"b", "B_Float"},
                  {"use_clamp", "clamp_factor"}},
       .outputs = {{"result", "Result_Float"}},
       .variant = {{"data_type", "FLOAT"}},
       .blender_only = {"blend_type", "clamp_result", "factor_mode"}},
      {.cycles_name = "mix_vector",
       .idname = "ShaderNodeMix",
       .inputs = {{"fac", "Factor_Float"},
                  {"a", "A_Vector"},
                  {"b", "B_Vector"},
                  {"use_clamp", "clamp_factor"}},
       .outputs = {{"result", "Result_Vector"}},
       .variant = {{"data_type", "VECTOR"}, {"factor_mode", "UNIFORM"}},
       .blender_only = {"blend_type", "clamp_result"}},
      {.cycles_name = "mix_vector_non_uniform",
       .idname = "ShaderNodeMix",
       .inputs = {{"fac", "Factor_Vector"},
                  {"a", "A_Vector"},
                  {"b", "B_Vector"},
                  {"use_clamp", "clamp_factor"}},
       .outputs = {{"result", "Result_Vector"}},
       .variant = {{"data_type", "VECTOR"}, {"factor_mode", "NON_UNIFORM"}},
       .blender_only = {"blend_type", "clamp_result"}},
      {.cycles_name = "noise_texture",
       .inputs = {{"dimensions", "noise_dimensions"},
                  {"type", "noise_type"},
                  {"use_normalize", "normalize"}},
       .enum_items = {{"1D", "1D"}, {"2D", "2D"}, {"3D", "3D"}, {"4D", "4D"}, {"fBM", "FBM"}}},
      {.cycles_name = "normal_map", .inputs = {{"attribute", "uv_map"}}},
      {.cycles_name = "open_pbr_bsdf"},
      {.cycles_name = "principled_hair_bsdf",
       .inputs = {{"R", "R lobe"}, {"TT", "TT lobe"}, {"TRT", "TRT lobe"}},
       .enum_items = {{"Chiang", "CHIANG"},
                      {"Huang", "HUANG"},
                      {"Absorption coefficient", "ABSORPTION"},
                      {"Melanin concentration", "MELANIN"},
                      {"Direct coloring", "COLOR"}}},
      {.cycles_name = "radial_tiling",
       .inputs = {{"use_normalize", "normalize"},
                  {"r_gon_sides", "Sides"},
                  {"r_gon_roundness", "Roundness"}},
       .outputs = {{"max_unit_parameter", "Segment Width"},
                   {"x_axis_A_angle_bisector", "Segment Rotation"}}},
      {.cycles_name = "raycast", .outputs = {{"is_self_hit", "Self Hit"}}},
      /* Cycles holds a ramp as a table of colors, which cannot be turned back into color stops. */
      {.cycles_name = "rgb_curves",
       .inputs = {{"value", "Color"}},
       .outputs = {{"value", "Color"}}},
      {.cycles_name = "rgb_ramp", .idname = "ShaderNodeValToRGB"},
      {.cycles_name = "scatter_volume",
       .idname = "ShaderNodeVolumeScatter",
       .enum_items = phase_functions},
      {.cycles_name = "separate_color", .inputs = {{"color_type", "mode"}}, .outputs = rgb},
      {.cycles_name = "subsurface_scattering",
       .inputs = {{"method", "falloff"},
                  {"subsurface_ior", "IOR"},
                  {"subsurface_roughness", "Roughness"},
                  {"subsurface_anisotropy", "Anisotropy"}}},
      {.cycles_name = "tangent", .inputs = {{"attribute", "uv_map"}}},
      {.cycles_name = "texture_coordinate", .inputs = {{"from_dupli", "from_instancer"}}},
      {.cycles_name = "uvmap",
       .inputs = {{"attribute", "uv_map"}, {"from_dupli", "from_instancer"}}},
      {.cycles_name = "value", .output_value = "value"},
      {.cycles_name = "vector_curves",
       .inputs = {{"value", "Vector"}},
       .outputs = {{"value", "Vector"}}},
      {.cycles_name = "vector_map_range",
       .idname = "ShaderNodeMapRange",
       .inputs = {{"range_type", "interpolation_type"},
                  {"use_clamp", "clamp"},
                  {"from_min", "From_Min_FLOAT3"},
                  {"from_max", "From_Max_FLOAT3"},
                  {"to_min", "To_Min_FLOAT3"},
                  {"to_max", "To_Max_FLOAT3"},
                  {"steps", "Steps_FLOAT3"}},
       .variant = {{"data_type", "FLOAT_VECTOR"}}},
      {.cycles_name = "vector_math",
       .inputs = {{"math_type", "operation"},
                  {"vector1", "Vector"},
                  {"vector2", "Vector_001"},
                  {"vector3", "Vector_002"}}},
      {.cycles_name = "vector_rotate",
       .inputs = {{"rotate_type", "rotation_type"}},
       .enum_items = {{"axis", "AXIS_ANGLE"}}},
      {.cycles_name = "vector_transform", .inputs = {{"transform_type", "vector_type"}}},
      {.cycles_name = "vertex_color", .idname = "ShaderNodeVertexColor"},
      {.cycles_name = "volume_coefficients",
       .inputs = {{"absorption_coeffs", "Absorption Coefficients"},
                  {"scatter_coeffs", "Scatter Coefficients"},
                  {"emission_coeffs", "Emission Coefficients"}},
       .enum_items = phase_functions},
      {.cycles_name = "voronoi_texture",
       .inputs = {{"dimensions", "voronoi_dimensions"},
                  {"metric", "distance"},
                  {"use_normalize", "normalize"}},
       .enum_items = dimensions},
      {.cycles_name = "wave_texture",
       .inputs = {{"profile", "wave_profile"}, {"phase", "Phase Offset"}},
       .enum_items = {{"sine", "SIN"}}},
      {.cycles_name = "white_noise_texture",
       .inputs = {{"dimensions", "noise_dimensions"}},
       .enum_items = dimensions},
  };
  return mappings;
}

Span<CyclesNamePair> cycles_alpha_types()
{
  static const Vector<CyclesNamePair> alpha_types = {{"unassociated", "STRAIGHT"},
                                                     {"associated", "PREMUL"},
                                                     {"channel_packed", "CHANNEL_PACKED"},
                                                     {"ignore", "NONE"}};
  return alpha_types;
}

/* The USD value of each type of #nodes::CyclesNodeWriter. */
static bool to_usd(const bool value)
{
  return value;
}
static float to_usd(const float value)
{
  return value;
}
static pxr::GfVec2f to_usd(const float2 &value)
{
  return pxr::GfVec2f(value.x, value.y);
}
static pxr::GfVec3f to_usd(const float3 &value)
{
  return pxr::GfVec3f(value.x, value.y, value.z);
}
static pxr::GfVec4f to_usd(const ColorGeometry4f &value)
{
  return pxr::GfVec4f(value.r, value.g, value.b, value.a);
}
static pxr::TfToken to_usd(const std::string &value)
{
  return pxr::TfToken(value);
}

template<typename T, typename UsdT> static T from_usd(const UsdT &value)
{
  if constexpr (std::is_same_v<T, float2>) {
    return T(value[0], value[1]);
  }
  else if constexpr (std::is_same_v<T, float3>) {
    return T(value[0], value[1], value[2]);
  }
  else if constexpr (std::is_same_v<T, ColorGeometry4f>) {
    return T(value[0], value[1], value[2], value[3]);
  }
  else if constexpr (std::is_same_v<T, std::string>) {
    return value.GetString();
  }
  else {
    return value;
  }
}

pxr::VtValue cycles_value_to_usd(const GSpan values, const bool is_array)
{
  pxr::VtValue result;
  values.type().to_static_type_try<bool, float, float2, float3, ColorGeometry4f, std::string>(
      [&]<typename T>() {
        const Span<T> typed_values = values.typed<T>();
        if (!is_array) {
          result = pxr::VtValue(to_usd(typed_values.first()));
          return;
        }
        pxr::VtArray<decltype(to_usd(T()))> array;
        array.reserve(typed_values.size());
        for (const T &value : typed_values) {
          array.push_back(to_usd(value));
        }
        result = pxr::VtValue(array);
      });
  return result;
}

GArray<> cycles_value_from_usd(const pxr::VtValue &value, const CPPType &type)
{
  GArray<> result(type, 0);
  type.to_static_type_try<bool, float, float2, float3, ColorGeometry4f, std::string>(
      [&]<typename T>() {
        using UsdT = decltype(to_usd(T()));
        pxr::VtArray<UsdT> array;
        if (value.CanCast<UsdT>()) {
          array.push_back(pxr::VtValue::Cast<UsdT>(value).template UncheckedGet<UsdT>());
        }
        else if (value.CanCast<pxr::VtArray<UsdT>>()) {
          array = pxr::VtValue::Cast<pxr::VtArray<UsdT>>(value)
                      .template UncheckedGet<pxr::VtArray<UsdT>>();
        }
        result = GArray<>(type, array.size());
        MutableSpan<T> typed_result = result.as_mutable_span().typed<T>();
        for (const int i : typed_result.index_range()) {
          typed_result[i] = from_usd<T>(array[i]);
        }
      });
  return result;
}

std::string cycles_normalized_name(const StringRef name)
{
  std::string result;
  for (const char c : name) {
    if (std::isalnum(uchar(c))) {
      result += char(std::tolower(uchar(c)));
    }
  }
  return result;
}

/** `Base Color` -> `base_color`: the usual name in Cycles of something named in Blender. */
static std::string default_cycles_name(const StringRef blender_name)
{
  std::string result;
  for (const char c : blender_name) {
    if (std::isalnum(uchar(c))) {
      result += char(std::tolower(uchar(c)));
    }
    else if (!result.empty() && result.back() != '_') {
      result += '_';
    }
  }
  while (!result.empty() && result.back() == '_') {
    result.pop_back();
  }
  return result;
}

const CyclesNodeMapping *cycles_node_mapping_find(const StringRef cycles_name)
{
  for (const CyclesNodeMapping &mapping : node_mappings()) {
    if (cycles_name == mapping.cycles_name) {
      return &mapping;
    }
  }
  return nullptr;
}

const CyclesNodeMapping *cycles_node_mapping_find(const bNodeTree &ntree, const bNode &node)
{
  PointerRNA node_ptr = RNA_pointer_create_discrete(
      const_cast<ID *>(&ntree.id), RNA_Node, const_cast<bNode *>(&node));
  const auto is_variant = [&](const CyclesNodeMapping &mapping) {
    for (const CyclesPropertyValue &variant : mapping.variant) {
      PropertyRNA *prop = RNA_struct_find_property(&node_ptr, variant.property);
      const char *identifier = "";
      if (!prop ||
          !RNA_property_enum_identifier(
              nullptr, &node_ptr, prop, RNA_property_enum_get(&node_ptr, prop), &identifier) ||
          !STREQ(identifier, variant.value))
      {
        return false;
      }
    }
    return true;
  };

  const std::string node_name = cycles_normalized_name(node.typeinfo->ui_name);
  for (const CyclesNodeMapping &mapping : node_mappings()) {
    const bool is_node = mapping.idname ?
                             (node.idname == StringRef(mapping.idname)) :
                             (node_name == cycles_normalized_name(mapping.cycles_name));
    if (is_node && is_variant(mapping)) {
      return &mapping;
    }
  }
  return nullptr;
}

std::string cycles_node_name(const bNode &node, const CyclesNodeMapping *mapping)
{
  return mapping ? mapping->cycles_name : default_cycles_name(node.typeinfo->ui_name);
}

StringRef cycles_to_blender_name(const CyclesNodeMapping *mapping,
                                 const StringRef cycles_name,
                                 const bool is_output)
{
  if (mapping) {
    for (const CyclesNamePair &pair : is_output ? mapping->outputs : mapping->inputs) {
      if (cycles_name == pair.cycles) {
        return pair.blender;
      }
    }
  }
  return cycles_name;
}

std::string blender_to_cycles_name(const CyclesNodeMapping *mapping,
                                   const StringRef blender_name,
                                   const bool is_output)
{
  if (mapping) {
    for (const CyclesNamePair &pair : is_output ? mapping->outputs : mapping->inputs) {
      if (blender_name == pair.blender) {
        return pair.cycles;
      }
    }
  }
  return default_cycles_name(blender_name);
}

StringRef cycles_to_blender_enum(const CyclesNodeMapping *mapping, const StringRef cycles_item)
{
  if (mapping) {
    for (const CyclesNamePair &pair : mapping->enum_items) {
      if (cycles_item == pair.cycles) {
        return pair.blender;
      }
    }
  }
  return cycles_item;
}

std::string blender_to_cycles_enum(const CyclesNodeMapping *mapping, const StringRef identifier)
{
  if (mapping) {
    for (const CyclesNamePair &pair : mapping->enum_items) {
      if (identifier == pair.blender) {
        return pair.cycles;
      }
    }
  }
  return default_cycles_name(identifier);
}

}  // namespace blender::io::usd
