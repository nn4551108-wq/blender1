/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Resources and node functions of the compute shader that evaluates a geometry nodes field, see
 * `gpu_shader_geometry_field_eval.bsl.hh`.
 *
 * The geometry nodes GPU field evaluator (`geometry_nodes_gpu_field.cc`) builds a GPU material
 * from the GPU functions of the nodes, generates #nodetree_field from it and sets the compilation
 * constants of the resource tables.
 */

#pragma once

#include "gpu_shader_compat.hh"

#include "gpu_shader_geometry_field_defines.hh"
#include "gpu_shader_geometry_field_nodetree_type.bsl.hh"
#include "gpu_shader_math_constants.bsl.hh"
#include "gpu_shader_math_safe.bsl.hh"
#include "gpu_shader_math_vector.bsl.hh"

/**
 * The element the field is evaluated for and the result of the evaluation. The code generator
 * passes it as `sd` to node functions that take shading data (see #GPU_shading_data).
 */
struct ShadingData {
  /** Index of the element in the domain. */
  uint index;
  /** The evaluated values for up to #GEOMETRY_FIELD_OUTPUT_LEN outputs, set by store nodes. */
  float value_float_0;
  float value_float_1;
  float value_float_2;
  float value_float_3;
  float3 value_float3_0;
  float3 value_float3_1;
  float3 value_float3_2;
  float3 value_float3_3;
  float4 value_float4_0;
  float4 value_float4_1;
  float4 value_float4_2;
  float4 value_float4_3;
  int value_int_0;
  int value_int_1;
  int value_int_2;
  int value_int_3;
};

namespace geometry_field {

/** Uniform buffer with the values of the uniforms of the GPU material, like constant inputs. */
struct NodeTreeRes {
  [[uniform(0 /*GPU_NODE_TREE_UBO_SLOT*/)]] const NodeTree &node_tree;
};

/**
 * Buffers with the values of the attributes the field reads, in the order of the attributes of
 * the GPU material. Each buffer stores 32-bit components, either integers or float bit patterns.
 * Vectors and colors use consecutive components. The generated #nodetree_field selects the
 * `geometry_field_input_*` loader matching the type of each buffer.
 */
struct Inputs {
  /** Number of attribute buffers, only these are declared. */
  [[compilation_constant]] const int input_len;

  [[storage(4, read), condition(input_len > 0)]] const int (&input_0)[];
  [[storage(5, read), condition(input_len > 1)]] const int (&input_1)[];
  [[storage(6, read), condition(input_len > 2)]] const int (&input_2)[];
  [[storage(7, read), condition(input_len > 3)]] const int (&input_3)[];
  [[storage(8, read), condition(input_len > 4)]] const int (&input_4)[];
  [[storage(9, read), condition(input_len > 5)]] const int (&input_5)[];
  [[storage(10, read), condition(input_len > 6)]] const int (&input_6)[];
  [[storage(11, read), condition(input_len > 7)]] const int (&input_7)[];
  [[storage(12, read), condition(input_len > 8)]] const int (&input_8)[];
  [[storage(13, read), condition(input_len > 9)]] const int (&input_9)[];
  [[storage(14, read), condition(input_len > 10)]] const int (&input_10)[];
  [[storage(15, read), condition(input_len > 11)]] const int (&input_11)[];
  [[storage(16, read), condition(input_len > 12)]] const int (&input_12)[];
  [[storage(17, read), condition(input_len > 13)]] const int (&input_13)[];
  [[storage(18, read), condition(input_len > 14)]] const int (&input_14)[];

  /** Value \a i of the buffer of the input at \a input_index, as it is stored. */
  int load(const int input_index, const uint i) const
  {
    switch (input_index) {
      case 0:
        if (input_len > 0) [[static_branch]] {
          return input_0[i];
        }
        break;
      case 1:
        if (input_len > 1) [[static_branch]] {
          return input_1[i];
        }
        break;
      case 2:
        if (input_len > 2) [[static_branch]] {
          return input_2[i];
        }
        break;
      case 3:
        if (input_len > 3) [[static_branch]] {
          return input_3[i];
        }
        break;
      case 4:
        if (input_len > 4) [[static_branch]] {
          return input_4[i];
        }
        break;
      case 5:
        if (input_len > 5) [[static_branch]] {
          return input_5[i];
        }
        break;
      case 6:
        if (input_len > 6) [[static_branch]] {
          return input_6[i];
        }
        break;
      case 7:
        if (input_len > 7) [[static_branch]] {
          return input_7[i];
        }
        break;
      case 8:
        if (input_len > 8) [[static_branch]] {
          return input_8[i];
        }
        break;
      case 9:
        if (input_len > 9) [[static_branch]] {
          return input_9[i];
        }
        break;
      case 10:
        if (input_len > 10) [[static_branch]] {
          return input_10[i];
        }
        break;
      case 11:
        if (input_len > 11) [[static_branch]] {
          return input_11[i];
        }
        break;
      case 12:
        if (input_len > 12) [[static_branch]] {
          return input_12[i];
        }
        break;
      case 13:
        if (input_len > 13) [[static_branch]] {
          return input_13[i];
        }
        break;
      case 14:
        if (input_len > 14) [[static_branch]] {
          return input_14[i];
        }
        break;
    }
    return 0;
  }

  /** Float value \a i of the input at \a input_index. Numeric type conversions are explicit
   * operations in the generated field code, so this only reinterprets float bit patterns. */
  float load_float(const int input_index, const uint i) const
  {
    return intBitsToFloat(this->load(input_index, i));
  }
};

/** Buffers the evaluated values are written to (up to #GEOMETRY_FIELD_OUTPUT_LEN outputs). */
struct Output {
  [[compilation_constant]] const int output_type_0;
  [[compilation_constant]] const int output_components_0;
  [[compilation_constant]] const int output_type_1;
  [[compilation_constant]] const int output_components_1;
  [[compilation_constant]] const int output_type_2;
  [[compilation_constant]] const int output_components_2;
  [[compilation_constant]] const int output_type_3;
  [[compilation_constant]] const int output_components_3;

  [[storage(0, write),
    condition(output_type_0 == GEOMETRY_FIELD_TYPE_FLOAT)]] float (&output_float_0)[];
  [[storage(0, write), condition(output_type_0 == GEOMETRY_FIELD_TYPE_INT)]] int (&output_int_0)[];
  [[storage(1, write),
    condition(output_type_1 == GEOMETRY_FIELD_TYPE_FLOAT)]] float (&output_float_1)[];
  [[storage(1, write), condition(output_type_1 == GEOMETRY_FIELD_TYPE_INT)]] int (&output_int_1)[];
  [[storage(2, write),
    condition(output_type_2 == GEOMETRY_FIELD_TYPE_FLOAT)]] float (&output_float_2)[];
  [[storage(2, write), condition(output_type_2 == GEOMETRY_FIELD_TYPE_INT)]] int (&output_int_2)[];
  [[storage(3, write),
    condition(output_type_3 == GEOMETRY_FIELD_TYPE_FLOAT)]] float (&output_float_3)[];
  [[storage(3, write), condition(output_type_3 == GEOMETRY_FIELD_TYPE_INT)]] int (&output_int_3)[];
};

/** All resources of the field evaluation, passed explicitly to the generated #nodetree_field. */
struct KernelGlobals {
  [[resource_table]] NodeTreeRes nt;
  [[resource_table]] Inputs inputs;
  [[resource_table]] Output field_output;

  /** Number of elements in the domain. */
  [[push_constant]] const int element_count;
};

}  // namespace geometry_field

/* Functions that the generated #nodetree_field loads the attribute inputs with. The input index
 * is a constant in the generated code, so only one buffer access remains after compilation. */

float geometry_field_input_float(const geometry_field::KernelGlobals &kg,
                                 const int input_index,
                                 const uint index)
{
  return kg.inputs.load_float(input_index, index);
}

float3 geometry_field_input_float3(const geometry_field::KernelGlobals &kg,
                                   const int input_index,
                                   const uint index)
{
  return float3(kg.inputs.load_float(input_index, index * 3u + 0u),
                kg.inputs.load_float(input_index, index * 3u + 1u),
                kg.inputs.load_float(input_index, index * 3u + 2u));
}

float4 geometry_field_input_float4(const geometry_field::KernelGlobals &kg,
                                   const int input_index,
                                   const uint index)
{
  return float4(kg.inputs.load_float(input_index, index * 4u + 0u),
                kg.inputs.load_float(input_index, index * 4u + 1u),
                kg.inputs.load_float(input_index, index * 4u + 2u),
                kg.inputs.load_float(input_index, index * 4u + 3u));
}

int geometry_field_input_int(const geometry_field::KernelGlobals &kg,
                             const int input_index,
                             const uint index)
{
  return kg.inputs.load(input_index, index);
}

bool geometry_field_input_bool(const geometry_field::KernelGlobals &kg,
                               const int input_index,
                               const uint index)
{
  return kg.inputs.load(input_index, index) != 0;
}

[[node]]
void node_geometry_field_index(const ShadingData &sd, int &index)
{
  index = int(sd.index);
}

/* The store functions set the result of the evaluation. Their output is the output of the GPU
 * material, so that the code generator only keeps the nodes that the result depends on. */

[[node]]
void node_geometry_field_store_float(float value,
                                     float output_index,
                                     ShadingData &sd,
                                     float &out_value)
{
  int idx = int(output_index);
  if (idx == 0) {
    sd.value_float_0 = value;
  }
  else if (idx == 1) {
    sd.value_float_1 = value;
  }
  else if (idx == 2) {
    sd.value_float_2 = value;
  }
  else {
    sd.value_float_3 = value;
  }
  out_value = value;
}

[[node]]
void node_geometry_field_store_float3(float3 value,
                                      float output_index,
                                      ShadingData &sd,
                                      float3 &out_value)
{
  int idx = int(output_index);
  if (idx == 0) {
    sd.value_float3_0 = value;
  }
  else if (idx == 1) {
    sd.value_float3_1 = value;
  }
  else if (idx == 2) {
    sd.value_float3_2 = value;
  }
  else {
    sd.value_float3_3 = value;
  }
  out_value = value;
}

[[node]]
void node_geometry_field_store_float4(float4 value,
                                      float output_index,
                                      ShadingData &sd,
                                      float4 &out_value)
{
  int idx = int(output_index);
  if (idx == 0) {
    sd.value_float4_0 = value;
  }
  else if (idx == 1) {
    sd.value_float4_1 = value;
  }
  else if (idx == 2) {
    sd.value_float4_2 = value;
  }
  else {
    sd.value_float4_3 = value;
  }
  out_value = value;
}

[[node]]
void node_geometry_field_store_int(int value, float output_index, ShadingData &sd, int &out_value)
{
  int idx = int(output_index);
  if (idx == 0) {
    sd.value_int_0 = value;
  }
  else if (idx == 1) {
    sd.value_int_1 = value;
  }
  else if (idx == 2) {
    sd.value_int_2 = value;
  }
  else {
    sd.value_int_3 = value;
  }
  out_value = value;
}

[[node]]
void node_geometry_field_store_bool(bool value,
                                    float output_index,
                                    ShadingData &sd,
                                    bool &out_value)
{
  int int_value = value ? 1 : 0;
  int idx = int(output_index);
  if (idx == 0) {
    sd.value_int_0 = int_value;
  }
  else if (idx == 1) {
    sd.value_int_1 = int_value;
  }
  else if (idx == 2) {
    sd.value_int_2 = int_value;
  }
  else {
    sd.value_int_3 = int_value;
  }
  out_value = value;
}

/* Geometry field math helpers matching CPU multi-function numerical semantics without altering
 * shared shader node BSL functions. */

float geometry_field_safe_pow(float base, float exponent)
{
  if (exponent == 0.0f) {
    return 1.0f;
  }
  if (base == 0.0f) {
    const bool base_neg_zero = (floatBitsToUint(base) & 0x80000000u) != 0u;
    const bool is_odd_int = (floor(exponent) == exponent) && (fract(abs(exponent) * 0.5f) != 0.0f);
    if (exponent > 0.0f) {
      return 0.0f;
    }
    return uintBitsToFloat((base_neg_zero && is_odd_int) ? 0xff800000u : 0x7f800000u);
  }
  if (base < 0.0f) {
    if (floor(exponent) != exponent) {
      return 0.0f;
    }
    const float magnitude = pow(-base, exponent);
    return (fract(abs(exponent) * 0.5f) != 0.0f) ? -magnitude : magnitude;
  }
  return pow(base, exponent);
}

[[node]]
void node_geometry_field_math_power(float a, float b, float /*c*/, float &result)
{
  result = geometry_field_safe_pow(a, b);
}

[[node]]
void node_geometry_field_math_logarithm(float a, float b, float /*c*/, float &result)
{
  if (a <= 0.0f || b <= 0.0f || b == 1.0f) {
    result = 0.0f;
  }
  else {
    result = safe_divide(log(a), log(b));
  }
}

[[node]]
void node_geometry_field_math_inversesqrt(float a, float /*b*/, float /*c*/, float &result)
{
  result = (a > 0.0f) ? (1.0f / sqrt(a)) : 0.0f;
}

[[node]]
void node_geometry_field_math_arcsine(float a, float /*b*/, float /*c*/, float &result)
{
  result = asin(clamp(a, -1.0f, 1.0f));
}

[[node]]
void node_geometry_field_math_arccosine(float a, float /*b*/, float /*c*/, float &result)
{
  result = acos(clamp(a, -1.0f, 1.0f));
}

[[node]]
void node_geometry_field_math_arctan2(float a, float b, float /*c*/, float &result)
{
  if (a == 0.0f) {
    const bool a_neg = (floatBitsToUint(a) & 0x80000000u) != 0u;
    const bool b_neg = (floatBitsToUint(b) & 0x80000000u) != 0u;
    if (b < 0.0f || (b == 0.0f && b_neg)) {
      result = a_neg ? -M_PI : M_PI;
    }
    else {
      result = 0.0f;
    }
  }
  else if (b == 0.0f) {
    result = (a > 0.0f) ? M_PI_2 : -M_PI_2;
  }
  else {
    result = atan(a, b);
  }
}

[[node]]
void node_geometry_field_math_tanh(float a, float /*b*/, float /*c*/, float &result)
{
  if (a >= 20.0f) {
    result = 1.0f;
  }
  else if (a <= -20.0f) {
    result = -1.0f;
  }
  else {
    result = tanh(a);
  }
}

[[node]]
void node_geometry_field_math_compare(float a, float b, float c, float &result)
{
  result = ((a == b) || (abs(a - b) <= max(c, FLT_EPSILON))) ? 1.0f : 0.0f;
}

[[node]]
void node_geometry_field_vector_math_power(
    float3 a, float3 b, float3 /*c*/, float /*scale*/, float3 &outVector, float & /*outValue*/)
{
  outVector = float3(geometry_field_safe_pow(a.x, b.x),
                     geometry_field_safe_pow(a.y, b.y),
                     geometry_field_safe_pow(a.z, b.z));
}

/* Matches CPU `angle_v3v3`, which uses safe normalization (returning 0 for degenerate/NaN inputs)
 * instead of GLSL `normalize` which produces NaN for zero-length vectors. */
float geometry_field_angle_v3v3(float3 a, float3 b)
{
  float len_a, len_b;
  const float3 v1 = normalize_and_get_length(a, len_a);
  const float3 v2 = normalize_and_get_length(b, len_b);
  if (dot(v1, v2) >= 0.0f) {
    return 2.0f * asin(clamp(length(v2 - v1) / 2.0f, -1.0f, 1.0f));
  }
  return M_PI - 2.0f * asin(clamp(length(-v2 - v1) / 2.0f, -1.0f, 1.0f));
}

[[node]]
void node_geometry_field_compare_vector_direction_less_than(float3 a,
                                                            float3 b,
                                                            float angle,
                                                            bool &result)
{
  result = (geometry_field_angle_v3v3(a, b) < angle);
}

[[node]]
void node_geometry_field_compare_vector_direction_less_equal(float3 a,
                                                             float3 b,
                                                             float angle,
                                                             bool &result)
{
  result = (geometry_field_angle_v3v3(a, b) <= angle);
}

[[node]]
void node_geometry_field_compare_vector_direction_greater_than(float3 a,
                                                               float3 b,
                                                               float angle,
                                                               bool &result)
{
  result = (geometry_field_angle_v3v3(a, b) > angle);
}

[[node]]
void node_geometry_field_compare_vector_direction_greater_equal(float3 a,
                                                                float3 b,
                                                                float angle,
                                                                bool &result)
{
  result = (geometry_field_angle_v3v3(a, b) >= angle);
}

[[node]]
void node_geometry_field_compare_vector_direction_equal(
    float3 a, float3 b, float angle, float epsilon, bool &result)
{
  result = (abs(geometry_field_angle_v3v3(a, b) - angle) <= epsilon);
}

[[node]]
void node_geometry_field_compare_vector_direction_not_equal(
    float3 a, float3 b, float angle, float epsilon, bool &result)
{
  result = (abs(geometry_field_angle_v3v3(a, b) - angle) > epsilon);
}

[[node]]
void node_geometry_field_switch_float(bool condition,
                                      float false_value,
                                      float true_value,
                                      float &result)
{
  result = condition ? true_value : false_value;
}

[[node]]
void node_geometry_field_switch_int(bool condition, int false_value, int true_value, int &result)
{
  result = condition ? true_value : false_value;
}

[[node]]
void node_geometry_field_switch_float3(bool condition,
                                       float3 false_value,
                                       float3 true_value,
                                       float3 &result)
{
  result = condition ? true_value : false_value;
}

[[node]]
void node_geometry_field_switch_float4(bool condition,
                                       float4 false_value,
                                       float4 true_value,
                                       float4 &result)
{
  result = condition ? true_value : false_value;
}

[[node]]
void node_geometry_field_switch_bool(bool condition,
                                     bool false_value,
                                     bool true_value,
                                     bool &result)
{
  result = condition ? true_value : false_value;
}

/* Matches CPU `float3_to_bool` (`!math::is_zero(a)` where `is_zero` checks `abs(a[i]) > 0.0f`),
 * so vectors with NaN and zero components convert to false just like on CPU. */
[[node]]
void node_geometry_field_float3_to_bool(float3 value, bool &output_value)
{
  output_value = (abs(value.x) > 0.0f) || (abs(value.y) > 0.0f) || (abs(value.z) > 0.0f);
}

/* Same-input compare helpers: shader compilers may simplify `a - a` to `0.0`, losing NaN/inf
 * behavior of `abs(a - a) <= epsilon` / `abs(a - a) > epsilon` (see #162948). */
bool geometry_field_is_finite(float x)
{
  return !isnan(x) && !isinf(x);
}

[[node]]
void node_geometry_field_compare_float_equal_same(float a,
                                                  float /*b*/,
                                                  float epsilon,
                                                  bool &result)
{
  result = geometry_field_is_finite(a) && (0.0f <= epsilon);
}

[[node]]
void node_geometry_field_compare_float_not_equal_same(float a,
                                                      float /*b*/,
                                                      float epsilon,
                                                      bool &result)
{
  result = geometry_field_is_finite(a) && (0.0f > epsilon);
}

[[node]]
void node_geometry_field_compare_vector_element_equal_same(float3 a,
                                                           float3 /*b*/,
                                                           float epsilon,
                                                           bool &result)
{
  result = geometry_field_is_finite(a.x) && geometry_field_is_finite(a.y) &&
           geometry_field_is_finite(a.z) && (0.0f <= epsilon);
}

[[node]]
void node_geometry_field_compare_vector_element_not_equal_same(float3 a,
                                                               float3 /*b*/,
                                                               float epsilon,
                                                               bool &result)
{
  result = (geometry_field_is_finite(a.x) || geometry_field_is_finite(a.y) ||
            geometry_field_is_finite(a.z)) &&
           (0.0f > epsilon);
}

[[node]]
void node_geometry_field_compare_vector_length_equal_same(float3 a,
                                                          float3 /*b*/,
                                                          float epsilon,
                                                          bool &result)
{
  result = geometry_field_is_finite(length(a)) && (0.0f <= epsilon);
}

[[node]]
void node_geometry_field_compare_vector_length_not_equal_same(float3 a,
                                                              float3 /*b*/,
                                                              float epsilon,
                                                              bool &result)
{
  result = geometry_field_is_finite(length(a)) && (0.0f > epsilon);
}

[[node]]
void node_geometry_field_compare_vector_average_equal_same(float3 a,
                                                           float3 /*b*/,
                                                           float epsilon,
                                                           bool &result)
{
  result = geometry_field_is_finite((a.x + a.y + a.z) * (1.0f / 3.0f)) && (0.0f <= epsilon);
}

[[node]]
void node_geometry_field_compare_vector_average_not_equal_same(float3 a,
                                                               float3 /*b*/,
                                                               float epsilon,
                                                               bool &result)
{
  result = geometry_field_is_finite((a.x + a.y + a.z) * (1.0f / 3.0f)) && (0.0f > epsilon);
}

[[node]]
void node_geometry_field_compare_color_equal_same(float4 a,
                                                  float4 /*b*/,
                                                  float epsilon,
                                                  bool &result)
{
  result = geometry_field_is_finite(a.x) && geometry_field_is_finite(a.y) &&
           geometry_field_is_finite(a.z) && (0.0f <= epsilon);
}

[[node]]
void node_geometry_field_compare_color_not_equal_same(float4 a,
                                                      float4 /*b*/,
                                                      float epsilon,
                                                      bool &result)
{
  result = (geometry_field_is_finite(a.x) || geometry_field_is_finite(a.y) ||
            geometry_field_is_finite(a.z)) &&
           (0.0f > epsilon);
}

/* Integer math helpers matching CPU multi-function semantics for INT_MIN and overflow edge cases
 * without altering shared shader node BSL functions. */

uint geometry_field_abs_u(int x)
{
  return (x < 0) ? (0u - uint(x)) : uint(x);
}

uint geometry_field_gcd_u(uint a, uint b)
{
  while (b != 0u) {
    uint t = b;
    b = a % b;
    a = t;
  }
  return a;
}

[[node]]
void node_geometry_field_integer_math_divide_round(int a, int b, int /*c*/, int &result)
{
  int abs_b = abs(b);
  int denom = 2 * abs_b;
  int sign_b = int(0 < b) - int(b < 0);
  if (a >= 0) {
    result = ((denom != 0) ? ((2 * a + abs_b) / denom) : 0) * sign_b;
  }
  else {
    result = -((denom != 0) ? ((2 * -a + abs_b) / denom) : 0) * sign_b;
  }
}

[[node]]
void node_geometry_field_integer_math_gcd(int a, int b, int /*c*/, int &result)
{
  result = int(geometry_field_gcd_u(geometry_field_abs_u(a), geometry_field_abs_u(b)));
}

[[node]]
void node_geometry_field_integer_math_lcm(int a, int b, int /*c*/, int &result)
{
  uint ua = geometry_field_abs_u(a);
  uint ub = geometry_field_abs_u(b);
  if (ua == 0u || ub == 0u) {
    result = 0;
  }
  else {
    uint g = geometry_field_gcd_u(ua, ub);
    result = int((ua / g) * ub);
  }
}

/* Separate and Combine Color helpers matching CPU BLI_math_color semantics (including alpha,
 * HDR, negative, and out-of-range inputs) without altering shared shader node color utilities. */

[[node]]
void node_geometry_field_separate_color_rgb(float4 color, float &r, float &g, float &b, float &a)
{
  r = color.r;
  g = color.g;
  b = color.b;
  a = color.a;
}

[[node]]
void node_geometry_field_separate_color_hsv(float4 color, float &h, float &s, float &v, float &a)
{
  float r = color.r;
  float g = color.g;
  float b = color.b;
  float k = 0.0f;

  if (g < b) {
    float tmp = g;
    g = b;
    b = tmp;
    k = -1.0f;
  }
  float min_gb = b;
  if (r < g) {
    float tmp = r;
    r = g;
    g = tmp;
    k = -2.0f / 6.0f - k;
    min_gb = min(g, b);
  }

  float chroma = r - min_gb;
  h = abs(k + (g - b) / (6.0f * chroma + 1e-20f));
  s = chroma / (r + 1e-20f);
  v = r;
  a = color.a;
}

[[node]]
void node_geometry_field_separate_color_hsl(float4 color, float &h, float &s, float &l, float &a)
{
  float r = color.r;
  float g = color.g;
  float b = color.b;
  float cmax = max(r, max(g, b));
  float cmin = min(r, min(g, b));
  l = min(1.0f, (cmax + cmin) * 0.5f);

  if (cmax == cmin) {
    h = 0.0f;
    s = 0.0f;
  }
  else {
    float d = cmax - cmin;
    s = (l > 0.5f) ? (d / (2.0f - cmax - cmin)) : (d / (cmax + cmin));
    if (cmax == r) {
      h = (g - b) / d + ((g < b) ? 6.0f : 0.0f);
    }
    else if (cmax == g) {
      h = (b - r) / d + 2.0f;
    }
    else {
      h = (r - g) / d + 4.0f;
    }
  }
  h /= 6.0f;
  a = color.a;
}

[[node]]
void node_geometry_field_combine_color_rgb(float r, float g, float b, float a, float4 &color)
{
  color = float4(r, g, b, a);
}

[[node]]
void node_geometry_field_combine_color_hsv(float h, float s, float v, float a, float4 &color)
{
  float nr = clamp(abs(h * 6.0f - 3.0f) - 1.0f, 0.0f, 1.0f);
  float ng = clamp(2.0f - abs(h * 6.0f - 2.0f), 0.0f, 1.0f);
  float nb = clamp(2.0f - abs(h * 6.0f - 4.0f), 0.0f, 1.0f);

  color = float4(
      ((nr - 1.0f) * s + 1.0f) * v, ((ng - 1.0f) * s + 1.0f) * v, ((nb - 1.0f) * s + 1.0f) * v, a);
}

[[node]]
void node_geometry_field_combine_color_hsl(float h, float s, float l, float a, float4 &color)
{
  float nr = clamp(abs(h * 6.0f - 3.0f) - 1.0f, 0.0f, 1.0f);
  float ng = clamp(2.0f - abs(h * 6.0f - 2.0f), 0.0f, 1.0f);
  float nb = clamp(2.0f - abs(h * 6.0f - 4.0f), 0.0f, 1.0f);
  float chroma = (1.0f - abs(2.0f * l - 1.0f)) * s;

  color = float4((nr - 0.5f) * chroma + l, (ng - 0.5f) * chroma + l, (nb - 0.5f) * chroma + l, a);
}
