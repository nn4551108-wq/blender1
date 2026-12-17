/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include "kernel/svm/node_types.h"
#include "kernel/svm/util.h"
#include "kernel/util/colorspace.h"

CCL_NAMESPACE_BEGIN

template<typename T>
ccl_device_inline bool svm_compare_ordered(const NodeCompareOperation op, const T a, const T b)
{
  switch (op) {
    case NODE_COMPARE_LESS_THAN:
      return a < b;
    case NODE_COMPARE_LESS_EQUAL:
      return a <= b;
    case NODE_COMPARE_GREATER_THAN:
      return a > b;
    case NODE_COMPARE_GREATER_EQUAL:
      return a >= b;
    case NODE_COMPARE_EQUAL:
      return a == b;
    case NODE_COMPARE_NOT_EQUAL:
      return a != b;
    default:
      return false;
  }
}

ccl_device_inline bool svm_compare_scalar(const NodeCompareOperation op,
                                         const float a,
                                         const float b,
                                         const float epsilon)
{
  if (op == NODE_COMPARE_EQUAL) {
    return fabsf(a - b) <= epsilon;
  }
  if (op == NODE_COMPARE_NOT_EQUAL) {
    return fabsf(a - b) > epsilon;
  }
  return svm_compare_ordered(op, a, b);
}

ccl_device_inline float svm_compare_angle(const float3 a, const float3 b)
{
  const bool valid_a = dot(a, a) > 1.0e-35f;
  const bool valid_b = dot(b, b) > 1.0e-35f;
  if (!valid_a || !valid_b) {
    /* Match angle_v3v3 for one or two degenerate inputs. */
    return (valid_a || valid_b) ? M_PI_F / 3.0f : 0.0f;
  }
  const float3 u = normalize(a);
  const float3 v = normalize(b);
  return atan2f(len(cross(u, v)), dot(u, v));
}

ccl_device_noinline void svm_node_compare_float(
    ccl_private float *ccl_restrict stack, const ccl_global SVMNodeCompareFloat &ccl_restrict node)
{
  const bool result = svm_compare_scalar(node.operation,
                                         stack_load(stack, node.a),
                                         stack_load(stack, node.b),
                                         stack_load(stack, node.epsilon));
  stack_store_int(stack, node.result_offset, int(result));
}

ccl_device_noinline void svm_node_compare_int(
    ccl_private float *ccl_restrict stack, const ccl_global SVMNodeCompareInt &ccl_restrict node)
{
  const bool result = svm_compare_ordered(
      node.operation, stack_load(stack, node.a), stack_load(stack, node.b));
  stack_store_int(stack, node.result_offset, int(result));
}

ccl_device_noinline void svm_node_compare_vector(
    KernelGlobals kg,
    ccl_private float *ccl_restrict stack,
    const ccl_global SVMNodeCompareVector &ccl_restrict node)
{
  const float3 a = stack_load(stack, node.a);
  const float3 b = stack_load(stack, node.b);
  const float epsilon = stack_load(stack, node.epsilon);
  const NodeCompareOperation op = node.operation;
  bool result = false;
  switch (node.mode) {
    case NODE_COMPARE_MODE_ELEMENT: {
      if (op == NODE_COMPARE_COLOR_BRIGHTER) {
        result = linear_rgb_to_gray(kg, a) > linear_rgb_to_gray(kg, b);
      }
      else if (op == NODE_COMPARE_COLOR_DARKER) {
        result = linear_rgb_to_gray(kg, a) < linear_rgb_to_gray(kg, b);
      }
      else {
        const bool x = svm_compare_scalar(op, a.x, b.x, epsilon);
        const bool y = svm_compare_scalar(op, a.y, b.y, epsilon);
        const bool z = svm_compare_scalar(op, a.z, b.z, epsilon);
        result = (op == NODE_COMPARE_NOT_EQUAL) ? (x || y || z) : (x && y && z);
      }
      break;
    }
    case NODE_COMPARE_MODE_LENGTH:
      result = svm_compare_scalar(op, len(a), len(b), epsilon);
      break;
    case NODE_COMPARE_MODE_AVERAGE:
      result = svm_compare_scalar(op, average(a), average(b), epsilon);
      break;
    case NODE_COMPARE_MODE_DOT_PRODUCT:
      result = svm_compare_scalar(op, dot(a, b), stack_load(stack, node.threshold), epsilon);
      break;
    case NODE_COMPARE_MODE_DIRECTION:
      result = svm_compare_scalar(
          op, svm_compare_angle(a, b), stack_load(stack, node.threshold), epsilon);
      break;
  }
  stack_store_int(stack, node.result_offset, int(result));
}

CCL_NAMESPACE_END
