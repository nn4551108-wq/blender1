/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shader_tool
 */

#pragma once

#include "types.hh"

namespace bsl {

enum class OperatorType {
  Add = 0,
  Sub,
  Mul,
  Div,
  Mod,
  Xor,
  And,
  Or,
  LeftShift,
  RightShift,
  BitwiseNot,
  Not,
  LessThan,
  GreaterThan,
  Assign,
  AssignAdd,
  AssignSub,
  AssignMul,
  AssignDiv,
  AssignMod,
  AssignXor,
  AssignAnd,
  AssignOr,
  AssignLeftShift,
  AssignRightShift,
  Equal,
  NotEqual,
  LessEqual,
  GreaterEqual,
  LogicOr,
  LogicAnd,
  Increment, /* Pre/Post-fix are differentiated using arguments. */
  Decrement, /* Pre/Post-fix are differentiated using arguments. */
  Deref,
  FunctionCall,
  Subscript,

  Invalid,
};

const char *operator_id(OperatorType type);
OperatorType operator_id_from_token(lexit::TokenType type);

}  // namespace bsl
