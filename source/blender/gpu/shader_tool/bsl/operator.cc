/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shader_tool
 */

#include "symbol_table.hh"

namespace bsl {

enum OperatorKind : uint16_t {
  /* clang-format off */
  /* Operand Constraints (Bits 11..13) */
  OP_NUMERIC = 0b0000'1000'0000'0000,
  OP_INTEGER = 0b0001'0000'0000'0000,
  OP_BOOL    = 0b0010'0000'0000'0000,

  /* Operator Categories (Bits 0..5) */
  OP_ARITHMETIC = 0b0000'0000'0000'0001,
  OP_BITWISE    = 0b0000'0000'0000'0010,
  OP_SHIFT      = 0b0000'0000'0000'0100,
  OP_EQUALITY   = 0b0000'0000'0000'1000,
  OP_RELATIONAL = 0b0000'0000'0001'0000,
  OP_LOGICAL    = 0b0000'0000'0010'0000,
  OP_ASSIGN     = 0b0000'0000'0100'0000,

  /* clang-format on */

  OP_INVALID = 0b1111'1111'1111'1111,
};

static OperatorKind to_operator_kind(TokenType tok_type)
{
  switch (tok_type) {
    case Plus:
      return OperatorKind(OP_NUMERIC | OP_ARITHMETIC);
    case Minus:
      return OperatorKind(OP_NUMERIC | OP_ARITHMETIC);
    case Multiply:
      return OperatorKind(OP_NUMERIC | OP_ARITHMETIC);
    case Divide:
      return OperatorKind(OP_NUMERIC | OP_ARITHMETIC);
    case Increment:
      return OperatorKind(OP_NUMERIC);
    case Decrement:
      return OperatorKind(OP_NUMERIC);

    case Modulo:
      return OperatorKind(OP_INTEGER | OP_ARITHMETIC);
    case And:
      return OperatorKind(OP_INTEGER | OP_BITWISE);
    case Or:
      return OperatorKind(OP_INTEGER | OP_BITWISE);
    case Xor:
      return OperatorKind(OP_INTEGER | OP_BITWISE);
    case BitwiseNot:
      return OperatorKind(OP_INTEGER);

    case LShift:
      return OperatorKind(OP_INTEGER | OP_SHIFT);
    case RShift:
      return OperatorKind(OP_INTEGER | OP_SHIFT);

    case Equal:
      return OperatorKind(OP_EQUALITY);
    case NotEqual:
      return OperatorKind(OP_EQUALITY);

    case LThan:
      return OperatorKind(OP_NUMERIC | OP_RELATIONAL);
    case GThan:
      return OperatorKind(OP_NUMERIC | OP_RELATIONAL);
    case LEqual:
      return OperatorKind(OP_NUMERIC | OP_RELATIONAL);
    case GEqual:
      return OperatorKind(OP_NUMERIC | OP_RELATIONAL);

    case Not:
      return OperatorKind(OP_BOOL);
    case LogicalAnd:
      return OperatorKind(OP_BOOL | OP_LOGICAL);
    case LogicalOr:
      return OperatorKind(OP_BOOL | OP_LOGICAL);

    case Assign:
    case AssignAdd:
    case AssignSub:
    case AssignMul:
    case AssignDiv:
    case AssignLShift:
    case AssignRShift:
      return OperatorKind(OP_ASSIGN);
    default:
      return OP_INVALID;
  }
}

/* Binary operator applied by a compound assignment. Example: `a /= b` > `a / b`. */
static TokenType compound_assignment_operator(TokenType tok_type)
{
  switch (tok_type) {
    case AssignAdd:
      return Plus;
    case AssignSub:
      return Minus;
    case AssignMul:
      return Multiply;
    case AssignDiv:
      return Divide;
    case AssignLShift:
      return LShift;
    case AssignRShift:
      return RShift;
    default:
      return Invalid;
  }
}

namespace builtin {

/* Matrices only support a subset of the operators, with their own dimension rules.
 * A `floatCxR` has C columns of R rows, encoded as `CLASS_MAT | (C << MATRIX_SHIFT) | R`. */
static ClassId matrix_binary_operator_return_type(const uint16_t l,
                                                  const TokenType op,
                                                  const uint16_t r)
{
  const bool l_is_matrix = (l & MATRIX_MASK) != 0;
  const bool r_is_matrix = (r & MATRIX_MASK) != 0;
  const uint16_t l_col = (l & MATRIX_MASK) >> MATRIX_SHIFT;
  const uint16_t l_row = l & LEN_MASK;
  const uint16_t r_col = (r & MATRIX_MASK) >> MATRIX_SHIFT;
  const uint16_t r_row = r & LEN_MASK;
  const uint16_t scalar = uint16_t(ClassId::float_t);

  /* No division or comparison, Metal matrix types don't have these operators. */
  switch (op) {
    case Plus:
    case Minus:
      /* Component wise, so both operands must have the exact same type. */
      return (l == r) ? ClassId(l) : ClassId::Invalid;

    case Multiply:
      if (l_is_matrix && r_is_matrix) {
        /* The columns of the left operand must match the rows of the right one. */
        return (l_col == r_row) ? ClassId(CLASS_MAT | (r_col << MATRIX_SHIFT) | l_row) :
                                  ClassId::Invalid;
      }
      if (l_is_matrix) {
        if (r == uint16_t(CLASS_FLOAT | l_col)) {
          return ClassId(CLASS_FLOAT | l_row);
        }
        return (r == scalar) ? ClassId(l) : ClassId::Invalid;
      }
      if (l == uint16_t(CLASS_FLOAT | r_row)) {
        return ClassId(CLASS_FLOAT | r_col);
      }
      return (l == scalar) ? ClassId(r) : ClassId::Invalid;

    default:
      return ClassId::Invalid;
  }
}

ClassId binary_operator_return_type(const SymbolClass &lhs, TokenType op, const SymbolClass &rhs)
{
  using namespace builtin;
  /* Validate inputs and binary capability. */
  if (lhs.builtin_class == ClassId::Invalid || rhs.builtin_class == ClassId::Invalid) {
    return ClassId::Invalid;
  }

  const uint16_t l = uint16_t(lhs.builtin_class);
  const uint16_t r = uint16_t(rhs.builtin_class);
  const OperatorKind o = to_operator_kind(op);

  if (o == OP_ASSIGN) {
    /* A matrix compound assignment must be a valid matrix operation keeping the left type.
     * Example: `m /= 2.0f` is invalid since matrices have no division. */
    if (op != Assign && ((l | r) & MATRIX_MASK)) {
      const ClassId result = matrix_binary_operator_return_type(
          l, compound_assignment_operator(op), r);
      return (result == lhs.builtin_class) ? result : ClassId::Invalid;
    }
    return lhs.builtin_class;
  }

  if ((l | r) & MATRIX_MASK) {
    return matrix_binary_operator_return_type(l, op, r);
  }

  /* Logical operators (&&, ||): scalar bool only. */
  if (o & OP_LOGICAL) {
    return (l == ClassId::bool_t && r == ClassId::bool_t) ? ClassId::bool_t : ClassId::Invalid;
  }

  /* Enforce scalar base category (Numeric vs Integer). */
  if ((o & OP_NUMERIC) && (!(l & FLAG_NUMERIC) || !(r & FLAG_NUMERIC))) {
    return ClassId::Invalid;
  }

  if ((o & OP_INTEGER) && (!(l & FLAG_INTEGER) || !(r & FLAG_INTEGER))) {
    return ClassId::Invalid;
  }

  const uint16_t l_len = l & LEN_MASK;
  const uint16_t r_len = r & LEN_MASK;
  assert(l_len != 0 && r_len != 0);

  /* Bitwise Shifts (<<, >>): RHS must be scalar or match LHS length. */
  if (o & OP_SHIFT) {
    return (r_len == 1 || r_len == l_len) ? ClassId(l) : ClassId::Invalid;
  }

  /* Equality (==, !=): Scalars of exact matching base types only. */
  if (o & OP_EQUALITY) {
    /* Comparing float to int is not allowed. */
    if ((l & FLAG_INTEGER) != (r & FLAG_INTEGER)) {
      return ClassId::Invalid;
    }
    /* Comparing integers of different signedness is not allowed. */
    if ((l & FLAG_SIGN) != (r & FLAG_SIGN)) {
      /* TODO. Codebase still uses this. Patch it all at once. */
      // return ClassId::Invalid;
    }
    return (l_len == 1 && r_len == 1) ? ClassId::bool_t : ClassId::Invalid;
  }

  /* Relational (<, >, <=, >=): Scalar numerics only. */
  if (o & OP_RELATIONAL) {
    return (l_len == 1 && r_len == 1) ? ClassId::bool_t : ClassId::Invalid;
  }

  uint16_t target_len = l_len;
  if (l_len != r_len) {
    /* Vector Dimension Promotion (Scalar-Vector / Vector-Scalar). */
    if (l_len == 1) {
      target_len = r_len;
    }
    else if (r_len == 1) {
      target_len = l_len;
    }
    else {
      return ClassId::Invalid;
    }
  }

  /* Base Type Promotion: Higher rank base wins. */
  const uint16_t l_rank = l & RANK_MASK;
  const uint16_t r_rank = r & RANK_MASK;
  const uint16_t promoted_base = (l_rank > r_rank) ? (l & BASE_MASK) : (r & BASE_MASK);

  return static_cast<ClassId>(promoted_base | target_len);
}

ClassId unary_prefix_operator_return_type(TokenType op, const SymbolClass &rhs)
{
  using namespace builtin;
  const uint16_t r = uint16_t(rhs.builtin_class);
  const OperatorKind o = to_operator_kind(op);

  if (r == ClassId::Invalid) {
    return ClassId::Invalid;
  }

  if (r & CLASS_MAT && op == lexit::Minus) {
    return rhs.builtin_class;
  }
  if (o & OP_BOOL) {
    return (r == ClassId::bool_t) ? ClassId::bool_t : ClassId::Invalid;
  }
  if ((o & OP_NUMERIC) && !(r & FLAG_NUMERIC)) {
    return ClassId::Invalid;
  }
  if ((o & OP_INTEGER) && !(r & FLAG_INTEGER)) {
    return ClassId::Invalid;
  }

  return rhs.builtin_class;
}

ClassId unary_suffix_operator_return_type(const SymbolClass &lhs, TokenType op)
{
  using namespace builtin;
  const uint16_t l = uint16_t(lhs.builtin_class);
  const OperatorKind o = to_operator_kind(op);

  if (l == ClassId::Invalid) {
    return ClassId::Invalid;
  }

  if ((o & OP_NUMERIC) && !(l & FLAG_NUMERIC)) {
    return ClassId::Invalid;
  }

  return lhs.builtin_class;
}

}  // namespace builtin

const SymbolClass &SymbolTable::to_class(builtin::ClassId id) const
{
  switch (id) {
    case builtin::ClassId::bool_t:
      return *bool_cls;
    case builtin::ClassId::bool2_t:
      return *bool2_cls;
    case builtin::ClassId::bool3_t:
      return *bool3_cls;
    case builtin::ClassId::bool4_t:
      return *bool4_cls;
    case builtin::ClassId::char_t:
      return *char_cls;
    case builtin::ClassId::char2_t:
      return *char2_cls;
    case builtin::ClassId::char3_t:
      return *char3_cls;
    case builtin::ClassId::char4_t:
      return *char4_cls;
    case builtin::ClassId::float_t:
      return *float_cls;
    case builtin::ClassId::float2_t:
      return *float2_cls;
    case builtin::ClassId::float3_t:
      return *float3_cls;
    case builtin::ClassId::float4_t:
      return *float4_cls;
    case builtin::ClassId::half_t:
      return *half_cls;
    case builtin::ClassId::half2_t:
      return *half2_cls;
    case builtin::ClassId::half3_t:
      return *half3_cls;
    case builtin::ClassId::half4_t:
      return *half4_cls;
    case builtin::ClassId::int_t:
      return *int_cls;
    case builtin::ClassId::int2_t:
      return *int2_cls;
    case builtin::ClassId::int3_t:
      return *int3_cls;
    case builtin::ClassId::int4_t:
      return *int4_cls;
    case builtin::ClassId::short_t:
      return *short_cls;
    case builtin::ClassId::short2_t:
      return *short2_cls;
    case builtin::ClassId::short3_t:
      return *short3_cls;
    case builtin::ClassId::short4_t:
      return *short4_cls;
    case builtin::ClassId::uchar_t:
      return *uchar_cls;
    case builtin::ClassId::uchar2_t:
      return *uchar2_cls;
    case builtin::ClassId::uchar3_t:
      return *uchar3_cls;
    case builtin::ClassId::uchar4_t:
      return *uchar4_cls;
    case builtin::ClassId::uint_t:
      return *uint_cls;
    case builtin::ClassId::uint2_t:
      return *uint2_cls;
    case builtin::ClassId::uint3_t:
      return *uint3_cls;
    case builtin::ClassId::uint4_t:
      return *uint4_cls;
    case builtin::ClassId::ushort_t:
      return *ushort_cls;
    case builtin::ClassId::ushort2_t:
      return *ushort2_cls;
    case builtin::ClassId::ushort3_t:
      return *ushort3_cls;
    case builtin::ClassId::ushort4_t:
      return *ushort4_cls;
    case builtin::ClassId::float2x2_t:
      return *float2x2_cls;
    case builtin::ClassId::float2x3_t:
      return *float2x3_cls;
    case builtin::ClassId::float2x4_t:
      return *float2x4_cls;
    case builtin::ClassId::float3x2_t:
      return *float3x2_cls;
    case builtin::ClassId::float3x3_t:
      return *float3x3_cls;
    case builtin::ClassId::float3x4_t:
      return *float3x4_cls;
    case builtin::ClassId::float4x2_t:
      return *float4x2_cls;
    case builtin::ClassId::float4x3_t:
      return *float4x3_cls;
    case builtin::ClassId::float4x4_t:
      return *float4x4_cls;
    default:
      return *err_cls;
  }
}

const SymbolClass &SymbolTable::make_type(const SymbolClass &base, int size) const
{
  /* Size 1 corresponds to the scalar base type itself. */
  if (size == 1) {
    /* '*&' to avoid compiler warning. */
    return *&base;
  }

  if (&base == float_cls) {
    switch (size) {
      case 2:
        return *float2_cls;
      case 3:
        return *float3_cls;
      case 4:
        return *float4_cls;
      default:
        break;
    }
  }
  else if (&base == int_cls) {
    switch (size) {
      case 2:
        return *int2_cls;
      case 3:
        return *int3_cls;
      case 4:
        return *int4_cls;
      default:
        break;
    }
  }
  else if (&base == uint_cls) {
    switch (size) {
      case 2:
        return *uint2_cls;
      case 3:
        return *uint3_cls;
      case 4:
        return *uint4_cls;
      default:
        break;
    }
  }
  else if (&base == bool_cls) {
    switch (size) {
      case 2:
        return *bool2_cls;
      case 3:
        return *bool3_cls;
      case 4:
        return *bool4_cls;
      default:
        break;
    }
  }
  else if (&base == half_cls) {
    switch (size) {
      case 2:
        return *half2_cls;
      case 3:
        return *half3_cls;
      case 4:
        return *half4_cls;
      default:
        break;
    }
  }
  else if (&base == char_cls) {
    switch (size) {
      case 2:
        return *char2_cls;
      case 3:
        return *char3_cls;
      case 4:
        return *char4_cls;
      default:
        break;
    }
  }
  else if (&base == uchar_cls) {
    switch (size) {
      case 2:
        return *uchar2_cls;
      case 3:
        return *uchar3_cls;
      case 4:
        return *uchar4_cls;
      default:
        break;
    }
  }
  else if (&base == short_cls) {
    switch (size) {
      case 2:
        return *short2_cls;
      case 3:
        return *short3_cls;
      case 4:
        return *short4_cls;
      default:
        break;
    }
  }
  else if (&base == ushort_cls) {
    switch (size) {
      case 2:
        return *ushort2_cls;
      case 3:
        return *ushort3_cls;
      case 4:
        return *ushort4_cls;
      default:
        break;
    }
  }
  else if (&base == float2_cls) {
    switch (size) {
      case 2:
        return *float2x2_cls;
      case 3:
        return *float3x2_cls;
      case 4:
        return *float4x2_cls;
      default:
        break;
    }
  }
  else if (&base == float3_cls) {
    switch (size) {
      case 2:
        return *float2x3_cls;
      case 3:
        return *float3x3_cls;
      case 4:
        return *float4x3_cls;
      default:
        break;
    }
  }
  else if (&base == float4_cls) {
    switch (size) {
      case 2:
        return *float2x4_cls;
      case 3:
        return *float3x4_cls;
      case 4:
        return *float4x4_cls;
      default:
        break;
    }
  }
  assert(0);
  return *err_cls;
}

/* Generates all scalar and vector types (e.g. int, int2, int3, int4). */
vector<SymbolTable::BuiltinType> SymbolTable::generate_builtin_types()
{
  vector<BuiltinType> types{
      {bool_cls, bool_cls},  {char_cls, char_cls},    {short_cls, short_cls},
      {int_cls, int_cls},    {uchar_cls, uchar_cls},  {ushort_cls, ushort_cls},
      {uint_cls, uint_cls},  {half_cls, half_cls},    {float_cls, float_cls},

      {bool2_cls, bool_cls}, {char2_cls, char_cls},   {short2_cls, short_cls},
      {int2_cls, int_cls},   {uchar2_cls, uchar_cls}, {ushort2_cls, ushort_cls},
      {uint2_cls, uint_cls}, {half2_cls, half_cls},   {float2_cls, float_cls},

      {bool3_cls, bool_cls}, {char3_cls, char_cls},   {short3_cls, short_cls},
      {int3_cls, int_cls},   {uchar3_cls, uchar_cls}, {ushort3_cls, ushort_cls},
      {uint3_cls, uint_cls}, {half3_cls, half_cls},   {float3_cls, float_cls},

      {bool4_cls, bool_cls}, {char4_cls, char_cls},   {short4_cls, short_cls},
      {int4_cls, int_cls},   {uchar4_cls, uchar_cls}, {ushort4_cls, ushort_cls},
      {uint4_cls, uint_cls}, {half4_cls, half_cls},   {float4_cls, float_cls},
  };
  return types;
}

const char *operator_id(OperatorType type)
{
  switch (type) {
    case OperatorType::Add:
      return "add_op_";
    case OperatorType::Sub:
      return "sub_op_";
    case OperatorType::Mul:
      return "mul_op_";
    case OperatorType::Div:
      return "div_op_";
    case OperatorType::Mod:
      return "mod_op_";
    case OperatorType::Xor:
      return "xor_op_";
    case OperatorType::And:
      return "and_op_";
    case OperatorType::Or:
      return "or_op_";
    case OperatorType::LeftShift:
      return "lsh_op_";
    case OperatorType::RightShift:
      return "rsh_op_";
    case OperatorType::BitwiseNot:
      return "bnot_op_";
    case OperatorType::Not:
      return "not_op_";
    case OperatorType::LessThan:
      return "lt_op_";
    case OperatorType::GreaterThan:
      return "gt_op_";
    case OperatorType::Assign:
      return "ass_op_";
    case OperatorType::AssignAdd:
      return "ass_add_op_";
    case OperatorType::AssignSub:
      return "ass_sub_op_";
    case OperatorType::AssignMul:
      return "ass_mul_op_";
    case OperatorType::AssignDiv:
      return "ass_div_op_";
    case OperatorType::AssignMod:
      return "ass_mod_op_";
    case OperatorType::AssignXor:
      return "ass_xor_op_";
    case OperatorType::AssignAnd:
      return "ass_and_op_";
    case OperatorType::AssignOr:
      return "ass_or_op_";
    case OperatorType::AssignLeftShift:
      return "ass_lsh_op_";
    case OperatorType::AssignRightShift:
      return "ass_rsh_op_";
    case OperatorType::Equal:
      return "eq_op_";
    case OperatorType::NotEqual:
      return "neq_op_";
    case OperatorType::LessEqual:
      return "lte_op_";
    case OperatorType::GreaterEqual:
      return "gte_op_";
    case OperatorType::LogicOr:
      return "lor_op_";
    case OperatorType::LogicAnd:
      return "land_op_";
    case OperatorType::Increment:
      return "inc_op_";
    case OperatorType::Decrement:
      return "dec_op_";
    case OperatorType::Deref:
      return "drf_op_";
    case OperatorType::FunctionCall:
      return "fn_op_";
    case OperatorType::Subscript:
      return "arr_op_";
    case OperatorType::Invalid:
      return "";
  }
}

OperatorType operator_id_from_token(lexit::TokenType type)
{
  switch (type) {
    default:
      return OperatorType::Invalid;
    case Plus:
      return OperatorType::Add;
    case Minus:
      return OperatorType::Sub;
    case Multiply:
      return OperatorType::Mul;
    case Divide:
      return OperatorType::Div;
    case Modulo:
      return OperatorType::Mod;
    case Xor:
      return OperatorType::Xor;
    case And:
      return OperatorType::And;
    case Or:
      return OperatorType::Or;
    case LShift:
      return OperatorType::LeftShift;
    case RShift:
      return OperatorType::RightShift;
    case BitwiseNot:
      return OperatorType::BitwiseNot;
    case Not:
      return OperatorType::Not;
    case LThan:
      return OperatorType::LessThan;
    case GThan:
      return OperatorType::GreaterThan;
    case Assign:
      return OperatorType::Assign;
    case AssignAdd:
      return OperatorType::AssignAdd;
    case AssignSub:
      return OperatorType::AssignSub;
    case AssignMul:
      return OperatorType::AssignMul;
    case AssignDiv:
      return OperatorType::AssignDiv;
      /* TODO. */
    // case AssignMod:
    //   return OperatorType::AssignMod;
    // case AssignXor:
    //   return OperatorType::AssignXor;
    // case AssignAnd:
    //   return OperatorType::AssignAnd;
    // case AssignOr:
    //   return OperatorType::AssignOr;
    case AssignLShift:
      return OperatorType::AssignLeftShift;
    case AssignRShift:
      return OperatorType::AssignRightShift;
    case Equal:
      return OperatorType::Equal;
    case NotEqual:
      return OperatorType::NotEqual;
    case LEqual:
      return OperatorType::LessEqual;
    case GEqual:
      return OperatorType::GreaterEqual;
    case LogicalOr:
      return OperatorType::LogicOr;
    case LogicalAnd:
      return OperatorType::LogicAnd;
    case Increment:
      return OperatorType::Increment;
    case Decrement:
      return OperatorType::Decrement;
    case SquareOpen:
      return OperatorType::Subscript;
    case ParOpen:
      return OperatorType::FunctionCall;
  }
}

}  // namespace bsl
