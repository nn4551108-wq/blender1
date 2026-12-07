/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include "shader_tool_testing.hh"

namespace blender::gpu::tests {

using namespace shader::parser;
using namespace shader;
using namespace std;

TEST(shader_tool, Operator)
{
  {
    /* Test in-class operators. */
    string input = R"(
struct S {
  int v;

  /* Binary arithmetic operators. */
  int operator+(int t) { return t; }
  float operator+(float t) { return t; }
  int operator-(int t) { return t; }
  int operator*(int t) { return t; }
  int operator/(int t) { return t; }
  int operator%(int t) { return t; }

  /* Bitwise and shift operators. */
  int operator&(int t) { return t; }
  int operator|(int t) { return t; }
  int operator^(int t) { return t; }
  int operator<<(int t) { return t; }
  int operator>>(int t) { return t; }

  /* Comparison and logical operators. */
  bool operator==(int t) { return v == t; }
  bool operator!=(int t) { return v != t; }
  bool operator<(int t) { return v < t; }
  bool operator>(int t) { return v > t; }
  bool operator<=(int t) { return v <= t; }
  bool operator>=(int t) { return v >= t; }
  bool operator||(int t) { return t != 0; }
  bool operator&&(int t) { return t != 0; }

  /* Assignment operators. */
  int operator=(int t) { v = t; return v; }
  int operator+=(int t) { v = v + t; return v; }
  int operator-=(int t) { v = v - t; return v; }
  int operator*=(int t) { v = v * t; return v; }
  int operator/=(int t) { v = v / t; return v; }
  int operator<<=(int t) { v = v << t; return v; }
  int operator>>=(int t) { v = v >> t; return v; }

  /* Prefix unary operators. */
  int operator+() { return v; }
  int operator-() { return -v; }
  int operator~() const { return ~v; }
  bool operator!() const { return v == 0; }
  int operator++() { v = v + 1; return v; }
  int operator--() { v = v - 1; return v; }

  /* Post fix unary operators (dummy int argument). */
  int operator++(int t) { int r = v; v = v + 1; return r; }
  int operator--(int t) { int r = v; v = v - 1; return r; }

  /* Subscript operator. */
  int operator[](int t) { return v + t; }

  /* Call operator. Note: declared here for parse/registration coverage,
    * but calling it is not implemented in codegen yet. */
  int operator()(int t) { return v + t; }
};

void use_int(int i) {}

void foo(S s, float f)
{
  /* Binary operator calls, lowering to '<op>_op_(obj, arg)'. */
  int r_add_i = s + 1;
  float r_add_f = s + f;
  int r_sub = s - 1;
  int r_mul = s * 2;
  int r_div = s / 2;
  int r_mod = s % 2;
  int r_and = s & 1;
  int r_or = s | 1;
  int r_xor = s ^ 1;
  int r_lsh = s << 1;
  int r_rsh = s >> 1;

  /* Prefix unary calls, lowering to '<op>_op_(obj)'. */
  int u_plus = +s;
  int u_minus = -s;
  int u_bnot = ~s;
  bool u_not = !s;

  /* Increment and decrement. */
  ++s;
  --s;
  s++;
  s--;
  int post_inc = s++;
  int post_dec = s--;

  /* Assignment calls, lowering to '<op>_op_(obj, arg)'. */
  s = 1;
  s += 1;
  s -= 1;
  s *= 2;
  s /= 2;
  s <<= 1;
  s >>= 1;

  /* Subscript, lowering to 'arr_op_(obj, index)'. */
  int r_subscript = s[0];

  /* Expressions inside the type checker pass (conditions and call arguments
    * run expr_type_analysis, which must resolve operator overloads). */
  use_int(s + 1);
  use_int(s * 2);
  use_int(s[0]);
  if (s == 1) {}
  if (s != 1) {}
  if (s < 1) {}
  if (s > 1) {}
  if (s <= 1) {}
  if (s >= 1) {}
  if (s && 1) {}
  if (s || 1) {}
}
)";
    string expect = R"(
struct S {
  int v;
#line 57
};
#line 2
S S_ctor_() {S r;r.v=0;return r;}

#ifndef GPU_METAL
int _add_op_(_ref(S ,this_), int t);
int _add_op_(_ref(S ,this_));
float _add_op_(_ref(S ,this_), float t);
int _sub_op_(_ref(S ,this_), int t);
int _sub_op_(_ref(S ,this_));
int _mul_op_(_ref(S ,this_), int t);
int _div_op_(_ref(S ,this_), int t);
int _mod_op_(_ref(S ,this_), int t);
int _and_op_(_ref(S ,this_), int t);
int _or_op_(_ref(S ,this_), int t);
int _xor_op_(_ref(S ,this_), int t);
int _lsh_op_(_ref(S ,this_), int t);
int _rsh_op_(_ref(S ,this_), int t);
bool _eq_op_(_ref(S ,this_), int t);
bool _neq_op_(_ref(S ,this_), int t);
bool _lt_op_(_ref(S ,this_), int t);
bool _gt_op_(_ref(S ,this_), int t);
bool _lte_op_(_ref(S ,this_), int t);
bool _gte_op_(_ref(S ,this_), int t);
bool _lor_op_(_ref(S ,this_), int t);
bool _land_op_(_ref(S ,this_), int t);
int _ass_op_(_ref(S ,this_), int t);
int _ass_add_op_(_ref(S ,this_), int t);
int _ass_sub_op_(_ref(S ,this_), int t);
int _ass_mul_op_(_ref(S ,this_), int t);
int _ass_div_op_(_ref(S ,this_), int t);
int _ass_lsh_op_(_ref(S ,this_), int t);
int _ass_rsh_op_(_ref(S ,this_), int t);
int _bnot_op_(S this_);
bool _not_op_(S this_);
int _inc_op_(_ref(S ,this_));
int _inc_op_(_ref(S ,this_), int t);
int _dec_op_(_ref(S ,this_));
int _dec_op_(_ref(S ,this_), int t);
int _arr_op_(_ref(S ,this_), int t);
int _fn_op_(_ref(S ,this_), int t);
#endif
#line 6
  int _add_op_(_ref(S ,this_), int t) {
#line 6
                         return t; }
  float _add_op_(_ref(S ,this_), float t) {
#line 7
                             return t; }
  int _sub_op_(_ref(S ,this_), int t) {
#line 8
                         return t; }
  int _mul_op_(_ref(S ,this_), int t) {
#line 9
                         return t; }
  int _div_op_(_ref(S ,this_), int t) {
#line 10
                         return t; }
  int _mod_op_(_ref(S ,this_), int t) {
#line 11
                         return t; }


  int _and_op_(_ref(S ,this_), int t) {
#line 14
                         return t; }
  int _or_op_(_ref(S ,this_), int t) {
#line 15
                         return t; }
  int _xor_op_(_ref(S ,this_), int t) {
#line 16
                         return t; }
  int _lsh_op_(_ref(S ,this_), int t) {
#line 17
                          return t; }
  int _rsh_op_(_ref(S ,this_), int t) {
#line 18
                          return t; }


  bool _eq_op_(_ref(S ,this_), int t) {
#line 21
                           return this_.v == t;
#line 21
                                          }
  bool _neq_op_(_ref(S ,this_), int t) {
#line 22
                           return this_.v != t;
#line 22
                                          }
  bool _lt_op_(_ref(S ,this_), int t) {
#line 23
                          return this_.v < t;
#line 23
                                        }
  bool _gt_op_(_ref(S ,this_), int t) {
#line 24
                          return this_.v > t;
#line 24
                                        }
  bool _lte_op_(_ref(S ,this_), int t) {
#line 25
                           return this_.v <= t;
#line 25
                                          }
  bool _gte_op_(_ref(S ,this_), int t) {
#line 26
                           return this_.v >= t;
#line 26
                                          }
  bool _lor_op_(_ref(S ,this_), int t) {
#line 27
                           return t != 0; }
  bool _land_op_(_ref(S ,this_), int t) {
#line 28
                           return t != 0; }


  int _ass_op_(_ref(S ,this_), int t) {
#line 31
                         this_.v = t; return this_.v;
#line 31
                                          }
  int _ass_add_op_(_ref(S ,this_), int t) {
#line 32
                          this_.v = this_.v + t; return this_.v;
#line 32
                                               }
  int _ass_sub_op_(_ref(S ,this_), int t) {
#line 33
                          this_.v = this_.v - t; return this_.v;
#line 33
                                               }
  int _ass_mul_op_(_ref(S ,this_), int t) {
#line 34
                          this_.v = this_.v * t; return this_.v;
#line 34
                                               }
  int _ass_div_op_(_ref(S ,this_), int t) {
#line 35
                          this_.v = this_.v / t; return this_.v;
#line 35
                                               }
  int _ass_lsh_op_(_ref(S ,this_), int t) {
#line 36
                           this_.v = this_.v << t; return this_.v;
#line 36
                                                 }
  int _ass_rsh_op_(_ref(S ,this_), int t) {
#line 37
                           this_.v = this_.v >> t; return this_.v;
#line 37
                                                 }


  int _add_op_(_ref(S ,this_)) {
#line 40
                    return this_.v;
#line 40
                              }
  int _sub_op_(_ref(S ,this_)) {
#line 41
                    return -this_.v;
#line 41
                               }
  int _bnot_op_(S this_)       {
#line 42
                          return ~this_.v;
#line 42
                                     }
  bool _not_op_(S this_)       {
#line 43
                           return this_.v == 0;
#line 43
                                          }
  int _inc_op_(_ref(S ,this_)) {
#line 44
                     this_.v = this_.v + 1; return this_.v;
#line 44
                                          }
  int _dec_op_(_ref(S ,this_)) {
#line 45
                     this_.v = this_.v - 1; return this_.v;
#line 45
                                          }


  int _inc_op_(_ref(S ,this_), int t) {
#line 48
                          int r = this_.v; this_.v = this_.v + 1; return r;
#line 48
                                                          }
  int _dec_op_(_ref(S ,this_), int t) {
#line 49
                          int r = this_.v; this_.v = this_.v - 1; return r;
#line 49
                                                          }


  int _arr_op_(_ref(S ,this_), int t) {
#line 52
                          return this_.v + t;
#line 52
                                        }
#line 56
  int _fn_op_(_ref(S ,this_), int t) {
#line 56
                          return this_.v + t;
#line 56
                                        }


void use_int(int i) {
#line 59
                     }

void foo(S s, float f)
{

  int r_add_i = _add_op_(s ,1);
  float r_add_f = _add_op_(s ,f);
  int r_sub = _sub_op_(s ,1);
  int r_mul = _mul_op_(s ,2);
  int r_div = _div_op_(s ,2);
  int r_mod = _mod_op_(s ,2);
  int r_and = _and_op_(s ,1);
  int r_or = _or_op_(s ,1);
  int r_xor = _xor_op_(s ,1);
  int r_lsh = _lsh_op_(s ,1);
  int r_rsh = _rsh_op_(s ,1);


  int u_plus = _add_op_(s);
  int u_minus = _sub_op_(s);
  int u_bnot = _bnot_op_(s);
  bool u_not = _not_op_(s);


  _inc_op_(s);
  _dec_op_(s);
  _inc_op_(s, 0);
  _dec_op_(s, 0);
  int post_inc = _inc_op_(s, 0);
  int post_dec = _dec_op_(s, 0);


  _ass_op_(s ,1);
  _ass_add_op_(s ,1);
  _ass_sub_op_(s ,1);
  _ass_mul_op_(s ,2);
  _ass_div_op_(s ,2);
  _ass_lsh_op_(s ,1);
  _ass_rsh_op_(s ,1);


  int r_subscript = _arr_op_(s,0);
#line 104
  use_int(_add_op_(s ,1));
  use_int(_mul_op_(s ,2));
  use_int(_arr_op_(s,0));
  if (_eq_op_(s ,1)) {
#line 107
               }
  if (_neq_op_(s ,1)) {
#line 108
               }
  if (_lt_op_(s ,1)) {
#line 109
              }
  if (_gt_op_(s ,1)) {
#line 110
              }
  if (_lte_op_(s ,1)) {
#line 111
               }
  if (_gte_op_(s ,1)) {
#line 112
               }
  if (_land_op_(s ,1)) {
#line 113
               }
  if (_lor_op_(s ,1)) {
#line 114
               }
}
)";

    auto [output, _, error] = process_test_string(input, Language::BSL);
    EXPECT_EQ(output, expect);
    EXPECT_EQ(error, "");
  }
  {
    string input = R"(
struct S {
  int v;

  friend int operator+(int a, int t) { return t; }
};
)";
    auto [output, _, error] = process_test_string(input, Language::BSL);
    EXPECT_EQ(error, "Syntax Error: Expected token \"(\" but got \"operator\"");
  }
  {
    string input = R"(
struct S {
  int v;

  int operator+(int t) { return t; }
};

void f(S s)
{
  1 + s;
}
)";
    auto [output, _, error] = process_test_string(input, Language::BSL);
    EXPECT_EQ(error, "Invalid operands to binary expression ('int' + 'S')");
  }
  {
    string input = R"(
struct S {
  int operator->() { return t; }
};
)";
    auto [output, _, error] = process_test_string(input, Language::BSL);
    EXPECT_EQ(error, "Unexpected token \">\"");
  }
  {
    string input = R"(
struct S {};

void f(S s)
{
  s + 1;
}
)";
    auto [output, _, error] = process_test_string(input, Language::BSL);
    EXPECT_EQ(error, "Invalid operands to binary expression ('S' + 'int')");
  }
}

}  // namespace blender::gpu::tests
