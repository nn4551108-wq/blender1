/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shader_tool
 */

#include "symbol_variable.hh"
#include "symbol_function.hh"
#include "symbol_scope.hh"
#include "symbol_table.hh"

#include <cmath>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>

namespace bsl {

using namespace blender::gpu::shader::parser::ast;

SymbolVariable::SymbolVariable(SymbolScope &parent,
                               const SymbolClass &type,
                               Declarator decl,
                               const SymbolTable &table)
    : Symbol(
          string(decl.identifier().str()), string(decl.identifier().str()), decl.front(), &parent),
      type(type),
      array_dimensions(decl.array().dimensions()),
      is_bitfield(decl.bitfield().is_valid()),
      is_static(decl.type().is_static()),
      is_constexpr(decl.type().is_constexpr()),
      is_const(is_constexpr || decl.type().is_const()),
      is_compilation_const(AttrList(decl.type().prev()).contains_attr("compilation_constant")),
      is_ptr(decl.is_pointer())
{
  if (ArrayDecl array = decl.array(); array.is_valid()) {
    Subscript sub = array.sub();
    array_elements = 1;
    for (int i = 0; i < array_dimensions; ++i, sub = sub.next()) {
      Node node = sub.expr().child_first();
      if (!node.is_valid()) {
        array_elements = -1;
        break;
      }
      auto [result, _] = table.expr_type_analysis(parent, node);
      if (!result.is_constexpr()) {
        array_elements = -1;
        break;
      }
      array_elements *= result.value.comp_as<int>(0);
    }
  }
}

void SymbolVariable::set_offset(bool is_union, int &offset)
{
  if (is_union) {
    this->offset = 0;
  }
  else {
    this->offset = pad(offset, this->type.align);
    offset = this->offset;
    int elements = (this->array_dimensions == 0) ? 1 : this->array_elements;
    if (elements != -1) {
      offset += this->type.size * elements;
    }
    else {
      /* TODO(fclem): Maybe assert here. There is no reason to allow non-static array size. */
      offset += this->type.size;
    }
  }
}

/* Can be null if in global space. */
SymbolClass *SymbolVariable::parent_class()
{
  return this->parent->as_class();
}

static std::string to_string_exact(float val)
{
  std::stringstream ss;
  ss << std::setprecision(std::numeric_limits<float>::max_digits10) << val;
  string str = ss.str();
  /* Add trailing zero if there is no decimal. */
  if (str.find_first_of(".eE") == std::string::npos) {
    str += ".0";
  }
  return str + "f";
}

std::string constexpr_to_string(const ConstexprValue &v)
{
  const int size = v.values.size();
  const ConstexprValue::CompType comp_type = v.comp_type();
  std::string s;

  if (size > 1) {
    switch (comp_type) {
      case ConstexprValue::BOOL:
        s += "bool";
        break;
      case ConstexprValue::UINT:
        s += "uint";
        break;
      case ConstexprValue::INT:
        s += "int";
        break;
      case ConstexprValue::FLOAT:
        s += "float";
        break;
    }
    s += std::to_string(size) + "(";
  }

  for (int i = 0; i < size; ++i) {
    switch (comp_type) {
      case ConstexprValue::BOOL:
        s += v.values[i] ? "true" : "false";
        break;
      case ConstexprValue::UINT:
        s += std::to_string(v.values[i]) + "u";
        break;
      case ConstexprValue::INT:
        s += std::to_string(int32_t(v.values[i]));
        break;
      case ConstexprValue::FLOAT:
        if (std::isnan(std::bit_cast<float>(v.values[i]))) {
          s += "uintBitsToFloat(0x7FC00000u)";
        }
        else {
          s += to_string_exact(std::bit_cast<float>(v.values[i]));
        }
        break;
    }
    if (size > 1 && i < size - 1) {
      s += ", ";
    }
  }

  if (size > 1) {
    s += ")";
  }

  return s;
}

string SymbolVariable::value_str() const
{
  assert(is_constexpr);
  return constexpr_to_string(value);
}

bool SymbolVariable::is_minifiable() const
{
  if (this->is_error || this->is_this || this->is_macro || this->is_constexpr || this->is_static ||
      this->is_bitfield || this->is_compilation_const)
  {
    /* Static members and generated symbols are referenced through mangled paths. */
    return false;
  }
  if (this->res_type != ResourceType::NONE) {
    /* Resources are referenced by the pipeline back-ends. */
    return false;
  }
  if (parent == nullptr || parent->type == SymbolScope::CLASS) {
    /* Class members are part of the interface of the class. */
    return false;
  }
  const SymbolFunction *fn = parent->parent_function();
  if (fn == nullptr || fn->is_entry_point()) {
    /* Only locals inside non-entry-point functions can be renamed safely.
     * Entry-point signatures are part of the pipeline interface. */
    return false;
  }
  return true;
}

string SymbolIdentifierGenerator::id_from_index(int index, char prefix)
{
  static constexpr int char_count = 62;

  static constexpr char chars[char_count + 1] =
      "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";

  int len = 0;
  for (int i = index; i > 0; i /= char_count) {
    ++len;
  }

  /* Identifiers are prefixed by 'v' or 'f' depending on their kind. The prefix being a letter,
   * digits are valid at any position of the remaining suffix. */
  string id(len + 2, '_');
  id[1] = prefix;
  for (int i = 2; i < id.size(); i++, index /= char_count) {
    id[i] = chars[index % char_count];
  }
  return id;
}

bool SymbolIdentifierGenerator::is_reserved(string &str)
{
  /**
   * Words that can never be used as minified identifiers (reachable names only, that is without
   * any characters that the generator cannot produce like `#`, `.` or `_`).
   */
  static std::set<string> reserved_words = {
      /* C/C++ keywords. */
      "alignas",
      "alignof",
      "and",
      "asm",
      "auto",
      "bool",
      "break",
      "case",
      "catch",
      "char",
      "class",
      "const",
      "constexpr",
      "continue",
      "decltype",
      "default",
      "delete",
      "do",
      "double",
      "else",
      "enum",
      "explicit",
      "export",
      "extern",
      "false",
      "float",
      "for",
      "friend",
      "goto",
      "if",
      "inline",
      "int",
      "long",
      "mutable",
      "namespace",
      "new",
      "noexcept",
      "not",
      "nullptr",
      "or",
      "private",
      "protected",
      "public",
      "register",
      "return",
      "short",
      "signed",
      "sizeof",
      "static",
      "struct",
      "switch",
      "template",
      "this",
      "thread_local",
      "true",
      "try",
      "typedef",
      "typename",
      "union",
      "unsigned",
      "using",
      "virtual",
      "void",
      "volatile",
      "while",
      "xor",
      /* GLSL keywords. */
      "attribute",
      "buffer",
      "centroid",
      "coherent",
      "common",
      "discard",
      "flat",
      "highp",
      "in",
      "inout",
      "invariant",
      "layout",
      "lowp",
      "mediump",
      "noperspective",
      "out",
      "patch",
      "precision",
      "readonly",
      "read_write",
      "restrict",
      "sampler",
      "uniform",
      "varying",
      "writeonly",
      /* MSL keywords. */
      "bfloat",
      "constant",
      "device",
      "kernel",
      "quadcast",
      "quadgather",
      "quadop",
      "thread",
      /* Shader-tool entry point. */
      "main",
  };
  return reserved_words.contains(str);
}

}  // namespace bsl
