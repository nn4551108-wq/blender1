/* Fact format shared by extraction and solving.
 *
 * Facts are text lines with tab separated fields, the first field being the
 * fact type. Extraction writes one fact file per translation unit, the solver
 * loads and deduplicates all of them.
 *
 * Slot keys identify a parameter, return value or local variable:
 *   <function key>#<index>   parameter
 *   <function key>#ret       return value
 *   <function key>#this      method object, for const methods
 *   L@<file>:<offset>:<name> local variable or lambda parameter
 *
 * Fact types:
 *   S   key kind fkey fname qualname pname file line flags pointee class
 *         kind: P param, R return, T method, L local,
 *               A auto-deduced local (no edits)
 *         flags: c const candidate, r ref candidate, v pure virtual
 *   B   key                       definition analyzed
 *   CB  key reason loc            const blocked
 *   CD  key dep loc               const requires dep const
 *   RB  key reason loc            ref blocked
 *   RD  key                       unconditionally dereferenced (non-null proof)
 *   RU  key                       dereferenced or member accessed
 *   RP  key slot                  passed to parameter slot
 *   F   key kind loc [src]        value flowing into slot
 *         kind: nonnull, null, unknown, slot (src = slot key)
 *   G   key1 key2                 slots must be decided together (overrides)
 *   DL  key file:offset           declaration location, shared locations are grouped
 *   FB  fkey reason loc           block all slots of function
 *   E   file offset length text loc lit...
 *         edit, active when all literals hold, see below.
 *         Empty file means the location is not editable (macro body).
 *   MU  key macro                 slot used as argument of macro
 *   MUC key macro                 dereferenced within a macro argument, affects const only
 *   O   qualname arity fkey       overload information
 *   DN  name loc pattern          name used in dependent call, in the template
 *                                 pattern (empty when not known)
 *   DI  pattern                   template pattern instantiated with a body
 *   DCI key                       dependent call argument can be delegated to callees
 *   DCB key                       dependent call argument can not be delegated
 *   DCS key slot loc              callee slot of a delegated dependent call argument
 *   SKR id names                  identifiers (space separated) in an inactive
 *                                 preprocessor region or unparsed file
 *   SKD name                      macro defined in inactive preprocessor code
 *
 * Edit literals: C:key and R:key for const and reference decisions, D:key for
 * delegated dependent call arguments, ! negates.
 */

#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace rr {

/** Split a fact line into tab separated fields. */
inline std::vector<std::string_view> split_fields(std::string_view line)
{
  std::vector<std::string_view> fields;
  size_t start = 0;
  while (true) {
    const size_t tab = line.find('\t', start);
    if (tab == std::string_view::npos) {
      fields.push_back(line.substr(start));
      break;
    }
    fields.push_back(line.substr(start, tab - start));
    start = tab + 1;
  }
  return fields;
}

/** Join fields into a fact line, replacing tabs and newlines in fields. */
inline std::string join_fields(const std::vector<std::string> &fields)
{
  std::string line;
  for (size_t i = 0; i < fields.size(); i++) {
    if (i > 0) {
      line += '\t';
    }
    for (const char c : fields[i]) {
      line += (c == '\t' || c == '\n') ? ' ' : c;
    }
  }
  return line;
}

/**
 * Identifiers in source text, skipping comments, strings and characters. With
 * #mark_members, identifiers following "." or "->" are prefixed with ".". Offsets
 * of the identifiers in the text are added to #r_offsets.
 */
std::vector<std::string> lex_identifiers(std::string_view text,
                                         bool mark_members = false,
                                         std::vector<size_t> *r_offsets = nullptr);

/** Argument of a call found by lexing, see lex_calls(). */
struct LexicalArg {
  /* "null", "addr" (&x), "ident" (x), "simple" (a.b->c) or "complex". */
  std::string kind;
  unsigned begin = 0;
  unsigned end = 0;
  /* Offset of "&" for "addr". */
  unsigned amp = 0;
  std::string ident;
};

struct LexicalCall {
  std::string name;
  unsigned offset = 0;
  std::vector<LexicalArg> args;
};

/**
 * Calls like "f(&a, b)" in code that is not parsed, with offsets relative to
 * #base. Not declarations, member calls or calls in preprocessor directives.
 */
std::vector<LexicalCall> lex_calls(std::string_view text, unsigned base);

/**
 * Facts "LD qualname file offset argc rparen param..." for function definitions
 * and declarations in code that is not parsed, each parameter as
 * "sigil|sigil_offset|begin|used" where sigil is "*", "&" or "-".
 */
std::vector<std::string> lexical_definition_facts(std::string_view text,
                                                  unsigned base,
                                                  const std::string &file);

/**
 * Fact "LC name file offset argc arg..." with each argument as
 * "kind|begin|end|amp|var", var being the slot of a variable passed directly,
 * looked up in #vars by argument offset.
 */
std::string lexical_call_fact(const LexicalCall &call,
                              const std::string &file,
                              const std::map<unsigned, std::string> &vars);

}  // namespace rr
