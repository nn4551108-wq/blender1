/* Fact extraction from a single translation unit. See facts.hh for the format.
 *
 * Variables of pointer or reference type ("tracked variables") are followed
 * through every use. For each use we record:
 * - Whether adding const to the pointee is possible (CB/CD facts).
 * - Whether converting a pointer to a reference is possible (RB facts), and
 *   which edits the conversion needs (E facts with conditions).
 * - Which values flow into pointer slots, to prove them non-null (F facts).
 *
 * Anything not understood blocks the conversion: unknown contexts must never
 * lead to edits. */

#include "extract.hh"
#include "facts.hh"

#include "clang/AST/ASTConsumer.h"
#include "clang/AST/ASTContext.h"
#include "clang/AST/ParentMapContext.h"
#include "clang/AST/RecursiveASTVisitor.h"
#include "clang/Analysis/Analyses/Dominators.h"
#include "clang/Analysis/CFG.h"
#include "clang/Frontend/CompilerInstance.h"
#include "clang/Frontend/FrontendActions.h"
#include "clang/Index/USRGeneration.h"
#include "clang/Lex/Lexer.h"
#include "clang/Lex/PPCallbacks.h"
#include "clang/Lex/Preprocessor.h"
#include "clang/Tooling/Tooling.h"
#include "llvm/Support/FileSystem.h"
#include "llvm/Support/MemoryBuffer.h"
#include "llvm/Support/Path.h"
#include "llvm/Support/VirtualFileSystem.h"

#include <map>
#include <optional>
#include <regex>
#include <set>
#include <unordered_map>

using namespace clang;

namespace rr {

std::string normalize_path(const std::string &path)
{
  llvm::SmallString<256> real;
  if (!llvm::sys::fs::real_path(path, real)) {
    return std::string(real);
  }
  llvm::SmallString<256> abs(path);
  llvm::sys::fs::make_absolute(abs);
  llvm::sys::path::remove_dots(abs, true);
  return std::string(abs);
}

std::vector<std::string> lex_identifiers(std::string_view text,
                                         const bool mark_members,
                                         std::vector<size_t> *r_offsets)
{
  std::vector<std::string> result;
  size_t i = 0;
  const size_t n = text.size();
  /* After "." or "->", the identifier names a member. */
  bool member = false;
  auto is_ident_start = [](char c) { return std::isalpha((unsigned char)c) || c == '_'; };
  auto is_ident = [](char c) { return std::isalnum((unsigned char)c) || c == '_'; };
  while (i < n) {
    const char c = text[i];
    if (c == '/' && i + 1 < n && text[i + 1] == '/') {
      while (i < n && text[i] != '\n') {
        i++;
      }
    }
    else if (c == '/' && i + 1 < n && text[i + 1] == '*') {
      const size_t end = text.find("*/", i + 2);
      i = (end == std::string_view::npos) ? n : end + 2;
    }
    else if (c == '"' || c == '\'') {
      i++;
      while (i < n && text[i] != c && text[i] != '\n') {
        i += (text[i] == '\\') ? 2 : 1;
      }
      i++;
      member = false;
    }
    else if (is_ident_start(c)) {
      const size_t start = i;
      while (i < n && is_ident(text[i])) {
        i++;
      }
      /* Followed by "*", "&", "::" and the like it names a type, not a call.
       * A destructor name like "~Class" doesn't construct either. */
      bool type_use = mark_members && !member && start > 0 && text[start - 1] == '~';
      if (mark_members && !member && !type_use) {
        size_t j = i;
        while (j < n && (text[j] == ' ' || text[j] == '\t' || text[j] == '\n')) {
          j++;
        }
        if (j < n) {
          const char next = text[j];
          type_use = next == '*' || next == '&' || next == ',' || next == ')' || next == ';' ||
                     next == '{' || (next == ':' && j + 1 < n && text[j + 1] == ':') ||
                     (next == '>' && !(j + 1 < n && text[j + 1] == '('));
        }
      }
      result.emplace_back(std::string(member && mark_members ? "." : type_use ? "~" : "") +
                          std::string(text.substr(start, i - start)));
      if (r_offsets) {
        r_offsets->push_back(start);
      }
      member = false;
    }
    else if (std::isdigit((unsigned char)c)) {
      while (i < n && is_ident(text[i])) {
        i++;
      }
      member = false;
    }
    else {
      if (c == '.' || (c == '-' && i + 1 < n && text[i + 1] == '>')) {
        member = true;
        i += (c == '.') ? 1 : 2;
        continue;
      }
      if (!std::isspace((unsigned char)c)) {
        member = false;
      }
      i++;
    }
  }
  return result;
}

/** Macro names defined with #define in the text. */
static std::vector<std::string> lex_defines(std::string_view text,
                                            std::vector<size_t> *r_offsets = nullptr)
{
  static const std::regex define_re(R"(#\s*define\s+([A-Za-z_][A-Za-z0-9_]*))");
  std::vector<std::string> result;
  const std::string str(text);
  for (std::sregex_iterator it(str.begin(), str.end(), define_re), end; it != end; ++it) {
    result.push_back((*it)[1].str());
    if (r_offsets) {
      r_offsets->push_back(size_t(it->position(0)));
    }
  }
  return result;
}

/** Comma separated offsets. */
static std::string join_offsets(const std::vector<unsigned> &offsets)
{
  std::string text;
  for (const unsigned offset : offsets) {
    text += (text.empty() ? "" : ",") + std::to_string(offset);
  }
  return text;
}

/**
 * Identifiers of an inactive preprocessor region or unparsed file. A region of
 * a parsed file has its inclusion and content range appended, see #SkippedRange.
 */
static std::string region_fact(const std::string &id,
                               const std::set<std::string> &names,
                               const std::string &file = "",
                               const std::map<std::string, std::vector<unsigned>> *positions =
                                   nullptr)
{
  std::string line = "SKR\t" + id + "\t";
  for (const std::string &name : names) {
    line += name;
    if (positions) {
      line += "@" + join_offsets(positions->at(name));
    }
    line += " ";
  }
  if (!file.empty()) {
    line += "\t" + file;
  }
  return line;
}

/* -------------------------------------------------------------------- */
/** Lexical calls, in code that is not parsed. */

namespace {

struct LexToken {
  enum Kind { Ident, Number, String, Punct } kind;
  std::string_view text;
  unsigned offset;
};

/** Tokens of code, without comments and preprocessor directive lines. */
std::vector<LexToken> lex_tokens(std::string_view text)
{
  std::vector<LexToken> tokens;
  size_t i = 0;
  const size_t n = text.size();
  bool line_start = true;
  auto is_ident = [](char c) { return std::isalnum((unsigned char)c) || c == '_'; };
  while (i < n) {
    const char c = text[i];
    if (c == '\n') {
      line_start = true;
      i++;
      continue;
    }
    if (std::isspace((unsigned char)c)) {
      i++;
      continue;
    }
    if (c == '#' && line_start) {
      /* Directive, including continuation lines. */
      while (i < n && text[i] != '\n') {
        i += (text[i] == '\\' && i + 1 < n) ? 2 : 1;
      }
      continue;
    }
    line_start = false;
    if (c == '/' && i + 1 < n && text[i + 1] == '/') {
      while (i < n && text[i] != '\n') {
        i++;
      }
      continue;
    }
    if (c == '/' && i + 1 < n && text[i + 1] == '*') {
      const size_t end = text.find("*/", i + 2);
      i = (end == std::string_view::npos) ? n : end + 2;
      continue;
    }
    const size_t start = i;
    LexToken::Kind kind = LexToken::Punct;
    if (c == '"' || c == '\'') {
      i++;
      while (i < n && text[i] != c && text[i] != '\n') {
        i += (text[i] == '\\') ? 2 : 1;
      }
      i++;
      kind = LexToken::String;
    }
    else if (std::isalpha((unsigned char)c) || c == '_') {
      while (i < n && is_ident(text[i])) {
        i++;
      }
      kind = LexToken::Ident;
    }
    else if (std::isdigit((unsigned char)c)) {
      while (i < n && (is_ident(text[i]) || text[i] == '.')) {
        i++;
      }
      kind = LexToken::Number;
    }
    else {
      static const char *two[] = {"->", "::", "&&", "||", "==", "!=", "<=", ">=", "++", "--"};
      i++;
      for (const char *t : two) {
        if (text.substr(start, 2) == t) {
          i = start + 2;
          break;
        }
      }
    }
    tokens.push_back({kind, text.substr(start, std::min(i, n) - start), unsigned(start)});
  }
  return tokens;
}

}  // namespace

std::vector<LexicalCall> lex_calls(std::string_view text, const unsigned base)
{
  static const std::set<std::string_view> keywords = {
      "return", "else", "case", "do", "throw", "co_return"};
  const std::vector<LexToken> tokens = lex_tokens(text);
  std::vector<LexicalCall> calls;
  for (size_t t = 0; t < tokens.size(); t++) {
    if (tokens[t].kind != LexToken::Ident) {
      continue;
    }
    /* Not a declaration, member or qualified name. Metal kernel functions are
     * members of the kernel context, "context.f()" calls them. A variable
     * declared with constructor arguments, like "Scope scope(this)", calls the
     * constructor of its type. */
    size_t name_token = t;
    bool variable = false;
    const bool make = (tokens[t].text == "make_unique" || tokens[t].text == "make_shared") &&
                      t + 3 < tokens.size() && tokens[t + 1].text == "<" &&
                      tokens[t + 2].kind == LexToken::Ident && tokens[t + 3].text == ">";
    if (t > 0 && !make) {
      const LexToken &prev = tokens[t - 1];
      const bool kernel_context = (prev.text == "." || prev.text == "->") && t > 1 &&
                                  tokens[t - 2].text == "context";
      if (prev.kind == LexToken::Ident && !keywords.count(prev.text) &&
          !(t > 1 && (tokens[t - 2].text == "::" || tokens[t - 2].text == "." ||
                      tokens[t - 2].text == "->")))
      {
        name_token = t - 1;
        variable = true;
      }
      else if (!kernel_context &&
               ((prev.kind == LexToken::Ident && !keywords.count(prev.text)) ||
                prev.text == "." || prev.text == "->" ||
                prev.text == "::" || prev.text == "~"))
      {
        continue;
      }
    }
    /* "make_unique<T>(...)" constructs T. */
    if (make) {
      name_token = t + 2;
    }
    size_t open = t + 1;
    if (open < tokens.size() && tokens[open].text == "<") {
      /* Template arguments. */
      int depth = 0;
      for (; open < tokens.size(); open++) {
        depth += (tokens[open].text == "<") - (tokens[open].text == ">");
        if (depth == 0) {
          break;
        }
      }
      open++;
    }
    if (open >= tokens.size() || tokens[open].text != "(") {
      continue;
    }
    /* Arguments, split at commas outside of brackets. */
    if (variable && open != t + 1) {
      continue;
    }
    LexicalCall call;
    call.name = std::string(tokens[name_token].text);
    call.offset = base + tokens[name_token].offset;
    std::vector<std::pair<size_t, size_t>> ranges;
    int depth = 0;
    size_t arg_begin = open + 1;
    size_t close = open;
    for (size_t k = open; k < tokens.size(); k++) {
      const std::string_view tok = tokens[k].text;
      if (tok == "(" || tok == "[" || tok == "{") {
        depth++;
      }
      else if (tok == ")" || tok == "]" || tok == "}") {
        depth--;
        if (depth == 0) {
          if (k > arg_begin || !ranges.empty()) {
            ranges.emplace_back(arg_begin, k);
          }
          close = k;
          break;
        }
      }
      else if (tok == "," && depth == 1) {
        ranges.emplace_back(arg_begin, k);
        arg_begin = k + 1;
      }
    }
    if (close == open) {
      continue;
    }
    if (variable) {
      /* Parameters like "Type name" or "Type *" make it a function declaration. */
      bool parameters = ranges.empty();
      for (const auto &[a, b] : ranges) {
        for (size_t k = a; k + 1 < b + 1 && k < b; k++) {
          const bool ident = tokens[k].kind == LexToken::Ident;
          const bool next_ident = k + 1 < b && tokens[k + 1].kind == LexToken::Ident;
          const bool next_sigil = k + 1 < b &&
                                  (tokens[k + 1].text == "*" || tokens[k + 1].text == "&");
          parameters |= ident && (next_ident || (next_sigil && (k + 2 == b ||
                                                                 tokens[k + 2].kind ==
                                                                     LexToken::Ident)));
        }
      }
      if (parameters) {
        continue;
      }
    }
    for (const auto &[a, b] : ranges) {
      LexicalArg arg;
      if (a >= b) {
        arg.kind = "complex";
        call.args.push_back(arg);
        continue;
      }
      arg.begin = base + tokens[a].offset;
      arg.end = base + tokens[b - 1].offset + unsigned(tokens[b - 1].text.size());
      const std::string_view first = tokens[a].text;
      if (b - a == 1 && (first == "nullptr" || first == "NULL" || first == "0")) {
        arg.kind = "null";
      }
      else if (first == "&" && b - a > 1) {
        arg.kind = "addr";
        arg.amp = base + tokens[a].offset;
      }
      else if (b - a == 1 && tokens[a].kind == LexToken::Ident) {
        arg.kind = "ident";
        arg.ident = std::string(first);
      }
      else {
        /* Member access chain like "a.b->c[i]" needs no parentheses. */
        bool simple = tokens[a].kind == LexToken::Ident;
        int bracket = 0;
        for (size_t k = a + 1; k < b && simple; k++) {
          const std::string_view tok = tokens[k].text;
          if (tok == "[") {
            bracket++;
          }
          else if (tok == "]") {
            bracket--;
          }
          else if (bracket == 0) {
            const bool member_op = tok == "." || tok == "->";
            const bool after_member = tokens[k - 1].text == "." || tokens[k - 1].text == "->";
            simple = member_op ? !after_member :
                                 (after_member && tokens[k].kind == LexToken::Ident);
          }
        }
        arg.kind = simple ? "simple" : "complex";
      }
      call.args.push_back(arg);
    }
    calls.push_back(std::move(call));
  }
  return calls;
}

std::vector<std::string> lexical_definition_facts(std::string_view text,
                                                  const unsigned base,
                                                  const std::string &file)
{
  static const std::set<std::string_view> not_types = {
      "return", "else", "case", "do", "throw", "new", "delete", "co_return", "sizeof"};
  const std::vector<LexToken> tokens = lex_tokens(text);
  std::vector<std::string> facts;
  for (size_t t = 0; t < tokens.size(); t++) {
    if (tokens[t].text != "(" || t == 0 || tokens[t - 1].kind != LexToken::Ident) {
      continue;
    }
    /* Qualified name before the parenthesis, and a type before that. */
    size_t q = t - 1;
    while (q >= 2 && tokens[q - 1].text == "::" && tokens[q - 2].kind == LexToken::Ident) {
      q -= 2;
    }
    /* Constructors have no return type, like "Class::Class(". */
    const bool constructor = q + 2 < t && tokens[t - 1].text == tokens[t - 3].text;
    if (q == 0 && !constructor) {
      continue;
    }
    if (!constructor) {
      const LexToken &before = tokens[q - 1];
      if (!((before.kind == LexToken::Ident && !not_types.count(before.text)) ||
            before.text == "*" || before.text == "&" || before.text == ">"))
      {
        continue;
      }
    }
    std::string qualname;
    for (size_t k = q; k < t; k++) {
      qualname += tokens[k].text;
    }
    /* Parameters, split at commas outside of brackets. */
    int depth = 0;
    size_t close = t;
    std::vector<std::pair<size_t, size_t>> params;
    size_t begin = t + 1;
    for (size_t k = t; k < tokens.size(); k++) {
      const std::string_view tok = tokens[k].text;
      if (tok == "(" || tok == "[" || tok == "{" || tok == "<") {
        depth++;
      }
      else if (tok == ")" || tok == "]" || tok == "}" || tok == ">") {
        depth--;
        if (depth == 0) {
          if (k > begin) {
            params.emplace_back(begin, k);
          }
          close = k;
          break;
        }
      }
      else if (tok == "," && depth == 1) {
        params.emplace_back(begin, k);
        begin = k + 1;
      }
    }
    if (close == t) {
      continue;
    }
    /* A definition with a body, or a declaration. */
    size_t after = close + 1;
    while (after < tokens.size() &&
           (tokens[after].text == "const" || tokens[after].text == "override" ||
            tokens[after].text == "final" || tokens[after].text == "noexcept"))
    {
      after++;
    }
    /* Constructors can have an initializer list before the body. */
    const bool initializers = constructor && after < tokens.size() && tokens[after].text == ":";
    if (after >= tokens.size() ||
        (tokens[after].text != "{" && tokens[after].text != ";" && !initializers))
    {
      continue;
    }
    std::set<std::string_view> body_names;
    if (tokens[after].text != ";") {
      int body_depth = 0;
      bool body = false;
      for (size_t k = after; k < tokens.size(); k++) {
        if (tokens[k].text == "{" && body_depth == 0) {
          /* Braces of the initializer list are in parentheses or follow a name. */
          body = !initializers || tokens[k - 1].text == ")" || tokens[k - 1].text == "}";
        }
        body_depth += (tokens[k].text == "{" || tokens[k].text == "(") -
                      (tokens[k].text == "}" || tokens[k].text == ")");
        if (tokens[k].kind == LexToken::Ident) {
          body_names.insert(tokens[k].text);
        }
        if (body && body_depth == 0) {
          break;
        }
      }
    }
    std::vector<std::string> fields = {"LD",
                                       qualname,
                                       file,
                                       std::to_string(base + tokens[t - 1].offset),
                                       std::to_string(params.size()),
                                       std::to_string(base + tokens[close].offset)};
    if (params.size() == 1 && params[0].second - params[0].first == 1 &&
        tokens[params[0].first].text == "void")
    {
      fields[4] = "0";
      params.clear();
    }
    for (const auto &[a, b] : params) {
      /* The pointer of the parameter type, and whether its name is used. */
      size_t star = 0;
      size_t name_end = b;
      int pdepth = 0;
      for (size_t k = a; k < b; k++) {
        const std::string_view tok = tokens[k].text;
        pdepth += (tok == "<" || tok == "(") - (tok == ">" || tok == ")");
        if (tok == "=") {
          name_end = k;
          break;
        }
        if (pdepth == 0 && star == 0 && (tok == "*" || tok == "&")) {
          star = k;
        }
      }
      const LexToken &last = tokens[name_end - 1];
      const bool named = star != 0 && name_end - 1 > star && last.kind == LexToken::Ident;
      const bool used = named && body_names.count(last.text);
      fields.push_back(std::string(star ? tokens[star].text : "-") + "|" +
                       std::to_string(star ? base + tokens[star].offset : 0) + "|" +
                       std::to_string(base + tokens[a].offset) + "|" + (used ? "1" : "0"));
    }
    facts.push_back(join_fields(fields));
  }
  return facts;
}

std::string lexical_call_fact(const LexicalCall &call,
                              const std::string &file,
                              const std::map<unsigned, std::string> &vars)
{
  std::vector<std::string> fields = {
      "LC", call.name, file, std::to_string(call.offset), std::to_string(call.args.size())};
  for (const LexicalArg &arg : call.args) {
    auto var = vars.find(arg.begin);
    fields.push_back(arg.kind + "|" + std::to_string(arg.begin) + "|" + std::to_string(arg.end) +
                     "|" + std::to_string(arg.amp) + "|" +
                     (arg.kind == "ident" && var != vars.end() ? var->second : ""));
  }
  return join_fields(fields);
}

std::vector<std::string> extract_unparsed_file(const std::string &path)
{
  auto buffer = llvm::MemoryBuffer::getFile(path);
  if (!buffer) {
    return {};
  }
  const std::string_view text = (*buffer)->getBuffer();
  std::set<std::string> facts;
  std::vector<size_t> offsets;
  const std::vector<std::string> names = lex_identifiers(text, true, &offsets);
  std::map<std::string, std::vector<unsigned>> positions;
  for (size_t i = 0; i < names.size(); i++) {
    positions[names[i]].push_back(unsigned(offsets[i]));
  }
  facts.insert(region_fact(path, std::set<std::string>(names.begin(), names.end()), path, &positions));
  for (const LexicalCall &call : lex_calls(text, 0)) {
    facts.insert(lexical_call_fact(call, path, {}));
  }
  for (std::string &fact : lexical_definition_facts(text, 0, path)) {
    facts.insert(std::move(fact));
  }
  for (const std::string &name : lex_defines(text)) {
    facts.insert("SKD\t" + name);
  }
  return std::vector<std::string>(facts.begin(), facts.end());
}

/* -------------------------------------------------------------------- */
/** Preprocessor: inactive regions. */

struct SkippedRange {
  FileID fid;
  unsigned begin;
  unsigned end;
  /** Identifiers, prefixed with "." when accessed as a member, and their file offsets. */
  std::map<std::string, std::vector<unsigned>> identifiers;
  /** Offsets of identifiers used as a type, like "Class *", which can't be calls. */
  std::set<unsigned> type_uses;
  std::string loc;
  std::vector<std::string> defines;
  std::vector<unsigned> define_offsets;
  /** Lines between the directives, empty when there are none. */
  unsigned content_begin = 0;
  unsigned content_end = 0;
  /**
   * File of the range, for the solver to check if identifiers are active in an
   * inclusion in another translation unit. Empty when the range has no content.
   */
  std::string file;
  /**
   * Active in another inclusion of the same header, like Cycles BVH traversal
   * included once per feature set. Its code is analyzed there, for slots
   * shared through the declaration location.
   */
  bool covered = false;
};

class SkippedRangeCollector : public PPCallbacks {
 public:
  SkippedRangeCollector(SourceManager &sm, std::vector<SkippedRange> &ranges)
      : sm_(sm), ranges_(ranges)
  {
  }

  void SourceRangeSkipped(SourceRange range, SourceLocation /*endif_loc*/) override
  {
    const SourceLocation begin = sm_.getExpansionLoc(range.getBegin());
    const SourceLocation end = sm_.getExpansionLoc(range.getEnd());
    if (sm_.isInSystemHeader(begin)) {
      return;
    }
    const auto [fid, begin_offset] = sm_.getDecomposedLoc(begin);
    const auto [end_fid, end_offset] = sm_.getDecomposedLoc(end);
    if (fid != end_fid || end_offset < begin_offset) {
      return;
    }
    const std::string_view text = sm_.getBufferData(fid).substr(begin_offset,
                                                                end_offset - begin_offset);
    SkippedRange skipped;
    skipped.fid = fid;
    skipped.begin = begin_offset;
    skipped.end = end_offset;
    std::vector<size_t> offsets;
    const std::vector<std::string> names = lex_identifiers(text, true, &offsets);
    for (size_t i = 0; i < names.size(); i++) {
      /* Type uses are only marked in region facts, variables are found by name. */
      const bool type_use = names[i][0] == '~';
      const unsigned offset = begin_offset + unsigned(offsets[i]);
      skipped.identifiers[type_use ? names[i].substr(1) : names[i]].push_back(offset);
      if (type_use) {
        skipped.type_uses.insert(offset);
      }
    }
    /* Content without the directive lines, which are shared by the ranges of
     * "#if" and "#else" branches. */
    const size_t first_newline = text.find('\n');
    const size_t last_newline = text.rfind('\n');
    if (first_newline != std::string_view::npos && first_newline < last_newline) {
      skipped.content_begin = begin_offset + unsigned(first_newline) + 1;
      skipped.content_end = begin_offset + unsigned(last_newline);
    }
    std::vector<size_t> define_offsets;
    skipped.defines = lex_defines(text, &define_offsets);
    for (const size_t offset : define_offsets) {
      skipped.define_offsets.push_back(begin_offset + unsigned(offset));
    }
    skipped.loc = begin.printToString(sm_);
    ranges_.push_back(std::move(skipped));
  }

  void FileChanged(SourceLocation loc,
                   FileChangeReason reason,
                   SrcMgr::CharacteristicKind /*file_type*/,
                   FileID /*prev_fid*/) override
  {
    if (reason != EnterFile) {
      return;
    }
    const FileID fid = sm_.getFileID(loc);
    if (OptionalFileEntryRef entry = sm_.getFileEntryRefForID(fid)) {
      inclusions_[&entry->getFileEntry()].push_back(fid);
    }
  }

  /**
   * Mark ranges active in another inclusion of the same file, and add facts
   * for the solver to do the same across translation units.
   */
  void mark_covered(const std::string &tu, std::set<std::string> &facts)
  {
    auto inclusion_id = [&](const FileID fid) {
      return tu + "#" + std::to_string(fid.getHashValue());
    };
    auto path_of = [&](const FileID fid) {
      OptionalFileEntryRef entry = sm_.getFileEntryRefForID(fid);
      if (!entry) {
        return std::string();
      }
      llvm::SmallString<256> abs(entry->getName());
      sm_.getFileManager().makeAbsolutePath(abs);
      return normalize_path(std::string(abs));
    };
    for (const auto &[entry, fids] : inclusions_) {
      for (const FileID fid : fids) {
        if (!sm_.isInSystemHeader(sm_.getLocForStartOfFile(fid))) {
          facts.insert("INC\t" + path_of(fid) + "|" + inclusion_id(fid));
        }
      }
    }
    for (SkippedRange &range : ranges_) {
      if (range.content_begin == range.content_end) {
        continue;
      }
      range.file = path_of(range.fid);
      facts.insert("SKC\t" + range.file + "|" + inclusion_id(range.fid) + "|" +
                   std::to_string(range.content_begin) + "|" + std::to_string(range.content_end));
    }

    std::map<FileID, std::vector<const SkippedRange *>> by_fid;
    for (const SkippedRange &range : ranges_) {
      by_fid[range.fid].push_back(&range);
    }
    for (SkippedRange &range : ranges_) {
      OptionalFileEntryRef entry = sm_.getFileEntryRefForID(range.fid);
      if (!entry || range.content_begin == range.content_end) {
        continue;
      }
      for (const FileID other : inclusions_[&entry->getFileEntry()]) {
        if (other == range.fid) {
          continue;
        }
        bool overlap = false;
        for (const SkippedRange *o : by_fid[other]) {
          overlap |= o->content_begin < range.content_end &&
                     range.content_begin < o->content_end;
        }
        if (!overlap) {
          range.covered = true;
          break;
        }
      }
    }
  }


 private:
  SourceManager &sm_;
  std::vector<SkippedRange> &ranges_;
  std::map<const FileEntry *, std::vector<FileID>> inclusions_;
};

/* -------------------------------------------------------------------- */
/** Type helpers. */

/** Skip qualifiers, parens and attributes to find the pointer or reference TypeLoc. */
static TypeLoc skip_type_sugar(TypeLoc tl)
{
  while (!tl.isNull()) {
    if (auto qtl = tl.getAs<QualifiedTypeLoc>()) {
      tl = qtl.getUnqualifiedLoc();
    }
    else if (auto ptl = tl.getAs<ParenTypeLoc>()) {
      tl = ptl.getInnerLoc();
    }
    else if (auto atl = tl.getAs<AttributedTypeLoc>()) {
      tl = atl.getModifiedLoc();
    }
    else if (auto mtl = tl.getAs<MacroQualifiedTypeLoc>()) {
      tl = mtl.getInnerLoc();
    }
    else {
      break;
    }
  }
  return tl;
}

/** Pointer or lvalue reference whose pointee can be made const. */
static bool is_const_candidate_type(const QualType type)
{
  if (!type->isPointerType() && !type->isLValueReferenceType()) {
    return false;
  }
  const QualType pointee = type->getPointeeType();
  if (pointee.isConstQualified()) {
    return false;
  }
  return !pointee->isFunctionType() && !pointee->isPointerType() &&
         !pointee->isReferenceType() && !pointee->isMemberPointerType() &&
         !pointee->isArrayType() && !pointee->isObjCObjectPointerType();
}

/** Pointer that can be converted to a reference. */
static bool is_ref_candidate_type(const QualType type)
{
  if (!type->isPointerType()) {
    return false;
  }
  const QualType pointee = type->getPointeeType();
  return !pointee->isVoidType() && !pointee->isFunctionType() && !pointee->isPointerType() &&
         !pointee->isReferenceType() && !pointee->isArrayType() &&
         !pointee->isAnyCharacterType() && !pointee->isMemberPointerType();
}

/**
 * Cast between pointers that can be spelled as a cast between references, like
 * "(const Bsdf *)sc" to "(const Bsdf &)sc".
 */
static const ExplicitCastExpr *reference_cast(const Expr *e)
{
  const auto *ece = dyn_cast<ExplicitCastExpr>(e->IgnoreParens());
  if (ece == nullptr || !(isa<CStyleCastExpr>(ece) || isa<CXXStaticCastExpr>(ece) ||
                          isa<CXXReinterpretCastExpr>(ece)))
  {
    return nullptr;
  }
  if (!is_ref_candidate_type(ece->getTypeAsWritten()) ||
      !ece->getSubExprAsWritten()->getType()->isPointerType())
  {
    return nullptr;
  }
  const TypeSourceInfo *tsi = ece->getTypeInfoAsWritten();
  if (tsi == nullptr || skip_type_sugar(tsi->getTypeLoc()).getAs<PointerTypeLoc>().isNull()) {
    return nullptr;
  }
  return ece;
}

static bool is_lambda_function(const FunctionDecl *fd)
{
  if (const auto *md = dyn_cast<CXXMethodDecl>(fd)) {
    return md->getParent()->isLambda();
  }
  return false;
}

/**
 * Callee of a call. Also resolves dependent calls in templates when name
 * lookup finds a single function or function template, like "f<T>(a, b)".
 * Instantiations are checked to call the same function.
 */
static const FunctionDecl *callee_of(const CallExpr *ce)
{
  if (const FunctionDecl *fd = ce->getDirectCallee()) {
    return fd;
  }
  /* A single declaration is the only candidate. Dependent arguments could
   * still find others through ADL, scan_instantiations() checks for that. */
  const auto *ule = dyn_cast<UnresolvedLookupExpr>(ce->getCallee()->IgnoreParenImpCasts());
  if (ule == nullptr || ule->getNumDecls() != 1) {
    return nullptr;
  }
  const NamedDecl *decl = (*ule->decls_begin())->getUnderlyingDecl();
  if (const auto *ftd = dyn_cast<FunctionTemplateDecl>(decl)) {
    return ftd->getTemplatedDecl();
  }
  return dyn_cast<FunctionDecl>(decl);
}

/** Constructor called, the base class constructor for inherited constructors. */
static const CXXConstructorDecl *called_constructor(const CXXConstructExpr *ce)
{
  const CXXConstructorDecl *ctor = ce->getConstructor();
  if (ctor && ctor->isInheritingConstructor()) {
    return ctor->getInheritedConstructor().getConstructor();
  }
  return ctor;
}

/** The function whose source declares the slots: the template pattern for instantiations. */
static const FunctionDecl *slot_function(const FunctionDecl *fd)
{
  if (const FunctionDecl *pattern = fd->getTemplateInstantiationPattern()) {
    fd = pattern;
  }
  return fd->getCanonicalDecl();
}

/** Name of the pointee type, for filtering by type. */
static std::string pointee_name(const QualType type)
{
  const QualType pointee = type->getPointeeType().getUnqualifiedType();
  if (const auto *tag = pointee->getAsTagDecl()) {
    return tag->getNameAsString();
  }
  return pointee.getAsString();
}

/** Normalized parameter type for detecting overloads that could collide. */
static std::string overload_type_key(QualType type)
{
  type = type.getCanonicalType();
  if (type->isReferenceType() || type->isPointerType()) {
    type = type->getPointeeType();
  }
  return type.getUnqualifiedType().getAsString();
}

/* -------------------------------------------------------------------- */
/** Extractor. */

namespace {

bool in_instantiation(const Decl *d);
bool has_template_subst(QualType type);
bool derives_from(const Expr *e, const ValueDecl *decl);
const VarDecl *origin_var(const Expr *e);
bool dereferenced_in_call(const Expr *arg,
                          const Expr *callee_expr,
                          const Expr *const *args,
                          unsigned num_args,
                          bool stable);

enum class Level { Ptr, Obj };

struct VarInfo {
  bool tracked = false;
  std::string key;
  std::string name;
  bool is_param = false;
  bool is_pointer = false;
  bool const_candidate = false;
  bool ref_candidate = false;
};

class Extractor : public RecursiveASTVisitor<Extractor> {
 public:
  Extractor(ASTContext &ctx,
            Preprocessor &pp,
            const std::vector<SkippedRange> &skipped,
            std::set<std::string> &facts)
      : ctx_(ctx), sm_(ctx.getSourceManager()), pp_(pp), skipped_(skipped), facts_(facts)
  {
  }

  bool shouldVisitTemplateInstantiations() const
  {
    return false;
  }
  bool shouldVisitImplicitCode() const
  {
    return false;
  }

  /** Block references for functions called from code only seen in template instantiations. */
  void scan_instantiations(TranslationUnitDecl *tu);

  bool VisitFunctionDecl(FunctionDecl *fd);
  bool VisitVarDecl(VarDecl *vd);
  bool VisitDeclRefExpr(DeclRefExpr *dre);
  bool VisitCallExpr(CallExpr *ce);
  bool VisitCXXConstructExpr(CXXConstructExpr *ce);
  bool VisitReturnStmt(ReturnStmt *rs);
  bool VisitBinaryOperator(BinaryOperator *bo);
  bool VisitCXXRecordDecl(CXXRecordDecl *rd);
  bool VisitInitListExpr(InitListExpr *ile);
  bool VisitMemberExpr(MemberExpr *me);
  bool VisitLambdaExpr(LambdaExpr *le);
  bool converted_to_function_pointer(const Expr *e, const Expr *&r_top);
  bool VisitCXXThisExpr(CXXThisExpr *te);
  bool TraverseDecl(Decl *d);
  bool VisitUnresolvedLookupExpr(UnresolvedLookupExpr *e);
  bool VisitUnresolvedMemberExpr(UnresolvedMemberExpr *e);
  bool VisitCXXDependentScopeMemberExpr(CXXDependentScopeMemberExpr *e);
  bool VisitParenListExpr(ParenListExpr *ple);
  bool VisitPointerTypeLoc(PointerTypeLoc ptl);
  bool VisitFunctionProtoTypeLoc(FunctionProtoTypeLoc ftl);
  bool VisitTypedefTypeLoc(TypedefTypeLoc tl);
  bool VisitTemplateSpecializationTypeLoc(TemplateSpecializationTypeLoc tl);
  bool VisitTypedefNameDecl(TypedefNameDecl *td);
  bool VisitFieldDecl(FieldDecl *fd);
  void finish_macro_edits(TranslationUnitDecl *tu);

 private:
  /* Output. */
  void fact(std::vector<std::string> fields)
  {
    facts_.insert(join_fields(fields));
  }
  void fact_line(std::string line)
  {
    facts_.insert(std::move(line));
  }
  void edit(SourceLocation loc, unsigned length, const std::string &text, std::vector<std::string> lits);
  void insert_before(const Expr *e, const std::string &text, std::vector<std::string> lits);
  void block_const(const std::string &key, const std::string &reason, SourceLocation loc)
  {
    fact({"CB", key, reason, loc_str(loc)});
  }
  void block_ref(const std::string &key, const std::string &reason, SourceLocation loc)
  {
    fact({"RB", key, reason, loc_str(loc)});
  }

  /* Locations and keys. */
  std::string file_path(FileID fid);
  std::string loc_str(SourceLocation loc);
  SourceLocation resolve_file_loc(SourceLocation loc, bool at_end, int *r_expansions = nullptr);
  int macro_arg_uses(SourceLocation loc);
  const MacroInfo *macro_defined_at(SourceLocation loc);
  void emit_edit(SourceLocation loc, int expansions, std::vector<std::string> fields);
  bool resolve_edit_loc(SourceLocation loc, bool at_end, std::string &r_file, unsigned &r_offset);
  std::string function_key(const FunctionDecl *fd);
  std::string param_key(const FunctionDecl *fd, unsigned index)
  {
    return function_key(fd) + "#" + std::to_string(index);
  }
  std::string return_key(const FunctionDecl *fd)
  {
    return function_key(fd) + "#ret";
  }
  std::string local_key(const VarDecl *vd);
  std::string field_slot(const FieldDecl *field);
  void constructor_fields(const CXXConstructorDecl *ctor);
  std::set<const FieldDecl *> declared_fields_;

  /* Slots. */
  bool is_slot_function(const FunctionDecl *fd);
  std::string param_slot(const FunctionDecl *callee, unsigned index, bool want_ref);
  std::string return_slot(const FunctionDecl *callee);
  std::string fn_type_key(QualType type);
  std::string fn_type_param_slot(QualType type, unsigned index, bool want_ref);
  std::string fn_type_call_slot(const CallExpr *ce, unsigned arg, bool want_ref);
  void fn_type_declaration(FunctionProtoTypeLoc ftl);
  void fn_type_name(QualType type, const NamedDecl *decl);
  void function_address(const DeclRefExpr *dre, const FunctionDecl *fd);
  void fn_type_template_args(const FunctionDecl *callee, unsigned num_args, const Expr *const *args);
  const VarInfo &var_info(const VarDecl *vd);
  void declare_function(const FunctionDecl *fd);
  void declare_redecl(const FunctionDecl *fd);
  void declare_pointee_const_edit(TypeLoc tl, const std::string &key, SourceLocation fallback);
  void pointer_to_array_edits(TypeLoc tl,
                              QualType type,
                              const ParmVarDecl *pvd,
                              const std::string &key);
  void pointer_to_reference_edit(TypeLoc tl,
                                 QualType type,
                                 SourceLocation fallback,
                                 std::vector<std::string> lits);
  bool is_ref_candidate_local(const VarDecl *vd);
  void declare_location(const std::string &key, SourceLocation loc);
  void analyze_body(const FunctionDecl *fd);
  void lexical_calls(const FunctionDecl *fd);
  std::set<const SkippedRange *> lexed_ranges_;
  /** Offsets of parameters passed directly to lexical calls, by slot. */
  std::map<std::string, std::set<unsigned>> lexical_args_;

 public:
  void remaining_lexical_calls();

 private:
  bool inactive_member_edits(FileID fid,
                             const SkippedRange &range,
                             const std::string &name,
                             const std::string &key);
  void check_skipped_use(const VarDecl *vd,
                         const std::string &key,
                         const std::string &name,
                         const Stmt *body,
                         bool ref_too);

  /* Use analysis. */
  void const_use(const DeclRefExpr *dre, const VarInfo &vi);
  void ref_use(const DeclRefExpr *dre, const VarInfo &vi);
  void macro_uses(const DeclRefExpr *dre, const VarInfo &vi);
  void call_return_use(const CallExpr *ce, const std::string &ret_key);
  void null_check(const DeclRefExpr *dre, const VarInfo &vi, const Expr *check);
  bool is_delegated_to_sink(const Expr *e);
  bool dependent_cast_arg(const DeclRefExpr *dre, const std::string &key);
  void array_source(const Expr *arg, const std::string &slot);
  void sink(const Expr *arg,
            const std::string &slot,
            const Expr *callee_expr = nullptr,
            const Expr *const *args = nullptr,
            unsigned num_args = 0);
  void call_site(const CallExpr *ce, const FunctionDecl *callee);
  void call_args(const FunctionDecl *callee,
                 unsigned arg_offset,
                 unsigned num_args,
                 const Expr *const *args,
                 const Expr *callee_expr);

  struct Source {
    std::string kind; /* nonnull, null, unknown, slot */
    std::string slot;
  };
  void classify_source(const Expr *e, std::vector<Source> &r_sources);
  Source classify_lvalue(const Expr *e);
  void flow(const std::string &slot, const Expr *value, SourceLocation loc);

  /* Parent navigation. */
  DynTypedNode parent(const DynTypedNode &node)
  {
    const auto parents = ctx_.getParents(node);
    return parents.empty() ? DynTypedNode() : parents[0];
  }
  const Stmt *parent_stmt(const Stmt *s)
  {
    return parent(DynTypedNode::create(*s)).get<Stmt>();
  }
  const FunctionDecl *enclosing_function(const Stmt *s);
  bool in_callee_position(const Expr *e);
  SourceLocation arrow_loc(const MemberExpr *me);

  /* Const helpers. */
  struct ConstResult {
    enum { Ok, Block, Dep } kind = Ok;
    std::string text; /* reason or dep key */
    SourceLocation loc;
  };
  ConstResult const_walk(const Expr *start, Level level, unsigned parent_index);
  std::vector<ConstResult> extra_const_results_;
  ConstResult const_param_use(const FunctionDecl *callee,
                              unsigned param,
                              Level level,
                              SourceLocation loc);
  ConstResult const_method(const CXXMethodDecl *md,
                           const Expr *call,
                           const Expr *&r_next,
                           Level &r_level);
  ConstResult const_range_for(const CXXForRangeStmt *frs, Level level);
  const CXXMethodDecl *const_overload(const CXXMethodDecl *md, bool similar = false);
  using TemplateParamSet = std::set<std::tuple<const Decl *, unsigned, int>>;
  TemplateParamSet deduced_params(const FunctionDecl *callee, int index);
  /* Arguments of the call being analyzed and the variable the walk started from. */
  const Expr *const *current_call_args_ = nullptr;
  unsigned current_call_num_args_ = 0;
  const ValueDecl *walk_origin_ = nullptr;
  /* Set by const_param_use() when the call result must be followed too. */
  bool continue_with_call_ = false;
  std::string hypothetical_slot(const FunctionDecl *fd, const VarDecl *vd);
  std::unordered_map<const VarDecl *, std::string> hypothetical_keys_;
  std::vector<std::tuple<const FunctionDecl *, const VarDecl *, std::string>> hypothetical_queue_;

 public:
  void process_hypothetical();

 private:
  const CXXMethodDecl *current_method();
  std::string pattern_key(const FunctionDecl *fd);
  std::string dependent_pattern(const Expr *e);
  void block_implicit_this(bool implicit, SourceLocation loc);
  std::vector<const FunctionDecl *> function_stack_;
  std::string this_slot(const CXXMethodDecl *md);
  void const_use_expr(const Expr *e, Level level, const std::string &key);
  ConstResult const_paren_list_init(const ParenListExpr *ple, const Stmt *arg, Level level);

  ASTContext &ctx_;
  SourceManager &sm_;
  Preprocessor &pp_;
  const std::vector<SkippedRange> &skipped_;
  std::set<std::string> &facts_;

  std::unordered_map<unsigned, std::string> file_paths_;
  /** Macro definitions by file and offset of their body, see macro_defined_at(). */
  std::map<std::pair<unsigned, unsigned>, std::pair<unsigned, const MacroInfo *>> macro_definitions_;
  bool macro_definitions_built_ = false;
  /** Function type locations that are not types of function pointers, see VisitFunctionProtoTypeLoc(). */
  std::set<const void *> fn_type_locs_handled_;
  /** Per macro argument expansion FileID, see macro_arg_uses(). */
  std::unordered_map<unsigned, int> macro_arg_uses_;
  /** Edits in macro arguments expanded more than once, by file location and expansion. */
  struct MacroArgEdits {
    std::map<unsigned, std::set<std::vector<std::string>>> by_expansion;
  };
  std::map<std::pair<std::string, unsigned>, MacroArgEdits> macro_arg_edits_;
  std::unordered_map<const FunctionDecl *, std::string> function_keys_;
  std::unordered_map<const VarDecl *, VarInfo> var_infos_;
  std::set<const FunctionDecl *> declared_functions_;
  /** Calls seen in non-instantiated code, as callee and location. */
  std::map<unsigned, const FunctionDecl *> pattern_calls_;

  /** Parameter of a target function an argument is forwarded to, like std::make_unique. */
  struct Forward {
    const FunctionDecl *target = nullptr;
    unsigned index = 0;
    /** Calls in instantiated code that pass the argument on. */
    std::vector<const Expr *> chain;
  };
  bool resolve_forward(const FunctionDecl *callee, unsigned index, Forward &r_forward, int depth = 0);
  std::map<std::pair<const FunctionDecl *, unsigned>, std::optional<Forward>> forwards_;

  /** Null checks in a function, for values used where they can't be null. */
  struct NullGuards {
    std::unique_ptr<CFG> cfg;
    CFGDomTree dom;
    std::unordered_map<const Stmt *, const CFGBlock *> blocks;
    /** Variable and block entered only when it is non-null. */
    std::vector<std::pair<const VarDecl *, const CFGBlock *>> guards;
    std::set<const VarDecl *> modified;
  };
  const NullGuards *null_guards(const FunctionDecl *fd);
  bool guarded_nonnull(const DeclRefExpr *dre);
  bool unmodified_variable(const Expr *e);
  std::map<const FunctionDecl *, std::unique_ptr<NullGuards>> null_guards_;
  /** Forwarding function specializations called from non-instantiated code, by location. */
  std::map<unsigned, const FunctionDecl *> pattern_forward_calls_;
  /** Calls in forwarding functions handled as calls from the original call site. */
  std::set<const Expr *> forward_chain_;

  /**
   * Calls in templates that only resolve in instantiations, by location. Their
   * arguments are edited when all instantiations call reference candidates,
   * which are then decided together.
   */
  std::map<unsigned, const CallExpr *> dependent_calls_;
  /** Callee parameter slots of instantiations, by call and argument. Empty when not a candidate. */
  std::map<std::pair<const CallExpr *, unsigned>, std::set<std::string>> dependent_call_slots_;
  std::set<const CallExpr *> dependent_calls_blocked_;
  /** Pointer variables passed to dependent calls, edited after the instantiation scan. */
  std::vector<std::tuple<const CallExpr *, unsigned, const DeclRefExpr *, std::string>>
      dependent_call_vars_;
  std::string dependent_call_key(const CallExpr *ce, unsigned index);
  void finish_dependent_calls();
  /** Literals added to all edits, while emitting edits for dependent calls. */
  std::vector<std::string> extra_edit_lits_;
};

/* -------------------------------------------------------------------- */
/** Locations and keys. */

std::string Extractor::file_path(FileID fid)
{
  auto it = file_paths_.find(fid.getHashValue());
  if (it != file_paths_.end()) {
    return it->second;
  }
  std::string path;
  if (OptionalFileEntryRef fe = sm_.getFileEntryRefForID(fid)) {
    /* Relative to the compile directory, not the process. */
    llvm::SmallString<256> abs(fe->getName());
    sm_.getFileManager().makeAbsolutePath(abs);
    path = normalize_path(std::string(abs));
  }
  file_paths_[fid.getHashValue()] = path;
  return path;
}

std::string Extractor::loc_str(SourceLocation loc)
{
  if (loc.isInvalid()) {
    return "?";
  }
  const SourceLocation expansion = sm_.getExpansionLoc(loc);
  const FileID fid = sm_.getFileID(expansion);
  const std::string path = file_path(fid);
  if (path.empty()) {
    return "?";
  }
  return path + ":" + std::to_string(sm_.getExpansionLineNumber(expansion)) + ":" +
         std::to_string(sm_.getExpansionColumnNumber(expansion));
}

/**
 * Find the file location to edit for a token. Tokens written in macro
 * arguments can be edited, tokens from macro bodies can not. A location at
 * the start (or end) of a macro expansion maps to the macro invocation.
 *
 * Editing an argument expanded more than once changes all its uses. Without
 * #r_expansions that is not possible, with it the number of expansions is
 * returned, and all of them must make the same edit.
 */
SourceLocation Extractor::resolve_file_loc(SourceLocation loc, bool at_end, int *r_expansions)
{
  if (loc.isInvalid()) {
    return {};
  }
  if (r_expansions) {
    *r_expansions = 1;
  }
  while (loc.isMacroID()) {
    if (sm_.isMacroArgExpansion(loc)) {
      const int uses = macro_arg_uses(loc);
      if (uses == 0 || (uses > 1 && r_expansions == nullptr)) {
        return {};
      }
      if (r_expansions) {
        *r_expansions *= uses;
      }
      loc = sm_.getImmediateSpellingLoc(loc);
      continue;
    }
    SourceLocation expansion_loc;
    if (!at_end && sm_.isAtStartOfImmediateMacroExpansion(loc, &expansion_loc)) {
      loc = expansion_loc;
      continue;
    }
    if (at_end && sm_.isAtEndOfImmediateMacroExpansion(loc, &expansion_loc)) {
      loc = expansion_loc;
      continue;
    }
    return {};
  }
  if (sm_.isInSystemHeader(loc)) {
    return {};
  }
  return loc;
}

/**
 * Number of times the macro argument containing the token is expanded, zero
 * when it is used with "#" or "##" or the macro is unknown. Editing the
 * argument text changes all its uses, like "&base" in
 * "#define BASE_SELECTED(v3d, base) (visible(v3d, base) && (base)->flag)".
 */
int Extractor::macro_arg_uses(const SourceLocation loc)
{
  const auto [it, inserted] = macro_arg_uses_.try_emplace(sm_.getFileID(loc).getHashValue(), 0);
  if (!inserted) {
    return it->second;
  }

  /* Parameter name, as spelled in the macro definition. */
  const SrcMgr::ExpansionInfo &expansion = sm_.getSLocEntry(sm_.getFileID(loc)).getExpansion();
  const SourceLocation param_loc = sm_.getSpellingLoc(expansion.getExpansionLocStart());
  llvm::SmallString<32> buffer;
  const StringRef param = Lexer::getSpelling(param_loc, buffer, sm_, ctx_.getLangOpts());

  /* The macro whose definition contains the parameter. The name at the
   * expansion is not reliable, like "ELEM_4" pasted in another macro. */
  const MacroInfo *mi = macro_defined_at(param_loc);
  if (mi == nullptr) {
    return 0;
  }

  int uses = 0;
  const ArrayRef<Token> tokens = mi->tokens();
  for (size_t i = 0; i < tokens.size(); i++) {
    const IdentifierInfo *token_ii = tokens[i].getIdentifierInfo();
    if (token_ii == nullptr || token_ii->getName() != param) {
      continue;
    }
    const bool pasted = (i > 0 && tokens[i - 1].is(tok::hashhash)) ||
                        (i + 1 < tokens.size() && tokens[i + 1].is(tok::hashhash));
    if (pasted) {
      return 0;
    }
    /* Stringized, like the message of an assert: not code. */
    if (i > 0 && tokens[i - 1].is(tok::hash)) {
      continue;
    }
    uses++;
  }
  it->second = uses;
  return uses;
}

/** Macro whose definition contains the spelling location, if any. */
const MacroInfo *Extractor::macro_defined_at(const SourceLocation loc)
{
  if (!macro_definitions_built_) {
    macro_definitions_built_ = true;
    for (const auto &[ii, state] : pp_.macros(true)) {
      for (const MacroDirective *md = pp_.getLocalMacroDirectiveHistory(ii); md;
           md = md->getPrevious())
      {
        const MacroInfo *mi = md->getMacroInfo();
        if (mi == nullptr || mi->getDefinitionLoc().isMacroID()) {
          continue;
        }
        const auto [fid, begin] = sm_.getDecomposedLoc(mi->getDefinitionLoc());
        const unsigned end = sm_.getFileOffset(mi->getDefinitionEndLoc());
        macro_definitions_[{fid.getHashValue(), begin}] = {end, mi};
      }
    }
  }
  if (!loc.isFileID()) {
    return nullptr;
  }
  const auto [fid, offset] = sm_.getDecomposedLoc(loc);
  auto it = macro_definitions_.upper_bound({fid.getHashValue(), offset});
  if (it == macro_definitions_.begin()) {
    return nullptr;
  }
  --it;
  if (it->first.first != fid.getHashValue() || offset > it->second.first) {
    return nullptr;
  }
  return it->second.second;
}

/**
 * Edit fact, or for a location in a macro argument expanded more than once,
 * an edit that is checked by finish_macro_edits().
 */
void Extractor::emit_edit(const SourceLocation loc, const int expansions, std::vector<std::string> fields)
{
  if (expansions <= 1 || fields[1].empty()) {
    fact(std::move(fields));
    return;
  }
  MacroArgEdits &edits = macro_arg_edits_[{fields[1], unsigned(std::stoul(fields[2]))}];
  edits.by_expansion[sm_.getFileID(loc).getHashValue()].insert(std::move(fields));
}

/**
 * Edits in macro arguments expanded more than once are possible when every
 * expansion in the code makes the same edits, like "p->data" to "p.data" in
 * "#define MEM_SAFE_FREE(v) if (v) { MEM_freeN(v); v = nullptr; }". Expansions
 * consumed by other macros, like counting arguments in ELEM(), don't count.
 */
void Extractor::finish_macro_edits(TranslationUnitDecl *tu)
{
  if (macro_arg_edits_.empty()) {
    return;
  }

  /* Expansions of the edited locations that are part of the code: expressions
   * and their operators, and types. */
  struct Observer : public RecursiveASTVisitor<Observer> {
    Extractor &ex;
    std::map<std::pair<std::string, unsigned>, std::set<unsigned>> observed;
    explicit Observer(Extractor &ex) : ex(ex) {}

    void add(const SourceLocation loc, const bool at_end)
    {
      if (loc.isInvalid() || !loc.isMacroID()) {
        return;
      }
      int expansions = 1;
      SourceLocation file_loc = ex.resolve_file_loc(loc, at_end, &expansions);
      if (file_loc.isInvalid() || expansions <= 1) {
        return;
      }
      if (at_end) {
        file_loc = Lexer::getLocForEndOfToken(file_loc, 0, ex.sm_, ex.ctx_.getLangOpts());
      }
      const auto [fid, offset] = ex.sm_.getDecomposedLoc(file_loc);
      std::pair<std::string, unsigned> key{ex.file_path(fid), offset};
      if (ex.macro_arg_edits_.count(key)) {
        observed[key].insert(ex.sm_.getFileID(loc).getHashValue());
      }
    }
    bool VisitStmt(Stmt *st)
    {
      if (const auto *e = dyn_cast<Expr>(st)) {
        add(e->getBeginLoc(), false);
        add(e->getEndLoc(), true);
      }
      if (const auto *me = dyn_cast<MemberExpr>(st)) {
        add(me->getOperatorLoc(), false);
      }
      if (const auto *uo = dyn_cast<UnaryOperator>(st)) {
        add(uo->getOperatorLoc(), false);
      }
      return true;
    }
    bool VisitTypeLoc(TypeLoc tl)
    {
      add(tl.getBeginLoc(), false);
      return true;
    }
  } observer(*this);
  observer.TraverseDecl(tu);

  for (const auto &[location, edits] : macro_arg_edits_) {
    std::set<unsigned> expansions = observer.observed[location];
    for (const auto &[expansion, expansion_edits] : edits.by_expansion) {
      expansions.insert(expansion);
    }
    const auto &first = edits.by_expansion.begin()->second;
    bool same = true;
    for (const unsigned expansion : expansions) {
      auto it = edits.by_expansion.find(expansion);
      same &= it != edits.by_expansion.end() && it->second == first;
    }
    for (const auto &[expansion, expansion_edits] : edits.by_expansion) {
      for (std::vector<std::string> fields : expansion_edits) {
        if (!same) {
          fields[1].clear();
          fields[2] = "0";
        }
        fact(std::move(fields));
      }
    }
  }
  macro_arg_edits_.clear();
}

bool Extractor::resolve_edit_loc(SourceLocation loc,
                                 bool at_end,
                                 std::string &r_file,
                                 unsigned &r_offset)
{
  loc = resolve_file_loc(loc, at_end);
  if (loc.isInvalid()) {
    return false;
  }
  const auto [fid, offset] = sm_.getDecomposedLoc(loc);
  r_file = file_path(fid);
  r_offset = offset;
  return !r_file.empty();
}

void Extractor::edit(SourceLocation loc,
                     unsigned length,
                     const std::string &text,
                     std::vector<std::string> lits)
{
  std::string file;
  unsigned offset = 0;
  int expansions = 1;
  const SourceLocation file_loc = resolve_file_loc(loc, false, &expansions);
  if (file_loc.isValid()) {
    const auto [fid, file_offset] = sm_.getDecomposedLoc(file_loc);
    file = file_path(fid);
    offset = file_offset;
  }
  /* Replaced text must be written there, not at the start of a macro
   * expansion, like "&" in "#define GETPROP(prop, i) &(array(prop)[i])". */
  if (length > 0 && loc.isMacroID() && file_loc != sm_.getSpellingLoc(loc)) {
    file.clear();
    offset = 0;
  }
  std::vector<std::string> fields = {
      "E", file, std::to_string(offset), std::to_string(length), text, loc_str(loc)};
  fields.insert(fields.end(), lits.begin(), lits.end());
  fields.insert(fields.end(), extra_edit_lits_.begin(), extra_edit_lits_.end());
  emit_edit(loc, expansions, std::move(fields));
}

/** Insert text before an expression, with parentheses around it when needed for "*". */
void Extractor::insert_before(const Expr *e, const std::string &text, std::vector<std::string> lits)
{
  /* Look through implicit conversions, including conversion operators. */
  const Expr *inner = e;
  while (true) {
    inner = inner->IgnoreImplicit();
    const auto *mce = dyn_cast<CXXMemberCallExpr>(inner);
    if (mce == nullptr || !isa_and_nonnull<CXXConversionDecl>(mce->getMethodDecl()) ||
        mce->getExprLoc() != mce->getImplicitObjectArgument()->getExprLoc())
    {
      break;
    }
    inner = mce->getImplicitObjectArgument();
  }
  const bool parens = text == "*" &&
                      (isa<BinaryOperator>(inner) || isa<AbstractConditionalOperator>(inner));
  if (!parens) {
    edit(e->getBeginLoc(), 0, text, lits);
    return;
  }
  edit(e->getBeginLoc(), 0, "*(", lits);

  /* Closing parenthesis after the last token. */
  std::string file;
  unsigned offset = 0;
  int expansions = 1;
  const SourceLocation end = resolve_file_loc(e->getEndLoc(), true, &expansions);
  if (end.isValid()) {
    const SourceLocation after = Lexer::getLocForEndOfToken(end, 0, sm_, ctx_.getLangOpts());
    const auto [fid, after_offset] = sm_.getDecomposedLoc(after);
    file = file_path(fid);
    offset = after_offset;
  }
  std::vector<std::string> fields = {
      "E", file, std::to_string(offset), "0", ")", loc_str(e->getEndLoc())};
  fields.insert(fields.end(), lits.begin(), lits.end());
  fields.insert(fields.end(), extra_edit_lits_.begin(), extra_edit_lits_.end());
  emit_edit(e->getEndLoc(), expansions, std::move(fields));
}

std::string Extractor::function_key(const FunctionDecl *fd)
{
  fd = slot_function(fd);
  auto it = function_keys_.find(fd);
  if (it != function_keys_.end()) {
    return it->second;
  }
  std::string key;
  if (fd->isExternallyVisible()) {
    llvm::SmallString<256> usr;
    if (!index::generateUSRForDecl(fd, usr)) {
      key = std::string(usr);
    }
  }
  if (key.empty()) {
    /* Internal linkage: identify by location, so a static function in a header
     * is the same function in all translation units. */
    const SourceLocation loc = sm_.getExpansionLoc(fd->getLocation());
    const auto [fid, offset] = sm_.getDecomposedLoc(loc);
    key = "S@" + file_path(fid) + ":" + std::to_string(offset) + "@" + fd->getNameAsString();
  }
  function_keys_[fd] = key;
  return key;
}

std::string Extractor::local_key(const VarDecl *vd)
{
  const SourceLocation loc = sm_.getExpansionLoc(vd->getLocation());
  const auto [fid, offset] = sm_.getDecomposedLoc(loc);
  return "L@" + file_path(fid) + ":" + std::to_string(offset) + ":" + vd->getNameAsString();
}

/* -------------------------------------------------------------------- */
/** Fields.
 *
 * Pointer fields are slots without edits, only to prove values read from them
 * non-null: from constructors, in-class initializers and assignments. */

std::string Extractor::field_slot(const FieldDecl *field)
{
  const RecordDecl *rd = field->getParent();
  if (!is_ref_candidate_type(field->getType()) || rd->isDependentContext() ||
      in_instantiation(field) || sm_.isInSystemHeader(field->getLocation()) || rd->isUnion() ||
      rd->getIdentifier() == nullptr)
  {
    return "";
  }
  llvm::SmallString<256> usr;
  if (index::generateUSRForDecl(field, usr)) {
    return "";
  }
  const std::string key = "D@" + std::string(usr);
  if (declared_fields_.insert(field).second) {
    const SourceLocation loc = sm_.getExpansionLoc(field->getLocation());
    fact({"S",
          key,
          "D",
          "",
          field->getNameAsString(),
          field->getQualifiedNameAsString(),
          field->getNameAsString(),
          file_path(sm_.getFileID(loc)),
          std::to_string(sm_.getExpansionLineNumber(loc)),
          "",
          pointee_name(field->getType()),
          rd->getNameAsString()});
    fact({"B", key});
    /* The same field in translation units with another namespace, like the CUDA kernel. */
    std::string file;
    unsigned offset = 0;
    if (resolve_edit_loc(field->getLocation(), false, file, offset)) {
      fact({"DL", key, file + ":" + std::to_string(offset) + "#field"});
    }
  }
  return key;
}

/** Values given to pointer fields by a constructor. */
void Extractor::constructor_fields(const CXXConstructorDecl *ctor)
{
  for (const FieldDecl *field : ctor->getParent()->fields()) {
    const std::string key = field_slot(field);
    if (key.empty()) {
      continue;
    }
    const CXXCtorInitializer *found = nullptr;
    for (const CXXCtorInitializer *init : ctor->inits()) {
      if (init->getAnyMember() == field) {
        found = init;
      }
    }
    if (found == nullptr || found->getInit() == nullptr) {
      if (!field->hasInClassInitializer()) {
        fact({"F", key, "unknown", loc_str(ctor->getLocation())});
      }
      continue;
    }
    const Expr *init = found->getInit();
    if (isa<CXXDefaultInitExpr>(init)) {
      continue; /* In-class initializer, recorded with the class. */
    }
    if (isa<ImplicitValueInitExpr>(init)) {
      fact({"F", key, "null", loc_str(ctor->getLocation())});
      continue;
    }
    flow(key, init, found->getSourceLocation());
  }
}

bool Extractor::VisitCXXRecordDecl(CXXRecordDecl *rd)
{
  if (!rd->isThisDeclarationADefinition() || rd->isDependentContext() || rd->isLambda()) {
    return true;
  }
  for (const FieldDecl *field : rd->fields()) {
    const std::string key = field_slot(field);
    if (key.empty()) {
      continue;
    }
    if (const Expr *init = field->getInClassInitializer()) {
      flow(key, init, field->getLocation());
    }
    else if (!rd->hasUserDeclaredConstructor()) {
      /* Default or aggregate initialization may leave it null. */
      fact({"F", key, "unknown", loc_str(field->getLocation())});
    }
  }
  return true;
}

bool Extractor::VisitInitListExpr(InitListExpr *ile)
{
  /* Aggregate initialization of a field. */
  const auto *rd = ile->getType()->getAsRecordDecl();
  if (rd == nullptr || !ile->isSemanticForm()) {
    return true;
  }
  unsigned i = 0;
  for (const FieldDecl *field : rd->fields()) {
    if (i >= ile->getNumInits()) {
      break;
    }
    const std::string key = field_slot(field);
    if (!key.empty()) {
      flow(key, ile->getInit(i), ile->getInit(i)->getExprLoc());
    }
    i++;
  }
  return true;
}

bool Extractor::VisitMemberExpr(MemberExpr *me)
{
  /* Escapes: the field could be modified through its address or a reference. */
  const auto *field = dyn_cast<FieldDecl>(me->getMemberDecl());
  if (field == nullptr) {
    return true;
  }
  const std::string key = field_slot(field);
  if (key.empty()) {
    return true;
  }
  const Stmt *cur = me;
  const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(cur)));
  bool escapes = false;
  if (const auto *uo = pnode.get<UnaryOperator>()) {
    escapes = uo->getOpcode() == UO_AddrOf;
  }
  else if (const auto *vd = pnode.get<VarDecl>()) {
    escapes = vd->getType()->isReferenceType() &&
              !vd->getType()->getPointeeType().isConstQualified();
  }
  else if (const auto *ce = pnode.get<CallExpr>()) {
    if (const FunctionDecl *callee = callee_of(ce)) {
      for (unsigned i = 0; i < ce->getNumArgs() && i < callee->getNumParams(); i++) {
        const QualType type = callee->getParamDecl(i)->getType();
        if (ce->getArg(i) == me && type->isReferenceType() &&
            !type->getPointeeType().isConstQualified())
        {
          escapes = true;
        }
      }
    }
    else {
      escapes = true;
    }
  }
  if (escapes) {
    fact({"F", key, "unknown", loc_str(me->getExprLoc())});
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** Slots. */

bool Extractor::is_slot_function(const FunctionDecl *fd)
{
  if (fd == nullptr || fd->isImplicit() || is_lambda_function(fd)) {
    return false;
  }
  const SourceLocation loc = slot_function(fd)->getLocation();
  if (loc.isInvalid() || sm_.isInSystemHeader(loc)) {
    return false;
  }
  return !fd->getBuiltinID();
}

std::string Extractor::param_slot(const FunctionDecl *callee, unsigned index, bool want_ref)
{
  /* Lambda parameters are locals, only const applies. */
  if (callee && !want_ref && is_lambda_function(callee) && index < callee->getNumParams()) {
    const VarInfo &vi = var_info(callee->getParamDecl(index));
    return (vi.tracked && vi.const_candidate) ? vi.key : "";
  }
  if (!is_slot_function(callee)) {
    Forward forward;
    if (want_ref && callee && resolve_forward(callee, index, forward)) {
      return param_slot(forward.target, forward.index, true);
    }
    return "";
  }
  const FunctionDecl *sf = slot_function(callee);
  if (index >= sf->getNumParams()) {
    return "";
  }
  const QualType type = sf->getParamDecl(index)->getType();
  if (want_ref ? !is_ref_candidate_type(type) : !is_const_candidate_type(type)) {
    return "";
  }
  return param_key(sf, index);
}

std::string Extractor::return_slot(const FunctionDecl *callee)
{
  if (!is_slot_function(callee)) {
    return "";
  }
  const FunctionDecl *sf = slot_function(callee);
  if (!is_ref_candidate_type(sf->getReturnType())) {
    return "";
  }
  return return_key(sf);
}

const VarInfo &Extractor::var_info(const VarDecl *vd)
{
  auto it = var_infos_.find(vd);
  if (it != var_infos_.end()) {
    return it->second;
  }
  VarInfo &vi = var_infos_[vd];
  const QualType type = vd->getType();
  if (!type->isPointerType() && !type->isLValueReferenceType()) {
    return vi;
  }
  if (sm_.isInSystemHeader(vd->getLocation()) || vd->isImplicit() || in_instantiation(vd)) {
    return vi;
  }

  if (const auto *pvd = dyn_cast<ParmVarDecl>(vd)) {
    const auto *fd = dyn_cast_or_null<FunctionDecl>(pvd->getDeclContext());
    if (fd == nullptr || fd->isTemplateInstantiation()) {
      return vi;
    }
    if (is_lambda_function(fd)) {
      if (cast<CXXMethodDecl>(fd)->getParent()->isGenericLambda()) {
        return vi;
      }
      vi.key = local_key(vd);
    }
    else {
      if (!is_slot_function(fd)) {
        return vi;
      }
      vi.key = param_key(fd, pvd->getFunctionScopeIndex());
      vi.is_param = true;
      vi.ref_candidate = is_ref_candidate_type(type) && ctx_.getLangOpts().CPlusPlus;
    }
  }
  else {
    if (!vd->isLocalVarDecl() || vd->isStaticLocal() || isa<DecompositionDecl>(vd)) {
      return vi;
    }
    vi.key = local_key(vd);
    vi.ref_candidate = is_ref_candidate_local(vd);
  }

  vi.tracked = true;
  vi.name = vd->getNameAsString();
  vi.is_pointer = type->isPointerType();
  vi.const_candidate = is_const_candidate_type(type);
  return vi;
}

/** Edit to add const to the pointee of a pointer or reference TypeLoc. */
void Extractor::declare_pointee_const_edit(TypeLoc tl,
                                           const std::string &key,
                                           SourceLocation fallback)
{
  const std::vector<std::string> lits = {"C:" + key};
  tl = skip_type_sugar(tl);
  TypeLoc pointee;
  if (auto ptl = tl.getAs<PointerTypeLoc>()) {
    pointee = ptl.getPointeeLoc();
  }
  else if (auto rtl = tl.getAs<LValueReferenceTypeLoc>()) {
    pointee = rtl.getPointeeLoc();
  }
  else if (auto atl = tl.getAs<ArrayTypeLoc>()) {
    /* Array parameter, like "T items[4]". */
    pointee = atl.getElementLoc();
  }
  if (pointee.isNull()) {
    /* Type spelled through a typedef or auto, const can not be inserted. */
    fact({"E", "", "0", "0", "const ", loc_str(fallback), lits[0]});
    return;
  }
  edit(pointee.getBeginLoc(), 0, "const ", lits);
}

/**
 * Local pointer that may become a reference: declared alone in a block with an
 * initializer, like "T *p = &x;". Not loop variables, conditions or "auto".
 */
bool Extractor::is_ref_candidate_local(const VarDecl *vd)
{
  if (!ctx_.getLangOpts().CPlusPlus || !is_ref_candidate_type(vd->getType()) || !vd->hasInit() ||
      vd->getInitStyle() != VarDecl::CInit || vd->isCXXForRangeDecl() ||
      vd->isExceptionVariable() || isa<ParmVarDecl>(vd))
  {
    return false;
  }
  const TypeSourceInfo *tsi = vd->getTypeSourceInfo();
  if (tsi == nullptr || skip_type_sugar(tsi->getTypeLoc()).getAs<PointerTypeLoc>().isNull()) {
    return false;
  }
  const auto *ds = parent(DynTypedNode::create(*static_cast<const Decl *>(vd))).get<DeclStmt>();
  if (ds == nullptr || !ds->isSingleDecl()) {
    return false;
  }
  const Stmt *block = parent_stmt(ds);
  return block && (isa<CompoundStmt>(block) || isa<SwitchCase>(block) || isa<LabelStmt>(block));
}

/**
 * Edits to declare a pointer parameter with array syntax: "T a[]" for A:, and
 * "T (&a)[N]" for F: with "$N" replaced by the size of the arrays passed in.
 */
void Extractor::pointer_to_array_edits(TypeLoc tl,
                                       const QualType type,
                                       const ParmVarDecl *pvd,
                                       const std::string &key)
{
  const std::string a = "A:" + key;
  const std::string f = "F:" + key;
  auto ptl = skip_type_sugar(tl).getAs<PointerTypeLoc>();
  /* Qualifiers of the pointer itself ("* const", "* ccl_restrict") can't be expressed.
   * Cycles global memory buffers should be restrict pointers instead. */
  const StringRef text = Lexer::getSourceText(
      CharSourceRange::getTokenRange(sm_.getExpansionRange(pvd->getSourceRange()).getAsRange()),
      sm_,
      ctx_.getLangOpts());
  if (ptl.isNull() || type.hasLocalQualifiers() || ptl.getSigilLoc().isMacroID() ||
      text.contains("ccl_global"))
  {
    fact({"E", "", "0", "0", "[]", loc_str(pvd->getLocation()), a});
    fact({"E", "", "0", "0", "[]", loc_str(pvd->getLocation()), f});
    return;
  }
  const SourceLocation sigil = ptl.getSigilLoc();
  SourceLocation after = Lexer::getLocForEndOfToken(
      pvd->getName().empty() ? sigil : pvd->getLocation(), 0, sm_, ctx_.getLangOpts());
  if (!pvd->getName().empty() && pvd->getLocation().isMacroID()) {
    after = SourceLocation();
  }
  edit(sigil, 1, "", {a});
  edit(after, 0, "[]", {a});
  edit(sigil, 1, "(&", {f});
  edit(after, 0, ")[$N]", {f});
}

/** Edit to turn a pointer TypeLoc into a reference. */
void Extractor::pointer_to_reference_edit(TypeLoc tl,
                                          const QualType type,
                                          SourceLocation fallback,
                                          std::vector<std::string> lits)
{
  auto ptl = skip_type_sugar(tl).getAs<PointerTypeLoc>();
  if (ptl.isNull()) {
    fact({"E", "", "0", "0", "&", loc_str(fallback), lits[0]});
    return;
  }
  /* Replace "*", and qualifiers of the pointer itself ("* const"). */
  const SourceLocation sigil = ptl.getSigilLoc();
  unsigned length = 1;
  if (type.hasLocalQualifiers() && !sigil.isMacroID()) {
    SourceLocation next = sigil;
    while (true) {
      std::optional<Token> tok = Lexer::findNextToken(next, sm_, ctx_.getLangOpts());
      if (!tok || !tok->is(tok::raw_identifier)) {
        break;
      }
      const StringRef word = tok->getRawIdentifier();
      if (word != "const" && word != "volatile" && word != "__restrict" &&
          word != "__restrict__" && word != "restrict")
      {
        break;
      }
      length = sm_.getFileOffset(tok->getEndLoc()) - sm_.getFileOffset(sigil);
      next = tok->getLocation();
    }
  }
  edit(sigil, length, "&", std::move(lits));
}

void Extractor::declare_function(const FunctionDecl *fd)
{
  const FunctionDecl *sf = slot_function(fd);
  if (!declared_functions_.insert(sf).second) {
    return;
  }
  const std::string fkey = function_key(sf);
  const std::string qualname = sf->getQualifiedNameAsString();
  const std::string fname = sf->getNameAsString();
  const SourceLocation loc = sm_.getExpansionLoc(sf->getLocation());
  const std::string file = file_path(sm_.getFileID(loc));
  const std::string line = std::to_string(sm_.getExpansionLineNumber(loc));
  const bool cplusplus = ctx_.getLangOpts().CPlusPlus;
  const auto *md = dyn_cast<CXXMethodDecl>(sf);
  const bool pure = md && md->isPureVirtual();
  const std::string class_name = md ? md->getParent()->getNameAsString() : "";

  /* Slots. */
  for (unsigned i = 0; i < sf->getNumParams(); i++) {
    const ParmVarDecl *pvd = sf->getParamDecl(i);
    const QualType type = pvd->getType();
    const bool const_cand = is_const_candidate_type(type);
    const bool ref_cand = is_ref_candidate_type(type) && cplusplus;
    if (!const_cand && !ref_cand) {
      continue;
    }
    /* Prefer the name from the definition. */
    std::string pname = pvd->getNameAsString();
    if (const FunctionDecl *def = sf->getDefinition()) {
      if (i < def->getNumParams() && !def->getParamDecl(i)->getName().empty()) {
        pname = def->getParamDecl(i)->getNameAsString();
      }
    }
    std::string flags = std::string(const_cand ? "c" : "") + (ref_cand ? "r" : "") +
                        (pure ? "v" : "");
    const std::string key = param_key(sf, i);
    fact({"S",
          key,
          "P",
          fkey,
          fname,
          qualname,
          pname,
          file,
          line,
          flags,
          pointee_name(type),
          class_name});
    if (pvd->isParameterPack()) {
      block_const(key, "parameter pack", pvd->getLocation());
      block_ref(key, "parameter pack", pvd->getLocation());
    }
    if (sf->isExternC()) {
      block_ref(key, "extern \"C\"", sf->getLocation());
    }
  }
  if (is_ref_candidate_type(sf->getReturnType()) && cplusplus) {
    const std::string key = return_key(sf);
    fact({"S",
          key,
          "R",
          fkey,
          fname,
          qualname,
          "return",
          file,
          line,
          pure ? "rv" : "r",
          pointee_name(sf->getReturnType()),
          class_name});
    if (sf->isExternC()) {
      block_ref(key, "extern \"C\"", sf->getLocation());
    }
  }

  /* Whole function vetoes. */
  if (sf->isMain()) {
    fact({"FB", fkey, "main function", loc_str(sf->getLocation())});
  }
  if (sf->isDeleted()) {
    fact({"FB", fkey, "deleted function", loc_str(sf->getLocation())});
  }
  switch (sf->getOverloadedOperator()) {
    case OO_New:
    case OO_Delete:
    case OO_Array_New:
    case OO_Array_Delete:
      fact({"FB", fkey, "operator new or delete", loc_str(sf->getLocation())});
      break;
    case OO_None:
      /* The type converted to is the name of a conversion operator. */
      if (isa<CXXConversionDecl>(sf)) {
        block_ref(return_key(sf), "conversion operator", sf->getLocation());
      }
      break;
    default:
      /* Operator syntax and rules (operator-> returns a pointer) fix the
       * signature, only const can change. */
      for (unsigned i = 0; i < sf->getNumParams(); i++) {
        block_ref(param_key(sf, i), "overloaded operator", sf->getLocation());
      }
      block_ref(return_key(sf), "overloaded operator", sf->getLocation());
      break;
  }
  if (sf->getTemplateSpecializationKind() == TSK_ExplicitSpecialization) {
    fact({"FB", fkey, "explicit template specialization", loc_str(sf->getLocation())});
    /* The primary template must keep the signature the specialization matches. */
    if (const FunctionTemplateDecl *primary = sf->getPrimaryTemplate()) {
      fact({"FB",
            function_key(primary->getTemplatedDecl()),
            "explicitly specialized",
            loc_str(sf->getLocation())});
    }
  }

  /* Overloads that could collide after the change. */
  std::string signature;
  for (const ParmVarDecl *pvd : sf->parameters()) {
    signature += overload_type_key(pvd->getType()) + ";";
  }
  if (md) {
    signature += md->isConst() ? "const" : "";
  }
  /* Functions with internal linkage only overload others in the same file. */
  fact({"O", qualname, signature, fkey, sf->isExternallyVisible() ? "" : file});

  /* Parameters that depend on the configuration, like "#ifdef __KERNEL_HIP__" in
   * the parameter list: calls with another number of arguments may call it. */
  for (const FunctionDecl *redecl : sf->redecls()) {
    const FunctionTypeLoc ftl = redecl->getFunctionTypeLoc();
    if (ftl.isNull()) {
      continue;
    }
    const auto [fid, begin] = sm_.getDecomposedLoc(sm_.getExpansionLoc(ftl.getLParenLoc()));
    const auto [end_fid, end] = sm_.getDecomposedLoc(sm_.getExpansionLoc(ftl.getRParenLoc()));
    for (const SkippedRange &range : skipped_) {
      if (range.fid == fid && fid == end_fid && range.begin > begin && range.end < end) {
        fact({"FS", fkey});
      }
    }
  }

  /* The method itself, "this" may become const. */
  const std::string this_key = this_slot(md);
  if (!this_key.empty()) {
    fact({"S",
          this_key,
          "T",
          fkey,
          fname,
          qualname,
          "this",
          file,
          line,
          pure ? "cv" : "c",
          class_name,
          class_name});
    if (const_overload(md, true)) {
      block_const(this_key, "const overload exists", sf->getLocation());
    }
  }

  /* Methods of a class with a dependent base may override unknown methods. */
  if (md && !md->isStatic() && !isa<CXXConstructorDecl>(md)) {
    for (const CXXBaseSpecifier &base : md->getParent()->bases()) {
      if (base.getType()->isDependentType()) {
        fact({"FB", fkey, "class has dependent base class", loc_str(sf->getLocation())});
        break;
      }
    }
  }

  /* Overridden methods are decided together. */
  if (md) {
    for (const CXXMethodDecl *overridden : md->overridden_methods()) {
      if (!is_slot_function(overridden)) {
        /* Base class outside of the analyzed code. */
        fact({"FB", fkey, "overrides method outside analyzed code", loc_str(sf->getLocation())});
        continue;
      }
      const FunctionDecl *osf = slot_function(overridden);
      for (unsigned i = 0; i < sf->getNumParams() && i < osf->getNumParams(); i++) {
        fact({"G", param_key(sf, i), param_key(osf, i)});
      }
      fact({"G", return_key(sf), return_key(osf)});
      if (!this_key.empty()) {
        fact({"G", this_key, function_key(osf) + "#this"});
      }
    }
  }
}

void Extractor::declare_redecl(const FunctionDecl *fd)
{
  const FunctionDecl *sf = slot_function(fd);
  const bool cplusplus = ctx_.getLangOpts().CPlusPlus;

  /* Const method: ")" becomes ") const". */
  const std::string this_key = this_slot(dyn_cast<CXXMethodDecl>(sf));
  if (!this_key.empty()) {
    const FunctionTypeLoc ftl = fd->getFunctionTypeLoc();
    if (ftl.isNull() || ftl.getRParenLoc().isInvalid()) {
      fact({"E", "", "0", "0", ") const", loc_str(fd->getLocation()), "C:" + this_key});
    }
    else {
      declare_location(this_key, ftl.getRParenLoc());
      edit(ftl.getRParenLoc(), 1, ") const", {"C:" + this_key});
    }
  }

  for (unsigned i = 0; i < fd->getNumParams(); i++) {
    const ParmVarDecl *pvd = fd->getParamDecl(i);
    const QualType type = pvd->getType();
    const bool const_cand = is_const_candidate_type(type);
    const bool ref_cand = is_ref_candidate_type(type) && cplusplus;
    if (!const_cand && !ref_cand) {
      continue;
    }
    const std::string key = param_key(sf, i);
    TypeLoc tl;
    if (const TypeSourceInfo *tsi = pvd->getTypeSourceInfo()) {
      tl = tsi->getTypeLoc();
    }
    declare_location(key, pvd->getLocation());

    if (const_cand) {
      declare_pointee_const_edit(tl, key, pvd->getLocation());
    }
    if (ref_cand) {
      pointer_to_reference_edit(tl, type, pvd->getLocation(), {"R:" + key});
      pointer_to_array_edits(tl, type, pvd, key);
    }
    if (ref_cand) {
      /* GCC rejects nonnull attributes on references. */
      for (const NonNullAttr *attr : fd->specific_attrs<NonNullAttr>()) {
        bool applies = attr->args_size() == 0;
        for (const ParamIdx &idx : attr->args()) {
          applies |= idx.getASTIndex() == i;
        }
        if (applies) {
          block_ref(key, "has nonnull attribute (remove it first)", attr->getLocation());
        }
      }
      if (pvd->hasAttr<NonNullAttr>()) {
        block_ref(key, "has nonnull attribute (remove it first)", pvd->getLocation());
      }
    }
    if (ref_cand && pvd->hasDefaultArg()) {
      block_ref(key, "default argument", pvd->getLocation());
    }
    if (ref_cand && (pvd->hasUninstantiatedDefaultArg() || pvd->hasUnparsedDefaultArg())) {
      block_ref(key, "default argument", pvd->getLocation());
    }
  }

  if (is_ref_candidate_type(fd->getReturnType()) && cplusplus) {
    const std::string key = return_key(sf);
    declare_location(key, fd->getLocation());
    PointerTypeLoc ptl;
    if (FunctionTypeLoc ftl = fd->getFunctionTypeLoc()) {
      ptl = skip_type_sugar(ftl.getReturnLoc()).getAs<PointerTypeLoc>();
    }
    if (fd->hasAttr<ReturnsNonNullAttr>()) {
      block_ref(key, "has returns_nonnull attribute (remove it first)", fd->getLocation());
    }
    if (ptl.isNull() || fd->getReturnType().hasLocalQualifiers()) {
      fact({"E", "", "0", "0", "&", loc_str(fd->getLocation()), "R:" + key});
    }
    else {
      edit(ptl.getSigilLoc(), 1, "&", {"R:" + key});
    }
  }
}

/**
 * Source text shared by multiple functions (a header included several times
 * with different macros) must be decided together, record where slots are
 * declared.
 */
void Extractor::declare_location(const std::string &key, SourceLocation loc)
{
  std::string file;
  unsigned offset = 0;
  if (resolve_edit_loc(loc, false, file, offset)) {
    /* Include the slot suffix, an unnamed parameter can share the location
     * of the closing parenthesis with "this". */
    const std::string suffix = key.substr(key.rfind('#') + 1);
    fact({"DL", key, file + ":" + std::to_string(offset) + "#" + suffix});
  }
}

/** Block a variable whose name appears in inactive preprocessor code in the function body. */
void Extractor::check_skipped_use(const VarDecl *vd,
                                  const std::string &key,
                                  const std::string &name,
                                  const Stmt *body,
                                  bool ref_too)
{
  if (body == nullptr || name.empty()) {
    return;
  }
  const SourceLocation begin = sm_.getExpansionLoc(body->getBeginLoc());
  const SourceLocation end = sm_.getExpansionLoc(body->getEndLoc());
  const auto [fid, begin_offset] = sm_.getDecomposedLoc(begin);
  const auto [end_fid, end_offset] = sm_.getDecomposedLoc(end);
  for (const SkippedRange &range : skipped_) {
    /* Coverage by other inclusions is checked by the solver, which also needs
     * the variable declaration to be active there. */
    if (range.fid != fid || range.end < begin_offset || range.begin > end_offset) {
      continue;
    }
    if (range.identifiers.count(name)) {
      /* Unless active in another inclusion that also declares this variable,
       * the name may refer to another variable there. */
      const auto [decl_fid, decl_offset] = sm_.getDecomposedLoc(
          sm_.getExpansionLoc(vd->getLocation()));
      const std::string file = decl_fid == fid ? range.file : "";
      const std::string decl = std::to_string(decl_offset);
      const std::string positions = join_offsets(range.identifiers.at(name));
      fact({"CBR", key, "used in inactive preprocessor block", range.loc, file, decl, positions});
      /* Lexical edits when the variable is declared outside of the region. */
      const bool declared_outside = !(decl_fid == fid && decl_offset >= range.begin &&
                                      decl_offset < range.end);
      if (ref_too && !(declared_outside && inactive_member_edits(fid, range, name, key))) {
        fact(
            {"RBR", key, "used in inactive preprocessor block", range.loc, file, decl, positions});
      }
    }
  }
}

/**
 * Calls in inactive regions of a function body, edited by the solver like
 * other calls. Parameters of the function passed directly are recorded, the
 * solver then knows when they became references too.
 */
void Extractor::lexical_calls(const FunctionDecl *fd)
{
  if (!fd->hasBody()) {
    return;
  }
  const SourceLocation begin = sm_.getExpansionLoc(fd->getBody()->getBeginLoc());
  const SourceLocation end = sm_.getExpansionLoc(fd->getBody()->getEndLoc());
  const auto [fid, begin_offset] = sm_.getDecomposedLoc(begin);
  const auto [end_fid, end_offset] = sm_.getDecomposedLoc(end);
  std::map<std::string, std::string> params;
  for (const ParmVarDecl *pvd : fd->parameters()) {
    const VarInfo &vi = var_info(pvd);
    if (vi.tracked && vi.ref_candidate) {
      params[vi.name] = vi.key;
    }
  }
  for (const SkippedRange &range : skipped_) {
    if (range.fid != fid || range.begin < begin_offset || range.end > end_offset ||
        !lexed_ranges_.insert(&range).second)
    {
      continue;
    }
    const StringRef buffer = sm_.getBufferData(fid);
    const std::string file = file_path(fid);
    for (const LexicalCall &call :
         lex_calls(buffer.substr(range.begin, range.end - range.begin), range.begin))
    {
      std::map<unsigned, std::string> vars;
      for (const LexicalArg &arg : call.args) {
        auto it = params.find(arg.ident);
        if (arg.kind == "ident" && it != params.end()) {
          vars[arg.begin] = it->second;
          lexical_args_[it->second].insert(arg.begin);
        }
      }
      fact_line(lexical_call_fact(call, file, vars));
    }
  }
}

/** Calls in inactive regions outside of function bodies, like whole functions. */
void Extractor::remaining_lexical_calls()
{
  for (const SkippedRange &range : skipped_) {
    if (!lexed_ranges_.insert(&range).second || sm_.isInSystemHeader(sm_.getLocForStartOfFile(range.fid))) {
      continue;
    }
    const StringRef buffer = sm_.getBufferData(range.fid);
    const std::string file = file_path(range.fid);
    for (const LexicalCall &call :
         lex_calls(buffer.substr(range.begin, range.end - range.begin), range.begin))
    {
      fact_line(lexical_call_fact(call, file, {}));
    }
    for (std::string &fact :
         lexical_definition_facts(buffer.substr(range.begin, range.end - range.begin), range.begin, file))
    {
      fact_line(std::move(fact));
    }
  }
}

/**
 * A parameter only used as "p->member" in an inactive region, like code for
 * another configuration: edit those lexically to "p.member" when it becomes a
 * reference. Arguments of lexical calls are edited by the solver. Returns false
 * when there are other uses.
 */
bool Extractor::inactive_member_edits(const FileID fid,
                                      const SkippedRange &range,
                                      const std::string &name,
                                      const std::string &key)
{
  const StringRef buffer = sm_.getBufferData(fid);
  std::vector<unsigned> arrows, derefs;
  const std::set<unsigned> &call_args = lexical_args_[key];
  auto is_space = [](const char c) { return c == ' ' || c == '\t' || c == '\n'; };
  for (const unsigned offset : range.identifiers.at(name)) {
    if (call_args.count(offset)) {
      continue;
    }
    size_t i = offset + name.size();
    while (i < buffer.size() && is_space(buffer[i])) {
      i++;
    }
    if (buffer.substr(i, 2) == "->") {
      arrows.push_back(unsigned(i));
      continue;
    }
    size_t j = offset;
    while (j > 0 && is_space(buffer[j - 1])) {
      j--;
    }
    /* "(void)p" to mark it used works the same for references. */
    if (j >= 6 && buffer.substr(j - 6, 6) == "(void)") {
      continue;
    }
    /* Unary "*p", not a multiplication like "a * p" or "f() * p". */
    if (j == 0 || buffer[j - 1] != '*') {
      return false;
    }
    const size_t star = j - 1;
    while (j > 1 && is_space(buffer[j - 2])) {
      j--;
    }
    const char before = j > 1 ? buffer[j - 2] : '(';
    if (std::isalnum((unsigned char)before) || before == '_' || before == ')' || before == ']' ||
        before == '*')
    {
      return false;
    }
    derefs.push_back(unsigned(star));
  }
  for (const unsigned offset : arrows) {
    edit(sm_.getComposedLoc(fid, offset), 2, ".", {"R:" + key});
  }
  for (const unsigned offset : derefs) {
    edit(sm_.getComposedLoc(fid, offset), 1, "", {"R:" + key});
  }
  return true;
}

bool Extractor::VisitFunctionDecl(FunctionDecl *fd)
{
  /* The type of the function itself is not a function pointer type. */
  if (const TypeSourceInfo *tsi = fd->getTypeSourceInfo()) {
    TypeLoc tl = tsi->getTypeLoc();
    while (!tl.isNull()) {
      fn_type_locs_handled_.insert(tl.getOpaqueData());
      if (tl.getAs<FunctionProtoTypeLoc>()) {
        break;
      }
      tl = tl.getNextTypeLoc();
    }
  }

  /* Explicit instantiations repeat the signature, which is not edited. */
  const TemplateSpecializationKind tsk = fd->getTemplateSpecializationKind();
  if ((tsk == TSK_ExplicitInstantiationDeclaration ||
       tsk == TSK_ExplicitInstantiationDefinition) &&
      is_slot_function(fd))
  {
    fact({"FB", function_key(fd), "explicitly instantiated", loc_str(fd->getLocation())});
  }
  if (!is_slot_function(fd) || fd->isTemplateInstantiation()) {
    return true;
  }
  declare_function(fd);
  declare_redecl(fd);
  if (fd->doesThisDeclarationHaveABody() && !fd->isDefaulted()) {
    analyze_body(fd);
  }
  if (const auto *ctor = dyn_cast<CXXConstructorDecl>(fd)) {
    if (ctor->isThisDeclarationADefinition() && !ctor->getParent()->isDependentContext()) {
      constructor_fields(ctor);
    }
  }
  return true;
}

void Extractor::analyze_body(const FunctionDecl *fd)
{
  const FunctionDecl *sf = slot_function(fd);
  std::vector<std::pair<const ParmVarDecl *, std::string>> deref_candidates;
  lexical_calls(fd);

  for (unsigned i = 0; i < fd->getNumParams(); i++) {
    const ParmVarDecl *pvd = fd->getParamDecl(i);
    const VarInfo &vi = var_info(pvd);
    if (!vi.tracked) {
      continue;
    }
    fact({"B", vi.key});
    /* An unnamed parameter can still be used in inactive code by the name in a
     * comment after its type, as in unused parameters like "Device *" with a
     * commented out name. */
    std::string name = vi.name;
    if (name.empty()) {
      const StringRef text = Lexer::getSourceText(
          CharSourceRange::getTokenRange(sm_.getExpansionRange(pvd->getSourceRange()).getAsRange()),
          sm_,
          ctx_.getLangOpts());
      const SourceLocation after = Lexer::getLocForEndOfToken(
          sm_.getExpansionLoc(pvd->getEndLoc()), 0, sm_, ctx_.getLangOpts());
      const StringRef rest = sm_.getBufferData(sm_.getFileID(after))
                                 .substr(sm_.getFileOffset(after), 64);
      for (const StringRef candidate : {text, rest}) {
        const size_t open = candidate.find("/*");
        const size_t close = candidate.find("*/");
        if (open != StringRef::npos && close != StringRef::npos && close > open) {
          const StringRef inner = candidate.substr(open + 2, close - open - 2).trim();
          if (!inner.empty() && llvm::all_of(inner, [](const char c) {
                return std::isalnum((unsigned char)c) || c == '_';
              }))
          {
            name = std::string(inner);
            break;
          }
        }
      }
    }
    check_skipped_use(pvd, vi.key, name, fd->getBody(), vi.ref_candidate);
    if (vi.ref_candidate) {
      deref_candidates.emplace_back(pvd, vi.key);
      /* An unused parameter works as well as a reference. */
      if (!pvd->isReferenced()) {
        fact({"RU", vi.key});
      }
    }
  }
  if (is_ref_candidate_type(sf->getReturnType())) {
    fact({"B", return_key(sf)});
  }
  const std::string this_key = this_slot(dyn_cast<CXXMethodDecl>(sf));
  if (!this_key.empty()) {
    fact({"B", this_key});
    /* Inactive code in the body may modify members. */
    const SourceLocation begin = sm_.getExpansionLoc(fd->getBody()->getBeginLoc());
    const SourceLocation end = sm_.getExpansionLoc(fd->getBody()->getEndLoc());
    const auto [fid, begin_offset] = sm_.getDecomposedLoc(begin);
    const unsigned end_offset = sm_.getDecomposedLoc(end).second;
    for (const SkippedRange &range : skipped_) {
      if (range.fid == fid && range.begin >= begin_offset && range.end <= end_offset &&
          !range.identifiers.empty() && !range.covered)
      {
        block_const(this_key, "inactive preprocessor block in method", fd->getLocation());
        break;
      }
    }
  }

  /* Locals that may become references, dereferenced unconditionally after
   * their declaration. */
  struct LocalFinder : public RecursiveASTVisitor<LocalFinder> {
    Extractor &extractor;
    const FunctionDecl *fd;
    std::vector<std::pair<const VarDecl *, std::string>> locals;
    bool TraverseLambdaExpr(LambdaExpr * /*le*/)
    {
      return true;
    }
    bool VisitVarDecl(VarDecl *vd)
    {
      if (!isa<ParmVarDecl>(vd) && vd->getParentFunctionOrMethod() == fd) {
        const VarInfo &vi = extractor.var_info(vd);
        if (vi.tracked && vi.ref_candidate) {
          locals.emplace_back(vd, vi.key);
        }
      }
      return true;
    }
  } local_finder{{}, *this, fd, {}};
  if (fd->hasBody()) {
    local_finder.TraverseStmt(fd->getBody());
  }

  /* Unconditional dereference: a block that post-dominates the entry, or the
   * declaration of a local, dereferences the variable, so it can never be null. */
  if ((deref_candidates.empty() && local_finder.locals.empty()) || fd->isDependentContext()) {
    return;
  }
  CFG::BuildOptions options;
  options.setAllAlwaysAdd();
  std::unique_ptr<CFG> cfg = CFG::buildCFG(
      fd, fd->getBody(), &ctx_, options);
  if (!cfg) {
    return;
  }
  CFGPostDomTree pdt;
  pdt.buildDominatorTree(cfg.get());
  CFGBlock *entry = &cfg->getEntry();

  auto is_param_ref = [](const Expr *e, const VarDecl *vd) {
    const auto *dre = dyn_cast<DeclRefExpr>(e->IgnoreParenImpCasts());
    return dre && dre->getDecl() == vd;
  };

  /* Variables with the block they are known from: the entry for parameters,
   * the declaration for locals. */
  struct Candidate {
    const VarDecl *vd;
    std::string key;
    const CFGBlock *origin;
  };
  std::vector<Candidate> candidates;
  for (const auto &[pvd, key] : deref_candidates) {
    candidates.push_back({pvd, key, entry});
  }
  for (const CFGBlock *block : *cfg) {
    for (const CFGElement &element : *block) {
      const auto cs = element.getAs<CFGStmt>();
      const auto *ds = cs ? dyn_cast<DeclStmt>(cs->getStmt()) : nullptr;
      if (ds == nullptr || !ds->isSingleDecl()) {
        continue;
      }
      for (const auto &[vd, key] : local_finder.locals) {
        if (ds->getSingleDecl() == vd) {
          candidates.push_back({vd, key, block});
        }
      }
    }
  }

  std::set<const VarDecl *> found;
  for (const CFGBlock *block : *cfg) {
    for (const CFGElement &element : *block) {
      const auto cs = element.getAs<CFGStmt>();
      if (!cs) {
        continue;
      }
      const Stmt *s = cs->getStmt();
      for (const auto &[pvd, key, origin] : candidates) {
        if (!pdt.dominates(block, origin)) {
          continue;
        }
        bool deref = false;
        if (const auto *uo = dyn_cast<UnaryOperator>(s)) {
          deref = uo->getOpcode() == UO_Deref && is_param_ref(uo->getSubExpr(), pvd);
        }
        else if (const auto *me = dyn_cast<MemberExpr>(s)) {
          deref = me->isArrow() && is_param_ref(me->getBase(), pvd);
        }
        else if (const auto *ase = dyn_cast<ArraySubscriptExpr>(s)) {
          deref = is_param_ref(ase->getBase(), pvd);
        }
        if (deref && found.insert(pvd).second) {
          fact({"RD", key});
        }

        /* Passed to a parameter, dereferenced if that one is dereferenced
         * unconditionally, decided by the solver. */
        const FunctionDecl *callee = nullptr;
        unsigned offset = 0;
        llvm::ArrayRef<const Expr *> args;
        if (const auto *ce = dyn_cast<CallExpr>(s)) {
          callee = callee_of(ce);
          args = llvm::ArrayRef<const Expr *>(ce->getArgs(), ce->getNumArgs());
          const auto *md = dyn_cast_or_null<CXXMethodDecl>(callee);
          if (isa<CXXOperatorCallExpr>(ce) && md && !md->isStatic()) {
            offset = 1;
          }
        }
        else if (const auto *cce = dyn_cast<CXXConstructExpr>(s)) {
          callee = called_constructor(cce);
          args = llvm::ArrayRef<const Expr *>(cce->getArgs(), cce->getNumArgs());
        }
        if (callee == nullptr) {
          continue;
        }
        for (unsigned i = offset; i < args.size(); i++) {
          if (!is_param_ref(args[i], pvd)) {
            continue;
          }
          const std::string slot = param_slot(callee, i - offset, true);
          if (!slot.empty()) {
            fact({"RDP", key, slot});
          }
        }
      }
    }
  }
}

bool Extractor::VisitVarDecl(VarDecl *vd)
{
  if (vd->hasGlobalStorage() && !vd->isStaticLocal()) {
    fn_type_name(vd->getType(), vd);
  }
  if (isa<ParmVarDecl>(vd)) {
    /* Lambda parameters are locals of the lambda. */
    const auto *fd = dyn_cast_or_null<FunctionDecl>(vd->getDeclContext());
    if (fd == nullptr || !is_lambda_function(fd)) {
      return true;
    }
  }
  const VarInfo &vi = var_info(vd);
  if (!vi.tracked || vi.is_param) {
    return true;
  }

  const FunctionDecl *fd = dyn_cast_or_null<FunctionDecl>(vd->getParentFunctionOrMethod());
  const SourceLocation loc = sm_.getExpansionLoc(vd->getLocation());
  const std::string qualname = fd ? fd->getQualifiedNameAsString() : "";

  /* Locals spelled with "auto" deduce their type, there is nothing to edit. */
  TypeLoc tl;
  if (const TypeSourceInfo *tsi = vd->getTypeSourceInfo()) {
    tl = skip_type_sugar(tsi->getTypeLoc());
  }
  const bool spelled = !tl.isNull() &&
                       (tl.getAs<PointerTypeLoc>() || tl.getAs<LValueReferenceTypeLoc>());
  const char *kind = spelled ? "L" : "A";
  fact({"S",
        vi.key,
        kind,
        "",
        vd->getNameAsString(),
        qualname,
        vi.name,
        file_path(sm_.getFileID(loc)),
        std::to_string(sm_.getExpansionLineNumber(loc)),
        std::string(vi.const_candidate ? "c" : "") + (vi.ref_candidate ? "r" : ""),
        pointee_name(vd->getType())});
  fact({"B", vi.key});

  if (vi.const_candidate && spelled) {
    /* "int *a, *b;" shares the type specifier, const would apply to all. */
    bool single = true;
    if (const Stmt *ds = parent(DynTypedNode::create(*static_cast<const Decl *>(vd))).get<Stmt>()) {
      if (const auto *decl_stmt = dyn_cast<DeclStmt>(ds)) {
        single = decl_stmt->isSingleDecl();
      }
    }
    if (!single) {
      block_const(vi.key, "declared together with other variables", vd->getLocation());
    }
    declare_pointee_const_edit(vd->getTypeSourceInfo()->getTypeLoc(), vi.key, vd->getLocation());
  }
  if (vi.ref_candidate) {
    pointer_to_reference_edit(
        vd->getTypeSourceInfo()->getTypeLoc(), vd->getType(), vd->getLocation(), {"R:" + vi.key});
  }
  if (fd) {
    check_skipped_use(vd, vi.key, vi.name, fd->getBody(), vi.ref_candidate);
  }

  /* Values flowing into the local, to prove it non-null. A reference
   * candidate binds to the initializer like a parameter to an argument. */
  if (vi.ref_candidate) {
    const Expr *init = vd->getInit();
    if (const auto *fe = dyn_cast<FullExpr>(init)) {
      init = fe->getSubExpr();
    }
    /* Memory reinterpreted as an object, like "(T *)buffer", stays a pointer. A
     * cast from "void *" becomes "*(T *)p" when the local is never null. */
    if (const auto *ece = dyn_cast<ExplicitCastExpr>(init->IgnoreParenImpCasts())) {
      const Expr *operand = ece->getSubExprAsWritten()->IgnoreParenImpCasts();
      const auto *uo = dyn_cast<UnaryOperator>(operand);
      const auto *dre = dyn_cast<DeclRefExpr>(operand);
      const auto *vd = dre ? dyn_cast<VarDecl>(dre->getDecl()) : nullptr;
      const auto *ce = dyn_cast<CallExpr>(operand);
      const bool in_macro = ece->getBeginLoc().isMacroID();
      /* An object of another type, like callback data, as opposed to raw memory. */
      const QualType operand_type = ece->getSubExprAsWritten()->getType();
      const bool from_void = operand_type->isPointerType() &&
                             !operand_type->getPointeeType()->isAnyCharacterType() &&
                             !operand_type->getPointeeType()->isStdByteType();
      const bool handled = from_void || reference_cast(ece) &&
                           ((uo && uo->getOpcode() == UO_AddrOf) ||
                            (!in_macro && vd && var_info(vd).ref_candidate) ||
                            (!in_macro && ce && !return_slot(callee_of(ce)).empty()));
      if (!handled) {
        block_ref(vi.key, "initialized by cast of other pointer", ece->getBeginLoc());
      }
    }
    sink(init, vi.key);
  }
  else if (vi.is_pointer && vd->hasInit() && !isa<ParmVarDecl>(vd)) {
    flow(vi.key, vd->getInit(), vd->getLocation());
  }
  if (isa<ParmVarDecl>(vd)) {
    fact({"F", vi.key, "unknown", loc_str(vd->getLocation())});
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** Parents. */

const FunctionDecl *Extractor::enclosing_function(const Stmt *s)
{
  DynTypedNode node = DynTypedNode::create(*s);
  for (int depth = 0; depth < 1000; depth++) {
    node = parent(node);
    if (const auto *le = node.get<LambdaExpr>()) {
      return le->getCallOperator();
    }
    if (const auto *fd = node.get<FunctionDecl>()) {
      return fd;
    }
    if (node.get<Stmt>() == nullptr && node.get<Decl>() == nullptr &&
        node.get<CXXCtorInitializer>() == nullptr)
    {
      return nullptr;
    }
    if (const auto *d = node.get<Decl>()) {
      if (!isa<VarDecl>(d) && !isa<FunctionDecl>(d)) {
        return nullptr;
      }
    }
  }
  return nullptr;
}

bool Extractor::in_callee_position(const Expr *e)
{
  const Stmt *cur = e;
  while (const Stmt *p = parent_stmt(cur)) {
    if (isa<ParenExpr>(p) || isa<ImplicitCastExpr>(p)) {
      cur = p;
      continue;
    }
    if (const auto *ce = dyn_cast<CallExpr>(p)) {
      return ce->getCallee() == cur;
    }
    return false;
  }
  return false;
}

/**
 * Location of the "->" token of a member access. For a member of an anonymous
 * union or struct, like "p->light.id", the implicit access to the anonymous
 * member has no operator location, the token follows the base expression.
 */
SourceLocation Extractor::arrow_loc(const MemberExpr *me)
{
  if (me->getOperatorLoc().isValid()) {
    return me->getOperatorLoc();
  }
  const auto *field = dyn_cast<FieldDecl>(me->getMemberDecl());
  if (field == nullptr || !field->isAnonymousStructOrUnion()) {
    return me->getOperatorLoc();
  }
  SourceLocation end = me->getBase()->getEndLoc();
  if (end.isMacroID()) {
    if (!sm_.isMacroArgExpansion(end)) {
      return SourceLocation();
    }
    end = sm_.getSpellingLoc(end);
  }
  const std::optional<Token> token = Lexer::findNextToken(end, sm_, ctx_.getLangOpts());
  if (!token || !token->is(tok::arrow)) {
    return SourceLocation();
  }
  return token->getLocation();
}

/* -------------------------------------------------------------------- */
/** Expressions. */

bool Extractor::VisitDeclRefExpr(DeclRefExpr *dre)
{
  const ValueDecl *decl = dre->getDecl();

  /* Function used other than in a call: its signature must stay, or change
   * together with the function pointer type. */
  if (const auto *fd = dyn_cast<FunctionDecl>(decl)) {
    if (is_slot_function(fd) && !in_callee_position(dre)) {
      function_address(dre, fd);
    }
    return true;
  }

  const auto *vd = dyn_cast<VarDecl>(decl);
  if (vd == nullptr) {
    return true;
  }
  const VarInfo &vi = var_info(vd);
  if (!vi.tracked) {
    return true;
  }
  if (vi.const_candidate) {
    const_use(dre, vi);
  }
  if (vi.is_pointer) {
    ref_use(dre, vi);
  }
  macro_uses(dre, vi);
  return true;
}

/** Record macros a variable is passed through, their other definitions are not visible. */
void Extractor::macro_uses(const DeclRefExpr *dre, const VarInfo &vi)
{
  /* Dereferenced inside the macro argument, like "kernel_data_fetch(x, sd->object)":
   * any macro definition receives the same value, so references are fine.
   * Another definition could still write to it, which affects const. */
  const Stmt *cur = dre;
  const Stmt *p = parent_stmt(cur);
  while (p && (isa<ParenExpr>(p) || isa<ImplicitCastExpr>(p))) {
    cur = p;
    p = parent_stmt(cur);
  }
  SourceLocation op_loc;
  bool const_only = false;
  if (const auto *me = dyn_cast_or_null<MemberExpr>(p)) {
    if (me->isArrow() && me->getBase() == cur && isa<FieldDecl>(me->getMemberDecl())) {
      /* Anonymous members have no operator location, the "->" follows the base. */
      op_loc = me->getOperatorLoc().isValid() ? me->getOperatorLoc() : me->getBase()->getEndLoc();
    }
  }
  else if (const auto *uo = dyn_cast_or_null<UnaryOperator>(p)) {
    if (uo->getOpcode() == UO_Deref) {
      op_loc = uo->getOperatorLoc();
    }
  }
  if (op_loc.isValid() && op_loc.isMacroID() && sm_.isMacroArgExpansion(op_loc) &&
      sm_.isMacroArgExpansion(dre->getLocation()) &&
      sm_.getExpansionLoc(op_loc) == sm_.getExpansionLoc(dre->getLocation()))
  {
    const_only = true;
  }
  /* Part of a larger expression in the same macro argument, like
   * "ccl_gpu_kernel_call(f(tile))": the type of the argument does not change. */
  auto in_same_argument = [&](const SourceLocation loc) {
    return loc.isMacroID() && sm_.isMacroArgExpansion(loc) &&
           sm_.isMacroArgExpansion(dre->getLocation()) &&
           sm_.getExpansionLoc(loc) == sm_.getExpansionLoc(dre->getLocation()) &&
           sm_.getSpellingLoc(loc) != sm_.getSpellingLoc(dre->getLocation());
  };
  if (const auto *pe = dyn_cast_or_null<Expr>(p)) {
    const SourceRange range = pe->getSourceRange();
    if ((in_same_argument(range.getBegin()) || range.getBegin() == dre->getBeginLoc()) &&
        in_same_argument(range.getEnd()))
    {
      /* Spelled as one argument: no comma outside of parentheses, which would
       * mean the expression combines several macro arguments. */
      const SourceLocation begin = sm_.getSpellingLoc(range.getBegin());
      const SourceLocation end = sm_.getSpellingLoc(range.getEnd());
      const StringRef text = Lexer::getSourceText(
          CharSourceRange::getTokenRange(begin, end), sm_, ctx_.getLangOpts());
      int depth = 0;
      bool single = !text.empty();
      for (const char c : text) {
        depth += (c == '(' || c == '[' || c == '{') - (c == ')' || c == ']' || c == '}');
        single &= !(c == ',' && depth == 0) && depth >= 0;
      }
      const_only |= single;
    }
  }

  SourceLocation loc = dre->getLocation();
  for (int depth = 0; loc.isMacroID() && depth < 100; depth++) {
    if (sm_.isMacroArgExpansion(loc)) {
      const StringRef name = Lexer::getImmediateMacroName(loc, sm_, ctx_.getLangOpts());
      if (!name.empty()) {
        fact({const_only ? "MUC" : "MU", vi.key, std::string(name)});
      }
    }
    loc = sm_.getImmediateMacroCallerLoc(loc);
  }
}

bool Extractor::VisitUnresolvedLookupExpr(UnresolvedLookupExpr *e)
{
  /* Unqualified non-static member functions are called through "this". */
  for (const NamedDecl *decl : e->decls()) {
    const auto *md = dyn_cast_or_null<CXXMethodDecl>(decl->getUnderlyingDecl()->getAsFunction());
    if (md && !md->isStatic()) {
      block_implicit_this(true, e->getNameLoc());
      break;
    }
  }

  /* Calls resolved by callee_of() are handled like other calls. */
  const Stmt *cur = e;
  const Stmt *p = parent_stmt(cur);
  while (p && (isa<ImplicitCastExpr>(p) || isa<ParenExpr>(p))) {
    cur = p;
    p = parent_stmt(cur);
  }
  const auto *ce = dyn_cast_or_null<CallExpr>(p);
  if (ce && ce->getCallee() == cur && callee_of(ce)) {
    return true;
  }

  /* Not called: address taken of a function in the set, like "fn<1>" in the
   * syntactic form of an initializer list. */
  if (ce == nullptr || ce->getCallee() != cur) {
    for (const NamedDecl *decl : e->decls()) {
      const FunctionDecl *fd = decl->getUnderlyingDecl()->getAsFunction();
      if (is_slot_function(fd)) {
        fact({"FB", function_key(fd), "address taken", loc_str(e->getNameLoc())});
        const std::string ft = fn_type_key(fd->getType());
        if (!ft.empty()) {
          fact({"FB", ft, "function address taken in unknown context", loc_str(e->getNameLoc())});
        }
      }
    }
  }
  fact({"DN", e->getName().getAsString(), loc_str(e->getNameLoc()), dependent_pattern(e)});
  return true;
}

bool Extractor::VisitUnresolvedMemberExpr(UnresolvedMemberExpr *e)
{
  fact({"DN", e->getMemberName().getAsString(), loc_str(e->getMemberLoc()), dependent_pattern(e)});
  block_implicit_this(e->isImplicitAccess(), e->getMemberLoc());
  return true;
}

/** Member accessed through "this" without an expression for it, in templates. */
void Extractor::block_implicit_this(bool implicit, SourceLocation loc)
{
  const std::string key = this_slot(current_method());
  if (implicit && !key.empty()) {
    block_const(key, "dependent member access", loc);
  }
}

bool Extractor::VisitCXXDependentScopeMemberExpr(CXXDependentScopeMemberExpr *e)
{
  fact({"DN", e->getMember().getAsString(), loc_str(e->getMemberLoc()), dependent_pattern(e)});
  block_implicit_this(e->isImplicitAccess(), e->getMemberLoc());
  return true;
}

/* -------------------------------------------------------------------- */
/** Function pointer types.
 *
 * Parameters of a function pointer type are slots, keyed by the canonical
 * function type: "FT@<type>#<index>". Functions converted to the function
 * pointer type are decided together with them, calls through function
 * pointers pass arguments to them, and the parameters of all written function
 * pointer types are edited. Function types that can't be edited, like a
 * template argument of std::function or a system header, block them. */

std::string Extractor::fn_type_key(const QualType type)
{
  if (type.isNull()) {
    return "";
  }
  const QualType canonical = ctx_.getCanonicalType(type);
  if (canonical->isDependentType() || !isa<FunctionProtoType>(canonical)) {
    return "";
  }
  return "FT@" + canonical.getAsString();
}

/** Slot of a parameter of a function type, declared when used. */
std::string Extractor::fn_type_param_slot(const QualType type,
                                          const unsigned index,
                                          const bool want_ref)
{
  const std::string fkey = fn_type_key(type);
  if (fkey.empty()) {
    return "";
  }
  const auto *proto = cast<FunctionProtoType>(ctx_.getCanonicalType(type));
  if (index >= proto->getNumParams()) {
    return "";
  }
  const QualType param = proto->getParamType(index);
  const bool const_cand = is_const_candidate_type(param);
  const bool ref_cand = is_ref_candidate_type(param) && ctx_.getLangOpts().CPlusPlus;
  if (want_ref ? !ref_cand : !const_cand) {
    return "";
  }
  const std::string key = fkey + "#" + std::to_string(index);
  /* No body of its own, like a pure virtual method. */
  fact({"S",
        key,
        "P",
        fkey,
        "",
        fkey,
        std::to_string(index),
        "",
        "0",
        std::string(const_cand ? "c" : "") + (ref_cand ? "r" : "") + "v",
        pointee_name(param),
        ""});
  return key;
}

/** Slot of an argument of a call through a function pointer. */
std::string Extractor::fn_type_call_slot(const CallExpr *ce, const unsigned arg, const bool want_ref)
{
  if (callee_of(ce) || isa<CXXOperatorCallExpr>(ce)) {
    return "";
  }
  QualType type = ce->getCallee()->IgnoreParenImpCasts()->getType();
  if (type->isPointerType()) {
    type = type->getPointeeType();
  }
  if (!type->isFunctionProtoType()) {
    return "";
  }
  return fn_type_param_slot(type, arg, want_ref);
}

/** Written function pointer type, like "int (*exec)(bContext *C, wmOperator *op)". */
void Extractor::fn_type_declaration(const FunctionProtoTypeLoc ftl)
{
  fn_type_locs_handled_.insert(ftl.getOpaqueData());
  for (unsigned i = 0; i < ftl.getNumParams(); i++) {
    const ParmVarDecl *pvd = ftl.getParam(i);
    if (pvd == nullptr) {
      continue;
    }
    const QualType type = pvd->getType();
    TypeLoc tl;
    if (const TypeSourceInfo *tsi = pvd->getTypeSourceInfo()) {
      tl = tsi->getTypeLoc();
    }
    /* The declaration location links function types that differ between
     * translation units, like a typedef depending on build options. */
    const std::string const_key = fn_type_param_slot(ftl.getType(), i, false);
    if (!const_key.empty()) {
      declare_location(const_key, pvd->getLocation());
      declare_pointee_const_edit(tl, const_key, pvd->getLocation());
    }
    const std::string ref_key = fn_type_param_slot(ftl.getType(), i, true);
    if (!ref_key.empty()) {
      if (ref_key != const_key) {
        declare_location(ref_key, pvd->getLocation());
      }
      pointer_to_reference_edit(tl, type, pvd->getLocation(), {"R:" + ref_key});
    }
  }
}

/**
 * Name of a field, variable or typedef with a function pointer type. Uses
 * of the name in inactive code, like assigning a callback on another
 * platform, are not analyzed.
 */
void Extractor::fn_type_name(QualType type, const NamedDecl *decl)
{
  if (type->isPointerType()) {
    type = type->getPointeeType();
  }
  const std::string fkey = fn_type_key(type);
  if (fkey.empty()) {
    return;
  }
  const auto *rd = dyn_cast<RecordDecl>(decl->getDeclContext());
  fact({"FTN",
        fkey,
        decl->getNameAsString(),
        rd ? rd->getNameAsString() : "",
        loc_str(decl->getLocation())});
}

bool Extractor::VisitPointerTypeLoc(PointerTypeLoc ptl)
{
  const TypeLoc pointee = ptl.getPointeeLoc().IgnoreParens();
  if (auto ftl = pointee.getAs<FunctionProtoTypeLoc>()) {
    fn_type_declaration(ftl);
  }
  else if (auto ttl = pointee.getAs<TypedefTypeLoc>()) {
    fn_type_locs_handled_.insert(ttl.getOpaqueData());
  }
  return true;
}

bool Extractor::VisitTypedefNameDecl(TypedefNameDecl *td)
{
  if (const TypeSourceInfo *tsi = td->getTypeSourceInfo()) {
    if (auto ftl = tsi->getTypeLoc().IgnoreParens().getAs<FunctionProtoTypeLoc>()) {
      fn_type_declaration(ftl);
    }
  }
  fn_type_name(td->getUnderlyingType(), td);
  return true;
}

bool Extractor::VisitFieldDecl(FieldDecl *fd)
{
  fn_type_name(fd->getType(), fd);
  return true;
}

/** Function types used other than as a function pointer, like std::function<void(T *)>. */
bool Extractor::VisitFunctionProtoTypeLoc(FunctionProtoTypeLoc ftl)
{
  if (fn_type_locs_handled_.count(ftl.getOpaqueData())) {
    return true;
  }
  const std::string fkey = fn_type_key(ftl.getType());
  if (!fkey.empty()) {
    fact({"FB", fkey, "function type used other than as pointer", loc_str(ftl.getBeginLoc())});
  }
  return true;
}

/** Function pointer types as template arguments, which instantiations may call. */
bool Extractor::VisitTemplateSpecializationTypeLoc(TemplateSpecializationTypeLoc tl)
{
  for (const TemplateArgument &arg : tl.getTypePtr()->template_arguments()) {
    if (arg.getKind() != TemplateArgument::Type) {
      continue;
    }
    QualType type = arg.getAsType();
    if (type->isPointerType()) {
      type = type->getPointeeType();
    }
    const std::string fkey = fn_type_key(type);
    if (!fkey.empty()) {
      fact({"FB", fkey, "function pointer type as template argument", loc_str(tl.getBeginLoc())});
    }
  }
  return true;
}

bool Extractor::VisitTypedefTypeLoc(TypedefTypeLoc tl)
{
  if (!tl.getType()->isFunctionType() || fn_type_locs_handled_.count(tl.getOpaqueData())) {
    return true;
  }
  const std::string fkey = fn_type_key(tl.getType());
  if (!fkey.empty()) {
    fact({"FB", fkey, "function type used other than as pointer", loc_str(tl.getBeginLoc())});
  }
  return true;
}

/**
 * Function converted to a function pointer. Its parameters are decided
 * together with those of the function pointer type, when the pointer is only
 * stored, compared or passed as that type. Otherwise the signature stays.
 */
void Extractor::function_address(const DeclRefExpr *dre, const FunctionDecl *fd)
{
  const FunctionDecl *sf = slot_function(fd);
  const std::string fkey = function_key(fd);
  const SourceLocation loc = dre->getLocation();
  auto taken = [&]() {
    fact({"FB", fkey, "address taken", loc_str(loc)});
    const std::string ft = fn_type_key(fd->getType());
    if (!ft.empty()) {
      fact({"FB", ft, "function address taken in unknown context", loc_str(loc)});
    }
  };

  const auto *md = dyn_cast<CXXMethodDecl>(fd);
  if ((md && !md->isStatic()) || fd->isVariadic()) {
    taken();
    return;
  }

  /* The pointer value, through decay and "&". */
  const Expr *cur = dre;
  const Stmt *p = parent_stmt(cur);
  while (p && (isa<ParenExpr>(p) || isa<ImplicitCastExpr>(p) ||
               (isa<UnaryOperator>(p) && cast<UnaryOperator>(p)->getOpcode() == UO_AddrOf) ||
               isa<ConditionalOperator>(p)))
  {
    if (const auto *co = dyn_cast<ConditionalOperator>(p)) {
      if (co->getCond() == cur) {
        break;
      }
    }
    if (const auto *ice = dyn_cast<ImplicitCastExpr>(p)) {
      if (ice->getCastKind() != CK_FunctionToPointerDecay && ice->getCastKind() != CK_NoOp &&
          ice->getCastKind() != CK_LValueToRValue)
      {
        break;
      }
    }
    cur = cast<Expr>(p);
    p = parent_stmt(cur);
  }
  QualType type = cur->getType();
  if (type->isPointerType()) {
    type = type->getPointeeType();
  }
  else if (!isa_and_nonnull<InitListExpr>(p)) {
    /* Without decay only in the syntactic form of initializer lists. */
    type = QualType();
  }
  if (type.isNull() || !type->isFunctionProtoType()) {
    taken();
    return;
  }
  if (!ctx_.hasSameType(type, fd->getType())) {
    taken();
    return;
  }

  /* Uses of the pointer that keep its type. */
  bool known = false;
  const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(cur)));
  if (p == nullptr) {
    known = pnode.get<VarDecl>() || pnode.get<FieldDecl>() || pnode.get<CXXCtorInitializer>() ||
            pnode.get<CXXConstructorDecl>();
    if (const auto *vd = pnode.get<VarDecl>()) {
      known &= !vd->getType()->getContainedAutoType();
    }
  }
  else if (const auto *bo = dyn_cast<BinaryOperator>(p)) {
    known = bo->getOpcode() == BO_Assign || bo->isEqualityOp();
  }
  else if (isa<InitListExpr>(p) || isa<ReturnStmt>(p)) {
    known = true;
  }
  else if (const auto *ce = dyn_cast<CallExpr>(p)) {
    /* Not a deduced template parameter, whose instantiation is not analyzed. */
    const FunctionDecl *callee = callee_of(ce);
    for (unsigned i = 0; i < ce->getNumArgs(); i++) {
      if (ce->getArg(i) != cur) {
        continue;
      }
      if (callee == nullptr) {
        known = ce->getCallee() != cur;
        break;
      }
      const unsigned offset = (isa<CXXOperatorCallExpr>(ce) && isa<CXXMethodDecl>(callee)) ? 1 : 0;
      const FunctionDecl *pattern = slot_function(callee);
      known = i >= offset && i - offset < pattern->getNumParams() &&
              !pattern->getParamDecl(i - offset)->getType()->isDependentType();
    }
  }
  else if (const auto *cce = dyn_cast<CXXConstructExpr>(p)) {
    const FunctionDecl *pattern = slot_function(called_constructor(cce));
    for (unsigned i = 0; i < cce->getNumArgs(); i++) {
      if (cce->getArg(i) == cur) {
        known = i < pattern->getNumParams() &&
                !pattern->getParamDecl(i)->getType()->isDependentType();
      }
    }
  }
  const std::string ft = fn_type_key(type);
  if (!known || ft.empty()) {
    taken();
    return;
  }

  /* Decided together with the function pointer type. */
  for (unsigned i = 0; i < sf->getNumParams(); i++) {
    for (const bool want_ref : {false, true}) {
      const std::string slot = fn_type_param_slot(type, i, want_ref);
      if (!slot.empty()) {
        fact({"G", param_key(sf, i), slot});
      }
    }
  }
  const std::string ret = return_slot(sf);
  if (!ret.empty()) {
    block_ref(ret, "address taken", loc);
  }
}

/**
 * Function pointers passed to a deduced template parameter, like
 * std::sort(begin, end, compare): calls through it in the instantiation are
 * not analyzed.
 */
void Extractor::fn_type_template_args(const FunctionDecl *callee,
                                      const unsigned num_args,
                                      const Expr *const *args)
{
  const FunctionDecl *pattern = slot_function(callee);
  for (unsigned i = 0; i < num_args; i++) {
    QualType type = args[i]->getType();
    if (type->isPointerType()) {
      type = type->getPointeeType();
    }
    if (!type->isFunctionProtoType()) {
      continue;
    }
    const bool dependent = i >= pattern->getNumParams() ||
                           pattern->getParamDecl(i)->getType()->isDependentType() ||
                           !is_slot_function(callee);
    const std::string fkey = fn_type_key(type);
    if (dependent && !fkey.empty()) {
      fact({"FB", fkey, "passed to template or external function", loc_str(args[i]->getExprLoc())});
    }
  }
}

/**
 * Initializer in a template, like "Base(state)" of a base class, resolves to a
 * constructor only in instantiations. Without instantiations, the arguments are
 * not edited for the constructor.
 */
bool Extractor::VisitParenListExpr(ParenListExpr *ple)
{
  const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(ple)));
  const CXXCtorInitializer *init = pnode.get<CXXCtorInitializer>();
  if (const auto *ctor = pnode.get<CXXConstructorDecl>()) {
    for (const CXXCtorInitializer *ctor_init : ctor->inits()) {
      if (ctor_init->getInit() == ple) {
        init = ctor_init;
      }
    }
  }
  QualType type;
  if (init && init->isBaseInitializer()) {
    type = QualType(init->getBaseClass(), 0);
  }
  else if (init && init->getAnyMember()) {
    type = init->getAnyMember()->getType();
  }
  else if (const auto *vd = pnode.get<VarDecl>()) {
    type = vd->getType();
  }
  const CXXRecordDecl *rd = type.isNull() ? nullptr : type->getAsCXXRecordDecl();
  if (rd == nullptr || !rd->hasDefinition()) {
    return true;
  }
  for (const CXXConstructorDecl *ctor : rd->ctors()) {
    for (unsigned i = 0; i < ctor->getNumParams(); i++) {
      const std::string slot = param_slot(ctor, i, true);
      if (!slot.empty()) {
        block_ref(slot, "constructed in template", ple->getExprLoc());
      }
    }
  }
  return true;
}

/** Call in a template resolved only in instantiations, like "geom->tag_update(scene)". */
static bool is_dependent_call(const CallExpr *ce)
{
  if (isa<CXXOperatorCallExpr>(ce) || ce->getDirectCallee()) {
    return false;
  }
  const Expr *callee = ce->getCallee()->IgnoreImplicit()->IgnoreParens();
  return isa<UnresolvedLookupExpr>(callee) || isa<UnresolvedMemberExpr>(callee) ||
         isa<CXXDependentScopeMemberExpr>(callee);
}

bool Extractor::VisitCallExpr(CallExpr *ce)
{
  const FunctionDecl *callee = callee_of(ce);
  if (callee == nullptr && is_dependent_call(ce)) {
    dependent_calls_[ce->getBeginLoc().getRawEncoding()] = ce;
    return true;
  }
  if (callee) {
    call_site(ce, callee);
    fn_type_template_args(callee, ce->getNumArgs(), ce->getArgs());
  }
  else if (!is_dependent_call(ce)) {
    /* Call through a function pointer. */
    for (unsigned i = 0; i < ce->getNumArgs(); i++) {
      const std::string slot = fn_type_call_slot(ce, i, true);
      if (!slot.empty()) {
        sink(ce->getArg(i), slot, ce->getCallee(), ce->getArgs(), ce->getNumArgs());
      }
    }
  }
  if (callee && !is_slot_function(callee) && !isa<CXXOperatorCallExpr>(ce)) {
    /* Arguments forwarded to a target function, like std::make_unique. */
    bool any = false;
    for (unsigned i = 0; i < ce->getNumArgs(); i++) {
      Forward forward;
      if (resolve_forward(callee, i, forward)) {
        forward_chain_.insert(forward.chain.begin(), forward.chain.end());
        any = true;
      }
    }
    if (any) {
      pattern_forward_calls_[ce->getBeginLoc().getRawEncoding()] = callee->getCanonicalDecl();
      call_args(callee, 0, ce->getNumArgs(), ce->getArgs(), ce->getCallee());
    }
    return true;
  }
  if (callee == nullptr) {
    return true;
  }
  pattern_calls_[ce->getBeginLoc().getRawEncoding()] = slot_function(callee);
  unsigned offset = 0;
  const auto *md = dyn_cast<CXXMethodDecl>(callee);
  if (isa<CXXOperatorCallExpr>(ce) && md && !md->isStatic()) {
    offset = 1;
  }
  call_args(callee, offset, ce->getNumArgs(), ce->getArgs(), ce->getCallee());

  const std::string ret = return_slot(callee);
  if (!ret.empty()) {
    call_return_use(ce, ret);
  }
  return true;
}

bool Extractor::VisitCXXConstructExpr(CXXConstructExpr *ce)
{
  const CXXConstructorDecl *ctor = called_constructor(ce);
  if (ctor) {
    fn_type_template_args(ctor, ce->getNumArgs(), ce->getArgs());
  }
  if (ctor == nullptr || !is_slot_function(ctor)) {
    return true;
  }
  pattern_calls_[ce->getBeginLoc().getRawEncoding()] = slot_function(ctor);
  call_args(ctor, 0, ce->getNumArgs(), ce->getArgs(), nullptr);
  return true;
}

/** std::forward(x) or std::move(x), returns x. */
static const Expr *forwarded_expr(const Expr *e)
{
  const auto *ce = dyn_cast<CallExpr>(e->IgnoreImplicit()->IgnoreParens());
  if (ce == nullptr || ce->getNumArgs() != 1) {
    return nullptr;
  }
  const FunctionDecl *fd = ce->getDirectCallee();
  if (fd == nullptr || !fd->isInStdNamespace() || !fd->getIdentifier() ||
      (fd->getName() != "forward" && fd->getName() != "move"))
  {
    return nullptr;
  }
  return ce->getArg(0)->IgnoreParenImpCasts();
}

/**
 * Argument of a function template instantiation outside the targets that is
 * only forwarded to a parameter of a target function, possibly through more
 * such functions. For example std::make_unique<T>(args...) to a constructor.
 */
bool Extractor::resolve_forward(const FunctionDecl *callee,
                                const unsigned index,
                                Forward &r_forward,
                                const int depth)
{
  const auto key = std::make_pair(callee->getCanonicalDecl(), index);
  if (auto it = forwards_.find(key); it != forwards_.end()) {
    if (it->second) {
      r_forward = *it->second;
    }
    return it->second.has_value();
  }
  /* Recursive templates are not forwarders. */
  forwards_[key] = std::nullopt;

  const FunctionDecl *def = nullptr;
  if (depth > 8 || !callee->isTemplateInstantiation() || !callee->hasBody(def) ||
      def == nullptr || index >= def->getNumParams())
  {
    return false;
  }
  const ParmVarDecl *param = def->getParamDecl(index);
  /* Forwarding reference to a pointer. */
  if (!param->getType()->isReferenceType() || !param->getType()->getPointeeType()->isPointerType())
  {
    return false;
  }

  /* All uses must be std::forward(param) passed to a call. */
  struct Visitor : public RecursiveASTVisitor<Visitor> {
    const ParmVarDecl *param;
    int uses = 0;
    std::vector<std::tuple<const Expr *, const FunctionDecl *, unsigned>> calls;

    void arg(const Expr *call, const FunctionDecl *fd, const Expr *const *args, unsigned num)
    {
      for (unsigned i = 0; i < num; i++) {
        const Expr *x = forwarded_expr(args[i]);
        const auto *dre = dyn_cast_or_null<DeclRefExpr>(x);
        if (dre && dre->getDecl() == param) {
          calls.emplace_back(call, fd, i);
        }
      }
    }
    bool VisitDeclRefExpr(DeclRefExpr *dre)
    {
      uses += dre->getDecl() == param;
      return true;
    }
    bool VisitCallExpr(CallExpr *ce)
    {
      if (!isa<CXXOperatorCallExpr>(ce)) {
        arg(ce, ce->getDirectCallee(), ce->getArgs(), ce->getNumArgs());
      }
      return true;
    }
    bool VisitCXXConstructExpr(CXXConstructExpr *ce)
    {
      arg(ce, called_constructor(ce), ce->getArgs(), ce->getNumArgs());
      return true;
    }
  } visitor;
  visitor.param = param;
  visitor.TraverseStmt(def->getBody());
  if (visitor.calls.empty() || int(visitor.calls.size()) != visitor.uses) {
    return false;
  }

  Forward result;
  for (const auto &[call, fd, i] : visitor.calls) {
    if (fd == nullptr) {
      return false;
    }
    Forward step;
    if (is_slot_function(fd)) {
      step.target = slot_function(fd);
      step.index = i;
    }
    else if (!resolve_forward(fd, i, step, depth + 1)) {
      return false;
    }
    if (result.target && (result.target != step.target || result.index != step.index)) {
      return false;
    }
    result.target = step.target;
    result.index = step.index;
    result.chain.push_back(call);
    result.chain.insert(result.chain.end(), step.chain.begin(), step.chain.end());
  }
  forwards_[key] = result;
  r_forward = result;
  return true;
}

void Extractor::scan_instantiations(TranslationUnitDecl *tu)
{
  /* Calls in instantiations that are dependent in the template, e.g. a
   * constructor called from std::vector::emplace_back. Their arguments can not
   * be edited for a single instantiation. */
  struct Visitor : public RecursiveASTVisitor<Visitor> {
    Extractor &ex;
    int depth = 0;

    explicit Visitor(Extractor &ex) : ex(ex) {}
    bool shouldVisitTemplateInstantiations() const
    {
      return true;
    }

    bool TraverseDecl(Decl *d)
    {
      const auto *fd = dyn_cast_or_null<FunctionDecl>(d);
      if (fd && ex.is_slot_function(fd)) {
        /* Explicit instantiations repeat the signature, which is not edited. */
        const TemplateSpecializationKind tsk = fd->getTemplateSpecializationKind();
        if (tsk == TSK_ExplicitInstantiationDeclaration ||
            tsk == TSK_ExplicitInstantiationDefinition)
        {
          ex.fact({"FB",
                   ex.function_key(fd),
                   "explicitly instantiated",
                   ex.loc_str(fd->getPointOfInstantiation().isValid() ?
                                  fd->getPointOfInstantiation() :
                                  fd->getLocation())});
        }
      }
      const bool instantiation = fd && fd->isTemplateInstantiation();
      if (instantiation && ex.is_slot_function(fd)) {
        /* "const T *" can't be deduced from a function pointer. */
        for (unsigned i = 0; i < fd->getNumParams(); i++) {
          const QualType type = fd->getParamDecl(i)->getType();
          if (type->isPointerType() && type->getPointeeType()->isFunctionType()) {
            ex.fact({"CB",
                     ex.param_key(fd, i),
                     "function pointer in instantiation",
                     ex.loc_str(fd->getPointOfInstantiation())});
          }
        }
      }
      if (instantiation && fd->doesThisDeclarationHaveABody()) {
        if (const FunctionDecl *pattern = fd->getTemplateInstantiationPattern()) {
          ex.fact({"DI", ex.pattern_key(pattern)});
        }
      }
      depth += instantiation;
      const bool result = RecursiveASTVisitor<Visitor>::TraverseDecl(d);
      depth -= instantiation;
      return result;
    }

    void call(const FunctionDecl *callee, const Expr *e)
    {
      if (depth == 0 || callee == nullptr || ex.forward_chain_.count(e)) {
        return;
      }
      auto dc = ex.dependent_calls_.find(e->getBeginLoc().getRawEncoding());
      if (dc != ex.dependent_calls_.end()) {
        /* Instantiation of a dependent call in a template: record the callee
         * parameters per argument, the template arguments are edited for all. */
        const CallExpr *pattern = dc->second;
        const auto *ce = dyn_cast<CallExpr>(e);
        if (ce && !isa<CXXOperatorCallExpr>(ce) && ex.is_slot_function(callee) &&
            ce->getNumArgs() >= pattern->getNumArgs())
        {
          for (unsigned i = 0; i < pattern->getNumArgs(); i++) {
            ex.dependent_call_slots_[{pattern, i}].insert(ex.param_slot(callee, i, true));
          }
          const std::string ret = ex.return_slot(slot_function(callee));
          if (!ret.empty()) {
            ex.block_ref(ret, "called from template instantiation", e->getBeginLoc());
          }
          return;
        }
        ex.dependent_calls_blocked_.insert(pattern);
      }
      if (!ex.is_slot_function(callee)) {
        /* Forwarding function called from an instantiation, its arguments
         * can't be edited for the targets. */
        auto it = ex.pattern_forward_calls_.find(e->getBeginLoc().getRawEncoding());
        if (it != ex.pattern_forward_calls_.end() && it->second == callee->getCanonicalDecl()) {
          return;
        }
        for (unsigned i = 0; i < callee->getNumParams(); i++) {
          Forward forward;
          if (ex.resolve_forward(callee, i, forward)) {
            block(forward.target, e);
          }
        }
        return;
      }
      const FunctionDecl *sf = slot_function(callee);
      auto it = ex.pattern_calls_.find(e->getBeginLoc().getRawEncoding());
      if (it != ex.pattern_calls_.end()) {
        if (it->second == sf) {
          return;
        }
        /* Resolved differently in the template, e.g. through ADL. */
        block(it->second, e);
      }
      block(sf, e);
    }

    void block(const FunctionDecl *sf, const Expr *e)
    {
      for (unsigned i = 0; i < sf->getNumParams(); i++) {
        const std::string slot = ex.param_slot(sf, i, true);
        if (!slot.empty()) {
          ex.block_ref(slot, "called from template instantiation", e->getBeginLoc());
        }
      }
      const std::string ret = ex.return_slot(sf);
      if (!ret.empty()) {
        ex.block_ref(ret, "called from template instantiation", e->getBeginLoc());
      }
    }

    bool VisitCallExpr(CallExpr *ce)
    {
      call(ce->getDirectCallee(), ce);
      return true;
    }
    bool VisitCXXMethodDecl(CXXMethodDecl *md)
    {
      /* Overrides through a dependent base are only known in instantiations,
       * link them to the overridden methods. */
      if (!in_instantiation(md) || !ex.is_slot_function(md)) {
        return true;
      }
      for (const CXXMethodDecl *overridden : md->overridden_methods()) {
        if (!ex.is_slot_function(overridden)) {
          continue;
        }
        for (unsigned i = 0; i < md->getNumParams() && i < overridden->getNumParams(); i++) {
          ex.fact({"G", ex.param_key(md, i), ex.param_key(overridden, i)});
        }
        ex.fact({"G", ex.return_key(md), ex.return_key(overridden)});
        ex.fact({"G", ex.function_key(md) + "#this", ex.function_key(overridden) + "#this"});
      }
      return true;
    }
    bool VisitCXXConstructExpr(CXXConstructExpr *ce)
    {
      call(called_constructor(ce), ce);
      return true;
    }
    bool VisitDeclRefExpr(DeclRefExpr *dre)
    {
      const auto *fd = dyn_cast<FunctionDecl>(dre->getDecl());
      if (depth > 0 && fd && ex.is_slot_function(fd) && !ex.in_callee_position(dre)) {
        ex.fact({"FB", ex.function_key(fd), "address taken", ex.loc_str(dre->getLocation())});
        const std::string ft = ex.fn_type_key(fd->getType());
        if (!ft.empty()) {
          ex.fact({"FB",
                   ft,
                   "function address taken in template instantiation",
                   ex.loc_str(dre->getLocation())});
        }
      }
      return true;
    }
  } visitor(*this);
  visitor.TraverseDecl(tu);
  finish_dependent_calls();
}

std::string Extractor::dependent_call_key(const CallExpr *ce, const unsigned index)
{
  return "DC@" + loc_str(ce->getBeginLoc()) + "#" + std::to_string(index);
}

/**
 * Edit arguments of dependent calls in templates. Other translation units may
 * not instantiate the template, so the solver decides globally whether the
 * argument is delegated to the callee slots, with the D: literal.
 */
void Extractor::finish_dependent_calls()
{
  for (const auto &[call, slots] : dependent_call_slots_) {
    const auto [ce, index] = call;
    const std::string key = dependent_call_key(ce, index);
    if (dependent_calls_blocked_.count(ce) || slots.count("")) {
      fact({"DCB", key});
      for (const std::string &slot : slots) {
        if (!slot.empty()) {
          block_ref(slot, "called from template instantiation", ce->getBeginLoc());
        }
      }
      continue;
    }
    fact({"DCI", key});
    const std::string &first = *slots.begin();
    for (const std::string &slot : slots) {
      fact({"G", first, slot});
      fact({"DCS", key, slot, loc_str(ce->getBeginLoc())});
    }
    extra_edit_lits_ = {"D:" + key};
    sink(ce->getArg(index), first);
    extra_edit_lits_.clear();
  }
  for (const CallExpr *ce : dependent_calls_blocked_) {
    for (unsigned i = 0; i < ce->getNumArgs(); i++) {
      fact({"DCB", dependent_call_key(ce, i)});
    }
  }

  /* Variables keep pointers for the callee, unless delegated. */
  for (const auto &[ce, index, dre, key] : dependent_call_vars_) {
    insert_before(dre, "&", {"R:" + key, "!D:" + dependent_call_key(ce, index)});
  }
}

/**
 * Slots that pointer arguments and the return value of a call bind to. The same
 * call text can call different functions in other translation units, like a
 * CPU and GPU implementation, which must then agree on references.
 */
void Extractor::call_site(const CallExpr *ce, const FunctionDecl *callee)
{
  std::string file;
  unsigned offset = 0;
  unsigned arg_offset = 0;
  const auto *md = dyn_cast<CXXMethodDecl>(callee);
  if (isa<CXXOperatorCallExpr>(ce) && md && !md->isStatic()) {
    arg_offset = 1;
  }
  const bool slots = is_slot_function(callee);
  for (unsigned i = arg_offset; i < ce->getNumArgs(); i++) {
    const unsigned index = i - arg_offset;
    if (index >= callee->getNumParams() ||
        !callee->getParamDecl(index)->getType()->isPointerType() ||
        !resolve_edit_loc(ce->getArg(i)->getBeginLoc(), false, file, offset))
    {
      continue;
    }
    fact({"CS",
          "A@" + file + ":" + std::to_string(offset),
          slots ? param_slot(callee, index, true) : ""});
  }
  if (callee->getReturnType()->isPointerType() &&
      resolve_edit_loc(ce->getBeginLoc(), false, file, offset))
  {
    fact({"CS", "R@" + file + ":" + std::to_string(offset), slots ? return_slot(callee) : ""});
  }
}

void Extractor::call_args(const FunctionDecl *callee,
                          unsigned arg_offset,
                          unsigned num_args,
                          const Expr *const *args,
                          const Expr *callee_expr)
{
  for (unsigned i = arg_offset; i < num_args; i++) {
    const std::string slot = param_slot(callee, i - arg_offset, true);
    if (!slot.empty()) {
      sink(args[i], slot, callee_expr, args, num_args);
    }
  }
}

bool Extractor::VisitReturnStmt(ReturnStmt *rs)
{
  const Expr *value = rs->getRetValue();
  if (value == nullptr) {
    return true;
  }
  const FunctionDecl *fd = enclosing_function(rs);
  if (fd == nullptr || is_lambda_function(fd) || !is_slot_function(fd) ||
      fd->isTemplateInstantiation())
  {
    return true;
  }
  const std::string ret = return_slot(fd);
  if (!ret.empty()) {
    sink(value, ret);
  }
  return true;
}

bool Extractor::VisitBinaryOperator(BinaryOperator *bo)
{
  if (bo->getOpcode() != BO_Assign) {
    return true;
  }
  if (const auto *me = dyn_cast<MemberExpr>(bo->getLHS()->IgnoreParenImpCasts())) {
    if (const auto *field = dyn_cast<FieldDecl>(me->getMemberDecl())) {
      const std::string key = field_slot(field);
      if (!key.empty()) {
        flow(key, bo->getRHS(), bo->getOperatorLoc());
      }
    }
    return true;
  }
  const auto *dre = dyn_cast<DeclRefExpr>(bo->getLHS()->IgnoreParenImpCasts());
  if (dre == nullptr) {
    return true;
  }
  const auto *vd = dyn_cast<VarDecl>(dre->getDecl());
  if (vd == nullptr) {
    return true;
  }
  const VarInfo &vi = var_info(vd);
  if (vi.tracked && vi.is_pointer) {
    flow(vi.key, bo->getRHS(), bo->getOperatorLoc());
  }
  return true;
}

/** Expression of lambda type converted to a function pointer, #r_top is the outermost wrapper. */
bool Extractor::converted_to_function_pointer(const Expr *e, const Expr *&r_top)
{
  const Stmt *cur = e;
  r_top = e;
  bool to_function_pointer = false;
  for (int depth = 0; depth < 10; depth++) {
    const Stmt *p = parent_stmt(cur);
    if (p == nullptr) {
      break;
    }
    if (const auto *me = dyn_cast<MemberExpr>(p)) {
      to_function_pointer = isa<CXXConversionDecl>(me->getMemberDecl());
      break;
    }
    /* Aggregate initialization, the conversion is in the semantic form. */
    if (const auto *ile = dyn_cast<InitListExpr>(p)) {
      const InitListExpr *semantic = ile->isSemanticForm() ? ile : ile->getSemanticForm();
      for (unsigned i = 0; semantic && i < semantic->getNumInits(); i++) {
        const Expr *init = semantic->getInit(i);
        if (init && init->getBeginLoc() == e->getBeginLoc() && init->getType()->isPointerType()) {
          to_function_pointer = true;
        }
      }
      if (to_function_pointer) {
        break;
      }
    }
    /* Use resolved in template instantiations, like "ot->exec = [](...) {...};". */
    if (const auto *pe = dyn_cast<Expr>(p); pe && pe->isTypeDependent() && !isa<ParenExpr>(p)) {
      to_function_pointer = true;
      break;
    }
    if (!isa<ImplicitCastExpr>(p) && !isa<MaterializeTemporaryExpr>(p) &&
        !isa<CXXBindTemporaryExpr>(p) && !isa<ParenExpr>(p))
    {
      break;
    }
    cur = p;
    r_top = cast<Expr>(p);
  }
  return to_function_pointer;
}

bool Extractor::VisitLambdaExpr(LambdaExpr *le)
{
  /* The type of the call operator is not a function pointer type. */
  if (const TypeSourceInfo *tsi = le->getCallOperator()->getTypeSourceInfo()) {
    TypeLoc tl = tsi->getTypeLoc();
    while (!tl.isNull()) {
      fn_type_locs_handled_.insert(tl.getOpaqueData());
      if (tl.getAs<FunctionProtoTypeLoc>()) {
        break;
      }
      tl = tl.getNextTypeLoc();
    }
  }

  /* Copy captures of a pointer that becomes a reference would copy the
   * object, capture by reference instead. */
  for (const LambdaCapture &capture : le->captures()) {
    if (!capture.capturesVariable() || capture.getCaptureKind() != LCK_ByCopy) {
      continue;
    }
    const auto *vd = dyn_cast<VarDecl>(capture.getCapturedVar());
    if (vd == nullptr) {
      continue;
    }
    const VarInfo &vi = var_info(vd);
    if (!vi.tracked || !vi.ref_candidate) {
      continue;
    }
    if (capture.isImplicit()) {
      edit(le->getIntroducerRange().getEnd(), 0, ", &" + vi.name, {"R:" + vi.key});
    }
    else if (le->getCaptureDefault() == LCD_ByRef) {
      /* "[&, p]" becomes "[&]", "&p" is not allowed with a "&" default. */
      const SourceLocation loc = capture.getLocation();
      const auto [fid, offset] = sm_.getDecomposedLoc(sm_.getSpellingLoc(loc));
      const StringRef buffer = sm_.getBufferData(fid);
      size_t comma = offset;
      while (comma > 0 && isspace(buffer[comma - 1])) {
        comma--;
      }
      if (loc.isFileID() && comma > 0 && buffer[comma - 1] == ',') {
        comma--;
        edit(loc.getLocWithOffset(int(comma) - int(offset)),
             unsigned(offset - comma + vi.name.size()),
             "",
             {"R:" + vi.key});
      }
      else {
        block_ref(vi.key, "captured by copy in macro", loc);
      }
    }
    else {
      edit(capture.getLocation(), 0, "&", {"R:" + vi.key});
    }
  }

  /* Lambda converted to a function pointer must keep its signature. */
  const Expr *top = le;
  bool to_function_pointer = converted_to_function_pointer(le, top);

  /* Lambda stored in a variable, like "auto fn = [](...) {...}; set_callback(fn);". */
  if (!to_function_pointer) {
    const auto *vd = parent(DynTypedNode::create(*static_cast<const Stmt *>(top))).get<VarDecl>();
    const auto *fd = vd ? dyn_cast_or_null<FunctionDecl>(vd->getParentFunctionOrMethod()) : nullptr;
    if (fd && fd->hasBody()) {
      struct Finder : public RecursiveASTVisitor<Finder> {
        const VarDecl *vd;
        std::vector<const DeclRefExpr *> found;
        bool VisitDeclRefExpr(DeclRefExpr *dre)
        {
          if (dre->getDecl() == vd) {
            found.push_back(dre);
          }
          return true;
        }
      } finder;
      finder.vd = vd;
      finder.TraverseStmt(fd->getBody());
      for (const DeclRefExpr *dre : finder.found) {
        const Expr *unused = nullptr;
        to_function_pointer |= converted_to_function_pointer(dre, unused);
      }
    }
  }
  if (to_function_pointer) {
    /* The function pointer type, without "const" of the call operator. */
    std::set<std::string> fts;
    if (const auto *proto = le->getCallOperator()->getType()->getAs<FunctionProtoType>()) {
      fts.insert(fn_type_key(ctx_.getFunctionType(
          proto->getReturnType(), proto->getParamTypes(), FunctionProtoType::ExtProtoInfo())));
    }
    /* In templates the return type is not deduced yet, use the type it is
     * converted to, like the parameter of a call. */
    const Stmt *p = parent_stmt(top);
    QualType target;
    if (const auto *ce = dyn_cast_or_null<CallExpr>(p)) {
      const FunctionDecl *callee = callee_of(ce);
      for (unsigned i = 0; callee && i < ce->getNumArgs() && i < callee->getNumParams(); i++) {
        if (ce->getArg(i) == top) {
          target = callee->getParamDecl(i)->getType();
        }
      }
    }
    else if (const auto *bo = dyn_cast_or_null<BinaryOperator>(p)) {
      target = bo->getLHS()->getType();
    }
    else if (const auto *vd = parent(DynTypedNode::create(*static_cast<const Stmt *>(top)))
                                  .get<VarDecl>())
    {
      target = vd->getType();
    }
    if (!target.isNull() && target->isPointerType()) {
      fts.insert(fn_type_key(target->getPointeeType()));
    }
    for (const std::string &ft : fts) {
      if (!ft.empty()) {
        fact({"FB", ft, "lambda converted to function pointer", loc_str(le->getBeginLoc())});
      }
    }
    for (const ParmVarDecl *pvd : le->getCallOperator()->parameters()) {
      const VarInfo &vi = var_info(pvd);
      if (vi.tracked) {
        block_const(vi.key, "lambda converted to function pointer", le->getBeginLoc());
      }
    }
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** Const analysis.
 *
 * Follow an expression upwards through the AST. At Level::Ptr the expression
 * is a pointer whose pointee would become const, at Level::Obj it is an lvalue
 * of the object that would become const.
 *
 * Const is deep: data reached through pointer and reference members, or
 * returned as non-const by const methods, counts as part of the object. */

void Extractor::const_use(const DeclRefExpr *dre, const VarInfo &vi)
{
  const Level level = dre->getDecl()->getType()->isPointerType() ? Level::Ptr : Level::Obj;
  const_use_expr(dre, level, vi.key);
}

/** Analyze an expression whose pointee would become const, record facts for the slot. */
void Extractor::const_use_expr(const Expr *e, Level level, const std::string &key)
{
  extra_const_results_.clear();
  const auto *dre = dyn_cast<DeclRefExpr>(e);
  walk_origin_ = dre ? dre->getDecl() : nullptr;
  std::vector<ConstResult> results = {const_walk(e, level, 0)};
  results.insert(results.end(), extra_const_results_.begin(), extra_const_results_.end());
  for (const ConstResult &result : results) {
    if (result.kind == ConstResult::Block) {
      block_const(key, result.text, result.loc.isValid() ? result.loc : e->getExprLoc());
    }
    else if (result.kind == ConstResult::Dep && result.text != key) {
      fact({"CD", key, result.text, loc_str(e->getExprLoc())});
    }
  }
}

Extractor::ConstResult Extractor::const_param_use(const FunctionDecl *callee,
                                                  unsigned param,
                                                  Level level,
                                                  SourceLocation loc)
{
  ConstResult block{ConstResult::Block, "", loc};
  if (param >= callee->getNumParams()) {
    /* Variadic: only printf style functions are known to read pointers, scanf
     * writes through them. */
    if (level == Level::Ptr) {
      bool printf_like = false;
      for (const FormatAttr *attr : callee->specific_attrs<FormatAttr>()) {
        const StringRef type = attr->getType()->getName();
        printf_like |= type.contains("printf");
      }
      if (!printf_like) {
        block.text = "passed to variadic function " + callee->getNameAsString();
        return block;
      }
    }
    return {};
  }
  const std::string name = callee->getNameAsString();

  /* Template parameters deduced from a const argument change. Analyze the
   * instantiated body as if the argument was const. */
  const QualType type = callee->getParamDecl(param)->getType();
  const TemplateParamSet deduced = deduced_params(callee, int(param));
  if (!deduced.empty()) {
    /* Another type may select another specialization. */
    for (const FunctionDecl *spec : callee->getPrimaryTemplate()->specializations()) {
      if (spec->getTemplateSpecializationKind() == TSK_ExplicitSpecialization) {
        block.text = "passed to explicitly specialized template " + name;
        return block;
      }
    }
    if (level == Level::Obj && !type->isReferenceType()) {
      return {}; /* Copy. */
    }
    if (level == Level::Obj && type->isLValueReferenceType() &&
        type->getPointeeType().isConstQualified())
    {
      return {};
    }
    /* Deduction from other arguments could conflict, unless they come from
     * the same variable, e.g. std::find(v, v + n, x). */
    auto shared = [&](const int other) {
      for (const auto &p : deduced_params(callee, other)) {
        if (deduced.count(p)) {
          return true;
        }
      }
      return false;
    };
    for (unsigned j = 0; j < callee->getNumParams(); j++) {
      if (j == param || !shared(int(j))) {
        continue;
      }
      const Expr *arg = (current_call_args_ && j < current_call_num_args_) ?
                            current_call_args_[j] :
                            nullptr;
      if (arg && walk_origin_ && derives_from(arg, walk_origin_)) {
        continue;
      }
      /* Another variable, it must become const too. */
      const VarDecl *other = arg ? origin_var(arg) : nullptr;
      std::string other_key;
      if (other) {
        const VarInfo &vi = var_info(other);
        if (vi.tracked && vi.const_candidate) {
          other_key = vi.key;
        }
        else if (in_instantiation(other)) {
          if (const auto *fd = dyn_cast_or_null<FunctionDecl>(other->getParentFunctionOrMethod())) {
            other_key = hypothetical_slot(fd, other);
          }
        }
      }
      if (other_key.empty()) {
        block.text = "passed to template " + name + " with type shared by other parameters";
        return block;
      }
      extra_const_results_.push_back({ConstResult::Dep, other_key, loc});
    }
    if (shared(-1)) {
      /* Returning the argument type unchanged, like std::find: the result is
       * a pointer to the same data, follow it. Otherwise the return type
       * could change in other ways. */
      const FunctionDecl *pattern = callee->getPrimaryTemplate()->getTemplatedDecl();
      const QualType pattern_return = pattern->getReturnType();
      const bool same = param < pattern->getNumParams() &&
                        !pattern->getParamDecl(param)->isParameterPack() &&
                        ctx_.hasSameType(pattern_return, pattern->getParamDecl(param)->getType()) &&
                        !pattern_return->isReferenceType();
      if (!same) {
        block.text = "passed to template " + name + " with type used in return type";
        return block;
      }
      continue_with_call_ = true;
    }
    const FunctionDecl *def = nullptr;
    if (!callee->hasBody(def) || def == nullptr) {
      block.text = "passed to template " + name + " without instantiated body";
      return block;
    }
    return {ConstResult::Dep, hypothetical_slot(def, def->getParamDecl(param)), loc};
  }

  if (type->isDependentType()) {
    /* Template called with explicit template arguments, see callee_of(). */
    block.text = "passed to " + name + " with dependent parameter type";
    return block;
  }
  if (level == Level::Ptr) {
    if (type->isPointerType()) {
      if (type->getPointeeType().isConstQualified()) {
        return {};
      }
      const std::string slot = param_slot(callee, param, false);
      if (!slot.empty()) {
        return {ConstResult::Dep, slot, loc};
      }
      block.text = "passed as non-const pointer to " + name;
      return block;
    }
    if (type->isReferenceType()) {
      block.text = "passed by reference to pointer to " + name;
      return block;
    }
    if (type->isBooleanType() || type->isIntegerType()) {
      return {};
    }
    block.text = "passed to " + name;
    return block;
  }

  if (type->isLValueReferenceType()) {
    if (type->getPointeeType().isConstQualified()) {
      return {};
    }
    const std::string slot = param_slot(callee, param, false);
    if (!slot.empty()) {
      return {ConstResult::Dep, slot, loc};
    }
    block.text = "passed as non-const reference to " + name;
    return block;
  }
  if (type->isRValueReferenceType()) {
    block.text = "passed as rvalue reference to " + name;
    return block;
  }
  return {}; /* By value. */
}

/** Method call on a const object: the method must be const, or have a const overload. */
Extractor::ConstResult Extractor::const_method(const CXXMethodDecl *md,
                                               const Expr *call,
                                               const Expr *&r_next,
                                               Level &r_level)
{
  r_next = nullptr;
  if (md->isConst()) {
    /* Pointers and references to non-const data returned by const methods,
     * e.g. unique_ptr::get(), are part of the object too. */
    const QualType rt = md->getReturnType();
    if (rt->isPointerType() && !rt->getPointeeType().isConstQualified()) {
      r_next = call;
      r_level = Level::Ptr;
      return {};
    }
    if (rt->isLValueReferenceType() && !rt->getPointeeType().isConstQualified()) {
      r_next = call;
      r_level = Level::Obj;
      return {};
    }
    /* Const pointer to non-const data, like "T *const &" of Span<T *>::operator[]. */
    if ((rt->isLValueReferenceType() || rt->isPointerType()) &&
        rt->getPointeeType()->isPointerType() &&
        !rt->getPointeeType()->getPointeeType().isConstQualified())
    {
      r_next = call;
      r_level = rt->isPointerType() ? Level::Ptr : Level::Obj;
      return {};
    }
  }
  if (md->isStatic() || md->isConst() || isa<CXXDestructorDecl>(md)) {
    return {};
  }
  const SourceLocation loc = call->getExprLoc();
  if (const CXXMethodDecl *other = const_overload(md)) {
    /* The const overload is used instead, follow its result. */
    const QualType rt = other->getReturnType();
    const QualType md_rt = md->getReturnType();
    if (rt->isPointerType() != md_rt->isPointerType() ||
        rt->isReferenceType() != md_rt->isReferenceType())
    {
      return {ConstResult::Block,
              "const overload of " + md->getNameAsString() + " returns different type",
              call->getExprLoc()};
    }
    if (rt->isLValueReferenceType() && rt->getPointeeType().isConstQualified()) {
      r_next = call;
      r_level = Level::Obj;
      return {};
    }
    if (rt->isPointerType() && rt->getPointeeType().isConstQualified()) {
      r_next = call;
      r_level = Level::Ptr;
      return {};
    }
    if (!rt->isReferenceType() && !rt->isPointerType() &&
        ctx_.hasSameType(rt, md->getReturnType()))
    {
      return {}; /* Same value type, e.g. size(). */
    }
    return {ConstResult::Block,
            "const overload of " + md->getNameAsString() + " returns different type",
            loc};
  }
  /* The method itself may become const. */
  const std::string slot = this_slot(md);
  if (!slot.empty()) {
    return {ConstResult::Dep, slot, loc};
  }
  return {ConstResult::Block, "calls non-const method " + md->getNameAsString(), loc};
}

/**
 * Template parameters of a function template specialization that appear in
 * the type of a parameter (or the return type for index -1) and are deduced,
 * as (template, index, pack element). Uses the template pattern, since
 * reference collapsing loses this in the instantiated types.
 */
Extractor::TemplateParamSet Extractor::deduced_params(const FunctionDecl *callee, int index)
{
  TemplateParamSet result;
  const FunctionTemplateDecl *ftd = callee->getPrimaryTemplate();
  if (ftd == nullptr) {
    return result;
  }
  const FunctionDecl *pattern = ftd->getTemplatedDecl();
  unsigned explicit_count = 0;
  if (const ASTTemplateArgumentListInfo *args = callee->getTemplateSpecializationArgsAsWritten())
  {
    explicit_count = args->NumTemplateArgs;
  }

  /* Map the argument to the pattern parameter, expanding a parameter pack. */
  QualType type;
  int pack_element = -1;
  if (index < 0) {
    type = pattern->getReturnType();
  }
  else {
    const int num_pattern = int(pattern->getNumParams());
    const int expansion = int(callee->getNumParams()) - num_pattern + 1;
    int pi = 0;
    int i = 0;
    for (; pi < num_pattern; pi++) {
      const bool pack = pattern->getParamDecl(pi)->isParameterPack();
      const int count = pack ? expansion : 1;
      if (index < i + count) {
        pack_element = pack ? index - i : -1;
        break;
      }
      i += count;
    }
    if (pi >= num_pattern) {
      return result;
    }
    type = pattern->getParamDecl(pi)->getType();
  }

  struct Visitor : public RecursiveASTVisitor<Visitor> {
    unsigned depth;
    unsigned explicit_count;
    int pack_element;
    const Decl *templ;
    TemplateParamSet &result;
    Visitor(unsigned depth,
            unsigned explicit_count,
            int pack_element,
            const Decl *templ,
            TemplateParamSet &result)
        : depth(depth),
          explicit_count(explicit_count),
          pack_element(pack_element),
          templ(templ),
          result(result)
    {
    }
    bool VisitTemplateTypeParmType(TemplateTypeParmType *t)
    {
      if (t->getDepth() == depth && t->getIndex() >= explicit_count) {
        result.insert({templ, t->getIndex(), t->isParameterPack() ? pack_element : -1});
      }
      return true;
    }
  } visitor(ftd->getTemplateParameters()->getDepth(),
            explicit_count,
            pack_element,
            ftd->getCanonicalDecl(),
            result);
  visitor.TraverseType(type);
  return result;
}

/** Variable a pointer expression is derived from, like "v" or "v + n". */
const VarDecl *origin_var(const Expr *e)
{
  e = e->IgnoreParenImpCasts();
  if (const auto *dre = dyn_cast<DeclRefExpr>(e)) {
    return dyn_cast<VarDecl>(dre->getDecl());
  }
  if (const auto *bo = dyn_cast<BinaryOperator>(e)) {
    if (bo->isAdditiveOp()) {
      return origin_var(bo->getLHS()->getType()->isPointerType() ? bo->getLHS() : bo->getRHS());
    }
  }
  if (const auto *uo = dyn_cast<UnaryOperator>(e)) {
    if (uo->isIncrementDecrementOp()) {
      return origin_var(uo->getSubExpr());
    }
  }
  return nullptr;
}

/** Expression is a pointer derived from the variable, like "v" or "v + n". */
bool derives_from(const Expr *e, const ValueDecl *decl)
{
  e = e->IgnoreParenImpCasts();
  if (const auto *dre = dyn_cast<DeclRefExpr>(e)) {
    return dre->getDecl() == decl;
  }
  if (const auto *bo = dyn_cast<BinaryOperator>(e)) {
    if (bo->isAdditiveOp()) {
      return derives_from(bo->getLHS()->getType()->isPointerType() ? bo->getLHS() : bo->getRHS(),
                          decl);
    }
  }
  if (const auto *uo = dyn_cast<UnaryOperator>(e)) {
    if (uo->isIncrementDecrementOp()) {
      return derives_from(uo->getSubExpr(), decl);
    }
  }
  return false;
}

/**
 * Conversion of an object in a template that is only resolved in
 * instantiations, like "return *this;" using a non-const conversion operator.
 */
static bool dependent_conversion(const Expr *e, const QualType to)
{
  const QualType from = e->getType();
  if (!from->isDependentType() && !to->isDependentType()) {
    return false;
  }
  return from.getCanonicalType().getUnqualifiedType() !=
         to.getNonReferenceType().getCanonicalType().getUnqualifiedType();
}

/** Type contains a template parameter substituted by instantiation. */
bool has_template_subst(QualType type)
{
  struct Visitor : public RecursiveASTVisitor<Visitor> {
    bool found = false;
    bool VisitSubstTemplateTypeParmType(SubstTemplateTypeParmType * /*t*/)
    {
      found = true;
      return false;
    }
  } visitor;
  visitor.TraverseType(type);
  return visitor.found;
}

/** Whether a declaration is inside a template instantiation. */
bool in_instantiation(const Decl *d)
{
  for (const DeclContext *dc = d->getDeclContext(); dc; dc = dc->getParent()) {
    if (const auto *fd = dyn_cast<FunctionDecl>(dc)) {
      if (fd->isTemplateInstantiation()) {
        return true;
      }
    }
    if (const auto *spec = dyn_cast<ClassTemplateSpecializationDecl>(dc)) {
      if (spec->getSpecializationKind() == TSK_ImplicitInstantiation) {
        return true;
      }
    }
  }
  return false;
}

/**
 * Slot analyzing a variable in a template instantiation as if its type was
 * const, for arguments whose deduced type would change. Has no edits.
 */
std::string Extractor::hypothetical_slot(const FunctionDecl *fd, const VarDecl *vd)
{
  auto it = hypothetical_keys_.find(vd);
  if (it != hypothetical_keys_.end()) {
    return it->second;
  }
  llvm::SmallString<256> usr;
  index::generateUSRForDecl(fd, usr);
  /* Parameters expanded from a pack share name and location, add the index. */
  const auto *pvd = dyn_cast<ParmVarDecl>(vd);
  const std::string key = "I@" + std::string(usr) + "@" + vd->getNameAsString() + "@" +
                          std::to_string(vd->getLocation().getRawEncoding()) +
                          (pvd ? "#" + std::to_string(pvd->getFunctionScopeIndex()) : "");
  hypothetical_keys_[vd] = key;
  hypothetical_queue_.push_back({fd, vd, key});
  return key;
}

void Extractor::process_hypothetical()
{
  /* Analysis may queue more slots, bounded for deep template code. */
  for (size_t i = 0; i < hypothetical_queue_.size() && i < 20000; i++) {
    const auto [fd, vd, key] = hypothetical_queue_[i];
    const SourceLocation loc = sm_.getExpansionLoc(vd->getLocation());
    fact({"S",
          key,
          "I",
          "",
          fd->getNameAsString(),
          fd->getQualifiedNameAsString(),
          vd->getNameAsString(),
          file_path(sm_.getFileID(loc)),
          std::to_string(sm_.getExpansionLineNumber(loc)),
          "c",
          "",
          ""});
    fact({"B", key});

    struct Finder : public RecursiveASTVisitor<Finder> {
      const VarDecl *vd;
      std::vector<const DeclRefExpr *> found;
      bool VisitDeclRefExpr(DeclRefExpr *dre)
      {
        if (dre->getDecl() == vd) {
          found.push_back(dre);
        }
        return true;
      }
    } finder;
    finder.vd = vd;
    finder.TraverseDecl(const_cast<FunctionDecl *>(fd));
    for (const DeclRefExpr *dre : finder.found) {
      const Level level = dre->getType()->isPointerType() ? Level::Ptr : Level::Obj;
      const_use_expr(dre, level, key);
    }
  }
}

/**
 * Const method with the same parameters, if any. With #similar, parameters
 * only differing in const or pointer versus reference match too, as they may
 * become the same.
 */
const CXXMethodDecl *Extractor::const_overload(const CXXMethodDecl *md, const bool similar)
{
  for (const NamedDecl *nd : md->getParent()->lookup(md->getDeclName())) {
    const auto *other = dyn_cast_or_null<CXXMethodDecl>(nd->getUnderlyingDecl()->getAsFunction());
    if (other == nullptr || other == md || !other->isConst() ||
        other->getNumParams() != md->getNumParams() ||
        other->getRefQualifier() != md->getRefQualifier())
    {
      continue;
    }
    bool same = true;
    for (unsigned i = 0; i < md->getNumParams(); i++) {
      /* Top level const of parameters is not part of the signature. */
      const QualType a = other->getParamDecl(i)->getType();
      const QualType b = md->getParamDecl(i)->getType();
      if (similar ? overload_type_key(a) != overload_type_key(b) :
                    ctx_.getCanonicalType(a).getUnqualifiedType() !=
                        ctx_.getCanonicalType(b).getUnqualifiedType())
      {
        same = false;
      }
    }
    if (same) {
      return other;
    }
  }
  return nullptr;
}

/** Slot for making a method const, empty if not possible. */
std::string Extractor::this_slot(const CXXMethodDecl *md)
{
  if (md == nullptr || !is_slot_function(md) || md->isStatic() || md->isConst() ||
      md->isVolatile() || isa<CXXConstructorDecl>(md) || isa<CXXDestructorDecl>(md))
  {
    return "";
  }
  return function_key(md) + "#this";
}

/** Uses of "this" in a method that may become const. */
/** Method being traversed, "this" in lambdas refers to it too. */
const CXXMethodDecl *Extractor::current_method()
{
  return function_stack_.empty() ? nullptr : dyn_cast<CXXMethodDecl>(function_stack_.back());
}

/** Identifies a template pattern, shared by declarations and instantiations. */
std::string Extractor::pattern_key(const FunctionDecl *fd)
{
  return loc_str(fd->getCanonicalDecl()->getLocation());
}

/**
 * Templated function containing the expression, empty if none. Also empty in
 * lambdas, as instantiations of generic lambdas are not scanned.
 */
std::string Extractor::dependent_pattern(const Expr *e)
{
  const FunctionDecl *fd = enclosing_function(e);
  if (fd == nullptr || is_lambda_function(fd) || !fd->isDependentContext()) {
    return "";
  }
  return pattern_key(fd);
}

bool Extractor::TraverseDecl(Decl *d)
{
  /* Track the function by traversal: "this" nodes are shared with
   * instantiations, so their parents may lead to the instantiation. */
  auto *fd = dyn_cast_or_null<FunctionDecl>(d);
  if (fd) {
    function_stack_.push_back(fd);
  }
  const bool result = RecursiveASTVisitor<Extractor>::TraverseDecl(d);
  if (fd) {
    function_stack_.pop_back();
  }
  return result;
}

bool Extractor::VisitCXXThisExpr(CXXThisExpr *te)
{
  const CXXMethodDecl *md = current_method();
  const std::string key = this_slot(md);
  if (key.empty() || md->isTemplateInstantiation()) {
    return true;
  }
  const_use_expr(te, Level::Ptr, key);
  return true;
}

Extractor::ConstResult Extractor::const_range_for(const CXXForRangeStmt *frs, Level level)
{
  const SourceLocation loc = frs->getForLoc();
  if (level != Level::Obj) {
    return {ConstResult::Block, "range-for over pointer", loc};
  }
  const QualType range_type = frs->getRangeInit()->getType();
  if (!range_type->isArrayType()) {
    /* Find the begin() call. */
    const CXXMethodDecl *begin = nullptr;
    if (const auto *ds = dyn_cast_or_null<DeclStmt>(frs->getBeginStmt())) {
      if (const auto *vd = dyn_cast<VarDecl>(ds->getSingleDecl())) {
        if (const auto *call = dyn_cast_or_null<CXXMemberCallExpr>(
                vd->getInit() ? vd->getInit()->IgnoreImplicit() : nullptr))
        {
          begin = call->getMethodDecl();
        }
      }
    }
    if (begin == nullptr) {
      return {ConstResult::Block, "range-for without begin() method", loc};
    }
    /* Any const begin() works, element access goes through the loop variable
     * which is checked below. */
    const CXXMethodDecl *const_begin = begin->isConst() ? begin : nullptr;
    for (const NamedDecl *nd : begin->getParent()->lookup(begin->getDeclName())) {
      const auto *other = dyn_cast<CXXMethodDecl>(nd);
      if (const_begin == nullptr && other && other->isConst() && other->getNumParams() == 0) {
        const_begin = other;
      }
    }
    if (const_begin == nullptr) {
      return {ConstResult::Block, "range-for without const begin()", loc};
    }

    /* Containers may iterate const pointers when const, e.g. a vector of
     * unique_ptr, which a non-const pointer loop variable can't receive. */
    const QualType iterator = const_begin->getReturnType();
    QualType element;
    if (iterator->isPointerType()) {
      element = iterator->getPointeeType();
    }
    else if (const CXXRecordDecl *rd = iterator->getAsCXXRecordDecl()) {
      for (const NamedDecl *nd : rd->lookup(ctx_.DeclarationNames.getCXXOperatorName(OO_Star))) {
        if (const auto *deref = dyn_cast<CXXMethodDecl>(nd)) {
          element = deref->getReturnType().getNonReferenceType();
        }
      }
    }
    const QualType loop_type = frs->getLoopVariable()->getType();
    if (loop_type->isPointerType() && !loop_type->getPointeeType().isConstQualified()) {
      if (element.isNull() || (element->isPointerType() &&
                               element->getPointeeType().isConstQualified()))
      {
        const VarInfo &vi = var_info(frs->getLoopVariable());
        if (vi.tracked && vi.const_candidate) {
          return {ConstResult::Dep, vi.key, loc};
        }
        return {ConstResult::Block, "const iteration yields const pointers", loc};
      }
    }
  }
  const VarDecl *loop_var = frs->getLoopVariable();
  const QualType type = loop_var->getType();
  if (type->isLValueReferenceType() && !type->getPointeeType().isConstQualified()) {
    const VarInfo &vi = var_info(loop_var);
    if (vi.tracked && vi.const_candidate) {
      return {ConstResult::Dep, vi.key, loc};
    }
    return {ConstResult::Block, "range-for with non-const reference", loc};
  }
  return {};
}

/**
 * Argument of an initializer in a template constructor. When the base or
 * member type is not dependent, check the parameter of all constructors that
 * could be called.
 */
Extractor::ConstResult Extractor::const_paren_list_init(const ParenListExpr *ple,
                                                        const Stmt *arg,
                                                        Level level)
{
  const SourceLocation loc = ple->getExprLoc();
  const ConstResult block{ConstResult::Block, "used in template initializer", loc};

  unsigned index = ~0u;
  for (unsigned i = 0; i < ple->getNumExprs(); i++) {
    if (ple->getExpr(i) == arg) {
      index = i;
    }
  }
  const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(ple)));
  const CXXCtorInitializer *init = pnode.get<CXXCtorInitializer>();
  if (const auto *ctor = pnode.get<CXXConstructorDecl>()) {
    for (const CXXCtorInitializer *ctor_init : ctor->inits()) {
      if (ctor_init->getInit() == ple) {
        init = ctor_init;
      }
    }
  }
  if (init == nullptr || index == ~0u) {
    return block;
  }

  QualType type;
  if (init->isBaseInitializer()) {
    type = QualType(init->getBaseClass(), 0);
  }
  else if (const FieldDecl *member = init->getAnyMember()) {
    type = member->getType();
  }
  if (type.isNull() || type->isDependentType()) {
    return block;
  }

  /* Member initialized directly from the argument. */
  if (!type->isRecordType()) {
    if (ple->getNumExprs() != 1) {
      return block;
    }
    if ((type->isPointerType() || type->isReferenceType()) &&
        !type->getPointeeType().isConstQualified())
    {
      return {ConstResult::Block, "stored in non-const member", loc};
    }
    return {};
  }

  /* All constructors with a matching number of arguments. */
  const CXXRecordDecl *rd = type->getAsCXXRecordDecl();
  if (rd == nullptr || !rd->hasDefinition()) {
    return block;
  }
  bool found = false;
  for (const CXXConstructorDecl *ctor : rd->ctors()) {
    if (ctor->getNumParams() < ple->getNumExprs() ||
        ctor->getMinRequiredArguments() > ple->getNumExprs())
    {
      continue;
    }
    found = true;
    const ConstResult result = const_param_use(ctor, index, level, loc);
    if (result.kind == ConstResult::Block) {
      return result;
    }
    if (result.kind == ConstResult::Dep) {
      extra_const_results_.push_back(result);
    }
  }
  return found ? ConstResult{} : block;
}

/**
 * Walk up from an expression. Nodes reused by template instantiations have
 * multiple parents, all of them are followed: results for parents other than
 * the first go to #extra_const_results_.
 */
Extractor::ConstResult Extractor::const_walk(const Expr *start, Level level, unsigned parent_index)
{
  const Stmt *cur = start;
  auto block = [&](const std::string &reason, SourceLocation loc) {
    return ConstResult{ConstResult::Block, reason, loc};
  };

  for (int depth = 0; depth < 200; depth++) {
    const auto parents = ctx_.getParents(DynTypedNode::create(*cur));
    DynTypedNode pnode;
    if (depth == 0 && parent_index > 0) {
      pnode = parents[parent_index];
    }
    else if (!parents.empty()) {
      pnode = parents[0];
      for (unsigned k = 1; k < parents.size(); k++) {
        extra_const_results_.push_back(const_walk(cast<Expr>(cur), level, k));
      }
    }
    const SourceLocation cur_loc = cast<Expr>(cur)->getExprLoc();

    /* Variable initialization. */
    if (const auto *vd = pnode.get<VarDecl>()) {
      if (vd->getInit() != cur) {
        return block("used in declaration", cur_loc);
      }
      if (vd->isImplicit()) {
        /* Range-for, __range variable. */
        const DynTypedNode ds = parent(pnode);
        if (const auto *frs = parent(ds).get<CXXForRangeStmt>()) {
          return const_range_for(frs, level);
        }
        return block("used in implicit variable", cur_loc);
      }
      const QualType type = vd->getType();
      const VarInfo &vi = var_info(vd);
      /* Variable in a template instantiation with a template or deduced type,
       * whose type would change too. */
      if (in_instantiation(vd) && (type->getContainedAutoType() || has_template_subst(type))) {
        if (const auto *fd = dyn_cast_or_null<FunctionDecl>(vd->getParentFunctionOrMethod())) {
          return {ConstResult::Dep, hypothetical_slot(fd, vd), cur_loc};
        }
      }
      if (level == Level::Ptr) {
        if (type->isPointerType()) {
          if (type->getPointeeType().isConstQualified()) {
            return {};
          }
          if (vi.tracked && vi.const_candidate) {
            return {ConstResult::Dep, vi.key, cur_loc};
          }
          return block("stored in non-const pointer " + vd->getNameAsString(), cur_loc);
        }
        if (type->isBooleanType() || type->isIntegerType()) {
          return {};
        }
        return block("stored in " + vd->getNameAsString(), cur_loc);
      }
      if (type->isLValueReferenceType()) {
        if (type->getPointeeType().isConstQualified()) {
          return {};
        }
        if (vi.tracked && vi.const_candidate) {
          return {ConstResult::Dep, vi.key, cur_loc};
        }
        return block("bound to non-const reference " + vd->getNameAsString(), cur_loc);
      }
      if (type->isRValueReferenceType()) {
        return block("bound to rvalue reference", cur_loc);
      }
      if (dependent_conversion(cast<Expr>(cur), type)) {
        return block("converted in template", cur_loc);
      }
      return {}; /* Copy. */
    }

    /* Member initializer, the parent is either the initializer or the constructor. */
    const CXXCtorInitializer *init = pnode.get<CXXCtorInitializer>();
    if (const auto *ctor = pnode.get<CXXConstructorDecl>()) {
      for (const CXXCtorInitializer *ctor_init : ctor->inits()) {
        if (ctor_init->getInit() == cur) {
          init = ctor_init;
        }
      }
    }
    if (init) {
      const FieldDecl *member = init->getAnyMember();
      if (member == nullptr) {
        return block("used in base initializer", cur_loc);
      }
      const QualType type = member->getType();
      if (level == Level::Ptr) {
        /* Also references to pointers, like "T *&&" in std::tuple. */
        const QualType value_type = type.getNonReferenceType();
        if (value_type->isPointerType() && !value_type->getPointeeType().isConstQualified()) {
          return block("stored in non-const member " + member->getNameAsString(), cur_loc);
        }
        return {};
      }
      if (type->isReferenceType() && !type->getPointeeType().isConstQualified()) {
        return block("bound to non-const member " + member->getNameAsString(), cur_loc);
      }
      return {};
    }

    const Stmt *p = pnode.get<Stmt>();
    if (p == nullptr) {
      return block("used in unsupported context", cur_loc);
    }

    /* Initializer in a template, not resolved to a constructor call yet. */
    if (const auto *ple = dyn_cast<ParenListExpr>(p)) {
      return const_paren_list_init(ple, cur, level);
    }

    /* Transparent wrappers. */
    if (isa<ParenExpr>(p) || isa<FullExpr>(p) || isa<MaterializeTemporaryExpr>(p) ||
        isa<CXXBindTemporaryExpr>(p))
    {
      cur = p;
      continue;
    }

    if (const auto *ice = dyn_cast<ImplicitCastExpr>(p)) {
      switch (ice->getCastKind()) {
        case CK_LValueToRValue:
          if (level == Level::Obj) {
            if (ice->getType()->isPointerType() &&
                !ice->getType()->getPointeeType().isConstQualified())
            {
              /* Pointer member, what it points to is part of the object. */
              level = Level::Ptr;
              break;
            }
            return {}; /* Copy of the value. */
          }
          break;
        case CK_NoOp:
        case CK_DerivedToBase:
        case CK_UncheckedDerivedToBase:
        case CK_BaseToDerived:
        case CK_BitCast:
        case CK_AtomicToNonAtomic:
        case CK_NonAtomicToAtomic:
          if (level == Level::Ptr && ice->getType()->isPointerType() &&
              ice->getType()->getPointeeType().isConstQualified())
          {
            return {};
          }
          break;
        case CK_ArrayToPointerDecay:
          level = Level::Ptr;
          break;
        default:
          if (!ice->getType()->isPointerType() && !ice->getType()->isReferenceType() &&
              !ice->getType()->isRecordType())
          {
            return {}; /* Conversion to a value, e.g. bool. */
          }
          return block(std::string("implicit cast ") + ice->getCastKindName(), cur_loc);
      }
      cur = p;
      continue;
    }

    if (const auto *ece = dyn_cast<ExplicitCastExpr>(p)) {
      if (isa<CXXConstCastExpr>(ece)) {
        return block("const_cast", ece->getExprLoc());
      }
      /* The written type, expression types are never references. */
      const QualType type = ece->getTypeAsWritten();
      if (type->isPointerType() || type->isReferenceType()) {
        if (type->getPointeeType().isConstQualified()) {
          return {};
        }
        return block("cast to non-const " + type.getAsString(), ece->getExprLoc());
      }
      if (type->isVoidType() || type->isIntegerType() || type->isBooleanType() ||
          type->isRealFloatingType())
      {
        return {};
      }
      if (type->isRecordType() && level == Level::Obj) {
        return {};
      }
      return block("cast to " + type.getAsString(), ece->getExprLoc());
    }

    if (const auto *uo = dyn_cast<UnaryOperator>(p)) {
      switch (uo->getOpcode()) {
        case UO_Deref:
          if (level == Level::Obj) {
            if (uo->isTypeDependent()) {
              /* Overloaded operator resolved in instantiations, like "**this". */
              return block("dependent operator", uo->getOperatorLoc());
            }
            return {};
          }
          level = Level::Obj;
          break;
        case UO_AddrOf:
          if (level == Level::Ptr) {
            return block("address of pointer taken", uo->getOperatorLoc());
          }
          level = Level::Ptr;
          break;
        case UO_PreInc:
        case UO_PreDec:
        case UO_PostInc:
        case UO_PostDec:
          if (level == Level::Obj) {
            return block("modified", uo->getOperatorLoc());
          }
          break;
        case UO_Extension:
          break;
        default:
          return {};
      }
      cur = p;
      continue;
    }

    if (const auto *bo = dyn_cast<BinaryOperator>(p)) {
      const bool is_lhs = bo->getLHS() == cur;
      if (bo->isAssignmentOp()) {
        if (is_lhs) {
          if (level == Level::Obj) {
            return block("assigned", bo->getOperatorLoc());
          }
          /* Pointer itself reassigned, the result may be used too, like
           * "a = b = c". */
          cur = p;
          continue;
        }
        if (bo->isCompoundAssignmentOp() || level == Level::Obj) {
          return {};
        }
        const QualType type = bo->getLHS()->getType();
        if (type->isPointerType() && type->getPointeeType().isConstQualified()) {
          return {};
        }
        if (const auto *dre = dyn_cast<DeclRefExpr>(bo->getLHS()->IgnoreParenImpCasts())) {
          if (const auto *vd = dyn_cast<VarDecl>(dre->getDecl())) {
            const VarInfo &vi = var_info(vd);
            if (vi.tracked && vi.const_candidate) {
              return {ConstResult::Dep, vi.key, bo->getOperatorLoc()};
            }
          }
        }
        return block("assigned to non-const pointer", bo->getOperatorLoc());
      }
      if (bo->getOpcode() == BO_Comma) {
        if (is_lhs) {
          return {};
        }
        cur = p;
        continue;
      }
      /* Pointer arithmetic, with a dependent type in templates. */
      if (bo->isAdditiveOp() && level == Level::Ptr &&
          (bo->getType()->isPointerType() || bo->isTypeDependent()))
      {
        cur = p;
        continue;
      }
      if (bo->isPtrMemOp()) {
        return block("pointer to member access", bo->getOperatorLoc());
      }
      return {};
    }

    if (const auto *co = dyn_cast<ConditionalOperator>(p)) {
      if (co->getCond() == cur) {
        return {};
      }
      cur = p;
      continue;
    }

    if (const auto *ase = dyn_cast<ArraySubscriptExpr>(p)) {
      /* getBase() is unreliable with a dependent index type. */
      const bool is_base = ase->getBase() == cur ||
                           (ase->getLHS() == cur &&
                            !cast<Expr>(cur)->getType()->isIntegralOrEnumerationType());
      if (!is_base) {
        return {};
      }
      level = Level::Obj;
      cur = p;
      continue;
    }

    if (const auto *me = dyn_cast<MemberExpr>(p)) {
      if (me->getBase() != cur) {
        return block("used in member expression", cur_loc);
      }
      const bool tainted = me->isArrow() ? level == Level::Ptr : level == Level::Obj;
      if (!tainted) {
        return {}; /* Member of the object a pointer member points to. */
      }
      const ValueDecl *member = me->getMemberDecl();
      if (const auto *field = dyn_cast<FieldDecl>(member)) {
        if (field->isMutable()) {
          return {};
        }
        if (field->getType()->isReferenceType() &&
            field->getType()->getPointeeType().isConstQualified())
        {
          return {};
        }
        level = Level::Obj;
        cur = p;
        continue;
      }
      if (const auto *md = dyn_cast<CXXMethodDecl>(member)) {
        const Stmt *call = parent_stmt(me);
        if (call == nullptr || !isa<CXXMemberCallExpr>(call)) {
          return block("method referenced without call", me->getMemberLoc());
        }
        const Expr *next = nullptr;
        ConstResult result = const_method(md, cast<Expr>(call), next, level);
        if (result.kind != ConstResult::Ok || next == nullptr) {
          return result;
        }
        cur = next;
        continue;
      }
      return {}; /* Static member or enum. */
    }

    if (isa<CXXDependentScopeMemberExpr>(p) || isa<UnresolvedMemberExpr>(p)) {
      return block("dependent member access", cur_loc);
    }

    if (const auto *ce = dyn_cast<CallExpr>(p)) {
      if (ce->getCallee() == cur) {
        return block("called", cur_loc);
      }
      /* std::forward and std::move pass the argument through. */
      if (const FunctionDecl *callee = callee_of(ce)) {
        if (callee->isInStdNamespace() && callee->getIdentifier() &&
            (callee->getName() == "forward" || callee->getName() == "move") &&
            ce->getNumArgs() == 1)
        {
          cur = p;
          continue;
        }
      }
      unsigned offset = 0;
      const auto *callee_md = dyn_cast_or_null<CXXMethodDecl>(callee_of(ce));
      if (isa<CXXOperatorCallExpr>(ce) && callee_md && !callee_md->isStatic()) {
        if (ce->getArg(0) == cur) {
          const Expr *next = nullptr;
          ConstResult result = const_method(callee_md, ce, next, level);
          if (result.kind != ConstResult::Ok || next == nullptr) {
            return result;
          }
          cur = next;
          continue;
        }
        offset = 1;
      }
      unsigned index = ~0u;
      for (unsigned i = 0; i < ce->getNumArgs(); i++) {
        if (ce->getArg(i) == cur) {
          index = i;
        }
      }
      if (index == ~0u || index < offset) {
        return block("used in call", cur_loc);
      }
      if (const FunctionDecl *callee = callee_of(ce)) {
        current_call_args_ = ce->getArgs() + offset;
        current_call_num_args_ = ce->getNumArgs() - offset;
        continue_with_call_ = false;
        const ConstResult result = const_param_use(callee, index - offset, level, cur_loc);
        current_call_args_ = nullptr;
        if (continue_with_call_ && result.kind != ConstResult::Block) {
          continue_with_call_ = false;
          if (result.kind == ConstResult::Dep) {
            extra_const_results_.push_back(result);
          }
          cur = p;
          continue;
        }
        return result;
      }
      /* Call through function pointer. */
      const QualType callee_type = ce->getCallee()->getType();
      const FunctionProtoType *proto = nullptr;
      if (callee_type->isPointerType()) {
        proto = callee_type->getPointeeType()->getAs<FunctionProtoType>();
      }
      else {
        proto = callee_type->getAs<FunctionProtoType>();
      }
      if (proto == nullptr || index - offset >= proto->getNumParams()) {
        return block("passed to unresolved call", cur_loc);
      }
      const QualType type = proto->getParamType(index - offset);
      if ((type->isPointerType() || type->isReferenceType()) &&
          !type->getPointeeType().isConstQualified())
      {
        const std::string slot = fn_type_param_slot(QualType(proto, 0), index - offset, false);
        if (!slot.empty()) {
          return {ConstResult::Dep, slot, cur_loc};
        }
        return block("passed to function pointer with non-const parameter", cur_loc);
      }
      return {};
    }

    if (const auto *cce = dyn_cast<CXXConstructExpr>(p)) {
      for (unsigned i = 0; i < cce->getNumArgs(); i++) {
        if (cce->getArg(i) == cur) {
          current_call_args_ = cce->getArgs();
          current_call_num_args_ = cce->getNumArgs();
          const ConstResult result = const_param_use(called_constructor(cce), i, level, cur_loc);
          current_call_args_ = nullptr;
          return result;
        }
      }
      return block("used in construction", cur_loc);
    }

    if (isa<CXXNewExpr>(p)) {
      const auto *ne = cast<CXXNewExpr>(p);
      if (ne->getArraySize() && *ne->getArraySize() == cur) {
        return {};
      }
      return block("used in new expression", cur_loc);
    }
    if (isa<CXXDeleteExpr>(p)) {
      return block("deleted", cur_loc);
    }

    if (isa<ReturnStmt>(p)) {
      const FunctionDecl *fd = enclosing_function(p);
      if (fd == nullptr) {
        return block("returned", cur_loc);
      }
      /* Template return type deduced from the argument changes along with it,
       * callers check it is the same type and follow the result. */
      if (fd->isTemplateInstantiation() && has_template_subst(fd->getReturnType())) {
        return {};
      }
      if (fd->getDeclaredReturnType()->getContainedAutoType()) {
        return block("returned from function with deduced return type", cur_loc);
      }
      const QualType type = fd->getReturnType();
      if (level == Level::Ptr) {
        if (type->isPointerType() && !type->getPointeeType().isConstQualified()) {
          return block("returned as non-const pointer", cur_loc);
        }
        if (type->isReferenceType()) {
          return block("returned as reference", cur_loc);
        }
        return {};
      }
      if (type->isReferenceType() && !type->getPointeeType().isConstQualified()) {
        return block("returned as non-const reference", cur_loc);
      }
      if (!type->isReferenceType() && dependent_conversion(cast<Expr>(cur), type)) {
        return block("converted in template", cur_loc);
      }
      return {};
    }

    if (isa<InitListExpr>(p)) {
      const QualType type = cast<Expr>(cur)->getType();
      if (level == Level::Ptr) {
        if (type->isPointerType() && !type->getPointeeType().isConstQualified()) {
          return block("stored in aggregate as non-const pointer", cur_loc);
        }
        return {};
      }
      if (cast<Expr>(cur)->isGLValue()) {
        return block("bound in aggregate", cur_loc);
      }
      return {};
    }

    if (const auto *frs = dyn_cast<CXXForRangeStmt>(p)) {
      if (frs->getRangeInit() == cur) {
        return const_range_for(frs, level);
      }
      return {};
    }

    if (isa<LambdaExpr>(p) || isa<UnaryExprOrTypeTraitExpr>(p) || isa<CXXNoexceptExpr>(p) ||
        isa<CXXTypeidExpr>(p))
    {
      return {};
    }

    if (isa<CompoundStmt>(p) || isa<IfStmt>(p) || isa<WhileStmt>(p) || isa<DoStmt>(p) ||
        isa<ForStmt>(p) || isa<SwitchStmt>(p) || isa<CaseStmt>(p) || isa<DefaultStmt>(p) ||
        isa<LabelStmt>(p) || isa<AttributedStmt>(p))
    {
      return {};
    }

    return block(std::string("used in ") + p->getStmtClassName(), cur_loc);
  }
  return block("expression too deep", start->getExprLoc());
}

/* -------------------------------------------------------------------- */
/** Non-null flows. */

Extractor::Source Extractor::classify_lvalue(const Expr *e)
{
  e = e->IgnoreParens();
  if (isa<DeclRefExpr>(e) || isa<CompoundLiteralExpr>(e) || isa<StringLiteral>(e)) {
    return {"nonnull", ""};
  }
  if (const auto *me = dyn_cast<MemberExpr>(e)) {
    if (!me->isArrow()) {
      return classify_lvalue(me->getBase());
    }
    /* Forming &p->member already requires p to be non-null. */
    return {"nonnull", ""};
  }
  if (isa<ArraySubscriptExpr>(e)) {
    /* Forming &p[i] already requires p to be non-null, like &p->member. */
    return {"nonnull", ""};
  }
  if (const auto *uo = dyn_cast<UnaryOperator>(e)) {
    if (uo->getOpcode() == UO_Deref) {
      std::vector<Source> sources;
      classify_source(uo->getSubExpr(), sources);
      return sources.size() == 1 ? sources[0] : Source{"unknown", ""};
    }
  }
  if (const auto *ce = dyn_cast<CallExpr>(e)) {
    if (ce->getCallReturnType(ctx_)->isReferenceType()) {
      return {"nonnull", ""};
    }
  }
  return {"unknown", ""};
}

/**
 * Variable tested for null by a condition, returns the successor index taken
 * when it is non-null, or -1. For example 1 for "!p" and "p == nullptr".
 */
static int null_test(const Expr *e, ASTContext &ctx, const VarDecl *&r_var)
{
  e = e->IgnoreParens();
  if (const auto *uo = dyn_cast<UnaryOperator>(e)) {
    if (uo->getOpcode() == UO_LNot) {
      const int index = null_test(uo->getSubExpr(), ctx, r_var);
      return index == -1 ? -1 : 1 - index;
    }
    return -1;
  }
  if (const auto *ce = dyn_cast<CastExpr>(e)) {
    /* Pointer to bool, also explicit as in assert(). */
    if (ce->getCastKind() == CK_PointerToBoolean) {
      const auto *dre = dyn_cast<DeclRefExpr>(ce->getSubExpr()->IgnoreParenImpCasts());
      r_var = dre ? dyn_cast<VarDecl>(dre->getDecl()) : nullptr;
      return r_var ? 0 : -1;
    }
    if (isa<ExplicitCastExpr>(ce) && ce->getType()->isBooleanType()) {
      return null_test(ce->getSubExpr(), ctx, r_var);
    }
    return -1;
  }
  if (const auto *bo = dyn_cast<BinaryOperator>(e)) {
    if (!bo->isEqualityOp()) {
      return -1;
    }
    const Expr *lhs = bo->getLHS()->IgnoreParenImpCasts();
    const Expr *rhs = bo->getRHS()->IgnoreParenImpCasts();
    if (lhs->isNullPointerConstant(ctx, Expr::NPC_ValueDependentIsNotNull) !=
        Expr::NPCK_NotNull)
    {
      std::swap(lhs, rhs);
    }
    if (rhs->isNullPointerConstant(ctx, Expr::NPC_ValueDependentIsNotNull) ==
        Expr::NPCK_NotNull)
    {
      return -1;
    }
    const auto *dre = dyn_cast<DeclRefExpr>(lhs);
    r_var = dre ? dyn_cast<VarDecl>(dre->getDecl()) : nullptr;
    if (r_var == nullptr) {
      return -1;
    }
    return bo->getOpcode() == BO_EQ ? 1 : 0;
  }
  return -1;
}

const Extractor::NullGuards *Extractor::null_guards(const FunctionDecl *fd)
{
  auto it = null_guards_.find(fd);
  if (it != null_guards_.end()) {
    return it->second.get();
  }
  std::unique_ptr<NullGuards> &guards = null_guards_[fd];
  if (fd->isDependentContext() || !fd->hasBody()) {
    return nullptr;
  }
  CFG::BuildOptions options;
  options.setAllAlwaysAdd();
  std::unique_ptr<CFG> cfg = CFG::buildCFG(fd, fd->getBody(), &ctx_, options);
  if (!cfg) {
    return nullptr;
  }
  guards = std::make_unique<NullGuards>();
  guards->cfg = std::move(cfg);
  guards->dom.buildDominatorTree(guards->cfg.get());

  for (const CFGBlock *block : *guards->cfg) {
    for (const CFGElement &element : *block) {
      if (const auto cs = element.getAs<CFGStmt>()) {
        guards->blocks.emplace(cs->getStmt(), block);
      }
    }
    const Stmt *cond = block->getTerminatorCondition();
    if (cond == nullptr || block->succ_size() != 2 || !isa<Expr>(cond)) {
      continue;
    }
    const VarDecl *var = nullptr;
    const int index = null_test(cast<Expr>(cond), ctx_, var);
    if (index == -1 || var->getDeclContext() != fd || !var->hasLocalStorage()) {
      continue;
    }
    /* Only entered through the non-null edge. */
    const CFGBlock *next = *(block->succ_begin() + index);
    if (next && next->pred_size() == 1) {
      guards->guards.emplace_back(var, next);
    }
  }

  /* Variables that may change: any use other than reading the value. */
  struct Visitor : public RecursiveASTVisitor<Visitor> {
    ASTContext &ctx;
    std::set<const VarDecl *> &modified;
    bool VisitDeclRefExpr(DeclRefExpr *dre)
    {
      const auto *vd = dyn_cast<VarDecl>(dre->getDecl());
      if (vd == nullptr) {
        return true;
      }
      DynTypedNodeList parents = ctx.getParents(*dre);
      const Stmt *p = parents.size() == 1 ? parents[0].get<Stmt>() : nullptr;
      while (p && isa<ParenExpr>(p)) {
        DynTypedNodeList up = ctx.getParents(*p);
        p = up.size() == 1 ? up[0].get<Stmt>() : nullptr;
      }
      const auto *ice = dyn_cast_or_null<ImplicitCastExpr>(p);
      if (ice == nullptr || ice->getCastKind() != CK_LValueToRValue) {
        modified.insert(vd);
      }
      return true;
    }
  } visitor{{}, ctx_, guards->modified};
  visitor.TraverseStmt(fd->getBody());
  return guards.get();
}

/**
 * Local variable or parameter read by the expression, which the function never
 * modifies or takes the address of: calls can't change it.
 */
bool Extractor::unmodified_variable(const Expr *e)
{
  const auto *dre = dyn_cast<DeclRefExpr>(e->IgnoreParenImpCasts());
  const auto *vd = dre ? dyn_cast<VarDecl>(dre->getDecl()) : nullptr;
  if (vd == nullptr || !vd->hasLocalStorage()) {
    return false;
  }
  const FunctionDecl *fd = enclosing_function(dre);
  if (fd == nullptr || !fd->hasBody()) {
    return false;
  }
  const NullGuards *guards = null_guards(fd);
  return guards && !guards->modified.count(vd);
}

/** Variable read where a null check guarantees it is not null. */
bool Extractor::guarded_nonnull(const DeclRefExpr *dre)
{
  const auto *vd = dyn_cast<VarDecl>(dre->getDecl());
  if (vd == nullptr || !vd->getType()->isPointerType()) {
    return false;
  }
  const FunctionDecl *fd = enclosing_function(dre);
  if (fd == nullptr) {
    return false;
  }
  const NullGuards *guards = null_guards(fd);
  if (guards == nullptr || guards->modified.count(vd)) {
    return false;
  }
  auto it = guards->blocks.find(dre);
  if (it == guards->blocks.end()) {
    return false;
  }
  for (const auto &[var, block] : guards->guards) {
    if (var == vd && guards->dom.dominates(block, it->second)) {
      return true;
    }
  }
  return false;
}

void Extractor::classify_source(const Expr *e, std::vector<Source> &r_sources)
{
  if (e->isNullPointerConstant(ctx_, Expr::NPC_ValueDependentIsNotNull) !=
      Expr::NPCK_NotNull)
  {
    r_sources.push_back({"null", ""});
    return;
  }
  /* Strip conversions that preserve null-ness. */
  while (true) {
    e = e->IgnoreParens();
    if (const auto *ice = dyn_cast<ImplicitCastExpr>(e)) {
      if (ice->getCastKind() == CK_ArrayToPointerDecay) {
        r_sources.push_back({"array", ""});
        return;
      }
      if (ice->getCastKind() == CK_FunctionToPointerDecay) {
        r_sources.push_back({"nonnull", ""});
        return;
      }
      e = ice->getSubExpr();
      continue;
    }
    if (const auto *ece = dyn_cast<ExplicitCastExpr>(e)) {
      if (isa<CXXDynamicCastExpr>(ece)) {
        r_sources.push_back({"unknown", ""});
        return;
      }
      e = ece->getSubExpr();
      continue;
    }
    break;
  }

  if (const auto *me = dyn_cast<MemberExpr>(e)) {
    if (const auto *field = dyn_cast<FieldDecl>(me->getMemberDecl())) {
      const std::string key = field_slot(field);
      if (!key.empty()) {
        r_sources.push_back({"slot", key});
        return;
      }
    }
  }
  if (const auto *dre = dyn_cast<DeclRefExpr>(e)) {
    if (guarded_nonnull(dre)) {
      r_sources.push_back({"nonnull", ""});
      return;
    }
    if (const auto *vd = dyn_cast<VarDecl>(dre->getDecl())) {
      const VarInfo &vi = var_info(vd);
      if (vi.tracked && vi.is_pointer) {
        r_sources.push_back({"slot", vi.key});
        return;
      }
    }
    r_sources.push_back({"unknown", ""});
    return;
  }
  if (const auto *uo = dyn_cast<UnaryOperator>(e)) {
    if (uo->getOpcode() == UO_AddrOf) {
      r_sources.push_back(classify_lvalue(uo->getSubExpr()));
      return;
    }
    if (uo->isIncrementDecrementOp()) {
      classify_source(uo->getSubExpr(), r_sources);
      return;
    }
  }
  if (isa<CXXThisExpr>(e) || isa<CXXNewExpr>(e) || isa<StringLiteral>(e)) {
    r_sources.push_back({"nonnull", ""});
    return;
  }
  if (const auto *ce = dyn_cast<CallExpr>(e)) {
    const std::string ret = return_slot(callee_of(ce));
    if (!ret.empty()) {
      r_sources.push_back({"slot", ret});
      return;
    }
  }
  if (const auto *co = dyn_cast<ConditionalOperator>(e)) {
    classify_source(co->getTrueExpr(), r_sources);
    classify_source(co->getFalseExpr(), r_sources);
    return;
  }
  if (const auto *bo = dyn_cast<BinaryOperator>(e)) {
    if (bo->getOpcode() == BO_Comma) {
      classify_source(bo->getRHS(), r_sources);
      return;
    }
    if (bo->isAdditiveOp() || bo->isCompoundAssignmentOp()) {
      classify_source(bo->getLHS()->getType()->isPointerType() ? bo->getLHS() : bo->getRHS(),
                      r_sources);
      return;
    }
  }
  r_sources.push_back({"unknown", ""});
}

void Extractor::flow(const std::string &slot, const Expr *value, SourceLocation loc)
{
  std::vector<Source> sources;
  classify_source(value, sources);
  const std::string loc_text = loc_str(value->getExprLoc().isValid() ? value->getExprLoc() : loc);
  for (const Source &source : sources) {
    if (source.kind == "slot") {
      fact({"F", slot, "slot", loc_text, source.slot});
    }
    else if (source.kind == "array") {
      /* A pointer to array elements is not a single object. */
      fact({"F", slot, "nonnull", loc_text});
      fact({"RB", slot, "receives array", loc_text});
    }
    else {
      fact({"F", slot, source.kind, loc_text});
    }
  }
}

/**
 * Array passed to a pointer parameter: its size, for the parameter to become a
 * reference to a fixed size array. "AF slot size text" for an array variable
 * or member, "AP slot var" for a pointer variable, "AX slot" for anything else.
 */
void Extractor::array_source(const Expr *arg, const std::string &slot)
{
  /* Skip conversions like "float *" to "const float *" to find the array decay. */
  const Expr *e = arg->IgnoreParens();
  while (const auto *ice = dyn_cast<ImplicitCastExpr>(e)) {
    if (ice->getCastKind() != CK_NoOp) {
      break;
    }
    e = ice->getSubExpr()->IgnoreParens();
  }
  if (const auto *ice = dyn_cast<ImplicitCastExpr>(e)) {
    if (ice->getCastKind() == CK_ArrayToPointerDecay) {
      const Expr *array = ice->getSubExpr()->IgnoreParens();
      const DeclaratorDecl *decl = nullptr;
      if (const auto *dre = dyn_cast<DeclRefExpr>(array)) {
        decl = dyn_cast<VarDecl>(dre->getDecl());
      }
      else if (const auto *me = dyn_cast<MemberExpr>(array)) {
        decl = dyn_cast<FieldDecl>(me->getMemberDecl());
      }
      const auto *cat = decl ? ctx_.getAsConstantArrayType(decl->getType()) : nullptr;
      const QualType param_pointee = arg->getType()->getPointeeType();
      if (cat && decl->getTypeSourceInfo() &&
          ctx_.hasSameUnqualifiedType(cat->getElementType(), param_pointee))
      {
        auto atl = skip_type_sugar(decl->getTypeSourceInfo()->getTypeLoc())
                       .getAs<ConstantArrayTypeLoc>();
        std::string text;
        if (!atl.isNull() && atl.getSizeExpr()) {
          const CharSourceRange range = sm_.getExpansionRange(
              atl.getSizeExpr()->getSourceRange());
          text = std::string(Lexer::getSourceText(range, sm_, ctx_.getLangOpts()));
        }
        if (!text.empty()) {
          fact({"AF", slot, std::to_string(cat->getSize().getZExtValue()), text});
          return;
        }
      }
    }
  }
  if (const auto *dre = dyn_cast<DeclRefExpr>(e->IgnoreParenImpCasts())) {
    if (const auto *vd = dyn_cast<VarDecl>(dre->getDecl())) {
      const VarInfo &vi = var_info(vd);
      if (vi.tracked && vi.is_param) {
        fact({"AP", slot, vi.key});
        return;
      }
    }
  }
  fact({"AX", slot});
}

/** Value passed into a parameter or returned: flows and edits for the expression. */
void Extractor::sink(const Expr *arg,
                     const std::string &slot,
                     const Expr *callee_expr,
                     const Expr *const *args,
                     unsigned num_args)
{
  if (isa<CXXDefaultArgExpr>(arg)) {
    /* Default arguments are blocked at the declaration. */
    return;
  }
  array_source(arg, slot);
  if (args && dereferenced_in_call(arg, callee_expr, args, num_args, unmodified_variable(arg))) {
    fact({"F", slot, "nonnull", loc_str(arg->getExprLoc())});
  }
  else {
    flow(slot, arg, arg->getExprLoc());
  }

  const Expr *expr = arg->IgnoreImpCasts();
  const Expr *inner = expr->IgnoreParenImpCasts();
  const std::string s = "R:" + slot;

  /* "(T *)&x" becomes "(T &)x", and "(T *)p" becomes "(T &)p" when p becomes a
   * reference too. */
  const ExplicitCastExpr *ref_cast = reference_cast(inner);
  if (ref_cast && ref_cast->getBeginLoc().isMacroID()) {
    /* Cast in a macro like "AS_SHADER_DATA(&storage)", dereference the result. */
    ref_cast = nullptr;
  }
  if (const ExplicitCastExpr *ece = ref_cast) {
    const TypeLoc tl = ece->getTypeInfoAsWritten()->getTypeLoc();
    const Expr *operand = ece->getSubExprAsWritten()->IgnoreParenImpCasts();
    if (const auto *uo = dyn_cast<UnaryOperator>(operand)) {
      if (uo->getOpcode() == UO_AddrOf) {
        pointer_to_reference_edit(tl, ece->getTypeAsWritten(), ece->getBeginLoc(), {s});
        edit(uo->getOperatorLoc(), 1, "", {s});
        return;
      }
    }
    std::string v;
    if (const auto *dre = dyn_cast<DeclRefExpr>(operand)) {
      if (const auto *vd = dyn_cast<VarDecl>(dre->getDecl())) {
        const VarInfo &vi = var_info(vd);
        if (vi.tracked && vi.ref_candidate) {
          v = "R:" + vi.key;
          fact({"RP", vi.key, slot});
        }
      }
    }
    else if (const auto *ce = dyn_cast<CallExpr>(operand)) {
      const std::string ret = return_slot(callee_of(ce));
      if (!ret.empty()) {
        v = "R:" + ret;
      }
    }
    if (!v.empty()) {
      pointer_to_reference_edit(tl, ece->getTypeAsWritten(), ece->getBeginLoc(), {s, v});
      insert_before(expr, "*", {s, "!" + v});
      insert_before(operand, "&", {v, "!" + s});
      return;
    }
  }

  if (const auto *dre = dyn_cast<DeclRefExpr>(inner)) {
    if (const auto *vd = dyn_cast<VarDecl>(dre->getDecl())) {
      const VarInfo &vi = var_info(vd);
      if (vi.tracked && vi.ref_candidate) {
        const std::string v = "R:" + vi.key;
        insert_before(expr, "&", {v, "!" + s});
        insert_before(expr, "*", {s, "!" + v});
        fact({"RP", vi.key, slot});
        return;
      }
    }
  }
  if (const auto *uo = dyn_cast<UnaryOperator>(inner)) {
    if (uo->getOpcode() == UO_AddrOf) {
      edit(uo->getOperatorLoc(), 1, "", {s});
      return;
    }
  }
  if (inner->isNullPointerConstant(ctx_, Expr::NPC_ValueDependentIsNotNull) !=
      Expr::NPCK_NotNull)
  {
    /* Can't be passed to a reference, even if the callee dereferences it
     * unconditionally, like in unreachable code. */
    block_ref(slot, "null passed", arg->getExprLoc());
    return;
  }
  if (const auto *ce = dyn_cast<CallExpr>(inner)) {
    const std::string ret = return_slot(callee_of(ce));
    if (!ret.empty()) {
      const std::string r = "R:" + ret;
      insert_before(expr, "&", {r, "!" + s});
      insert_before(expr, "*", {s, "!" + r});
      return;
    }
  }
  if (isa<CXXThisExpr>(inner)) {
    edit(inner->getBeginLoc(), 0, "*", {s});
    return;
  }
  /* "p + i" becomes "p[i]" rather than "*(p + i)". */
  if (const auto *bo = dyn_cast<BinaryOperator>(inner)) {
    const Expr *lhs = bo->getLHS();
    const Expr *rhs = bo->getRHS();
    const Expr *base = lhs->IgnoreImpCasts();
    /* "[]" binds tighter than unary and binary operators on the left. */
    const bool postfix = isa<DeclRefExpr>(base) || isa<MemberExpr>(base) ||
                         isa<ArraySubscriptExpr>(base) || isa<CallExpr>(base) ||
                         isa<ParenExpr>(base);
    if (bo->getOpcode() == BO_Add && lhs->getType()->isPointerType() && postfix &&
        !bo->getBeginLoc().isMacroID() && !bo->getEndLoc().isMacroID() &&
        !lhs->getEndLoc().isMacroID() && !rhs->getBeginLoc().isMacroID())
    {
      const SourceLocation lhs_end = Lexer::getLocForEndOfToken(
          lhs->getEndLoc(), 0, sm_, ctx_.getLangOpts());
      const unsigned length = sm_.getFileOffset(rhs->getBeginLoc()) - sm_.getFileOffset(lhs_end);
      const SourceLocation rhs_end = Lexer::getLocForEndOfToken(
          rhs->getEndLoc(), 0, sm_, ctx_.getLangOpts());
      edit(lhs_end, length, "[", {s});
      edit(rhs_end, 0, "]", {s});
      return;
    }
  }
  insert_before(expr, "*", {s});
}

/** Variable, or field of "this", read by an expression. */
const ValueDecl *read_entity(const Expr *e)
{
  e = e->IgnoreParenImpCasts();
  if (const auto *dre = dyn_cast<DeclRefExpr>(e)) {
    return dyn_cast<VarDecl>(dre->getDecl());
  }
  if (const auto *me = dyn_cast<MemberExpr>(e)) {
    if (isa<CXXThisExpr>(me->getBase()->IgnoreParenImpCasts()) &&
        isa<FieldDecl>(me->getMemberDecl()))
    {
      return me->getMemberDecl();
    }
  }
  return nullptr;
}

/**
 * Argument dereferenced elsewhere in the same call, like
 * "scene->integrator->tag_update(scene)": the value can't be null. The callee
 * expression is evaluated before the arguments, and arguments before the
 * call. Requires no calls or modifications in the callee expression and other
 * arguments, which could change a field between the dereference and the read.
 */
bool dereferenced_in_call(const Expr *arg,
                          const Expr *callee_expr,
                          const Expr *const *args,
                          unsigned num_args,
                          const bool stable)
{
  const ValueDecl *entity = read_entity(arg);
  if (entity == nullptr) {
    return false;
  }
  struct Scan : public RecursiveASTVisitor<Scan> {
    const ValueDecl *entity;
    int conditional = 0;
    bool deref = false;
    bool side_effects = false;

    void check(const Expr *base)
    {
      if (conditional == 0 && read_entity(base) == entity) {
        deref = true;
      }
    }
    bool TraverseLambdaExpr(LambdaExpr * /*le*/)
    {
      return true;
    }
    bool TraverseConditionalOperator(ConditionalOperator *co)
    {
      TraverseStmt(co->getCond());
      conditional++;
      TraverseStmt(co->getTrueExpr());
      TraverseStmt(co->getFalseExpr());
      conditional--;
      return true;
    }
    bool TraverseBinaryOperator(BinaryOperator *bo)
    {
      if (!bo->isLogicalOp()) {
        return RecursiveASTVisitor<Scan>::TraverseBinaryOperator(bo);
      }
      TraverseStmt(bo->getLHS());
      conditional++;
      TraverseStmt(bo->getRHS());
      conditional--;
      return true;
    }
    bool VisitMemberExpr(MemberExpr *me)
    {
      if (me->isArrow()) {
        check(me->getBase());
      }
      return true;
    }
    bool VisitUnaryOperator(UnaryOperator *uo)
    {
      if (uo->getOpcode() == UO_Deref) {
        check(uo->getSubExpr());
      }
      side_effects |= uo->isIncrementDecrementOp();
      return true;
    }
    bool VisitArraySubscriptExpr(ArraySubscriptExpr *ase)
    {
      check(ase->getBase());
      return true;
    }
    bool VisitBinaryOperator(BinaryOperator *bo)
    {
      side_effects |= bo->isAssignmentOp();
      return true;
    }
    bool VisitCallExpr(CallExpr * /*ce*/)
    {
      side_effects = true;
      return true;
    }
    bool VisitCXXConstructExpr(CXXConstructExpr *ce)
    {
      side_effects |= !ce->getConstructor()->isTrivial();
      return true;
    }
    bool VisitCXXNewExpr(CXXNewExpr * /*e*/)
    {
      side_effects = true;
      return true;
    }
    bool VisitCXXDeleteExpr(CXXDeleteExpr * /*e*/)
    {
      side_effects = true;
      return true;
    }
  } scan;
  scan.entity = entity;
  if (callee_expr) {
    scan.TraverseStmt(const_cast<Expr *>(callee_expr));
  }
  for (unsigned i = 0; i < num_args; i++) {
    if (args[i] != arg) {
      scan.TraverseStmt(const_cast<Expr *>(args[i]));
    }
  }
  return scan.deref && (stable || !scan.side_effects);
}

/** Whether a pointer expression is passed to a parameter or returned, handled by sink(). */
bool Extractor::is_delegated_to_sink(const Expr *e)
{
  const Stmt *cur = e;
  bool in_cast = false;
  while (true) {
    const Stmt *p = parent_stmt(cur);
    if (p == nullptr || isa<FullExpr>(p)) {
      /* Initializer of a local that may become a reference. */
      const DynTypedNode pnode = parent(DynTypedNode::create(*(p ? p : cur)));
      if (const auto *vd = pnode.get<VarDecl>()) {
        return !isa<ParmVarDecl>(vd) && var_info(vd).ref_candidate;
      }
      return false;
    }
    if (isa<ParenExpr>(p)) {
      cur = p;
      continue;
    }
    if (const auto *ece = dyn_cast<ExplicitCastExpr>(p)) {
      /* Operand of a cast handled by sink(). */
      if (in_cast || reference_cast(ece) != ece || ece->getBeginLoc().isMacroID() ||
          ece->getSubExprAsWritten()->IgnoreParenImpCasts() != e)
      {
        return false;
      }
      in_cast = true;
      cur = p;
      continue;
    }
    if (const auto *ice = dyn_cast<ImplicitCastExpr>(p)) {
      if (ice->getType()->isPointerType()) {
        cur = p;
        continue;
      }
      return false;
    }
    if (const auto *ce = dyn_cast<CallExpr>(p)) {
      const FunctionDecl *callee = callee_of(ce);
      if (callee == nullptr) {
        /* Call through a function pointer. */
        for (unsigned i = 0; i < ce->getNumArgs(); i++) {
          if (ce->getArg(i) == cur) {
            return !fn_type_call_slot(ce, i, true).empty();
          }
        }
        return false;
      }
      unsigned offset = 0;
      const auto *md = dyn_cast<CXXMethodDecl>(callee);
      if (isa<CXXOperatorCallExpr>(ce) && md && !md->isStatic()) {
        offset = 1;
      }
      for (unsigned i = offset; i < ce->getNumArgs(); i++) {
        if (ce->getArg(i) == cur) {
          return !param_slot(callee, i - offset, true).empty();
        }
      }
      return false;
    }
    if (const auto *ce = dyn_cast<CXXConstructExpr>(p)) {
      for (unsigned i = 0; i < ce->getNumArgs(); i++) {
        if (ce->getArg(i) == cur) {
          return !param_slot(called_constructor(ce), i, true).empty();
        }
      }
      return false;
    }
    if (isa<ReturnStmt>(p)) {
      const FunctionDecl *fd = enclosing_function(p);
      return fd && !is_lambda_function(fd) && !fd->isTemplateInstantiation() &&
             !return_slot(fd).empty();
    }
    return false;
  }
}

/**
 * Operand of a cast passed to a dependent call, like "(ListBase *)list". When
 * delegated, sink() edits the cast and operand, otherwise it stays a pointer.
 */
bool Extractor::dependent_cast_arg(const DeclRefExpr *dre, const std::string &key)
{
  const Stmt *cur = dre;
  const Stmt *p = parent_stmt(cur);
  while (p && (isa<ParenExpr>(p) || isa<ImplicitCastExpr>(p))) {
    cur = p;
    p = parent_stmt(cur);
  }
  const auto *ece = dyn_cast_or_null<ExplicitCastExpr>(p);
  if (ece == nullptr || reference_cast(ece) != ece || ece->getBeginLoc().isMacroID() ||
      ece->getSubExprAsWritten()->IgnoreParenImpCasts() != dre)
  {
    return false;
  }
  cur = p;
  p = parent_stmt(cur);
  while (p && (isa<ParenExpr>(p) || isa<ImplicitCastExpr>(p))) {
    cur = p;
    p = parent_stmt(cur);
  }
  const auto *ce = dyn_cast_or_null<CallExpr>(p);
  if (ce == nullptr) {
    return false;
  }
  auto dc = dependent_calls_.find(ce->getBeginLoc().getRawEncoding());
  if (dc == dependent_calls_.end() || dc->second != ce) {
    return false;
  }
  for (unsigned i = 0; i < ce->getNumArgs(); i++) {
    if (ce->getArg(i) == cur) {
      dependent_call_vars_.emplace_back(ce, i, dre, key);
      return true;
    }
  }
  return false;
}

/* -------------------------------------------------------------------- */
/** Pointer to reference uses. */

void Extractor::null_check(const DeclRefExpr *dre, const VarInfo &vi, const Expr *check)
{
  /* Asserts like BLI_assert(p) and assert(p != nullptr) become redundant, remove them. */
  SourceLocation loc = dre->getLocation();
  if (loc.isMacroID() && sm_.isMacroArgExpansion(loc)) {
    const StringRef macro = Lexer::getImmediateMacroName(loc, sm_, ctx_.getLangOpts());
    if (macro == "BLI_assert" || macro == "assert" || macro == "DCHECK" || macro == "DCHECK_NE")
    {
      /* The macro invocation, the argument location points into the macro body. */
      const CharSourceRange range = sm_.getExpansionRange(loc);
      const SourceLocation begin = range.getBegin();
      const SourceLocation end = range.getEnd();
      if (begin.isFileID() && end.isFileID()) {
        const unsigned begin_offset = sm_.getFileOffset(begin);
        const unsigned end_offset = sm_.getFileOffset(end) + 1;
        const FileID fid = sm_.getFileID(begin);
        const StringRef buffer = sm_.getBufferData(fid);
        const StringRef text = buffer.substr(begin_offset, end_offset - begin_offset);
        const size_t open = text.find('(');
        std::string condition = text.substr(open + 1, text.size() - open - 2).trim().str();
        const std::string &name = vi.name;
        if (condition == name || condition == name + " != nullptr" ||
            condition == name + " != NULL" || condition == "nullptr != " + name ||
            condition == name + ", nullptr" || condition == "nullptr, " + name)
        {
          /* Delete the whole line when the statement is alone on it. */
          unsigned del_begin = begin_offset;
          unsigned del_end = end_offset;
          if (del_end < buffer.size() && buffer[del_end] == ';') {
            del_end++;
            unsigned line_begin = del_begin;
            while (line_begin > 0 && (buffer[line_begin - 1] == ' ' || buffer[line_begin - 1] == '\t')) {
              line_begin--;
            }
            if (line_begin == 0 || buffer[line_begin - 1] == '\n') {
              unsigned line_end = del_end;
              while (line_end < buffer.size() && (buffer[line_end] == ' ' || buffer[line_end] == '\t')) {
                line_end++;
              }
              if (line_end < buffer.size() && buffer[line_end] == '\n') {
                del_begin = line_begin;
                del_end = line_end + 1;
              }
            }
            const std::string file = file_path(fid);
            fact({"E",
                  file,
                  std::to_string(del_begin),
                  std::to_string(del_end - del_begin),
                  "",
                  loc_str(begin),
                  "R:" + vi.key});
            return;
          }
        }
      }
    }
  }
  block_ref(vi.key, "null check", check->getExprLoc());
}

void Extractor::ref_use(const DeclRefExpr *dre, const VarInfo &vi)
{
  const std::string r = "R:" + vi.key;

  /* Climb through parens, loads and conversions to other pointer types,
   * e.g. derived to base for "p->base_method()". */
  const Expr *cur = dre;
  const Stmt *p = parent_stmt(cur);
  while (p && (isa<ParenExpr>(p) || (isa<ImplicitCastExpr>(p) &&
                                     (cast<ImplicitCastExpr>(p)->getCastKind() == CK_LValueToRValue ||
                                      cast<ImplicitCastExpr>(p)->getType()->isPointerType()))))
  {
    cur = cast<Expr>(p);
    p = parent_stmt(cur);
  }

  /* Uses that only affect whether the pointer is non-null. */
  if (const auto *uo = dyn_cast_or_null<UnaryOperator>(p)) {
    if (uo->getOpcode() == UO_AddrOf) {
      block_ref(vi.key, "address of pointer taken", uo->getOperatorLoc());
      fact({"F", vi.key, "unknown", loc_str(uo->getOperatorLoc())});
      return;
    }
  }
  if (!vi.ref_candidate) {
    /* Locals: only escapes matter. */
    const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(cur)));
    if (const auto *vd = pnode.get<VarDecl>()) {
      if (vd->getType()->isReferenceType()) {
        fact({"F", vi.key, "unknown", loc_str(dre->getLocation())});
      }
    }
    if (const auto *ce = dyn_cast_or_null<CallExpr>(p)) {
      if (const FunctionDecl *callee = callee_of(ce)) {
        for (unsigned i = 0; i < ce->getNumArgs() && i < callee->getNumParams(); i++) {
          if (ce->getArg(i) == cur && callee->getParamDecl(i)->getType()->isReferenceType()) {
            fact({"F", vi.key, "unknown", loc_str(dre->getLocation())});
          }
        }
      }
    }
    return;
  }

  if (is_delegated_to_sink(dre)) {
    return;
  }
  if (dependent_cast_arg(dre, vi.key)) {
    return;
  }

  const SourceLocation loc = dre->getLocation();
  if (ctx_.getParents(*dre).size() > 1 ||
      ctx_.getParents(*static_cast<const Stmt *>(cur)).size() > 1)
  {
    /* Node shared with a template instantiation, uses may differ. */
    block_ref(vi.key, "used in template instantiation", loc);
    return;
  }
  const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(cur)));

  if (const auto *vd = pnode.get<VarDecl>()) {
    if (vd->getType()->isReferenceType()) {
      block_ref(vi.key, "bound to reference to pointer", loc);
      return;
    }
    insert_before(dre, "&", {r});
    return;
  }
  if (pnode.get<CXXCtorInitializer>() || pnode.get<CXXConstructorDecl>()) {
    /* Stored in a member, which counts as a use. */
    insert_before(dre, "&", {r});
    fact({"RU", vi.key});
    return;
  }
  if (p == nullptr) {
    block_ref(vi.key, "used in unsupported context", loc);
    return;
  }

  if (const auto *uo = dyn_cast<UnaryOperator>(p)) {
    switch (uo->getOpcode()) {
      case UO_Deref:
        edit(uo->getOperatorLoc(), 1, "", {r});
        fact({"RU", vi.key});
        return;
      case UO_LNot:
        null_check(dre, vi, uo);
        return;
      case UO_PreInc:
      case UO_PreDec:
      case UO_PostInc:
      case UO_PostDec:
        block_ref(vi.key, "pointer modified", uo->getOperatorLoc());
        return;
      default:
        block_ref(vi.key, "used in unary operator", uo->getOperatorLoc());
        return;
    }
  }
  if (const auto *me = dyn_cast<MemberExpr>(p)) {
    if (me->isArrow() && me->getBase() == cur) {
      edit(arrow_loc(me), 2, ".", {r});
      fact({"RU", vi.key});
      return;
    }
  }
  if (const auto *me = dyn_cast<CXXDependentScopeMemberExpr>(p)) {
    if (me->isArrow() && !me->isImplicitAccess() && me->getBase() == cur) {
      edit(me->getOperatorLoc(), 2, ".", {r});
      fact({"RU", vi.key});
      return;
    }
  }
  if (const auto *me = dyn_cast<UnresolvedMemberExpr>(p)) {
    if (me->isArrow() && !me->isImplicitAccess() && me->getBase() == cur) {
      edit(me->getOperatorLoc(), 2, ".", {r});
      fact({"RU", vi.key});
      return;
    }
  }
  if (const auto *ice = dyn_cast<ImplicitCastExpr>(p)) {
    if (ice->getCastKind() == CK_PointerToBoolean) {
      null_check(dre, vi, ice);
      return;
    }
    insert_before(dre, "&", {r});
    return;
  }
  if (const auto *bo = dyn_cast<BinaryOperator>(p)) {
    const Expr *other = bo->getLHS() == cur ? bo->getRHS() : bo->getLHS();
    if (bo->isAssignmentOp() && bo->getLHS() == cur) {
      block_ref(vi.key, bo->isCompoundAssignmentOp() ? "pointer modified" : "reassigned",
                bo->getOperatorLoc());
      return;
    }
    if (bo->isAdditiveOp()) {
      block_ref(vi.key, "pointer arithmetic", bo->getOperatorLoc());
      return;
    }
    if (bo->isEqualityOp()) {
      if (other->isNullPointerConstant(ctx_, Expr::NPC_ValueDependentIsNotNull) !=
          Expr::NPCK_NotNull)
      {
        null_check(dre, vi, bo);
        return;
      }
      insert_before(dre, "&", {r});
      return;
    }
    if (bo->isRelationalOp()) {
      block_ref(vi.key, "pointer comparison", bo->getOperatorLoc());
      return;
    }
    if (bo->getOpcode() == BO_Comma && bo->getLHS() == cur) {
      return;
    }
    if (bo->getOpcode() == BO_Assign &&
        isa<MemberExpr>(bo->getLHS()->IgnoreParenImpCasts()))
    {
      /* Stored in a member, which counts as a use. */
      fact({"RU", vi.key});
    }
    insert_before(dre, "&", {r});
    return;
  }
  if (const auto *ase = dyn_cast<ArraySubscriptExpr>(p)) {
    block_ref(vi.key, "array subscript", loc);
    if (ase->getBase() == cur) {
      /* May use array syntax instead. */
      fact({"AS", vi.key});
    }
    return;
  }
  if (isa<UnaryExprOrTypeTraitExpr>(p)) {
    block_ref(vi.key, "sizeof of pointer", loc);
    return;
  }
  if (const auto *ce = dyn_cast<CallExpr>(p)) {
    if (ce->getCallee() == cur) {
      block_ref(vi.key, "called", loc);
      return;
    }
    auto dc = dependent_calls_.find(ce->getBeginLoc().getRawEncoding());
    if (dc != dependent_calls_.end() && dc->second == ce) {
      for (unsigned i = 0; i < ce->getNumArgs(); i++) {
        if (ce->getArg(i) == cur) {
          dependent_call_vars_.emplace_back(ce, i, dre, vi.key);
          return;
        }
      }
    }
    if (const FunctionDecl *callee = callee_of(ce)) {
      unsigned offset = 0;
      const auto *md = dyn_cast<CXXMethodDecl>(callee);
      if (isa<CXXOperatorCallExpr>(ce) && md && !md->isStatic()) {
        offset = 1;
      }
      for (unsigned i = offset; i < ce->getNumArgs(); i++) {
        if (ce->getArg(i) == cur && i - offset < callee->getNumParams() &&
            callee->getParamDecl(i - offset)->getType()->isReferenceType())
        {
          block_ref(vi.key, "passed by reference to pointer", loc);
          return;
        }
      }
    }
    else if (!fn_type_key(ce->getCallee()->IgnoreParenImpCasts()->getType()->getPointeeType()).empty()) {
      const auto *proto = ce->getCallee()
                              ->IgnoreParenImpCasts()
                              ->getType()
                              ->getPointeeType()
                              ->getAs<FunctionProtoType>();
      for (unsigned i = 0; i < ce->getNumArgs() && i < proto->getNumParams(); i++) {
        if (ce->getArg(i) == cur && proto->getParamType(i)->isReferenceType()) {
          block_ref(vi.key, "passed by reference to pointer", loc);
          return;
        }
      }
    }
    insert_before(dre, "&", {r});
    return;
  }
  if (isa<CXXConstructExpr>(p) || isa<ReturnStmt>(p) || isa<InitListExpr>(p) ||
      isa<ExplicitCastExpr>(p) || isa<ConditionalOperator>(p) || isa<CXXNewExpr>(p))
  {
    if (const auto *co = dyn_cast<ConditionalOperator>(p)) {
      if (co->getCond() == cur) {
        null_check(dre, vi, co);
        return;
      }
    }
    insert_before(dre, "&", {r});
    return;
  }
  if (isa<CompoundStmt>(p) || isa<FullExpr>(p)) {
    return;
  }
  if (isa<LambdaExpr>(p)) {
    /* Capture by copy, rewritten in VisitLambdaExpr(). */
    return;
  }
  block_ref(vi.key, std::string("used in ") + p->getStmtClassName(), loc);
}

void Extractor::call_return_use(const CallExpr *ce, const std::string &ret_key)
{
  if (is_delegated_to_sink(ce)) {
    return;
  }
  const std::string r = "R:" + ret_key;
  /* Climb through parens, conversions and full expressions: a call with
   * temporaries in its arguments is wrapped in ExprWithCleanups. */
  const Expr *cur = ce;
  const Stmt *p = parent_stmt(cur);
  while (p && (isa<ParenExpr>(p) || isa<FullExpr>(p) ||
               (isa<ImplicitCastExpr>(p) && cast<ImplicitCastExpr>(p)->getType()->isPointerType())))
  {
    cur = cast<Expr>(p);
    p = parent_stmt(cur);
  }
  const SourceLocation loc = ce->getExprLoc();
  if (p == nullptr) {
    const DynTypedNode pnode = parent(DynTypedNode::create(*static_cast<const Stmt *>(cur)));
    if (pnode.get<VarDecl>() || pnode.get<CXXCtorInitializer>() ||
        pnode.get<CXXConstructorDecl>())
    {
      insert_before(ce, "&", {r});
      return;
    }
    block_ref(ret_key, "return value used in unsupported context", loc);
    return;
  }
  if (const auto *uo = dyn_cast<UnaryOperator>(p)) {
    if (uo->getOpcode() == UO_Deref) {
      edit(uo->getOperatorLoc(), 1, "", {r});
      return;
    }
    if (uo->getOpcode() == UO_LNot) {
      block_ref(ret_key, "return value null-checked", loc);
      return;
    }
    block_ref(ret_key, "return value used in unary operator", loc);
    return;
  }
  if (const auto *me = dyn_cast<MemberExpr>(p)) {
    if (me->isArrow() && me->getBase() == cur) {
      edit(arrow_loc(me), 2, ".", {r});
      return;
    }
  }
  if (const auto *ice = dyn_cast<ImplicitCastExpr>(p)) {
    if (ice->getCastKind() == CK_PointerToBoolean) {
      block_ref(ret_key, "return value null-checked", loc);
      return;
    }
  }
  if (const auto *bo = dyn_cast<BinaryOperator>(p)) {
    const Expr *other = bo->getLHS() == cur ? bo->getRHS() : bo->getLHS();
    if (bo->isEqualityOp() && other->isNullPointerConstant(
                                  ctx_, Expr::NPC_ValueDependentIsNotNull) != Expr::NPCK_NotNull)
    {
      block_ref(ret_key, "return value null-checked", loc);
      return;
    }
    if (bo->isAdditiveOp() || bo->isRelationalOp()) {
      block_ref(ret_key, "return value used in pointer arithmetic", loc);
      return;
    }
  }
  if (isa<ArraySubscriptExpr>(p)) {
    block_ref(ret_key, "return value subscripted", loc);
    return;
  }
  if (isa<UnaryExprOrTypeTraitExpr>(p)) {
    block_ref(ret_key, "return value in sizeof", loc);
    return;
  }
  if (isa<CompoundStmt>(p)) {
    /* Discarded result. */
    return;
  }
  if (const auto *co = dyn_cast<ConditionalOperator>(p)) {
    if (co->getCond() == cur) {
      block_ref(ret_key, "return value null-checked", loc);
      return;
    }
  }
  insert_before(ce, "&", {r});
}

/* -------------------------------------------------------------------- */
/** Frontend action. */

class ExtractConsumer : public ASTConsumer {
 public:
  ExtractConsumer(TUResult &result,
                  Preprocessor &pp,
                  std::vector<SkippedRange> &skipped,
                  SkippedRangeCollector *collector)
      : result_(result), pp_(pp), skipped_(skipped), collector_(collector)
  {
  }

  void HandleTranslationUnit(ASTContext &ctx) override
  {
    std::set<std::string> facts;
    const SourceManager &sm = ctx.getSourceManager();
    OptionalFileEntryRef main_file = sm.getFileEntryRefForID(sm.getMainFileID());
    collector_->mark_covered(main_file ? std::string(main_file->getName()) : "", facts);
    Extractor extractor(ctx, pp_, skipped_, facts);
    extractor.TraverseDecl(ctx.getTranslationUnitDecl());
    extractor.scan_instantiations(ctx.getTranslationUnitDecl());
    extractor.process_hypothetical();
    extractor.remaining_lexical_calls();
    extractor.finish_macro_edits(ctx.getTranslationUnitDecl());

    for (const SkippedRange &range : skipped_) {
      if (range.covered) {
        continue;
      }
      std::map<std::string, std::vector<unsigned>> positions;
      for (const auto &[name, offsets] : range.identifiers) {
        for (const unsigned offset : offsets) {
          positions[range.type_uses.count(offset) ? "~" + name : name].push_back(offset);
        }
      }
      std::set<std::string> names;
      for (const auto &[name, offsets] : positions) {
        names.insert(name);
      }
      facts.insert(region_fact(range.loc, names, range.file, &positions));
      for (size_t i = 0; i < range.defines.size(); i++) {
        facts.insert(join_fields({"SKD",
                                  range.defines[i],
                                  range.file,
                                  std::to_string(range.define_offsets[i])}));
      }
    }

    std::set<std::string> deps;
    for (auto it = sm.fileinfo_begin(); it != sm.fileinfo_end(); ++it) {
      llvm::SmallString<256> abs(it->first.getName());
      sm.getFileManager().makeAbsolutePath(abs);
      deps.insert(normalize_path(std::string(abs)));
    }
    result_.facts.assign(facts.begin(), facts.end());
    result_.dependencies.assign(deps.begin(), deps.end());
    result_.parsed = true;
  }

 private:
  TUResult &result_;
  Preprocessor &pp_;
  std::vector<SkippedRange> &skipped_;
  SkippedRangeCollector *collector_;
};

class ExtractAction : public ASTFrontendAction {
 public:
  explicit ExtractAction(TUResult &result) : result_(result) {}

  std::unique_ptr<ASTConsumer> CreateASTConsumer(CompilerInstance &ci, StringRef /*file*/) override
  {
    auto collector = std::make_unique<SkippedRangeCollector>(ci.getSourceManager(), skipped_);
    SkippedRangeCollector *collector_ptr = collector.get();
    ci.getPreprocessor().addPPCallbacks(std::move(collector));
    return std::make_unique<ExtractConsumer>(
        result_, ci.getPreprocessor(), skipped_, collector_ptr);
  }

 private:
  TUResult &result_;
  std::vector<SkippedRange> skipped_;
};

class ExtractActionFactory : public tooling::FrontendActionFactory {
 public:
  explicit ExtractActionFactory(TUResult &result) : result_(result) {}
  std::unique_ptr<FrontendAction> create() override
  {
    return std::make_unique<ExtractAction>(result_);
  }

 private:
  TUResult &result_;
};

}  // namespace

TUResult extract_translation_unit(const tooling::CompilationDatabase &db,
                                  const std::string &file,
                                  const std::vector<std::string> &extra_args)
{
  TUResult result;
  /* A physical file system with its own working directory: the default one
   * changes the process working directory, which races between threads. */
  tooling::ClangTool tool(db,
                          {file},
                          std::make_shared<PCHContainerOperations>(),
                          llvm::IntrusiveRefCntPtr<llvm::vfs::FileSystem>(
                              llvm::vfs::createPhysicalFileSystem().release()));
  tool.appendArgumentsAdjuster(
      tooling::getInsertArgumentAdjuster(extra_args, tooling::ArgumentInsertPosition::END));
  tool.setPrintErrorMessage(false);

  /* Collect errors instead of printing all diagnostics. Facts from a
   * translation unit with errors may be incomplete. */
  class ErrorConsumer : public DiagnosticConsumer {
   public:
    std::vector<std::string> errors;
    void HandleDiagnostic(DiagnosticsEngine::Level level, const Diagnostic &info) override
    {
      DiagnosticConsumer::HandleDiagnostic(level, info);
      if (level >= DiagnosticsEngine::Error && errors.size() < 5) {
        llvm::SmallString<256> message;
        info.FormatDiagnostic(message);
        std::string loc;
        if (info.hasSourceManager() && info.getLocation().isValid()) {
          loc = info.getLocation().printToString(info.getSourceManager()) + ": ";
        }
        errors.push_back(loc + std::string(message));
      }
    }
  } diag;
  tool.setDiagnosticConsumer(&diag);

  ExtractActionFactory factory(result);
  tool.run(&factory);
  result.errors = diag.errors;
  return result;
}

}  // namespace rr
