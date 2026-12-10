/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup gpu
 */

#include <algorithm>

#include "BLI_bit_vector.hh"
#include "BLI_map.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "shader_tool/lexit/lexit.hh"

namespace blender::gpu {

/* -------------------------------------------------------------------- */
/** \name Streaming Dead Code Eliminator.
 * \{ */

/* Token stream that parses (some) symbols definitions, build a graph of usage and then prune
 * unused function and structure definitions for a given set of entry point functions.
 *
 * The parser is not a full C parser. It relies on the following guarantees from the input:
 * - Structure declarations are not nested and are declared outside of functions.
 * - A type is only used as a function constructor call, a variable declaration, a function
 *   argument or a function return type.
 * - As in C, structures are declared before being used, which allows to tag usages on the fly
 *   while parsing (usages of an unknown structure name are not registered). */
struct PruningStream {
  using Token = lexit::Token;
  using TokenType = lexit::TokenType;
  using TokenAtom = lexit::TokenAtom;

 private:
  /* Data to output. Think of it as a lazy string builder. */
  Vector<StringRef> stream;
  /* Total output length. */
  size_t total_length = 0;
  /* Ranges of character in the stream to remove when constructing the result. */
  Vector<std::pair<int32_t, int32_t>> removals;

  /* Simple circular buffer to access last few token data. */
  class TokenHistoryBuffer {
   private:
    std::array<Token, 2> buffer;
    int head = 0;

   public:
    TokenHistoryBuffer(Token invalid) : buffer({invalid, invalid}) {}

    void push(Token tok)
    {
      buffer[head] = tok;
      head = (head + 1) % buffer.size();
    }

    /* Access elements from newest (0) to oldest (count-1). */
    const Token &operator[](int index) const
    {
      BLI_assert(index < buffer.size());
      int actual_index = (head + buffer.size() - index - 1) % buffer.size();
      return buffer[actual_index];
    }
  } token_history;

  struct FunctionDeclaration {
    Token type, name, end;
  };

  /* Structure declaration from the "struct" keyword up to the trailing semicolon included. */
  struct StructDeclaration {
    Token type, name, end;
  };

  struct FunctionGraph {
    Vector<FunctionDeclaration> declarations;
    /* Function call (from, to). */
    Vector<std::pair<TokenAtom, TokenAtom>> edges;
  } function_graph;

  struct StructGraph {
    Vector<StructDeclaration> declarations;
    /* Structure type usage (from, to). The "from" atom is the user of the type, which is either
     * a function atom, a structure atom, or 0 for a usage at global scope. */
    Vector<std::pair<TokenAtom, TokenAtom>> edges;
  } struct_graph;

  TokenAtom current_fn = 0;
  /* Atom of the structure currently being parsed, 0 when not inside a structure body. */
  TokenAtom current_struct = 0;

  /* Atoms of the symbols that are marked as used through the retain pragma. */
  Vector<TokenAtom> retained_types;

  /* State of the parser. Some section have DCE turned off because of unsupported syntax. */
  bool enabled_ = true;

  int stack_depth = 0;

  const TokenAtom return_atom;
  const TokenAtom thread_atom;
  const TokenAtom device_atom;
  const TokenAtom struct_atom;

  /* Bit vector allowing to filter atoms that designate builtin functions or constructors that we
   * should avoid creating graph for. */
  bits::BitVector<> builtin_atoms;
  /* Bit vector of atoms that designate a declared structure. Allows to detect a type usage with a
   * single bit test per word token. */
  bits::BitVector<> struct_atoms;

 public:
  PruningStream(Token invalid_tok,
                TokenAtom return_atom,
                TokenAtom thread_atom,
                TokenAtom device_atom,
                TokenAtom struct_atom,
                Span<TokenAtom> builtin_atoms)
      : token_history(invalid_tok),
        return_atom(return_atom),
        thread_atom(thread_atom),
        device_atom(device_atom),
        struct_atom(struct_atom),
        /* Reserve enough for all atoms, even generated ones during macro expansions. */
        builtin_atoms(0x10000),
        struct_atoms(0x10000)
  {
    for (auto atom : builtin_atoms) {
      /* Atom values can only be separated by at least 2 values. */
      this->builtin_atoms[atom / 2].set(true);
    }
  }

  void set_enabled_parsing(bool value)
  {
    enabled_ = value;
  }

  /**
   * Mark a symbol as used no matter what. Used by the "dead_code_elimination retain type" pragma
   * to keep structures that are only referenced by generated code located inside disabled sections
   * (e.g. the SSBO/UBO declarations). The traversal of the structure graph from the retained atom
   * keeps the nested types as well.
   */
  void retain_type(TokenAtom atom)
  {
    retained_types.append(atom);
  }

  /**
   * Checks if str is a contiguous continuation of the last inserted string ref.
   * If yes, merge it; else append str to the stream.
   */
  PruningStream &operator<<(StringRef str)
  {
    if (str.is_empty()) {
      return *this;
    }

    if (!stream.is_empty()) {
      StringRef &last = stream.last();
      /* Check if the memory addresses are contiguous */
      if (last.data() + last.size() == str.data()) {
        last = StringRef(last.data(), last.size() + str.size());
      }
      else {
        stream.append(str);
      }
    }
    else {
      stream.append(str);
    }

    total_length += str.size();
    return *this;
  }

  BLI_NOINLINE void parse_token(const Token tok)
  {
    if (!enabled_) {
      return;
    }
    parse_token_impl(set_start_char(tok));
  }

  BLI_NOINLINE void parse_token_range(const Token start, const Token end)
  {
    if (!enabled_) {
      return;
    }
    const char *start_char = start.str_with_whitespace().data();

    Token tok = start;

    /* Process first 2 token to avoid branching in the loop. */
    parse_token_impl(set_start_char(tok));
    if (tok == end) {
      return;
    }
    tok = tok.next();
    parse_token_impl(set_start_char(tok, start_char));
    if (tok == end) {
      return;
    }
    tok = tok.next();

    blender::IndexRange range(int(end) - int(tok) + 1);
    Span<TokenType> types(&tok.type(), range.size());

    for (int i : range) {
      switch (types[i]) {
        case TokenType::Word:
          if (current_fn != 0 || current_struct != 0) {
            /* The token history is not kept up to date inside this loop. The structure usage is
             * registered without checking the previous tokens, which can only lead to keeping
             * more structures than needed, but never to removing a used one. */
            process_word_usage(tok.next(i), false);
          }
          break;
        case TokenType::ParOpen:
          fill_token_history(tok.next(i), start_char);
          process_function();
          break;
        case TokenType::BracketOpen:
          fill_token_history(tok.next(i), start_char);
          process_bracket_open();
          break;
        case TokenType::Comma:
          if (current_fn == 0 && current_struct == 0) {
            fill_token_history(tok.next(i), start_char);
            process_global_type_usage();
          }
          break;
        case TokenType::BracketClose:
          stack_depth -= (current_fn != 0 || current_struct != 0);
          ATTR_FALLTHROUGH;
        case TokenType::SemiColon:
          /* Finding a semicolon in global scope after a function signature means that this is
           * a forward declaration. Step out of function in this case. */
          if (current_fn == 0 && current_struct == 0) {
            fill_token_history(tok.next(i), start_char);
            process_global_type_usage();
          }
          register_declaration_end(set_start_char(tok.next(i), start_char));
          break;
        default:
          break;
      }
    }

    /* Register last two tokens. */
    token_history.push(set_start_char(end.prev(), start_char));
    token_history.push(set_start_char(end, start_char));
  }

  std::string str() const
  {
    if (total_length == 0) {
      return {};
    }

    std::string result;
    result.reserve(total_length);

    size_t global_offset = 0;
    const auto *rem_it = removals.begin();

    for (const auto &segment : stream) {
      size_t seg_idx = 0;
      /* Process the current segment until we reach its end */
      while (seg_idx < segment.size()) {
        size_t current_global_pos = global_offset + seg_idx;
        /* If no active removals remain, copy the rest of the segment. */
        if (rem_it == removals.end()) {
          result.append(segment, seg_idx, std::string::npos);
          break;
        }

        auto [r_start, r_end] = *rem_it;
        /* Safety check: ensure we haven't somehow passed the removal (if unsorted) */
        BLI_assert(current_global_pos < r_end);

        if (current_global_pos < r_start) {
          /* We are before the removal starts.
           * Copy until the segment ends OR the removal starts */
          size_t len = std::min(size_t(segment.size()) - seg_idx, r_start - current_global_pos);
          result.append(segment, seg_idx, len);
          seg_idx += len;
          continue;
        }

        /* We are inside the removal range.
         * Process until the segment ends OR the removal ends */
        size_t len = std::min(size_t(segment.size()) - seg_idx, r_end - current_global_pos);
        /* Replace the removed chunk by newlines. */
        std::string_view chunk(segment.data() + seg_idx, len);
        size_t newlines = std::count(chunk.begin(), chunk.end(), '\n');
        result.append(newlines, '\n');
        seg_idx += len;
        /* If we reached the end of this removal range, move to the next one */
        if (global_offset + seg_idx >= r_end) {
          ++rem_it;
        }
      }
      /* Update global offset before moving to next segment */
      global_offset += segment.size();
    }

    return result;
  }

  void optimize(const Span<TokenAtom> entry_points)
  {
    const Set<TokenAtom> used = compute_used_symbols(entry_points);

    prune_unused_functions(used);
    prune_unused_structs(used);

    /* Each prune function appends its removals in ascending order, but both kinds of removals are
     * interleaved inside the stream. The result generation expects the removals to be sorted. */
    std::ranges::sort(removals,
                      [](const std::pair<int32_t, int32_t> &a,
                         const std::pair<int32_t, int32_t> &b) { return a.first < b.first; });
  }

 private:
  Token set_start_char(Token tok, const char *start_offset = nullptr)
  {
    int offset = start_offset ? tok.str_with_whitespace().data() - start_offset : 0;
    tok.flag = int32_t(this->total_length + offset);
    return tok;
  }

  /**
   * Fill the token history with the 2 last relevant tokens before #curr. Used inside the fast
   * loop of #parse_token_range where the history is not kept up to date.
   */
  void fill_token_history(const Token curr, const char *start_char)
  {
    Token prev_1 = curr.prev();
    while (prev_1.type() == lexit::NewLine) {
      prev_1 = prev_1.prev();
    }
    Token prev_2 = prev_1.prev();
    while (prev_2.type() == lexit::NewLine) {
      prev_2 = prev_2.prev();
    }
    token_history.push(set_start_char(prev_2, start_char));
    token_history.push(set_start_char(prev_1, start_char));
  }

  BLI_INLINE_METHOD void parse_token_impl(const Token tok)
  {
    switch (tok.type()) {
      case TokenType::NewLine:
        return;
      case TokenType::Word:
        if (current_fn != 0 || current_struct != 0) {
          process_word_usage(tok, true);
        }
        break;
      case TokenType::ParOpen:
        process_function();
        break;
      case TokenType::BracketOpen:
        process_bracket_open();
        break;
      case TokenType::Comma:
        if (current_fn == 0 && current_struct == 0) {
          process_global_type_usage();
        }
        break;
      case TokenType::BracketClose:
        stack_depth -= (current_fn != 0 || current_struct != 0);
        ATTR_FALLTHROUGH;
      case TokenType::SemiColon:
        /* Finding a semicolon in global scope after a function signature means that this is
         * a forward declaration. Step out of function in this case. */
        if (current_fn == 0 && current_struct == 0) {
          process_global_type_usage();
        }
        register_declaration_end(tok);
        break;
      default:
        break;
    }
    token_history.push(tok);
  }

  void process_function()
  {
    Token name_tok = token_history[0];
    if (name_tok.type() != TokenType::Word) {
      return;
    }

    Token type_tok = token_history[1];

    /* Filter MSL & GLSL specific identifiers that could have confused the parser. */
    if (type_tok.atom() == thread_atom || type_tok.atom() == device_atom) {
      return;
    }
    if (builtin_atoms[name_tok.atom() / 2]) {
      return;
    }

    if (type_tok.type() == TokenType::Word && type_tok.atom() != return_atom) {
      register_function_declaration(type_tok, name_tok);
      /* A structure used as a return type is a usage made by the declared function. */
      if (is_struct_atom(type_tok.atom())) {
        struct_graph.edges.append_as(name_tok.atom(), type_tok.atom());
      }
    }
    else if (current_fn != 0) {
      register_function_call(name_tok);
    }
  }

  /**
   * A bracket open either starts the body of a function signature (already handled by
   * #process_function) or the body of a structure declaration, which looks like "struct Name {".
   */
  void process_bracket_open()
  {
    if (current_fn == 0 && current_struct == 0) {
      Token name_tok = token_history[0];
      if (name_tok.type() == TokenType::Word && name_tok.atom() != struct_atom &&
          token_history[1].atom() == struct_atom)
      {
        register_struct_declaration(token_history[1], name_tok);
      }
    }
    stack_depth += (current_fn != 0 || current_struct != 0);
  }

  /**
   * Register the usage of a structure type made inside a function or inside a structure body.
   * Inside those scopes any word can designate a type, so the detection is a simple bit test
   * against the declared structure names. Missing a possible usage would remove a used structure,
   * which is why an over-approximation is preferred when the token history is not up to date.
   *
   * \param history_valid: Whether the token history holds the tokens preceding #tok.
   */
  void process_word_usage(const Token tok, const bool history_valid)
  {
    if (!is_struct_atom(tok.atom())) {
      return;
    }
    if (history_valid) {
      /* Skip member access like "foo.field" where the field name would shadow a type name. */
      if (token_history[0].type() == TokenType::Dot) {
        return;
      }
    }
    const TokenAtom user = (current_fn != 0) ? current_fn : current_struct;
    struct_graph.edges.append_as(user, tok.atom());
  }

  /**
   * Detects a global variable declaration of the form "Type name" terminated by a comma or a
   * semicolon. As global variables are always kept, such usage marks the type as used directly
   * (edge from the global scope). */
  void process_global_type_usage()
  {
    Token name_tok = token_history[0];
    if (name_tok.type() != TokenType::Word) {
      return;
    }
    Token type_tok = token_history[1];
    if (type_tok.type() != TokenType::Word || !is_struct_atom(type_tok.atom())) {
      return;
    }
    /* Atom 0 designates the global scope. */
    struct_graph.edges.append_as(0, type_tok.atom());
  }

  bool is_struct_atom(const TokenAtom atom) const
  {
    return atom < struct_atoms.size() && struct_atoms[atom];
  }

  BLI_INLINE_METHOD void register_declaration_end(Token tok)
  {
    if (stack_depth != 0) {
      return;
    }
    if (current_fn != 0) {
      function_graph.declarations.last().end = tok;
      current_fn = 0;
      return;
    }
    if (current_struct != 0) {
      /* The structure body is closed by the last bracket, but its declaration ends with the
       * trailing semicolon, which is removed together with the body. */
      if (tok.type() != TokenType::SemiColon) {
        return;
      }
      struct_graph.declarations.last().end = tok;
      current_struct = 0;
    }
  }

  /* Register function declaration at this token position.
   * Associate ID with the token string if first encountering the symbol.
   * Does not differentiate overloads. */
  void register_function_declaration(Token type_tok, Token name_tok)
  {
    BLI_assert_msg(function_graph.declarations.is_empty() ||
                       function_graph.declarations.last().name.flag !=
                           function_graph.declarations.last().end.flag,
                   "Missing call to register_declaration_end");

    function_graph.declarations.append(FunctionDeclaration{type_tok, name_tok, name_tok});
    current_fn = name_tok.atom();
  }

  /* Register a structure declaration starting at the "struct" keyword up to its trailing
   * semicolon. Only the named declarations are registered as the anonymous ones cannot be
   * referenced by name. */
  void register_struct_declaration(Token struct_kw_tok, Token name_tok)
  {
    BLI_assert_msg(struct_graph.declarations.is_empty() ||
                       struct_graph.declarations.last().name.flag !=
                           struct_graph.declarations.last().end.flag,
                   "Missing call to register_declaration_end");

    struct_graph.declarations.append(StructDeclaration{struct_kw_tok, name_tok, name_tok});
    current_struct = name_tok.atom();
    if (current_struct < struct_atoms.size()) {
      struct_atoms[current_struct].set(true);
    }
  }

  /* Register a function call made inside the body of a function by creating an edge inside the
   * graph. */
  void register_function_call(Token name_tok)
  {
    function_graph.edges.append_as(current_fn, name_tok.atom());
  }

  Map<TokenAtom, Vector<TokenAtom>> build_adjacency(Span<std::pair<TokenAtom, TokenAtom>> edges,
                                                    const size_t declarations_count)
  {
    Map<TokenAtom, Vector<TokenAtom>> adj;
    adj.reserve(declarations_count);
    for (const auto &[from, to] : edges) {
      adj.lookup_or_add_default(from).append(to);
    }
    return adj;
  }

  /**
   * Traverse the function call graph and the structure usage graph from the entry points (plus the
   * global scope) in order to find every symbol that is still reachable. */
  Set<TokenAtom> compute_used_symbols(const Span<TokenAtom> &roots)
  {
    Set<TokenAtom> used;
    used.reserve(function_graph.declarations.size() + struct_graph.declarations.size());

    Map<TokenAtom, Vector<TokenAtom>> fn_adj = build_adjacency(function_graph.edges,
                                                               function_graph.declarations.size());
    Map<TokenAtom, Vector<TokenAtom>> type_adj = build_adjacency(struct_graph.edges,
                                                                 struct_graph.declarations.size());

    std::vector<TokenAtom> stack;
    stack.reserve(64);

    const auto add_to_stack = [&](TokenAtom atom) {
      if (used.add(atom)) {
        stack.push_back(atom);
      }
    };

    for (TokenAtom root : roots) {
      add_to_stack(root);
    }
    for (TokenAtom retained : retained_types) {
      add_to_stack(retained);
    }
    /* Atom 0 is the origin of the usages made at global scope, which are always kept. */
    add_to_stack(0);

    while (!stack.empty()) {
      TokenAtom f = stack.back();
      stack.pop_back();

      const auto *calls = fn_adj.lookup_ptr(f);
      if (calls != nullptr) {
        for (TokenAtom callee : *calls) {
          add_to_stack(callee);
        }
      }

      const auto *types = type_adj.lookup_ptr(f);
      if (types != nullptr) {
        for (TokenAtom type : *types) {
          add_to_stack(type);
        }
      }
    }

    return used;
  }

  void prune_unused_functions(const Set<TokenAtom> &used)
  {
    for (auto [type_tok, name_tok, end_tok] : function_graph.declarations) {
      if (used.contains(name_tok.atom())) {
        continue;
      }

      if (name_tok.flag == end_tok.flag) {
        removals.clear();
        BLI_assert("Bug in parser, function name not detected");
        break;
      }

      remove_range(type_tok.flag, end_tok.flag + 1);
    }
  }

  void prune_unused_structs(const Set<TokenAtom> &used)
  {
    for (const StructDeclaration &decl : struct_graph.declarations) {
      if (used.contains(decl.name.atom())) {
        continue;
      }

      if (decl.name.flag == decl.end.flag) {
        /* The closing "};" of the declaration was never seen, which happens when parsing got
         * disabled before the end of the declaration (e.g. the MSL wrapper class whose members
         * are emitted in a disabled section). Without the full range the removal is unsafe, so
         * keep the declaration. Contrary to functions, this is not a parser bug. */
        continue;
      }

      remove_range(decl.type.flag, decl.end.flag + 1);
    }
  }

  /* Remove a range of character from the final string but keeping spaces. */
  void remove_range(int start_char, int end_char)
  {
    removals.append_as(start_char, end_char);
  }
};

/** \} */

}  // namespace blender::gpu
