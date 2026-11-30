/* Global solver: decides which slots become const or references.
 *
 * All decisions start out true and are falsified until a fixpoint is
 * reached (greatest fixpoint). This handles dependency chains and cycles, for
 * example recursive functions or functions passing a pointer to each other. */

#include "solve.hh"
#include "facts.hh"

#include "llvm/Support/FileSystem.h"
#include "llvm/Support/MemoryBuffer.h"
#include "llvm/Support/raw_ostream.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace rr {

namespace {

enum class FlowKind { NonNull, Null, Unknown, Slot };

struct Reason {
  std::string text;
  std::string loc;
  /* Slot this reason depends on, if any. */
  int dep = -1;
};

/**
 * Reasons that reflect what the code does (mutation, null, arithmetic), as
 * opposed to what the tool can not prove. Hard reasons are not worth
 * listing as near misses.
 */
bool is_hard_reason(const std::string &text)
{
  static const char *prefixes[] = {
      "assigned",
      "modified",
      "calls non-const method",
      "deleted",
      "passed as non-const",
      "passed by reference to pointer",
      "address of pointer taken",
      "type can not",
      "definition not analyzed",
      "declaration not analyzed",
      "skipped by hint",
      "null passed",
      "pointer arithmetic",
      "pointer modified",
      "pointer comparison",
      "array subscript",
      "receives array",
      "reassigned",
      "only used as pointer value",
      "sizeof of pointer",
      "address taken",
      "main function",
      "operator new or delete",
      "parameter pack",
      "extern \"C\"",
      "type not selected",
      "edit not possible",
  };
  for (const char *prefix : prefixes) {
    if (text.compare(0, strlen(prefix), prefix) == 0) {
      return true;
    }
  }
  return false;
}

struct Flow {
  FlowKind kind;
  int src = -1;
  std::string loc;
};

struct Dep {
  int slot;
  std::string loc;
};

struct Lit {
  char var; /* 'C', 'R', 'D', or 'A' and 'F' for unsized and fixed size arrays. */
  bool neg;
  int slot;
};

struct EditFact {
  Edit edit;
  std::string loc;
  std::vector<Lit> lits;
  bool editable = false;
  std::string why;
};

struct Slot {
  std::string key;
  char kind = 0;
  std::string fkey;
  std::string fname;
  std::string qualname;
  std::string pname;
  std::string file;
  int line = 0;

  bool known = false;
  bool const_candidate = false;
  bool ref_candidate = false;
  bool pure_virtual = false;
  bool has_body = false;
  bool deref = false;
  bool in_target = false;
  std::string pointee;
  /* Class of a method, empty for other functions. */
  std::string class_name;

  /* Unconditionally passed to these parameters, dereferenced if they are. */
  std::vector<int> deref_pass;

  /* Dereferenced or member accessed, so a reference is an improvement. */
  bool direct_use = false;
  /* Passed to these parameters, which also count as a use if they become references. */
  std::vector<int> pass_to;

  /* Arrays: subscripted, sizes and texts of arrays passed in, pointer parameters
   * passed in, other values passed in, and impossible array edits. */
  bool subscripted = false;
  std::vector<std::pair<std::string, std::string>> array_sizes;
  std::vector<int> array_from;
  bool array_other = false;
  bool array_edit_blocked = false;
  bool fixed_edit_blocked = false;
  /* Called from code that is not parsed, edited lexically. */
  bool lexical_caller = false;

  std::vector<Reason> const_blocks;
  std::vector<Reason> ref_blocks;
  std::vector<Dep> const_deps;
  std::vector<Flow> flows;
  std::vector<std::string> macros;
  /* Macros only affecting const, the variable is dereferenced in the argument. */
  std::vector<std::string> const_macros;

  /* Hints. */
  bool force_const = false;
  bool force_ref = false;
  bool assume_nonnull = false;
  bool skip_const = false;
  bool skip_ref = false;
};

std::string relative_path(const std::string &path)
{
  static const std::string prefix = []() {
    llvm::SmallString<256> cwd, real;
    if (llvm::sys::fs::current_path(cwd)) {
      return std::string();
    }
    if (!llvm::sys::fs::real_path(cwd, real)) {
      cwd = real;
    }
    return std::string(cwd) + "/";
  }();
  if (!prefix.empty() && path.compare(0, prefix.size(), prefix) == 0) {
    return path.substr(prefix.size());
  }
  return path;
}

std::string relative_loc(const std::string &loc)
{
  return relative_path(loc);
}

}  // namespace

struct Solver::Impl {
  SolveOptions options;
  std::unordered_set<std::string> seen;

  std::vector<Slot> slots;
  std::unordered_map<std::string, int> slot_index;
  std::vector<EditFact> edits;

  std::unordered_map<std::string, std::vector<Reason>> function_blocks;
  /** Dependent call names with their template pattern and location. */
  std::vector<std::array<std::string, 3>> dependent_calls;
  std::unordered_set<std::string> instantiated_patterns;
  /** Dependent call arguments, delegated when instantiated and never blocked. */
  std::unordered_set<std::string> dependent_args_instantiated;
  std::unordered_set<std::string> dependent_args_blocked;
  std::vector<std::array<std::string, 3>> dependent_arg_slots;
  /** Per slot index, for D: literals. */
  std::vector<char> delegated;
  /** Dependent call names that can't be resolved through instantiations, with location. */
  std::unordered_map<std::string, std::string> dependent_names;
  std::vector<std::unordered_set<std::string>> skipped_regions;
  /** Location or file of each skipped region, for reporting. */
  std::vector<std::string> skipped_region_ids;
  std::unordered_map<std::string, std::vector<int>> skipped_name_regions;
  std::unordered_set<std::string> skipped_defines;
  /**
   * Inactive regions are ignored when active in another inclusion of the file,
   * in any translation unit: inclusions per file, and skipped content ranges
   * per "file|inclusion".
   */
  std::unordered_map<std::string, std::vector<std::string>> inclusions;
  std::unordered_map<std::string, std::vector<std::pair<unsigned, unsigned>>> skipped_content;
  struct RegionBlock {
    std::string key;
    bool ref;
    Reason reason;
    std::string file;
    /** Offset of the variable declaration, which must be active too. */
    std::string decl;
    std::string positions;
  };
  std::vector<RegionBlock> region_blocks;
  /** Identifiers of inactive regions: id, names with positions and file. */
  std::vector<std::array<std::string, 3>> region_names;
  /** Macros defined in inactive regions: name, file and position. */
  std::vector<std::array<std::string, 3>> region_defines;
  /** Distinct sets of skipped content ranges per file, one per configuration. */
  mutable std::unordered_map<std::string, std::vector<std::vector<std::pair<unsigned, unsigned>>>>
      file_configs;
  mutable std::unordered_map<std::string, bool> covered_positions;
  bool positions_active(const std::string &file,
                        const std::string &positions,
                        const std::string &decl = "") const;
  /**
   * Slots bound to the same call argument text in different translation units,
   * and whether one is not a slot. They must agree on references.
   */
  std::unordered_map<std::string, std::pair<std::set<int>, bool>> call_sites;
  std::vector<std::vector<int>> ref_together;
  /** Calls found by lexing inactive and unparsed code. */
  struct LexCall {
    std::string name;
    std::string file;
    unsigned offset;
    std::vector<std::string> args;
  };
  std::vector<LexCall> lexical_calls;
  /** Function definitions and declarations found by lexing, args are the parameters. */
  std::vector<LexCall> lexical_definitions;
  /** Functions by qualified name, with their number of parameters. */
  std::vector<std::tuple<std::string, std::string, int>> functions_by_qualname;
  /** Functions by unqualified name, with their number of parameters. */
  std::unordered_map<std::string, std::vector<std::pair<std::string, int>>> functions_by_name;
  /** Lexical calls resolved to a function, which no longer block it by name. */
  std::set<std::pair<std::string, unsigned>> resolved_calls;
  /** Lexical calls not resolved, with their number of arguments. They only
   * block functions with that many parameters. */
  std::map<std::pair<std::string, unsigned>, int> unresolved_calls;
  std::unordered_map<std::string, std::map<int, std::string>> unresolved_call_regions;
  std::unordered_map<std::string, int> function_arity;
  /** Functions with parameters that depend on the configuration. */
  std::unordered_set<std::string> config_signatures;
  void resolve_lexical_calls();
  void index_skipped_names();
  /** Function pointer types with names of fields, variables and typedefs of that type. */
  struct FnTypeName {
    std::string fkey;
    std::string name;
    std::string class_name;
  };
  std::vector<FnTypeName> fn_type_names;
  /** Overloads by scope, name and arity, with their signatures. */
  std::map<std::string, std::map<std::string, std::vector<std::string>>> overloads;
  /** File of overloads with internal linkage, which don't overload those of other files. */
  std::unordered_map<std::string, std::string> overload_files;
  bool unrelated_overloads(const std::string &a, const std::string &b) const
  {
    const std::string &file_a = overload_files.at(a);
    const std::string &file_b = overload_files.at(b);
    return !file_a.empty() && !file_b.empty() && file_a != file_b;
  }
  std::vector<std::pair<int, int>> links;
  std::unordered_map<std::string, int> declaration_locations;

  /* Per group root. */
  std::vector<int> parent;
  std::vector<char> is_const;
  std::vector<char> is_ref;
  std::vector<char> is_nonnull;
  /* Per group root: array syntax, and the size text for fixed size arrays. */
  std::vector<char> is_array;
  std::vector<char> is_fixed;
  std::vector<std::string> fixed_size;
  void compute_arrays();
  bool in_array_paths(const Slot &s) const;
  std::vector<std::vector<Reason>> const_edit_reasons;
  std::vector<std::vector<Reason>> ref_edit_reasons;
  std::vector<std::vector<int>> members;

  int slot(const std::string &key)
  {
    auto it = slot_index.find(key);
    if (it != slot_index.end()) {
      return it->second;
    }
    const int index = int(slots.size());
    slots.emplace_back();
    slots.back().key = key;
    slot_index[key] = index;
    return index;
  }

  int find(int i)
  {
    while (parent[i] != i) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  }
  int find(int i) const
  {
    while (parent[i] != i) {
      i = parent[i];
    }
    return i;
  }

  /** Slot included in reports, see SolveOptions::only. */
  bool reported(const Slot &s) const
  {
    if (options.only.empty()) {
      return true;
    }
    for (const std::string &only : options.only) {
      if (s.file.compare(0, only.size(), only) == 0) {
        return true;
      }
    }
    return false;
  }

  bool in_targets(const std::string &file) const
  {
    for (const std::string &target : options.targets) {
      if (file.compare(0, target.size(), target) == 0 &&
          (file.size() == target.size() || file[target.size()] == '/' || target.back() == '/'))
      {
        return true;
      }
    }
    return false;
  }

  std::string display(int i) const
  {
    const Slot &s = slots[i];
    if (!s.known) {
      return s.key;
    }
    if (s.pname.empty()) {
      /* Unnamed parameter, use the index. */
      const size_t hash = s.key.rfind('#');
      return s.qualname + ":" + (hash != std::string::npos ? s.key.substr(hash + 1) : "?");
    }
    return s.qualname + ":" + s.pname;
  }

  std::string location(int i) const
  {
    const Slot &s = slots[i];
    return relative_path(s.file) + ":" + std::to_string(s.line);
  }

  void add_line(const std::string &line);
  std::string in_inactive_code(const Slot &s) const;
  void prepare();
  void parse_hints();
  void parse_hints_file(const std::string &path);
  void run();
  bool lit_true(const Lit &lit) const;
  bool edit_active(const EditFact &e) const;
  void falsify(const EditFact &e, const std::string &reason);
  bool check_conflicts();

  bool type_selected(const Slot &s) const;
  bool const_static_ok(const Slot &s) const;
  bool ref_static_ok(const Slot &s) const;
  bool ref_used(int root) const;
  bool group_deref_proof(int root, const std::vector<char> &proof) const;

  std::vector<Reason> const_reasons(int i) const;
  std::vector<Reason> ref_reasons(int i) const;
  std::vector<Reason> nonnull_reasons(int i) const;
  std::vector<int> match(const std::string &pattern) const;
  void explain_slot(int i, std::ostringstream &out) const;
};

/* -------------------------------------------------------------------- */
/** Loading. */

void Solver::Impl::add_line(const std::string &line)
{
  if (line.empty() || !seen.insert(line).second) {
    return;
  }
  const std::vector<std::string_view> f = split_fields(line);
  const std::string_view type = f[0];
  auto str = [&](size_t i) { return i < f.size() ? std::string(f[i]) : std::string(); };

  if (type == "S" && f.size() >= 10) {
    Slot &s = slots[slot(str(1))];
    if (!s.known) {
      s.known = true;
      s.kind = f[2].empty() ? 0 : f[2][0];
      s.fkey = str(3);
      s.fname = str(4);
      s.qualname = str(5);
      s.pname = str(6);
      s.file = str(7);
      s.line = std::atoi(str(8).c_str());
    }
    const std::string flags = str(9);
    s.pointee = str(10);
    s.class_name = str(11);
    s.const_candidate |= flags.find('c') != std::string::npos;
    s.ref_candidate |= flags.find('r') != std::string::npos;
    s.pure_virtual |= flags.find('v') != std::string::npos;
  }
  else if (type == "B") {
    slots[slot(str(1))].has_body = true;
  }
  else if (type == "CB") {
    slots[slot(str(1))].const_blocks.push_back({str(2), str(3)});
  }
  else if (type == "CD") {
    const int dep = slot(str(2));
    slots[slot(str(1))].const_deps.push_back({dep, str(3)});
  }
  else if (type == "RB") {
    slots[slot(str(1))].ref_blocks.push_back({str(2), str(3)});
  }
  else if (type == "RD") {
    slots[slot(str(1))].deref = true;
  }
  else if (type == "RDP") {
    const int to = slot(str(2));
    slots[slot(str(1))].deref_pass.push_back(to);
  }
  else if (type == "RU") {
    slots[slot(str(1))].direct_use = true;
  }
  else if (type == "RP") {
    const int to = slot(str(2));
    slots[slot(str(1))].pass_to.push_back(to);
  }
  else if (type == "F") {
    Flow flow;
    const std::string kind = str(2);
    flow.loc = str(3);
    if (kind == "nonnull") {
      flow.kind = FlowKind::NonNull;
    }
    else if (kind == "null") {
      flow.kind = FlowKind::Null;
    }
    else if (kind == "slot") {
      flow.kind = FlowKind::Slot;
      flow.src = slot(str(4));
    }
    else {
      flow.kind = FlowKind::Unknown;
    }
    slots[slot(str(1))].flows.push_back(flow);
  }
  else if (type == "G") {
    links.emplace_back(slot(str(1)), slot(str(2)));
  }
  else if (type == "DL") {
    /* Slots declared at the same location share source text. */
    const int s = slot(str(1));
    auto [it, inserted] = declaration_locations.emplace(str(2), s);
    if (!inserted && it->second != s) {
      links.emplace_back(it->second, s);
    }
  }
  else if (type == "FB") {
    function_blocks[str(1)].push_back({str(2), str(3)});
  }
  else if (type == "FTN") {
    fn_type_names.push_back({str(1), str(2), str(3)});
  }
  else if (type == "E" && f.size() >= 6) {
    EditFact e;
    e.edit.file = str(1);
    e.edit.offset = unsigned(std::atoi(str(2).c_str()));
    e.edit.length = unsigned(std::atoi(str(3).c_str()));
    e.edit.text = str(4);
    e.loc = str(5);
    for (size_t i = 6; i < f.size(); i++) {
      std::string_view lit = f[i];
      Lit l;
      l.neg = !lit.empty() && lit[0] == '!';
      if (l.neg) {
        lit.remove_prefix(1);
      }
      if (lit.size() < 3) {
        continue;
      }
      l.var = lit[0];
      l.slot = slot(std::string(lit.substr(2)));
      e.lits.push_back(l);
    }
    edits.push_back(std::move(e));
  }
  else if (type == "AS") {
    slots[slot(str(1))].subscripted = true;
  }
  else if (type == "AF") {
    slots[slot(str(1))].array_sizes.emplace_back(str(2), str(3));
  }
  else if (type == "AP") {
    const int from = slot(str(2));
    slots[slot(str(1))].array_from.push_back(from);
  }
  else if (type == "AX") {
    slots[slot(str(1))].array_other = true;
  }
  else if (type == "MU") {
    slots[slot(str(1))].macros.push_back(str(2));
  }
  else if (type == "MUC") {
    slots[slot(str(1))].const_macros.push_back(str(2));
  }
  else if (type == "O") {
    {
      const std::string signature = str(2);
      std::vector<std::string> types;
      size_t begin = 0;
      for (size_t end; (end = signature.find(';', begin)) != std::string::npos; begin = end + 1) {
        types.push_back(signature.substr(begin, end - begin));
      }
      types.push_back(signature.substr(begin));
      overloads[str(1) + "\t" + std::to_string(types.size())][str(3)] = types;
      overload_files[str(3)] = str(4);
    }
    const std::string qualname = str(1);
    const size_t scope = qualname.rfind("::");
    const std::string fname = scope == std::string::npos ? qualname : qualname.substr(scope + 2);
    const std::string signature = str(2);
    functions_by_name[fname].emplace_back(
        str(3), int(std::count(signature.begin(), signature.end(), ';')));
    function_arity[str(3)] = int(std::count(signature.begin(), signature.end(), ';'));
    functions_by_qualname.emplace_back(qualname, str(3), function_arity[str(3)]);
  }
  else if (type == "FS") {
    config_signatures.insert(str(1));
  }
  else if (type == "LD") {
    /* The offset of ")" is kept as the first argument. */
    LexCall call{str(1), str(2), unsigned(std::stoul(str(3))), {}};
    for (size_t i = 5; i < f.size(); i++) {
      call.args.emplace_back(f[i]);
    }
    lexical_definitions.push_back(std::move(call));
  }
  else if (type == "LC") {
    LexCall call{str(1), str(2), unsigned(std::stoul(str(3))), {}};
    for (size_t i = 5; i < f.size(); i++) {
      call.args.emplace_back(f[i]);
    }
    lexical_calls.push_back(std::move(call));
  }
  else if (type == "DN") {
    /* Dependent calls in other code are covered by the instantiation scan,
     * only calls in target code could need edits for the pattern. */
    const std::string loc = str(2);
    const std::string file = loc.substr(0, loc.find(':'));
    if (loc.empty() || file == "?" || in_targets(file)) {
      dependent_calls.push_back({str(1), loc, f.size() > 3 ? str(3) : std::string()});
    }
  }
  else if (type == "DI") {
    instantiated_patterns.insert(str(1));
  }
  else if (type == "DCI") {
    dependent_args_instantiated.insert(str(1));
  }
  else if (type == "DCB") {
    dependent_args_blocked.insert(str(1));
  }
  else if (type == "DCS") {
    dependent_arg_slots.push_back({str(1), str(2), str(3)});
  }
  else if (type == "SKR") {
    /* Indexed in prepare(), when coverage by other inclusions is known. */
    region_names.push_back({str(1), str(2), str(3)});
  }
  else if (type == "SKD") {
    region_defines.push_back({str(1), str(2), str(3)});
  }
  else if (type == "INC") {
    const std::string field = str(1);
    const size_t sep = field.find('|');
    inclusions[field.substr(0, sep)].push_back(field.substr(sep + 1));
  }
  else if (type == "SKC") {
    const std::string field = str(1);
    const size_t end_sep = field.rfind('|');
    const size_t begin_sep = field.rfind('|', end_sep - 1);
    skipped_content[field.substr(0, begin_sep)].emplace_back(
        unsigned(std::stoul(field.substr(begin_sep + 1, end_sep - begin_sep - 1))),
        unsigned(std::stoul(field.substr(end_sep + 1))));
  }
  else if (type == "CS") {
    auto &site = call_sites[str(1)];
    if (str(2).empty()) {
      site.second = true;
    }
    else {
      site.first.insert(slot(str(2)));
    }
  }
  else if (type == "CBR" || type == "RBR") {
    region_blocks.push_back({str(1), type == "RBR", {str(2), str(3)}, str(4), str(5), str(6)});
  }
}

/**
 * Function name appears in inactive code or an unparsed file. For methods the
 * class name must appear in the same region, to not match every method with a
 * common name like "find".
 */
std::string Solver::Impl::in_inactive_code(const Slot &s) const
{
  /* Free functions can't be named as members, like "geom->is_mesh()". */
  if (s.class_name.empty()) {
    for (const std::string &name : {s.fname, "~" + s.fname}) {
      auto it = skipped_name_regions.find(name);
      if (it != skipped_name_regions.end()) {
        return skipped_region_ids[it->second[0]];
      }
    }
    /* Calls that could not be resolved, with as many arguments as parameters. */
    auto calls = unresolved_call_regions.find(s.fname);
    auto arity = function_arity.find(s.fkey);
    if (calls != unresolved_call_regions.end()) {
      for (const auto &[args, region] : calls->second) {
        /* Fewer arguments with default arguments, or any number when the
         * parameters depend on the configuration. */
        if (arity == function_arity.end() || args <= arity->second ||
            config_signatures.count(s.fkey))
        {
          return relative_path(region);
        }
      }
    }
    return "";
  }
  /* Methods and fields, only when the class is named in the same region.
   * Constructors are not called by a type use, like "Class *". */
  const bool constructor = s.fname == s.class_name;
  for (const std::string &name : {s.fname, "." + s.fname, "~" + s.fname}) {
    if (constructor && name[0] != s.fname[0]) {
      continue;
    }
    auto it = skipped_name_regions.find(name);
    if (it == skipped_name_regions.end()) {
      continue;
    }
    for (const int region : it->second) {
      if (skipped_regions[region].count(s.class_name) ||
          skipped_regions[region].count("~" + s.class_name))
      {
        return skipped_region_ids[region];
      }
    }
  }
  return "";
}

/**
 * All comma separated #positions in #file are active in some configuration that
 * also has #decl active, so code there was analyzed.
 */
bool Solver::Impl::positions_active(const std::string &file,
                                    const std::string &positions,
                                    const std::string &decl) const
{
  if (file.empty() || positions.empty()) {
    return false;
  }
  const std::string memo_key = file + "|" + positions + "|" + decl;
  auto memo = covered_positions.find(memo_key);
  if (memo != covered_positions.end()) {
    return memo->second;
  }

  auto configs_it = file_configs.find(file);
  if (configs_it == file_configs.end()) {
    std::set<std::vector<std::pair<unsigned, unsigned>>> unique;
    auto it = inclusions.find(file);
    if (it != inclusions.end()) {
      for (const std::string &inclusion : it->second) {
        auto ranges = skipped_content.find(file + "|" + inclusion);
        std::vector<std::pair<unsigned, unsigned>> config;
        if (ranges != skipped_content.end()) {
          config = ranges->second;
        }
        std::sort(config.begin(), config.end());
        unique.insert(std::move(config));
      }
    }
    configs_it = file_configs.emplace(file, std::vector(unique.begin(), unique.end())).first;
  }

  auto inside = [](const std::vector<std::pair<unsigned, unsigned>> &config, const unsigned p) {
    for (const auto &[begin, end] : config) {
      if (begin <= p && p < end) {
        return true;
      }
    }
    return false;
  };
  const bool has_decl = !decl.empty();
  const unsigned decl_offset = has_decl ? unsigned(std::stoul(decl)) : 0;
  bool active = true;
  std::string_view rest = positions;
  while (active && !rest.empty()) {
    const size_t comma = rest.find(',');
    const unsigned p = unsigned(std::stoul(std::string(rest.substr(0, comma))));
    rest = comma == std::string_view::npos ? std::string_view() : rest.substr(comma + 1);
    bool found = false;
    for (const auto &config : configs_it->second) {
      if (!inside(config, p) && !(has_decl && inside(config, decl_offset))) {
        found = true;
        break;
      }
    }
    active = found;
  }
  covered_positions[memo_key] = active;
  return active;
}

void Solver::Impl::index_skipped_names()
{
  for (const auto &[id, names_text, file] : region_names) {
    const int index = int(skipped_regions.size());
    skipped_regions.emplace_back();
    skipped_region_ids.push_back(relative_path(id));
    std::string_view names = names_text;
    while (!names.empty()) {
      const size_t space = names.find(' ');
      const std::string_view item = names.substr(0, space);
      const size_t at = item.find('@');
      const std::string name(item.substr(0, at));
      const std::string positions(at == std::string_view::npos ? "" : item.substr(at + 1));
      /* Calls resolved by lexing are edited instead. */
      std::string remaining;
      std::string_view rest = positions;
      while (!rest.empty()) {
        const size_t comma = rest.find(',');
        const std::string offset(rest.substr(0, comma));
        rest = comma == std::string_view::npos ? std::string_view() : rest.substr(comma + 1);
        const std::pair<std::string, unsigned> position{file, unsigned(std::stoul(offset))};
        if (auto call = unresolved_calls.find(position); call != unresolved_calls.end()) {
          unresolved_call_regions[name][call->second] = id;
        }
        else if (!resolved_calls.count(position)) {
          remaining += (remaining.empty() ? "" : ",") + offset;
        }
      }
      if (!name.empty() && !positions.empty() && remaining.empty()) {
        if (space == std::string_view::npos) {
          break;
        }
        names.remove_prefix(space + 1);
        continue;
      }
      if (!name.empty() && !positions_active(file, remaining)) {
        skipped_regions.back().insert(name);
        skipped_name_regions[name].push_back(index);
      }
      if (space == std::string_view::npos) {
        break;
      }
      names.remove_prefix(space + 1);
    }
  }
}

/**
 * Calls in inactive and unparsed code resolved to a unique function by name
 * and number of arguments: their arguments are edited like other calls.
 * Calls not resolved pass pointer variables of the caller with "&" when those
 * become references.
 */
void Solver::Impl::resolve_lexical_calls()
{
  auto add_edit = [&](const std::string &file,
                      const unsigned offset,
                      const unsigned length,
                      const std::string &text,
                      std::vector<Lit> lits) {
    EditFact e;
    e.edit = {file, offset, length, text};
    e.loc = file + ":" + std::to_string(offset);
    e.lits = std::move(lits);
    edits.push_back(std::move(e));
  };
  auto find_slot = [&](const std::string &key) {
    auto it = slot_index.find(key);
    return it == slot_index.end() ? -1 : it->second;
  };

  for (const LexCall &call : lexical_calls) {
    if (positions_active(call.file, std::to_string(call.offset))) {
      /* Analyzed in another configuration. */
      continue;
    }
    std::vector<std::array<std::string, 5>> args;
    for (const std::string &arg : call.args) {
      std::array<std::string, 5> fields;
      size_t start = 0;
      for (int i = 0; i < 5; i++) {
        const size_t bar = arg.find('|', start);
        fields[i] = arg.substr(start, bar == std::string::npos ? std::string::npos : bar - start);
        start = bar == std::string::npos ? arg.size() : bar + 1;
      }
      args.push_back(fields);
    }

    /* One function, possibly in several translation units, with this many
     * parameters and no method. */
    std::vector<std::string> candidates;
    auto it = functions_by_name.find(call.name);
    if (it != functions_by_name.end()) {
      for (const auto &[fkey, arity] : it->second) {
        if (arity == int(args.size()) &&
            std::find(candidates.begin(), candidates.end(), fkey) == candidates.end())
        {
          candidates.push_back(fkey);
        }
      }
    }
    std::vector<int> params;
    bool resolved = !candidates.empty();
    for (size_t c = 0; c < candidates.size() && resolved; c++) {
      /* Methods need an object, constructors are called by the class name. */
      bool constructor = false;
      for (size_t i = 0; i < args.size(); i++) {
        const int slot = find_slot(candidates[c] + "#" + std::to_string(i));
        constructor |= slot != -1 && !slots[slot].class_name.empty() &&
                       slots[slot].fname == slots[slot].class_name;
      }
      if (!constructor && find_slot(candidates[c] + "#this") != -1) {
        resolved = false;
        break;
      }
      std::vector<int> roots;
      for (size_t i = 0; i < args.size(); i++) {
        const int slot = find_slot(candidates[c] + "#" + std::to_string(i));
        if (slot != -1 && !constructor && !slots[slot].class_name.empty()) {
          resolved = false;
        }
        roots.push_back(slot == -1 ? -1 : find(slot));
      }
      /* A parameter can be a pointer in one configuration only, like the
       * integrator state that is an index on GPU. */
      if (c == 0) {
        params = roots;
        continue;
      }
      for (size_t i = 0; i < roots.size(); i++) {
        if (params[i] == -1) {
          params[i] = roots[i];
        }
        else if (roots[i] != -1 && roots[i] != params[i]) {
          resolved = false;
        }
      }
    }

    for (size_t i = 0; i < args.size(); i++) {
      const auto &[kind, begin_text, end_text, amp_text, var_key] = args[i];
      const int var = var_key.empty() ? -1 : find_slot(var_key);
      const int param = resolved ? params[i] : -1;
      if (kind == "complex" && begin_text.empty()) {
        continue;
      }
      if (param != -1 && !slots[param].ref_candidate) {
        /* Already a reference. */
        continue;
      }
      const unsigned begin = unsigned(std::stoul(begin_text));
      if (param == -1) {
        /* The callee keeps taking a pointer. */
        if (var != -1) {
          add_edit(call.file, begin, 0, "&", {{'R', false, var}});
        }
        continue;
      }
      Slot &s = slots[param];
      s.lexical_caller = true;
      const std::string loc = relative_path(call.file) + " (lexical)";
      if (kind == "null") {
        s.flows.push_back({FlowKind::Null, -1, loc});
        s.ref_blocks.push_back({"null passed in code that is not parsed", loc});
      }
      else if (kind == "addr") {
        s.flows.push_back({FlowKind::NonNull, -1, loc});
        add_edit(call.file, unsigned(std::stoul(amp_text)), 1, "", {{'R', false, param}});
      }
      else if (var != -1) {
        s.flows.push_back({FlowKind::Slot, var, loc});
        add_edit(call.file, begin, 0, "*", {{'R', false, param}, {'R', true, var}});
        add_edit(call.file, begin, 0, "&", {{'R', false, var}, {'R', true, param}});
      }
      else if (kind == "ident" || kind == "simple") {
        s.flows.push_back({FlowKind::Unknown, -1, loc});
        add_edit(call.file, begin, 0, "*", {{'R', false, param}});
      }
      else {
        s.flows.push_back({FlowKind::Unknown, -1, loc});
        add_edit(call.file, begin, 0, "*(", {{'R', false, param}});
        add_edit(call.file, unsigned(std::stoul(end_text)), 0, ")", {{'R', false, param}});
      }
    }
    if (resolved) {
      resolved_calls.insert({call.file, call.offset});
    }
    else {
      unresolved_calls[{call.file, call.offset}] = int(args.size());
    }
  }

  /* Definitions and declarations, like stubs for a disabled feature: edit the
   * parameter types along with the parsed declaration. */
  for (const LexCall &def : lexical_definitions) {
    if (def.args.empty() || positions_active(def.file, std::to_string(def.offset))) {
      continue;
    }
    const unsigned rparen = unsigned(std::stoul(def.args[0]));
    const int argc = int(def.args.size()) - 1;
    std::vector<std::string> candidates;
    for (const auto &[qualname, fkey, arity] : functions_by_qualname) {
      const bool match = qualname == def.name ||
                         (qualname.size() > def.name.size() + 2 &&
                          qualname.compare(qualname.size() - def.name.size(), def.name.size(),
                                           def.name) == 0 &&
                          qualname.compare(qualname.size() - def.name.size() - 2, 2, "::") == 0);
      if (match && arity == argc &&
          std::find(candidates.begin(), candidates.end(), fkey) == candidates.end())
      {
        candidates.push_back(fkey);
      }
    }
    /* An unqualified name can be a method declared in a class that is not
     * parsed, like a backend override. Only free functions then. */
    if (def.name.find("::") == std::string::npos) {
      bool method = false;
      for (const std::string &fkey : candidates) {
        method |= find_slot(fkey + "#this") != -1;
        for (int i = 0; i < argc; i++) {
          const int slot = find_slot(fkey + "#" + std::to_string(i));
          method |= slot != -1 && !slots[slot].class_name.empty();
        }
      }
      if (method) {
        continue;
      }
    }
    if (candidates.empty()) {
      continue;
    }
    /* All candidates must be the same function, decided together. */
    std::vector<int> roots;
    bool unique = true;
    for (size_t c = 0; c < candidates.size(); c++) {
      std::vector<int> r;
      for (int i = 0; i <= argc; i++) {
        const int slot = find_slot(candidates[c] + (i == argc ? std::string("#this") :
                                                                "#" + std::to_string(i)));
        r.push_back(slot == -1 ? -1 : find(slot));
      }
      if (c == 0) {
        roots = r;
      }
      else if (r != roots) {
        unique = false;
      }
    }
    if (!unique) {
      continue;
    }
    for (int i = 0; i < argc; i++) {
      const int slot = roots[i];
      if (slot == -1) {
        continue;
      }
      const std::string &arg = def.args[i + 1];
      const size_t bar1 = arg.find('|');
      const size_t bar2 = arg.find('|', bar1 + 1);
      const size_t bar3 = arg.find('|', bar2 + 1);
      const std::string sigil = arg.substr(0, bar1);
      const unsigned sigil_offset = unsigned(std::stoul(arg.substr(bar1 + 1, bar2 - bar1 - 1)));
      const unsigned begin = unsigned(std::stoul(arg.substr(bar2 + 1, bar3 - bar2 - 1)));
      const bool used = arg.substr(bar3 + 1) == "1";
      Slot &s = slots[slot];
      const std::string loc = relative_path(def.file) + " (lexical definition)";
      if (s.const_candidate) {
        add_edit(def.file, begin, 0, "const ", {{'C', false, slot}});
      }
      if (s.ref_candidate) {
        if (sigil == "*" && !used) {
          add_edit(def.file, sigil_offset, 1, "&", {{'R', false, slot}});
        }
        else {
          s.ref_blocks.push_back({"definition in code that is not parsed uses the pointer", loc});
        }
      }
    }
    if (roots[argc] != -1) {
      add_edit(def.file, rparen + 1, 0, " const", {{'C', false, roots[argc]}});
    }
    resolved_calls.insert({def.file, def.offset});
  }
}

void Solver::Impl::prepare()
{
  /* Call text binding to different slots, or to a pointer that is not a slot. */
  for (const auto &[loc, site] : call_sites) {
    const auto &[site_slots, has_none] = site;
    if (has_none) {
      for (const int i : site_slots) {
        slots[i].ref_blocks.push_back(
            {"call binds to a pointer that is not converted in another translation unit",
             relative_path(loc.substr(2))});
      }
    }
    else if (site_slots.size() > 1) {
      ref_together.emplace_back(site_slots.begin(), site_slots.end());
    }
  }

  /* Inactive regions that are not active in any other inclusion. */
  for (const RegionBlock &block : region_blocks) {
    if (!positions_active(block.file, block.positions, block.decl)) {
      Slot &s = slots[slot(block.key)];
      (block.ref ? s.ref_blocks : s.const_blocks).push_back(block.reason);
    }
  }
  for (const auto &[name, file, position] : region_defines) {
    if (!positions_active(file, position)) {
      skipped_defines.insert(name);
    }
  }

  /* Dependent call arguments delegated to the callees in all translation
   * units. Otherwise the callees can't become references. */
  delegated.assign(slots.size(), 0);
  for (const std::string &key : dependent_args_instantiated) {
    if (!dependent_args_blocked.count(key)) {
      auto it = slot_index.find(key);
      if (it != slot_index.end()) {
        delegated[it->second] = 1;
      }
    }
  }
  for (const auto &[key, slot_key, loc] : dependent_arg_slots) {
    if (dependent_args_blocked.count(key)) {
      slots[slot(slot_key)].ref_blocks.push_back(
          {"called from template instantiation", relative_path(loc)});
    }
  }

  /* Dependent calls in instantiated templates block the resolved callees
   * through the instantiation scan. Others could call any function by name. */
  for (const auto &[name, loc, pattern] : dependent_calls) {
    if (pattern.empty() || !instantiated_patterns.count(pattern)) {
      dependent_names.emplace(name, relative_path(loc));
    }
  }

  /* Overloads with the same name and number of parameters could collide or
   * become ambiguous. Parameters with the same type in the same position are
   * decided together, so the overloads stay as distinct as they were, like
   * "f(Mesh *, int)" and "f(Mesh *, float)". When only one of them can change,
   * like "f(const Outliner &, ...)" and "f(Outliner &, ...)", neither does.
   *
   * Returns of const and non-const overloads, like "const T *get() const" and
   * "T *get()", are decided together too, as making a variable const changes
   * which one is called. */
  std::vector<std::pair<int, std::string>> overload_blocks;
  for (const auto &[name, signatures] : overloads) {
    for (const auto &[fkey, types] : signatures) {
      for (const auto &[other_fkey, other_types] : signatures) {
        if (other_fkey == fkey || unrelated_overloads(fkey, other_fkey)) {
          continue;
        }
        auto link = [&](const std::string &suffix) {
          auto a = slot_index.find(fkey + suffix);
          auto b = slot_index.find(other_fkey + suffix);
          if (a != slot_index.end() && b != slot_index.end()) {
            links.emplace_back(a->second, b->second);
          }
          else if (a != slot_index.end()) {
            overload_blocks.emplace_back(a->second, other_fkey);
          }
        };
        for (size_t i = 0; i + 1 < types.size(); i++) {
          if (types[i] == other_types[i]) {
            link("#" + std::to_string(i));
          }
        }
        if (std::equal(types.begin(), types.end() - 1, other_types.begin())) {
          link("#ret");
        }
      }
    }
  }

  /* Groups. */
  parent.resize(slots.size());
  for (size_t i = 0; i < slots.size(); i++) {
    parent[i] = int(i);
  }
  for (const auto &[a, b] : links) {
    const int ra = find(a);
    const int rb = find(b);
    if (ra != rb) {
      parent[ra] = rb;
    }
  }
  members.assign(slots.size(), {});
  for (size_t i = 0; i < slots.size(); i++) {
    members[find(int(i))].push_back(int(i));
  }

  resolve_lexical_calls();
  index_skipped_names();

  /* Function level blocks. */
  std::unordered_map<std::string, std::vector<int>> function_slots;
  for (size_t i = 0; i < slots.size(); i++) {
    Slot &s = slots[i];
    s.in_target = s.known && in_targets(s.file);
    if (!s.fkey.empty()) {
      function_slots[s.fkey].push_back(int(i));
    }
  }
  for (const auto &[fkey, reasons] : function_blocks) {
    for (const int i : function_slots[fkey]) {
      for (const Reason &reason : reasons) {
        slots[i].const_blocks.push_back(reason);
        slots[i].ref_blocks.push_back(reason);
      }
    }
  }
  /* Function pointers named in inactive code, which may assign functions to
   * them or call them, like an operator only defined on Windows. */
  for (const FnTypeName &ftn : fn_type_names) {
    Slot named;
    named.fname = ftn.name;
    named.class_name = ftn.class_name;
    const std::string region = in_inactive_code(named);
    if (region.empty()) {
      continue;
    }
    for (const int i : function_slots[ftn.fkey]) {
      const Reason reason{"function pointer " + ftn.name + " appears in inactive preprocessor "
                          "code or unparsed file",
                          region};
      slots[i].const_blocks.push_back(reason);
      slots[i].ref_blocks.push_back(reason);
    }
  }

  for (const auto &[i, other_fkey] : overload_blocks) {
    if (slots[i].kind == 'R') {
      continue; /* Pointer or reference return in one overload, value in the other. */
    }
    const Reason reason{"overloaded with a similar signature", location(i)};
    slots[i].const_blocks.push_back(reason);
    slots[i].ref_blocks.push_back(reason);
  }
  for (Slot &s : slots) {
    if (!s.fname.empty() && (s.kind == 'P' || s.kind == 'R' || s.kind == 'T')) {
      if (const std::string region = in_inactive_code(s); !region.empty()) {
        const Reason reason{"function name appears in inactive preprocessor code or unparsed file",
                            region};
        s.const_blocks.push_back(reason);
        s.ref_blocks.push_back(reason);
      }
      /* Callers outside the scanned code would need edits too. Code outside
       * can only reach the function if it also mentions its outer scope. */
      std::string scope;
      for (const int m : members[find(int(&s - slots.data()))]) {
        /* The same source text in a GPU kernel can be outside of the namespace,
         * use the scope of the CPU code. */
        const size_t scope_end = slots[m].qualname.find("::");
        if (scope_end != std::string::npos && slots[m].file == s.file) {
          scope = slots[m].qualname.substr(0, scope_end);
          break;
        }
      }
      if (options.external_names.count(s.fname) &&
          (scope.empty() || options.external_names.count(scope)))
      {
        s.ref_blocks.push_back({"name referenced outside scanned code (add --scan paths)",
                                relative_path(s.file) + ":" + std::to_string(s.line)});
      }
      if (auto it = dependent_names.find(s.fname); it != dependent_names.end()) {
        s.ref_blocks.push_back({"function name used in dependent call", it->second});
      }
    }
    /* Fields assigned in code that is not analyzed. */
    if (s.kind == 'D' && ((options.external_names.count(s.fname) &&
                           options.external_names.count(s.class_name)) ||
                          !in_inactive_code(s).empty()))
    {
      s.flows.push_back({FlowKind::Unknown, -1, "outside analyzed code"});
    }
    for (const std::string &macro : s.macros) {
      if (skipped_defines.count(macro)) {
        const Reason reason{"passed to macro " + macro + " which has other definitions",
                            relative_path(s.file) + ":" + std::to_string(s.line)};
        s.const_blocks.push_back(reason);
        s.ref_blocks.push_back(reason);
      }
    }
    for (const std::string &macro : s.const_macros) {
      if (skipped_defines.count(macro)) {
        s.const_blocks.push_back({"used in macro " + macro + " which has other definitions",
                                  relative_path(s.file) + ":" + std::to_string(s.line)});
      }
    }
  }

  /* Editability. */
  for (EditFact &e : edits) {
    if (e.edit.file.empty()) {
      e.why = "inside macro definition or typedef";
    }
    else if (!in_targets(e.edit.file)) {
      e.why = "outside target paths";
    }
    else {
      e.editable = true;
    }
    /* An impossible edit that only depends on one slot always blocks it. */
    if (!e.editable && e.lits.size() == 1 && !e.lits[0].neg) {
      Slot &s = slots[e.lits[0].slot];
      const Reason reason{"edit not possible: " + e.why, e.loc};
      if (e.lits[0].var == 'A') {
        s.array_edit_blocked = true;
      }
      else if (e.lits[0].var == 'F') {
        s.fixed_edit_blocked = true;
      }
      else {
        (e.lits[0].var == 'C' ? s.const_blocks : s.ref_blocks).push_back(reason);
      }
    }
  }

  parse_hints();
}

void Solver::Impl::parse_hints()
{
  for (const std::string &path : options.hints_files) {
    parse_hints_file(path);
  }
}

void Solver::Impl::parse_hints_file(const std::string &path)
{
  std::ifstream file(path);
  if (!file) {
    llvm::errs() << "Warning: could not read hints file " << path << "\n";
    return;
  }
  std::string line;
  int line_number = 0;
  while (std::getline(file, line)) {
    line_number++;
    const size_t comment = line.find('#');
    if (comment != std::string::npos) {
      line = line.substr(0, comment);
    }
    std::istringstream iss(line);
    std::string action, target, arg;
    if (!(iss >> action >> target)) {
      continue;
    }
    iss >> arg;
    const std::vector<int> matched = match(target);
    if (matched.empty()) {
      llvm::errs() << path << ":" << line_number << ": no match for " << target << "\n";
      continue;
    }
    for (const int i : matched) {
      Slot &s = slots[i];
      if (action == "nonnull") {
        s.assume_nonnull = true;
      }
      else if (action == "convert" && arg == "const") {
        s.force_const = true;
      }
      else if (action == "convert" && arg == "ref") {
        s.force_ref = true;
      }
      else if (action == "skip") {
        s.skip_const |= arg.empty() || arg == "const";
        s.skip_ref |= arg.empty() || arg == "ref";
      }
      else {
        llvm::errs() << path << ":" << line_number << ": unknown action " << action << "\n";
      }
    }
  }
}

/* -------------------------------------------------------------------- */
/** Fixpoint. */

bool Solver::Impl::type_selected(const Slot &s) const
{
  if (options.types.empty()) {
    return true;
  }
  return std::find(options.types.begin(), options.types.end(), s.pointee) != options.types.end();
}

bool Solver::Impl::const_static_ok(const Slot &s) const
{
  return options.enable_const && s.known && s.const_candidate && type_selected(s) &&
         (s.has_body || s.pure_virtual) && s.const_blocks.empty() && !s.skip_const;
}

bool Solver::Impl::ref_static_ok(const Slot &s) const
{
  return options.enable_ref && s.known && s.ref_candidate && type_selected(s) &&
         (s.kind == 'P' || s.kind == 'R' || s.kind == 'L') && (s.has_body || s.pure_virtual) &&
         s.ref_blocks.empty() && !s.skip_ref;
}

bool Solver::Impl::ref_used(int root) const
{
  for (const int m : members[root]) {
    const Slot &s = slots[m];
    if ((s.kind != 'P' && s.kind != 'L') || s.direct_use || !s.has_body) {
      return true;
    }
    for (const int to : s.pass_to) {
      /* Passing to itself in a recursive call is not a use. */
      if (find(to) != root && is_ref[find(to)]) {
        return true;
      }
    }
  }
  return false;
}

/**
 * All definitions in the group dereference the pointer unconditionally,
 * directly or by passing it to a parameter in #proof.
 */
bool Solver::Impl::group_deref_proof(int root, const std::vector<char> &proof) const
{
  bool any_body = false;
  for (const int m : members[root]) {
    const Slot &s = slots[m];
    if (!s.has_body) {
      continue;
    }
    any_body = true;
    bool deref = s.deref;
    for (const int to : s.deref_pass) {
      deref |= bool(proof[find(to)]);
    }
    if (!deref) {
      return false;
    }
  }
  return any_body;
}

bool Solver::Impl::lit_true(const Lit &lit) const
{
  if (lit.var == 'D') {
    const bool value = lit.slot < int(delegated.size()) && delegated[lit.slot];
    return lit.neg ? !value : value;
  }
  const int root = find(lit.slot);
  bool value;
  switch (lit.var) {
    case 'C':
      value = is_const[root];
      break;
    case 'A':
      value = is_array[root] && !is_fixed[root];
      break;
    case 'F':
      value = is_fixed[root];
      break;
    default:
      value = is_ref[root];
      break;
  }
  return lit.neg ? !value : value;
}

bool Solver::Impl::edit_active(const EditFact &e) const
{
  for (const Lit &lit : e.lits) {
    if (!lit_true(lit)) {
      return false;
    }
  }
  return !e.lits.empty();
}

void Solver::Impl::falsify(const EditFact &e, const std::string &reason)
{
  for (const Lit &lit : e.lits) {
    if (lit.neg || lit.var == 'D') {
      continue;
    }
    const int root = find(lit.slot);
    if (lit.var == 'C') {
      is_const[root] = false;
      const_edit_reasons[root].push_back({reason, e.loc});
    }
    else if (lit.var == 'A') {
      slots[lit.slot].array_edit_blocked = true;
      is_array[root] = false;
    }
    else if (lit.var == 'F') {
      slots[lit.slot].fixed_edit_blocked = true;
      is_fixed[root] = false;
    }
    else {
      is_ref[root] = false;
      ref_edit_reasons[root].push_back({reason, e.loc});
    }
    return;
  }
}

bool Solver::Impl::check_conflicts()
{
  /* Active edits per file, identical edits merged. */
  std::map<std::string, std::vector<const EditFact *>> by_file;
  for (const EditFact &e : edits) {
    if (e.editable && edit_active(e)) {
      by_file[e.edit.file].push_back(&e);
    }
  }
  bool found = false;
  for (auto &[file, list] : by_file) {
    std::sort(list.begin(), list.end(), [](const EditFact *a, const EditFact *b) {
      if (a->edit.offset != b->edit.offset) {
        return a->edit.offset < b->edit.offset;
      }
      if (a->edit.length != b->edit.length) {
        return a->edit.length < b->edit.length;
      }
      return a->edit.text < b->edit.text;
    });
    for (size_t i = 1; i < list.size(); i++) {
      const Edit &a = list[i - 1]->edit;
      const Edit &b = list[i]->edit;
      const bool same = a.offset == b.offset && a.length == b.length && a.text == b.text;
      if (same) {
        continue;
      }
      const bool overlap = (a.offset == b.offset && (a.length == 0) == (b.length == 0)) ||
                           (a.offset + a.length > b.offset && a.length > 0);
      if (overlap) {
        falsify(*list[i], "conflicting edits");
        found = true;
      }
    }
  }
  return found;
}

void Solver::Impl::run()
{
  const size_t n = slots.size();
  is_const.assign(n, 1);
  is_ref.assign(n, 1);
  is_array.assign(n, 0);
  is_fixed.assign(n, 0);
  fixed_size.assign(n, "");
  is_nonnull.assign(n, 1);
  const_edit_reasons.assign(n, {});
  ref_edit_reasons.assign(n, {});

  /* Static checks and hints per group. */
  std::vector<char> force_const(n, 0), force_ref(n, 0), assume_nonnull(n, 0);
  for (size_t i = 0; i < n; i++) {
    const int root = find(int(i));
    force_const[root] |= slots[i].force_const;
    force_ref[root] |= slots[i].force_ref;
    assume_nonnull[root] |= slots[i].assume_nonnull || slots[i].force_ref;
  }
  for (size_t i = 0; i < n; i++) {
    const int root = find(int(i));
    if (!force_const[root] && !const_static_ok(slots[i])) {
      is_const[root] = 0;
    }
    if (!force_ref[root] && !ref_static_ok(slots[i])) {
      is_ref[root] = 0;
    }
  }
  /* Least fixpoint, so a dereference proof is never circular. */
  std::vector<char> deref_proof(n, 0);
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t i = 0; i < n; i++) {
      if (find(int(i)) == int(i) && !deref_proof[i] && group_deref_proof(int(i), deref_proof)) {
        deref_proof[i] = 1;
        changed = true;
      }
    }
  }

  while (true) {
    bool changed = true;
    while (changed) {
      changed = false;
      for (size_t i = 0; i < n; i++) {
        const Slot &s = slots[i];
        const int root = find(int(i));

        if (is_const[root] && !force_const[root]) {
          for (const Dep &dep : s.const_deps) {
            if (!is_const[find(dep.slot)]) {
              is_const[root] = 0;
              changed = true;
              break;
            }
          }
        }

        if (is_nonnull[root] && !assume_nonnull[root] && !deref_proof[root]) {
          bool ok = true;
          for (const Flow &flow : s.flows) {
            if (flow.kind == FlowKind::NonNull) {
              continue;
            }
            if (flow.kind == FlowKind::Slot && is_nonnull[find(flow.src)]) {
              continue;
            }
            ok = false;
            break;
          }
          if (ok) {
            /* No values flowing in at all proves nothing. */
            bool any_flow = false;
            for (const int m : members[root]) {
              any_flow |= !slots[m].flows.empty();
            }
            ok = any_flow;
          }
          if (!ok) {
            is_nonnull[root] = 0;
            changed = true;
          }
        }

        if (is_ref[root] && !force_ref[root] && (!is_nonnull[root] || !ref_used(root))) {
          is_ref[root] = 0;
          changed = true;
        }
      }

      for (const EditFact &e : edits) {
        if (!e.editable && edit_active(e)) {
          falsify(e, "edit not possible: " + e.why);
          changed = true;
        }
      }

      /* The same call text in other translation units. */
      for (const std::vector<int> &together : ref_together) {
        bool all = true;
        for (const int i : together) {
          all &= bool(is_ref[find(i)]);
        }
        if (all) {
          continue;
        }
        for (const int i : together) {
          if (is_ref[find(i)] && !force_ref[find(i)]) {
            is_ref[find(i)] = 0;
            ref_edit_reasons[find(i)].push_back(
                {"same call text binds to a slot that is not converted", location(i)});
            changed = true;
          }
        }
      }
    }
    compute_arrays();
    if (!check_conflicts()) {
      break;
    }
  }
}

bool Solver::Impl::in_array_paths(const Slot &s) const
{
  for (const std::string &path : options.arrays) {
    if (s.file.compare(0, path.size(), path) == 0) {
      return true;
    }
  }
  return false;
}

/**
 * Pointer parameters used as arrays: "T a[]" when non-null and not modified,
 * "T (&a)[N]" when also all incoming values are arrays of size N. The latter
 * changes the type, so it needs everything references need except for array
 * uses.
 */
void Solver::Impl::compute_arrays()
{
  const size_t n = slots.size();
  is_array.assign(n, 0);
  is_fixed.assign(n, 0);
  fixed_size.assign(n, "");
  if (options.arrays.empty()) {
    return;
  }

  auto has_reason = [](const Slot &s, std::initializer_list<const char *> prefixes) {
    for (const Reason &r : s.ref_blocks) {
      for (const char *prefix : prefixes) {
        if (r.text.compare(0, strlen(prefix), prefix) == 0) {
          return true;
        }
      }
    }
    return false;
  };
  auto only_array_reasons = [](const Slot &s) {
    for (const Reason &r : s.ref_blocks) {
      if (r.text.compare(0, 15, "array subscript") != 0 &&
          r.text.compare(0, 14, "receives array") != 0 &&
          r.text.compare(0, 18, "pointer arithmetic") != 0)
      {
        return false;
      }
    }
    return true;
  };

  /* Candidates per group, and whether the group itself subscripts. */
  std::vector<char> candidate(n, 1), fixed_candidate(n, 1), used(n, 0), any_body(n, 0);
  for (size_t i = 0; i < n; i++) {
    const Slot &s = slots[i];
    const int root = find(int(i));
    const bool ok = s.kind == 'P' && s.known && s.ref_candidate && in_array_paths(s) &&
                    !is_ref[root] && is_nonnull[root] && !s.array_edit_blocked &&
                    !has_reason(s,
                                {"reassigned",
                                 "pointer modified",
                                 "null check",
                                 "address of pointer taken",
                                 "bound to reference to pointer",
                                 "passed by reference to pointer",
                                 "parameter pack",
                                 /* Null checks there are not seen. */
                                 "used in inactive preprocessor block"}) &&
                    /* Callers passing null are not seen, unless a hint says they don't. */
                    (s.assume_nonnull ||
                     !has_reason(s,
                                 {"function name appears in inactive",
                                  "name referenced outside scanned code",
                                  "call binds to a pointer that is not converted"}));
    candidate[root] &= ok;
    fixed_candidate[root] &= ok && !s.fixed_edit_blocked && !s.lexical_caller &&
                             only_array_reasons(s) &&
                             !s.array_other && (s.has_body || s.pure_virtual);
    used[root] |= s.subscripted;
    any_body[root] |= s.has_body;
  }

  /* Passed on to parameters used as arrays. */
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t i = 0; i < n; i++) {
      const int root = find(int(i));
      if (used[root] || !candidate[root]) {
        continue;
      }
      for (const int to : slots[i].pass_to) {
        if (find(to) != root && used[find(to)] && candidate[find(to)]) {
          used[root] = 1;
          changed = true;
          break;
        }
      }
    }
  }
  for (size_t i = 0; i < n; i++) {
    const int root = find(int(i));
    is_array[root] = candidate[root] && used[root] && any_body[root];
  }

  /* Fixed size: all incoming arrays of the same size, greatest fixpoint over
   * pointer parameters passed on. */
  std::vector<std::string> size_value(n), size_text(n);
  for (size_t i = 0; i < n; i++) {
    const int root = find(int(i));
    fixed_candidate[root] &= is_array[root];
  }
  for (size_t i = 0; i < n; i++) {
    const int root = find(int(i));
    for (const auto &[value, text] : slots[i].array_sizes) {
      if (size_value[root].empty()) {
        size_value[root] = value;
      }
      else if (size_value[root] != value) {
        fixed_candidate[root] = 0;
      }
      /* Prefer a named constant over a number. */
      const bool numeric = !text.empty() && std::isdigit((unsigned char)text[0]);
      const bool current_numeric = !size_text[root].empty() &&
                                   std::isdigit((unsigned char)size_text[root][0]);
      if (size_text[root].empty() || (current_numeric && !numeric) ||
          (current_numeric == numeric && text < size_text[root]))
      {
        size_text[root] = text;
      }
    }
  }
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t i = 0; i < n; i++) {
      const int root = find(int(i));
      if (!fixed_candidate[root]) {
        continue;
      }
      for (const int from : slots[i].array_from) {
        const int from_root = find(from);
        if (!fixed_candidate[from_root] || size_value[from_root].empty()) {
          fixed_candidate[root] = 0;
          changed = true;
          break;
        }
        if (size_value[root].empty()) {
          size_value[root] = size_value[from_root];
          size_text[root] = size_text[from_root];
          changed = true;
        }
        else if (size_value[root] != size_value[from_root]) {
          fixed_candidate[root] = 0;
          changed = true;
          break;
        }
      }
    }
    /* The same call text in other translation units. */
    for (const std::vector<int> &together : ref_together) {
      bool all = true;
      for (const int i : together) {
        all &= bool(fixed_candidate[find(i)]);
      }
      if (all) {
        continue;
      }
      for (const int i : together) {
        if (fixed_candidate[find(i)]) {
          fixed_candidate[find(i)] = 0;
          changed = true;
        }
      }
    }
  }
  for (size_t i = 0; i < n; i++) {
    const int root = find(int(i));
    if (fixed_candidate[root] && !size_value[root].empty()) {
      is_fixed[root] = 1;
      fixed_size[root] = size_text[root];
    }
  }
}

/* -------------------------------------------------------------------- */
/** Reporting. */

std::vector<Reason> Solver::Impl::const_reasons(int i) const
{
  std::vector<Reason> reasons;
  const int root = find(i);
  for (const int m : members[root]) {
    const Slot &s = slots[m];
    const std::string via = (m == i) ? "" : " (in override " + display(m) + ")";
    if (!options.enable_const) {
      reasons.push_back({"const analysis disabled", ""});
      return reasons;
    }
    if (!s.known) {
      reasons.push_back({"declaration not analyzed" + via, ""});
      continue;
    }
    if (!s.const_candidate) {
      reasons.push_back({"type can not be made const" + via, location(m)});
    }
    if (!type_selected(s)) {
      reasons.push_back({"type not selected" + via, location(m)});
    }
    if (!s.has_body && !s.pure_virtual) {
      reasons.push_back({"definition not analyzed" + via, location(m)});
    }
    if (s.skip_const) {
      reasons.push_back({"skipped by hint" + via, location(m)});
    }
    for (const Reason &r : s.const_blocks) {
      reasons.push_back({r.text + via, r.loc});
    }
    for (const Dep &dep : s.const_deps) {
      if (!is_const[find(dep.slot)]) {
        reasons.push_back(
            {"needs " + display(dep.slot) + " (" + location(dep.slot) + ") to be const" + via,
             dep.loc,
             dep.slot});
      }
    }
  }
  for (const Reason &r : const_edit_reasons[root]) {
    reasons.push_back(r);
  }
  return reasons;
}

/** Values flowing into the slot that are not proven non-null. */
std::vector<Reason> Solver::Impl::nonnull_reasons(int i) const
{
  std::vector<Reason> reasons;
  const int root = find(i);
  bool any_flow = false;
  for (const int m : members[root]) {
    for (const Flow &flow : slots[m].flows) {
      any_flow = true;
      switch (flow.kind) {
        case FlowKind::NonNull:
          break;
        case FlowKind::Null:
          reasons.push_back({"null passed", flow.loc});
          break;
        case FlowKind::Unknown:
          reasons.push_back({"value not proven non-null", flow.loc});
          break;
        case FlowKind::Slot:
          if (!is_nonnull[find(flow.src)]) {
            reasons.push_back(
                {"value from " + display(flow.src) + " not proven non-null", flow.loc, flow.src});
          }
          break;
      }
    }
  }
  if (!any_flow) {
    reasons.push_back({slots[i].kind == 'D' ? "never assigned" :
                                              "no callers found and not dereferenced "
                                              "unconditionally",
                       location(i)});
  }
  return reasons;
}

std::vector<Reason> Solver::Impl::ref_reasons(int i) const
{
  std::vector<Reason> reasons;
  const int root = find(i);
  if (!options.enable_ref) {
    reasons.push_back({"reference analysis disabled", ""});
    return reasons;
  }
  for (const int m : members[root]) {
    const Slot &s = slots[m];
    const std::string via = (m == i) ? "" : " (in override " + display(m) + ")";
    if (!s.known) {
      reasons.push_back({"declaration not analyzed" + via, ""});
      continue;
    }
    if (!s.ref_candidate) {
      reasons.push_back({"type can not be a reference" + via, location(m)});
    }
    if (!s.has_body && !s.pure_virtual) {
      reasons.push_back({"definition not analyzed" + via, location(m)});
    }
    if (s.skip_ref) {
      reasons.push_back({"skipped by hint" + via, location(m)});
    }
    for (const Reason &r : s.ref_blocks) {
      reasons.push_back({r.text + via, r.loc});
    }
  }
  if (!is_nonnull[root]) {
    const std::vector<Reason> nn = nonnull_reasons(i);
    reasons.insert(reasons.end(), nn.begin(), nn.end());
  }
  if (!ref_used(root)) {
    reasons.push_back({"only used as pointer value, never dereferenced", location(i)});
  }
  for (const int m : members[root]) {
    if (!type_selected(slots[m])) {
      reasons.push_back({"type not selected", location(m)});
    }
  }
  for (const Reason &r : ref_edit_reasons[root]) {
    reasons.push_back(r);
  }
  return reasons;
}

std::vector<int> Solver::Impl::match(const std::string &pattern) const
{
  std::vector<int> result;

  /* file:line */
  const size_t colon = pattern.rfind(':');
  if (colon != std::string::npos && colon > 0 && pattern[colon - 1] != ':' &&
      colon + 1 < pattern.size() && std::isdigit((unsigned char)pattern[colon + 1]) &&
      pattern.find('/') != std::string::npos)
  {
    const std::string file = pattern.substr(0, colon);
    const int line = std::atoi(pattern.c_str() + colon + 1);
    for (size_t i = 0; i < slots.size(); i++) {
      const Slot &s = slots[i];
      if (s.known && s.line == line && s.file.size() >= file.size() &&
          s.file.compare(s.file.size() - file.size(), file.size(), file) == 0)
      {
        result.push_back(int(i));
      }
    }
    return result;
  }

  /* qualname[:param] */
  std::string name = pattern;
  std::string param;
  if (colon != std::string::npos && colon > 0 && pattern[colon - 1] != ':' &&
      colon + 1 < pattern.size())
  {
    name = pattern.substr(0, colon);
    param = pattern.substr(colon + 1);
  }
  auto name_matches = [&](const std::string &qualname) {
    if (qualname == name) {
      return true;
    }
    return qualname.size() > name.size() + 2 &&
           qualname.compare(qualname.size() - name.size() - 2, std::string::npos, "::" + name) ==
               0;
  };
  for (size_t i = 0; i < slots.size(); i++) {
    const Slot &s = slots[i];
    if (!s.known || !name_matches(s.qualname)) {
      continue;
    }
    if (!param.empty()) {
      const size_t hash = s.key.rfind('#');
      const std::string index = (s.kind == 'P' && hash != std::string::npos) ?
                                    s.key.substr(hash + 1) :
                                    "";
      if (param != s.pname && param != index && !(param == "return" && s.kind == 'R')) {
        continue;
      }
    }
    result.push_back(int(i));
  }
  return result;
}

void Solver::Impl::explain_slot(int i, std::ostringstream &out) const
{
  const Slot &s = slots[i];
  const int root = find(i);
  const char *kind = s.kind == 'P' ? "parameter" :
                     s.kind == 'R' ? "return value" :
                     s.kind == 'T' ? "method" :
                     s.kind == 'D' ? "field" :
                                     "local";
  out << display(i) << " (" << kind << ", " << location(i) << ")\n";

  auto print_reasons = [&](const std::vector<Reason> &reasons) {
    for (const Reason &r : reasons) {
      out << "    - " << r.text;
      if (!r.loc.empty()) {
        out << " @ " << relative_loc(r.loc);
      }
      out << "\n";
    }
  };

  if (s.const_candidate) {
    out << "  const: " << (is_const[root] ? "yes" : "no") << "\n";
    if (!is_const[root]) {
      print_reasons(const_reasons(i));
    }
  }
  if (s.kind == 'D') {
    out << "  non-null: " << (is_nonnull[root] ? "yes" : "no") << "\n";
    if (!is_nonnull[root]) {
      print_reasons(nonnull_reasons(i));
    }
  }
  if (s.ref_candidate) {
    out << "  reference: " << (is_ref[root] ? "yes" : "no");
    if (!is_ref[root]) {
      out << (is_nonnull[root] ? " (non-null proven)" : " (non-null not proven)");
    }
    out << "\n";
    if (!is_ref[root]) {
      print_reasons(ref_reasons(i));
    }
  }
  if (s.kind == 'P' && in_array_paths(s)) {
    out << "  array: "
        << (is_fixed[root] ? "fixed size [" + fixed_size[root] + "]" :
            is_array[root] ? "unsized []" :
                             "no")
        << "\n";
  }
}

/* -------------------------------------------------------------------- */
/** Public interface. */

Solver::Solver(const SolveOptions &options) : impl_(std::make_unique<Impl>())
{
  impl_->options = options;
  for (std::string &target : impl_->options.targets) {
    while (target.size() > 1 && target.back() == '/') {
      target.pop_back();
    }
  }
}

Solver::~Solver() = default;

void Solver::add_facts(const std::vector<std::string> &lines)
{
  for (const std::string &line : lines) {
    impl_->add_line(line);
  }
}

void Solver::solve()
{
  impl_->seen.clear();
  impl_->prepare();
  impl_->run();
}

std::vector<Edit> Solver::edits() const
{
  std::vector<Edit> result;
  for (const EditFact &e : impl_->edits) {
    if (e.editable && impl_->edit_active(e)) {
      result.push_back(e.edit);
      /* Size of a fixed size array. */
      const size_t size_pos = result.back().text.find("$N");
      if (size_pos != std::string::npos) {
        for (const Lit &lit : e.lits) {
          if (lit.var == 'F' && !lit.neg) {
            result.back().text.replace(size_pos, 2, impl_->fixed_size[impl_->find(lit.slot)]);
            break;
          }
        }
      }
    }
  }
  std::sort(result.begin(), result.end(), [](const Edit &a, const Edit &b) {
    if (a.file != b.file) {
      return a.file < b.file;
    }
    if (a.offset != b.offset) {
      return a.offset < b.offset;
    }
    if (a.length != b.length) {
      return a.length < b.length;
    }
    return a.text < b.text;
  });
  result.erase(std::unique(result.begin(),
                           result.end(),
                           [](const Edit &a, const Edit &b) {
                             return a.file == b.file && a.offset == b.offset &&
                                    a.length == b.length && a.text == b.text;
                           }),
               result.end());
  return result;
}

std::string Solver::summary() const
{
  const Impl &im = *impl_;
  int const_params = 0, const_locals = 0, const_methods = 0, ref_params = 0, ref_returns = 0;
  int const_cands = 0, ref_cands = 0;
  for (size_t i = 0; i < im.slots.size(); i++) {
    const Slot &s = im.slots[i];
    if (!s.in_target) {
      continue;
    }
    const int root = im.find(int(i));
    if (s.const_candidate && s.kind != 'A' && s.kind != 'I') {
      const_cands++;
      if (im.is_const[root]) {
        (s.kind == 'P' ? const_params : s.kind == 'T' ? const_methods : const_locals)++;
      }
    }
    if (s.ref_candidate) {
      ref_cands++;
      if (im.is_ref[root]) {
        (s.kind == 'R' ? ref_returns : ref_params)++;
      }
    }
  }
  std::ostringstream out;
  out << "const:     " << const_params << " parameters, " << const_locals << " locals, "
      << const_methods << " methods (of " << const_cands << " candidates)\n";
  out << "reference: " << ref_params << " parameters, " << ref_returns << " return values (of "
      << ref_cands << " candidates)\n";
  return out.str();
}

std::string Solver::explain(const std::string &pattern) const
{
  std::ostringstream out;
  const std::vector<int> matched = impl_->match(pattern);
  if (matched.empty()) {
    out << "No slots match " << pattern << "\n";
  }
  for (const int i : matched) {
    impl_->explain_slot(i, out);
  }
  return out.str();
}

std::string Solver::near_misses(int count) const
{
  const Impl &im = *impl_;
  const size_t n = im.slots.size();

  /* How many other slots wait on this one. */
  std::vector<int> const_unlocks(n, 0), ref_unlocks(n, 0);
  for (size_t i = 0; i < n; i++) {
    for (const Dep &dep : im.slots[i].const_deps) {
      if (!im.is_const[im.find(dep.slot)]) {
        const_unlocks[im.find(dep.slot)]++;
      }
    }
    for (const Flow &flow : im.slots[i].flows) {
      if (flow.kind == FlowKind::Slot && !im.is_nonnull[im.find(flow.src)]) {
        ref_unlocks[im.find(flow.src)]++;
      }
    }
  }

  /* Slots that can never be converted: a hard reason, or depending on such a slot. */
  std::vector<char> const_hopeless(n, 0), ref_hopeless(n, 0);
  std::vector<std::vector<Reason>> const_reasons(n), ref_reasons(n);
  for (size_t i = 0; i < n; i++) {
    const int root = im.find(int(i));
    if (!im.slots[i].known) {
      const_hopeless[root] = ref_hopeless[root] = 1;
      continue;
    }
    if (!im.is_const[root]) {
      const_reasons[i] = im.const_reasons(int(i));
    }
    if (!im.is_ref[root]) {
      ref_reasons[i] = im.ref_reasons(int(i));
    }
  }
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t i = 0; i < n; i++) {
      const int root = im.find(int(i));
      auto update = [&](const std::vector<Reason> &reasons, std::vector<char> &hopeless) {
        if (hopeless[root]) {
          return;
        }
        for (const Reason &r : reasons) {
          if (is_hard_reason(r.text) || (r.dep >= 0 && hopeless[im.find(r.dep)])) {
            hopeless[root] = 1;
            changed = true;
            return;
          }
        }
      };
      update(const_reasons[i], const_hopeless);
      update(ref_reasons[i], ref_hopeless);
    }
  }

  struct Entry {
    int unlocks;
    std::string text;
  };
  std::vector<Entry> entries;
  auto add_entry = [&](int i, const char *kind, const std::vector<Reason> &reasons, int unlocks) {
    entries.push_back({unlocks,
                       std::string(kind) + im.display(i) + " (" + im.location(i) + "): " +
                           reasons[0].text + " @ " + relative_loc(reasons[0].loc)});
  };
  for (size_t i = 0; i < n; i++) {
    const Slot &s = im.slots[i];
    if (!s.in_target || s.kind == 'A' || s.kind == 'I' || !im.reported(s)) {
      continue;
    }
    const int root = im.find(int(i));
    if (s.const_candidate && !im.is_const[root] && im.options.enable_const &&
        !const_hopeless[root] && const_reasons[i].size() == 1)
    {
      add_entry(int(i), "const ", const_reasons[i], const_unlocks[root]);
    }
    if (s.ref_candidate && !im.is_ref[root] && im.options.enable_ref && !ref_hopeless[root] &&
        ref_reasons[i].size() == 1)
    {
      add_entry(int(i), "ref   ", ref_reasons[i], ref_unlocks[root]);
    }
    /* Fields that would prove other slots non-null, candidates for nonnull hints. */
    if (s.kind == 'D' && !im.is_nonnull[root] && ref_unlocks[root] > 0) {
      const std::vector<Reason> reasons = im.nonnull_reasons(int(i));
      if (reasons.size() == 1 && !is_hard_reason(reasons[0].text)) {
        add_entry(int(i), "field ", reasons, ref_unlocks[root]);
      }
    }
  }
  std::stable_sort(entries.begin(), entries.end(), [](const Entry &a, const Entry &b) {
    return a.unlocks > b.unlocks;
  });
  std::ostringstream out;
  for (int i = 0; i < int(entries.size()) && i < count; i++) {
    out << "[" << entries[i].unlocks << "] " << entries[i].text << "\n";
  }
  out << entries.size() << " near misses\n";
  return out.str();
}

static std::string json_string(const std::string &s)
{
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    }
    else if ((unsigned char)c < 0x20) {
      out += ' ';
    }
    else {
      out += c;
    }
  }
  return out + "\"";
}

std::string Solver::json() const
{
  const Impl &im = *impl_;
  std::ostringstream out;
  out << "[\n";
  bool first = true;
  auto reasons_json = [&](const std::vector<Reason> &reasons) {
    std::string r = "[";
    for (size_t k = 0; k < reasons.size(); k++) {
      r += (k ? ", " : "") + std::string("{\"reason\": ") + json_string(reasons[k].text) +
           ", \"loc\": " + json_string(relative_loc(reasons[k].loc)) + "}";
    }
    return r + "]";
  };
  for (size_t i = 0; i < im.slots.size(); i++) {
    const Slot &s = im.slots[i];
    if (!s.in_target || s.kind == 'A' || s.kind == 'I' || !im.reported(s) ||
        (!s.const_candidate && !s.ref_candidate))
    {
      continue;
    }
    const int root = im.find(int(i));
    out << (first ? "" : ",\n") << "  {\"name\": " << json_string(im.display(int(i)))
        << ", \"kind\": \"" << s.kind << "\", \"loc\": " << json_string(im.location(int(i)));
    if (s.const_candidate) {
      out << ", \"const\": " << (im.is_const[root] ? "true" : "false");
      if (!im.is_const[root]) {
        out << ", \"const_reasons\": " << reasons_json(im.const_reasons(int(i)));
      }
    }
    if (s.ref_candidate) {
      out << ", \"ref\": " << (im.is_ref[root] ? "true" : "false");
      if (!im.is_ref[root]) {
        out << ", \"ref_reasons\": " << reasons_json(im.ref_reasons(int(i)));
      }
    }
    out << "}";
    first = false;
  }
  out << "\n]\n";
  return out.str();
}

std::vector<std::string> apply_edits(const std::vector<Edit> &edits)
{
  std::map<std::string, std::vector<const Edit *>> by_file;
  for (const Edit &e : edits) {
    by_file[e.file].push_back(&e);
  }
  std::vector<std::string> modified;
  for (auto &[path, list] : by_file) {
    auto buffer = llvm::MemoryBuffer::getFile(path);
    if (!buffer) {
      llvm::errs() << "Could not read " << path << "\n";
      continue;
    }
    std::string text = std::string((*buffer)->getBuffer());
    /* Apply from the end so offsets stay valid. Insertions at the same offset
     * keep their sorted order. */
    std::stable_sort(list.begin(), list.end(), [](const Edit *a, const Edit *b) {
      return a->offset > b->offset;
    });
    bool ok = true;
    for (const Edit *e : list) {
      if (e->offset + e->length > text.size()) {
        llvm::errs() << "Edit out of range in " << path << "\n";
        ok = false;
        break;
      }
      text.replace(e->offset, e->length, e->text);
    }
    if (!ok) {
      continue;
    }
    std::error_code ec;
    llvm::raw_fd_ostream os(path, ec);
    if (ec) {
      llvm::errs() << "Could not write " << path << ": " << ec.message() << "\n";
      continue;
    }
    os << text;
    modified.push_back(path);
  }
  return modified;
}

}  // namespace rr
