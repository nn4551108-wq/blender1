#pragma once

#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

namespace rr {

struct SolveOptions {
  /** Path prefixes whose files may be edited. */
  std::vector<std::string> targets;
  std::vector<std::string> hints_files;
  /** Only report slots in files starting with these prefixes, all when empty. */
  std::vector<std::string> only;
  bool enable_const = true;
  bool enable_ref = true;
  /**
   * Path prefixes where pointer parameters used as arrays get array syntax:
   * "T (&a)[N]" when all callers pass arrays of size N, otherwise "T a[]".
   */
  std::vector<std::string> arrays;
  /** Only convert pointers to these types, all when empty. */
  std::vector<std::string> types;
  /**
   * Identifiers in source files outside the scanned paths. Functions that may
   * be called from there can't become references, the callers are not seen.
   */
  std::unordered_set<std::string> external_names;
};

struct Edit {
  std::string file;
  unsigned offset = 0;
  unsigned length = 0;
  std::string text;
};

class Solver {
 public:
  explicit Solver(const SolveOptions &options);
  ~Solver();

  void add_facts(const std::vector<std::string> &lines);
  void solve();

  /** Edits for the solution, sorted by file and offset. */
  std::vector<Edit> edits() const;
  /** Short summary of decisions in target files. */
  std::string summary() const;
  /** Decisions and reasons for slots matching a qualified name or file:line. */
  std::string explain(const std::string &pattern) const;
  /** Slots blocked by a single reason, most impactful first. */
  std::string near_misses(int count) const;
  /** Machine readable decisions and reasons for all slots in target files. */
  std::string json() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/** Apply edits to files on disk, returns modified files. */
std::vector<std::string> apply_edits(const std::vector<Edit> &edits);

}  // namespace rr
