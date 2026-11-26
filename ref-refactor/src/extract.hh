#pragma once

#include <string>
#include <vector>

namespace clang::tooling {
class CompilationDatabase;
}

namespace rr {

struct TUResult {
  /** Sorted, unique fact lines. */
  std::vector<std::string> facts;
  /** Absolute paths of all files read while parsing, for cache invalidation. */
  std::vector<std::string> dependencies;
  /** First few compile errors, facts may be incomplete when not empty. */
  std::vector<std::string> errors;
  bool parsed = false;
};

/** Parse one translation unit and extract facts. */
TUResult extract_translation_unit(const clang::tooling::CompilationDatabase &db,
                                  const std::string &file,
                                  const std::vector<std::string> &extra_args);

/**
 * Facts for a source file that no translation unit parses (GPU kernels, other
 * platforms). All identifiers are treated as used in inactive code.
 */
std::vector<std::string> extract_unparsed_file(const std::string &path);

/** Absolute path with symlinks and dots resolved where possible. */
std::string normalize_path(const std::string &path);

}  // namespace rr
