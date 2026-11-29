/* ref_refactor: make pointers const and convert them to references.
 *
 * Commands:
 *   apply         Extract facts, solve and edit target files.
 *   solve         Extract facts and solve, print a summary without editing.
 *   explain X     Why a function parameter (qualname[:param]) or file:line
 *                 was or was not converted.
 *   near-misses   Slots blocked by a single reason, for manual follow-up.
 *   json          All decisions and reasons for target files. */

#include "extract.hh"
#include "facts.hh"
#include "solve.hh"

#include "clang/Tooling/JSONCompilationDatabase.h"
#include "llvm/ADT/StringExtras.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/Compression.h"
#include "llvm/Support/FileSystem.h"
#include "llvm/Support/MemoryBuffer.h"
#include "llvm/Support/Path.h"
#include "llvm/Support/Program.h"
#include "llvm/Support/SHA1.h"
#include "llvm/Support/ThreadPool.h"
#include "llvm/Support/Threading.h"
#include "llvm/Support/raw_ostream.h"

#include <atomic>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <unordered_set>

namespace cl = llvm::cl;

static cl::OptionCategory category("ref_refactor options");
static cl::list<std::string> positional(cl::Positional,
                                        cl::desc("<command> [argument]"),
                                        cl::OneOrMore,
                                        cl::cat(category));
static cl::opt<std::string> build_path("p",
                                       cl::desc("Build directory with compile_commands.json"),
                                       cl::cat(category));
static cl::list<std::string> targets("target",
                                     cl::desc("Path whose files may be edited (repeatable)"),
                                     cl::cat(category));
static cl::list<std::string> scan_paths(
    "scan",
    cl::desc("Path whose translation units are analyzed (repeatable, default: targets)"),
    cl::cat(category));
static cl::list<std::string> array_paths(
    "arrays",
    cl::desc("Path whose pointer parameters used as arrays get array syntax (repeatable)"),
    cl::cat(category));
static cl::list<std::string> extra_commands(
    "extra-commands",
    cl::desc("Additional compile_commands.json, e.g. for GPU kernels (repeatable)"),
    cl::cat(category));
static cl::opt<std::string> cache_dir("cache",
                                      cl::desc("Fact cache directory"),
                                      cl::init("ref-refactor-cache"),
                                      cl::cat(category));
static cl::list<std::string> hints_files("hints",
                                       cl::desc("Hints file written by an agent or human"),
                                       cl::cat(category));
static cl::opt<std::string> mode("mode",
                                 cl::desc("Conversions: const, ref or const,ref"),
                                 cl::init("const,ref"),
                                 cl::cat(category));
static cl::list<std::string> types("type",
                                   cl::desc("Only convert pointers to this type (repeatable)"),
                                   cl::cat(category));
static cl::list<std::string> external_paths(
    "external",
    cl::desc("Paths with code calling into the targets that is not scanned, lexed for "
             "identifiers (repeatable, default: current directory)"),
    cl::cat(category));
static cl::opt<unsigned> jobs("j", cl::desc("Parallel jobs"), cl::init(0), cl::cat(category));
static cl::opt<int> count("n", cl::desc("Number of near misses to list"), cl::init(50),
                          cl::cat(category));
static cl::opt<bool> verbose("verbose", cl::desc("Verbose output"), cl::cat(category));
static cl::opt<bool> stale_cache(
    "stale-cache",
    cl::desc("Use cached facts even if sources changed, e.g. to explain after apply"),
    cl::cat(category));
static cl::list<std::string> only_paths(
    "only",
    cl::desc("Only list near misses and json for slots in files starting with this path "
             "(repeatable)"),
    cl::cat(category));
static cl::opt<bool> allow_errors("allow-errors",
                                  cl::desc("Apply edits even if some translation units failed"),
                                  cl::cat(category));

/** Bump when the fact format or extraction changes. */
static const char *fact_version = "rr-facts-2";

static bool starts_with_path(const std::string &file, const std::string &prefix)
{
  if (file.compare(0, prefix.size(), prefix) != 0) {
    return false;
  }
  return file.size() == prefix.size() || file[prefix.size()] == '/' || prefix.back() == '/';
}

static bool in_paths(const std::string &file, const std::vector<std::string> &paths)
{
  for (const std::string &path : paths) {
    if (starts_with_path(file, path)) {
      return true;
    }
  }
  return false;
}

static std::string sha1_hex(const std::string &text)
{
  llvm::SHA1 sha;
  sha.update(text);
  const auto digest = sha.final();
  std::string hex;
  for (const uint8_t byte : digest) {
    static const char *chars = "0123456789abcdef";
    hex += chars[byte >> 4];
    hex += chars[byte & 15];
  }
  return hex;
}

static std::string file_stamp(const std::string &path)
{
  llvm::sys::fs::file_status status;
  if (llvm::sys::fs::status(path, status)) {
    return "missing";
  }
  return std::to_string(status.getLastModificationTime().time_since_epoch().count()) + ":" +
         std::to_string(status.getSize());
}

/** Identity of this tool build, so cached facts are invalidated when it changes. */
static std::string tool_stamp(const char *argv0)
{
  const std::string path = llvm::sys::fs::getMainExecutable(argv0, (void *)&tool_stamp);
  return std::string(fact_version) + ":" + file_stamp(path);
}

struct CacheEntry {
  std::vector<std::string> facts;
  std::vector<std::string> dependencies;
};

/** Content hash of a file, memoized for the run. Used when only the modification
 * time changed, e.g. after restoring files with git. */
static std::string file_hash(const std::string &path)
{
  static std::mutex mutex;
  static std::unordered_map<std::string, std::string> hashes;
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = hashes.find(path);
    if (it != hashes.end()) {
      return it->second;
    }
  }
  auto buffer = llvm::MemoryBuffer::getFile(path);
  const std::string hash = buffer ? sha1_hex(std::string((*buffer)->getBuffer())) : "missing";
  std::lock_guard<std::mutex> lock(mutex);
  hashes[path] = hash;
  return hash;
}

/* Cache files are zstd compressed, preceded by the uncompressed size. Facts are
 * highly repetitive, uncompressed they take tens of gigabytes for all of Blender. */
static bool read_compressed(const std::string &path, std::string &r_text)
{
  auto buffer = llvm::MemoryBuffer::getFile(path);
  if (!buffer || (*buffer)->getBufferSize() < sizeof(uint64_t)) {
    return false;
  }
  const llvm::StringRef data = (*buffer)->getBuffer();
  uint64_t size = 0;
  memcpy(&size, data.data(), sizeof(size));
  llvm::SmallVector<uint8_t, 0> text;
  if (llvm::Error error = llvm::compression::zstd::decompress(
          llvm::arrayRefFromStringRef(data.drop_front(sizeof(size))), text, size))
  {
    llvm::consumeError(std::move(error));
    return false;
  }
  r_text.assign(text.begin(), text.end());
  return true;
}

static bool read_cache(const std::string &path, const std::string &stamp, CacheEntry &r_entry)
{
  std::string text;
  if (!read_compressed(path, text)) {
    return false;
  }
  std::istringstream in(text);
  std::string line;
  if (!std::getline(in, line) || (line != stamp && !stale_cache)) {
    return false;
  }
  while (std::getline(in, line)) {
    if (line == "---") {
      break;
    }
    const auto fields = rr::split_fields(line);
    if (fields.size() != 3) {
      return false;
    }
    if (!stale_cache && file_stamp(std::string(fields[0])) != fields[1] &&
        file_hash(std::string(fields[0])) != fields[2])
    {
      return false;
    }
    r_entry.dependencies.emplace_back(fields[0]);
  }
  while (std::getline(in, line)) {
    r_entry.facts.push_back(line);
  }
  return true;
}

static void write_cache(const std::string &path, const std::string &stamp, const CacheEntry &entry)
{
  const std::string tmp = path + ".tmp";
  {
    std::ostringstream out;
    out << stamp << "\n";
    for (const std::string &dep : entry.dependencies) {
      out << dep << "\t" << file_stamp(dep) << "\t" << file_hash(dep) << "\n";
    }
    out << "---\n";
    for (const std::string &fact : entry.facts) {
      out << fact << "\n";
    }

    const std::string text = out.str();
    llvm::SmallVector<uint8_t, 0> compressed;
    llvm::compression::zstd::compress(llvm::arrayRefFromStringRef(text), compressed, 3);
    const uint64_t size = text.size();
    std::ofstream file(tmp, std::ios::binary);
    file.write(reinterpret_cast<const char *>(&size), sizeof(size));
    file.write(reinterpret_cast<const char *>(compressed.data()), compressed.size());
  }
  llvm::sys::fs::rename(tmp, path);
}

static std::string clang_resource_dir()
{
#ifdef RR_CLANG_RESOURCE_DIR
  return RR_CLANG_RESOURCE_DIR;
#else
  return "";
#endif
}

/**
 * Compile commands from several databases, the first one with commands for a
 * file wins. Extra databases come first, the build database may infer commands
 * for files it does not know, like a CUDA kernel next to a CPU kernel.
 */
class MergedCompilationDatabase : public clang::tooling::CompilationDatabase {
 public:
  std::vector<std::unique_ptr<clang::tooling::CompilationDatabase>> databases;

  std::vector<clang::tooling::CompileCommand> getCompileCommands(
      llvm::StringRef file) const override
  {
    for (const auto &db : databases) {
      std::vector<clang::tooling::CompileCommand> commands = db->getCompileCommands(file);
      if (!commands.empty()) {
        return commands;
      }
    }
    return {};
  }

  std::vector<std::string> getAllFiles() const override
  {
    std::set<std::string> files;
    for (const auto &db : databases) {
      for (std::string &file : db->getAllFiles()) {
        files.insert(std::move(file));
      }
    }
    return std::vector<std::string>(files.begin(), files.end());
  }
};

/** Directory with OSL shaders, whose headers are not C++. */
static bool is_osl_directory(const std::string &dir)
{
  static std::mutex mutex;
  static std::unordered_map<std::string, bool> cache;
  std::lock_guard<std::mutex> lock(mutex);
  auto it = cache.find(dir);
  if (it != cache.end()) {
    return it->second;
  }
  bool osl = false;
  std::error_code ec;
  for (llvm::sys::fs::directory_iterator file(dir, ec), end; file != end && !ec;
       file.increment(ec))
  {
    if (llvm::sys::path::extension(file->path()) == ".osl") {
      osl = true;
      break;
    }
  }
  cache[dir] = osl;
  return osl;
}

/**
 * Extract facts for all translation units in the scan paths, using the cache,
 * and add them to the solver.
 */
static void extract_all(const clang::tooling::CompilationDatabase &db,
                        const std::vector<std::string> &scan,
                        const std::string &stamp,
                        rr::Solver &solver,
                        int &r_failed)
{
  std::vector<std::string> files;
  for (const std::string &file : db.getAllFiles()) {
    if (in_paths(rr::normalize_path(file), scan)) {
      files.push_back(file);
    }
  }
  std::sort(files.begin(), files.end());

  llvm::sys::fs::create_directories(cache_dir);
  std::vector<std::string> extra_args = {"-w",
                                         "-Wno-unknown-warning-option",
                                         "-ferror-limit=0",
                                         "-Wno-error"};
  const std::string resource_dir = clang_resource_dir();
  if (!resource_dir.empty()) {
    extra_args.push_back("-resource-dir=" + resource_dir);
  }

  /* Cache file of each successful translation unit. */
  std::vector<std::string> cache_paths(files.size());
  std::set<std::string> parsed_files;
  std::atomic<int> extracted(0), cached(0), failed(0);
  std::mutex output_mutex;

  const unsigned threads = jobs ? unsigned(jobs) : llvm::hardware_concurrency().compute_thread_count();
  llvm::DefaultThreadPool pool(llvm::hardware_concurrency(threads));
  for (size_t i = 0; i < files.size(); i++) {
    pool.async([&, i]() {
      const std::string &file = files[i];
      std::string command_text;
      for (const auto &command : db.getCompileCommands(file)) {
        for (const std::string &arg : command.CommandLine) {
          command_text += arg + " ";
        }
      }
      const std::string key = sha1_hex(file + "\n" + command_text);
      const std::string cache_path = cache_dir + "/" + key + ".facts";

      /* Facts are not kept in memory, with duplicates they don't fit. */
      CacheEntry entry;
      if (read_cache(cache_path, stamp, entry)) {
        cached++;
        cache_paths[i] = cache_path;
        std::lock_guard<std::mutex> lock(output_mutex);
        parsed_files.insert(entry.dependencies.begin(), entry.dependencies.end());
        return;
      }
      entry = {};
      rr::TUResult result = rr::extract_translation_unit(db, file, extra_args);
      if (!result.parsed || !result.errors.empty()) {
        /* Facts would be incomplete, which is unsafe. Not cached so the
         * error is reported again. */
        failed++;
        std::lock_guard<std::mutex> lock(output_mutex);
        llvm::errs() << "Failed to parse " << file << "\n";
        for (const std::string &error : result.errors) {
          llvm::errs() << "  " << error << "\n";
        }
        return;
      }
      entry.facts = std::move(result.facts);
      entry.dependencies = std::move(result.dependencies);
      write_cache(cache_path, stamp, entry);
      cache_paths[i] = cache_path;
      {
        std::lock_guard<std::mutex> lock(output_mutex);
        parsed_files.insert(entry.dependencies.begin(), entry.dependencies.end());
      }
      const int done = ++extracted;
      if (verbose || done % 20 == 0) {
        std::lock_guard<std::mutex> lock(output_mutex);
        llvm::errs() << "[" << done << "] " << file << "\n";
      }
    });
  }
  pool.wait();
  llvm::errs() << "Translation units: " << files.size() << " (" << extracted << " extracted, "
               << cached << " cached, " << failed << " failed)\n";

  /* In file order, so results don't depend on thread timing. */
  for (const std::string &cache_path : cache_paths) {
    if (cache_path.empty()) {
      continue;
    }
    std::string text;
    if (!read_compressed(cache_path, text)) {
      llvm::report_fatal_error(llvm::Twine("Failed to read ") + cache_path);
    }
    /* The facts follow the stamp and dependencies. */
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line) && line != "---") {
    }
    std::vector<std::string> facts;
    while (std::getline(in, line)) {
      facts.push_back(line);
    }
    solver.add_facts(facts);
  }

  /* Source files that no translation unit includes: GPU kernels, other
   * platforms. Their identifiers block conversion of same-named functions. */
  static const std::set<std::string> extensions = {
      ".h", ".hh", ".hpp", ".c", ".cc", ".cpp", ".cxx", ".cu", ".cl", ".metal", ".mm", ".m", ".hip"};
  int unparsed = 0;
  for (const std::string &root : scan) {
    std::error_code ec;
    for (llvm::sys::fs::recursive_directory_iterator it(root, ec), end; it != end && !ec;
         it.increment(ec))
    {
      const std::string path = rr::normalize_path(it->path());
      if (!extensions.count(llvm::sys::path::extension(path).str()) || parsed_files.count(path)) {
        continue;
      }
      if (is_osl_directory(llvm::sys::path::parent_path(path).str())) {
        /* OSL shader headers, a different language with its own functions. */
        continue;
      }
      solver.add_facts(rr::extract_unparsed_file(path));
      unparsed++;
      if (verbose) {
        llvm::errs() << "Unparsed: " << path << "\n";
      }
    }
  }
  llvm::errs() << "Unparsed source files: " << unparsed << "\n";
  r_failed = failed;
}

/**
 * Identifiers in source files outside the scanned paths, cached until any
 * file changes. Third party and build directories are skipped.
 */
static std::unordered_set<std::string> collect_external_names(
    const std::vector<std::string> &roots, const std::vector<std::string> &scan)
{
  static const std::set<std::string> extensions = {
      ".h", ".hh", ".hpp", ".c", ".cc", ".cpp", ".cxx", ".cu", ".cl", ".metal", ".mm", ".m"};
  static const std::set<std::string> skip_dirs = {".git", "lib", "extern", "release"};

  std::vector<std::string> files;
  for (const std::string &root : roots) {
    std::error_code ec;
    for (llvm::sys::fs::recursive_directory_iterator it(root, ec), end; it != end && !ec;
         it.increment(ec))
    {
      const std::string path = it->path();
      const std::string name = llvm::sys::path::filename(path).str();
      if (it->type() == llvm::sys::fs::file_type::directory_file) {
        if (skip_dirs.count(name) || name.rfind("build", 0) == 0 ||
            in_paths(rr::normalize_path(path), scan))
        {
          it.no_push();
        }
        continue;
      }
      if (extensions.count(llvm::sys::path::extension(path).str())) {
        files.push_back(path);
      }
    }
  }
  std::sort(files.begin(), files.end());

  std::string stamp_text;
  for (const std::string &file : files) {
    stamp_text += file + "\t" + file_stamp(file) + "\n";
  }
  const std::string stamp = std::string(fact_version) + ":" + sha1_hex(stamp_text);
  const std::string cache_path = cache_dir + "/external.names";

  std::unordered_set<std::string> names;
  std::ifstream in(cache_path);
  std::string line;
  if (in && std::getline(in, line) && line == stamp) {
    while (std::getline(in, line)) {
      names.insert(line);
    }
    return names;
  }

  for (const std::string &file : files) {
    auto buffer = llvm::MemoryBuffer::getFile(file);
    if (!buffer) {
      continue;
    }
    for (std::string &name : rr::lex_identifiers((*buffer)->getBuffer())) {
      names.insert(std::move(name));
    }
  }
  llvm::sys::fs::create_directories(cache_dir);
  std::ofstream out(cache_path);
  out << stamp << "\n";
  for (const std::string &name : names) {
    out << name << "\n";
  }
  llvm::errs() << "External source files: " << files.size() << "\n";
  return names;
}

int main(int argc, const char **argv)
{
  cl::HideUnrelatedOptions(category);
  cl::ParseCommandLineOptions(argc, argv, "Make pointers const and convert them to references\n");

  const std::string command = positional[0];
  const std::string argument = positional.size() > 1 ? positional[1] : "";
  static const std::set<std::string> commands = {"apply", "solve", "explain", "near-misses", "json"};
  if (!commands.count(command)) {
    llvm::errs() << "Unknown command " << command << "\n";
    return 1;
  }
  if (targets.empty()) {
    llvm::errs() << "No --target paths specified\n";
    return 1;
  }
  if (build_path.empty()) {
    llvm::errs() << "No build directory (-p) specified\n";
    return 1;
  }

  std::string error;
  auto db = std::make_unique<MergedCompilationDatabase>();
  for (const std::string &path : extra_commands) {
    auto extra_db = clang::tooling::JSONCompilationDatabase::loadFromFile(
        path, error, clang::tooling::JSONCommandLineSyntax::AutoDetect);
    if (!extra_db) {
      llvm::errs() << error << "\n";
      return 1;
    }
    db->databases.push_back(std::move(extra_db));
  }
  if (auto build_db = clang::tooling::JSONCompilationDatabase::loadFromDirectory(build_path,
                                                                                error))
  {
    db->databases.push_back(std::move(build_db));
  }
  else {
    llvm::errs() << error << "\n";
    return 1;
  }

  rr::SolveOptions options;
  for (const std::string &target : targets) {
    options.targets.push_back(rr::normalize_path(target));
  }
  for (const std::string &path : array_paths) {
    options.arrays.push_back(rr::normalize_path(path));
  }
  std::vector<std::string> scan;
  for (const std::string &path : (scan_paths.empty() ? targets : scan_paths)) {
    scan.push_back(rr::normalize_path(path));
  }
  /* Hints files, or directories with *.txt hints files. */
  for (const std::string &hints : hints_files) {
    if (llvm::sys::fs::is_directory(hints)) {
      std::error_code ec;
      std::vector<std::string> files;
      for (llvm::sys::fs::directory_iterator it(hints, ec), end; it != end && !ec; it.increment(ec))
      {
        if (llvm::sys::path::extension(it->path()) == ".txt") {
          files.push_back(it->path());
        }
      }
      std::sort(files.begin(), files.end());
      options.hints_files.insert(options.hints_files.end(), files.begin(), files.end());
    }
    else {
      options.hints_files.push_back(hints);
    }
  }
  for (const std::string &only : only_paths) {
    /* A directory, or a prefix of a file name: normalize the directory part. */
    if (!only.empty() && only.back() == '/') {
      options.only.push_back(rr::normalize_path(only) + "/");
      continue;
    }
    const std::string dir = std::string(llvm::sys::path::parent_path(only));
    const std::string name = std::string(llvm::sys::path::filename(only));
    options.only.push_back(rr::normalize_path(dir.empty() ? "." : dir) + "/" + name);
  }
  options.types.assign(types.begin(), types.end());
  std::vector<std::string> external_roots(external_paths.begin(), external_paths.end());
  if (external_roots.empty()) {
    external_roots.push_back(".");
  }
  options.external_names = collect_external_names(external_roots, scan);
  options.enable_const = mode.find("const") != std::string::npos;
  options.enable_ref = mode.find("ref") != std::string::npos;

  rr::Solver solver(options);
  int failed = 0;
  extract_all(*db, scan, tool_stamp(argv[0]), solver, failed);
  if (stale_cache && command == "apply") {
    llvm::errs() << "Not applying edits from stale facts\n";
    return 1;
  }
  if (failed && command == "apply" && !allow_errors) {
    llvm::errs() << "Not applying edits: uses in failed translation units are unknown. "
                    "Use --allow-errors to apply anyway.\n";
    return 1;
  }

  solver.solve();

  if (command == "explain") {
    llvm::outs() << solver.explain(argument);
    return 0;
  }
  if (command == "near-misses") {
    llvm::outs() << solver.near_misses(count);
    return 0;
  }
  if (command == "json") {
    llvm::outs() << solver.json();
    return 0;
  }

  llvm::outs() << solver.summary();
  if (command == "apply") {
    const std::vector<rr::Edit> edits = solver.edits();
    const std::vector<std::string> modified = rr::apply_edits(edits);
    llvm::outs() << edits.size() << " edits in " << modified.size() << " files\n";
  }
  return 0;
}
