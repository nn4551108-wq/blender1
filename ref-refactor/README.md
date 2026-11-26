# ref-refactor

Clang based tool that adds `const` to pointer and reference parameters and
locals, and converts pointer parameters and return values to references, where
it can prove this is correct. See `DESIGN.md` for the design.

## Building

Requires Clang and LLVM development libraries.

```bash
cd ref-refactor
mkdir build && cd build
cmake -G Ninja .. && ninja
ctest -j8
```

## Usage

Run from the Blender source root:

```bash
ref-refactor/build/ref_refactor <command> -p ../build_linux --target intern/cycles [options]
```

Commands:

- `solve`: analyze and print a summary, without editing.
- `apply`: analyze and edit files in the target paths.
- `explain <name>`: decisions and reasons for `qualname`, `qualname:param`
  (name, index or `return`) or `file:line`.
- `near-misses`: conversions blocked by exactly one reason, ordered by how many
  other conversions depend on them.
- `json`: all decisions and reasons for target files.

Options:

- `--target <path>`: files that may be edited. Repeatable.
- `--scan <path>`: translation units to analyze, defaults to the targets. All
  code calling or overriding target functions must be scanned. Unscanned
  callers are not updated.
- `--external <path>`: source files outside the scanned paths, lexed for
  identifiers. Functions whose name and outer scope (namespace or class) appear
  there are not converted to references, since those callers aren't updated.
  Defaults to the current directory, minus `lib`, `extern`, `release` and
  `build*` directories.
- `--mode const|ref|const,ref`: which conversions to make.
- `--type <name>`: only convert pointers to this type. Repeatable.
- `--hints <file or directory>`: hints, see below. Repeatable, a directory
  uses all `*.txt` files in it.
- `--only <path>`: only list near misses and json for slots under this path.
- `--cache <dir>`: fact cache. Unchanged translation units are not parsed again.
- `--stale-cache`: use cached facts even if sources changed, to explain or
  list near misses after `apply`.

Run `make format PATHS=<targets>` after `apply`.

Example for Cycles, where all callers are inside `intern/cycles` except a few C
API functions caught by `--external`:

```bash
ref-refactor/build/ref_refactor apply -p ../build_linux --target intern/cycles
make format PATHS=intern/cycles
```

## Agent workflow

The tool only converts what it can prove. The rest needs judgement:

1. `apply`, build, run tests, commit.
2. `near-misses`: each entry has a single blocking reason with a location.
3. For each entry, read the code and decide:
   - Pointer is never null, but the tool can't prove it: add a `nonnull` hint.
   - Dead null check (`if (!p) return;` where callers never pass null):
     remove it.
   - Callee that should be const: make it const, or add a `convert` hint.
   - Genuinely nullable or mutated: add a `skip` hint, so it no longer shows up.
4. Repeat from 1.

Use `explain` to see the full chain of reasons for a single parameter.

## Hints

One hint per line, `#` starts a comment. Always give the reason.

```
nonnull  ccl::svm_node_closure:sd      # every caller passes &sd from the integrator
convert  ccl::Scene::update:progress const  # force; the tool still makes all edits
convert  ccl::Scene::update:progress ref
skip     ccl::Object::apply_transform      # pointer stored for later use
skip     ccl::foo:bar ref
```

A `convert` hint skips the safety checks but not editability: the tool refuses
edits in macro bodies or files outside the targets.

## What blocks a conversion

- Uses that are not understood, which block rather than guess.
- Code that is not compiled in this configuration: a function or parameter name
  appearing in inactive `#if` blocks, or in source files no translation unit
  includes (GPU kernels, other platforms).
- Macros with other definitions in inactive code that the variable is passed to.
- Edits needed inside macro definitions or outside the target paths.
- Address taken (function pointers), overloads with similar signatures,
  virtual methods overriding code outside the scanned paths.
- References: null checks, pointer arithmetic, arrays, reassignment, values
  not proven non-null, nonnull attributes.
