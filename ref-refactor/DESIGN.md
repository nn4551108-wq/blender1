# ref-refactor design

Current state and remaining work are in `STATUS.md`.

## Background: the previous tool

Evidence: the `ref-clean` branch alternates "Auto" and "Manual" commits. Each
Manual commit reverts or repairs ~1100 lines in ~100 files.

### Failures that caused manual work

1. **Inactive preprocessor code is invisible.** Analysis sees only the CPU
   configuration. Uses under `#ifdef __KERNEL_OPTIX__`, `__KERNEL_GPU__` or
   `#ifdef WITH_OSL` are missed: `svm_ao(..., sd, ...)` via `optixDirectCall`,
   `render_buffer` written on GPU only, `get_cpu_osl_memory()` returning
   `nullptr` without OSL. This causes most reverts in `kernel/`.
2. **Analysis and rewriting are decoupled.** Candidates are accepted, then the
   rewrite silently skips edits it cannot make: macro bodies (`graph/node.h`
   `get_##name##_socket()`), files outside the target dirs, typedef'd pointers.
   The result does not compile.
3. **Lambda copy captures.** `[task_pool]` capturing a converted reference
   copies the object. Sometimes this compiles and silently changes behavior.
4. **Unsound non-null heuristic.** "Dereferenced somewhere and no null check
   seen" is accepted as non-null proof (`svm_ao`, `svm_bevel`).
5. **One hop per run.** Const propagation and pass-through parameters only
   advance one call level per run, so it needed 7 Auto/Manual rounds.
6. **Null checks become `if (&p)`.** This leaves dead code and warnings that
   were later cleaned up by hand.

### Other defects found by reading

- When an inline header function is analyzed in several TUs, one "safe"
  verdict wins (no veto merge).
- Fuzzy USR suffix matching for static functions merges unrelated
  same-named static functions in different files.
- `int *a, *b;`: the const insertion is deduplicated by offset, so it applies
  to both declarators.
- Same-arity overloads are not checked, so `f(T *)` → `f(const T *)` can
  collide with an existing overload.
- `const_cast` is allowed. Const-overloaded methods (`Vector::operator[]`,
  `begin()`) always block, so many container parameters are missed.
- Headers passed to ClangTool fail with "compile command not found", and the
  error code is swallowed.
- Tests share `tmp/`, so `ctest -j` races. They pass only with `-j1`.
- Three full parses: scan, analyze and refactor. Global mutable state,
  duplicated code, dead branches.

## Design: a fact database and a global solver

### Pipeline

1. **extract**: parse each TU once, in parallel. Emit facts to a per-TU cache,
   re-extracted when the TU's inputs change.
2. **solve**: load all facts and compute decisions as a greatest fixpoint over
   the whole program, so a single run is enough.
3. **apply**: write edits. The edits are facts recorded during extract with
   conditions, so there is no re-parse.

### Facts

Facts are keyed by *slot*: a function parameter, a function return value or a
local variable.

- **Declaration sites**, for every redeclaration: edit locations, and whether
  they are editable (in a target file, not in a macro body).
- **Const facts** per slot:
  - `BLOCK reason @loc`.
  - `DEP slot`: becomes const-safe if that callee parameter or local becomes
    const.
  - The use classification is type-driven, handles const overloads, and
    treats unknown AST parents as blocks.
- **Ref facts** per slot:
  - Unconditional dereference, using a post-dominator CFG.
  - Every incoming value (call argument, initializer, return) classified as
    `addr-of`, `this`, `null`, `slot X` or `unknown`.
  - Null checks, reassignment, arithmetic, and so on.
- **Conditional edits** at each use, for example `insert "*" IF REF(callee
  param) && !REF(arg var)`.
- **Vetoes**:
  - Address taken.
  - Default `nullptr` argument.
  - `extern "C"` (ref only).
  - Same-arity overloads.
  - Dependent calls by name.
  - Lambda-to-function-pointer conversion.
  - **Identifiers appearing in inactive `#if` regions**: function names
    anywhere, parameter names within the function body. This targets
    failure 1.
- **Groups**: overriding virtual methods form one union, decided together.

### Solver rules

- **CONST**: no block, every DEP is const, and every declaration edit is
  editable.
- **REF**: no veto, uses are rewritable, and non-null is proven. The proof is
  either an unconditional dereference in every body of the group, or every
  incoming value proven (`addr-of`, `this`, or a slot that is itself REF).
- If a needed edit is not editable, the solver drops a slot in its condition
  and iterates. The output then always contains every edit it needs.

### Agent-oriented interface

- `explain <symbol | file:line>`: why a slot was not converted, as a chain of
  reasons with locations. For example: const blocked because `baz(scene)` at
  `x.cc:12` needs `baz` param 0 const, which is blocked by a write to
  `scene->r.cfra` at `y.cc:40`.
- `near-misses`: slots blocked by exactly one reason, ranked by how many
  further conversions they unlock. The agent works through this list.
- **Hints file**, written by the agent, reviewed by you and committed with
  each change:

  ```
  nonnull  <qualified-name> <param>  # reason: all callers checked, ...
  convert  <qualified-name> <param> ref|const   # force, tool does mechanics
  skip     <qualified-name> [<param>]           # reason: ...
  ```

  The tool performs all mechanical edits (body, call sites, captures) for
  hinted slots. It still refuses edits it cannot make, and reports them.
- JSON output for agents, plus a short text summary that can be used for
  commit messages.
- Agent loop: `extract` → `solve`/`apply` → build → for the remaining
  `near-misses`, inspect code, add hints or make small code changes (for
  example remove a dead null check) → repeat.

### Defaults: soundness over coverage

- No heuristic non-null by default. That judgement goes into agent-written
  `nonnull` hints instead.
- Null-checked parameters are not converted to references. The agent removes
  the dead checks first.
- Copy captures are rewritten (`[p]` → `[&p]`, `[=]` → `[=, &p]`).
- Function-pointer and callback groups (operator `exec`/`poll`, gizmo
  typedefs, the January bContext work) come in phase 2. The fact model has a
  slot kind for function-pointer types, so they fit later.

### Additions found while running on Cycles

- Source files that no translation unit includes (GPU kernels, Metal,
  Windows) are lexed. Their identifiers count as inactive code.
- Headers included several times with different macros (Cycles BVH
  traversal) define several functions with the same source text. Slots
  declared at the same location are decided together.
- Calls inside template instantiations that are dependent in the template
  (`std::vector::emplace_back` constructing an object) block references.
- Without scanning all callers (`--scan`), source files outside the scanned
  paths are lexed. Functions whose name and outer scope appear there are not
  converted to references.
- Translation units with compile errors stop `apply`, since their uses are
  unknown.

### Added after the first Cycles review

- Const methods: a slot for `this`, edited as `) const`. Calling a non-const
  method is a dependency on that method becoming const.
- Const is deep for all slots: data reached through pointer and reference
  members counts as part of the object.
- Dependent calls naming a single function (template) are resolved, like
  `svm_node_closure_bsdf<mask, type>(kg, state, sd, ...)`.
- Methods named in inactive code are only blocked when their class name
  appears in the same region.
- Arguments to templates with deduced types are analyzed in the instantiated
  body as hypothetical slots without edits. Arguments sharing a deduced type
  become const together.
- Pointers dereferenced inside a macro argument may become references even if
  the macro has other definitions.

### Added during the agent hint passes

- Pointer fields are slots, `nonnull` hints on fields make all reads non-null.
  Fields assigned from unproven values or outside analyzed code are unknown.
- An argument dereferenced in the same call, like
  `scene->integrator->tag_update(scene)`, is non-null.
- A local pointer read only where a null check guarantees it, like after
  `if (!p) return;`, is non-null. Uses a dominator tree on the CFG; the
  variable must not be modified anywhere in the function.
- `&p->member` is non-null, forming it already requires `p` to be non-null.
- Unused parameters may become references. Passing a pointer to itself in a
  recursive call is not a use.
- `assert(p)`, `BLI_assert(p)` and `DCHECK(p)` style null checks are removed
  instead of blocking.
- Arguments of function template instantiations outside the targets that are
  only passed on with `std::forward`, like `std::make_unique` and
  `emplace_back`, are handled like calls to the target constructor. Calls to
  them from instantiations still block.
- Dependent calls block functions by name only in templates without
  instantiations, or in lambdas, since generic lambda instantiations are not
  scanned. Other dependent calls are covered by blocking the callees resolved
  in instantiations.
- Parameters expanded from a pack get separate hypothetical slots.

### Later phases

- Function pointer and callback groups (operator `exec`/`poll`, gizmo
  typedefs).
- `std::optional` for pointers that genuinely need null checks, reusing the
  null-check facts.

### Scope of phase 1

- Const: parameters and locals.
- Ref: parameters and returns.
- Virtual groups.
- Hints, `explain`, `near-misses`.
- Port the existing 57 test inputs. Expectations change where the old
  behavior was unsound, for example `if (&p)`.
