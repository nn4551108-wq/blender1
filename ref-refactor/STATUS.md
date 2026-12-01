# Status

State of the Cycles conversion and remaining work, for picking it up again.
See `README.md` for usage and `DESIGN.md` for how the tool works.

## Branches

- `ref-refactor-tool`: the tool, and Cycles converted by it. "Tool:" commits
  change the tool, "Cleanup: Cycles:" commits are regenerated Cycles code: one
  per hint, per manual code change, or per tool improvement ("Run
  ref-refactor ...").
- `ref-refactor-base`: the unconverted Cycles code (`e30d51a41b2`) plus manual
  code changes. All regeneration starts from this branch, so manual changes go
  here and not in the converted code, where the next regeneration would revert
  them.
- `ref-refactor/hints/cycles/*.txt`: committed hints, one file per directory
  group, each with a reason.

## Continuing

Regenerate Cycles, for example after improving the tool:

```bash
ref-refactor/cuda/commands.py -o <dir>/cuda_commands.json
ref-refactor/commit_hints.py --original ref-refactor-base --target intern/cycles \
    -p ../build_linux --cache <cache> --hints-dir ref-refactor/hints/cycles \
    --extra-commands <dir>/cuda_commands.json --arrays intern/cycles/kernel
```

`--arrays` gives kernel pointer parameters used as arrays array syntax: `T
(&a)[N]` when all callers pass arrays of size `N`, `T a[]` for other non-null
ones. Host code is left for spans.

The extra commands parse the CUDA kernel with clang, so `__KERNEL_GPU__` code
is analyzed and edited like CPU code. It needs the CUDA toolkit
(`--cuda-path`), not nvcc builds.

OptiX, Metal, oneAPI and HIP-RT code, and code inactive in all parsed
configurations, is lexed. Calls there that resolve to a unique function by
name and number of arguments are edited as text, like `&x` to `x` or `p` to
`*p`, and so are `p->member` and `*p` uses of parameters. Constructor calls
(`T t(...)`, `make_unique<T>(...)`) resolve too, while type uses (`T *`,
`T::`, `~T`, base classes) don't count as calls. Definitions and declarations
there, like stubs for disabled features, get the same parameter edits as the
parsed declaration. Unnamed parameters match by their commented name. Other
uses of a name still block conversion. Manual changes on `ref-refactor-base` are
needed for functions with a second definition in such code, like
`scene_intersect()` per backend, and must be written in the unconverted
style, as the tool edits the call sites.

Without tool or hint changes this reproduces the committed code exactly, which
is a good check. Then `ninja install` in `../build_linux`, `ctest -j4 -R
cycles`, and commit `intern/cycles`.

A manual code change, like removing a dead null check:

1. Check out the base branch without building there:
   `git worktree add --no-checkout <dir> ref-refactor-base`, then in `<dir>`
   `git sparse-checkout set intern/cycles && git checkout ref-refactor-base`.
2. Commit the change there.
3. Regenerate here with `--original <that commit>`, build, test and commit with
   the same message.

New hints: run review agents with `agents/review_prompt.md`, one per directory
group, then `commit_hints.py ... --group <group> <proposal.txt>` per group,
sequentially. Hints without effect are reported and dropped. Build and test
afterwards.

Practical notes:

- The fact cache is about 1.2 GB per pass for Cycles, and regeneration uses
  `<cache>` and `<cache>_pass2`. Rebuilding the tool invalidates it. Reuse one
  directory; old caches once filled `/tmp`.
- Agents may run the tool while you work on it: build in another directory
  and replace `build/ref_refactor` with `mv`.
- `cycles_grease_pencil_cpu` and `cycles_grease_pencil_cpu_osl` fail on
  unmodified code on the development machine.
- Asserts abort in the development build, so render tests catch `nonnull`
  assumptions that don't hold, like `ShaderNode::input()` of a missing socket.
- Tool tests: `cd ref-refactor/build && ninja && ctest -j4`.

## All of Blender

The tool runs on all of Blender, from the Blender source root:

```bash
ref-refactor/build/ref_refactor apply -p ../build_linux --cache <cache> -j 10 \
    --target source --target intern --target tests/gtests \
    --scan source --scan intern --scan tests/gtests \
    --scan ../build_linux/source --scan ../build_linux/intern \
    --external tests --external build_files \
    --hints ref-refactor/hints/cycles --extra-commands <dir>/cuda_commands.json \
    --arrays intern/cycles/kernel
```

Extraction takes about 25 minutes and 14 GB of memory, and the cache about
3 GB. Scanning `../build_linux` covers generated code like RNA, which is
analyzed but not edited. Then `make format` on the changed files, in chunks as
the list is too long for one command line.

To check the result without a full build, run `solve` with a new cache
directory on the edited tree: translation units that fail to parse are
listed with their errors. The full build of the converted tree succeeded
before callback groups were added; tests were not run yet.

Notes:

- Function pointer parameters are slots per canonical function type,
  `FT@<type>#<index>`. Callbacks like operator `exec` are decided together with
  the function pointer type and calls through it.
- Macro arguments expanded more than once are edited when every expansion in
  the code makes the same edit. Overloads with the same name and number of
  parameters decide same-typed parameters and const/non-const returns together.
- Platform and GPU backend code is not parsed on Linux. Check those builds.

## Remaining opportunities in Cycles

`overview.py` gives counts by directory and blocking reason. Run on the
converted tree it shows what is left: in November 2026 about 3100 pointer
parameters and return values. Most are not hint material:

- About 1300 are blocked by macros and typedefs, nearly all the kernel
  `KernelGlobals` and `IntegratorState` handles.
- About 700 are arrays, buffers or genuinely nullable.
- About 570 are in inactive or external code: GPU-only and OSL-only code,
  Hydra overrides of USD methods, callbacks with their address taken.
- About 130 still lack a non-null proof, 310 are only passed on as pointers,
  and 95 are blocked by templates.

Done by hand on `ref-refactor-base`: node socket getters, `ShaderNode::clone()`,
node types (with `Node::is_node_type()`), `ShaderNode::find_input()`, and spans
for host side arrays (`util/span.h`), including `Attribute::data_span()` and
geometry positions and radii. OptiX, HIP-RT and Metal code was edited without
compiling it on the development machine, check those builds. Spans were not
used for:

- Kernel shared code (`util/math_*.h`, `util/transform.h`), as GPU kernels
  can't use `std::span`.
- Functions doing pointer arithmetic internally, like `IESFile::pack()`.

From the directory review agents and manual review:

- Kernel: remaining `ShaderData *sd`, closure pointers and out parameters are
  mostly blocked by callers in OptiX, Metal, oneAPI or HIP-RT files, which
  are not parsed. `KernelGlobals kg` and `IntegratorState state`
  stay as they are: the state is an `int` on GPU, and `KernelGlobals` is
  defined per backend.
- OSL closure setup functions generated by `kernel/osl/closures_template.h`
  are the roots of many `sd` chains; passing `*sd` there by hand would help.
- Members stored as pointers that could be references: `PathTraceTile::path_trace_`,
  `RenderScheduler::tile_manager_`, `cuda_device_`/`hip_device_` of queues,
  `device_sub_ptr::device`.
- Pointers that stay: `Scene::device` (set lazily), `device_memory::device`
  (moved between sub-devices), `BlenderSession::scene` (session recreated),
  `OSLGlobals` (null on GPU devices).
- `Attribute::resize` is blocked by the name based inactive code check
  (OptiX/HIPRT) and a dependent `resize` call.
- `VolumeNode::compile`: callers pass `nullptr` for optional sockets; a variant
  without them would allow references.
- Hydra: take `Scene &` from `get_owner()` instead of a cast pointer.
- `blender/id_map.h`: `add_or_update` returns through `T **r_data`.
- `MikkMeshWrapper`: optional normal, UV and tangent pointers could be `Span`
  or `std::optional`.
- `Object::geometry` is a nullable socket but dereferenced unconditionally in
  most places.

## Possible tool improvements

- Exclude pointers hidden behind typedefs (`KernelGlobals`, `IntegratorState`)
  from candidates; they make up most kernel near misses.
- `unique_ptr` members as field slots: `make_unique` is non-null, `reset()`,
  `nullptr` or a constructor not setting it is null. Would prove `.get()` of
  members that are always set.
- Functions named in unparsed GPU files are reported as "no callers found";
  treat their callers as unknown instead.
- Scan instantiations of generic lambdas, so dependent calls in them don't have
  to block by name.
- Dependent calls in templates are delegated for arguments, but return values
  of such calls still block.
- Methods defined in unparsed backend files (`MetalDevice::is_resident`) are
  not matched to the virtual they override; such overrides block by name.
- `this` passed through `make_unique` is not proven non-null.
- `--stale-cache` on the converted tree prints "no match" for hints whose slot
  already became a reference.
- Hints can't name functions in anonymous namespaces fully, only by suffix.
- The cache keeps one entry per translation unit; alternating trees need
  separate cache directories.
- Later phases: `std::optional` for pointers that need null checks.
- Callback groups: return values of function pointer types, lambdas converted
  to function pointers, and functions only assigned in inactive code (the
  function pointer type is now blocked when its name appears there).
