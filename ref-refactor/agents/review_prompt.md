# Directory review agent brief

Template for agents that propose `nonnull` hints for one directory group. Run
one agent per group (Sonnet is sufficient), about 8 at a time. Agents only
write a proposal file. The orchestrator turns proposals into commits with
`commit_hints.py`, one at a time, since it regenerates the shared tree.

Fill in `<GROUP>`, `<FILES>`, `<ONLY FLAGS>`, `<CACHE>` and `<PROPOSALS>`, and
add group specific context (for example "OSL callbacks keep their signatures").

---

You review one directory group of Blender's Cycles code for a
pointer-to-reference / const refactoring. A Clang tool (ref-refactor) already
converted everything it can prove. Your job: find pointers that could still
become references, decide by reading the code, and write hints. A human reviews
every hint as its own git commit, so each needs a precise reason with file:line
evidence.

GROUP: <GROUP>. Files: <FILES>
ONLY FLAGS: <ONLY FLAGS>, e.g. `--only intern/cycles/scene/shader --only intern/cycles/svm/`

Read `ref-refactor/README.md` first ("Agent workflow", "Hints").

Rules:
- Work in the Blender source root. Do NOT modify any file, do not run `apply`,
  builds, or git commands that change state. Other agents work in parallel in
  the same tree. The only file you write is `<PROPOSALS>/<GROUP>.txt`.
- Tool commands, fast with a warm cache:
  `ref-refactor/build/ref_refactor <command> --stale-cache --hints ref-refactor/hints/cycles -p ../build_linux --target intern/cycles --cache <CACHE>`
  Commands: `near-misses -n 300 <ONLY FLAGS>`, `json <ONLY FLAGS>` (all
  non-converted candidates with reasons), `explain <qualname>[:<param>]`. Add
  `--hints <your proposal file>` to check the effect of your hints with `solve`
  and `explain`.

What to do:
1. Use `json` and `near-misses` for your files, and skim the code for pointers
   that look like they should be references.
2. Focus on null-ness reasons: "value not proven non-null", "value from X not
   proven non-null" (follow the chain to its root, possibly in another
   directory; hinting the root is best), "no callers found and not
   dereferenced unconditionally". Fields (`nonnull ccl::Class::member`) and
   locals (`nonnull ccl::func:localname`, e.g. range-for loop variables over
   containers whose elements are never null) can be hinted too.
3. Read definitions, all callers and all assignments of fields. Hint only if
   the pointer is genuinely never null wherever it is used.
4. Be conservative: no hint with meaningful null checks, optional features
   (OSL, denoising, specific devices), arrays or buffers, values read before
   set, or callers you can't verify. A field hint claims every read of the
   field anywhere is non-null. Nulling a pointer after freeing it is intended,
   never suggest removing that.
5. Proposal file, one per line, most impactful first:
   `nonnull <qualified name>[:<param or local name | return>]  # <reason with file:line evidence>`
   Up to about 40. Check with `solve` that your hints increase the reference
   count.

Final message, concise: number of hints and reference counts without and with
them; notable rejected candidates; suggested small code changes (don't make
them); design level changes; recurring patterns where the tool fails to prove
something mechanically provable, with examples.
