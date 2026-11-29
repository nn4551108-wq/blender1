#!/usr/bin/env python3
"""
Commit hints one at a time, so each can be reviewed as a git commit.

For each hint line in the new hints file, the hint is added to the hints
directory, the target code is regenerated from the original revision with all
hints so far, formatted and committed. The commit message contains the hint and
its reason, the diff the conversions it unlocks. Hints that change nothing are
reported and not committed.

Run from the source root, for example:
  ref-refactor/commit_hints.py --original ref-refactor-base --target intern/cycles \\
      -p ../build_linux --cache /tmp/cache --hints-dir ref-refactor/hints/cycles \\
      --group scene --title-prefix "Cleanup: Cycles" new_hints.txt

Without a hints file, only regenerates the target code with the committed hints.
"""

import argparse
import os
import subprocess
import sys


def run(cmd, check=True, capture=False):
    return subprocess.run(cmd, check=check, text=True,
                          stdout=subprocess.PIPE if capture else None,
                          stderr=subprocess.STDOUT if capture else None)


def regenerate(args, tool):
    """Restore target code from the original revision and apply all hints."""
    run(["git", "restore", "--source=" + args.original, "--worktree", "--"] + args.target)

    # Edits can expose more conversions, apply until nothing changes. Each pass
    # has its own cache, as the cache holds one entry per translation unit.
    for i in range(args.passes):
        before = diff_hash(args)
        cache = args.cache if i == 0 else f"{args.cache}_pass{i + 1}"
        cmd = [tool, "apply", "-p", args.p, "--cache", cache, "--hints", args.hints_dir]
        for target in args.target:
            cmd += ["--target", target]
        for extra in args.extra_commands:
            cmd += ["--extra-commands", extra]
        for path in args.arrays:
            cmd += ["--arrays", path]
        result = run(cmd, check=False, capture=True)
        if result.returncode != 0:
            print(result.stdout)
            sys.exit("apply failed")
        if diff_hash(args) == before:
            break
    changed = run(["git", "diff", "--name-only", "--"] + args.target, capture=True).stdout.split()
    if changed:
        run(["make", "format", "PATHS=" + " ".join(changed)], capture=True)


def target_changed(args):
    return run(["git", "diff", "--quiet", "--"] + args.target, check=False).returncode != 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("hints", nargs="?",
                        help="New hints, one per line with # reason. Without, only regenerate")
    parser.add_argument("--original", required=True, help="Revision with the original code")
    parser.add_argument("--target", action="append", required=True)
    parser.add_argument("-p", required=True, help="Build directory")
    parser.add_argument("--cache", required=True)
    parser.add_argument("--hints-dir", required=True, help="Directory with committed hints")
    parser.add_argument("--group", help="Hints file name in the directory")
    parser.add_argument("--title-prefix", default="Cleanup")
    parser.add_argument("--passes", type=int, default=2, help="Maximum apply passes")
    parser.add_argument("--extra-commands", action="append", default=[],
                        help="Additional compile_commands.json, see cuda/commands.py")
    parser.add_argument("--arrays", action="append", default=[],
                        help="Path whose pointer parameters used as arrays get array syntax")
    args = parser.parse_args()

    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), "build", "ref_refactor")
    if args.hints is None:
        # Regenerate the target code with the committed hints, for example after
        # improving the tool or changing the original code. Committing is left
        # to the caller.
        regenerate(args, tool)
        return
    if args.group is None:
        parser.error("--group is required with hints")
    group_file = os.path.join(args.hints_dir, args.group + ".txt")
    os.makedirs(args.hints_dir, exist_ok=True)

    with open(args.hints) as f:
        hints = [line.rstrip("\n") for line in f if line.strip() and not line.startswith("#")]

    unused = []
    for hint in hints:
        code, _, reason = hint.partition("#")
        fields = code.split()
        if len(fields) < 2:
            continue
        action, target = fields[0], fields[1]

        with open(group_file, "a") as f:
            f.write(hint + "\n")
        regenerate(args, tool)
        if not target_changed(args):
            # No effect, drop the hint again.
            with open(group_file) as f:
                lines = f.read().splitlines()
            lines.remove(hint)
            with open(group_file, "w") as f:
                f.write("".join(line + "\n" for line in lines))
            unused.append(hint)
            continue

        title = f"{args.title_prefix}: {target} is never null" if action == "nonnull" else \
                f"{args.title_prefix}: Hint {action} {target}"
        message = f"{title}\n\n{reason.strip()}\n\nHint for ref-refactor:\n  {code.strip()}\n"
        run(["git", "add", group_file] + args.target)
        run(["git", "commit", "-q", "-m", message])
        print("Committed:", title)

    if unused:
        commit_combined(args, tool, group_file, unused)


def diff_hash(args):
    return run(["git", "diff", "--"] + args.target, capture=True).stdout


def write_group(group_file, lines):
    with open(group_file, "w") as f:
        f.write("".join(line + "\n" for line in lines))


def commit_combined(args, tool, group_file, hints):
    """
    Hints without effect on their own may work together. Apply them together,
    drop the ones whose removal doesn't change the result, commit the rest.
    """
    with open(group_file) as f:
        committed = f.read().splitlines()

    write_group(group_file, committed + hints)
    regenerate(args, tool)
    if not target_changed(args):
        write_group(group_file, committed)
        for hint in hints:
            print("No effect:", hint)
        return
    result = diff_hash(args)

    needed = list(hints)
    for hint in hints:
        trial = [h for h in needed if h != hint]
        write_group(group_file, committed + trial)
        regenerate(args, tool)
        if diff_hash(args) == result:
            needed = trial
            print("No effect:", hint)

    write_group(group_file, committed + needed)
    regenerate(args, tool)
    targets = [h.partition("#")[0].split()[1] for h in needed]
    lines = []
    for hint in needed:
        code, _, reason = hint.partition("#")
        lines.append(f"- {code.strip()}\n  {reason.strip()}")
    message = (f"{args.title_prefix}: Never null hints that only work together\n\n"
               + "\n".join(lines) + "\n")
    run(["git", "add", group_file] + args.target)
    run(["git", "commit", "-q", "-m", message])
    print("Committed combined:", " ".join(targets))


if __name__ == "__main__":
    main()
