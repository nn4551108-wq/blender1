#!/usr/bin/env python3
"""
Overview of pointer parameters and return values that are not references yet,
by directory and main blocking reason.

Each slot is counted once, under the first matching category: from blockers a
hint can't solve (arrays, real null checks) to those it can (non-null proof).

Run from the source root, for example:
  ref-refactor/overview.py -p ../build_linux --target intern/cycles --cache /tmp/cache \\
      --hints ref-refactor/hints/cycles
  ref-refactor/overview.py ... --dir intern/cycles/scene --examples nonnull
"""

import argparse
import collections
import json
import os
import subprocess

CATEGORIES = [
    ("array", "array or buffer", ("array subscript", "receives array", "pointer arithmetic", "pointer modified",
                                  "return value subscripted",
                                  "return value used in pointer arithmetic")),
    ("nullable", "genuinely nullable", ("null passed", "null check", "return value null-checked",
                                        "default argument")),
    ("macro", "macro or typedef", ("edit not possible", "passed to macro")),
    ("external", "inactive or external code", ("inactive preprocessor", "overrides method outside",
                                               "name referenced outside", "address taken",
                                               "extern \"C\"", "definition not analyzed",
                                               "declaration not analyzed")),
    ("template", "templates", ("template instantiation", "dependent", "template specialization",
                               "explicitly instantiated")),
    ("other", "other blocks", None),
    ("pointer", "only used as pointer", ("only used as pointer value",)),
    ("nonnull", "non-null not proven", ("not proven non-null", "no callers found")),
]


def category(reasons):
    texts = [r["reason"] for r in reasons]
    known = [c for c in CATEGORIES if c[2] is not None]
    for key, _, patterns in CATEGORIES:
        if patterns is None:
            # Any reason not matching the remaining categories.
            rest = [c for c in known if CATEGORIES.index(c) > CATEGORIES.index((key, _, patterns))]
            if any(not any(p in t for c in rest for p in c[2]) for t in texts):
                return key
            continue
        if any(p in t for t in texts for p in patterns):
            return key
    return "other"


def group_dir(loc, depth):
    path = os.path.normpath(loc.rsplit(":", 1)[0])
    parts = path.split("/")[:-1]
    # intern/cycles/kernel/<sub> is split further than other directories.
    if len(parts) > 3 and parts[2] == "kernel":
        return "/".join(parts[:4])
    return "/".join(parts[:depth])


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-p", required=True, help="Build directory")
    parser.add_argument("--target", action="append", required=True)
    parser.add_argument("--cache", required=True)
    parser.add_argument("--hints", action="append", default=[])
    parser.add_argument("--extra-commands", action="append", default=[])
    parser.add_argument("--json", help="Use this json output instead of running the tool")
    parser.add_argument("--dir", help="Only slots under this directory")
    parser.add_argument("--depth", type=int, default=3, help="Directory depth to group by")
    parser.add_argument("--examples", help="List slots of this category")
    args = parser.parse_args()

    if args.json:
        with open(args.json) as f:
            entries = json.load(f)
    else:
        tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), "build", "ref_refactor")
        cmd = [tool, "json", "--stale-cache", "-p", args.p, "--cache", args.cache]
        for target in args.target:
            cmd += ["--target", target]
        for hints in args.hints:
            cmd += ["--hints", hints]
        for extra in args.extra_commands:
            cmd += ["--extra-commands", extra]
        result = subprocess.run(cmd, check=True, text=True, stdout=subprocess.PIPE,
                                stderr=subprocess.DEVNULL)
        entries = json.loads(result.stdout)

    # Reference candidates: parameters and return values, once per slot.
    slots = {}
    for e in entries:
        if e["kind"] not in "PR" or "ref" not in e:
            continue
        loc = os.path.normpath(e["loc"])
        if args.dir and not loc.startswith(args.dir.rstrip("/") + "/"):
            continue
        slots[(e["name"], loc)] = e

    table = collections.defaultdict(collections.Counter)
    examples = []
    done = collections.Counter()
    for (name, loc), e in slots.items():
        d = group_dir(loc, args.depth)
        if e["ref"]:
            done[d] += 1
            continue
        key = category(e.get("ref_reasons", []))
        table[d][key] += 1
        if key == args.examples:
            examples.append((loc, name, e.get("ref_reasons", [])))

    keys = [c[0] for c in CATEGORIES]
    header = f"{'directory':38} {'refs':>5} {'left':>5} " + " ".join(f"{k:>8}" for k in keys)
    print(header)
    print("-" * len(header))
    total = collections.Counter()
    for d in sorted(set(table) | set(done)):
        left = sum(table[d].values())
        total.update(table[d])
        print(f"{d:38} {done[d]:5} {left:5} " + " ".join(f"{table[d][k]:8}" for k in keys))
    print("-" * len(header))
    print(f"{'total':38} {sum(done.values()):5} {sum(total.values()):5} " +
          " ".join(f"{total[k]:8}" for k in keys))
    print()
    for key, label, _ in CATEGORIES:
        print(f"  {key:9} {label}")

    if examples:
        print()
        for loc, name, reasons in sorted(examples):
            first = reasons[0]["reason"] if reasons else ""
            print(f"{loc}: {name}\n    {first}")


if __name__ == "__main__":
    main()
