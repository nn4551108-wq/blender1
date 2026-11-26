#!/usr/bin/env python3
"""
Run the full ref-refactor pipeline: reset source, analyze, refactor, and format.

Usage examples:
  # Const-only analysis on intern/cycles (analyzing only intern/cycles):
  ./ref-refactor/run.py --const-only intern/cycles

  # Const-only analysis on intern/cycles, scanning full source for call safety:
  ./ref-refactor/run.py --const-only --scan-dirs source intern/cycles

  # Full analysis (ptr-to-ref + const) on intern/cycles:
  ./ref-refactor/run.py intern/cycles

  # Interface-driven refactoring from a diff:
  ./ref-refactor/run.py --diff ref-refactor/diffs/ctx_api.diff source
"""

import argparse
import glob
import os
import subprocess
import sys


def find_build_path(explicit_path=None):
    """Find the build directory containing compile_commands.json."""
    if explicit_path:
        return os.path.abspath(explicit_path)

    for d in ["build", "build_linux", "build_clang", "build_windows", "build_macos", "."]:
        json_path = os.path.join(d, "compile_commands.json")
        if os.path.exists(json_path):
            if os.path.islink(json_path):
                return os.path.dirname(os.path.realpath(json_path))
            return os.path.abspath(d)

    print("Warning: compile_commands.json not found in any common build directories.")
    return os.getcwd()


def clean_tmp(tmp_dir):
    """Remove all artifacts from a previous run."""
    if os.path.isdir(tmp_dir):
        for f in glob.glob(os.path.join(tmp_dir, "*")):
            os.remove(f)
    os.makedirs(tmp_dir, exist_ok=True)


def git_reset(dirs):
    """Reset the given directories to HEAD."""
    if not dirs:
        return
    cmd = ["git", "checkout", "HEAD", "--"] + dirs
    print(f"Resetting: {' '.join(dirs)}")
    subprocess.run(cmd, check=True)


def run_analyze(analyze_script, source_dirs, scan_dirs=None, **kwargs):
    """Run the analysis step."""
    cmd = [sys.executable, analyze_script]

    if kwargs.get("const_only"):
        cmd.append("--const-only")
    elif kwargs.get("ref_only"):
        cmd.append("--ref-only")

    if kwargs.get("diff"):
        cmd.extend(["--diff", kwargs["diff"]])
    elif kwargs.get("revision"):
        cmd.extend(["--revision", kwargs["revision"]])

    if kwargs.get("types"):
        cmd.extend(["--types", kwargs["types"]])

    if kwargs.get("verbose"):
        cmd.append("--verbose")

    if kwargs.get("build_path"):
        cmd.extend(["-p", kwargs["build_path"]])

    # Analysis runs on scan_dirs (if specified) + source_dirs to see all call sites.
    # If scan_dirs is not specified, only source_dirs are analyzed.
    all_dirs = list(scan_dirs or []) + list(source_dirs)
    # Deduplicate while preserving order
    seen = set()
    unique_dirs = []
    for d in all_dirs:
        if d not in seen:
            seen.add(d)
            unique_dirs.append(d)
    cmd.extend(unique_dirs)

    print(f"\n--- Analyze ---")
    subprocess.run(cmd, check=True)


def run_refactor(refactor_script, source_dirs, **kwargs):
    """Run the refactoring step."""
    cmd = [sys.executable, refactor_script]

    if kwargs.get("verbose"):
        cmd.append("--verbose")

    if kwargs.get("build_path"):
        cmd.extend(["-p", kwargs["build_path"]])

    cmd.extend(source_dirs)

    print(f"\n--- Refactor ---")
    subprocess.run(cmd, check=True)


def run_format():
    """Run make format to fix code style."""
    print(f"\n--- Format ---")
    try:
        subprocess.run(["make", "format"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    except (subprocess.CalledProcessError, FileNotFoundError):
        print("Warning: make format failed or not available, skipping.")


def main():
    parser = argparse.ArgumentParser(
        description="Run the full ref-refactor pipeline on the specified directories.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument(
        "source_dirs", nargs="+",
        help="Directories to refactor. Changes are only applied to these directories.",
    )
    parser.add_argument(
        "--scan-dirs", nargs="*", default=None,
        help="Additional directories to scan for call-site safety analysis. "
             "Useful when refactoring a subdirectory that is called from elsewhere.",
    )
    parser.add_argument(
        "--const-only", action="store_true",
        help="Only perform const correctness analysis (no ptr-to-ref conversion).",
    )
    parser.add_argument(
        "--ref-only", action="store_true",
        help="Only perform pointer-to-reference conversion (no const analysis).",
    )
    parser.add_argument(
        "--diff",
        help="Path to a diff file containing interface changes (interface-driven mode).",
    )
    parser.add_argument(
        "--revision",
        help="Git revision containing interface changes (interface-driven mode).",
    )
    parser.add_argument(
        "--types",
        help="Only analyze pointers of these types (comma-separated, e.g. 'bContext,Main').",
    )
    parser.add_argument(
        "-p", dest="build_path",
        help="Build path containing compile_commands.json.",
    )
    parser.add_argument(
        "--no-reset", action="store_true",
        help="Skip git reset of source directories before running.",
    )
    parser.add_argument(
        "--no-format", action="store_true",
        help="Skip running make format after refactoring.",
    )
    parser.add_argument(
        "--verbose", action="store_true",
        help="Enable verbose logging from the tool.",
    )

    args = parser.parse_args()

    if args.const_only and args.ref_only:
        parser.error("Cannot specify both --const-only and --ref-only.")

    script_dir = os.path.dirname(os.path.abspath(__file__))
    analyze_script = os.path.join(script_dir, "analyze.py")
    refactor_script = os.path.join(script_dir, "refactor.py")
    tmp_dir = os.path.join(script_dir, "tmp")
    build_path = find_build_path(args.build_path)

    print(f"Source dirs: {' '.join(args.source_dirs)}")
    if args.scan_dirs:
        print(f"Scan dirs:   {' '.join(args.scan_dirs)}")
    print(f"Build path:  {build_path}")
    print(f"Mode:        {'const-only' if args.const_only else 'ref-only' if args.ref_only else 'full (ptr-to-ref + const)'}")

    # 1. Reset source directories
    if not args.no_reset:
        git_reset(args.source_dirs)

    # 2. Clean previous artifacts
    clean_tmp(tmp_dir)

    # 3. Analyze
    run_analyze(
        analyze_script,
        source_dirs=args.source_dirs,
        scan_dirs=args.scan_dirs,
        const_only=args.const_only,
        ref_only=args.ref_only,
        diff=args.diff,
        revision=args.revision,
        types=args.types,
        build_path=build_path,
        verbose=args.verbose,
    )

    # 4. Refactor (only the source_dirs, not scan_dirs)
    run_refactor(
        refactor_script,
        source_dirs=args.source_dirs,
        build_path=build_path,
        verbose=args.verbose,
    )

    # 5. Format
    if not args.no_format:
        run_format()

    print("\nDone!")


if __name__ == "__main__":
    main()
