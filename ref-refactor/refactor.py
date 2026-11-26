#!/usr/bin/env python3

import argparse
import subprocess
import os
import sys

def run_command(cmd, cwd=None, check=True):
    """Runs a shell command."""
    print(f"Running: {' '.join(cmd)}")
    subprocess.run(cmd, cwd=cwd, check=check)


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

def main():
    parser = argparse.ArgumentParser(description="Apply pointer-to-reference refactoring based on a generated plan.")
    parser.add_argument("source_dirs", nargs="+", help="Directories to run refactoring on.")
    parser.add_argument("-p", help="Build path (directory containing compile_commands.json).")
    parser.add_argument("--verbose", action="store_true", help="Enable verbose logging.")

    # Manually split arguments at '--' to ensure source_dirs doesn't consume extra args
    argv = sys.argv[1:]
    extra_args = []
    if "--" in argv:
        idx = argv.index("--")
        extra_args = argv[idx+1:]
        argv = argv[:idx]

    args = parser.parse_args(argv)

    script_dir = os.path.dirname(os.path.abspath(__file__))
    tool_path = os.path.join(script_dir, "build", "ref_refactor")

    tmp_dir = os.path.join("ref-refactor", "tmp")
    plan_file = os.path.join(tmp_dir, "refactor_plan.txt")

    if not os.path.exists(tool_path):
        print(f"Error: Tool binary not found at {tool_path}")
        sys.exit(1)

    if not os.path.exists(plan_file):
        print(f"Error: Refactoring plan not found at {plan_file}. Run analyze.py first.")
        sys.exit(1)

    build_path = find_build_path(args.p)
    print(f"Using compilation database in: {build_path}")

    # 1. Run Refactor
    print("--- Running Refactor ---")
    cmd_refactor = [tool_path, "--mode=refactor", "-p", build_path]
    if args.verbose:
        cmd_refactor.append("--verbose")
    cmd_refactor += args.source_dirs + ["--"] + extra_args
    try:
        print(" ".join(cmd_refactor))
        run_command(cmd_refactor)
    except subprocess.CalledProcessError as e:
        print(f"Error: Refactoring failed: {e}")
        sys.exit(1)

    print("Done!")

if __name__ == "__main__":
    main()
