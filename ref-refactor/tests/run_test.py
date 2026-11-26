#!/usr/bin/env python3
"""
Run one ref_refactor test in an isolated temporary directory.

A test <name>.cpp is refactored and compared against <name>.expected.cpp.
Optional companion files:
  <name>.h / <name>.expected.h   header included by the test
  <name>.hints                   hints file
  <name>.args                    extra command line arguments
The refactored code must also still compile.
"""

import difflib
import json
import os
import shutil
import subprocess
import sys
import tempfile


def main():
    tool, test_dir, name = sys.argv[1:4]
    update = os.environ.get("RR_TEST_UPDATE") == "1"

    with tempfile.TemporaryDirectory() as tmp:
        tmp = os.path.realpath(tmp)
        files = [name + ".cpp"]
        if os.path.exists(os.path.join(test_dir, name + ".h")):
            files.append(name + ".h")
        for f in files:
            shutil.copy(os.path.join(test_dir, f), os.path.join(tmp, f))
        # Shared helper headers included by the test, not compared.
        with open(os.path.join(test_dir, name + ".cpp")) as fh:
            source = fh.read()
        for f in os.listdir(test_dir):
            if f.endswith(".h") and f not in files and '#include "' + f + '"' in source:
                shutil.copy(os.path.join(test_dir, f), os.path.join(tmp, f))

        compile_command = ["clang++", "-std=c++17", "-fsyntax-only", "-I", tmp]
        with open(os.path.join(tmp, "compile_commands.json"), "w") as f:
            json.dump([{
                "directory": tmp,
                "arguments": compile_command + [name + ".cpp"],
                "file": os.path.join(tmp, name + ".cpp"),
            }], f)

        cmd = [tool, "apply", "-p", tmp, "--cache", os.path.join(tmp, "cache")]
        hints = os.path.join(test_dir, name + ".hints")
        if os.path.exists(hints):
            cmd += ["--hints", hints]
        extra_args = []
        args = os.path.join(test_dir, name + ".args")
        if os.path.exists(args):
            with open(args) as f:
                extra_args = f.read().replace("{tmp}", tmp).split()
        if not any(arg.startswith("--target") for arg in extra_args):
            extra_args += ["--target", tmp]
        if not any(arg.startswith("--scan") for arg in extra_args):
            extra_args += ["--scan", tmp]
        if not any(arg.startswith("--external") for arg in extra_args):
            external = os.path.join(tmp, "external")
            os.makedirs(external)
            extra_args += ["--external", external]
        cmd += extra_args
        result = subprocess.run(cmd, capture_output=True, text=True)
        if result.returncode != 0:
            print(result.stdout + result.stderr)
            print("FAILED: tool returned", result.returncode)
            return 1

        failed = False
        for f in files:
            base, ext = os.path.splitext(f)
            expected_path = os.path.join(test_dir, base + ".expected" + ext)
            with open(os.path.join(tmp, f)) as fh:
                actual = fh.read()
            if update:
                with open(expected_path, "w") as fh:
                    fh.write(actual)
                continue
            if not os.path.exists(expected_path):
                print("FAILED: missing", expected_path)
                failed = True
                continue
            with open(expected_path) as fh:
                expected = fh.read()
            if actual != expected:
                failed = True
                sys.stdout.writelines(difflib.unified_diff(
                    expected.splitlines(True), actual.splitlines(True),
                    "expected/" + f, "actual/" + f))

        # Refactored code must compile.
        result = subprocess.run(compile_command + [os.path.join(tmp, name + ".cpp")],
                                capture_output=True, text=True, cwd=tmp)
        if result.returncode != 0:
            print(result.stderr)
            print("FAILED: refactored code does not compile")
            failed = True

        if failed:
            print("FAILED:", name)
            return 1
        print("PASSED:", name)
        return 0


if __name__ == "__main__":
    sys.exit(main())
