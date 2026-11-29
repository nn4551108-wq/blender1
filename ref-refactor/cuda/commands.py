#!/usr/bin/env python3
"""
Write a compile_commands.json that parses the Cycles CUDA kernel with clang,
for ref_refactor --extra-commands. GPU code then counts as analyzed instead of
inactive, so functions called from it can be converted too.

Run from the source root, for example:
  ref-refactor/cuda/commands.py --cuda-path /usr/local/cuda -o ../rr_work/cuda_commands.json
"""

import argparse
import glob
import json
import os


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cuda-path", default="/usr/local/cuda")
    parser.add_argument("--arch", default="sm_75")
    parser.add_argument("--lib", help="Precompiled libraries, default lib/<platform>")
    parser.add_argument("-o", required=True, help="Output file")
    args = parser.parse_args()

    root = os.getcwd()
    lib = args.lib or (glob.glob(os.path.join(root, "lib", "linux_*")) + [""])[0]
    prefix = os.path.join(os.path.dirname(os.path.abspath(__file__)), "prefix.h")
    source = os.path.join(root, "intern", "cycles", "kernel", "device", "cuda", "kernel.cu")

    # Same defines as the nvcc build in intern/cycles/kernel/device/cuda/CMakeLists.txt.
    arguments = [
        "clang++", "-x", "cuda", "--cuda-device-only",
        "--cuda-path=" + args.cuda_path, "--cuda-gpu-arch=" + args.arch,
        "-std=c++17", "-fsyntax-only",
        "-include", prefix,
        "-I", os.path.join(root, "intern", "cycles"),
        "-D", "CCL_NAMESPACE_BEGIN=", "-D", "CCL_NAMESPACE_END=", "-D", "NVCC",
        "-D", "WITH_NANOVDB", "-I", os.path.join(lib, "openvdb", "include"),
        source,
    ]
    with open(args.o, "w") as f:
        json.dump([{"directory": root, "arguments": arguments, "file": source}], f, indent=2)


if __name__ == "__main__":
    main()
