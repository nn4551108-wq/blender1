import os
import sys
import subprocess
import shutil
import tempfile

def run_test():
    script_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    analyze_script = os.path.join(script_dir, "analyze.py")
    refactor_script = os.path.join(script_dir, "refactor.py")
    tool_path = os.path.join(script_dir, "build", "ref_refactor")

    with tempfile.TemporaryDirectory() as tmp_dir:
        # 1. Setup files
        lib_h = os.path.join(tmp_dir, "lib.hh")
        with open(lib_h, "w") as f:
            f.write("void safe_func(int *p);\nvoid unsafe_func(int *p);\n")

        lib_cpp = os.path.join(tmp_dir, "lib.cpp")
        with open(lib_cpp, "w") as f:
            f.write('#include "lib.hh"\nvoid safe_func(int *p) { if (p) *p = 1; }\nvoid unsafe_func(int *p) { if (p) *p = 2; }\n')

        main_cpp = os.path.join(tmp_dir, "main.cpp")
        with open(main_cpp, "w") as f:
            f.write('#include "lib.hh"\nvoid caller() { int x; safe_func(&x); int *p = nullptr; unsafe_func(p); }\n')

        # Create a dummy compile_commands.json
        cc_json = os.path.join(tmp_dir, "compile_commands.json")
        with open(cc_json, "w") as f:
            f.write(f"""[
  {{"directory": "{tmp_dir}", "command": "clang++ -I. -c lib.cpp", "file": "lib.cpp"}},
  {{ "directory": "{tmp_dir}", "command": "clang++ -I. -c main.cpp", "file": "main.cpp"}}
]""")

        # Use local ref-refactor/tmp for artifacts
        # We need to make sure we don't conflict with other tests
        # analyze.py uses ref-refactor/tmp relative to CWD.
        # So we should run from the project root.
        cwd = os.path.dirname(script_dir)

        try:
            # 2. Run Analyze (Scan + Analyze)
            print("Running Analyze...")
            subprocess.check_call([sys.executable, analyze_script, "-p", tmp_dir, "--verbose", lib_cpp, main_cpp, lib_h], cwd=cwd)

            # 3. Run Refactor
            print("Running Refactor...")
            subprocess.check_call([sys.executable, refactor_script, "-p", tmp_dir, "--verbose", lib_cpp, main_cpp, lib_h], cwd=cwd)

            # 4. Verify lib.cpp
            with open(lib_cpp, "r") as f:
                content = f.read()
                if "void safe_func(int &p)" not in content:
                    print("Test FAILED: safe_func in lib.cpp not refactored")
                    print(content)
                    sys.exit(1)
                if "void unsafe_func(int *p)" not in content:
                    print("Test FAILED: unsafe_func in lib.cpp incorrectly refactored")
                    print(content)
                    sys.exit(1)

            # 5. Verify main.cpp
            with open(main_cpp, "r") as f:
                content = f.read()
                if "safe_func(x)" not in content:
                    print("Test FAILED: safe_func call in main.cpp not refactored")
                    print(content)
                    sys.exit(1)

            # 6. Verify lib.h
            with open(lib_h, "r") as f:
                content = f.read()
                if "void safe_func(int &p);" not in content:
                    print("Test FAILED: safe_func in lib.h not refactored")
                    print(content)
                    sys.exit(1)

            print("Multi-file test PASSED")

        except Exception as e:
            print(f"Test FAILED with exception: {e}")
            sys.exit(1)

if __name__ == "__main__":
    run_test()
