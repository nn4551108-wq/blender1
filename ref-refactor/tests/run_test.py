import sys
import shutil
import subprocess
import os
import difflib

if len(sys.argv) < 5:
    print("Usage: run_test.py <tool_path> <test_file> <expected_file> <include_dir> [config_file]")
    sys.exit(1)

tool_path = sys.argv[1]
test_file = sys.argv[2]
expected_file = sys.argv[3]
include_dir = sys.argv[4]
config_file = sys.argv[5] if len(sys.argv) > 5 else None

# Extra arguments for analyze.py from environment
extra_analyze_args = os.environ.get("ANALYZE_ARGS", "").split()

# Work in the binary directory to avoid polluting source
temp_file = os.path.basename(test_file) + ".temp.cpp"
shutil.copy(test_file, temp_file)

# Artifacts are now in ref-refactor/tmp/ relative to CWD
tmp_dir = os.path.join("ref-refactor", "tmp")
os.makedirs(tmp_dir, exist_ok=True)

def cleanup_artifacts():
    for f in ["refactor_plan.txt", "refactor_pointers.txt", "refactor_interfaces.txt", "refactor_const.txt"]:
        p = os.path.join(tmp_dir, f)
        if os.path.exists(p):
            os.remove(p)

cleanup_artifacts()

analyze_args = []
if config_file:
    if config_file.endswith(".diff"):
        analyze_args = ["--diff", config_file]
    else:
        shutil.copy(config_file, os.path.join(tmp_dir, "refactor_interfaces.txt"))

try:
    # Locate scripts
    script_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    analyze_script = os.path.join(script_dir, "analyze.py")
    refactor_script = os.path.join(script_dir, "refactor.py")

    # Run Analyze (Scan + Analyze)
    # Redirect output to silence it unless error
    subprocess.check_call([sys.executable, analyze_script, temp_file] + analyze_args + extra_analyze_args + ["--", "-isystem", include_dir], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # Run Refactor
    subprocess.check_call([sys.executable, refactor_script, temp_file, "--", "-isystem", include_dir], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # Compare
    with open(temp_file, 'r') as f1:
        actual = f1.readlines()
    with open(expected_file, 'r') as f2:
        expected = f2.readlines()

    diff = difflib.unified_diff(expected, actual, fromfile="expected", tofile="actual")
    diff_list = list(diff)

    if diff_list:
        print(f"Test failed: {test_file}")
        for line in diff_list:
            sys.stdout.write(line)
        sys.exit(1)

    print(f"Test passed: {test_file}")

finally:
    if os.path.exists(temp_file):
        os.remove(temp_file)
