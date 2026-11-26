#!/usr/bin/env python3

import argparse
import subprocess
import os
import sys
import re

def run_command(cmd, cwd=None, check=True, capture_output=False):
    """Runs a shell command."""
    print(f"Running: {' '.join(cmd)}")
    return subprocess.run(cmd, cwd=cwd, check=check, capture_output=capture_output, text=True)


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

def remove_comments(text):
    # Remove // comments
    text = re.sub(r'//.*', '', text)
    # Remove /* */ comments
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.DOTALL)
    return text

def find_matching_paren(text, start):
    count = 0
    for i in range(start, len(text)):
        if text[i] == '(': count += 1
        elif text[i] == ')':
            count -= 1
            if count == 0: return i
    return -1

def normalize(text):
    text = remove_comments(text)
    # Replace newlines with space
    text = text.replace('\n', ' ')
    # Collapse spaces
    text = re.sub(r'\s+', ' ', text)
    return text.strip()

def get_ref_indices(args_str):
    # Split by comma but respect nested parentheses
    parts = []
    current = ""
    depth = 0
    for char in args_str:
        if char == '(': depth += 1
        elif char == ')': depth -= 1
        if char == ',' and depth == 0:
            parts.append(current.strip())
            current = ""
        else: current += char
    parts.append(current.strip())
    return parts

def parse_diff(filename):
    with open(filename, 'r') as f:
        lines = f.readlines()

    interfaces = {}

    def process_signature(owner, args_str):
        parts = get_ref_indices(args_str)
        for k, p in enumerate(parts):
            # Check for function pointer parameter: Ret (*Name)(Args)
            m_fp = re.search(r'\(\s*\*?(\w+)\)\s*\((.*)\)', p)
            if m_fp:
                param_name = m_fp.group(1)
                inner_args = m_fp.group(2)

                # Check if the function pointer itself became a reference
                if '&' in p.split('(')[0]:
                    if owner not in interfaces: interfaces[owner] = []
                    interfaces[owner].append(str(k))

                # Recurse for the inner parameters of the callback
                inner_key = f"{owner}::{param_name}"
                inner_parts = get_ref_indices(inner_args)
                inner_indices = [str(i) for i, ip in enumerate(inner_parts) if '&' in ip]
                if inner_indices:
                    interfaces[inner_key] = inner_indices
            else:
                if '&' in p:
                    if owner not in interfaces: interfaces[owner] = []
                    interfaces[owner].append(str(k))

    # Regex patterns
    # Pattern 2: Regular Function: Ret Name(Args
    # Matches return type (words, *, &, :, <, >), then Name, then (
    pat_reg = re.compile(r'(?:[\w:*&<>]+\s+)+[*&]*([\w:]+)\s*\(')

    # Pattern 1: Function Pointer: Ret (*Name)(Args
    pat_fp = re.compile(r'(?:[\w:*&<>]+\s+)?[\w:*&<>]+\s*\((?:\*)?(\w+)\)\s*\(')

    # Pattern 3: Typedef/Using: using Name = Ret(*)(Args)
    pat_ut = re.compile(r'(?:using|typedef)\s+(\w+)\s*=\s*.*?\((?:\*)?\)\s*\(')

    ignored_names = {'if', 'while', 'for', 'switch', 'operator', 'return',
                   'void', 'int', 'bool', 'char', 'float', 'double', 'long', 'short'}

    i = 0
    while i < len(lines):
        line = lines[i]

        is_hunk_header = line.startswith('@@')
        is_content = False
        if not is_hunk_header:
            # Also accept lines that look like diff content (for tests without @@ headers)
            if line.startswith(('-', '+', ' ')) and not line.startswith(('---', '+++', 'diff', 'index')):
                is_content = True

        if not is_hunk_header and not is_content:
            i += 1
            continue

        # Found hunk
        hunk_struct_header = None
        if is_hunk_header:
            m_struct = re.search(r'@@.*@@\s*(?:struct|class)\s+(\w+)', line)
            hunk_struct_header = m_struct.group(1) if m_struct else None
            i += 1

        before_lines = []
        after_lines = []

        while i < len(lines):
            line = lines[i]
            if line.startswith('@@'): break # Start of next hunk

            # Skip diff metadata if any (unlikely inside hunk but possible)
            if line.startswith('diff --git') or line.startswith('index '):
                break

            if line.startswith('-'): before_lines.append(line[1:])
            elif line.startswith('+'): after_lines.append(line[1:])
            elif line.startswith(' '):
                before_lines.append(line[1:])
                after_lines.append(line[1:])
            # else: possibly empty line or other junk, ignore

            i += 1

        before_str = normalize(" ".join(before_lines))
        after_str = normalize(" ".join(after_lines))

        def get_owner_at_pos(text, pos, initial_owner):
            # text is the whole hunk string.
            # pos is the start of the match.
            # initial_owner is from hunk header.
            
            # Scan text up to pos for braces
            balance = 0
            current_owner = initial_owner
            
            # We need to tokenize properly to handle nested braces...
            # This is getting complicated for a regex script.
            # Simplified approach:
            # 1. Remove comments (done).
            # 2. Look for 'struct X {' and '};'
            
            sub = text[:pos]
            
            # Find last 'struct X {'
            m_last_struct = None
            for m in re.finditer(r'\b(struct|class)\s+(\w+)\s*\{', sub):
                m_last_struct = m
            
            if m_last_struct:
                # Check if this struct is closed before pos
                start = m_last_struct.end() - 1
                # We need to check if there is a matching } between start and pos
                # But matching } requires parsing forward from start.
                # We can check the substring from start to pos.
                # If braces are balanced (count { == count }), then we are still inside?
                # No, if count { == count }, we are outside (if we started at {).
                
                # Check balance in sub[start:pos]
                # We start with balance = 1 (the { at start)
                bal = 1
                for c in sub[start+1:]:
                    if c == '{': bal += 1
                    elif c == '}': bal -= 1
                    if bal == 0: break
                
                if bal > 0:
                    return m_last_struct.group(2)
                else:
                    # Struct closed.
                    # Fallback to initial_owner?
                    # If we had `struct A { }; struct B {`, we would match B.
                    # If we had `struct A { };`, we are global.
                    # But what if `initial_owner` was set?
                    # `initial_owner` comes from `@@ ... func ... @@`. It usually implies context.
                    # But if we see explicit struct definition, that usually wins.
                    # If we see explicit struct CLOSING, we should probably clear initial_owner if it matches?
                    
                    # For KeyNavLock case: `struct KeyNavLock { ... };`
                    # The hunk header might say `KeyNavLock`.
                    # But the text closes it.
                    if initial_owner == m_last_struct.group(2):
                        return None
                    return None 
            
            # No struct started in this hunk.
            # Check if we closed the initial_owner
            if initial_owner:
                # Check if we see `};` that might close it.
                # This is risky without knowing indent.
                # But generally if we see `};` at top level (balance 0 relative to hunk start), it closes the context.
                bal = 0
                for c in sub:
                    if c == '{': bal += 1
                    elif c == '}': bal -= 1
                
                if bal < 0:
                     # We closed more than we opened. likely closed the context.
                     return None
            
            return initial_owner

        def find_candidates(text):
            candidates = []
            # Find all matches for each pattern
            for pat in [pat_reg, pat_fp, pat_ut]:
                for m in pat.finditer(text):
                    name = m.group(1)
                    if name in ignored_names: continue

                    start_args = m.end() - 1 # m.end() points after '(', so -1 is '('
                    # Check if it is really '('
                    if text[start_args] != '(': continue

                    end_args = find_matching_paren(text, start_args)
                    if end_args != -1:
                        # For pat_fp, check if followed by semicolon
                        if pat == pat_fp:
                            # Skip whitespace after )
                            check_pos = end_args + 1
                            while check_pos < len(text) and text[check_pos].isspace():
                                check_pos += 1
                            
                            is_decl = False
                            if check_pos < len(text):
                                if text[check_pos] == ';':
                                    is_decl = True
                                elif text[check_pos] == '=':
                                    # Check for = nullptr; or similar
                                    # Scan for ;
                                    next_semi = text.find(';', check_pos)
                                    if next_semi != -1:
                                        is_decl = True
                            
                            # Also allow if inside a struct (it's a member) but maybe missing ; if it's a macro? 
                            # But generally members have ;.
                            # What about parameters? They end with , or )
                            if not is_decl:
                                continue

                        args = text[start_args+1:end_args]
                        candidates.append((name, args, m.start()))
            return candidates

        before_cands = find_candidates(before_str)
        after_cands = find_candidates(after_str)

        # Match candidates by name
        # Note: simplistic matching, assumes unique names per hunk or same order

        for name, args_before, pos_before in before_cands:
            # Find matching in after_cands
            matching_after = [c for c in after_cands if c[0] == name]
            if matching_after:
                # Use the first match?
                _, args_after, pos_after = matching_after[0]

                # If args changed or we want to check for references
                if args_before != args_after:
                    # Determine owner based on position in BEFORE string (usually structure is similar)
                    # OR we should look at AFTER position?
                    # Let's use AFTER because that's where the new signature is.
                    owner = get_owner_at_pos(after_str, pos_after, hunk_struct_header)
                    
                    if not owner:
                        owner = name
                    elif '::' not in name:
                        owner = f"{owner}::{name}"

                    process_signature(owner, args_after)

    return interfaces

def main():
    parser = argparse.ArgumentParser(description="Analyze C++ code for pointer-to-reference refactoring.")
    parser.add_argument("source_dirs", nargs="+", help="Directories to run analysis on.")
    parser.add_argument("--revision", help="Git revision (hash, branch, etc.) containing interface changes. If omitted, performs automatic full-codebase analysis.")
    parser.add_argument("--diff", help="Path to a diff file containing interface changes. Alternative to --revision.")
    parser.add_argument("--types", help="Only auto-detect pointers of these types (comma-separated).")
    parser.add_argument("-p", help="Build path (directory containing compile_commands.json).")
    parser.add_argument("--verbose", action="store_true", help="Enable verbose logging.")
    parser.add_argument("--const-only", action="store_true", help="Only perform const correctness analysis.")
    parser.add_argument("--ref-only", action="store_true", help="Only perform pointer-to-reference refactoring analysis.")

    # Manually split arguments at '--' to ensure source_dirs doesn't consume extra args
    argv = sys.argv[1:]
    extra_args = []
    if "--" in argv:
        idx = argv.index("--")
        extra_args = argv[idx+1:]
        argv = argv[:idx]

    args = parser.parse_args(argv)

    if args.const_only and args.ref_only:
        print("Error: Cannot specify both --const-only and --ref-only.")
        sys.exit(1)

    script_dir = os.path.dirname(os.path.abspath(__file__))
    tool_path = os.path.join(script_dir, "build", "ref_refactor")

    target_types = []
    if args.types:
        target_types = [t.strip() for t in args.types.split(",")]

    tool_args = []
    if args.const_only:
        tool_args.append("--enable-ptr-to-ref=false")
    if args.ref_only:
        tool_args.append("--enable-const=false")

    tmp_dir = os.path.join("ref-refactor", "tmp")
    os.makedirs(tmp_dir, exist_ok=True)

    if not os.path.exists(tool_path):
        print(f"Error: Tool binary not found at {tool_path}")
        sys.exit(1)

    # Cleanup previous run artifacts
    for f in ["refactor_plan.txt", "refactor_pointers.txt", "refactor_calls.txt",
              "refactor_const.txt", "refactor_const_unsafe.txt", "refactor_const_unsafe_names.txt"]:
        p = os.path.join(tmp_dir, f)
        if os.path.exists(p):
            os.remove(p)

    build_path = find_build_path(args.p)
    print(f"Using compilation database in: {build_path}")

    if args.revision or args.diff:
        # Interface Mode
        print(f"--- Interface Analysis Mode ---")
        diff_file = os.path.join(tmp_dir, "interface_change.diff")

        if args.diff:
            print(f"Using provided diff file: {args.diff}")
            try:
                with open(args.diff, "r") as src, open(diff_file, "w") as dst:
                    dst.write(src.read())
            except IOError as e:
                print(f"Error: Failed to read diff file {args.diff}: {e}")
                sys.exit(1)
        else:
            print(f"Extracting diff from {args.revision}...")
            try:
                with open(diff_file, "w") as f:
                    result = run_command(["git", "show", args.revision], capture_output=True)
                    f.write(result.stdout)
            except subprocess.CalledProcessError:
                print(f"Error: Failed to get diff for {args.revision}")
                sys.exit(1)

        print("Generating refactor_interfaces.txt...")
        results = parse_diff(diff_file)

        config_file = os.path.join(tmp_dir, "refactor_interfaces.txt")
        with open(config_file, "w") as f:
            for k, v in results.items():
                f.write(f"{k} {' '.join(v)}\n")

        if not os.path.exists(config_file) or os.stat(config_file).st_size == 0:
            print("Warning: refactor_interfaces.txt is empty. No candidates found in diff.")

        print("Running Analysis (Interface Only)...")
        cmd_analyze = [tool_path, "--mode=analyze", "--interface-only", "-p", build_path] + tool_args
        for t in target_types:
            cmd_analyze.append(f"--target-type={t}")
        if args.verbose:
            cmd_analyze.append("--verbose")
        cmd_analyze += args.source_dirs + ["--"] + extra_args
        run_command(cmd_analyze, check=False)

    else:
        # Auto Analyze Mode
        print("--- Automatic Full-Codebase Analysis Mode ---")

        print("Step 1: Scanning for address-taken functions...")
        cmd_scan = [tool_path, "--mode=scan", "-p", build_path] + tool_args
        if args.verbose:
            cmd_scan.append("--verbose")
        cmd_scan += args.source_dirs + ["--"] + extra_args
        result = run_command(cmd_scan, check=False)
        if result.returncode != 0:
            print(f"Warning: Scanning finished with return code {result.returncode}. Some address-taken functions might have been missed.")

        print("Step 2: Analyzing for safe refactoring candidates...")
        cmd_analyze = [tool_path, "--mode=analyze", "-p", build_path] + tool_args
        for t in target_types:
            cmd_analyze.append(f"--target-type={t}")
        if args.verbose:
            cmd_analyze.append("--verbose")
        cmd_analyze += args.source_dirs + ["--"] + extra_args
        result = run_command(cmd_analyze, check=False)
        if result.returncode != 0:
            print(f"Warning: Analysis finished with return code {result.returncode}. Partial results may be available.")

    plan_file = os.path.join(tmp_dir, "refactor_plan.txt")
    if not os.path.exists(plan_file):
        with open(plan_file, "w") as f:
            pass

    print(f"Done! Refactoring plan generated at {plan_file}")

if __name__ == "__main__":
    main()
