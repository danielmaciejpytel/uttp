"""Test impact analysis for Build\\UTPP: which ctest tests depend on the files changed in Source.

Exact compile dependencies (no hand-written map): build.ninja gives test executable -> objects -> source, `ninja -t deps` gives every
header an object included. ctest's JSON gives test -> executable, the CMake file that registered it and its argument files.
A test is affected when its executable compiles a changed file, when its registering .cmake changed, or when an argument path
(e.g. tests/data/*.txt) is a changed file or a folder that holds one. Changes to CMakeLists.txt / labels.cmake / a shared file nothing compiles are reported.

Usage (run from anywhere; the build directory must be configured and built):
  python affected_tests.py                     # changes = working tree + index vs HEAD
  python affected_tests.py --base main~3       # changes since a revision (committed + uncommitted)
  python affected_tests.py --files src/MotionDriver.cpp tests/      # files or directories (all their files count as changed)
  options: --src DIR (git root of the sources, default: the tree of this script)  --build DIR (default <src>\\..\\Build\\UTPP)
           --no-mut (skip mutation tests)  --list-file out.txt (ctest --tests-from-file input)  --run (build + run them with ctest -j 16)
The list file is removed at the start and written only when at least one test was selected.

Exit code (the first that applies):
  1 this script failed (usage, git, ninja, ctest, missing or foreign build, unknown path): nothing is selected, no list
  2 CMakeLists.txt / labels.cmake changed: the selected tests are not enough, run the full suite
  4 some changes are not covered by the selected tests (Lua, redscript, Python, scripts, inputs no test compiles or reads,
    files only mutation tests use under --no-mut); the selected tests, if any, are listed
  3 nothing to test: no changes, or documentation only
  0 every changed file other than documentation is covered by the selected tests
With --run (build first, then select and test) a failing build or test run returns its own non-zero exit code; a passing one still returns 2 or 4.
"""
import argparse, json, os, re, subprocess, sys, glob

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SRC = os.path.normpath(os.path.join(HERE, "..", ".."))         # Source (git root)
FULL_SUITE_FILES = {"plugin/utpp/cmakelists.txt", "plugin/utpp/tests/labels.cmake"}
EXIT_OK, EXIT_ERROR, EXIT_FULL, EXIT_NONE, EXIT_NOT_COVERED = 0, 1, 2, 3, 4
DOC_EXTENSIONS = {".md", ".bbcode"}
DOC_NAMES = {"license", "license.txt", ".gitignore", ".gitattributes"}
# languages ctest does not check, even where a test happens to read such a file
OTHER_RUNNERS = {".lua": "tools\\lua-tests\\run_lua_tests.py", ".reds": "tools\\testing\\compile_reds_scripts.py",
                 ".py": "tools\\testing\\run_tool_tests.py", ".ps1": "tools\\testing\\run_tool_tests.py", ".cmd": None}


class ToolError(Exception):
    """This script cannot give a trustworthy answer."""


class Tree:
    """Paths of one source tree and its build directory."""

    def __init__(self, src, build):
        self.src = os.path.abspath(src)
        self.utpp = os.path.join(self.src, "plugin", "UTPP")
        self.build = os.path.abspath(build or os.path.join(os.path.dirname(self.src), "Build", "UTPP"))
        root = self.src                                     # project root: the first folder above that holds the tools
        while not os.path.isfile(os.path.join(root, "Tools", "ninja", "ninja.exe")) and os.path.dirname(root) != root:
            root = os.path.dirname(root)
        ninja = os.path.join(root, "Tools", "ninja", "ninja.exe")
        self.ninja = ninja if os.path.isfile(ninja) else "ninja"
        bins = glob.glob(os.path.join(root, "Tools", "cmake", "*", "bin"))
        self.ctest = os.path.join(bins[0], "ctest.exe") if bins else "ctest"
        self.cmake = os.path.join(bins[0], "cmake.exe") if bins else "cmake"

    def norm(self, p):
        """Absolute normalized lower-case path (relative paths are relative to the build directory)."""
        return os.path.normcase(os.path.normpath(p if os.path.isabs(p) else os.path.join(self.build, p)))

    def rel(self, p):
        try:
            return os.path.relpath(p, self.src).replace("\\", "/").lower()
        except ValueError:                                  # another drive
            return p.replace("\\", "/").lower()

    def check_build(self):
        if not os.path.isfile(os.path.join(self.build, "build.ninja")):
            raise ToolError(f"{self.build} is not configured: build it first")
        cache = os.path.join(self.build, "CMakeCache.txt")
        if os.path.isfile(cache):
            with open(cache, encoding="utf-8", errors="ignore") as f:
                home = re.search(r"^CMAKE_HOME_DIRECTORY:INTERNAL=(.+?)\s*$", f.read(), re.M)
            if home and self.norm(home.group(1)) != self.norm(self.utpp):
                raise ToolError(f"{self.build} was configured from {home.group(1)}, not from {self.utpp}")


def run_tool(cmd, cwd=None):
    """stdout of a helper program; any failure to run it is a ToolError."""
    try:
        p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    except OSError as e:
        raise ToolError(f"cannot run {cmd[0]}: {e}")
    if p.returncode != 0:
        detail = (p.stderr or p.stdout or "").strip()[-1000:]
        raise ToolError(f"{' '.join(cmd)} failed with exit code {p.returncode}: {detail}")
    return p.stdout


def git_names(tree, args):
    out = run_tool(["git", "-C", tree.src, "-c", "core.quotepath=false"] + args)
    return [x for x in out.split("\0") if x]


def changed_files(tree, base, files):
    if files:
        names = []
        for f in files:
            candidates = [f] if os.path.isabs(f) else [os.path.join(tree.utpp, f), os.path.join(tree.src, f)]
            candidates = [os.path.normpath(c) for c in candidates]
            existing = next((c for c in candidates if os.path.exists(c)), None)
            if existing and os.path.isfile(existing):
                names.append(existing)
                continue
            # a directory, or a file that was deleted: git knows what is (or was) there
            for p in ([existing] if existing else candidates):
                found = git_names(tree, ["ls-files", "-z", "--full-name", "--cached", "--others", "--exclude-standard", "--", p])
                if found:
                    break
            else:
                raise ToolError(f"--files {f}: no such file, or a directory without files in {tree.src}")
            names += [os.path.join(tree.src, n) for n in found if not n.endswith("/")]
        return sorted({tree.norm(n) for n in names})
    names = set(git_names(tree, ["diff", "--name-only", "--no-renames", "-z", base, "--"]))
    others = git_names(tree, ["ls-files", "-z", "--full-name", "--others", "--exclude-standard"])
    for n in (x for x in others if x.endswith("/")):        # git lists a repository nested in the tree as a folder
        print(f"  skipped nested repository: {n}")
    names.update(x for x in others if not x.endswith("/"))
    return [tree.norm(os.path.join(tree.src, n)) for n in sorted(names)]


def build_graph(tree):
    exe_objs, obj_src = {}, {}
    rx = re.compile(r"^build (\S+?): (\S+)((?: \S+)*)")
    with open(os.path.join(tree.build, "build.ninja"), encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = rx.match(line.replace("$:", ":").replace("$ ", "\0"))
            if not m:
                continue
            out, rule, ins = m.group(1).replace("\0", " "), m.group(2), m.group(3).split(" | ")[0].split()
            ins = [i.replace("\0", " ") for i in ins]
            if rule.startswith("CXX_COMPILER") and ins:
                obj_src[tree.norm(out)] = tree.norm(ins[0])
            elif rule.startswith("CXX_EXECUTABLE_LINKER"):
                exe_objs[tree.norm(out)] = [tree.norm(i) for i in ins if i.endswith(".obj")]
    deps = {}
    txt = run_tool([tree.ninja, "-C", tree.build, "-t", "deps"])
    cur = None
    for line in txt.splitlines():
        if line and not line.startswith(" "):
            cur = tree.norm(line.rsplit(": #deps", 1)[0]); deps[cur] = []
        elif line.strip() and cur:
            deps[cur].append(tree.norm(line.strip()))
    if not deps:
        raise ToolError(f"no header dependencies recorded in {tree.build}: build it first")
    return exe_objs, obj_src, deps


def ctest_tests(tree):
    out = run_tool([tree.ctest, "-N", "--show-only=json-v1"], cwd=tree.build)
    try:
        j = json.loads(out)
        files = j.get("backtraceGraph", {}).get("files", [])
        nodes = j.get("backtraceGraph", {}).get("nodes", [])
        listed = j["tests"]
    except (ValueError, KeyError) as e:
        raise ToolError(f"unreadable ctest test list from {tree.build}: {e!r}")
    if not listed:
        raise ToolError(f"ctest lists no tests in {tree.build}")
    missing = [t.get("name", "?") for t in listed if not t.get("command")]
    if missing:                                            # ctest drops the command of a test whose executable is not there
        raise ToolError(f"{len(missing)} tests have no command (executable not built?), first: {missing[0]}: build first")
    tests = []
    for t in listed:
        cmd = t.get("command") or []
        labels = next((p["value"] for p in t.get("properties", []) if p["name"] == "LABELS"), [])
        regs = set()
        bt = t.get("backtrace")
        while bt is not None and bt < len(nodes):          # every CMake file on the add_test backtrace (include chain)
            regs.add(tree.norm(files[nodes[bt]["file"]])); bt = nodes[bt].get("parent")
        tests.append({"name": t["name"], "exe": tree.norm(cmd[0]) if cmd else None,
                      "args": [tree.norm(a) for a in cmd[1:] if re.search(r"[/\\]", a)], "labels": labels, "cmake": regs})
    return tests


class Parser(argparse.ArgumentParser):
    def error(self, message):                              # not argparse's exit code 2: that one means "full suite"
        self.print_usage(sys.stderr)
        self.exit(EXIT_ERROR, f"{self.prog}: error: {message}\n")


def analyse(tree, a):
    tree.check_build()
    changed = changed_files(tree, a.base, a.files)
    full = [c for c in changed if tree.rel(c) in FULL_SUITE_FILES]
    exe_objs, obj_src, deps = build_graph(tree)
    obj_inputs = {o: {s} | set(deps.get(o, [])) for o, s in obj_src.items()}
    tests = ctest_tests(tree)
    unbuilt = sorted({o for t in tests for o in exe_objs.get(t["exe"], []) if o in obj_src and o not in deps})
    if unbuilt:                                             # a header change could not be seen through these
        raise ToolError(f"{len(unbuilt)} test objects have no dependency record (first: {unbuilt[0]}): build first")
    chg = set(changed)
    hit, why, used, mutation_only = [], {}, set(), set()
    for t in tests:
        reasons = set()
        for o in exe_objs.get(t["exe"], []):
            r = obj_inputs.get(o, set()) & chg
            reasons |= r
        reasons |= (t["cmake"] & chg) | (set(t["args"]) & chg)
        for d in (x for x in t["args"] if os.path.isdir(x)):    # a folder handed to a test: it reads the files in it
            reasons |= {c for c in chg if c.startswith(d + os.sep)}
        if reasons:
            if a.no_mut and "mutation" in t["labels"]:
                mutation_only |= reasons
                continue
            used |= reasons
            hit.append(t["name"]); why[t["name"]] = sorted(tree.rel(r) for r in reasons)
    not_covered = []                                        # (file, reason)
    for c in changed:
        name, ext = os.path.basename(c).lower(), os.path.splitext(c)[1].lower()
        if c in full or ext in DOC_EXTENSIONS or name in DOC_NAMES:
            continue
        if ext in OTHER_RUNNERS:
            runner = OTHER_RUNNERS[ext]
            not_covered.append((c, f"ctest does not check {ext} files" + (f"; run {runner}" if runner else "")))
        elif c not in used:
            not_covered.append((c, "only mutation tests use it (skipped)" if c in mutation_only
                                else "no test compiles or reads it"))
    print(f"changed files: {len(changed)}")
    for c in full:
        print(f"  FULL SUITE: {tree.rel(c)} changed (test registration / labels) -> run Build\\build-main.cmd full")
    for c, reason in not_covered:
        print(f"  NOT COVERED: {tree.rel(c)} ({reason})")
    print(f"affected tests: {len(hit)} of {len(tests)}" + (" (mutations skipped)" if a.no_mut else ""))
    for n in hit:
        print(f"  {n}   <- {', '.join(why[n][:3])}")
    code = EXIT_FULL if full else EXIT_NOT_COVERED if not_covered else EXIT_OK if hit else EXIT_NONE
    return hit, code


def main(argv=None):
    ap = Parser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", default="HEAD"); ap.add_argument("--files", nargs="+")
    ap.add_argument("--src", default=DEFAULT_SRC); ap.add_argument("--build")
    ap.add_argument("--no-mut", action="store_true"); ap.add_argument("--list-file"); ap.add_argument("--run", action="store_true")
    a = ap.parse_args(argv)
    try:
        tree = Tree(a.src, a.build)
        lf = a.list_file or (os.path.join(tree.build, "affected-tests.txt") if a.run else None)
        if lf and os.path.exists(lf):
            os.remove(lf)                                   # a list of an earlier run must never be taken for this one
        if a.run:                                           # first: the analysis needs the executables and their records
            tree.check_build()
            sys.stdout.flush()
            rc = subprocess.run([tree.cmake, "--build", tree.build, "-j", "16"], cwd=tree.build).returncode
            if rc:
                return rc
        hit, code = analyse(tree, a)
        if lf and hit:
            with open(lf, "w", encoding="utf-8") as f:
                f.write("\n".join(hit) + "\n")
        if a.run and hit:
            sys.stdout.flush()
            rc = subprocess.run([tree.ctest, "-j", "16", "--output-on-failure", "--no-tests=error", "--tests-from-file", lf],
                                cwd=tree.build).returncode
            if rc:
                return rc
        return code
    except (ToolError, OSError) as e:
        print(f"affected_tests: ERROR: {e}", file=sys.stderr)
        return EXIT_ERROR


if __name__ == "__main__":
    sys.exit(main())
