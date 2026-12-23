#!/usr/bin/env python3
"""Compares the pathfinding of this version with an earlier one: the time per frame, and whether every answer and
every position is exactly the same.

    python test/compare_versions.py <earlier commit> [objects] [frames]

Builds benchmark.cpp with both versions of src (cl on Windows, from a developer prompt; g++ elsewhere) in a temporary
folder, and runs them in turn. Ends with an error if a result differs.
"""
import io, os, statistics, subprocess, sys, tarfile, tempfile

RUNS = 5
PARTS = ["start of frame", "has a clear path", "has reached", "direction"]
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def build(src, folder, name):
    """Compiles benchmark.cpp with the headers in src; gives the program's path."""
    exe = os.path.join(folder, name + ".exe")
    code = os.path.join(root, "test", "benchmark.cpp")
    if os.name == "nt":
        command = ["cl", "/nologo", "/std:c++17", "/O2", "/EHsc", "/I" + src, code, "/Fe" + exe, "/Fo" + os.path.join(folder, name + ".obj")]
    else:
        command = ["g++", "-std=c++17", "-O2", "-I" + src, code, "-o", exe]
    subprocess.run(command, check=True)
    return exe


def run(exe, arguments):
    """Runs the benchmark once: {scenario: (fingerprint, [milliseconds per frame for each of PARTS])}"""
    lines = subprocess.run([exe] + arguments, check=True, capture_output=True, text=True).stdout.splitlines()
    return {name: (result, [float(ms) for ms in times]) for name, result, *times in (line.split("\t") for line in lines)}


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    commit, arguments = sys.argv[1], sys.argv[2:]
    with tempfile.TemporaryDirectory() as folder:
        archive = subprocess.run(["git", "-C", root, "archive", commit, "src"], check=True, capture_output=True).stdout
        tarfile.open(fileobj=io.BytesIO(archive)).extractall(folder)
        old = build(os.path.join(folder, "src"), folder, "old")
        new = build(os.path.join(root, "src"), folder, "new")
        runs = [(run(old, arguments), run(new, arguments)) for _ in range(RUNS)]

    print("%-46s %9s %9s   %s" % ("milliseconds per frame", commit[:9], "now", "results"))
    different = 0
    for name in runs[0][0]:
        same = len({r[k][name][0] for r in runs for k in (0, 1)}) == 1
        different += not same
        total = [statistics.median(sum(r[k][name][1]) for r in runs) for k in (0, 1)]
        print("%-46s %9.2f %9.2f   %s" % (name, *total, "the same" if same else "DIFFERENT"))
        for i, part in enumerate(PARTS):
            print("    %-42s %9.2f %9.2f" % (part, *(statistics.median(r[k][name][1][i] for r in runs) for k in (0, 1))))
    if different:
        sys.exit("%d results differ" % different)


if __name__ == "__main__":
    main()
