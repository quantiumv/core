#!/usr/bin/env python3
"""check_patterns.py [SPEC.json ... | run.sh] -- do the mutation patterns still match the RTL?

An `old` text that matches nothing is not an error to mutate.py, mutate_pipe.py or
mutate_lockstep.py: the mutant is reported "PATTERN NOT FOUND" and counted as a survivor, or,
worse, it was annotated away. After a rewrite of the RTL, such patterns rot silently (P5c's spec had
13 of 20 stale for months). This is the dry run: it only reads, builds nothing, and lists every
pattern of every spec (default: all of mutants/) that no longer occurs in its target file.

  unit specs   ("dut"): the pattern must occur in the dut file
  e2e/lockstep specs: the pattern must occur in design/pipe/<file>; a "from" entry is checked
                      through the unit spec it takes the mutants from
  run.sh (W3r)        verification/formal/pipe/run.sh's `mutant` and `multi_mutant` sed expressions:
                      each must change its file (run.sh only finds out when it runs the proofs)

Also reports, as information, a pattern that occurs more often than its "count" replaces (the
mutant may then not be the one intended). Exit status 1 when anything is unmatched.
Run it at the end of every RTL commit. With no argument it checks every spec and run.sh.
"""
import json
import shlex
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
MUTANTS = HERE / "mutants"


def read(rel):
    with open(REPO / rel, newline="") as f:
        return f.read()


RUNSH = REPO / "verification/formal/pipe/run.sh"


def check_runsh():
    """run.sh's sed mutants: (bad, total). `mutant NAME UNIT SED [DEFS]` edits design/pipe/qv_UNIT.sv,
    `multi_mutant NAME SBY FILE SED` design/pipe/FILE.sv (a file run.sh prepares instead of SED is not checked)."""
    bad = total = 0
    for ln, line in enumerate(RUNSH.read_text().splitlines(), 1):
        words = line.split()
        if not words or words[0] not in ("mutant", "multi_mutant"):
            continue
        a = shlex.split(line)
        if a[0] == "mutant":
            name, rel, expr = a[1], f"design/pipe/qv_{a[2]}.sv", a[3]
        else:
            name, rel, expr = a[1], f"design/pipe/{a[3]}.sv", a[4]
        if expr.startswith("$") or (RUNSH.parent / expr).is_file():     # a file run.sh prepares
            continue
        total += 1
        r = subprocess.run(["sed", expr, str(REPO / rel)], capture_output=True)
        if r.returncode != 0:
            bad += 1
            print(f"run.sh:{ln} {name}: sed fails: {r.stderr.decode().strip()}")
        elif r.stdout == (REPO / rel).read_bytes():
            bad += 1
            print(f"run.sh:{ln} {name}: SED CHANGES NOTHING in {rel}")
    return bad, total


def main():
    args = sys.argv[1:]
    runsh = not args or any(Path(a).name == "run.sh" for a in args)
    specs = [Path(a) for a in args if Path(a).name != "run.sh"] or ([] if args else sorted(MUTANTS.glob("*.json")))
    bad = 0
    total = 0
    amb = []
    for sp in specs:
        spec = json.loads(sp.read_text())
        if "dut" in spec:
            src = read(spec["dut"])
            targets = [(i, m["name"], src, m) for i, m in enumerate(spec["mutants"])]
        else:
            targets = []
            for i, m in enumerate(spec["mutants"]):
                if "from" in m:
                    continue                      # checked through its own unit spec
                targets.append((i, m["name"], read("design/pipe/" + m["file"]), m))
        for i, name, src, m in targets:
            total += 1
            n = src.count(m["old"])
            if n == 0:
                bad += 1
                print(f"{sp.name} [{i}] {name}: PATTERN NOT FOUND")
            elif n > m.get("count", 1):
                amb.append(f"{sp.name} [{i}] {name}: matches {n} times, replaces {m.get('count', 1)}")
    for a in amb:
        print("note: " + a)
    print(f"check_patterns: {total - bad}/{total} patterns match" + ("" if not bad else f", {bad} do not"))
    if runsh:
        rbad, rtotal = check_runsh()
        print(f"check_patterns: {rtotal - rbad}/{rtotal} run.sh sed mutants change their file"
              + ("" if not rbad else f", {rbad} do not"))
        bad += rbad
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
