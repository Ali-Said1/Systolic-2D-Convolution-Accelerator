#!/usr/bin/env python3
"""check.py - compares the recorded outputs (<test>.out, written by the testbench) with the
expected ones (<test>.exp, written by model/gold.py). Course Project.

    python3 scripts/check.py tests/public                 # every test in a folder
    python3 scripts/check.py tests/public/p1 tests/mine/t1   # chosen tests (no extension)

A job passes when all its output words match and its done came after its last word.
A test passes when every job passes and the testbench reported no interface error.
The exit code is 0 only when every test passes.
"""
import glob
import os
import sys


def read_exp(path):
    jobs = []
    with open(path) as f:
        lines = f.read().split("\n")
    i = 0
    while i < len(lines):
        t = lines[i].split()
        i += 1
        if not t:
            continue
        if t[0] != "job":
            raise ValueError(f"{path}: unexpected line '{lines[i - 1]}'")
        info = dict(zip(t[2::2], (int(v) for v in t[3::2])))
        n = info["words"]
        jobs.append(dict(info, words=[int(w, 16) for w in lines[i:i + n]]))
        i += n
    return jobs


def read_out(path):
    """Returns (jobs, errors); each job: cycles and the recorded words as text."""
    jobs, errors = [], []
    with open(path) as f:
        lines = f.read().split("\n")
    i = 0
    while i < len(lines):
        t = lines[i].split()
        i += 1
        if not t:
            continue
        if t[0] == "error":
            errors.append(lines[i - 1])
        elif t[0] == "job":
            cycles, n = int(t[3]), int(t[5])
            jobs.append(dict(cycles=cycles, words=lines[i:i + n]))
            i += n
    return jobs, errors


def first_mismatch(exp_words, got_words, O):
    """Index and pixel position of the first wrong word, or None."""
    for w, e in enumerate(exp_words):
        if w >= len(got_words):
            return f"word {w} and later missing ({len(got_words)} of {len(exp_words)} received)"
        g = got_words[w].strip().lower()
        if g != f"{e:08x}":
            p = 4 * w
            return (f"word {w} (output pixels {p}..{p + 3}, first at row {p // O} col {p % O}): "
                    f"got {g}, expected {e:08x}")
    if len(got_words) > len(exp_words):
        return f"{len(got_words) - len(exp_words)} extra words"
    return None


def check(test):
    name = os.path.relpath(test)
    try:
        exp = read_exp(test + ".exp")
    except (OSError, ValueError, KeyError) as e:
        print(f"{name}: cannot read the expected outputs ({e})")
        return False
    if not os.path.exists(test + ".out"):
        print(f"{name}: FAIL, no {name}.out (run the simulation first)")
        return False
    got, errors = read_out(test + ".out")
    ok = not errors
    for n, e in enumerate(exp):
        O = e["N"] - e["K"] + 1
        label = f"{name} job {n} (N={e['N']} K={e['K']} M={e['M']} s={e['s']})"
        if n >= len(got) or got[n]["cycles"] < 0:
            words = got[n]["words"] if n < len(got) else []
            print(f"{label}: FAIL, did not finish ({len(words)} of {len(e['words'])} words)")
            ok = False
            continue
        bad = first_mismatch(e["words"], got[n]["words"], O)
        if bad:
            print(f"{label}: FAIL, {bad}")
            ok = False
        else:
            print(f"{label}: PASS, {got[n]['cycles']} cycles")
    for line in errors:
        print(f"{name} interface {line}")
    print(f"{name}: {'PASS' if ok else 'FAIL'}")
    return ok


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    tests = []
    for arg in sys.argv[1:]:
        if os.path.isdir(arg):
            tests += sorted(p[:-4] for p in glob.glob(os.path.join(arg, "*.exp")))
        else:
            tests.append(arg.rsplit(".", 1)[0] if arg.endswith((".exp", ".out", ".in")) else arg)
    if not tests:
        sys.exit("check.py: no tests found")
    passed = sum(check(t) for t in tests)
    print(f"tests passed: {passed} of {len(tests)}")
    sys.exit(0 if passed == len(tests) else 1)


if __name__ == "__main__":
    main()
