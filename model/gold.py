#!/usr/bin/env python3
"""gold.py - gold model of the convolution accelerator (Course Project).

Gives the exact output of any job, and writes tests in the testbench format.

Command line: write a new test (two files: <path>.in for the testbench, <path>.exp for
scripts/check.py):

    python3 model/gold.py make tests/mine/t1 --job N=20,K=5,M=77,s=9 --job N=16,K=2,M=1,s=0
    python3 model/gold.py make tests/mine/t2 --job N=24,K=7,M=200,s=14,data=ramp \\
                                             --stall-in 30,4 --stall-out 50,8 --seed 5

    --job          one job; repeat for jobs back to back (they run in the given order)
                   fields: N, K, M, s (required); data = random | small | ones | max | ramp
                   (default random; small = 0..7); seed = the job's data seed (default: its position)
    --stall-in     P,L: before each input word, with probability P %, in_valid is 0
                   for 1 to L cycles (default 0,1: no gaps)
    --stall-out    P,L: on each cycle, with probability P %, out_ready goes to 0
                   for 1 to L cycles (default 0,1: always 1)
    --start-delay  D: start of each job is raised 0 to D cycles late (default 0)
    --seed         S: seed of the testbench's random stalls (default 1)

From Python (python3 -c, or import gold from a script in the same folder):

    import gold
    out = gold.job_output(N, K, M, s, kernel, image)   # kernel, image, out: row-major lists
    gold.write_test("tests/mine/t3", [dict(N=.., K=.., M=.., s=.., kernel=[..], image=[..])])
"""
import argparse
import math
import os
import random
import sys
from fractions import Fraction

# Legal ranges (Specification in the project handout)
N_RANGE = (16, 64)
K_RANGE = (2, 16)
M_RANGE = (1, 255)
S_RANGE = (0, 31)


def conv_sums(N, K, kernel, image):
    """acc of every output pixel: the full K x K sum, row-major, (N-K+1)^2 values.
    The kernel is not flipped: out(r, c) uses image(r+i, c+j) x kernel(i, j)."""
    O = N - K + 1
    sums = []
    for r in range(O):
        for c in range(O):
            acc = 0
            for i in range(K):
                for j in range(K):
                    acc += image[(r + i) * N + (c + j)] * kernel[i * K + j]
            sums.append(acc)
    return sums


def round_half_up(x):
    """Nearest integer to the exact fraction x; an exact half (n + 1/2) goes up."""
    n = math.floor(x)
    if x - n >= Fraction(1, 2):
        n += 1
    return n


def rescale(acc, M, s):
    """out = min(round(acc x M / 2^s), 255), computed exactly."""
    return min(round_half_up(Fraction(acc * M, 2 ** s)), 255)


def job_output(N, K, M, s, kernel, image):
    """The (N-K+1)^2 output pixels of one job, row-major."""
    check_job(N, K, M, s, kernel, image)
    return [rescale(acc, M, s) for acc in conv_sums(N, K, kernel, image)]


def pack(pixels):
    """4 pixels per 32-bit word, pixel p in bits 8(p mod 4)+7 .. 8(p mod 4);
    the unused bytes of the last word are 0."""
    words = []
    for w in range(0, len(pixels), 4):
        word = 0
        for b, p in enumerate(pixels[w:w + 4]):
            word |= (p & 0xFF) << (8 * b)
        words.append(word)
    return words


def unpack(words, count):
    """The first count pixels of a list of words."""
    return [(words[p // 4] >> (8 * (p % 4))) & 0xFF for p in range(count)]


def check_job(N, K, M, s, kernel, image):
    def need(ok, msg):
        if not ok:
            raise ValueError(msg)
    need(N_RANGE[0] <= N <= N_RANGE[1], f"N = {N} is outside {N_RANGE[0]}..{N_RANGE[1]}")
    need(K_RANGE[0] <= K <= K_RANGE[1], f"K = {K} is outside {K_RANGE[0]}..{K_RANGE[1]}")
    need(K <= N, f"K = {K} is larger than N = {N}")
    need(M_RANGE[0] <= M <= M_RANGE[1], f"M = {M} is outside {M_RANGE[0]}..{M_RANGE[1]}")
    need(S_RANGE[0] <= s <= S_RANGE[1], f"s = {s} is outside {S_RANGE[0]}..{S_RANGE[1]}")
    need(len(kernel) == K * K, f"the kernel has {len(kernel)} weights, not {K * K}")
    need(len(image) == N * N, f"the image has {len(image)} pixels, not {N * N}")
    need(all(0 <= v <= 255 for v in kernel + image), "pixels and weights are 0..255")


def make_data(kind, count, rng):
    if kind == "random":
        return [rng.randrange(256) for _ in range(count)]
    if kind == "small":
        return [rng.randrange(8) for _ in range(count)]
    if kind == "ones":
        return [1] * count
    if kind == "max":
        return [255] * count
    if kind == "ramp":
        return [v % 256 for v in range(count)]
    raise ValueError(f"unknown data kind '{kind}' (random, small, ones, max, ramp)")


def write_test(path, jobs, stall_in=(0, 1), stall_out=(0, 1), start_delay=0, seed=1):
    """Writes <path>.in and <path>.exp. jobs: list of dicts with N, K, M, s, kernel, image."""
    if not 1 <= len(jobs) <= 64:
        raise ValueError("a test has 1 to 64 jobs")
    for p, l in (stall_in, stall_out):
        if not (0 <= p <= 100 and l >= 1):
            raise ValueError("a stall is P,L with P in 0..100 and L >= 1")
    if start_delay < 0:
        raise ValueError("the start delay is 0 or more")
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    with open(path + ".in", "w", newline="\n") as fin, \
            open(path + ".exp", "w", newline="\n") as fexp:
        fin.write(f"stall_in {stall_in[0]} {stall_in[1]}\n")
        fin.write(f"stall_out {stall_out[0]} {stall_out[1]}\n")
        fin.write(f"start_delay {start_delay}\n")
        fin.write(f"seed {seed} {seed + 7919}\n")
        fin.write(f"jobs {len(jobs)}\n")
        for n, job in enumerate(jobs):
            N, K, M, s = job["N"], job["K"], job["M"], job["s"]
            out = job_output(N, K, M, s, job["kernel"], job["image"])
            fin.write(f"job {N} {K} {M} {s}\n")
            for word in pack(job["kernel"]) + pack(job["image"]):
                fin.write(f"{word:08x}\n")
            words = pack(out)
            fexp.write(f"job {n} N {N} K {K} M {M} s {s} words {len(words)}\n")
            for word in words:
                fexp.write(f"{word:08x}\n")


def parse_job(text, position):
    fields = {}
    for item in text.split(","):
        if "=" not in item:
            raise ValueError(f"'{item}' in --job {text}: expected name=value")
        name, value = item.split("=", 1)
        fields[name.strip()] = value.strip()
    for name in ("N", "K", "M", "s"):
        if name not in fields:
            raise ValueError(f"--job {text}: {name} is missing")
    N, K, M, s = (int(fields[f]) for f in ("N", "K", "M", "s"))
    kind = fields.get("data", "random")
    rng = random.Random(int(fields.get("seed", position)))
    return dict(N=N, K=K, M=M, s=s,
                kernel=make_data(kind, K * K, rng), image=make_data(kind, N * N, rng))


def pair(text):
    p, l = text.split(",")
    return int(p), int(l)


def main():
    ap = argparse.ArgumentParser(description="Gold model and test writer (Course Project).")
    sub = ap.add_subparsers(dest="cmd", required=True)
    mk = sub.add_parser("make", help="write <path>.in and <path>.exp")
    mk.add_argument("path", help="test path without extension, e.g. tests/mine/t1")
    mk.add_argument("--job", action="append", required=True, help="N=..,K=..,M=..,s=..")
    mk.add_argument("--stall-in", type=pair, default=(0, 1), metavar="P,L")
    mk.add_argument("--stall-out", type=pair, default=(0, 1), metavar="P,L")
    mk.add_argument("--start-delay", type=int, default=0, metavar="D")
    mk.add_argument("--seed", type=int, default=1, metavar="S")
    args = ap.parse_args()
    try:
        jobs = [parse_job(text, n) for n, text in enumerate(args.job)]
        write_test(args.path, jobs, args.stall_in, args.stall_out, args.start_delay, args.seed)
    except ValueError as e:
        sys.exit(f"gold.py: {e}")
    print(f"wrote {args.path}.in and {args.path}.exp ({len(jobs)} jobs)")


if __name__ == "__main__":
    main()
