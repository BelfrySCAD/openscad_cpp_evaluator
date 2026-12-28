#!/usr/bin/env python3
"""Branch coverage of src/, include/ and tools/ by the C++ suite.

    cmake -S . -B build-cov -DCMAKE_BUILD_TYPE=Release -DOSCAD_COVERAGE=ON
    cmake --build build-cov -j --target oscad_eval_tests
    tools/coverage.py build-cov [PATH_PART...] [--filter GTEST_FILTER] [--shards N]

Prints every branch outcome no test takes, for the files whose path contains a PATH_PART (all
files by default), then the total. Exits 1 if a test fails or an outcome is missed.
"""
import argparse, collections, json, os, pathlib, shutil, subprocess, sys

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("build", type=pathlib.Path)
ap.add_argument("parts", nargs="*")
ap.add_argument("--filter", default="*")
ap.add_argument("--shards", type=int, default=4)
args = ap.parse_args()

root = pathlib.Path(__file__).resolve().parent.parent
build = args.build.resolve()
exe = build / "tests" / "oscad_eval_tests"
llvm = lambda tool: ["xcrun", tool] if shutil.which("xcrun") else [tool]

runs = []
for i in range(args.shards):
    env = dict(os.environ, GTEST_TOTAL_SHARDS=str(args.shards), GTEST_SHARD_INDEX=str(i),
               LLVM_PROFILE_FILE=str(build / f"cov{i}.profraw"))
    log = open(build / f"cov{i}.log", "w")
    runs.append(subprocess.Popen([exe, f"--gtest_filter={args.filter}"], cwd=root, env=env, stdout=log, stderr=log))
failed = [i for i, r in enumerate(runs) if r.wait()]
for i in failed:
    print(f"shard {i} failed:", build / f"cov{i}.log")
    print("".join(l for l in open(build / f"cov{i}.log", errors="replace") if "FAILED" in l or "Failure" in l))

prof = build / "cov.profdata"
subprocess.run(llvm("llvm-profdata") + ["merge", "-sparse", "-o", prof] +
               [build / f"cov{i}.profraw" for i in range(args.shards)], check=True)
out = subprocess.run(llvm("llvm-cov") + ["export", exe, f"-instr-profile={prof}"], check=True, capture_output=True).stdout
ours = [str(root / d) + os.sep for d in ("src", "include", "tools")]
total = missed = 0
for f in json.loads(out)["data"][0]["files"]:
    if not f["filename"].startswith(tuple(ours)):
        continue
    name = os.path.relpath(f["filename"], root)
    if args.parts and not any(p in name for p in args.parts):
        continue
    # One entry per condition: a template or inline function has a copy per instantiation.
    seen = collections.defaultdict(lambda: [0, 0])
    for r in f["branches"]:
        seen[tuple(r[:4])][0] += r[4]
        seen[tuple(r[:4])][1] += r[5]
    src = open(f["filename"], errors="replace").read().split("\n")
    lines, count = [], 0
    for (l, c, l2, c2), (t, fl) in sorted(seen.items()):
        cond = (src[l - 1][c - 1 : c2 - 1] if l == l2 else src[l - 1][c - 1 :] + " ...").strip()
        # Constants have one outcome. (Marks are in always.hpp's expansions, except a negated one.)
        if cond.strip("()") in ("true", "false") or cond.startswith(("!OSCAD_ALWAYS(", "!OSCAD_NEVER(")):
            continue
        count += 2
        if not (t and fl):
            what = "reached" if not t and not fl else "false" if t else "true"
            lines.append((1 if t or fl else 2, f"{l}:{c} never {what}: {cond[:110]}"))
    total += count
    if lines:
        m = sum(n for n, _ in lines)
        missed += m
        print(f"## {name}: {m} of {count} missed", *(x for _, x in lines), sep="\n")
print(f"branches: {total - missed} of {total} = {100 * (total - missed) / max(total, 1):.2f}%")
sys.exit(bool(failed or missed))
