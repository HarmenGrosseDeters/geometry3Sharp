# The check of the procedural families of the stratified boolean benchmark (docs/internal/design/BOOLEAN_BENCHMARK_STRATIFICATION.md, section 10):
# every point written by `BooleanComparison synth-strata` must land in its target strata by its own pair features, else the generator failed
# (not the boolean).
#
#   python3 data/strata_families.py check <root>     one line per point (OK / MISS, the strata found); exit 1 on a miss
import json, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import strata as S   # noqa: E402

def tool():
    return ["dotnet", os.environ.get("BOOLCMP_TOOL", os.path.join(os.path.dirname(HERE), "bin/Release/net10.0/BooleanComparison.dll"))]

def features(case_dir):
    out = subprocess.run(tool() + ["pair-features", case_dir], capture_output=True, text=True, timeout=600).stdout
    return json.loads(out.strip().splitlines()[-1])

def check_case(case, feats=None):
    """(ok, strata found) of one manifest line: every target axis must have its target stratum"""
    # (a sequence has no pair: its stratum is the class's, the other axes stay unknown and are not targets)
    f = feats if feats is not None else {} if "sequence" in case else features(case["case"])
    st = S.strata({"class": case["class"], "file": case["name"], "method": "ours", "input": {"features": f} if f else {}})
    return all(st.get(a) == v for a, v in case["target"].items()), st

def check(root, out=sys.stdout):
    misses = 0
    with open(os.path.join(root, "cases.jsonl")) as fh:
        cases = [json.loads(l) for l in fh if l.strip()]
    for c in cases:
        ok, st = check_case(c)
        misses += not ok
        print(f"{'OK  ' if ok else 'MISS'} {c['name']}: " + ", ".join(f"{a} {st.get(a)} (target {v})" for a, v in c["target"].items()), file=out)
    print(f"{len(cases) - misses} of {len(cases)} points in their target strata", file=out)
    return misses

if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["check"]:
        sys.exit(1 if check(a[1]) else 0)
    sys.exit("usage: python3 data/strata_families.py check <root>")
