#!/usr/bin/env python3
"""Plan and summary of the damage study of MeshRobustRepair (#4098); README.md. Python 3 standard library only.

  plan <results.csv of the study> <models.json> --count N --shard S --shards K    writes the first N models of the study's list, prints the first index and the number of this shard's models
  ids <models.json> --first F --number N                                         prints the model ids of a shard
  summary <folder with <arm>-<shard>.csv> --arms name:sha,... --count N           one table over all versions; exit code 3 if a case is missing
"""
import argparse, collections, csv, glob, json, os, sys

CASES = 46                                                      # (damage kinds and amounts per model, Program.cs of the harness)
OUTCOMES = ("right", "unclear", "wrong_marked", "wrong_unmarked", "refused", "timeout")


def study_ids(path):
    """(id, triangles) in the order in which the study's table names the models first"""
    seen = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            seen.setdefault(int(r["model_id"]), int(r["tris"]))
    return list(seen.items())


def share(count, shard, shards):
    """(first, number): the models of a shard in a row, the shards as even as possible"""
    first = count * shard // shards
    return first, count * (shard + 1) // shards - first


def load(folder, arm):
    rows = {}
    for path in sorted(glob.glob(os.path.join(folder, arm + "-*.csv"))):
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                rows[(int(r["model_id"]), r["damage_type"], float(r["target_share"]))] = r
    return rows


def summary(folder, arms, count):
    data = {n: load(folder, n) for n, _ in arms}
    lines, missing = ["# Repair after known damage", ""], 0
    for n, sha in arms:
        lines.append("- %s: %s, %d of %d cases" % (n, sha, len(data[n]), count * CASES))
        missing += max(0, count * CASES - len(data[n]))
    lines += ["", "Cases per outcome: right / unclear / wrong with a mark / wrong without a mark / refused / over 30 s, and the sum of the times", ""]
    lines += ["| damage | share | " + " | ".join(n for n, _ in arms) + " |", "|---|---|" + "---|" * len(arms)]
    kinds = collections.OrderedDict(((k[1], k[2]), None) for n, _ in arms for k in sorted(data[n], key=lambda q: (q[1], q[2])))

    def cell(rows):
        c = collections.Counter(r["outcome"] for r in rows)
        return " / ".join(str(c[o]) for o in OUTCOMES) + ", %.0f s" % (sum(int(r["elapsed_ms"]) for r in rows) / 1000)

    for kind in kinds:
        lines.append("| %s | %g %% | " % (kind[0], 100 * kind[1]) + " | ".join(cell([r for k, r in data[n].items() if k[1:] == kind]) for n, _ in arms) + " |")
    lines.append("| **all** | | " + " | ".join(cell(list(data[n].values())) for n, _ in arms) + " |")
    base = arms[0][0]
    for n, _ in arms[1:]:
        both = [k for k in data[base] if k in data[n]]
        changed = sorted(k for k in both if data[base][k]["outcome"] != data[n][k]["outcome"])
        lost = [k for k in changed if data[base][k]["outcome"] == "right"]
        lines += ["", "## %s against %s" % (n, base), "",
                  "%d cases in both: %d right in both, %d became right, %d are no longer right." % (
                      len(both), sum(data[base][k]["outcome"] == "right" == data[n][k]["outcome"] for k in both), sum(data[n][k]["outcome"] == "right" for k in changed), len(lost)), ""]
        for k in lost + [k for k in changed if k not in lost and data[n][k]["outcome"] != "right"]:
            lines.append("- %s%d %s %g %%: %s -> %s (%s)" % ("**lost** " if k in lost else "", k[0], k[1], 100 * k[2], data[base][k]["outcome"], data[n][k]["outcome"], data[n][k]["judge_reasons"] or data[n][k]["result_reason"]))
    if missing:
        lines += ["", "**%d cases are missing: no result.**" % missing]
    return "\n".join(lines), missing


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan"); p.add_argument("table"); p.add_argument("out"); p.add_argument("--count", type=int, required=True)
    p.add_argument("--shard", type=int, required=True); p.add_argument("--shards", type=int, required=True)
    p = sub.add_parser("ids"); p.add_argument("models"); p.add_argument("--first", type=int, required=True); p.add_argument("--number", type=int, required=True)
    p = sub.add_parser("summary"); p.add_argument("folder"); p.add_argument("--arms", required=True); p.add_argument("--count", type=int, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        ids = study_ids(a.table)
        if len(ids) < a.count:
            sys.exit("the study has %d models only" % len(ids))
        # (the harness reads Id and Tris; the other fields describe the model in the study's own list)
        with open(a.out, "w") as f:
            json.dump([{"Id": i, "Tris": t, "Bodies": 0, "Hollows": 0, "Diag": 0, "Volume": 0} for i, t in ids[:a.count]], f)
        print("%d %d" % share(a.count, a.shard, a.shards))
    elif a.cmd == "ids":
        with open(a.models) as f:
            print("\n".join(str(m["Id"]) for m in json.load(f)[a.first:a.first + a.number]))
    else:
        text, missing = summary(a.folder, [tuple(x.split(":")) for x in a.arms.split(",")], a.count)
        print(text)
        return 3 if missing else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
