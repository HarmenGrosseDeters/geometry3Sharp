#!/usr/bin/env python3
"""The registered decision of the run on 100 fresh models (#2964), from the rows of run_shard.sh. Usage: evaluate.py <row files>

Written before a row of the 95 unseen models was read. "closed" are the inputs that the judge compares fully.
"""
import re
import statistics
import sys

ME, RIVAL, ARMS = "envelope", "finished", ("envelope", "finished", "tolerance", "default")
CANARY = "218730"
SEEN = 5  # the first ids of fresh100.txt, seen in the first pilot


def read(paths):
    rows, kinds = {}, {}
    for path in paths:
        with open(path, errors="replace") as lines:
            for line in lines:
                parts = re.sub(r"^\S+Z ", "", line.rstrip()).split(" | ", 3)
                if len(parts) < 3 or not parts[0].isdigit():
                    continue
                model, arm = parts[0], parts[1]
                if arm == "-":
                    kinds[model] = "missing"
                elif arm in ARMS and parts[2].startswith("starts, "):
                    kinds.setdefault(model, parts[2].split(", ")[1])
                elif arm in ARMS and parts[2].startswith("EXIT"):
                    row = rows.setdefault(model, {}).setdefault(arm, {"solved": False})
                    row["cut"] = "judge" if "time" in row else "method"
                    row["why"] = parts[2]
                elif arm in ARMS and len(parts) == 4:
                    row = rows.setdefault(model, {}).setdefault(arm, {"solved": False})
                    row["time"] = float(parts[2].split()[0])
                    text = parts[3]
                    if text.startswith("computed"):
                        continue
                    row["solved"] = text.startswith("SOLVED")
                    kind = re.search(r"input ((?:closed|open)[^;]*);", text)
                    if kind:
                        kinds[model] = kind[1]
                    for name, pattern in (("tets", r"tets (\d+)"), ("p1", r"percentile ([\d.]+)"), ("worst", r"worst ([\d.]+)"),
                                          ("volume", r"volume error ([\d.]+)"), ("bits", r"bits (\w+)")):
                        found = re.search(pattern, text)
                        if found:
                            row[name] = found[1] if name == "bits" else float(found[1])
                    row["why"] = text.split(" from the input; ")[-1].split(" | ")[0].rstrip(" |") if " from the input; " in text else text
                    row["only_counts"] = set(row["why"].split(", ")) <= {"topology different", "parts or hollows different"}
    return rows, kinds


def numbers(rows, models, lenient=False):
    """solved by both arms, angle gain, time ratio, decision. lenient: a row refused only for its number of parts, hollows and holes counts as solved"""
    def solved(model, arm):
        row = rows[model].get(arm, {"solved": False})
        return row["solved"] or lenient and row.get("only_counts", False)
    mine, other = (sum(solved(m, arm) for m in models) for arm in (ME, RIVAL))
    both = [m for m in models if solved(m, ME) and solved(m, RIVAL)]
    if not both:
        return f"{len(models)} models, solved {mine} against {other}, none by both"
    angle = [statistics.median(rows[m][arm]["p1"] for m in both) for arm in (ME, RIVAL)]
    ratio = statistics.median(rows[m][ME]["time"] / max(rows[m][RIVAL]["time"], 0.05) for m in both)
    if mine <= other - 6 or angle[0] <= angle[1]:
        verdict = "STOP"
    elif mine >= other and angle[0] >= angle[1] + 5:
        verdict = "GO ON" if ratio <= 1.5 else "SPEED FIRST"
    else:
        verdict = "CAUSES FIRST"
    return (f"{len(models)} models, solved {mine} against {other}, 1st percentile of the angles {angle[0]:.1f} against {angle[1]:.1f}, "
            f"time ratio {ratio:.2f} on {len(both)} models: {verdict}")


def main(paths):
    rows, kinds = read(paths)
    with open(__file__.replace("evaluate.py", "fresh100.txt")) as ids:
        seen = ids.read().split()[:SEEN]
    mine, other = rows.get(CANARY, {}).get(ME, {}), rows.get(CANARY, {}).get(RIVAL, {})
    good = mine.get("tets") == 4389 and mine.get("bits") == "5CAE10C6ABDD" and other.get("tets") == 3402 and mine["solved"] and other["solved"]
    print("canary", "right" if good else "WRONG: the run is invalid")
    rows.pop(CANARY, None)
    unread = [m for m in rows if any(arm not in rows[m] for arm in ARMS)]
    print("models", len(rows), "; missing", [m for m in kinds if kinds[m] == "missing"], "; rows missing", unread)
    groups = {}
    for model in rows:
        groups.setdefault(kinds.get(model, "?"), []).append(model)
    for kind, models in sorted(groups.items()):
        print(f"  {kind}: {len(models)};", ", ".join(f"{arm} {sum(rows[m].get(arm, {'solved': False})['solved'] for m in models)}" for arm in ARMS))
    closed, every = groups.get("closed", []), list(rows)
    print("DECISION, closed:", numbers(rows, closed))
    print("  without the 5 seen:", numbers(rows, [m for m in closed if m not in seen]))
    print("  with the closed ones compared more weakly:", numbers(rows, [m for m in every if kinds.get(m, "?").startswith("closed")]))
    print("  parts, hollows and holes not judged:", numbers(rows, closed, lenient=True))
    print("  open:", numbers(rows, groups.get("open", [])))
    print("  all:", numbers(rows, every))
    for arm in ARMS:
        cut = [f"{m} ({rows[m][arm]['cut']})" for m in rows if rows[m].get(arm, {}).get("cut")]
        if cut:
            print("cut off or crashed,", arm, cut)
    for a, b in ((ME, RIVAL), (RIVAL, ME)):
        for m in every:
            if rows[m].get(a, {}).get("solved") and not rows[m].get(b, {}).get("solved"):
                print(f"only {a}: {m} ({kinds.get(m)}); {b}: {rows[m].get(b, {}).get('why', 'no row')[:200]}")
    both = [m for m in every if all(rows[m].get(arm, {}).get("solved") for arm in (ME, RIVAL))]
    for name in ("tets", "volume", "worst", "p1", "time") if both else ():
        values = [[rows[m][arm][name] for m in both] for arm in (ME, RIVAL)]
        print(f"solved by both ({len(both)}), {name}: median {statistics.median(values[0]):.2f} against {statistics.median(values[1]):.2f}, sum {sum(values[0]):.1f} against {sum(values[1]):.1f}")


if __name__ == "__main__":
    main(sys.argv[1:])
