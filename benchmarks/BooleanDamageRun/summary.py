# run branch only, never merged: the table of a run of G5's study of booleans on damaged inputs
import csv, glob, sys, collections
art, base = sys.argv[1], sys.argv[2]
arms = [a.split(":")[0] for a in sys.argv[3].split(",")]
def rows(f): return {(r["pair_idx"], r["damage_type"], r["target_share"]): r for r in csv.DictReader(open(f))}
D = {"g5": rows(base)}
for a in arms:
    D[a] = {}
    for f in sorted(glob.glob(art + "/" + a + "-*.csv")): D[a].update(rows(f))
O = ["right", "right_marked", "refused", "wrong_marked", "wrong_unmarked", "unclear", "unclear_marked", "timeout"]
print("| version | cases | " + " | ".join(O) + " |"); print("|---" * (len(O) + 2) + "|")
for a in D:
    c = collections.Counter(r["outcome"] for r in D[a].values()); print("| " + a + " | " + str(len(D[a])) + " | " + " | ".join(str(c[o]) for o in O) + " |")
for a, b in [("g5", arms[0])] + [(arms[0], x) for x in arms[1:]]:
    print("\nchanged from", a, "to", b)
    for k in D[a]:
        if k in D[b] and D[a][k]["outcome"] != D[b][k]["outcome"]:
            print("change|" + "|".join(k) + "|" + D[a][k]["outcome"] + " -> " + D[b][k]["outcome"] + "|" + D[b][k]["judge_reasons"] + "|" + D[a][k]["elapsed_ms"] + " -> " + D[b][k]["elapsed_ms"])
    print("seconds", *(round(sum(int(r["elapsed_ms"]) for r in D[x].values()) / 1000) for x in (a, b)))
if any(len(D[a]) != len(D["g5"]) for a in arms): sys.exit("cases are missing")
