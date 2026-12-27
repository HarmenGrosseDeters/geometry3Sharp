# Run branch, never merge: drive.py <data> <cases> <EndToEndBoolean.dll> <rounds> <tfm,...> <arm=dir of its PipeTimes>...
import json, os, subprocess, sys, tempfile
data, cases, tool, rounds, tfms = sys.argv[1:6]; arms = [x.split("=", 1) for x in sys.argv[6:]]
for r in map(json.loads, open(cases)):
    with tempfile.TemporaryDirectory() as w:
        f = [os.path.join(data, "meshes", r[k] + ".glb") for k in "ab"]
        p = subprocess.run(["dotnet", tool, "prepare", *f, w, "random"] + [repr(x) for x in r["q"] + r["t"]], capture_output=True, text=True)
        j = json.loads(p.stdout.strip().splitlines()[-1]); print("pair", r["pair"], "triangles", j.get("tris_A"), j.get("tris_B"), flush=True)
        for k in range(int(rounds)):
            for tfm in tfms.split(","):
                for name, d in (arms if k % 2 == 0 else arms[::-1]):
                    opt = "refusal" if name.endswith("-on") else "default"
                    exe = [os.path.join(d, tfm, "PipeTimes.exe")] if tfm == "net48" else ["dotnet", os.path.join(d, tfm, "PipeTimes.dll")]
                    try:
                        q = subprocess.run(exe + [f"{r['pair']} {tfm} {name} round {k}", opt, os.path.join(w, "A.off"), os.path.join(w, "B.off")], capture_output=True, text=True, timeout=900)
                        print(q.stdout.strip() or "crash " + q.stderr[-300:], flush=True)
                    except subprocess.TimeoutExpired: print("timeout", r["pair"], tfm, name, flush=True)
