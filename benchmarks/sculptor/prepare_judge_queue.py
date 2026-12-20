#!/usr/bin/env python3
"""Prepare a strictly blind, shuffled judge queue (anonymized 4-view PNGs + prompts only, plus 2 decoys)."""
import json
import os
import random
import shutil
import subprocess
import sys


def run_g3cli(dll, args):
    p = subprocess.run(["dotnet", dll] + args, capture_output=True, text=True)
    if p.returncode != 0:
        raise RuntimeError(f"g3cli failed ({p.returncode}): {p.stdout}\n{p.stderr}")
    return json.loads(p.stdout)


def main():
    if len(sys.argv) != 4:
        print("usage: prepare_judge_queue.py <g3cli.dll> <prompts.json> <eval_dir>", file=sys.stderr)
        sys.exit(2)
    dll, prompts_path, eval_dir = sys.argv[1], sys.argv[2], sys.argv[3]
    with open(prompts_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)

    renders_dir = os.path.join(eval_dir, "renders")
    judge_dir = os.path.join(eval_dir, "blind_judge")
    decoys_dir = os.path.join(eval_dir, "decoys")
    os.makedirs(judge_dir, exist_ok=True)
    os.makedirs(decoys_dir, exist_ok=True)

    # Build the 2 decoy renders via g3cli sculpt
    decoy_items = []
    for d in cfg["decoys"]:
        dsess = os.path.join(decoys_dir, f"{d['id']}.json")
        dpng = os.path.join(decoys_dir, f"{d['id']}.png")
        if d["shape"] == "plain_cube_20":
            stock = json.dumps({"primitive": "box", "params": {"size": [20, 20, 20], "center": [0, 0, 10]}})
        elif d["shape"] == "plain_sphere_12":
            stock = json.dumps({"primitive": "sphere", "params": {"radius": 12, "segments": 24, "center": [0, 0, 12]}})
        else:
            raise ValueError(f"unknown decoy shape: {d['shape']}")
        run_g3cli(dll, ["sculpt", "new", dsess, "--overwrite", "--stock", stock])
        run_g3cli(dll, ["sculpt", "show", dsess, "--image", dpng, "--size", "1024", "--no-wall-thickness"])
        decoy_items.append({"true_id": d["id"], "kind": "decoy", "prompt": d["prompt"], "src_png": dpng})

    items = []
    for p in cfg["prompts"]:
        src_png = os.path.join(renders_dir, f"{p['id']}.png")
        items.append({"true_id": p["id"], "kind": "prompt", "prompt": p["prompt"], "src_png": src_png if os.path.exists(src_png) else None})
    items.extend(decoy_items)

    rng = random.Random(cfg["shuffle_seed"])
    rng.shuffle(items)

    queue = []
    key_map = {}
    for idx, it in enumerate(items, start=1):
        anon_id = f"item_{idx:02d}"
        if it["src_png"] is None:
            key_map[anon_id] = {"true_id": it["true_id"], "kind": it["kind"], "missing_render": True}
            continue
        dst_name = f"{anon_id}.png"
        shutil.copy2(it["src_png"], os.path.join(judge_dir, dst_name))
        queue.append({"item_id": anon_id, "image": dst_name, "prompt": it["prompt"]})
        key_map[anon_id] = {"true_id": it["true_id"], "kind": it["kind"], "missing_render": False}

    with open(os.path.join(judge_dir, "queue.json"), "w", encoding="utf-8") as f:
        json.dump(queue, f, indent=2)
    with open(os.path.join(eval_dir, "key_private.json"), "w", encoding="utf-8") as f:
        json.dump(key_map, f, indent=2)

    print(f"Prepared {len(queue)} blind judge items (seed={cfg['shuffle_seed']}) in blind_judge/queue.json")


if __name__ == "__main__":
    main()
