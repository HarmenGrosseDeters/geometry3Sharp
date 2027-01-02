"""Fetches the listed Thingi10K (raw_meshes/...) and Objaverse (glbs/...) files: fetch.py <repository> <folder outside it> <path>..."""
import os
import sys

root, out = sys.argv[1], sys.argv[2]
sys.path.insert(0, os.path.join(root, "benchmarks", "BooleanComparison", "data"))
sys.path.insert(0, os.path.join(root, "benchmarks", "RealDataModulesThingi"))
sys.dont_write_bytecode = True
import scanned_sets as ss
import thingi_pairs as tp

failed = 0
for path in sys.argv[3:]:
    target = os.path.join(out, os.path.basename(path))
    try:
        if path.startswith("glbs/"):
            ss.download(f"{ss.HF}/{path}", target)
        else:
            tp.fetch_file(f"{tp.BASE}/resolve/main/{path}", target)
    except Exception as e:   # (that case then counts as failed)
        failed += 1
        print("not fetched", os.path.basename(path), type(e).__name__)
print(len(sys.argv) - 3 - failed, "files fetched,", failed, "not")
