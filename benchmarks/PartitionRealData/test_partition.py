# python3 benchmarks/PartitionRealData/test_partition.py: plan and summary of partition.py (no network, no dotnet)
import contextlib, io, itertools, json, os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import partition as pt

class Plan(unittest.TestCase):
    files = {str(k): f"raw_meshes/{k}.stl" for k in range(1000, 1400)}
    tris = {k: 200000 if int(k) % 10 == 0 else 500 for k in files}
    parts = {k: 5 if int(k) % 3 == 0 else 1 for k in files}

    def scenes(self):
        return list(pt.scenes(self.files, self.tris, self.parts, 100000))

    def test_no_file_is_in_two_scenes_and_the_kinds_take_turns(self):
        s = self.scenes()
        ids = [k for c in s for k in c["ids"]]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual([c["kind"] for c in s[:6]], list(pt.KINDS) + ["overlap"])
        self.assertTrue(all(self.tris[k] == 500 for k in ids))
        self.assertTrue(all(self.parts[k] == 5 for c in s if c["kind"] == "parts" for k in c["ids"]))
        self.assertGreater(len(s), 50)

    def test_a_scene_does_not_depend_on_the_count(self):
        again = list(itertools.islice(pt.scenes(self.files, self.tris, self.parts, 100000), 7))
        self.assertEqual(self.scenes()[:7], again)

class Summary(unittest.TestCase):
    def test_a_scene_counts_as_the_worse_rule(self):
        def row(case, kind, a, b, crossings=0, usable=True, **more):
            return dict({"case": case, "kind": kind, "verdict": "ok", "ids": ["1", "2"], "tris": 40000, "usable": usable, "crossings": crossings, "no_solid": 1, "no_solid_accepted": 0, "booleans_s": 0.5,
                         "runs": [{"rule": "ExactOccupancyMask", "verdict": a, "s": 1.0, "drift": 1e-9, "place": 2e-9, "sum_off": 0}, {"rule": "Custom", "verdict": b, "s": 6.0, "drift": 0, "place": 0, "sum_off": 0}]}, **more)
        rows = [row("0", "overlap", "right", "right"), row("1", "touch", "right", "wrong"), row("2", "nested", "marked", "right", crossings=3, inside_out=[1]), row("3", "parts", "accepted", "accepted", usable=False),
                {"case": "4", "kind": "pieces", "ids": ["7"], "verdict": "timeout", "error": pt.last_stage(b"stage scene\nstage booleans\n")}, {"case": "5", "kind": "pieces", "ids": ["8"], "verdict": "no scene", "no_solid": 3, "no_solid_accepted": 1, "no_solid_closed": 2, "no_solid_named": 1}]
        rows[1]["runs"][1]["bad"] = "walls that cross: 2"
        rows[0]["runs"][0]["planted_missed"] = []
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "job.log")
            with open(p, "w") as f:
                f.writelines("2026-12-25T00:00:00Z row| " + json.dumps(r) + "\n" for r in rows + rows[:1])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                pt.summary([p])
        text = out.getvalue()
        self.assertIn("of 6 scenes", text)
        self.assertIn("Without a scene (no usable files): 1. No answer at all: 1. Files that are no solid: 7, accepted all the same: 1, exception or no answer in 30 s: 0.", text)
        self.assertIn("| clean inputs | 2 | 1 | 1 | 0 | 0 | 0 | 0 | 0 |", text)
        self.assertIn("| inputs that cross themselves | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 0 |", text)
        self.assertIn("| not usable after all | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |", text)
        self.assertIn("| of the usable: an input partly inside out | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 0 |", text)
        self.assertIn("inside out as a whole: 2, named by the partition: 1.", text)
        self.assertIn("3 of 6 above 10", text)      # 6 s against 0.5 s
        self.assertIn("median 7.00 times", text)
        self.assertIn("- 1 (1+2, 40000 triangles, Custom): wrong  walls that cross: 2", text)
        self.assertIn("missed in 0", text)
        self.assertIn("- 4 (7): timeout during: booleans", text)

if __name__ == "__main__":
    unittest.main()
