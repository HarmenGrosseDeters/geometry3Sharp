# python3 benchmarks/PartitionRealData/test_partition.py: plan and summary of partition.py (no network, no dotnet)
import contextlib, io, itertools, json, os, struct, sys, tempfile, unittest, zipfile
from unittest import mock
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

    def test_web_scenes_take_each_file_once_and_leave_the_last_ones(self):
        ids = [f"{k:032x}" for k in range(700)]
        tris = {k: 200000 if i % 10 == 0 else 500 for i, k in enumerate(ids)}
        s = list(pt.web_scenes(ids, tris, 100000))
        used = [k for c in s for k in c["ids"]]
        self.assertEqual(used, [k for k in ids if tris[k] == 500][:len(used)])      # in the order of the list
        self.assertLess(ids.index(used[-1]), 700 - pt.WEB_KEPT_OUT)
        self.assertEqual([c["kind"] for c in s[:6]], list(pt.KINDS) + ["overlap"])
        self.assertEqual([len(c["ids"]) for c in s[:5]], [pt.WEB_FILES[k] for k in pt.KINDS])
        self.assertEqual(s[:7], list(itertools.islice(pt.web_scenes(ids, tris, 100000), 7)))
        self.assertGreater(576, len(used) - 1)
        self.assertGreater(len(used) + max(pt.WEB_FILES.values()), 576)      # 640 files, one in ten too large

    def test_the_committed_web_list_is_enough_for_300_scenes_and_every_file_has_an_address(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "cases.jsonl")
            with contextlib.redirect_stdout(io.StringIO()):
                pt.plan(d, out, 0, 300, 100000, 0, 1, "web")
            cases = pt.tw.load_cases(out)
            paths = pt.web().web_list()[1]
            self.assertEqual(len(cases), 300)
            self.assertTrue(all(pt.web().OBJAVERSE_PATH.fullmatch(paths[k]) for c in cases for k in c["ids"]))
            with self.assertRaises(SystemExit):      # not fewer scenes in silence
                pt.plan(d, out, 0, 1200, 100000, 0, 1, "web")

class Cad(unittest.TestCase):
    """against a library made here; the real one is fetched on the runner"""
    @mock.patch.dict(os.environ, {"GIT_ALLOW_PROTOCOL": "file"})      # (git loads single files over "file" only when told to)
    def test_one_file_of_each_family_and_the_large_ones_are_left_out(self):
        with tempfile.TemporaryDirectory() as t:
            lib, d = os.path.join(t, "lib"), os.path.join(t, "data")
            ascii_stl = lambda n: b"solid x\n" + b"facet normal 0 0 1\nendfacet\n" * n + b"endsolid\n"
            binary = lambda n, name="": b"solid".ljust(70) + name.encode().ljust(10) + struct.pack("<I", n) + bytes(50 * n)
            def model(licence, tag="String"):
                b = io.BytesIO()
                with zipfile.ZipFile(b, "w") as z:
                    z.writestr("Document.xml", '<Document><Properties>' + ("" if licence is None else f'<Property name="License" type="App::PropertyString">\n <{tag} value="{licence}"/></Property>') + "</Properties></Document>")
                return b.getvalue()
            files = {f"Screws/M{k}/screw M{k}.stl": ascii_stl(4) for k in range(3, 9)}      # one family
            letters = "abcdefghijklmnopqrstuv"
            files.update({f"Parts/{c}.STL": binary(200 if c == "c" else 7, c) for c in letters})
            files.update({pt.CAD_OTHER_LICENCE[0] + "x.stl": ascii_stl(4), "Parts/README.md": b"All parts of this folder are CC-BY 3.0, see the licence"})
            files["Parts/w.STL"] = b"version https://git-lfs.github.com/spec/v1\nsize 7\n"      # (no triangles: a pointer to a file that is not there)
            files["Again/another name.stl"] = files["Parts/d.STL"]
            # one part each, and what is known of its licence
            bad = {"note": {"LICENSE.txt": b"GNU Lesser General Public License, LGPL 2.1"}, "sharealike": {"readme.md": b"License: Creative Commons Attribution-ShareAlike"}, "default": {"part.FCStd": model("All rights reserved")},
                   "nc": {"Part.fcstd": model("CC BY-NC 4.0")}, "broken": {"part.FCStd": b"no zip"}, "elsewhere": {"two.FCStd": model("CC BY 3.0"), "three.FCStd": model("MIT")}, "unclear": {"copying": b"copyright by somebody"}, "unknown": {"part.FCStd": model("see the web page")}, "sign": {"README.md": "© somebody".encode()}, "personal": {"README": b"for personal use only"},
                   "form": {"part.FCStd": model("CC BY 3.0", "Other")}}
            good = {"plain": {}, "named": {"part.FCStd": model("Creative Commons Attribution"), "two.FCStd": model("All rights reserved")}, "none": {"part.FCStd": model(None)}, "blank": {"part.FCStd": model("")}, "free": {"NOTICE": b"public domain"}, "talk": {"README.md": b"how to use this part"}}
            for i, (name, beside) in enumerate({**bad, **good}.items()):
                files[f"Lic/{name}/sub/part.stl"] = ascii_stl(5 + i)
                files.update({f"Lic/{name}/sub/{n}" if n.lower().endswith("fcstd") else f"Lic/{name}/{n}": data for n, data in beside.items()})
            for name, data in files.items():
                p = os.path.join(lib, name)
                os.makedirs(os.path.dirname(p), exist_ok=True)
                with open(p, "wb") as f:
                    f.write(data)
            pt.git(lib, "init", "-q"); pt.git(lib, "add", "."); pt.git(lib, "config", "uploadpack.allowFilter", "true"); pt.git(lib, "config", "uploadpack.allowAnySHA1InWant", "true")
            pt.git(lib, "-c", "user.name=t", "-c", "user.email=t@example.com", "-c", "commit.gpgsign=false", "commit", "-q", "-m", "x")
            os.makedirs(d)
            clone = pt.cad_clone(d, "file://" + lib, pt.git(lib, "rev-parse", "HEAD").decode().strip())
            said = io.StringIO()
            with contextlib.redirect_stdout(said):
                names = pt.cad_list(clone)
            self.assertEqual(sorted(n.split("/")[1] for n in names if n.startswith("Lic")), sorted(good))
            self.assertIn("1 left out as the same file", said.getvalue())
            self.assertIn("model says 'All rights reserved' 1", said.getvalue())
            self.assertIn("a note in the folder 5", said.getvalue())
            self.assertEqual("Again/another name.stl" in names, "Parts/d.STL" not in names)
            names = [n for n in names if not n.startswith("Lic")]
            self.assertEqual(sorted(n for n in names if n.startswith("Parts") and n != "Parts/d.STL"), [f"Parts/{c}.STL" for c in letters + "w" if c != "d"])
            self.assertEqual(sum(n.startswith("Screws") for n in names), 1)
            self.assertEqual(len(names), len(letters) + 2)
            out = os.path.join(t, "cases.jsonl")
            with contextlib.redirect_stdout(io.StringIO()):
                pt.plan(d, out, 0, 10, 100, 0, 1, "cad")      # 29 of the 30 files, these two among them
                before = pt.tw.load_cases(out)
                pt.fetch(d, out)
            after = pt.tw.load_cases(out)
            self.assertEqual([c["kind"] for c in after], (3 * list(pt.CAD_FILES))[:10])
            ids = [k for c in after for k in c["ids"]]
            self.assertEqual(set(k for c in before for k in c["ids"]) - set(ids), {pt.cad_id("Parts/c.STL"), pt.cad_id("Parts/w.STL")})
            self.assertEqual(len(ids), len(set(ids)))
            self.assertTrue(all(os.path.getsize(pt.tw.mesh_path(d, k)) > 0 for k in ids))

class Run(unittest.TestCase):
    def test_a_scene_without_an_answer_names_the_files_it_took(self):
        out = "stage judge of a file\nstage scene\nfiles [1,4]\nstage partition Custom\n"
        self.assertEqual(pt.files_taken(out), [1, 4])
        self.assertEqual(pt.files_taken(out.encode()), [1, 4])
        self.assertEqual(pt.files_taken("stage judge of a file\n"), [])
        self.assertEqual(pt.files_taken(None), [])
        self.assertEqual(pt.facts(out + 'facts {"tris":9,"usable":true,"crossings":2}\nstage partition Cu'), {"tris": 9, "usable": True, "crossings": 2})
        self.assertEqual(pt.facts('facts {"tris":9,"usa'), {})

class Summary(unittest.TestCase):
    def test_a_scene_counts_as_the_worse_rule(self):
        def row(case, kind, a, b, crossings=0, usable=True, **more):
            return dict({"case": case, "kind": kind, "verdict": "ok", "ids": ["1", "2"], "tris": 40000, "usable": usable, "crossings": crossings, "no_solid": 1, "no_solid_accepted": 0, "booleans_s": 0.5,
                         "runs": [{"rule": "ExactOccupancyMask", "verdict": a, "s": 1.0, "drift": 1e-9, "place": 2e-9, "sum_off": 0}, {"rule": "Custom", "verdict": b, "s": 6.0, "drift": 0, "place": 0, "sum_off": 0}]}, **more)
        rows = [row("0", "overlap", "right", "right"), row("1", "touch", "right", "wrong"), row("2", "nested", "marked", "right", crossings=3, inside_out=[1]), row("3", "parts", "accepted", "accepted", usable=False),
                {"case": "4", "kind": "pieces", "ids": ["7"], "verdict": "timeout", "error": pt.last_stage(b"stage scene\nstage booleans\n")}, {"case": "5", "kind": "pieces", "ids": ["8"], "verdict": "no scene", "no_solid": 3, "no_solid_accepted": 1, "no_solid_closed": 2, "no_solid_named": 1}]
        rows[2]["runs"][1]["sides_of_4"] = 3
        rows[1]["runs"][1]["bad"] = "walls that cross: 2"
        rows[0]["runs"][0]["planted_missed"] = []
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "job.log")
            with open(p, "w") as f:
                f.writelines("2026-12-25T00:00:00Z row| " + json.dumps(r) + "\n" for r in rows + rows[:1])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                pt.summary([p], 8)
        text = out.getvalue()
        self.assertIn("Expected: 8 scenes. **2 are missing", text)
        # scene 4 gave no answer and is not known to be clean or not: it counts in both groups; scene 3 is not usable, scene 5 no scene
        self.assertIn("| Thingi10K files | clean | 3 | 1 | 33.3 % | 0.8 to 90.6 | 1 | 1 |", text)
        self.assertIn("| Thingi10K files | cross themselves | 2 | 0 | 0.0 % | 0.0 to 84.2 | 0 | 1 |", text)
        self.assertIn("| Thingi10K files | all | 4 | 1 | 25.0 % | 0.6 to 80.6 | 1 | 1 |", text)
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
        self.assertIn("must have it too): 1, 2 Custom 3", text)
        self.assertIn("scenes from random Thingi10K files\n", text)
        self.assertIn("- 4 (7): timeout during: booleans", text)

    def test_an_unanswered_scene_with_known_inputs_counts_in_its_group_only(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            pt.rates([{"case": "web0001-touch", "kind": "touch", "verdict": "timeout", "usable": True, "crossings": 0}, {"case": "web0002-touch", "kind": "touch", "verdict": "timeout", "usable": False, "crossings": 0}])
        self.assertEqual(out.getvalue().count("| 1 | 0 | 0.0 % |"), 2)      # clean, all
        self.assertNotIn("themselves", out.getvalue())
        self.assertEqual([round(x, 4) for x in pt.bounds(147, 150)], [0.9427, 0.9959])
        self.assertEqual([round(x, 4) for x in pt.bounds(439, 439)], [0.9916, 1])

    def test_the_heading_names_the_sources(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "rows.jsonl")
            with open(p, "w") as f:
                f.writelines(json.dumps({"case": c, "kind": "touch", "ids": ["7"], "verdict": "no scene"}) + "\n" for c in ("web0001-touch", "cad0001-touch"))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                pt.summary([p])
        self.assertIn("random CAD parts (FreeCAD parts library) and web models (Objaverse)\n", out.getvalue())

if __name__ == "__main__":
    unittest.main()
