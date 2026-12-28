"""python3 -m unittest discover -s benchmarks/TetRealData -p 'test_*.py'"""
import contextlib
import io
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import evaluate as ev      # noqa: E402

GOOD = "SOLVED input closed; tets 4827, volume error 0.26 % exact, angles: worst 12.00, 1st percentile 19.50, input at most {a} % from the border, border 0.20 % from the input"
PASS = "PASSES deepest 0.04 % of the diagonal"


def model(i, arm, seconds=5.0, judge=GOOD.format(a=0.3), note="tolerance 0.001", sides=PASS, bits="ABC", state="closed"):
    rows = [f"{i} | {arm} | starts, {state}, 100 triangles", f"{i} | {arm} | {seconds} s | computed, 10 tets", f"{i} | {arm} | {seconds} s | {judge} | {note}"]
    return rows + ([f"{i} | {arm} | sides | {sides} | 3 s | bits {bits}"] if sides else [])


CANARY = model(218730, "library", bits="DA99F21DFF80")


class Evaluate(unittest.TestCase):
    def run_on(self, lines, prefix="", the_class="library"):
        with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as f:
            f.write("".join(prefix + x + "\n" for x in lines))
        self.addCleanup(os.unlink, f.name)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            good = ev.main([f.name], the_class)
        return good, out.getvalue(), ev.read([f.name], the_class)

    def test_what_counts_as_right(self):
        cases = {
            "1": (True, model(1, "library")),
            "2": (False, model(2, "library", seconds=901)),
            "3": (False, model(3, "library", note="refused: TetsTooFlat x | bits none")),
            "4": (False, model(4, "library", judge="NOT " + GOOD.format(a=0.3))),
            "5": (False, model(5, "library", judge=GOOD.format(a=2.1))),
            "6": (False, model(6, "library", sides="FAILS deepest 0.60 % of the diagonal")),
            "7": (False, model(7, "library", sides=None)),
            "8": (False, model(8, "library", sides=None) + ["8 | library | EXIT 124 "]),
            "9": (False, ["9 | library | starts, closed, 100 triangles", "9 | library | EXIT 134 "]),
            "10": (False, model(10, "library", judge="SOLVED input closed; tets 5")),
            "11": (False, model(11, "library", judge="SOLVED input closed; tets 5, input at most 0.30 % from the border")),
            "12": (False, model(12, "library", judge="SOLVED input closed; tets 5, border 0.20 % from the input")),
        }
        _, text, (rows, _) = self.run_on(CANARY + [x for _, r in cases.values() for x in r])
        for i, (want, _) in cases.items():
            self.assertEqual(ev.right(rows[i, "library"]), want, i)
        self.assertIn("right 1 of 12", text)
        self.assertIn("success that a check refuses 6 ['10', '11', '12', '4', '5', '6']", text)
        self.assertIn("2 right by the judge, without a second check: [('7', 'library'), ('8', 'library')]", text)
        self.assertIn("1 no result: [('9', 'library')]", text)
        self.assertFalse(ev.right({**rows["1", "library"]}, 0.2))

    def test_the_default_has_the_judge_only(self):
        _, _, (rows, _) = self.run_on(model(1, "default", sides=None))
        self.assertTrue(ev.right(rows["1", "default"]))

    def test_open_inputs_do_not_count_and_logs_are_read(self):
        web = "0123456789abcdef0123456789abcdef"
        lines = CANARY + model(1, "library") + ["2 | library | starts, open, 9 triangles"] + [f"{web} | facts | closed | solid | 9 triangles, shells 2, crosses itself, volume 1", *model(web, "library")]
        lines += ["3 | facts | open | 9 triangles, 3 open edges", "4 | facts | closed | no volume | 9 triangles", *model(4, "library")]
        good, text, _ = self.run_on(lines, prefix="2026-12-28T06:17:32.7606081Z ")
        self.assertTrue(good)
        self.assertIn("5 models, 2 closed", text)
        self.assertIn("right 2 of 2 = 100.0 % (34.2 to 100.0), 1 of 1 that cross themselves", text)

    def test_models_that_nothing_is_known_of_are_named(self):
        lines = CANARY + model(1, "library") + ["2 | library | EXIT 134 ", *model(2, "finished"), "3 | - | MISSING", "4 | facts | EXIT 124", "5 | facts | closed | no volume | 9 triangles"]
        text = self.run_on(lines)[1]
        self.assertIn("5 models, 2 closed", text)
        self.assertIn("right 1 of 2", text)      # (closed by the row of another method)
        self.assertIn("2 not known whether closed, in no rate: ['3', '4']", text)
        self.assertIn("1 closed without a volume, in no rate: ['5']", text)
        self.assertIn("2 | EXIT 134 | None s", text)

    def test_a_later_run_starts_afresh(self):
        again = model(1, "library") + model(1, "library", judge=GOOD.format(a=0.4), sides=None)
        self.assertFalse(ev.right(self.run_on(again)[2][0]["1", "library"]))
        self.assertFalse(ev.right(self.run_on(model(1, "library") + ["1 | library | starts, closed, 9 triangles", "1 | library | EXIT 134 "])[2][0]["1", "library"]))

    def test_another_arm_as_the_class(self):
        lines = model(218730, "library-own", bits="DA99F21DFF80") + model(1, "library-own", sides="FAILS deepest 0.60 %") + model(1, "library")
        with self.assertRaisesRegex(SystemExit, "no such method: 'library-own'"):
            self.run_on(lines)
        good, text, (rows, _) = self.run_on(lines, the_class="library-own")
        self.assertTrue(good)
        self.assertIn("right 0 of 1", text)
        self.assertEqual({a for _, a in rows}, {"library"})

    def test_a_wrong_or_missing_canary_is_said(self):
        self.assertFalse(self.run_on(model(1, "library"))[0])
        self.assertFalse(self.run_on(model(218730, "library", bits="000000000000") + model(1, "library"))[0])

    def test_interval_and_sign_test(self):
        self.assertEqual([round(x, 3) for x in ev.wilson(94, 100)], [0.875, 0.972])      # (as in the guide)
        self.assertAlmostEqual(ev.sign(10, 1), 24 / 2048)
        self.assertEqual(ev.sign(3, 3), 1.0)
        self.assertEqual(ev.sign(0, 0), 1.0)

    def test_the_samples(self):
        """the numbers that the guide names, and no model in two samples"""
        lists = {}
        for name, count in {"thingi": 240, "thingi-known": 320, "parts": 100, "web-1": 102, "web-2": 102}.items():
            with open(os.path.join(HERE, "samples", name + ".txt"), encoding="utf-8") as f:
                lists[name] = [x.split("\t")[0] for x in f.read().splitlines()]
            self.assertEqual(len(lists[name]), count, name)
            self.assertTrue(all(re.fullmatch(r"[0-9a-f]{32}" if name.startswith("web") else r"\d+", x) for x in lists[name]), name)
        every = [x for v in lists.values() for x in v]
        self.assertEqual(len(every), len(set(every)))
        self.assertNotIn(ev.CANARY[0], every)


if __name__ == "__main__":
    unittest.main()
