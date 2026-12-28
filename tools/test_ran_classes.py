import contextlib
import io
import os
import re
import tempfile
import unittest

import ran_classes as r

HEADER = "Build noise\n    not a test\nThe following Tests are available:\n"
NS = 'xmlns="http://microsoft.com/schemas/VisualStudio/TeamTest/2010"'


def trx(*classes):
    """one result per entry; a class named twice has two results"""
    defs = "".join(f'<UnitTest id="{i}"><TestMethod className="{c}" name="M"/></UnitTest>' for i, c in enumerate(classes))
    results = "".join(f'<UnitTestResult testId="{i}"/>' for i in range(len(classes)))
    return f"<TestRun {NS}><Results>{results}</Results><TestDefinitions>{defs}</TestDefinitions></TestRun>"


class RanClassesTests(unittest.TestCase):
    def run_main(self, listed, *trxs):
        with tempfile.TemporaryDirectory() as d:
            paths = []
            for i, text in enumerate([HEADER + "".join(f"    {t}\n" for t in listed), *trxs]):
                paths.append(os.path.join(d, str(i)))
                with open(paths[-1], "w", encoding="utf-8") as f:
                    f.write(text)
            with contextlib.redirect_stdout(io.StringIO()) as out:
                return r.main(paths), out.getvalue()

    def test_all_ran_over_several_shards(self):
        code, _ = self.run_main(["A.M", 'Ns.B.M(x: "a.b(c)")'], trx("A"), trx("Ns.B, Tests"))
        self.assertEqual(code, 0)

    def test_a_class_that_did_not_run_fails(self):
        code, out = self.run_main(["A.M", "B.M"], trx("A"))
        self.assertEqual(code, 1)
        self.assertIn("did not run: B", out)

    def test_a_class_that_ran_only_a_part_fails(self):
        code, out = self.run_main(["A.M", "A.N", "A.O"], trx("A"), trx("A"))
        self.assertEqual(code, 1)
        self.assertIn("ran only 2 of 3 listed tests: A", out)

    def test_a_theory_row_listed_twice_runs_once(self):
        self.assertEqual(self.run_main(['A.M(x: 1E-07)', 'A.M(x: 1E-07)'], trx("A"))[0], 0)

    def test_an_unlisted_class_fails(self):
        self.assertEqual(self.run_main(["A.M"], trx("A", "B"))[0], 1)

    def test_an_empty_selection_fails(self):
        self.assertEqual(self.run_main([], trx())[0], 1)

    def test_no_trx_fails(self):
        self.assertEqual(self.run_main(["A.M"])[0], 1)

    def test_a_name_without_a_class_is_an_error(self):
        with self.assertRaises(ValueError):
            r.listed_classes(HEADER + "    some display name\n")

    def test_piping_steps_of_the_workflow_run_with_pipefail(self):
        # without `shell: bash` GitHub runs `bash -e`, and a step ends with the exit code of the last command of a pipe
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, ".github", "workflows", "windows-full.yml")
        with open(path, encoding="utf-8") as f:
            steps = re.split(r"^      - ", f.read(), flags=re.M)[1:]
        piping = [s for s in steps if "run:" in s and re.search(r"(?<![|])\|(?![|])", s.split("run:", 1)[1].lstrip(" |"))]
        self.assertGreaterEqual(len(piping), 2)
        for step in piping:
            self.assertIn("shell: bash", step, step[:80])


if __name__ == "__main__":
    unittest.main()
