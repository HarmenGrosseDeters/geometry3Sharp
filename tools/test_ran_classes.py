import contextlib
import io
import os
import tempfile
import unittest

import ran_classes as r

HEADER = "Build noise\n    not a test\nThe following Tests are available:\n"
NS = 'xmlns="http://microsoft.com/schemas/VisualStudio/TeamTest/2010"'


def trx(*classes):
    methods = "".join(f'<UnitTest><TestMethod className="{c}" name="M"/></UnitTest>' for c in classes)
    return f"<TestRun {NS}><TestDefinitions>{methods}</TestDefinitions></TestRun>"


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

    def test_an_unlisted_class_fails(self):
        self.assertEqual(self.run_main(["A.M"], trx("A", "B"))[0], 1)

    def test_an_empty_selection_fails(self):
        self.assertEqual(self.run_main([], trx())[0], 1)

    def test_no_trx_fails(self):
        self.assertEqual(self.run_main(["A.M"])[0], 1)

    def test_a_name_without_a_class_is_an_error(self):
        with self.assertRaises(ValueError):
            r.listed_classes(HEADER + "    some display name\n")


if __name__ == "__main__":
    unittest.main()
