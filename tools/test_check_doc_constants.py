import os
import tempfile
import unittest

import check_doc_constants as cdc

CODE = """
class A {
    public int MaxPasses = 4;
    public const long Budget = 1L << 22;
    public const double DefaultQuality = 0.2;
    public double MinQuality = DefaultQuality;
    public int Retries = 0;
    // public int Commented = 9;
}
"""


class CheckDocConstants(unittest.TestCase):
    def check(self, doc, code=CODE):
        with tempfile.TemporaryDirectory() as root:
            os.makedirs(os.path.join(root, "docs", "algorithms"))
            os.makedirs(os.path.join(root, "mesh"))
            with open(os.path.join(root, "mesh", "A.cs"), "w") as f:
                f.write(code)
            with open(os.path.join(root, "docs", "algorithms", "X_ALGORITHM.md"), "w") as f:
                f.write(doc)
            return cdc.check(root)

    def test_right_values_in_every_form(self):
        errors, checked, _ = self.check("`MaxPasses` = 4, `MaxPasses = 4`, `MaxPasses` 4, `MaxPasses` (default 4), `A.MaxPasses` (4)\n"
                                        "`Budget` = 2^22, `Budget` 4,194,304, `MinQuality` 0.2\n")
        self.assertEqual([], errors)
        self.assertEqual(8, checked)

    def test_wrong_values_are_reported_with_the_line(self):
        for doc in ["`MaxPasses` = 5", "`MaxPasses = 5`", "`MaxPasses` 5", "`MaxPasses` (default 5)", "`Budget` = 2^21",
                    "`MinQuality` 0.3", "`Budget` 4M"]:
            errors, _, _ = self.check("first\n" + doc + " is the limit\n")
            self.assertEqual(1, len(errors), doc)
            self.assertIn("X_ALGORITHM.md:2:", errors[0])

    def test_suffixes(self):
        errors, checked, _ = self.check("`Budget` 4M", "int Budget = 4000000;")
        self.assertEqual(([], 1), (errors, checked))

    def test_ranges_settings_and_unknown_names_are_not_claims(self):
        errors, checked, unchecked = self.check("`MaxPasses` 1 to 9; `MaxPasses` 7-9; rerun with `Retries = 3`; `Unknown` 5; `Commented` 5\n")
        self.assertEqual(([], 0), (errors, checked))
        self.assertEqual({"Unknown", "Commented"}, unchecked)

    def test_block_comments_give_no_values(self):
        errors, checked, _ = self.check("`Old` 9", "/* int Old = 9; */")
        self.assertEqual(([], 0), (errors, checked))

    def test_nothing_checked_fails(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(1, cdc.main(["--root", root]))

    def test_a_setting_that_matches_nothing_is_reported(self):
        with tempfile.TemporaryDirectory() as root:
            os.makedirs(os.path.join(root, "docs", "algorithms"))
            with open(os.path.join(root, "docs", "algorithms", "REPAIR_ALGORITHM.md"), "w") as f:
                f.write("nothing\n")
            errors, _, _ = cdc.check(root)
            self.assertEqual(1, len(errors))
            self.assertIn("RoundWindow", errors[0])


if __name__ == "__main__":
    unittest.main()
