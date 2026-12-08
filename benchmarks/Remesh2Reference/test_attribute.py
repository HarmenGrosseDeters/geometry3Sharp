import unittest
import attribute


class PhasesTest(unittest.TestCase):
    def test_created_and_removed_per_phase(self):
        # input 2; pass 0: ops 5 (+3), smooth 4 (-1), project 4; pass 1: ops 4, smooth 6 (+2), project 3 (-3)
        j = {"in_below5": 2, "ops": [5, 4], "smooth": [4, 6], "project": [4, 3]}
        created, removed = attribute.phases(j)
        self.assertEqual(created, {"ops": 3, "smooth": 2, "project": 0})
        self.assertEqual(removed, {"ops": 0, "smooth": 1, "project": 3})

    def test_no_change(self):
        j = {"in_below5": 0, "ops": [0, 0], "smooth": [0, 0], "project": [0, 0]}
        self.assertEqual(attribute.phases(j), ({"ops": 0, "smooth": 0, "project": 0}, {"ops": 0, "smooth": 0, "project": 0}))

    def test_analyse_with_post_rows(self):
        import os, tempfile
        base = {"variant": "safe", "factor": 1.0, "in_below5": 2, "ops": [3], "smooth": [3], "project": [3], "splits": [1], "collapses": [1], "flips": [1],
                "p01": 5.0, "below05": 4, "below5": 50, "not_clean": "", "ms": 1000.0, "s_acute": 3, "s_acute_due": 2, "blockers": {"vertex_both_pinned": 7, "lost_side_edge": 2}, "h_collapse_due": 9}
        post = dict(base, variant="safe+qp", p01=11.0, below5=20, post="Improved", post_ms=500.0, post_flips=1, post_collapses=2, post_splits=3, post_relocations=4)
        del post["s_acute"], post["s_acute_due"], post["blockers"]
        with tempfile.TemporaryDirectory() as d:
            attribute.analyse([base, post], os.path.join(d, "a.md"))
            text = open(os.path.join(d, "a.md")).read()
        self.assertIn("| safe | 1 x | 50 | 3 | 2 |", text)
        self.assertIn("| safe+qp | 1 x | 1 | 0.50 | 1 / 2 / 3 / 4 |", text)
        self.assertIn("vertex_both_pinned", text)

    def test_analyse_pin_ends_and_traces(self):
        import os, tempfile
        base = {"variant": "safe", "factor": 1.0, "in_below5": 2, "ops": [3], "smooth": [3], "project": [3], "splits": [1], "collapses": [1], "flips": [1],
                "p01": 5.0, "below05": 4, "below5": 50, "not_clean": "", "ms": 1000.0, "blockers": {}, "h_collapse_due": 9,
                "pin_ends": {"junction|slide": 3, "corner_real|slide+same": 2}}
        other = dict(base, file="b", pin_ends={"junction|slide": 1})
        tr = {"file": "m", "variant": "safe+trace", "factor": 2.0, "not_clean": "degenerate triangles", "p01": 0.0, "trace": ["pass 3 Ok_Collapsed tri 7 area 1e-20"]}
        with tempfile.TemporaryDirectory() as d:
            attribute.analyse([base, other], os.path.join(d, "a.md"), (), [tr])
            text = open(os.path.join(d, "a.md")).read()
        self.assertIn("| junction|slide | 4 | 2 |", text)
        self.assertIn("| corner_real|slide+same | 2 | 1 |", text)
        self.assertIn("pass 3 Ok_Collapsed tri 7 area 1e-20", text)

    def test_trace_constants_are_defined(self):
        # main() reads them for the traced meshes (they were lost once by a regex edit: NameError after the first mesh)
        self.assertIn("1053376", attribute.TRACE_MESHES)
        self.assertTrue(all(v.endswith("+trace") or "trace" in v for v in attribute.TRACE_VARIANTS))


if __name__ == "__main__":
    unittest.main()
