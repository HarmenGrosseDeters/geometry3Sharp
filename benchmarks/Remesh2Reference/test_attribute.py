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


if __name__ == "__main__":
    unittest.main()
