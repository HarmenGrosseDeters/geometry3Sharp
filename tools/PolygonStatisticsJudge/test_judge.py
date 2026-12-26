#!/usr/bin/env python3
"""The checker against numbers computed by hand, and against planted errors it has to reject."""
import copy
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge as j

NAN = float("nan")


def quad(x0, y0, x1, y1, h, at=0):
    """two triangles over a rectangle with the heights h(x, y)"""
    v = [[x, y, h(x, y)] for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    return v, [[at, at + 1, at + 2], [at, at + 2, at + 3]]


def mesh(*quads):
    v, t = [], []
    for args in quads:
        qv, qt = quad(*args, at=len(v))
        v, t = v + qv, t + qt
    return {"v": v, "t": t}


def square(x0, y0, x1, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def result(area, covered, low, high, mean, integral, positive, negative, only=(0, 0, 0), status="Ok"):
    return {"status": status, "polygonArea": area, "coveredArea": covered, "uncoveredArea": area - covered,
            "firstOnlyArea": only[0], "secondOnlyArea": only[1], "neitherArea": only[2], "minimum": low, "maximum": high,
            "mean": mean, "integral": integral, "positivePart": positive, "negativePart": negative,
            "areaErrorBound": 1e-12, "valueErrorBound": 1e-12, "integralErrorBound": 1e-11}


def holed():
    """plane x + 2 y over [0, 4]^2; a square with a square hole, a square partly outside, a square outside"""
    return {"up": "Z", "first": mesh((0, 0, 4, 4, lambda x, y: x + 2 * y)), "second": None, "status": "PartialFailure",
            "polygons": [{"outer": square(1, 1, 3, 3), "holes": [square(1.5, 1.5, 2, 2)]},
                         {"outer": square(3, 1, 5, 2) + [[3, 1]], "holes": []},
                         {"outer": square(5, 5, 6, 6), "holes": []}],
            "results": [result(3.75, 3.75, 3.0, 9.0, 6.05, 22.6875, 22.6875, 0.0),
                        result(2.0, 1.0, 5.0, 8.0, 6.5, 6.5, 6.5, 0.0),
                        result(1.0, 0.0, NAN, NAN, NAN, NAN, NAN, NAN, status="NoCoverage")]}


class JudgeTests(unittest.TestCase):
    def rejects(self, case, change, text):
        bad = copy.deepcopy(case)
        change(bad)
        found = j.judge(bad)
        self.assertTrue(any(text in f for f in found), "%r not in %r" % (text, found))

    def test_hand_computed_numbers_pass(self):
        self.assertEqual(j.judge(holed()), [])

    def test_planted_errors_are_rejected(self):
        case = holed()
        r = lambda c, i=0: c["results"][i]
        self.rejects(case, lambda c: r(c).update(coveredArea=3.5, uncoveredArea=0.25), "coveredArea")           # a lost piece
        self.rejects(case, lambda c: c["results"].reverse(), "status")                                          # swapped polygons
        self.rejects(case, lambda c: r(c).update(polygonArea=4.0, coveredArea=4.0, integral=24.0), "polygonArea")  # ignored hole
        self.rejects(case, lambda c: r(c).update(maximum=8.0), "maximum")
        self.rejects(case, lambda c: r(c, 1).update(coveredArea=2.0, uncoveredArea=0.0), "uncoveredArea")        # lost uncovered area
        self.rejects(case, lambda c: r(c).update(mean=6.05 + 3e-12), "mean")                                    # outside its bound
        self.rejects(case, lambda c: r(c).update(uncoveredArea=1e-13), "exactly 0 expected")
        self.rejects(case, lambda c: r(c).update(areaErrorBound=1e-6), "ceiling")
        self.rejects(case, lambda c: r(c).update(valueErrorBound=1e-6), "ceiling")
        self.rejects(case, lambda c: r(c).update(integralErrorBound=1e-3), "ceiling")
        self.rejects(case, lambda c: r(c).update(integralErrorBound=NAN), "integralErrorBound")
        self.rejects(case, lambda c: r(c, 2).update(mean=0.0), "without covered area")
        self.rejects(case, lambda c: r(c, 2).update(status="Ok"), "status Ok")
        self.rejects(case, lambda c: c["results"].pop(), "2 results for 3 polygons")                            # omitted polygon
        self.rejects(case, lambda c: c.update(status="Ok"), "status Ok with not all")

    def test_datum_splits_positive_and_negative_and_keeps_heights(self):
        case = {"first": mesh((0, 0, 2, 2, lambda x, y: x)), "datum": 1, "status": "Ok",
                "polygons": [{"outer": square(0, 0, 2, 2)}], "results": [result(4.0, 4.0, 0.0, 2.0, 1.0, 0.0, 1.0, 1.0)]}
        self.assertEqual(j.judge(case), [])
        self.rejects(case, lambda c: c["results"][0].update(positivePart=0.0, negativePart=0.0), "positivePart")

    def test_two_surfaces_report_the_difference_and_the_rest_by_kind(self):
        case = {"first": mesh((0, 0, 4, 4, lambda x, y: x)), "second": mesh((1, 0, 5, 4, lambda x, y: x + 1)), "status": "Ok",
                "polygons": [{"outer": square(0, 0, 2, 1)}, {"outer": square(3, 3, 6, 5)}],
                "results": [result(2.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.0, only=(1.0, 0.0, 0.0)),
                            result(6.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.0, only=(0.0, 1.0, 4.0))]}
        self.assertEqual(j.judge(case), [])
        self.rejects(case, lambda c: c["results"][1].update(secondOnlyArea=0.0, neitherArea=5.0), "secondOnlyArea")

    def test_a_triangle_met_only_along_an_edge_gives_no_extremum(self):
        step = mesh((0, 0, 1, 1, lambda x, y: 0), (1, 0, 2, 1, lambda x, y: 10))
        step["v"] += [[1, 0, 0], [1, 0, 10], [1, 1, 10]]                        # the wall: no plan area
        step["t"] += [[8, 9, 10]]
        case = {"first": step, "status": "Ok", "polygons": [{"outer": square(0, 0, 1, 1)}],
                "results": [result(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)]}
        case["results"][0].update(valueErrorBound=0.0, integralErrorBound=0.0)    # H is the floor: every height used is 0
        self.assertEqual(j.judge(case), [])
        self.rejects(case, lambda c: c["results"][0].update(maximum=10.0), "maximum")

    def test_up_axis_permutes_the_surface(self):
        for up, back in (("Y", lambda x, y, h: [y, h, x]), ("X", lambda x, y, h: [h, x, y])):
            case = holed()
            case["up"] = up
            case["first"]["v"] = [back(*p) for p in case["first"]["v"]]
            self.assertEqual(j.judge(case), [], up)

    def test_concave_polygon_area_by_trapezoids(self):
        star = [[0, 0], [2, 1], [4, 0], [3, 2], [4, 4], [2, 3], [0, 4], [1, 2]]
        total = sum(j.area2(t) for t in j.trapezoids([j.ring(star)])) / 2
        self.assertEqual(total, abs(j.area2(j.ring(star))) / 2)


if __name__ == "__main__":
    unittest.main()
