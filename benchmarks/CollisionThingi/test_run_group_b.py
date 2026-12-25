#!/usr/bin/env python3
"""Unit tests for Group B collision benchmark & independent judge (benchmarks/CollisionThingi/run_group_b.py).

Runs cleanly on bare Python standard library (CI safe), and automatically enables additional
SymPy/SciPy/NumPy + end-to-end C++/C# selfcheck tests when optional dependencies and built binaries are present.
"""
import argparse
import json
import math
import os
import struct
import sys
import tempfile
import time
import unittest
from fractions import Fraction
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_group_b as rgb


class PureStdlibJudgeTests(unittest.TestCase):
    def test_sanitize_text_preserves_ratios_and_scrubs_paths(self):
        self.assertEqual(rgb.sanitize_text("rate 98/100 ok"), "rate 98/100 ok")
        self.assertEqual(rgb.sanitize_text("err at /home/alice/work/foo.stl done"), "err at <path> done")
        self.assertEqual(rgb.sanitize_text(r"C:\Users\bob\mesh.obj failed"), "<path> failed")

    def test_wilson_interval_bounds(self):
        lo, hi = rgb.wilson(100, 100)
        self.assertGreater(lo, 0.96)
        self.assertLessEqual(hi, 1.0)
        lo0, hi0 = rgb.wilson(0, 100)
        self.assertEqual(lo0, 0.0)
        self.assertLess(hi0, 0.04)
        self.assertEqual(rgb.wilson(0, 0), (0.0, 0.0))

    def test_time_limit_enforces_deadline_and_allows_fast_block(self):
        with rgb._time_limit(2.0):
            x = 1 + 1
        self.assertEqual(x, 2)
        with self.assertRaises(rgb._CaseTimeout):
            with rgb._time_limit(0.0):
                pass
        with self.assertRaises(rgb._CaseTimeout):
            with rgb._time_limit(0.05):
                time.sleep(0.5)

    def test_exact_vf_linear_hit_miss_and_upper_bound(self):
        s_hit = ((0.25, 0.25, 0.25), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e_hit = ((0.25, 0.25, -0.75), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        t = rgb.exact_ccd_zero_sep(True, s_hit, e_hit)
        self.assertIsNotNone(t)
        self.assertEqual(t.compare_to_fraction(Fraction(1, 4)), 0)
        # upper_bound strictly earlier than 1/4 prunes the hit; strictly later keeps it
        self.assertIsNone(rgb.exact_ccd_zero_sep(True, s_hit, e_hit, upper_bound=rgb.ExactTime(Fraction(1, 8))))
        self.assertIsNone(rgb.exact_ccd_zero_sep(True, s_hit, e_hit, upper_bound=rgb.ExactTime(Fraction(1, 4))))
        t2 = rgb.exact_ccd_zero_sep(True, s_hit, e_hit, upper_bound=rgb.ExactTime(Fraction(1, 2)))
        self.assertIsNotNone(t2)
        self.assertEqual(t2.compare_to_fraction(Fraction(1, 4)), 0)

        # Outside triangle (u + v > 1) -> miss
        s_miss = ((0.75, 0.75, 0.25), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e_miss = ((0.75, 0.75, -0.75), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.assertIsNone(rgb.exact_ccd_zero_sep(True, s_miss, e_miss))

    def test_exact_ee_linear_hit_and_start_touch_moving_apart(self):
        # Crossing edges at t = 0.5
        s = ((0.0, 0.5, 0.5), (1.0, 0.5, 0.5), (0.5, 0.0, 0.0), (0.5, 1.0, 0.0))
        e = ((0.0, 0.5, -0.5), (1.0, 0.5, -0.5), (0.5, 0.0, 0.0), (0.5, 1.0, 0.0))
        t = rgb.exact_ccd_zero_sep(False, s, e)
        self.assertIsNotNone(t)
        self.assertEqual(t.compare_to_fraction(Fraction(1, 2)), 0)

        # Touching at t = 0 and moving strictly apart -> exact t* = 0 (even with upper_bound = 0!)
        s0 = ((0.0, 0.5, 0.0), (1.0, 0.5, 0.0), (0.5, 0.0, 0.0), (0.5, 1.0, 0.0))
        e0 = ((0.0, 0.5, 1.0), (1.0, 0.5, 1.0), (0.5, 0.0, 0.0), (0.5, 1.0, 0.0))
        t0 = rgb.exact_ccd_zero_sep(False, s0, e0)
        self.assertIsNotNone(t0)
        self.assertEqual(t0.compare_to_fraction(Fraction(0)), 0)

    def test_exact_coplanar_sliding_and_degenerate_1d_collinear(self):
        # Vertex slides inside z = 0 plane toward triangle edge x = 0 from x = -0.5 to x = 0.5 -> hits at t = 0.5
        s = ((-0.5, 0.25, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e = ((0.5, 0.25, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        t = rgb.exact_ccd_zero_sep(True, s, e)
        self.assertIsNotNone(t)
        self.assertEqual(t.compare_to_fraction(Fraction(1, 2)), 0)

        # Coplanar miss: vertex slides parallel past triangle outside y = 2
        s_cm = ((-0.5, 2.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e_cm = ((1.5, 2.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.assertIsNone(rgb.exact_ccd_zero_sep(True, s_cm, e_cm))

        # Collinear 1D segments in z=0, y=0 approaching each other -> meet at t = 0.25
        s_ee = ((-1.0, 0.0, 0.0), (-0.5, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        e_ee = ((1.0, 0.0, 0.0), (1.5, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        t_ee = rgb.exact_ccd_zero_sep(False, s_ee, e_ee)
        self.assertIsNotNone(t_ee)
        self.assertEqual(t_ee.compare_to_fraction(Fraction(1, 4)), 0)

        # Degenerate zero-length triangle vertex hit at t = 0.5
        s_deg = ((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        e_deg = ((0.0, 0.0, -1.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        t_deg = rgb.exact_ccd_zero_sep(True, s_deg, e_deg)
        self.assertIsNotNone(t_deg)
        self.assertEqual(t_deg.compare_to_fraction(Fraction(1, 2)), 0)

    def test_exact_quadratic_irrational_and_double_root_and_t1(self):
        # Double root grazing at t = 0.5: (2t - 1)^2 = 4t^2 - 4t + 1
        r_dbl = rgb._real_roots_in_unit((1, -4, 4))
        self.assertEqual(len(r_dbl), 1)
        self.assertEqual(r_dbl[0].compare_to_fraction(Fraction(1, 2)), 0)

        # Exact root at t = 1: (t - 1)^2 = 1 - 2t + t^2
        r_one = rgb._real_roots_in_unit((1, -2, 1))
        self.assertEqual(len(r_one), 1)
        self.assertEqual(r_one[0].compare_to_fraction(Fraction(1)), 0)

        # Irreducible quadratic: 2 t^2 + 2 t - 1 = 0 -> unique positive root (-1 + sqrt(3))/2 in (0, 1)
        r_irr = rgb._real_roots_in_unit((-1, 2, 2))
        self.assertEqual(len(r_irr), 1)
        self.assertFalse(r_irr[0].is_rational)
        t_val = (-1.0 + math.sqrt(3.0)) / 2.0
        self.assertAlmostEqual(r_irr[0].approx_float(), t_val, places=14)
        # Exact comparison distinguishes 1-ULP shift around irrational root
        self.assertEqual(r_irr[0].compare_to_double(math.nextafter(t_val, -math.inf)), 1)
        self.assertEqual(r_irr[0].compare_to_double(math.nextafter(t_val, math.inf)), -1)

    def test_exact_static_tri_tri_interior_piercing_without_vfee_contact(self):
        # Two static triangles piercing each other cleanly through interiors (no vertex inside triangle, no edges touching!)
        ta = ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (1.0, 2.0, 0.0))
        tb = ((1.0, 0.5, -1.0), (1.0, 0.5, 1.0), (1.0, 3.0, 0.0))
        self.assertTrue(rgb.exact_static_tri_tri_intersect(ta, tb))
        tc = ((0.0, 0.0, 1.0), (2.0, 0.0, 1.0), (1.0, 2.0, 1.0))
        self.assertFalse(rgb.exact_static_tri_tri_intersect(ta, tc))

    def test_exact_lp_and_interval_bnb_positive_separation(self):
        # Gap = 5e-4 < ms = 1e-3 -> proven Hit at t = 0
        s = ((0.25, 0.25, 5e-4), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e = ((0.25, 0.25, 5e-4), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        st_hit, tlo, thi = rgb.independent_ccd_positive_sep(True, s, e, 1e-3)
        self.assertEqual(st_hit, "hit")
        self.assertEqual(tlo, 0.0)
        self.assertEqual(thi, 0.0)

        # Gap = 2e-3 > ms = 1e-3 -> proven Miss
        s2 = ((0.25, 0.25, 2e-3), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e2 = ((0.25, 0.25, 2e-3), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        st_miss, _, _ = rgb.independent_ccd_positive_sep(True, s2, e2, 1e-3)
        self.assertEqual(st_miss, "miss")

        # Approaching from z = 0.501 to z = -0.499 -> exact binary64 crossing at t_ex ≈ 0.5
        s3 = ((0.25, 0.25, 0.501), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e3 = ((0.25, 0.25, -0.499), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        t_ex = float(
            (Fraction.from_float(0.501) - Fraction.from_float(1e-3))
            / (Fraction.from_float(0.501) - Fraction.from_float(-0.499))
        )
        st3, tlo3, thi3 = rgb.independent_ccd_positive_sep(True, s3, e3, 1e-3)
        self.assertEqual(st3, "hit")
        self.assertLessEqual(tlo3, t_ex)
        self.assertGreaterEqual(thi3, t_ex)
        self.assertLessEqual(thi3 - tlo3, 1e-6)

        # Moving near-miss (passes outside triangle at x = -0.002 -> closest L_inf = 0.002 > 1e-3)
        s4m = ((-0.002, 0.25, 0.5), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e4m = ((-0.002, 0.25, -0.5), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.assertEqual(rgb.independent_ccd_positive_sep(True, s4m, e4m, 1e-3)[0], "miss")

        # Budget exhaustion on uncertified crossing returns uncertain (never silently miss!)
        s4 = ((0.25, 0.25, 0.5), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e4 = ((0.25, 0.25, -0.1), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        st_unc, _, _ = rgb.independent_ccd_positive_sep(True, s4, e4, 1e-3, max_boxes=1)
        self.assertEqual(st_unc, "uncertain")

    def test_check_g3_holds_and_check_sweep_contacts_g3(self):
        # Gap = 1e-6: holds when tol=2e-6, fails when tol=1e-7
        s = ((0.25, 0.25, 1e-6), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e = ((0.25, 0.25, 1e-6), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.assertTrue(rgb.check_g3_holds(True, s, e, 0.5, 0.0, 2e-6, 0.0)[0])
        self.assertFalse(rgb.check_g3_holds(True, s, e, 0.5, 0.0, 1e-7, 0.0)[0])
        self.assertFalse(rgb.check_g3_holds(True, s, e, math.nan, 0.0, 2e-6, 0.0)[0])
        self.assertFalse(rgb.check_g3_holds(True, s, e, 1.5, 0.0, 2e-6, 0.0)[0])

        # Sweep-level check_sweep_contacts_g3: must match EarliestNearContactTime and verify G3
        a_s = [(0.25, 0.25, 1e-6), (0.0, 0.0, 0.5)]
        b_s = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
        contact_ok = {
            "kind": "vf", "first_of_a": True, "v": 0, "tri": [0, 1, 2],
            "status": "Collision", "near_contact_time": 0.5,
            "tolerance_reached": 2e-6, "error_bound": 0.0,
        }
        contact_bad_tol = dict(contact_ok, tolerance_reached=1e-7)
        contact_wrong_time = dict(contact_ok, near_contact_time=0.75)
        self.assertTrue(rgb.check_sweep_contacts_g3(a_s, a_s, b_s, b_s, [contact_ok], 0.5, 0.0))
        self.assertFalse(rgb.check_sweep_contacts_g3(a_s, a_s, b_s, b_s, [contact_bad_tol], 0.5, 0.0))
        self.assertFalse(rgb.check_sweep_contacts_g3(a_s, a_s, b_s, b_s, [contact_wrong_time], 0.5, 0.0))
        self.assertFalse(rgb.check_sweep_contacts_g3(a_s, a_s, b_s, b_s, [], 0.5, 0.0))

    def test_conservative_verdict_all_branches(self):
        t_q = rgb.ExactTime(Fraction(1, 4))
        # Uncertain judge never counts as right
        self.assertEqual(rgb.classify_conservative_verdict("uncertain", None, "NoCollision", math.inf, math.inf, False)[0], "judge_uncertain")
        # InvalidInput -> refused
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "InvalidInput", math.inf, math.inf, False)[0], "refused")
        self.assertEqual(rgb.classify_conservative_verdict("miss", None, "InvalidInput", math.inf, math.inf, False)[0], "refused")
        # Hit -> NoCollision = missed_hit
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "NoCollision", math.inf, math.inf, False)[0], "missed_hit")
        # Hit -> IterationLimit: valid G2 lower bound -> refused; late or non-finite or out-of-range -> wrong_toi
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "IterationLimit", 0.25, math.inf, False)[0], "refused")
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "IterationLimit", 0.25001, math.inf, False)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "IterationLimit", -0.01, math.inf, False)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "IterationLimit", math.inf, math.inf, False)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", None, "IterationLimit", 0.26, math.inf, False, t_star_bracket=(0.24, 0.25))[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", None, "IterationLimit", 0.24, math.inf, False, t_star_bracket=(0.24, 0.25))[0], "refused")
        # Hit -> unexpected status -> crash
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "BogusStatus", 0.25, 0.25, True)[0], "crash")
        # Hit -> non-finite or out-of-range TOI / NCT -> wrong_toi (including t*=0 toi<0 and t*=1 nct>1)
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", math.nan, 0.25, True)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", rgb.EXACT_ZERO, "Collision", -1e-6, 0.0, True)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", rgb.EXACT_ONE, "Collision", 1.0, 1.0 + 1e-6, True)[0], "wrong_toi")
        # Hit -> strictly late TOI (even 1 ULP) = wrong_toi
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", math.nextafter(0.25, math.inf), math.nextafter(0.25, math.inf), True)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", None, "Collision", 0.2501, 0.2501, True, t_star_bracket=(0.24, 0.25))[0], "wrong_toi")
        # Hit -> NearContactTime < TOI or G3 violation at NearContactTime -> wrong_toi
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", 0.25, 0.24999, True)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", 0.25, 0.25, False)[0], "wrong_toi")
        # Hit -> valid TOI = right (including MinSeparation > 0 slab where NCT > t* but G3 holds and t* - TOI <= 1e-4)
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", 0.25, 0.25, True)[0], "right")
        self.assertEqual(rgb.classify_conservative_verdict("hit", None, "Collision", 0.24999, 0.254, True, t_star_bracket=(0.25, 0.2500001))[0], "right")
        # Hit -> early conservative G3-near contact within band = right; without G3 or with wide NCT-TOI = wrong_toi
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", 0.20, 0.20, True)[0], "right")
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", 0.20, 0.20, False)[0], "wrong_toi")
        self.assertEqual(rgb.classify_conservative_verdict("hit", t_q, "Collision", 0.0, 0.25, True)[0], "wrong_toi")
        # Miss -> NoCollision = right, IterationLimit = refused, Collision with/without G3, unknown = crash
        self.assertEqual(rgb.classify_conservative_verdict("miss", None, "NoCollision", math.inf, math.inf, False)[0], "right")
        self.assertEqual(rgb.classify_conservative_verdict("miss", None, "IterationLimit", 0.5, math.inf, False)[0], "refused")
        self.assertEqual(rgb.classify_conservative_verdict("miss", None, "Collision", 0.5, 0.5, True)[0], "false_hit_within_g3")
        self.assertEqual(rgb.classify_conservative_verdict("miss", None, "Collision", 0.5, 0.5, False)[0], "false_hit")
        self.assertEqual(rgb.classify_conservative_verdict("miss", None, "BogusStatus", 0.5, 0.5, False)[0], "crash")

    def test_exact_verdict_all_branches(self):
        t_q = rgb.ExactTime(Fraction(1, 4))
        self.assertEqual(rgb.classify_exact_verdict("uncertain", None, "NoCollision", math.inf, math.inf)[0], "judge_uncertain")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "InvalidInput", math.inf, math.inf)[0], "refused")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "IterationLimit", 0.25, 0.25)[0], "refused")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "NoCollision", math.inf, math.inf)[0], "missed_hit")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "BogusStatus", 0.25, 0.25)[0], "crash")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", math.nan, 0.25)[0], "wrong_toi")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", -0.1, 0.25)[0], "wrong_toi")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", 0.25, 1.1)[0], "wrong_toi")
        # TimeLo > t* or TimeHi < t* (even by 1 ULP) -> wrong_toi
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", math.nextafter(0.25, math.inf), math.nextafter(0.25, math.inf))[0], "wrong_toi")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", math.nextafter(0.25, -math.inf), math.nextafter(0.25, -math.inf))[0], "wrong_toi")
        # Bracket > 2 ULP -> wrong_toi; <= 2 ULP enclosing t* -> right
        u = math.ulp(0.25)
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", 0.25 - u, 0.25 + u)[0], "right")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", 0.25 - 2 * u, 0.25 + 2 * u)[0], "wrong_toi")
        self.assertEqual(rgb.classify_exact_verdict("hit", t_q, "Collision", 0.25, 0.25)[0], "right")
        # Miss -> NoCollision = right, Collision = false_hit, unknown = crash
        self.assertEqual(rgb.classify_exact_verdict("miss", None, "NoCollision", math.inf, math.inf)[0], "right")
        self.assertEqual(rgb.classify_exact_verdict("miss", None, "Collision", 0.5, 0.5)[0], "false_hit")
        self.assertEqual(rgb.classify_exact_verdict("miss", None, "BogusStatus", 0.5, 0.5)[0], "crash")

    def test_provenance_dirty_guard_and_mixed_hash_rejection(self):
        prov = rgb.collect_provenance()
        self.assertEqual(len(prov["harness_sha256"]), 64)
        self.assertEqual(len(prov["driver_sha256"]), 64)
        self.assertEqual(len(prov["judge_cpp_sha256"]), 64)
        self.assertTrue(bool(prov["library_commit"]))

        # Dirty git tree must be refused unless --allow-dirty is set
        fake_args = argparse.Namespace(
            data_dir="/nonexistent", split="pilot", limit=None,
            skip_selfcheck=True, allow_dirty=False, verbose=False,
            do_sweeps=True, do_queries=False,
        )
        dirty_prov = dict(prov, commit="abc123-dirty")
        with mock.patch.object(rgb, "HAS_JUDGE_DEPS", True), mock.patch.object(rgb, "collect_provenance", return_value=dirty_prov):
            with self.assertRaises(RuntimeError):
                rgb.cmd_run(fake_args)

        # _dedup_jsonl must reject mixed provenance (including library_dll_sha256) and missing keys
        with tempfile.TemporaryDirectory() as tmp:
            log = os.path.join(tmp, "sweeps.jsonl")
            base = {
                "commit": "aaa", "library_commit": "bbb",
                "harness_sha256": "h1", "driver_sha256": "d1",
                "judge_cpp_sha256": "j1", "library_dll_sha256": "dll1",
                "idx": 0, "motion": "clear_hit", "conservative_verdict": "right", "exact_verdict": "right",
            }
            with open(log, "w", encoding="utf-8") as f:
                f.write(json.dumps(base) + "\n")
                f.write(json.dumps(dict(base, idx=1, harness_sha256="h2")) + "\n")
            with self.assertRaises(ValueError):
                rgb._dedup_jsonl(log, lambda r: (r["idx"], r["motion"]))
            rows, p_mix = rgb._dedup_jsonl(log, lambda r: (r["idx"], r["motion"]), allow_mixed_commits=True)
            self.assertEqual(len(rows), 2)
            self.assertEqual(p_mix["harness_sha256"], ["h1", "h2"])

            # Mixed library_dll_sha256 must also raise ValueError
            log_dll = os.path.join(tmp, "sweeps_dll.jsonl")
            with open(log_dll, "w", encoding="utf-8") as f:
                f.write(json.dumps(base) + "\n")
                f.write(json.dumps(dict(base, idx=1, library_dll_sha256="dll2")) + "\n")
            with self.assertRaises(ValueError):
                rgb._dedup_jsonl(log_dll, lambda r: (r["idx"], r["motion"]))

            # Missing/empty provenance key must raise ValueError
            log_miss = os.path.join(tmp, "sweeps_miss.jsonl")
            no_dll = dict(base)
            del no_dll["library_dll_sha256"]
            with open(log_miss, "w", encoding="utf-8") as f:
                f.write(json.dumps(base) + "\n")
                f.write(json.dumps(dict(no_dll, idx=1)) + "\n")
            with self.assertRaises(ValueError):
                rgb._dedup_jsonl(log_miss, lambda r: (r["idx"], r["motion"]))

        # is_git_dirty fails closed (True) if git invocation raises
        with mock.patch.object(rgb.subprocess, "check_output", side_effect=OSError("git missing")):
            self.assertTrue(rgb.is_git_dirty())

    def test_positive_sep_wide_bracket_and_time_tol_zero(self):
        # time_tol=0.0 must never return t_lo > t* (true t* = 0.5 for z = 0.501 -> -0.499, ms = 1e-3)
        s = ((0.25, 0.25, 0.501), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        e = ((0.25, 0.25, -0.499), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        st, tlo, thi = rgb.independent_ccd_positive_sep(True, s, e, 1e-3, time_tol=0.0)
        self.assertEqual(st, "hit")
        self.assertLessEqual(tlo, 0.5)
        self.assertGreaterEqual(thi, 0.5)

        # Wide unconverged bracket [0.0, 1.0] must NEVER certify "right", while still catching definite errors
        self.assertEqual(
            rgb.classify_conservative_verdict("hit", None, "Collision", 0.999, 0.999, True, t_star_bracket=(0.0, 1.0))[0],
            "judge_uncertain",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("hit", None, "Collision", 0.0, 1.0, True, t_star_bracket=(0.0, 1.0))[0],
            "judge_uncertain",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("hit", None, "NoCollision", math.inf, math.inf, False, t_star_bracket=(0.0, 1.0))[0],
            "missed_hit",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("hit", None, "Collision", 0.8, 0.8, True, t_star_bracket=(0.0, 0.5))[0],
            "wrong_toi",
        )
        # Missing/malformed bracket fails closed as judge_crash
        self.assertEqual(
            rgb.classify_conservative_verdict("hit", None, "Collision", 0.5, 0.5, True, t_star_bracket=None)[0],
            "judge_crash",
        )

    def test_verdict_fail_closed_and_miss_collision_toi_check(self):
        # Unexpected true_state must fail closed as judge_crash, never fall through to "miss" -> "right"
        for bad_state in ("judge_timeout", None, "unknown_state"):
            self.assertEqual(
                rgb.classify_conservative_verdict(bad_state, None, "NoCollision", math.inf, math.inf, False)[0],
                "judge_crash",
            )
            self.assertEqual(
                rgb.classify_exact_verdict(bad_state, None, "NoCollision", math.inf, math.inf)[0],
                "judge_crash",
            )

        # miss + Collision with invalid TOI/NCT must be false_hit even if g3_ok=True
        self.assertEqual(
            rgb.classify_conservative_verdict("miss", None, "Collision", math.nan, 0.5, True)[0],
            "false_hit",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("miss", None, "Collision", -1e-6, 0.5, True)[0],
            "false_hit",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("miss", None, "Collision", 0.6, 0.5, True)[0],
            "false_hit",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("miss", None, "Collision", 0.5, 1.0 + 1e-6, True)[0],
            "false_hit",
        )
        self.assertEqual(
            rgb.classify_conservative_verdict("miss", None, "Collision", 0.5, 0.5, True)[0],
            "false_hit_within_g3",
        )

    def test_cli_disallows_abbrev_and_mutually_exclusive_flags(self):
        # Abbreviated --sweeps / --queries (which silently cancelled out under allow_abbrev=True) must fail
        with self.assertRaises(SystemExit) as cm:
            rgb.main(["run", "--data-dir", "/nonexistent", "--split", "main", "--sweeps", "--queries"])
        self.assertEqual(cm.exception.code, 2)
        with self.assertRaises(SystemExit) as cm2:
            rgb.main(["run", "--data-dir", "/nonexistent", "--split", "main", "--sweeps-only", "--queries-only"])
        self.assertEqual(cm2.exception.code, 2)
        with self.assertRaises(SystemExit) as cm3:
            rgb.main(["summary", "--data", "/nonexistent", "--split", "main"])
        self.assertEqual(cm3.exception.code, 2)

    def test_binary_g3cd_validation_and_resume_skip_missing_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = os.path.join(tmp, "bad.g3cd")
            with open(bad, "wb") as f:
                f.write(b"NOPE" + b"\x00" * 60)
            with self.assertRaises(ValueError):
                rgb.read_g3cd(bad)

            trunc = os.path.join(tmp, "trunc.g3cd")
            with open(trunc, "wb") as f:
                f.write(struct.pack("<4sI7Q", b"G3CD", 2, 1, 0, 0, 0, 1, 0, 0))
            with self.assertRaises(ValueError):
                rgb.read_g3cd(trunc)

            bad_bucket = os.path.join(tmp, "bad_bucket.g3cd")
            with open(bad_bucket, "wb") as f:
                f.write(struct.pack("<4sI7Q", b"G3CD", 2, 1, 0, 0, 0, 1, 0, 0))
                f.write(struct.pack("<3i", 0, 0, 64))  # out of [0, 63]
            with self.assertRaises(ValueError):
                rgb.read_g3cd(bad_bucket)

            self.assertEqual(rgb._max_substep_for_exact_time(rgb.EXACT_ZERO), -1)
            self.assertEqual(rgb._max_substep_for_exact_time(rgb.ExactTime(Fraction(1, 64))), 0)
            self.assertEqual(rgb._max_substep_for_exact_time(rgb.ExactTime(Fraction(3, 8))), 23)
            self.assertEqual(rgb._max_substep_for_exact_time(rgb.ExactTime(Fraction(3, 8) + Fraction(1, 1024))), 24)

            log = os.path.join(tmp, "log.jsonl")
            with open(log, "w", encoding="utf-8") as f:
                f.write(json.dumps({"idx": 1, "motion": "clear_hit", "conservative_verdict": "missing_input"}) + "\n")
                f.write(json.dumps({"idx": 2, "motion": "clear_hit", "conservative_verdict": "right"}) + "\n")
                f.write(json.dumps({"idx": 3, "motion": "clear_hit", "queries": [{"c_verdict": "missing_input"}]}) + "\n")
            done = rgb._load_done_keys(log, lambda r: (r["idx"], r["motion"]))
            self.assertNotIn((1, "clear_hit"), done)
            self.assertIn((2, "clear_hit"), done)
            self.assertNotIn((3, "clear_hit"), done)

    def test_cmd_plan_preserves_raw_paths_from_dict_file_list(self):
        with tempfile.TemporaryDirectory() as tmp:
            meta = os.path.join(tmp, "geometry_data.csv")
            raw_map = {}
            with open(meta, "w", encoding="utf-8", newline="") as f:
                f.write("file_id,num_faces\n")
                for i in range(1, rgb.TOTAL_PAIRS * 2 + 10):
                    fid = str(10000 + i)
                    f.write(f"{fid},100\n")
                    raw_map[fid] = f"raw_meshes/{fid}.stl"
            with mock.patch.object(rgb, "load_thingi_metadata", return_value=(raw_map, meta)):
                rgb.cmd_plan(argparse.Namespace(data_dir=tmp))
            plan = rgb.load_plan(tmp)
            self.assertEqual(len(plan), rgb.TOTAL_PAIRS)
            self.assertTrue(all(r["raw_a"].startswith("raw_meshes/") and r["raw_a"].endswith(".stl") for r in plan))
            self.assertTrue(all(r["raw_b"].startswith("raw_meshes/") and r["raw_b"].endswith(".stl") for r in plan))


@unittest.skipUnless(rgb.HAS_SYMPY, "requires sympy for degree-3 algebraic root isolation")
class SympyCubicTests(unittest.TestCase):
    def test_exact_irreducible_cubic_root_isolation(self):
        cub_s = ((0.25, 0.125, 0.375), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        cub_e = ((0.25, 0.125, -0.625), (0.0, 0.0, 0.0), (1.0, 1.0, 0.0), (1.0, 1.0, 1.0))
        t_cub = rgb.exact_ccd_zero_sep(True, cub_s, cub_e)
        self.assertIsNotNone(t_cub)
        self.assertFalse(t_cub.is_rational)
        self.assertEqual(t_cub.poly, (3, -9, -1, 8))
        tf = t_cub.approx_float()
        self.assertAlmostEqual(8 * tf ** 3 - tf ** 2 - 9 * tf + 3, 0.0, places=12)
        self.assertTrue(0.3 < tf < 0.4)


@unittest.skipUnless(
    rgb.HAS_JUDGE_DEPS and os.path.exists(rgb.TOOL) and os.path.exists(rgb.JUDGE_BIN),
    "requires numpy, scipy, sympy and compiled CollisionThingi + judge_ccd binaries",
)
class FullSelfCheckTests(unittest.TestCase):
    def test_full_selfcheck_2_canaries_10_planted_errors(self):
        checks = rgb.run_selfcheck(verbose=False)
        self.assertEqual(len(checks), 12)

    def test_judge_cpp_subnormal_normal_never_falsely_prunes_hit(self):
        # Tiny triangle of side 1e-156 -> cross product has magnitude 1e-312 (subnormal!).
        # Moving vertex passes from +1e150 through (2.5e-157, 2.5e-157, 0) at t = 0.5 to -1e150.
        # Before frexp/ldexp rescaling, (128*eps*n1)*m_pair underflowed to 0.
        import numpy as np
        s_scale = 1e-156
        a_s = np.array([[0.25 * s_scale, 0.25 * s_scale, 1e150], [0.0, 0.0, 1e150], [1.0, 0.0, 1e150]], dtype=np.float64)
        a_e = np.array([[0.25 * s_scale, 0.25 * s_scale, -1e150], [0.0, 0.0, -1e150], [1.0, 0.0, -1e150]], dtype=np.float64)
        a_t = np.array([[0, 1, 2]], dtype=np.int32)
        a_edges = np.array([[0, 1], [1, 2], [2, 0]], dtype=np.int32)
        b_s = np.array([[0.0, 0.0, 0.0], [s_scale, 0.0, 0.0], [0.0, s_scale, 0.0]], dtype=np.float64)
        b_e = b_s.copy()
        b_t = np.array([[0, 1, 2]], dtype=np.int32)
        b_edges = np.array([[0, 1], [1, 2], [2, 0]], dtype=np.int32)
        with tempfile.TemporaryDirectory() as tmp:
            g3cc = os.path.join(tmp, "subnorm.g3cc")
            rgb.write_g3cc(g3cc, a_s, a_e, a_t, a_edges, b_s, b_e, b_t, b_edges)
            cands = rgb.run_judge_candidates(g3cc, pad=0.0, no_prefilter=False, do_static=True, timeout_s=15.0)
            vf_a_pairs = {(int(r[0]), int(r[1])) for r in cands["vf_a"]}
            self.assertIn((0, 0), vf_a_pairs)

    def test_judge_sweep_exact_ee_only_and_b_vertex_into_a_face_bvh_vs_bruteforce(self):
        # Kills J2 (dropping EE stream) and J3 (dropping B-vertex/A-triangle stream) through judge_sweep_exact.
        import numpy as np

        with tempfile.TemporaryDirectory() as tmp:
            # 1. Pure EE-only contact at exact t* = 1/2 (zero VF contacts on either mesh):
            #    Mesh A edge (0,0.5,0.5-t)-(1,0.5,0.5-t) crosses Mesh B edge (0.5,0,0)-(0.5,1,0) at (0.5,0.5,0).
            a_s = np.array([[0.0, 0.5, 0.5], [1.0, 0.5, 0.5], [0.5, 0.5, 1.5]], dtype=np.float64)
            a_e = np.array([[0.0, 0.5, -0.5], [1.0, 0.5, -0.5], [0.5, 0.5, 0.5]], dtype=np.float64)
            b_s = np.array([[0.5, 0.0, 0.0], [0.5, 1.0, 0.0], [0.5, 0.5, -1.0]], dtype=np.float64)
            b_e = b_s.copy()
            tris = np.array([[0, 1, 2]], dtype=np.int32)
            edges = np.array([[0, 1], [1, 2], [2, 0]], dtype=np.int32)
            g_ee = os.path.join(tmp, "ee_only.g3cc")
            rgb.write_g3cc(g_ee, a_s, a_e, tris, edges, b_s, b_e, tris, edges)

            j_ee_bvh = rgb.judge_sweep_exact(g_ee, a_s, a_e, tris, edges, b_s, b_e, tris, edges, brute_force=False, timeout_s=20.0)
            j_ee_bf = rgb.judge_sweep_exact(g_ee, a_s, a_e, tris, edges, b_s, b_e, tris, edges, brute_force=True, timeout_s=20.0)
            for j in (j_ee_bvh, j_ee_bf):
                self.assertEqual(j["true_state"], "hit")
                self.assertEqual(j["t_star"].compare_to_fraction(Fraction(1, 2)), 0)
                self.assertEqual(j["best_pair"][0], "ee")

            # 2. Pure B-vertex-into-A-face contact at exact t* = 1/2 (zero A-vertex/B-face and zero EE contacts):
            #    Static large triangle A in z=0; moving triangle B apex (1,1,0.5-t) pierces interior of A at (1,1,0).
            a2_s = np.array([[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 4.0, 0.0]], dtype=np.float64)
            a2_e = a2_s.copy()
            b2_s = np.array([[1.0, 1.0, 0.5], [0.9, 1.0, 2.0], [1.1, 1.0, 2.0]], dtype=np.float64)
            b2_e = np.array([[1.0, 1.0, -0.5], [0.9, 1.0, 1.0], [1.1, 1.0, 1.0]], dtype=np.float64)
            g_vfb = os.path.join(tmp, "vfb_only.g3cc")
            rgb.write_g3cc(g_vfb, a2_s, a2_e, tris, edges, b2_s, b2_e, tris, edges)

            j_vfb_bvh = rgb.judge_sweep_exact(g_vfb, a2_s, a2_e, tris, edges, b2_s, b2_e, tris, edges, brute_force=False, timeout_s=20.0)
            j_vfb_bf = rgb.judge_sweep_exact(g_vfb, a2_s, a2_e, tris, edges, b2_s, b2_e, tris, edges, brute_force=True, timeout_s=20.0)
            for j in (j_vfb_bvh, j_vfb_bf):
                self.assertEqual(j["true_state"], "hit")
                self.assertEqual(j["t_star"].compare_to_fraction(Fraction(1, 2)), 0)
                self.assertEqual(j["best_pair"][:2], ("vf", False))

    def test_judge_sweep_exact_dyadic_boundary_rounding_bounds(self):
        # Exact VF hit at dyadic boundary t* = 1/16 where IEEE-754 fl(0.9375*x0 + 0.0625*x1) rounds
        # +1 ULP above x_star while fl(0.9375*z0 + 0.0625*z1) rounds -1 ULP below z_star.
        # Kills J5 (SAT rounding tolerance = 0) and J6 (outward time-box margin = 0) in judge_ccd.cpp.
        import numpy as np

        x0, x1, x_star = -11.999999999999996, 196.0, 1.0000000000000033
        z0, z1, z_star = -5.999999999999989, 106.00000000000001, 1.0000000000000109
        self.assertEqual(Fraction(15, 16) * Fraction.from_float(x0) + Fraction(1, 16) * Fraction.from_float(x1), Fraction.from_float(x_star))
        self.assertEqual(Fraction(15, 16) * Fraction.from_float(z0) + Fraction(1, 16) * Fraction.from_float(z1), Fraction.from_float(z_star))
        self.assertGreater(0.9375 * x0 + 0.0625 * x1, x_star)
        self.assertLess(0.9375 * z0 + 0.0625 * z1, z_star)

        # Moving vertex 0 of A hits static thin vertical-ribbon triangle B lying along x = x_star, z = z_star at t* = 1/16.
        # Keep vertices 1,2 of A at x >= x0 and z <= z0 - 20 so neither edges nor other vertices bridge k=0/k=1.
        a_s = np.array([[x0, 0.5, z0], [x0 + 1.0, 0.5, z0 - 20.0], [x0 + 1.0, 1.5, z0 - 20.0]], dtype=np.float64)
        a_e = np.array([[x1, 0.5, z1], [x1 + 1.0, 0.5, z1 - 20.0], [x1 + 1.0, 1.5, z1 - 20.0]], dtype=np.float64)
        b_s = np.array([[x_star, 0.0, z_star], [x_star, 1.0, z_star], [x_star, 0.5, z_star]], dtype=np.float64)
        b_e = b_s.copy()
        tris = np.array([[0, 1, 2]], dtype=np.int32)
        edges = np.array([[0, 1], [1, 2], [2, 0]], dtype=np.int32)

        with tempfile.TemporaryDirectory() as tmp:
            g_bnd = os.path.join(tmp, "dyadic_bnd.g3cc")
            rgb.write_g3cc(g_bnd, a_s, a_e, tris, edges, b_s, b_e, tris, edges)
            j_bvh = rgb.judge_sweep_exact(g_bnd, a_s, a_e, tris, edges, b_s, b_e, tris, edges, brute_force=False, timeout_s=20.0)
            j_bf = rgb.judge_sweep_exact(g_bnd, a_s, a_e, tris, edges, b_s, b_e, tris, edges, brute_force=True, timeout_s=20.0)
            for j in (j_bvh, j_bf):
                self.assertEqual(j["true_state"], "hit")
                self.assertEqual(j["t_star"].compare_to_fraction(Fraction(1, 16)), 0)


if __name__ == "__main__":
    unittest.main()
