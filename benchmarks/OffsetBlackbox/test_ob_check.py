"""Tests of the shared checker on procedural meshes (no data). Needs numpy; the deviation tests need the libigl package (skipped without it)."""
import os, sys, unittest
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ob_common as oc, ob_check as ck
try:
    import igl  # noqa: F401
    HAVE_IGL = True
except Exception:
    HAVE_IGL = False

def merge(a, b):
    return np.vstack([a[0], b[0]]), np.vstack([a[1], b[1] + len(a[0])])

class Checker(unittest.TestCase):
    def test_cube_is_closed_without_intersections(self):
        V, F = oc.cube()
        self.assertEqual(ck.edges_closed(F)[0], True)
        self.assertEqual(ck.self_intersections(V, F), 0)

    def test_open_mesh_is_detected(self):
        V, F = oc.cube()
        self.assertFalse(ck.edges_closed(F[1:])[0])

    def test_flipped_triangle_is_detected(self):
        V, F = oc.cube(); G = F.copy(); G[0] = G[0][::-1]
        self.assertFalse(ck.edges_closed(G)[0])

    def test_interpenetrating_cubes_intersect(self):
        a = oc.cube(); b = oc.cube(); b = (b[0] + 0.5, b[1])
        V, F = merge(a, b)
        self.assertGreater(ck.self_intersections(V, F), 0)

    def test_separate_cubes_do_not_intersect(self):
        a = oc.cube(); b = (oc.cube()[0] + 2.0, oc.cube()[1])
        V, F = merge(a, b)
        self.assertEqual(ck.self_intersections(V, F), 0)

    def test_nested_cube_does_not_intersect(self):
        a = oc.cube(); b = (oc.cube()[0] * 0.4 + 0.3, oc.cube()[1])
        V, F = merge(a, b)
        self.assertEqual(ck.self_intersections(V, F), 0)

    def test_sphere_has_no_intersections(self):
        V, F = oc.sphere(0.5, 24)
        self.assertEqual(ck.self_intersections(V, F), 0)

    def test_broad_phase_equals_all_pairs(self):
        rng = np.random.default_rng(1)
        V = rng.random((60, 3)); F = rng.integers(0, 60, (40, 3))
        F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
        T = V[F]; n = len(F); brute = 0
        for i in range(n):
            for j in range(i + 1, n):
                if set(F[i]) & set(F[j]):
                    continue
                brute += int(not ck._separated(T[i:i + 1], T[j:j + 1])[0])
        self.assertGreater(brute, 0)
        self.assertEqual(ck.self_intersections(V, F), brute)

    def test_two_triangles_known_cases(self):
        A = np.array([[[0, 0, 0], [1, 0, 0], [0, 1, 0]]], dtype=float)
        cross = np.array([[[0.2, 0.2, -1], [0.2, 0.2, 1], [0.8, 0.8, 0]]], dtype=float)       # pierces A
        far = A + np.array([0, 0, 0.5])                                                       # parallel, apart
        coplanar_overlap = A + np.array([0.1, 0.1, 0])
        coplanar_apart = A + np.array([3, 0, 0])
        self.assertFalse(ck._separated(A, cross)[0])
        self.assertTrue(ck._separated(A, far)[0])
        self.assertFalse(ck._separated(A, coplanar_overlap)[0])
        self.assertTrue(ck._separated(A, coplanar_apart)[0])

    @unittest.skipUnless(HAVE_IGL, "libigl not installed")
    def test_deviation_of_a_sphere_offset(self):
        V0, F0 = oc.sphere(0.4, 32)
        d = 0.1
        good = oc.sphere(0.5, 32); bad = oc.sphere(0.6, 32)
        r = ck.check(*good, V0, F0, d)
        self.assertLess(r["dev_max_over_d"], 0.05); self.assertTrue(r["ok"])
        r = ck.check(*bad, V0, F0, d)
        self.assertGreater(r["dev_max_over_d"], 0.9); self.assertFalse(r["within"]); self.assertEqual(r["share_above_tol"], 1.0)

    @unittest.skipUnless(HAVE_IGL, "libigl not installed")
    def test_inward_offset_sign(self):
        V0, F0 = oc.sphere(0.4, 32)
        r = ck.check(*oc.sphere(0.3, 32), V0, F0, -0.1)
        self.assertTrue(r["ok"], r)
        r = ck.check(*oc.sphere(0.5, 32), V0, F0, -0.1)          # at +d where -d is asked: |+0.1 - (-0.1)| / 0.1 = 2
        self.assertGreater(r["dev_max_over_d"], 1.9)

    @unittest.skipUnless(HAVE_IGL, "libigl not installed")
    def test_cube_offset_corners_are_judged_against_the_distance_field(self):
        V0, F0 = oc.cube()
        d = 0.1
        # the offset of a cube by the distance field is the rounded box; a mitered box is farther than d from the cube at its corners
        Vm, Fm = oc.cube(1.2); Vm = Vm - 0.1
        r = ck.check(Vm, Fm, V0, F0, d)
        self.assertFalse(r["within"])                  # (the corner of the mitered box is at sqrt(3) d)
        self.assertGreater(r["dev_max_over_d"], 0.5)

    def test_roundtrip_g3m1_and_stl(self):
        import tempfile
        V, F = oc.sphere(0.5, 8)
        with tempfile.TemporaryDirectory() as d:
            oc.write_g3m1(os.path.join(d, "a.bin"), V, F); V2, F2 = oc.read_g3m1(os.path.join(d, "a.bin"))
            self.assertTrue((V == V2).all() and (F == F2).all())
            oc.write_stl(os.path.join(d, "a.stl"), V, F); V3, F3 = oc.read_stl(os.path.join(d, "a.stl"))
            self.assertEqual(len(F3), len(F)); self.assertEqual(len(V3), len(V))

if __name__ == "__main__":
    unittest.main()
