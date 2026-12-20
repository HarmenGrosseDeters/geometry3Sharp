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
import ob_tools
HAVE_DRIVER = os.path.exists(ob_tools.DRIVER)       # (the dotnet driver MeshOffsetThingi, built: its --selfint is the library's exact test)

def merge(a, b):
    return np.vstack([a[0], b[0]]), np.vstack([a[1], b[1] + len(a[0])])

@unittest.skipUnless(HAVE_DRIVER, "MeshOffsetThingi is not built")
class Checker(unittest.TestCase):
    def test_cube_is_closed_without_intersections(self):
        V, F = oc.cube()
        self.assertEqual(ck.edges_closed(F)[0], True)
        self.assertEqual(ck.self_intersections(V, F)[0], 0)

    def test_open_mesh_is_detected(self):
        V, F = oc.cube()
        self.assertFalse(ck.edges_closed(F[1:])[0])

    def test_flipped_triangle_is_detected(self):
        V, F = oc.cube(); G = F.copy(); G[0] = G[0][::-1]
        self.assertFalse(ck.edges_closed(G)[0])

    def test_interpenetrating_cubes_intersect(self):
        a = oc.cube(); b = oc.cube(); b = (b[0] + 0.5, b[1])
        V, F = merge(a, b)
        self.assertGreater(ck.self_intersections(V, F)[0], 0)

    def test_separate_cubes_do_not_intersect(self):
        a = oc.cube(); b = (oc.cube()[0] + 2.0, oc.cube()[1])
        V, F = merge(a, b)
        self.assertEqual(ck.self_intersections(V, F)[0], 0)

    def test_nested_cube_does_not_intersect(self):
        a = oc.cube(); b = (oc.cube()[0] * 0.4 + 0.3, oc.cube()[1])
        V, F = merge(a, b)
        self.assertEqual(ck.self_intersections(V, F)[0], 0)

    def test_sphere_has_no_intersections(self):
        V, F = oc.sphere(0.5, 24)
        self.assertEqual(ck.self_intersections(V, F)[0], 0)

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

    def test_triangles_sharing_a_vertex_that_intersect_beyond_it(self):
        # T1 in the plane z = 0 with the corner a; T2 shares a, has one vertex above and one below the plane, so it crosses the plane in a segment from a through T1: a hit that
        # a test skipping pairs with a shared vertex misses
        V = np.array([[0, 0, 0], [2, 0, 0], [0, 2, 0], [1, 0.5, 1], [1, 0.5, -1]], dtype=float)
        hit = ck.self_intersections(V, np.array([[0, 1, 2], [0, 3, 4]]))
        self.assertEqual(hit[0], 1)

    def test_triangles_sharing_a_vertex_that_only_touch_there(self):
        # the same T2 turned so that the segment in the plane z = 0 leaves T1 (it points to x < 0): only the shared vertex touches
        V = np.array([[0, 0, 0], [2, 0, 0], [0, 2, 0], [-1, -0.5, 1], [-1, -0.5, -1]], dtype=float)
        self.assertEqual(ck.self_intersections(V, np.array([[0, 1, 2], [0, 3, 4]]))[0], 0)

    def test_near_miss_at_a_shared_vertex(self):
        # T2 crosses the plane z = 0 at a segment that runs alongside T1's edge at a distance of 1e-6: no intersection
        V = np.array([[0, 0, 0], [2, 0, 0], [0, 2, 0], [1, -1e-6, 1], [1, -1e-6, -1]], dtype=float)
        self.assertEqual(ck.self_intersections(V, np.array([[0, 1, 2], [0, 3, 4]]))[0], 0)

    @unittest.skipUnless(HAVE_IGL, "libigl not installed")
    def test_coverage_finds_a_lost_part_that_the_distance_field_does_not_see(self):
        # input: two spheres far apart; an "offset" that is only the big sphere's offset is perfect for the distance measure at its own samples, the other sphere is missing
        A = oc.sphere(0.4, 24); B = oc.sphere(0.4, 24, center=(3.5, 0.5, 0.5))
        V0, F0 = merge(A, B)
        keep = oc.sphere(0.5, 24)
        r = ck.check(*keep, V0, F0, 0.1)
        self.assertLess(r["dev_max_over_d"], 0.1)
        self.assertGreater(r["cov_max_over_d"], 10)
        self.assertFalse(r["ok2"])
        full = merge(oc.sphere(0.5, 24), oc.sphere(0.5, 24, center=(3.5, 0.5, 0.5)))
        r = ck.check(*full, V0, F0, 0.1)
        self.assertTrue(r["ok2"], r)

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
