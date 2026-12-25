using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.wcB
{
    public class WindingContouringTests
    {
        // ---- brute force, independent of the library's intersection tests (the inputs are in general position) ----

        static double Orient(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            return (a - d).Dot((b - d).Cross(c - d));
        }

        static bool SegmentCrosses(Vector3d p, Vector3d q, Vector3d[] t)
        {
            if (Orient(t[0], t[1], t[2], p) * Orient(t[0], t[1], t[2], q) >= 0)
                return false;
            double r0 = Orient(p, q, t[0], t[1]), r1 = Orient(p, q, t[1], t[2]), r2 = Orient(p, q, t[2], t[0]);
            return (r0 > 0 && r1 > 0 && r2 > 0) || (r0 < 0 && r1 < 0 && r2 < 0);
        }

        static bool Cross(Vector3d[] a, Vector3d[] b)
        {
            for (int i = 0; i < 3; ++i)
                if (SegmentCrosses(a[i], a[(i + 1) % 3], b) || SegmentCrosses(b[i], b[(i + 1) % 3], a))
                    return true;
            return false;
        }

        // the triangle pairs without a common vertex that cross
        static int CrossingPairs(DMesh3 m)
        {
            List<int> tids = m.TriangleIndices().ToList();
            int n = 0;
            for (int i = 0; i < tids.Count; ++i)
                for (int j = i + 1; j < tids.Count; ++j) {
                    Index3i a = m.GetTriangle(tids[i]), b = m.GetTriangle(tids[j]);
                    bool shared = false;
                    for (int k = 0; k < 3; ++k)
                        shared |= a[k] == b.a || a[k] == b.b || a[k] == b.c;
                    if (shared)
                        continue;
                    Vector3d[] ta = { m.GetVertex(a.a), m.GetVertex(a.b), m.GetVertex(a.c) };
                    Vector3d[] tb = { m.GetVertex(b.a), m.GetVertex(b.b), m.GetVertex(b.c) };
                    if (Cross(ta, tb))
                        n++;
                }
            return n;
        }

        // ---- inputs ----

        // a box without one face (0 -z, 1 +z, 2 -y, 3 +y, 4 -x, 5 +x), oriented outward
        static void AppendOpenBox(DMesh3 m, Vector3d lo, Vector3d hi, int openFace)
        {
            int[] v = new int[8];
            for (int i = 0; i < 8; ++i)
                v[i] = m.AppendVertex(new Vector3d((i & 1) == 0 ? lo.x : hi.x, (i & 2) == 0 ? lo.y : hi.y, (i & 4) == 0 ? lo.z : hi.z));
            int[][] quads = {
                new int[] { 0, 2, 3, 1 }, new int[] { 4, 5, 7, 6 }, new int[] { 0, 1, 5, 4 },
                new int[] { 2, 6, 7, 3 }, new int[] { 0, 4, 6, 2 }, new int[] { 1, 3, 7, 5 }
            };
            for (int f = 0; f < 6; ++f) {
                if (f == openFace)
                    continue;
                int[] q = quads[f];
                m.AppendTriangle(v[q[0]], v[q[1]], v[q[2]]);
                m.AppendTriangle(v[q[0]], v[q[2]], v[q[3]]);
            }
        }

        // the walls of a cone over the bent quad (a, 0, z), (0, b, z + h), (-a, 0, z), (0, -b, z + h); the quad itself is open
        static void AppendOpenCone(DMesh3 m, double a, double b, double z, double h, double apexZ)
        {
            int[] v = {
                m.AppendVertex(new Vector3d(a, 0, z)), m.AppendVertex(new Vector3d(0, b, z + h)),
                m.AppendVertex(new Vector3d(-a, 0, z)), m.AppendVertex(new Vector3d(0, -b, z + h))
            };
            int apex = m.AppendVertex(new Vector3d(0, 0, apexZ));
            for (int i = 0; i < 4; ++i) {
                if (apexZ > z)
                    m.AppendTriangle(v[i], v[(i + 1) % 4], apex);
                else
                    m.AppendTriangle(v[(i + 1) % 4], v[i], apex);
            }
        }

        // ---- S1 ----

        // Broken promise, WindingContouring.FillSmallHolesChecked: "returns the number of intersecting pairs that involve one of them", and in the
        // loop "a pair of two changed triangles is counted once"; docs/design/DC_INTERSECTION_FREE.md: "so the count agrees with
        // MeshRepairMetrics.SelfIntersections". A pair of two changed triangles is skipped from both sides.
        // The cube [-1, 1]^3 is open at the top; a box stands through the opening without touching it and is open at its +x side. The input has no
        // crossing. The fill of the top crosses three walls of the box (8 pairs) and the fill of the box's side (2 pairs), whichever diagonals the fills take.
        [Fact]
        public void WindingContouring_FillSmallHolesChecked_PairOfTwoFillTrianglesIsNotCounted()
        {
            DMesh3 m = new DMesh3();
            AppendOpenBox(m, new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), 1);
            AppendOpenBox(m, new Vector3d(-0.31, -0.43, 0.37), new Vector3d(0.47, 0.29, 1.83), 5);
            Assert.True(CrossingPairs(m) == 0, "the input must have no crossing");
            int reported = WindingContouring.FillSmallHolesChecked(m);
            Assert.True(m.IsClosed(), "both holes must be filled");
            int expected = CrossingPairs(m);
            Assert.True(reported == expected, "intersecting pairs with a fill triangle: expected " + expected + " (brute force), actual " + reported);
        }

        // Broken promise, WindingContouring.FinishHoles: "Returns whether the contour is known to be free of self-intersections: the dual contouring's
        // verdict, and no intersection added by the fill". This is the flag that MeshWindingNumberSolidify and MeshWindingNumberBoolean trust.
        // Two open cones with bent openings, one just below the other. The upper fill takes the short diagonal along x (at height 0), the lower one the
        // short diagonal along y (at height 0.35): the fills cross in 4 pairs, and no wall is touched. All crossings are fill against fill.
        [Fact]
        public void WindingContouring_FinishHoles_FreeAlthoughTwoFillsCross()
        {
            DMesh3 m = new DMesh3();
            AppendOpenCone(m, 1.0, 1.2, 0, 0.5, 10);
            AppendOpenCone(m, 1.2, 1.0, -0.15, 0.5, -10);
            Assert.True(CrossingPairs(m) == 0, "the input must have no crossing");
            int reported;
            bool free = WindingContouring.FinishHoles(m, 2, true, out reported);
            Assert.True(m.IsClosed(), "both holes must be filled");
            int expected = CrossingPairs(m);
            Assert.True(free == (expected == 0) && reported == expected,
                "expected free = " + (expected == 0) + " with " + expected + " pairs (brute force), actual free = " + free + " with " + reported + " pairs");
        }

        // ---- S2 ----

        // Broken promise, MeshWindingNumberBoolean.HiddenSamples: "some hidden gaps / walls of the final result (center, width)"
        // (WindingContouring.HiddenSamples: "(gap center, width)"). The key is the middle of the grid edge that crosses the gap.
        // Boxes x in [0, 1] and [1.03, 2]: the gap's centre is x = 1.015, its width 0.03.
        [Fact]
        public void MeshWindingNumberBoolean_HiddenSamples_KeyIsNotTheCentreOfTheGap()
        {
            DMesh3 a = new DMesh3(), b = new DMesh3();
            AppendOpenBox(a, new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), -1);
            AppendOpenBox(b, new Vector3d(1.03, 0, 0), new Vector3d(2, 1, 1), -1);
            var op = new MeshWindingNumberBoolean(a, b, MeshWindingNumberBoolean.Operations.Union) { CellSize = 0.1, MaxRefineLevels = 0 };
            Assert.True(op.Compute());
            Assert.True(op.HiddenSamples.Count > 0, "the gap of 0.3 cells is hidden");
            foreach (KeyValuePair<Vector3d, double> s in op.HiddenSamples) {
                Assert.True(Math.Abs(s.Value - 0.03) < 1e-6, "width: expected 0.03, actual " + s.Value);
                Assert.True(Math.Abs(s.Key.x - 1.015) < 1e-6, "centre of the gap: expected x = 1.015, actual x = " + s.Key.x);
            }
        }
    }
}
