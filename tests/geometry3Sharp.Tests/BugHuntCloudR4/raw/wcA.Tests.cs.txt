using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests;
using Xunit;

namespace BugHuntCloudR4.wcA
{
    // (DualContouring.GenerateFinished is a mutable static: tests that set it run in this non-parallel collection)
    [Collection("DualContouringDiagnostics")]
    public class WindingContouringHuntTests
    {
        static int V(DMesh3 m, double x, double y, double z) { return m.AppendVertex(new Vector3d(x, y, z)); }

        // the tetrahedron a, b, c, d without its face (a, b, c): one hole with 3 corners, filled by exactly one triangle
        static void AppendOpenTet(DMesh3 m, int a, int b, int c, int d)
        {
            m.AppendTriangle(a, d, b);
            m.AppendTriangle(b, d, c);
            m.AppendTriangle(c, d, a);
        }

        static DMesh3 Cube(Vector3d min, double size)
        {
            double h = 0.5 * size;
            return new TrivialBox3Generator() { Box = new Box3d(min + h * Vector3d.One, h * Vector3d.One) }.Generate().MakeDMesh();
        }

        // S1. Promise (FillSmallHolesChecked): "returns the number of intersecting pairs that involve one of them (0: the fill added none)",
        // "a pair of two changed triangles is counted once".
        // By hand: A = P(0,0,-1) Q(1,0,1) R(-1,0,1) S(0,1,1) without PQR dips through the hole (in z = 0) of B, whose apex is (0,0,-4).
        // Nothing meets before the fill. The fill of B (z = 0) meets the faces PSQ and RSP of A and the fill PQR of A: 3 pairs.
        [Fact]
        public void WindingContouring_FillSmallHolesChecked_PairOfTwoFillTrianglesNotCounted()
        {
            var m = new DMesh3();
            AppendOpenTet(m, V(m, 0, 0, -1), V(m, 1, 0, 1), V(m, -1, 0, 1), V(m, 0, 1, 1));
            AppendOpenTet(m, V(m, -4, -4, 0), V(m, 4, -4, 0), V(m, 0, 4, 0), V(m, 0, 0, -4));
            Assert.Equal(6, m.TriangleCount);
            int pairs = WindingContouring.FillSmallHolesChecked(m);
            Assert.True(m.TriangleCount == 8 && m.IsClosed(), "precondition: each hole is filled by one triangle");
            Assert.True(pairs == 3, "intersecting pairs with a fill triangle: expected 3, actual " + pairs);
        }

        // a box |x|, |y| <= 1 from z = -3 up to a saddle-shaped open top: heights 1 at (1,1), (-1,-1) and -1 at (-1,1), (1,-1); mapped by f.
        // Returns the ids of the 4 top corners
        static int[] AppendSaddleBody(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            double[] x = { 1, -1, -1, 1 }, y = { 1, 1, -1, -1 }, h = { 1, -1, 1, -1 };
            int[] b = new int[4], t = new int[4];
            for (int i = 0; i < 4; ++i) {
                b[i] = m.AppendVertex(f(new Vector3d(x[i], y[i], -3)));
                t[i] = m.AppendVertex(f(new Vector3d(x[i], y[i], h[i])));
            }
            m.AppendTriangle(b[0], b[2], b[1]);
            m.AppendTriangle(b[0], b[3], b[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(b[i], b[j], t[j]);
                m.AppendTriangle(b[i], t[j], t[i]);
            }
            return t;
        }

        // S1. Promise (FinishHoles): "Returns whether the contour is known to be free of self-intersections: the dual contouring's verdict,
        // and no intersection added by the fill."
        // By hand: the convex fill of the lower body is z = 1 - |x - y|. The upper body is the lower one turned by 180 degrees about the y axis and
        // raised by 0.5, its fill is z = -0.5 + |x + y|. The rims stay 0.5 apart, the fills cross where 2 max(|x|, |y|) = 1.5: a closed square
        // inside both fills, one side in each of the 4 pairs (2 triangles x 2 triangles). No old triangle meets anything.
        [Fact]
        public void WindingContouring_FinishHoles_SaysFreeWhereTwoFillsCrossEachOther()
        {
            var m = new DMesh3();
            int[] lower = AppendSaddleBody(m, p => p);
            int[] upper = AppendSaddleBody(m, p => new Vector3d(-p.x, p.y, 0.5 - p.z));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            int pairs;
            bool free = WindingContouring.FinishHoles(m, 1, true, out pairs);
            Assert.True(m.IsClosed(), "precondition: both holes are filled");
            Assert.True(m.FindEdge(lower[0], lower[2]) != DMesh3.InvalidID && m.FindEdge(upper[0], upper[2]) != DMesh3.InvalidID,
                "precondition: both fills are the convex ones (ridge between the two high corners)");
            Assert.True(free == false && pairs == 4, "expected free = False with 4 pairs, actual free = " + free + " with " + pairs + " pairs");
        }

        // S2. Promises (MeshWindingNumberSolidify): UsedCellSize "finest cell size used (CellSize unless refined)", RefinedCells / RefineFactor
        // "number of cells (of CellSize) refined, and the refinement factor".
        // The hook reports cells around left-out polygons (as SolidifyKeepLocalAfterGrowTests does; natural cases are rare). They cover the
        // surface, more than MaxLocalFraction = 0.5 of it, so the non-manifold round is given up and nothing is refined.
        [Fact]
        public void WindingContouring_ContourRefined_ReportsRefinementThatWasGivenUp()
        {
            DMesh3 cube = Cube(Vector3d.Zero, 1);
            const double cell = 0.3;
            Func<MeshWindingNumberSolidify> make = () => new MeshWindingNumberSolidify(cube) {
                Adaptive = true, CellSize = cell, CleanupResult = false, ReduceTolerance = 0
            };
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            try {
                DualContouring.GenerateFinished = null;
                MeshWindingNumberSolidify plain = make();
                Assert.True(plain.Compute());
                Assert.Equal(1, plain.RefineFactor);
                bool injected = false;
                DualContouring.GenerateFinished = dc => {
                    if (injected || dc.CandidateCells == null) return;
                    injected = true;
                    foreach (Vector3i c in dc.CandidateCells.ToList()) dc.NonManifoldCells.Add(c);
                };
                MeshWindingNumberSolidify s = make();
                Assert.True(s.Compute());
                Assert.True(injected && s.NonManifoldRefinements == 0, "precondition: the round was given up");
                // the contour is the unrefined one, triangle by triangle
                Assert.Equal("", Invariance.Difference(plain.Result, s.Result));
                Assert.True(Math.Abs(s.UsedCellSize - cell) < 1e-12 && s.RefineFactor == 1 && s.RefinedCells == 0,
                    "expected UsedCellSize 0.3, RefineFactor 1, RefinedCells 0; actual " + s.UsedCellSize + ", " + s.RefineFactor + ", " + s.RefinedCells);
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }

        // S3. Promises (OrientedCopy): "Compacted copy with inside-out parts flipped, so that the winding number is +1 inside"; (Solidify)
        // "with inside-out parts flipped so inverted inputs still give their solid".
        // A correct closed cube beside an inside-out 3 x 3 x 3 box that lacks one triangle: the cube's centre is inside the cube, so the result must
        // contain it. By hand the capped volume is 1 - 27 < 0: everything is reversed, also the cube.
        [Fact]
        public void WindingContouring_OrientedCopy_TurnsCorrectClosedSolidInsideOut()
        {
            DMesh3 m = Cube(Vector3d.Zero, 1);
            DMesh3 open = Cube(new Vector3d(5, 0, 0), 3);
            open.RemoveTriangle(3, true, false);
            open.ReverseOrientation(false);
            MeshEditor.Append(m, open);
            Vector3d centre = new Vector3d(0.5, 0.5, 0.5);
            double w = new DMeshAABBTree3(WindingContouring.OrientedCopy(m), true).WindingNumber(centre);
            var s = new MeshWindingNumberSolidify(m) { Adaptive = true, CellSize = 0.25 };
            Assert.True(s.Compute());
            double r = new DMeshAABBTree3(s.Result, true).WindingNumber(centre);
            Assert.True(w > 0.5 && r > 0.5, "winding number at the centre of the closed cube: expected about 1 in the oriented copy and in the solid, actual "
                + w + " and " + r);
        }

        // S4. Promise (CertificateStatus): "the certificate of the last contour (ComputeTopologyCertificate)"; Solidify: "NotComputed if
        // ComputeTopologyCertificate is off".
        [Fact]
        public void WindingContouring_ContourAdaptive_KeepsCertificateOfEarlierContour()
        {
            var wc = new WindingContouring(new[] { Cube(Vector3d.Zero, 1) }, null, 1.5) { ComputeTopologyCertificate = true };
            Assert.NotNull(wc.ContourAdaptive(0.25));
            Assert.True(wc.CertificateStatus != ContouringCertificateStatus.NotComputed, "precondition: the first contour has a certificate");
            wc.ComputeTopologyCertificate = false;
            Assert.NotNull(wc.ContourAdaptive(0.4));
            Assert.True(wc.CertificateStatus == ContouringCertificateStatus.NotComputed && wc.UncertifiedCells.Count == 0,
                "contour without a certificate: expected NotComputed with 0 cells, actual " + wc.CertificateStatus + " with " + wc.UncertifiedCells.Count);
        }
    }
}
