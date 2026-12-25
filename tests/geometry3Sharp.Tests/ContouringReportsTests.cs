using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What the winding contouring reports beside its mesh (bug hunt #3930, R4 findings 5 and 9 to 12): the certificate of pointed
    /// solids, the certificate of a contour that has none, the refinement of the contour that is returned, the centres of hidden gaps.
    /// </summary>
    [Collection("DualContouringDiagnostics")]
    public class ContouringReportsTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
        }

        // a closed cone of length 1 about the origin, its tip along dir; outward
        static DMesh3 Needle(double halfAngleDeg, Vector3d dir, int n = 32)
        {
            Vector3d u = dir.Normalized, a = u.UnitCross(Math.Abs(u.x) < 0.5 ? Vector3d.AxisX : Vector3d.AxisY), b = u.Cross(a);
            double r = Math.Tan(halfAngleDeg * Math.PI / 180);
            var m = new DMesh3();
            int tip = m.AppendVertex(0.5 * u);
            for (int i = 0; i < n; ++i) {
                double t = 0.1 + 2 * Math.PI * i / n;
                m.AppendVertex(-0.5 * u + r * Math.Cos(t) * a + r * Math.Sin(t) * b);
            }
            int c = m.AppendVertex(-0.5 * u);
            for (int i = 0; i < n; ++i) {
                int p = 1 + i, q = 1 + (i + 1) % n;
                m.AppendTriangle(tip, p, q);
                m.AppendTriangle(c, q, p);
            }
            return m;
        }

        static void AssertLevelSet(DMesh3 m, int components, int levelSet, string context)
        {
            DMesh3 clean = ContouringLevelSet.CleanCopy(m);
            Assert.True(clean != null, context + ": not clean");
            int n, l;
            bool[] inL = ContouringLevelSet.Classify(clean, out n, out l);
            Assert.True(inL != null, context + ": undecided");
            Assert.True(n == components && l == levelSet, context + ": " + l + " of " + n + " components on the level set");
            Assert.Equal(levelSet == components, clean.TriangleIndices().All(t => inL[t]));
        }

        // every pointed solid has a level set, in every direction, as a solid, as a cavity in a box, and inside another solid (winding number 2)
        [Theory]
        [InlineData(20)]
        [InlineData(3)]
        [InlineData(0.2)]
        [InlineData(0.001)]
        public void LevelSet_OfAPointedSolid_IsDecidedInEveryDirection(double halfAngle)
        {
            var rnd = new Random(5);
            for (int i = 0; i < 60; ++i) {
                Vector3d dir = i < 6 ? (i % 2 == 0 ? 1 : -1) * new Vector3d(i / 2 == 0 ? 1 : 0, i / 2 == 1 ? 1 : 0, i / 2 == 2 ? 1 : 0)
                    : new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                string context = "half angle " + halfAngle + ", direction " + dir;
                DMesh3 needle = Needle(halfAngle, dir);
                AssertLevelSet(needle, 1, 1, context);
                DMesh3 cavity = new DMesh3(needle);
                cavity.ReverseOrientation();
                foreach (bool hollow in new[] { true, false }) {
                    DMesh3 m = Box(new Vector3d(-0.7, -0.71, -0.72), new Vector3d(0.73, 0.74, 0.75));
                    MeshEditor.Append(m, hollow ? cavity : needle);
                    AssertLevelSet(m, 2, hollow ? 2 : 1, context + (hollow ? ", hollow" : ", solid in a solid"));
                }
            }
        }

        // thousands of faces at a thin tip: one walk round the tip for each guess, not one for each face and guess (that took half a minute, now 10 ms)
        [Fact]
        public void LevelSet_OfAPointedSolidWithManyFaces_IsDecidedFast()
        {
            foreach (bool cavity in new[] { false, true }) {
                DMesh3 m = Needle(0.06, new Vector3d(1, 0.3, -0.2), 8000);
                if (cavity) m.ReverseOrientation();
                var tree = new DMeshAABBTree3(m, true);
                var watch = System.Diagnostics.Stopwatch.StartNew();
                int front;
                Assert.True(ContouringLevelSet.FrontWinding(m, tree, 0, m.CachedBounds, out front));
                Assert.True(watch.Elapsed.TotalSeconds < 5, "took " + watch.Elapsed);
                Assert.Equal(cavity ? -1 : 0, front);
            }
        }

        // scaled, moved, turned: the same decision
        [Fact]
        public void LevelSet_OfAPointedSolid_IsInvariant()
        {
            DMesh3 needle = Needle(3, new Vector3d(1, 0.1, -0.2));
            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3(needle);
                foreach (int v in m.VertexIndices()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                AssertLevelSet(m, 1, 1, s.ToString());
            }
        }

        // a vertex where the surface turns both ways (a saddle at the largest x), and flat ones
        [Fact]
        public void LevelSet_OfAVertexThatIsNoTip_IsDecided()
        {
            AssertLevelSet(Box(Vector3d.Zero, new Vector3d(1, 2, 3)), 1, 1, "box");
            var grid = new GridBox3Generator() { EdgeVertices = 5 }.Generate().MakeDMesh();
            MergeCoincidentEdges merge = new MergeCoincidentEdges(grid);
            merge.Apply();
            var tree = new DMeshAABBTree3(grid, true);
            foreach (int v in grid.VertexIndices()) {        // (flat, on an edge, a corner)
                int front;
                Assert.True(ContouringLevelSet.FrontWinding(grid, tree, v, grid.CachedBounds, out front));
                Assert.Equal(0, front);
            }
        }

        [Fact]
        public void Solidify_OfAPointedSolid_HasACertificate()
        {
            foreach (int sign in new[] { 1, -1 }) {
                var s = new MeshWindingNumberSolidify(Needle(3, new Vector3d(sign, 0, 0))) { Adaptive = true, GridResolution = 48, CleanupResult = false, ReduceTolerance = 0, ComputeTopologyCertificate = true };
                for (int run = 0; run < 2; ++run) {
                    Assert.True(s.Compute());
                    Assert.True(s.Result.IsClosed());
                    Assert.True(s.TopologyCertificateStatus == ContouringCertificateStatus.Certified || (s.TopologyCertificateStatus == ContouringCertificateStatus.CellsUncertified && s.UncertifiedCells.Count > 0),
                        s.TopologyCertificateStatus + " with " + s.UncertifiedCells.Count + " cells");
                }
            }
        }

        // a contour that is cancelled, or does not ask for the certificate, does not show that of the contour before
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void Certificate_IsThatOfTheLastContour(bool cancel, bool refined)
        {
            // (two boxes 0.02 apart: with cells of 0.1 some cells are not certified)
            DMesh3 boxes = Box(new Vector3d(-0.6113, -0.5871, -0.4129), new Vector3d(0.3887, 0.1629, 0.0871));
            MeshEditor.Append(boxes, Box(new Vector3d(0.4087, -0.5, -0.4), new Vector3d(0.9, 0.1, 0.05)));
            var wc = new WindingContouring(new DMesh3[] { boxes }, null, 2.0) { ComputeTopologyCertificate = true };
            Func<double, DMesh3> contour = cell => refined ? wc.ContourRefined(ref cell, 0) : wc.ContourAdaptive(cell);
            Assert.NotNull(contour(0.1));
            Assert.Equal(ContouringCertificateStatus.CellsUncertified, wc.CertificateStatus);
            Assert.NotEmpty(wc.UncertifiedCells);
            if (cancel) wc.CancelF = () => true; else wc.ComputeTopologyCertificate = false;
            Assert.Equal(cancel, contour(0.11) == null);
            Assert.Equal(ContouringCertificateStatus.NotComputed, wc.CertificateStatus);
            Assert.Empty(wc.UncertifiedCells);
            Assert.Equal(0, wc.CertificateBlocksTried);
        }

        // NotSupported is for a method without a certificate, not for a contouring that failed
        [Theory]
        [InlineData(true, true, ContouringCertificateStatus.NotComputed)]
        [InlineData(false, true, ContouringCertificateStatus.NotComputed)]
        [InlineData(true, false, ContouringCertificateStatus.NotSupported)]
        [InlineData(false, false, ContouringCertificateStatus.NotSupported)]
        public void Solidify_CertificateStatusOfAFailedRun(bool empty, bool adaptive, ContouringCertificateStatus expected)
        {
            DMesh3 mesh = empty ? new DMesh3() : Box(Vector3d.Zero, new Vector3d(1, 1, 1));
            var s = new MeshWindingNumberSolidify(mesh) { Adaptive = adaptive, ComputeTopologyCertificate = true, CellSize = empty ? 0.1 : 1e-9 };
            Assert.False(s.Compute());
            Assert.Equal(expected, s.TopologyCertificateStatus);
            s.ComputeTopologyCertificate = false;
            Assert.False(s.Compute());
            Assert.Equal(ContouringCertificateStatus.NotComputed, s.TopologyCertificateStatus);
        }

        [Fact]
        public void Solidify_WithMarchingCubes_HasNoCertificate()
        {
            var s = new MeshWindingNumberSolidify(Box(Vector3d.Zero, new Vector3d(1, 1, 1))) { Adaptive = true, Method = MeshWindingNumberSolidify.Methods.MarchingCubes, ComputeTopologyCertificate = true, CellSize = 0.1 };
            Assert.True(s.Compute());
            Assert.Equal(ContouringCertificateStatus.NotSupported, s.TopologyCertificateStatus);
        }

        // A round of refinement around left-out polygons that is given up (here: the hook reports so many cells that the refined region is too
        // large) leaves the contour as it was, and so what is reported about it. gap: the contour before was refined around a gap
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RefinementGivenUp_IsNotReported(bool gap)
        {
            DMesh3 mesh = Box(Vector3d.Zero, new Vector3d(1, 1, 1));
            if (gap) MeshEditor.Append(mesh, Box(new Vector3d(0.2, 0.2, 1.04), new Vector3d(0.6, 0.6, 1.4)));
            Func<MeshWindingNumberSolidify> make = () => new MeshWindingNumberSolidify(mesh) { Adaptive = true, CellSize = gap ? 0.1 : 0.3, CleanupResult = false, ReduceTolerance = 0 };
            Action<DualContouring> before = DualContouring.GenerateFinished;
            try {
                DualContouring.GenerateFinished = null;
                MeshWindingNumberSolidify plain = make();
                Assert.True(plain.Compute());
                Assert.Equal(gap, plain.RefineFactor > 1);
                Assert.Equal(gap, plain.RefinedCells > 0);
                bool injected = false;
                DualContouring.GenerateFinished = dc => {
                    if (injected || dc.CandidateCells == null) return;
                    injected = true;
                    foreach (Vector3i c in dc.CandidateCells.ToList()) dc.NonManifoldCells.Add(c);
                };
                MeshWindingNumberSolidify s = make();
                Assert.True(s.Compute());
                Assert.True(injected && s.NonManifoldRefinements == 0, "the round was given up");
                Assert.Equal("", Invariance.Difference(plain.Result, s.Result));
                Assert.Equal(plain.UsedCellSize, s.UsedCellSize);
                Assert.Equal(plain.RefineFactor, s.RefineFactor);
                Assert.Equal(plain.RefinedCells, s.RefinedCells);
            } finally {
                DualContouring.GenerateFinished = before;
            }
        }

        // the round is run: the refinement of the new contour is reported
        [Fact]
        public void RefinementAroundLeftOutPolygons_IsReported()
        {
            Action<DualContouring> before = DualContouring.GenerateFinished;
            try {
                bool injected = false;
                DualContouring.GenerateFinished = dc => {
                    if (injected || dc.CandidateCells == null) return;
                    injected = true;
                    dc.NonManifoldCells.Add(dc.CandidateCells.First());
                };
                var s = new MeshWindingNumberSolidify(Box(Vector3d.Zero, new Vector3d(1, 1, 1))) { Adaptive = true, CellSize = 0.1, CleanupResult = false, ReduceTolerance = 0 };
                Assert.True(s.Compute());
                Assert.True(s.Result.IsClosed());
                Assert.Equal(1, s.NonManifoldRefinements);
                Assert.Equal(2, s.RefineFactor);
                Assert.Equal(27, s.RefinedCells);
                Assert.Equal(0.05, s.UsedCellSize, 12);
            } finally {
                DualContouring.GenerateFinished = before;
            }
        }

        // (centre of the gap or wall, its width): on every grid edge through it, not the middle of that edge
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void HiddenSamples_AreTheCentresOfTheGapsAndWalls(bool wall)
        {
            DMesh3 a, b;
            if (wall) {
                a = Box(Vector3d.Zero, new Vector3d(1, 1, 1)); b = Box(new Vector3d(3, 0, 0), new Vector3d(3.03, 1, 1));
            } else {
                a = Box(Vector3d.Zero, new Vector3d(1, 1, 1)); b = Box(new Vector3d(1.03, 0, 0), new Vector3d(2, 1, 1));
            }
            var op = new MeshWindingNumberBoolean(a, b, MeshWindingNumberBoolean.Operations.Union) { CellSize = 0.1, MaxRefineLevels = 0 };
            Assert.True(op.Compute());
            Assert.True(op.HiddenSamples.Count > 50);
            foreach (KeyValuePair<Vector3d, double> s in op.HiddenSamples) {
                Assert.Equal(0.03, s.Value, 9);
                Assert.Equal(wall ? 3.015 : 1.015, s.Key.x, 9);
            }
        }
    }
}
