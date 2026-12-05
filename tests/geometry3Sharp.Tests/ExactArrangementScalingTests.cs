using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A triangle crossed by thousands of intersection segments (a plate with many holes): the segments are
    /// tested for crossings, and the points for lying on segments, only where their boxes overlap, not all pairs.
    /// </summary>
    public class ExactArrangementScalingTests
    {
        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var box = new Box3d(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2));
            DMesh3 mesh = new TrivialBox3Generator() { Box = box }.Generate().MakeDMesh();
            foreach (int vid in mesh.VertexIndices().ToArray()) {
                Vector3d v = mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(v.x < box.Center.x ? x0 : x1, v.y < box.Center.y ? y0 : y1, v.z < box.Center.z ? z0 : z1));
            }
            return mesh;
        }

        // n x n square pins through a plate of n x n x 1, and the pins crossed by a slab (segments that cross)
        static void Plate(int n, out DMesh3 plate, out DMesh3 pins)
        {
            plate = Box(0, 0, 0, n, n, 1);
            pins = new DMesh3();
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    MeshEditor.Append(pins, Box(i + 0.25, j + 0.25, -1, i + 0.75, j + 0.75, 2));
        }

        [Fact]
        public void EarlyEndpointBudget_DoesNotCountMaskedOrDegenerateSources()
        {
            var degenerate = new DMesh3();
            degenerate.AppendVertex(Vector3d.Zero);
            degenerate.AppendVertex(Vector3d.AxisX);
            degenerate.AppendVertex(2 * Vector3d.AxisX);
            degenerate.AppendTriangle(0, 1, 2);
            var arr = new ExactMeshArrangement(new List<DMesh3> {
                Box(0, 0, 0, 1, 1, 1), Box(2, 2, 2, 3, 3, 3), degenerate
            }) {
                TriangulateMeshes = new[] { true, false, true }, EnableEarlyPieceBudgetCheck = true, MaxPieces = 12
            };
            arr.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.None, arr.Stopped);
            Assert.Equal(12, arr.PredictedPieces);
            Assert.Equal(12, arr.Output.Count);
            Assert.Equal(0, arr.PieceLowerBound);
            arr.MaxPieces = 11;
            arr.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.Budget, arr.Stopped);
            Assert.Equal(12, arr.PieceLowerBound);
            Assert.False(arr.HasPiecePrediction);
            Assert.Empty(arr.Output);
        }

        [Fact]
        public void EarlyEndpointBudget_UsesFullPredictionWithRegionClipping()
        {
            var operands = new List<DMesh3> {
                Box(0, 0, 0, 2, 2, 1), Box(0.5, 0.5, 0, 2.5, 2.5, 1)
            };
            var baseline = new ExactMeshArrangement(operands) { RegionClipping = true, MaxPieces = 1 };
            var optedIn = new ExactMeshArrangement(operands) {
                RegionClipping = true, MaxPieces = 1, EnableEarlyPieceBudgetCheck = true
            };
            baseline.Compute();
            optedIn.Compute();

            Assert.Equal(ExactMeshArrangement.StopReason.Budget, optedIn.Stopped);
            Assert.True(optedIn.HasPiecePrediction);
            Assert.Equal(baseline.PredictedPieces, optedIn.PredictedPieces);
            Assert.Equal(0, optedIn.PieceLowerBound);
            Assert.Contains("merge.predict", optedIn.PhaseMilliseconds.Keys);
            Assert.DoesNotContain("merge.endpoint_budget", optedIn.PhaseMilliseconds.Keys);
        }

        [Fact]
        public void PlateWithManyHoles_CandidateTestsAreAboutLinear()
        {
            DMesh3 plate, pins;
            Plate(30, out plate, out pins);
            var arr = new ExactMeshArrangement(new List<DMesh3>() { plate, pins }) { SelfIntersections = true };
            arr.Compute();
            long segments = arr.Triangles.Sum(t => (long)t.Segments.Count);
            // each top and bottom triangle of the plate has thousands of segments; all pairs would be millions
            Assert.True(segments > 10000, segments.ToString());
            Assert.True(arr.CandidateTests < 30 * segments, arr.CandidateTests + " tests for " + segments + " segments");

            var boolean = new ExactMeshBoolean(plate, pins, Ops.Difference);
            Assert.True(boolean.Compute());
            Assert.True(boolean.Result.IsClosed());
            Assert.Equal(30 * 30 * 0.75, Volume(boolean.Result), 9);
        }

        [Fact]
        public void CrossingSegments_AllFound()
        {
            // a grid of thin bars in two directions lying on the plate's top face and crossing each other: their
            // intersection segments with the top face cross at n x n points, which must all be found
            int n = 20;
            DMesh3 plate = Box(0, 0, 0, n, n, 1);
            var bars = new DMesh3();
            for (int i = 0; i < n; ++i) {
                MeshEditor.Append(bars, Box(i + 0.4, -1, 0.5, i + 0.6, n + 1, 1.5));
                MeshEditor.Append(bars, Box(-1, i + 0.3, 0.75, n + 1, i + 0.7, 1.25));
            }
            var union = new ExactMeshBoolean(plate, bars, Ops.Union);
            Assert.True(union.Compute());
            Assert.True(union.Result.IsClosed());
            var inter = new ExactMeshBoolean(plate, bars, Ops.Intersection);
            Assert.True(inter.Compute());
            Assert.True(inter.Result.IsClosed());
            var barsOnly = ExactMeshBoolean.Resolve(bars);
            Assert.Equal(Volume(plate) + Volume(barsOnly), Volume(union.Result) + Volume(inter.Result), 9);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(union.Result));
        }
    
        [Fact]
        public void LongObliqueSegments_CandidateTestsStayBounded()
        {
            // thin bars at 45 degrees through a plate: their boxes on the top face cover almost the whole face, so a
            // fine grid would put every segment into almost every cell
            int m = 300;
            DMesh3 plate = Box(0, 0, 0, 100, 100, 1);
            var bars = new DMesh3();
            for (int k = 0; k < m; ++k) {
                DMesh3 bar = Box(-80, -0.05, 0.5, 80, 0.05, 1.5);
                MeshTransforms.Rotate(bar, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 45));
                MeshTransforms.Translate(bar, new Vector3d(50 + 0.5 * (k - m / 2), 50 - 0.5 * (k - m / 2), 0));
                MeshEditor.Append(bars, bar);
            }
            var arr = new ExactMeshArrangement(new List<DMesh3>() { plate, bars }) { SelfIntersections = true };
            arr.Compute();
            long segments = arr.Triangles.Sum(t => (long)t.Segments.Count), maxPerTriangle = arr.Triangles.Max(t => (long)t.Segments.Count);
            Assert.True(maxPerTriangle > 300, maxPerTriangle.ToString());
            // at most about all pairs of the segments of each triangle (the box tests without a grid)
            long allPairs = arr.Triangles.Sum(t => (long)t.Segments.Count * (t.Segments.Count - 1) / 2);
            Assert.True(arr.CandidateTests < allPairs + 30 * segments, arr.CandidateTests + " tests, all pairs " + allPairs);
        }

        // Large slab pierced by a 5x5 array of boxes: the slab's faces carry > 50 segments and points (exercising
        // BoxGrid2's multi-cell flat CSR layout in both prepare_touched and triangulate_touched), while the small
        // boxes carry < 16 items (exercising the single-cell fast path). Checks parallel == serial == reversed-order,
        // reuse, closed/finite output, and Similarity.All().
        [Fact]
        public void PooledScratchAndFlatCsrBoxGrid_DenseAndSmallFaces_SerialEqualsParallel_ReuseAndSimilarity()
        {
            var meshes = new List<DMesh3> { Box(-0.5, -0.5, 0.0, 5.5, 5.5, 1.0) };
            for (int ix = 0; ix < 5; ++ix)
                for (int iy = 0; iy < 5; ++iy)
                    meshes.Add(Box(ix + 0.15, iy + 0.15, -0.3, ix + 0.85, iy + 0.85, 1.3));

            var op = new ExactMeshBoolean(meshes, Ops.Union);
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = new DMesh3(op.Result);
            ResultChecks.AssertClosed(first);
            Assert.True(Invariance.AllFinite(first));

            // Non-vacuous check: both multi-cell CSR (>= 16 segments) and single-cell (< 16 segments) BoxGrid2 paths ran,
            // and every triangle's Segments list is canonically sorted by (min(P, Q), max(P, Q)) under ComparePoints.
            ExactMeshArrangement arr = op.Arrangement;
            int denseFaces = 0, smallFaces = 0, reversedSegs = 0;
            foreach (var t in arr.Triangles) {
                if (t.Segments.Count >= 50) denseFaces++;
                else if (t.Segments.Count > 0 && t.Segments.Count < 16) smallFaces++;
                int prevLo = -1, prevHi = -1;
                for (int k = 0; k < t.Segments.Count; ++k) {
                    var s = t.Segments[k];
                    int cmpPQ = arr.ComparePoints(s.P, s.Q);
                    if (cmpPQ > 0) reversedSegs++;
                    int lo = (cmpPQ <= 0) ? s.P : s.Q;
                    int hi = (lo == s.P) ? s.Q : s.P;
                    if (k > 0) {
                        int c = arr.ComparePoints(prevLo, lo);
                        if (c == 0) c = arr.ComparePoints(prevHi, hi);
                        Assert.True(c < 0, $"Segments not canonically sorted at k={k}: ({prevLo},{prevHi}) before ({lo},{hi})");
                    }
                    prevLo = lo; prevHi = hi;
                }
            }
            Assert.True(denseFaces > 0, "expected >= 1 face with >= 50 segments (CSR BoxGrid2 path)");
            Assert.True(smallFaces > 0, "expected >= 1 face with < 16 segments (single-cell BoxGrid2 path)");
            Assert.True(reversedSegs > 0, "expected >= 1 segment with ComparePoints(P, Q) > 0");

            // Reuse on the same instance.
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));

            // Serial (order 0) and reversed-order serial (-1) must match parallel bit for bit.
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = new ExactMeshBoolean(meshes, Ops.Union);
                    Assert.True(ser.Compute(), ser.Error);
                    Assert.Equal("", Invariance.Difference(first, ser.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Similarity.All() invariance (exact 2^k scales bit-identical, general similarities within volume/area tolerance).
            double baseVol = Invariance.Volume(first);
            double baseArea = Invariance.Area(first);
            foreach (Similarity sim in Similarity.All()) {
                List<DMesh3> tm = meshes.Select(m => Invariance.Transformed(m, sim)).ToList();
                var sop = new ExactMeshBoolean(tm, Ops.Union);
                Assert.True(sop.Compute(), $"{sim.Name}: {sop.Error}");
                DMesh3 res = sop.Result;
                ResultChecks.AssertClosed(res);
                Assert.True(Invariance.AllFinite(res), $"{sim.Name}: non-finite vertex");
                DMesh3 back = Invariance.MappedBack(res, sim);
                if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(first, back));
                } else {
                    double tol = Math.Max(1e-9, 100 * sim.Resolution(6.0));
                    Assert.True(Math.Abs(baseVol - Invariance.Volume(back)) <= tol * Math.Max(1.0, baseVol),
                        $"{sim.Name}: volume {Invariance.Volume(back)} vs {baseVol}");
                    Assert.True(Math.Abs(baseArea - Invariance.Area(back)) <= tol * Math.Max(1.0, baseArea),
                        $"{sim.Name}: area {Invariance.Area(back)} vs {baseArea}");
                }
            }
        }
    }
}
