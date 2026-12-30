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
        public void EarlyEndpointBudget_RefusesEarlyWithRegionClipping()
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
            Assert.False(optedIn.HasPiecePrediction);
            Assert.InRange(optedIn.PieceLowerBound, 2, baseline.PredictedPieces);
            Assert.Contains("merge.endpoint_budget", optedIn.PhaseMilliseconds.Keys);
            Assert.DoesNotContain("merge.crossings", optedIn.PhaseMilliseconds.Keys);
            Assert.DoesNotContain("merge.predict", optedIn.PhaseMilliseconds.Keys);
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

        // Large slab pierced by a 4x4 array of boxes: the slab's faces carry >= 50 segments and points (exercising
        // BoxGrid2's multi-cell flat CSR layout in both prepare_touched and triangulate_touched), while the small
        // boxes carry < 16 items (exercising the single-cell fast path). Checks clean manifold output, analytical
        // volume, parallel == serial (order 0 & -1) including CandidateTests/SegmentCrossings, reuse, and Similarity.All().
        [Fact]
        public void PooledScratchAndFlatCsrBoxGrid_DenseAndSmallFaces_SerialEqualsParallel_ReuseAndSimilarity()
        {
            var meshes = new List<DMesh3> { Box(-0.5, -0.5, 0.0, 4.5, 4.5, 1.0) };
            for (int ix = 0; ix < 4; ++ix)
                for (int iy = 0; iy < 4; ++iy)
                    meshes.Add(Box(ix + 0.15, iy + 0.15, -0.3, ix + 0.85, iy + 0.85, 1.3));
            // Analytical union volume: slab 5*5*1 = 25, plus 16 pins each protruding 0.3 above and 0.3 below (0.7*0.7*0.6 = 0.294).
            const double expectedVol = 25.0 + 16 * 0.7 * 0.7 * 0.6;

            var op = new ExactMeshBoolean(meshes, Ops.Union) { KeepArrangementTouch = true };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = new DMesh3(op.Result);
            ResultChecks.AssertClean(first);
            Assert.Equal(expectedVol, Invariance.Volume(first), 9);

            // Non-vacuous check: both multi-cell CSR (>= 16 segments) and single-cell (< 16 segments) BoxGrid2 paths ran,
            // and every triangle's Segments list is canonically sorted by (min(P, Q), max(P, Q)) under ComparePoints.
            ExactMeshArrangement arr = op.Arrangement;
            long baseCandidates = arr.CandidateTests;
            long baseCrossings = arr.SegmentCrossings;
            int denseFaces = 0, smallFaces = 0, reversedSegs = 0;
            foreach (var t in arr.Triangles) {
                if (t.Segments.Count >= 32) denseFaces++;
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
            Assert.True(denseFaces > 0, "expected >= 1 face with >= 32 segments (CSR BoxGrid2 path)");
            Assert.True(smallFaces > 0, "expected >= 1 face with < 16 segments (single-cell BoxGrid2 path)");
            Assert.Equal(0, reversedSegs);

            // Reuse on the same instance.
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(baseCandidates, op.Arrangement.CandidateTests);
            Assert.Equal(baseCrossings, op.Arrangement.SegmentCrossings);

            // Serial (order 0) and reversed-order serial (-1) must match parallel bit for bit, including CandidateTests.
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = new ExactMeshBoolean(meshes, Ops.Union);
                    Assert.True(ser.Compute(), ser.Error);
                    Assert.Equal("", Invariance.Difference(first, ser.Result));
                    Assert.Equal(baseCandidates, ser.Arrangement.CandidateTests);
                    Assert.Equal(baseCrossings, ser.Arrangement.SegmentCrossings);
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
                DMesh3 back = Invariance.MappedBack(res, sim);
                if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(first, back));
                } else {
                    double tol = Math.Max(1e-9, 100 * sim.Resolution(5.0));
                    Assert.True(Math.Abs(baseVol - Invariance.Volume(back)) <= tol * Math.Max(1.0, baseVol),
                        $"{sim.Name}: volume {Invariance.Volume(back)} vs {baseVol}");
                    Assert.True(Math.Abs(baseArea - Invariance.Area(back)) <= tol * Math.Max(1.0, baseArea),
                        $"{sim.Name}: area {Invariance.Area(back)} vs {baseArea}");
                }
            }
        }

        // Exercises BoxGrid2.Query's multi-cell flat CSR branch (called only by ExactMeshArrangementRegions.ghost_points):
        // a large slab whose top face (z = 1) carries >= 32 real piercing-bar segments AND coplanar flat-edge ghost
        // segments from a subdivided cap sitting flush on z = 1 under RegionClipping = true.
        [Fact]
        public void RegionClipping_DenseCoplanarFaceWithGhosts_ExercisesBoxGrid2QueryCsr()
        {
            DMesh3 slab = Box(0, 0, 0, 10, 10, 1);
            DMesh3 cap = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(5, 5, 1.5), new Vector3d(5.5, 5.5, 0.5)),
                EdgeVertices = 5
            }.Generate().MakeDMesh();
            // Snap bottom face vertices of cap to exact z = 1.0 so they are strictly coplanar with slab's top face.
            foreach (int vid in cap.VertexIndices()) {
                Vector3d v = cap.GetVertex(vid);
                if (Math.Abs(v.z - 1.0) < 1e-9)
                    cap.SetVertex(vid, new Vector3d(v.x, v.y, 1.0));
            }
            var meshes = new List<DMesh3> { slab, cap };
            for (int ix = 0; ix < 4; ++ix)
                for (int iy = 0; iy < 4; ++iy)
                    meshes.Add(Box(2 * ix + 0.3, 2 * iy + 0.3, -0.5, 2 * ix + 1.1, 2 * iy + 1.1, 2.5));

            var withClip = new ExactMeshBoolean(meshes, Ops.Union) { RegionClipping = true, KeepArrangementTouch = true };
            var noClip = new ExactMeshBoolean(meshes, Ops.Union) { RegionClipping = false };
            Assert.True(withClip.Compute(), withClip.Error);
            Assert.True(noClip.Compute(), noClip.Error);
            ResultChecks.AssertClean(withClip.Result);
            Assert.Equal("", Invariance.Difference(noClip.Result, withClip.Result));
            Assert.NotNull(withClip.Arrangement.RegionOf);
            Assert.True(withClip.Arrangement.RegionOf.Distinct().Count() < withClip.Arrangement.Triangles.Count,
                "expected merged flat regions for ghost_points");
            Assert.True(withClip.Arrangement.Triangles.Any(t => t.Segments.Count >= 32),
                "expected >= 32 real segments on dense coplanar face (multi-cell CSR BoxGrid2.Query)");
        }

        // Direct unit test of LocalPoints.Reset across transverse/parallel planes and far-apart origins (matched by
        // stryker-mesh-arrangement-2.json). Kills omitting cuts.Clear(), hasOrigin = false, points/index.Clear(),
        // Decided = 0, and Zeros = 0.
        [Fact]
        public void LocalPoints_Reset_ClearsOriginCacheCutsAndCounters()
        {
            var mesh = new DMesh3();
            Func<Vector3d, Vector3d, Vector3d, int> tri = (a, b, c) =>
                mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(b), mesh.AppendVertex(c));
            tri(new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0));           // 0: t (z = 0)
            tri(new Vector3d(1, 1, 0), new Vector3d(9, 1, 0), new Vector3d(1, 9, 0));             // 1: u (coplanar z = 0)
            tri(new Vector3d(12, -5, -5), new Vector3d(12, 40, -5), new Vector3d(12, 0, 40));     // 2: px (x = 12, transverse to u)
            tri(new Vector3d(-5, 12, -5), new Vector3d(40, 12, -5), new Vector3d(0, 12, 40));     // 3: py (y = 12)
            tri(new Vector3d(30, 0, -5), new Vector3d(0, 30, -5), new Vector3d(15, 15, 40));      // 4: pd (x + y = 30)
            tri(new Vector3d(1000, 1000, 1000), new Vector3d(1010, 1000, 1000), new Vector3d(1000, 1010, 1000)); // 5: far (z = 1000)

            var arr = new ExactMeshArrangement(new List<DMesh3> { mesh }) {
                SelfIntersections = true, ShareCoplanarConstructions = false
            };
            arr.Compute();
            Assert.Equal(6, arr.Triangles.Count);
            int pu = 4 * 1, px = 4 * 2, py = 4 * 3, pd = 4 * 4;
            int a = arr.PlanesPointImplicit(pu, px, py);
            int b = arr.PlanesPointImplicit(pu, px, pd);
            int c = arr.PlanesPointImplicit(pu, py, pd);

            // Start on triangle 2 (x = 12, transverse to pu): caches cuts[pu] = true and populates points/index/origin.
            var local = new ExactMeshArrangement.LocalPoints(arr, arr.Triangles[2]);
            Assert.True(local.CollinearByConstruction(a, b, c));
            Assert.True(local.Get(a, out _));
            Assert.True(local.Count > 0);
            local.Decided = 7;
            local.Zeros = 5;

            // Reset to triangle 0 (z = 0, parallel to pu with distinct plane key): cuts, points, index, counters must clear.
            local.Reset(arr.Triangles[0]);
            Assert.Equal(0, local.Count);
            Assert.Equal(0, local.Decided);
            Assert.Equal(0, local.Zeros);
            Assert.False(local.CollinearByConstruction(a, b, c));
            Assert.True(local.Get(arr.Triangles[0].Corners[0], out Vector3d l0));
            Assert.Equal(0.0, l0.x);
            Assert.Equal(0.0, l0.y);

            // Reset to far triangle 5 at (1000, 1000, 1000): origin must re-anchor to triangle 5's first corner.
            local.Reset(arr.Triangles[5]);
            Assert.True(local.Get(arr.Triangles[5].Corners[0], out Vector3d lFar));
            Assert.Equal(0.0, lFar.x);
            Assert.Equal(0.0, lFar.y);
            Assert.True(local.Get(arr.Triangles[0].Corners[0], out Vector3d lOriginFromFar));
            Assert.True(Math.Abs(lOriginFromFar.x + 1000.0) < 1e-6 && Math.Abs(lOriginFromFar.y + 1000.0) < 1e-6,
                $"expected (-1000,-1000) relative to far corner, got ({lOriginFromFar.x},{lOriginFromFar.y})");
        }

        [Fact]
        public void CollinearOrder_AvoidsEdgePlanesAndInputEdgeExactRef_FailsOnOldCode()
        {
            // Part A: coplanar overlapping dyadic boxes (no 3-plane crossing needing EdgePlanes).
            // intersect, clip_into, and triangulate_touched order collinear points via ComparePoints,
            // so no triangle materializes exact EdgePlanes and every segment is canonically ordered.
            var boxA = Box(0, 0, 0, 4, 4, 2);
            var boxB = Box(1, 1, 0, 5, 3, 2);
            var copOp = new ExactMeshBoolean(boxA, boxB, ExactMeshBoolean.Operations.Union) { KeepArrangementTouch = true };
            Assert.True(copOp.Compute(), copOp.Error);
            ResultChecks.AssertClean(copOp.Result);
            // Analytical union volume: 4*4*2 + 4*2*2 - 3*2*2 = 32 + 16 - 12 = 36.
            Assert.Equal(36.0, Invariance.Volume(copOp.Result), 9);
            ExactMeshArrangement copArr = copOp.Arrangement;
            Assert.True(copArr.IntersectingPairs > 0);
            for (int ti = 0; ti < copArr.Triangles.Count; ++ti)
                Assert.False(copArr.HasEdgePlanes(ti), $"triangle {ti} unexpectedly materialized EdgePlanes");
            foreach (var t in copArr.Triangles)
                foreach (var s in t.Segments)
                    Assert.True(copArr.ComparePoints(s.P, s.Q) < 0, $"segment ({s.P},{s.Q}) not canonically ordered");

            // Part B: two non-coplanar dyadic octahedra intersecting transversely so EdgePlane points
            // lie on input edges without colliding in merge_points. predicted_pieces and Orient resolve
            // input-edge collinearity by PointKey without materializing exact_ref (HasExact stays false).
            DMesh3 octA = Octahedron(new Vector3d(0, 0, 0), 2.0);
            DMesh3 octB = Octahedron(new Vector3d(1.0, 0.5, 0.25), 2.0);
            var arr = new ExactMeshArrangement(new List<DMesh3> { octA, octB });
            arr.Compute();
            Assert.Equal(arr.PredictedPieces, arr.Output.Count);
            Assert.True(arr.ConstructionZeros > 0, "expected collinear_on_input_edge to record ConstructionZeros");
            int unmaterializedEdgePoints = 0;
            for (int id = 0; id < arr.PointCount; ++id) {
                if (arr.KindOf(id) == ExactMeshArrangement.PointKind.EdgePlane && arr.Canonical(id) == id && !arr.HasExact(id))
                    unmaterializedEdgePoints++;
            }
            Assert.True(unmaterializedEdgePoints > 0, "expected EdgePlane points on input edges to avoid exact_ref materialization");

            // Verify PredictedPieces and geometry match DisableFilters = true and reuse cleanly.
            var exactArr = new ExactMeshArrangement(new List<DMesh3> { octA, octB }) { DisableFilters = true };
            exactArr.Compute();
            Assert.Equal(exactArr.PredictedPieces, arr.PredictedPieces);
            Assert.Equal(exactArr.Output.Count, arr.Output.Count);

            var octBool = new ExactMeshBoolean(octA, octB, ExactMeshBoolean.Operations.Union);
            Assert.True(octBool.Compute(), octBool.Error);
            DMesh3 first = new DMesh3(octBool.Result);
            ResultChecks.AssertClean(first);
            Assert.True(octBool.Compute(), octBool.Error);
            Assert.Equal("", Invariance.Difference(first, octBool.Result));

            // Part C: clean non-cocircular coplanar triangle pair producing PointKind.Segments crossings
            // on input edges: point_on_input_edge / collinear_on_input_edge keep HasExact == false and HasEdgePlanes == false.
            var triA = new DMesh3();
            triA.AppendTriangle(triA.AppendVertex(new Vector3d(0, 0, 0)), triA.AppendVertex(new Vector3d(4, 0, 0)), triA.AppendVertex(new Vector3d(0, 3, 0)));
            var triB = new DMesh3();
            triB.AppendTriangle(triB.AppendVertex(new Vector3d(1, -1, 0)), triB.AppendVertex(new Vector3d(2, 3, 0)), triB.AppendVertex(new Vector3d(5, -1, 0)));
            var segArr = new ExactMeshArrangement(new List<DMesh3> { triA, triB });
            segArr.Compute();
            Assert.Equal(segArr.PredictedPieces, segArr.Output.Count);
            Assert.True(segArr.ConstructionZeros > 0, "expected collinear_on_input_edge to resolve PointKind.Segments");
            for (int ti = 0; ti < segArr.Triangles.Count; ++ti)
                Assert.False(segArr.HasEdgePlanes(ti), $"coplanar triangle {ti} unexpectedly materialized EdgePlanes");
            int unmaterializedSegPts = 0;
            for (int id = 0; id < segArr.PointCount; ++id)
                if (segArr.KindOf(id) == ExactMeshArrangement.PointKind.Segments && segArr.Canonical(id) == id && !segArr.HasExact(id))
                    unmaterializedSegPts++;
            Assert.True(unmaterializedSegPts > 0, "expected PointKind.Segments points on input edges to avoid exact_ref materialization");
        }

        static DMesh3 Octahedron(Vector3d center, double r)
        {
            var m = new DMesh3();
            int xp = m.AppendVertex(center + new Vector3d(r, 0, 0));
            int xm = m.AppendVertex(center + new Vector3d(-r, 0, 0));
            int yp = m.AppendVertex(center + new Vector3d(0, r, 0));
            int ym = m.AppendVertex(center + new Vector3d(0, -r, 0));
            int zp = m.AppendVertex(center + new Vector3d(0, 0, r));
            int zm = m.AppendVertex(center + new Vector3d(0, 0, -r));
            m.AppendTriangle(xp, yp, zp); m.AppendTriangle(yp, xm, zp);
            m.AppendTriangle(xm, ym, zp); m.AppendTriangle(ym, xp, zp);
            m.AppendTriangle(yp, xp, zm); m.AppendTriangle(xm, yp, zm);
            m.AppendTriangle(ym, xm, zm); m.AppendTriangle(xp, ym, zm);
            return m;
        }

        [Fact]
        public void CollinearComparePoints_LineOrthogonalToAlpha_ExactIntersectClipAndTriangulate()
        {
            // Exact dyadic direction d = (-Alpha[1], Alpha[0], 0) with perp = (0, 1, 0) and power-of-2 s values:
            // every dir-parallel edge satisfies AlphaInt . (p1 - p0) == 0 identically, forcing ComparePoints into
            // its exact lexicographic tie-break.
            double dx = -ExactMeshArrangement.Alpha[1];
            double dy = ExactMeshArrangement.Alpha[0];
            Vector3d dir = new Vector3d(dx, dy, 0.0);
            Vector3d perp = new Vector3d(0.0, 1.0, 0.0);

            // Prism A and Prism B share coplanar bottom/top faces AND intersect along lines parallel to dir,
            // exercising non-coplanar intersect, coplanar clip_into, and multi-point triangulate_touched
            // segment splitting along a line strictly orthogonal to Alpha.
            DMesh3 MakePrism(double s0, double s1, double t0, double t1, double z0, double z1)
            {
                var m = new DMesh3();
                Vector3d p00 = s0 * dir + t0 * perp;
                Vector3d p10 = s1 * dir + t0 * perp;
                Vector3d p11 = s1 * dir + t1 * perp;
                Vector3d p01 = s0 * dir + t1 * perp;
                int b0 = m.AppendVertex(p00 + new Vector3d(0, 0, z0));
                int b1 = m.AppendVertex(p10 + new Vector3d(0, 0, z0));
                int b2 = m.AppendVertex(p11 + new Vector3d(0, 0, z0));
                int b3 = m.AppendVertex(p01 + new Vector3d(0, 0, z0));
                int u0 = m.AppendVertex(p00 + new Vector3d(0, 0, z1));
                int u1 = m.AppendVertex(p10 + new Vector3d(0, 0, z1));
                int u2 = m.AppendVertex(p11 + new Vector3d(0, 0, z1));
                int u3 = m.AppendVertex(p01 + new Vector3d(0, 0, z1));
                // dir x perp = (-Alpha[1], 1, 0) x (0, 1, 0) = (0, 0, -Alpha[1]) has negative z, so bottom is CCW from below.
                m.AppendTriangle(b0, b1, b2); m.AppendTriangle(b0, b2, b3);
                m.AppendTriangle(u0, u2, u1); m.AppendTriangle(u0, u3, u2);
                m.AppendTriangle(b0, u1, b1); m.AppendTriangle(b0, u0, u1);
                m.AppendTriangle(b1, u2, b2); m.AppendTriangle(b1, u1, u2);
                m.AppendTriangle(b2, u3, b3); m.AppendTriangle(b2, u2, u3);
                m.AppendTriangle(b3, u0, b0); m.AppendTriangle(b3, u3, u0);
                return m;
            }

            var meshes = new List<DMesh3> {
                MakePrism(-2, 2, -2, 2, 0, 2),       // base prism
                MakePrism(-1, 2, -1, 1, 0, 2),       // coplanar top/bottom + transverse walls along dir
                MakePrism(-0.5, 1, -1.5, 1.5, -1, 3), // cuts through both along dir (multiple collinear points on segments)
                MakePrism(2, 4, -2, 2, 0, 2)         // flush-touching along dir edge (single-segment touch)
            };

            bool prevCheck = ExactMeshArrangement.CheckPrefilterOnThisThread;
            ExactMeshArrangement.CheckPrefilterOnThisThread = true;
            try {
                var op = new ExactMeshBoolean(meshes, Ops.Union);
                Assert.True(op.Compute(), op.Error);
                DMesh3 first = new DMesh3(op.Result);
                ResultChecks.AssertClean(first);
                Assert.True(op.Arrangement.PrefilterChecked > 0 || op.Arrangement.IntersectingPairs > 0);

                // Reuse on same instance.
                Assert.True(op.Compute(), op.Error);
                Assert.Equal("", Invariance.Difference(first, op.Result));

                // Serial orders {0, -1, 1} must match parallel bit-for-bit.
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                try {
                    foreach (int order in new[] { 0, -1, 1 }) {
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

                // Exact similarity invariance (including scale/axis-swaps/reflections).
                double baseVol = Invariance.Volume(first);
                foreach (Similarity sim in Similarity.All()) {
                    List<DMesh3> tm = meshes.Select(m => Invariance.Transformed(m, sim)).ToList();
                    var sop = new ExactMeshBoolean(tm, Ops.Union);
                    Assert.True(sop.Compute(), $"{sim.Name}: {sop.Error}");
                    ResultChecks.AssertClosed(sop.Result);
                    DMesh3 back = Invariance.MappedBack(sop.Result, sim);
                    if (sim.IsExact)
                        Assert.Equal("", Invariance.Difference(first, back));
                    else {
                        double tol = Math.Max(1e-8, 200 * sim.Resolution(6.0));
                        Assert.True(Math.Abs(baseVol - Invariance.Volume(back)) <= tol * Math.Max(1.0, baseVol),
                            $"{sim.Name}: volume {Invariance.Volume(back)} vs {baseVol}");
                    }
                }
            } finally {
                ExactMeshArrangement.CheckPrefilterOnThisThread = prevCheck;
            }
        }

        [Fact]
        public void ClipInto_AllBoundaryEarlyOutsAndDisableFilters_ExactMatch()
        {
            // Base coplanar triangle t = (0,0,0)-(4,0,0)-(0,4,0) and a collection of coplanar triangles
            // covering every clip_into branch with PreDecideCoplanar = false:
            //   - strictly outside edge 0, edge 1, edge 2 (opk < 0 && oqk < 0)
            //   - lying along boundary edges 0, 1, 2 (opk == 0 && oqk == 0; kills < -> <=)
            //   - touching a single corner only (kills oc > -> >= and lo == hi)
            //   - strictly inside (pIn && qIn, both orientations)
            //   - crossing two edges, and starting on a corner and exiting opposite edge (kills between_points)
            var mA = new DMesh3();
            mA.AppendTriangle(mA.AppendVertex(new Vector3d(0, 0, 0)), mA.AppendVertex(new Vector3d(4, 0, 0)), mA.AppendVertex(new Vector3d(0, 4, 0)));

            var mB = new DMesh3();
            Action<Vector3d, Vector3d, Vector3d> addB = (a, b, c) =>
                mB.AppendTriangle(mB.AppendVertex(a), mB.AppendVertex(b), mB.AppendVertex(c));
            // 1. Strictly inside t (pIn && qIn)
            addB(new Vector3d(0.5, 0.5, 0), new Vector3d(1.5, 0.5, 0), new Vector3d(0.5, 1.5, 0));
            // 2. Lying along boundary edge 0 (y = 0) and extending outside
            addB(new Vector3d(1, 0, 0), new Vector3d(3, 0, 0), new Vector3d(2, -1, 0));
            // 3. Lying along boundary edge 1 (x + y = 4) and extending outside
            addB(new Vector3d(3, 1, 0), new Vector3d(1, 3, 0), new Vector3d(3, 3, 0));
            // 4. Lying along boundary edge 2 (x = 0) and extending outside
            addB(new Vector3d(0, 3, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 2, 0));
            // 5. Touching corner (0,0,0) at a single point only
            addB(new Vector3d(0, 0, 0), new Vector3d(-1, -0.5, 0), new Vector3d(-0.5, -1, 0));
            // 6. Touching corner (4,0,0) with an edge collinear with (4,0)-(0,0) starting at (4,0)
            addB(new Vector3d(4, 0, 0), new Vector3d(5, 0, 0), new Vector3d(4.5, -1, 0));
            // 7. Crossing two edges (edge 0 and edge 1) with both endpoints outside
            addB(new Vector3d(2, -1, 0), new Vector3d(3, 2, 0), new Vector3d(5, -1, 0));
            // 8. Passing through corner (0,0) and exiting edge 1 (between_points inclusive corner + edge crossing)
            addB(new Vector3d(-1, -1, 0), new Vector3d(3, 3, 0), new Vector3d(2, 4, 0));
            // 9. Partial boundary-edge overlap (-1,0)-(2,0) with p outside and q strictly inside edge 0 (oc0=oc1=0, oc2>0; kills oc >= 0)
            addB(new Vector3d(-1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, -1, 0));
            // 10. Descending-order edges passing strictly through c1=(4,0) and c2=(0,4) (kills oc1/oc2 == 0 and strictly_between_points p > q)
            addB(new Vector3d(5, -1, 0), new Vector3d(-1, 5, 0), new Vector3d(5, 5, 0));
            // 11-13. Strictly outside all three edges (separating edge / separating line early-outs)
            addB(new Vector3d(3, 3, 0), new Vector3d(5, 3, 0), new Vector3d(4, 5, 0));
            addB(new Vector3d(-3, 1, 0), new Vector3d(-1, 1, 0), new Vector3d(-2, 3, 0));
            addB(new Vector3d(1, -3, 0), new Vector3d(3, -3, 0), new Vector3d(2, -1, 0));

            var arr = new ExactMeshArrangement(new List<DMesh3> { mA, mB }) { PreDecideCoplanar = false };
            arr.Compute();
            var exactArr = new ExactMeshArrangement(new List<DMesh3> { mA, mB }) { PreDecideCoplanar = false, DisableFilters = true };
            exactArr.Compute();

            // Triangles 1..10 intersect mA; triangles 11..13 are strictly outside (separating-edge / separating-line early-outs).
            Assert.Equal(10, arr.IntersectingPairs);
            Assert.Equal(10, arr.Triangles[0].Coplanar.Count);
            Assert.Equal(exactArr.Output.Count, arr.Output.Count);
            Assert.Equal(exactArr.PredictedPieces, arr.PredictedPieces);
            Assert.Equal(exactArr.IntersectingPairs, arr.IntersectingPairs);
            Assert.Equal(exactArr.SegmentCrossings, arr.SegmentCrossings);
            Assert.True(arr.Triangles[0].Segments.Count >= 6);
            // Triangle #9 contributes boundary segment (0,0,0)-(2,0,0) on edge 0 of mA (kills M6 oc >= 0);
            // triangles #3 and #4 contribute (1,3,0)-(3,1,0) on edge 1 and (0,1,0)-(0,3,0) on edge 2 (kill M4 opk <= 0 && oqk <= 0 on all three edges).
            bool hasEdge0Seg02 = false, hasEdge1Seg13 = false, hasEdge2Seg01 = false;
            foreach (var s in arr.Triangles[0].Segments) {
                Assert.True(arr.ComparePoints(s.P, s.Q) < 0);
                Vector3d sp = arr.PointToVector(s.P), sq = arr.PointToVector(s.Q);
                if (sp.x == 0.0 && sp.y == 0.0 && sq.x == 2.0 && sq.y == 0.0)
                    hasEdge0Seg02 = true;
                if (sp.x == 1.0 && sp.y == 3.0 && sq.x == 3.0 && sq.y == 1.0)
                    hasEdge1Seg13 = true;
                if (sp.x == 0.0 && sp.y == 1.0 && sq.x == 0.0 && sq.y == 3.0)
                    hasEdge2Seg01 = true;
            }
            Assert.True(hasEdge0Seg02, "expected boundary overlap segment (0,0,0)-(2,0,0) on edge 0 of mA");
            Assert.True(hasEdge1Seg13, "expected boundary overlap segment (1,3,0)-(3,1,0) on edge 1 of mA");
            Assert.True(hasEdge2Seg01, "expected boundary overlap segment (0,1,0)-(0,3,0) on edge 2 of mA");

            // Reuse on the same arrangement instance.
            int baseOut = arr.Output.Count;
            long basePred = arr.PredictedPieces;
            arr.Compute();
            Assert.Equal(baseOut, arr.Output.Count);
            Assert.Equal(basePred, arr.PredictedPieces);
        }

        [Fact]
        public void GhostPoints_ForEachGhost_SingleAndMultiCell_ExactReuseDeterminismAndSimilarity()
        {
            // A large subdivided top face (4x4 grid of quads -> interior flat edges producing ghost segments!)
            // unioned with an overlapping slab (single-cell < 16 real segments on small faces) AND transverse
            // pins cutting across the coplanar z = 1 plane (multi-cell >= 16 real segments on the big face):
            //   - Pin A covers [0.5, 1.5] x [1.5, 2.0]: its real edge on y = 2 strictly contains ghost endpoint (1, 2, 1),
            //     strictly inside upper-left triangle (0,0)-(4,4)-(0,4) (kills dropping o1/o2 == 0 in test_ghost_against_real).
            //   - Pin B covers [0.25, 0.75] x [2.5, 3.0]: its real edge on y = 3 is collinear with ghost (1,3)-(2,3),
            //     whose endpoints (1,3,1) and (2,3,1) lie strictly OUTSIDE [0.25, 0.75] (kills strictly_between_points -> true).
            DMesh3 MakeSubdividedBox(double x0, double y0, double z0, double x1, double y1, double z1, int nx, int ny)
            {
                var m = new DMesh3();
                int[,] bot = new int[nx + 1, ny + 1];
                int[,] top = new int[nx + 1, ny + 1];
                for (int ix = 0; ix <= nx; ++ix)
                    for (int iy = 0; iy <= ny; ++iy) {
                        double x = x0 + (x1 - x0) * ix / nx;
                        double y = y0 + (y1 - y0) * iy / ny;
                        bot[ix, iy] = m.AppendVertex(new Vector3d(x, y, z0));
                        top[ix, iy] = m.AppendVertex(new Vector3d(x, y, z1));
                    }
                for (int ix = 0; ix < nx; ++ix)
                    for (int iy = 0; iy < ny; ++iy) {
                        m.AppendTriangle(bot[ix, iy], bot[ix, iy + 1], bot[ix + 1, iy + 1]);
                        m.AppendTriangle(bot[ix, iy], bot[ix + 1, iy + 1], bot[ix + 1, iy]);
                        m.AppendTriangle(top[ix, iy], top[ix + 1, iy], top[ix + 1, iy + 1]);
                        m.AppendTriangle(top[ix, iy], top[ix + 1, iy + 1], top[ix, iy + 1]);
                    }
                for (int ix = 0; ix < nx; ++ix) {
                    m.AppendTriangle(bot[ix, 0], bot[ix + 1, 0], top[ix + 1, 0]);
                    m.AppendTriangle(bot[ix, 0], top[ix + 1, 0], top[ix, 0]);
                    m.AppendTriangle(bot[ix + 1, ny], bot[ix, ny], top[ix, ny]);
                    m.AppendTriangle(bot[ix + 1, ny], top[ix, ny], top[ix + 1, ny]);
                }
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(bot[0, iy + 1], bot[0, iy], top[0, iy]);
                    m.AppendTriangle(bot[0, iy + 1], top[0, iy], top[0, iy + 1]);
                    m.AppendTriangle(bot[nx, iy], bot[nx, iy + 1], top[nx, iy + 1]);
                    m.AppendTriangle(bot[nx, iy], top[nx, iy + 1], top[nx, iy]);
                }
                return m;
            }

            var meshes = new List<DMesh3> {
                Box(0, 0, 0, 4, 4, 1),                      // coarse slab with 2 big top triangles (gets >= 16 real segments + ghosts)
                MakeSubdividedBox(0, 0, 0, 4, 4, 1, 4, 4),  // same-plane subdivided slab (creates embedded flat-edge ghosts on z = 1)
                Box(0.5, 1.5, 0.5, 1.5, 2.0, 1.5),          // Pin A: real edge y = 2 strictly contains ghost endpoint (1, 2, 1)
                Box(0.25, 2.5, 0.5, 0.75, 3.0, 1.5)         // Pin B: real edge y = 3 collinear-outside ghost endpoint (1, 3, 1)
            };
            // Add 9 disjoint pins (6 lower-right, 3 upper-left) so both coarse top triangles hit multi-cell BoxGrid2 (>= 16 real segments)
            // without touching (1, 3, 1) in the upper-left triangle.
            double extraPinVol = 1.0 * 0.5 * 0.5 + 0.5 * 0.5 * 0.5; // Pin A (1*0.5*0.5=0.25) + Pin B (0.5*0.5*0.5=0.125)
            double[,] extraPins = {
                { 1.25, 0.25, 1.75, 0.75 }, { 2.25, 0.25, 2.75, 0.75 }, { 3.25, 0.25, 3.75, 0.75 },
                { 2.25, 1.25, 2.75, 1.75 }, { 3.25, 1.25, 3.75, 1.75 }, { 3.25, 2.25, 3.75, 2.75 },
                { 0.25, 3.25, 0.75, 3.75 }, { 1.25, 3.25, 1.75, 3.75 }, { 2.25, 3.25, 2.75, 3.75 }
            };
            for (int k = 0; k < extraPins.GetLength(0); ++k) {
                double x0 = extraPins[k, 0], y0 = extraPins[k, 1], x1 = extraPins[k, 2], y1 = extraPins[k, 3];
                meshes.Add(Box(x0, y0, 0.5, x1, y1, 1.5));
                extraPinVol += (x1 - x0) * (y1 - y0) * 0.5;
            }
            double expectedVol = 16.0 + extraPinVol;

            var op = new ExactMeshBoolean(meshes, Ops.Union) { ArrangementLinearCoplanarPairs = false, KeepArrangementTouch = true };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = new DMesh3(op.Result);
            ResultChecks.AssertClean(first);
            Assert.Equal(expectedVol, Invariance.Volume(first), 9);

            // Default Stage 5 path must match the legacy ghost_points result bit-for-bit.
            var opDefault = new ExactMeshBoolean(meshes, Ops.Union);
            Assert.True(opDefault.Compute(), opDefault.Error);
            Assert.Equal("", Invariance.Difference(first, opDefault.Result));

            // Verify coarse upper-left top triangle (z = 1, containing (0, 4, 1)) recorded ghost endpoint (1, 2, 1)
            // on Pin A's real edge, did NOT record exterior collinear ghost endpoint (1, 3, 1), and ran multi-cell BoxGrid2.
            ExactMeshArrangement arr = op.Arrangement;
            int multiCellFaces = 0, singleCellFaces = 0;
            bool checkedUpperLeft = false;
            foreach (var t in arr.Triangles) {
                if (t.Segments.Count >= 16) multiCellFaces++;
                else if (t.Segments.Count > 0) singleCellFaces++;
                if (t.Mesh == 0 && t.V0.z == 1.0 && t.V1.z == 1.0 && t.V2.z == 1.0
                    && (t.V0.y == 4.0 && t.V0.x == 0.0 || t.V1.y == 4.0 && t.V1.x == 0.0 || t.V2.y == 4.0 && t.V2.x == 0.0)) {
                    checkedUpperLeft = true;
                    Assert.True(t.Segments.Count >= 16, $"expected >= 16 real segments on upper-left top tri, got {t.Segments.Count}");
                    bool has12 = false, has13 = false;
                    foreach (int pid in t.Points) {
                        Vector3d p = arr.PointToVector(pid);
                        if (p.x == 1.0 && p.y == 2.0 && p.z == 1.0) has12 = true;
                        if (p.x == 1.0 && p.y == 3.0 && p.z == 1.0) has13 = true;
                    }
                    Assert.True(has12, "missing ghost endpoint (1,2,1) strictly inside Pin A's real segment");
                    Assert.False(has13, "unexpected exterior collinear ghost endpoint (1,3,1) outside Pin B's real segment");
                }
            }
            Assert.True(checkedUpperLeft, "did not locate coarse slab upper-left top triangle");
            Assert.True(multiCellFaces > 0, "expected >= 1 face hitting multi-cell ForEachGhost path");
            Assert.True(singleCellFaces > 0, "expected >= 1 face hitting single-cell ForEachGhost path");

            // Dedicated o1-only ghost endpoint check: build a closed box whose top face z = 1 has interior vertex v = (1, 2, 1)
            // connected only to (0,2) [skipped via a.P == g.P against Pin's real segment (0,2)-(2,2)] and to vertices
            // (4,0), (4,2), (4,4), (0,4) whose ComparePoints order_keys are all strictly greater than v's (2.51),
            // so EVERY non-skipped ghost touching (1,2,1) has g.P == (1,2,1) and NONE has g.Q == (1,2,1) (kills dropping o1 == 0).
            var o1Box = new DMesh3();
            int b00 = o1Box.AppendVertex(new Vector3d(0, 0, 0)), b40 = o1Box.AppendVertex(new Vector3d(4, 0, 0));
            int b44 = o1Box.AppendVertex(new Vector3d(4, 4, 0)), b04 = o1Box.AppendVertex(new Vector3d(0, 4, 0));
            int t00 = o1Box.AppendVertex(new Vector3d(0, 0, 1)), t40 = o1Box.AppendVertex(new Vector3d(4, 0, 1));
            int t42 = o1Box.AppendVertex(new Vector3d(4, 2, 1)), t44 = o1Box.AppendVertex(new Vector3d(4, 4, 1));
            int t04 = o1Box.AppendVertex(new Vector3d(0, 4, 1)), t02 = o1Box.AppendVertex(new Vector3d(0, 2, 1));
            int tv = o1Box.AppendVertex(new Vector3d(1, 2, 1));
            // Bottom (z = 0, normal -Z)
            o1Box.AppendTriangle(b00, b04, b44); o1Box.AppendTriangle(b00, b44, b40);
            // Top (z = 1, normal +Z): (0,0)-(4,0)-(0,2), (4,0)-(1,2)-(0,2), (4,0)-(4,2)-(1,2), (1,2)-(4,2)-(4,4), (1,2)-(4,4)-(0,4), (0,2)-(1,2)-(0,4)
            o1Box.AppendTriangle(t00, t40, t02);
            o1Box.AppendTriangle(t40, tv, t02);
            o1Box.AppendTriangle(t40, t42, tv);
            o1Box.AppendTriangle(tv, t42, t44);
            o1Box.AppendTriangle(tv, t44, t04);
            o1Box.AppendTriangle(t02, tv, t04);
            // Four side walls (watertight matching split edges at t02 and t42)
            o1Box.AppendTriangle(b00, b40, t40); o1Box.AppendTriangle(b00, t40, t00);
            o1Box.AppendTriangle(b40, b44, t42); o1Box.AppendTriangle(b44, t44, t42); o1Box.AppendTriangle(b40, t42, t40);
            o1Box.AppendTriangle(b44, b04, t04); o1Box.AppendTriangle(b44, t04, t44);
            o1Box.AppendTriangle(b04, b00, t02); o1Box.AppendTriangle(b00, t00, t02); o1Box.AppendTriangle(b04, t02, t04);
            ResultChecks.AssertClean(o1Box);

            var o1Op = new ExactMeshBoolean(new List<DMesh3> {
                Box(0, 0, 0, 4, 4, 1),
                o1Box,
                Box(0, 1.5, 0.75, 2.0, 2.0, 1.75)  // north wall diagonal crosses z=1 at x=1.5: real segment (0,2)-(1.5,2) shares (0,2) with ghost (0,2)-(1,2)
            }, Ops.Union) { ArrangementLinearCoplanarPairs = false, KeepArrangementTouch = true };
            Assert.True(o1Op.Compute(), o1Op.Error);
            ResultChecks.AssertClean(o1Op.Result);
            bool foundO1Point = false;
            foreach (var t in o1Op.Arrangement.Triangles) {
                if (t.Mesh == 0 && t.V0.z == 1.0 && t.V1.z == 1.0 && t.V2.z == 1.0
                    && (t.V0.y == 4.0 && t.V0.x == 0.0 || t.V1.y == 4.0 && t.V1.x == 0.0 || t.V2.y == 4.0 && t.V2.x == 0.0)) {
                    foreach (int pid in t.Points) {
                        Vector3d p = o1Op.Arrangement.PointToVector(pid);
                        if (p.x == 1.0 && p.y == 2.0 && p.z == 1.0) foundO1Point = true;
                    }
                }
            }
            Assert.True(foundO1Point, "expected o1 == 0 branch in test_ghost_against_real to add ghost g.P = (1,2,1)");

            // Symmetric o2-only ghost endpoint check: build a closed box on [0,4]x[0,4]x[0,1] whose top face z = 1
            // has interior vertex (3, 2, 1) (Alpha.p = 5.08) connected only to (4, 2, 1) [skipped via a.Q == g.Q against
            // Pin's real segment (2.5, 2)-(4, 2)] and to (0, 4, 1), (0, 2, 1), (0, 0, 1) whose Alpha.p keys are all < 5.08,
            // so EVERY non-skipped ghost touching (3, 2, 1) has g.Q == (3, 2, 1) and NONE has g.P == (3, 2, 1) (kills dropping o2 == 0).
            var o2Box = new DMesh3();
            int ob00 = o2Box.AppendVertex(new Vector3d(0, 0, 0)), ob40 = o2Box.AppendVertex(new Vector3d(4, 0, 0));
            int ob44 = o2Box.AppendVertex(new Vector3d(4, 4, 0)), ob04 = o2Box.AppendVertex(new Vector3d(0, 4, 0));
            int ot00 = o2Box.AppendVertex(new Vector3d(0, 0, 1)), ot40 = o2Box.AppendVertex(new Vector3d(4, 0, 1));
            int ot42 = o2Box.AppendVertex(new Vector3d(4, 2, 1)), ot44 = o2Box.AppendVertex(new Vector3d(4, 4, 1));
            int ot04 = o2Box.AppendVertex(new Vector3d(0, 4, 1)), ot02 = o2Box.AppendVertex(new Vector3d(0, 2, 1));
            int otv = o2Box.AppendVertex(new Vector3d(3, 2, 1));
            // Bottom (z = 0, normal -Z)
            o2Box.AppendTriangle(ob00, ob04, ob44); o2Box.AppendTriangle(ob00, ob44, ob40);
            // Top (z = 1, normal +Z)
            o2Box.AppendTriangle(ot44, ot04, ot42);
            o2Box.AppendTriangle(ot04, otv, ot42);
            o2Box.AppendTriangle(ot04, ot02, otv);
            o2Box.AppendTriangle(ot02, ot00, otv);
            o2Box.AppendTriangle(ot00, ot42, otv);
            o2Box.AppendTriangle(ot00, ot40, ot42);
            // Four side walls (watertight matching split edges at ot02 and ot42)
            o2Box.AppendTriangle(ob00, ob40, ot40); o2Box.AppendTriangle(ob00, ot40, ot00);
            o2Box.AppendTriangle(ob40, ob44, ot42); o2Box.AppendTriangle(ob44, ot44, ot42); o2Box.AppendTriangle(ob40, ot42, ot40);
            o2Box.AppendTriangle(ob44, ob04, ot04); o2Box.AppendTriangle(ob44, ot04, ot44);
            o2Box.AppendTriangle(ob04, ob00, ot02); o2Box.AppendTriangle(ob00, ot00, ot02); o2Box.AppendTriangle(ob04, ot02, ot04);
            ResultChecks.AssertClean(o2Box);
            var o2Op = new ExactMeshBoolean(new List<DMesh3> {
                Box(0, 0, 0, 4, 4, 1),
                o2Box,
                Box(2.0, 2.0, 0.75, 4.0, 2.5, 1.75)  // south wall diagonal crosses z=1 at x=2.5: real segment (2.5,2)-(4,2) shares (4,2) with ghost (3,2)-(4,2)
            }, Ops.Union) { ArrangementLinearCoplanarPairs = false, KeepArrangementTouch = true };
            Assert.True(o2Op.Compute(), o2Op.Error);
            ResultChecks.AssertClean(o2Op.Result);
            bool foundO2Point = false;
            foreach (var t in o2Op.Arrangement.Triangles) {
                if (t.Mesh == 0 && t.V0.z == 1.0 && t.V1.z == 1.0 && t.V2.z == 1.0
                    && (t.V0.y == 0.0 && t.V0.x == 4.0 || t.V1.y == 0.0 && t.V1.x == 4.0 || t.V2.y == 0.0 && t.V2.x == 4.0)) {
                    foreach (int pid in t.Points) {
                        Vector3d p = o2Op.Arrangement.PointToVector(pid);
                        if (p.x == 3.0 && p.y == 2.0 && p.z == 1.0) foundO2Point = true;
                    }
                }
            }
            Assert.True(foundO2Point, "expected o2 == 0 branch in test_ghost_against_real to add ghost g.Q = (3,2,1)");

            // Reuse.
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));

            // Serial orders {0, -1, 1} must match parallel bit-for-bit.
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 1 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var ser = new ExactMeshBoolean(meshes, Ops.Union) { ArrangementLinearCoplanarPairs = false };
                    Assert.True(ser.Compute(), ser.Error);
                    Assert.Equal("", Invariance.Difference(first, ser.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Similarity.All() invariance.
            double baseVol = Invariance.Volume(first);
            foreach (Similarity sim in Similarity.All()) {
                List<DMesh3> tm = meshes.Select(m => Invariance.Transformed(m, sim)).ToList();
                var sop = new ExactMeshBoolean(tm, Ops.Union) { ArrangementLinearCoplanarPairs = false };
                Assert.True(sop.Compute(), $"{sim.Name}: {sop.Error}");
                ResultChecks.AssertClosed(sop.Result);
                DMesh3 back = Invariance.MappedBack(sop.Result, sim);
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(first, back));
                else {
                    double tol = Math.Max(1e-8, 200 * sim.Resolution(4.0));
                    Assert.True(Math.Abs(baseVol - Invariance.Volume(back)) <= tol * Math.Max(1.0, baseVol),
                        $"{sim.Name}: volume {Invariance.Volume(back)} vs {baseVol}");
                }
            }
        }
    }
}
