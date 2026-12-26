// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for cancellation and instance-reuse defects from #3930 Wave B:
    /// GuardedRemesh / Remesher.CheckedPasses rollback on cancel, MeshGeodesicDistance and
    /// VectorHeatMethod cache key on Mesh reference, MeshOffset RefineUncertified cancel status
    /// and reason, RemesherPro queue reset on cancel, MeshAutoRepair pre-cancel and crack-stage
    /// cancel, SmoothedHoleFill / MinimalHoleFill reuse reset, and MeshAlphaWrap reuse reset.
    /// </summary>
    public class CancelAndReuseFaultTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeBoxWithHole(double size = 2.0, int divs = 3)
        {
            DMesh3 m = MakeBox(0, 0, 0, size, size, size, divs);
            int removeTid = -1;
            double bestDist = double.MaxValue;
            Vector3d target = new Vector3d(0.5 * size, 0.5 * size, size);
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                if (c.z > size - 1e-6) {
                    double d = c.DistanceSquared(target);
                    if (d < bestDist) { bestDist = d; removeTid = tid; }
                }
            }
            Assert.True(removeTid >= 0);
            m.RemoveTriangle(removeTid, false, false);
            return m;
        }

        static DMesh3 MakeThinTube(int slices, double height, double outerR, double wall, int rings)
        {
            double innerR = outerR - wall;
            var m = new DMesh3();
            int[,] outV = new int[rings + 1, slices];
            int[,] inV = new int[rings + 1, slices];
            for (int r = 0; r <= rings; ++r) {
                double z = height * r / rings;
                for (int s = 0; s < slices; ++s) {
                    double a = 2.0 * Math.PI * s / slices;
                    double c = Math.Cos(a), sn = Math.Sin(a);
                    outV[r, s] = m.AppendVertex(new Vector3d(outerR * c, outerR * sn, z));
                    inV[r, s] = m.AppendVertex(new Vector3d(innerR * c, innerR * sn, z));
                }
            }
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    int s1 = (s + 1) % slices;
                    m.AppendTriangle(outV[r, s], outV[r, s1], outV[r + 1, s1]);
                    m.AppendTriangle(outV[r, s], outV[r + 1, s1], outV[r + 1, s]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s1], inV[r, s1]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s], inV[r + 1, s1]);
                }
            }
            for (int s = 0; s < slices; ++s) {
                int s1 = (s + 1) % slices;
                m.AppendTriangle(outV[0, s], inV[0, s1], outV[0, s1]);
                m.AppendTriangle(outV[0, s], inV[0, s], inV[0, s1]);
                m.AppendTriangle(outV[rings, s], outV[rings, s1], inV[rings, s1]);
                m.AppendTriangle(outV[rings, s], inV[rings, s1], inV[rings, s]);
            }
            return m;
        }

        [Fact]
        public void GuardedRemesh_CancelDuringCheckedPassAttempt0_RollsBackWithoutSelfIntersections()
        {
            DMesh3 tube = MakeThinTube(16, 4.0, 1.0, 0.05, 6);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(tube));

            Func<DMesh3, Remesher> makeBase = m => {
                var r = new Remesher(m) {
                    EnableFlips = true,
                    EnableCollapses = true,
                    EnableSplits = true,
                    EnableSmoothing = true,
                    SmoothSpeedT = 0.5,
                    MinTriangleQuality = 0.2
                };
                r.SetTargetEdgeLength(0.8);
                return r;
            };
            Action<Remesher> passes = r => { for (int i = 0; i < 15; ++i) r.BasicRemeshPass(); };

            var mesh = new DMesh3(tube);
            int makeCalls = 0;
            bool cancelFired = false;
            int rerunPolls = 0;

            GuardedRemeshStatus status = GuardedRemesh.Run(mesh,
                x => {
                    int call = ++makeCalls;
                    var r = makeBase(x);
                    if (call >= 2) {
                        r.Progress = new ProgressCancel(() => {
                            if (cancelFired) return true;
                            if ((++rerunPolls & 63) == 0 && MeshRepairMetrics.HasSelfIntersections(x)) {
                                cancelFired = true;
                                return true;
                            }
                            return false;
                        });
                    }
                    return r;
                },
                passes,
                maxRerunTriangles: 0,
                maxRerunWork: 0,
                out _);

            Assert.True(cancelFired, "Expected rerun to cancel once unguarded attempt 0 produced a self-intersection");
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, status);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(mesh),
                "GuardedRemesh returned GuardedRerun with self-intersections left from cancelled attempt 0");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        [Fact]
        public void MeshGeodesicDistance_ReuseDifferentMeshSameTimestamp_Recomputes()
        {
            DMesh3 smallBox = MakeBox(0, 0, 0, 1, 1, 1, 2);
            DMesh3 largeBox = MakeBox(0, 0, 0, 10, 10, 10, 2);
            Assert.Equal(smallBox.ShapeTimestamp, largeBox.ShapeTimestamp);

            // MeshGeodesicDistance: assigning a different mesh with equal ShapeTimestamp must rebuild cache.
            var gd = new MeshGeodesicDistance(smallBox);
            Assert.True(gd.Compute(new[] { 0 }));
            double smallMax = gd.Distance.Max();

            // Swapping Mesh before recomputing must invalidate TracePath too.
            gd.Mesh = largeBox;
            Assert.Throws<InvalidOperationException>(() => gd.TracePath(largeBox.VertexCount - 1));

            Assert.True(gd.Compute(new[] { 0 }));
            var gdFresh = new MeshGeodesicDistance(largeBox);
            Assert.True(gdFresh.Compute(new[] { 0 }));
            Assert.Equal(gdFresh.Distance.Max(), gd.Distance.Max(), 12);
            Assert.True(gd.Distance.Max() > 5.0 * smallMax);

            // Unit-scale MU cache (scaleExp != 0 on large 2^10 box) must also invalidate when swapping Mesh.
            DMesh3 pow2BoxA = MakeBox(0, 0, 0, 1024, 1024, 1024, 2);
            DMesh3 pow2BoxB = MakeBox(0, 0, 0, 2048, 2048, 2048, 2);
            Assert.Equal(pow2BoxA.ShapeTimestamp, pow2BoxB.ShapeTimestamp);
            var gdScaled = new MeshGeodesicDistance(pow2BoxA);
            Assert.True(gdScaled.Compute(new[] { 0 }));
            var pathA = gdScaled.TracePath(pow2BoxA.VertexCount - 1);
            Assert.True(pathA.Count >= 2);
            gdScaled.Mesh = pow2BoxB;
            Assert.True(gdScaled.Compute(new[] { 0 }));
            var pathB = gdScaled.TracePath(pow2BoxB.VertexCount - 1);
            Assert.True(pathB.Count >= 2);
            Assert.True(pathB[0].Distance(pow2BoxB.GetVertex(pow2BoxB.VertexCount - 1)) < 1e-6);

            // Similarity.All invariance on reused MeshGeodesicDistance: bit-exact match with fresh instance
            // on every transform, and bit-exact scaling on 2^k scales.
            double refMax = gdFresh.Distance.Max();
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(largeBox, s);
                gd.Mesh = transformed;
                Assert.True(gd.Compute(new[] { 0 }));
                var freshT = new MeshGeodesicDistance(transformed);
                Assert.True(freshT.Compute(new[] { 0 }));
                Assert.Equal(freshT.Distance.Max(), gd.Distance.Max());
                if (s.IsExact)
                    Assert.Equal(refMax, gd.Distance.Max() / s.Scale);
            }
        }

        [Fact]
        public void MeshOffset_CancelDuringRefineUncertified_ReturnsCancelledWithoutFalseTopologyReason()
        {
            DMesh3 tilted = MakeBox(-1, -1, -1, 1, 1, 1, 2);
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 0.7, 0.3).Normalized, 33.0);
            foreach (int vid in tilted.VertexIndices())
                tilted.SetVertex(vid, rot * tilted.GetVertex(vid));

            double d = 0.25;
            int baselinePolls = 0;
            var baseline = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { baselinePolls++; return false; }
            };
            Assert.True(baseline.Compute());
            Assert.True(baseline.RefineRounds >= 1, "Tilted box must trigger RefineUncertified");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(baseline.Result, checkSelfIntersections: true));

            // Determinism check: parallel run matches serial run on uncancelled RefineUncertified.
            var baselinePar = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = true,
                BandTolerance = 0.02 * d,
            };
            Assert.True(baselinePar.Compute());
            Assert.Equal("", Invariance.Difference(baseline.Result, baselinePar.Result));

            // Cancel inside refine_uncertified with CheckMissingSurface = false -> must return Cancelled, not Success.
            int cut = baselinePolls - 10;
            int p = 0;
            bool fired = false;
            var offNoMiss = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { if (p++ >= cut) { fired = true; return true; } return false; }
            };
            Assert.False(offNoMiss.Compute());
            Assert.True(fired);
            Assert.Equal(MeshOffset.Status.Cancelled, offNoMiss.ResultStatus);
            Assert.Equal("", offNoMiss.RefineRejectReason);

            // Cancel inside refine_uncertified with default CheckMissingSurface = true -> no false topology reason.
            int p2 = 0;
            bool fired2 = false;
            var offDefault = new MeshOffset(tilted, d) {
                RefineMissingSurface = false,
                CheckMissingSurface = true,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { if (p2++ >= cut) { fired2 = true; return true; } return false; }
            };
            Assert.False(offDefault.Compute());
            Assert.True(fired2);
            Assert.Equal(MeshOffset.Status.Cancelled, offDefault.ResultStatus);
            Assert.Equal("", offDefault.RefineRejectReason);
        }

        [Fact]
        public void RemesherPro_CancelMidPass_SecondRunMatchesFreshInstance()
        {
            // RemeshIteration cancel mid-pass.
            DMesh3 meshA = MakeBox(0, 0, 0, 2, 2, 2, 8);
            int polls = 0;
            var rpA = new RemesherPro(meshA);
            rpA.SetTargetEdgeLength(0.15);
            rpA.Progress = new ProgressCancel(() => ++polls >= 5);
            rpA.RemeshIteration();

            DMesh3 meshB = new DMesh3(meshA);
            Assert.Equal("", Invariance.Difference(meshA, meshB));

            rpA.Progress = null;
            rpA.RemeshIteration();

            var rpB = new RemesherPro(meshB);
            rpB.SetTargetEdgeLength(0.15);
            rpB.RemeshIteration();

            Assert.Equal("", Invariance.Difference(meshA, meshB));

            // FastSplitIteration cancel mid-pass.
            DMesh3 splitA = MakeBox(0, 0, 0, 2, 2, 2, 4);
            int splitPolls = 0;
            var spA = new RemesherPro(splitA);
            spA.SetTargetEdgeLength(0.15);
            spA.Progress = new ProgressCancel(() => ++splitPolls >= 5);
            spA.FastSplitIteration();

            DMesh3 splitB = new DMesh3(splitA);
            spA.Progress = null;
            spA.FastSplitIteration();

            var spB = new RemesherPro(splitB);
            spB.SetTargetEdgeLength(0.15);
            spB.FastSplitIteration();

            Assert.Equal("", Invariance.Difference(splitA, splitB));
        }

        [Fact]
        public void MeshAutoRepair_PreCancelledLeavesInputUnchanged_AndCrackCancelReturnsFalse()
        {
            // Pre-cancelled Apply() must not mutate caller's mesh (not even DropMistakes).
            DMesh3 m = MakeBox(0, 0, 0, 2, 2, 2, 3);
            int firstTri = m.TriangleIndices().First();
            Index3i t0 = m.GetTriangle(firstTri);
            int dv0 = m.AppendVertex(m.GetVertex(t0.a));
            int dv1 = m.AppendVertex(m.GetVertex(t0.b));
            int dv2 = m.AppendVertex(m.GetVertex(t0.c));
            m.AppendTriangle(dv0, dv1, dv2);

            var before = new DMesh3(m);
            var ar = new MeshAutoRepair(m) { Progress = new ProgressCancel(() => true) };
            Assert.False(ar.Apply());
            Assert.Equal("", Invariance.Difference(before, m));

            // Cancelled right after repair_cracks closes (or sees closed) mesh must return false, not goto all_done -> true.
            DMesh3 closedMesh = MakeBox(0, 0, 0, 2, 2, 2, 2);
            bool sawCracksStage = false;
            bool cancelAfterCracks = false;
            var arCrack = new MeshAutoRepair(closedMesh) {
                Progress = new ProgressCancel(() => cancelAfterCracks),
                OnStage = (name, _) => {
                    if (name == "cracks_unique") {
                        sawCracksStage = true;
                        cancelAfterCracks = true;
                    }
                }
            };
            Assert.False(arCrack.Apply());
            Assert.True(sawCracksStage);
        }

        [Fact]
        public void HoleFillers_ReuseAfterSuccess_ResetsFillOutputsOnEarlyFailure()
        {
            // SmoothedHoleFill: second Apply() on now-closed mesh must clear FillTriangles/FillVertices and counters.
            DMesh3 m1 = MakeBoxWithHole(2.0, 3);
            var shf = new SmoothedHoleFill(m1);
            Assert.True(shf.Apply());
            Assert.NotEmpty(shf.FillTriangles);
            Assert.True(shf.AttemptCount >= 1);

            Assert.False(shf.Apply());
            Assert.NotNull(shf.FillTriangles);
            Assert.Empty(shf.FillTriangles);
            Assert.NotNull(shf.FillVertices);
            Assert.Empty(shf.FillVertices);
            Assert.Equal(0, shf.AttemptCount);
            Assert.Equal(0, shf.MostTriangles);
            Assert.Equal(0.0, shf.VolumeChange);

            var shfFresh = new SmoothedHoleFill(m1);
            Assert.False(shfFresh.Apply());
            Assert.Equal(shfFresh.FillTriangles.Length, shf.FillTriangles.Length);
            Assert.Equal(shfFresh.FillVertices.Length, shf.FillVertices.Length);

            // MinimalHoleFill: second Apply() on already-filled loop must clear FillTriangles/FillVertices.
            DMesh3 m2 = MakeBoxWithHole(2.0, 3);
            EdgeLoop loop2 = new MeshBoundaryLoops(m2)[0];
            var mhf = new MinimalHoleFill(m2, loop2);
            Assert.True(mhf.Apply());
            Assert.NotEmpty(mhf.FillTriangles);

            Assert.False(mhf.Apply());
            Assert.NotNull(mhf.FillTriangles);
            Assert.Empty(mhf.FillTriangles);
            Assert.NotNull(mhf.FillVertices);
            Assert.Empty(mhf.FillVertices);

            var mhfFresh = new MinimalHoleFill(m2, loop2);
            Assert.False(mhfFresh.Apply());
            Assert.Equal(mhfFresh.FillTriangles.Length, mhf.FillTriangles.Length);
            Assert.Equal(mhfFresh.FillVertices.Length, mhf.FillVertices.Length);
        }

        [Fact]
        public void MeshAlphaWrap_ReuseOnEmptyInput_ResetsUsedAlphaAndOffset()
        {
            DMesh3 box = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var aw = new MeshAlphaWrap(box) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.True(aw.Compute());
            Assert.True(aw.UsedAlpha > 0 && aw.UsedOffset > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(aw.Result, checkSelfIntersections: true));

            aw.Mesh = new DMesh3();
            Assert.False(aw.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.EmptyInput, aw.Status);
            Assert.Equal(0.0, aw.UsedAlpha);
            Assert.Equal(0.0, aw.UsedOffset);

            var awFresh = new MeshAlphaWrap(new DMesh3()) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.False(awFresh.Compute());
            Assert.Equal(awFresh.UsedAlpha, aw.UsedAlpha);
            Assert.Equal(awFresh.UsedOffset, aw.UsedOffset);
        }
    }
}
