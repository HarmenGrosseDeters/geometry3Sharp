using System;
using System.Collections.Generic;
using System.Linq;
using BoolCmp;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    using Ops = ExactMeshBoolean.Operations;
    using Reasons = MeshRoundingRepair.RemovalReasons;

    /// <summary>
    /// Tests for #2478 lever 1 (variant 1A): when every component of the rounded mesh is already a closed
    /// sub-resolution thin shell (&lt; 4 ulps with initial degenerate triangles, or &lt; 1 ulp zero-volume) that
    /// remove_tiny_components() deletes unconditionally, MeshRoundingRepair skips repair_passes() and goes
    /// straight to the removal without reporting phantom work.
    /// Uses only pre-existing API so new_tests_on_base.py compiles and runs these tests against origin/master.
    /// </summary>
    public class MeshRoundingRepairEarlyDoomedTests
    {
        internal static DMesh3 SnapFloat32(DMesh3 m)
        {
            var outM = new DMesh3(m, false, true, false, false);
            foreach (int vid in outM.VertexIndices()) {
                Vector3d v = outM.GetVertex(vid);
                outM.SetVertex(vid, new Vector3d((float)v.x, (float)v.y, (float)v.z));
            }
            AxisAlignedBox3d b = outM.GetBounds();
            double tiny = b.MaxDim * Math.Pow(2.0, -26);
            foreach (int vid in outM.VertexIndices()) {
                Vector3d v = outM.GetVertex(vid);
                outM.SetVertex(vid, new Vector3d(
                    (v.x != 0 && Math.Abs(v.x) < tiny) ? 0.0 : v.x,
                    (v.y != 0 && Math.Abs(v.y) < tiny) ? 0.0 : v.y,
                    (v.z != 0 && Math.Abs(v.z) < tiny) ? 0.0 : v.z));
            }
            return outM;
        }

        // The #2478 procedural stand-in: fan-capped cylinder along Z (radius 0.3, height 0.8), snapped to float32
        // as abc_chained.py prepare does, shifted by 1 ulp along Z via ContactTransforms.
        internal static DMesh3 MakeFanCylinderZ(int n, double radius = 0.3, double height = 0.8)
        {
            var m = new DMesh3();
            double z0 = -0.5 * height, z1 = 0.5 * height;
            int botCenter = m.AppendVertex(new Vector3d(0, 0, z0));
            int topCenter = m.AppendVertex(new Vector3d(0, 0, z1));
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2.0 * Math.PI * i / n;
                double x = radius * Math.Cos(ang), y = radius * Math.Sin(ang);
                bot[i] = m.AppendVertex(new Vector3d(x, y, z0));
                top[i] = m.AppendVertex(new Vector3d(x, y, z1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(botCenter, bot[j], bot[i]);
                m.AppendTriangle(topCenter, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return SnapFloat32(m);
        }

        // Ordinary-valence curved thin-shell analog (max valence 6, multi-component difference, like ABC c0017).
        internal static DMesh3 MakeCorrugatedSphere(int edgeVerts)
        {
            var m = new Sphere3Generator_NormalizedCube { EdgeVertices = edgeVerts, Radius = 0.4 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d u = m.GetVertex(v).Normalized;
                double r = 0.4 * (1.0 + 0.08 * Math.Sin(18 * u.x) * Math.Sin(18 * u.y) * Math.Cos(18 * u.z));
                m.SetVertex(v, u * r);
            }
            return SnapFloat32(m);
        }

        // A closed manifold rectangular slab of thickness h in Z with a degenerate needle created by splitting a top-face
        // diagonal edge and placing the split vertex 1e-10 along that edge.
        internal static DMesh3 ThinSlabWithNeedle(Vector3d origin, double sx, double sy, double h, double needleFraction = 1e-13)
        {
            var m = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(origin, origin + new Vector3d(sx, sy, h)))
            }.Generate().MakeDMesh();
            int eid = -1;
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                Vector3d p0 = m.GetVertex(ev.a), p1 = m.GetVertex(ev.b);
                if (p0.z == origin.z + h && p1.z == origin.z + h && p0.x != p1.x && p0.y != p1.y) {
                    eid = e;
                    break;
                }
            }
            Assert.True(eid >= 0);
            Index2i ends = m.GetEdgeV(eid);
            Vector3d a = m.GetVertex(ends.a), b = m.GetVertex(ends.b);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(eid, out DMesh3.EdgeSplitInfo info));
            m.SetVertex(info.vNew, a + needleFraction * (b - a));
            Assert.True(m.IsClosed());
            return m;
        }

        // A closed, non-self-intersecting, non-degenerate tetrahedron of height h (e.g. < 1 ulp of its largest coordinate):
        // hasBad == false, InitialIntersections == 0, numerically zero volume (< 1 ulp).
        internal static void AppendZeroVolumeTet(DMesh3 m, Vector3d o, double s, double h)
        {
            int a = m.AppendVertex(o);
            int b = m.AppendVertex(o + new Vector3d(s, 0, 0));
            int c = m.AppendVertex(o + new Vector3d(0, s, 0));
            int d = m.AppendVertex(o + new Vector3d(0.25 * s, 0.25 * s, h));
            m.AppendTriangle(a, c, b);
            m.AppendTriangle(a, b, d);
            m.AppendTriangle(b, c, d);
            m.AppendTriangle(c, a, d);
        }

        /// <summary>
        /// The #2478 procedural stand-in (FanCylZ n = 2000, 1-ulp Z shift, Difference): on master this stops at the
        /// 5M pair-test budget after ~1,030 collapses; with variant 1A it skips repair_passes completely (0 pair tests,
        /// 0 evaluations, 0 collapses) and removes the single 1-ulp BelowResolution component cleanly well under 5 s.
        /// </summary>
        [Fact]
        public void FanCylZDifferenceStandIn_SkipsRepairPassesAndFailsOnMaster()
        {
            DMesh3 cyl = MakeFanCylinderZ(2000);
            ContactResult cr = ContactTransforms.Build(cyl, cyl, ContactVariant.UlpShift, 2, 1, 0);
            Assert.Null(cr.Error);

            var op = new ExactMeshBoolean(cr.A, cr.B, Ops.Difference);
            Assert.True(op.Compute(), op.Error);

            Assert.True(op.RoundingClean);
            Assert.Equal(0, op.Result.TriangleCount);
            Assert.Equal(0, op.Result.VertexCount);

            MeshRoundingRepair r = op.Rounding;
            Assert.Equal(0, r.InitialIntersections);
            Assert.Equal(4000, r.InitialDegenerate);
            Assert.Equal(0, r.RemainingIntersections);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.Equal(0, r.RemainingFalseContacts);

            // Fails on master (master hits 5,000,668 pair tests, 1,031 evaluations, 1,030 collapses, EvaluationLimitReached = true).
            Assert.False(r.EvaluationLimitReached);
            Assert.Equal(0, r.PairTests);
            Assert.Equal(0, r.ExactPairTests);
            Assert.Equal(0, r.EnumeratedNeighbours);
            Assert.Equal(0, r.Evaluations);
            Assert.Equal(0, r.Collapses);
            Assert.Equal(0, r.Flips);
            Assert.Equal(0, r.Moves);
            Assert.Equal(0, r.Zips);
            Assert.Equal(0.0, r.MaxDrift);
            Assert.Equal(0.0, r.VolumeAfter);

            Assert.Equal(1, r.RemovedComponents);
            Assert.Equal(0, r.RemovedResolvable);
            Assert.Equal(8000, r.RemovedTriangles);
            MeshRoundingRepair.RemovedComponentInfo info = Assert.Single(r.RemovedComponentInfos);
            Assert.Equal(Reasons.BelowResolution, info.Reason);
            Assert.False(info.Resolvable);
            Assert.Equal(8000, info.Triangles);
            Assert.InRange(info.ThicknessUlps, 0.99, 1.01);
        }

        /// <summary>
        /// Ordinary-valence multi-component thin-shell difference (c0017 analog) at 1-ulp and 4-ulp shift:
        /// every component is closed and BelowResolution with initial degenerates, so repair_passes is skipped
        /// completely and all components are removed with exact pre-edit metadata.
        /// </summary>
        [Theory]
        [InlineData(ContactVariant.UlpShift, 0)]
        [InlineData(ContactVariant.UlpShiftFew, 2)]
        public void MultiComponentThinShellDifference_RemovesAllBelowResolutionWithoutRepairWork(ContactVariant variant, int param)
        {
            DMesh3 sph = MakeCorrugatedSphere(12);
            ContactResult cr = ContactTransforms.Build(sph, sph, variant, 2, 1, param);
            Assert.Null(cr.Error);

            var op = new ExactMeshBoolean(cr.A, cr.B, Ops.Difference);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean);
            Assert.Equal(0, op.Result.TriangleCount);

            MeshRoundingRepair r = op.Rounding;
            Assert.True(r.InitialDegenerate > 0);
            Assert.Equal(0, r.PairTests);
            Assert.Equal(0, r.ExactPairTests);
            Assert.Equal(0, r.Evaluations);
            Assert.Equal(0, r.Collapses + r.Flips + r.Moves + r.Zips);
            Assert.False(r.EvaluationLimitReached);
            Assert.True(r.RemovedComponents > 1);
            Assert.Equal(0, r.RemovedResolvable);
            Assert.Equal(r.RemovedComponents, r.RemovedComponentInfos.Count);
            Assert.Equal(r.RemovedTriangles, r.RemovedComponentInfos.Sum(i => i.Triangles));
            Assert.All(r.RemovedComponentInfos, i => {
                Assert.Equal(Reasons.BelowResolution, i.Reason);
                Assert.False(i.Resolvable);
                Assert.True(i.ThicknessUlps < 4.0);
            });
        }

        /// <summary>
        /// A mesh whose components are one BelowResolution (&lt; 4 ulps, with initial degenerates) slab and one
        /// untouched ZeroVolume (&lt; 1 ulp, no degenerates, no intersections) sheet takes the early exit and
        /// preserves both removal reasons and exact pre-edit triangle counts.
        /// </summary>
        [Fact]
        public void BelowResolutionAndUntouchedZeroVolume_SkipsPassesAndPreservesBothReasons()
        {
            // Slab at x in [1, 1.5], y in [0, 0.5], z in [0, 2 * ulp(1.5)]: 2 ulps thick (< 4 ulps).
            double ulp = ContactTransforms.NextUp(1.5) - 1.5;
            DMesh3 m = ThinSlabWithNeedle(new Vector3d(1, 0, 0), 0.5, 0.5, 2 * ulp);
            AppendZeroVolumeTet(m, new Vector3d(3, 0, 0), 0.5, Math.Pow(2.0, -55));
            int expectedTris = m.TriangleCount;

            var r = new MeshRoundingRepair(m);
            Assert.True(r.Apply());
            Assert.Equal(0, m.TriangleCount);
            Assert.Equal(0, r.InitialIntersections);
            Assert.Equal(0, r.PairTests);
            Assert.Equal(0, r.Evaluations);
            Assert.Equal(0, r.Collapses + r.Flips + r.Moves + r.Zips);
            Assert.Equal(2, r.RemovedComponents);
            Assert.Equal(0, r.RemovedResolvable);
            Assert.Equal(expectedTris, r.RemovedTriangles);
            Assert.Equal(2, r.RemovedComponentInfos.Count);
            Assert.Equal(Reasons.BelowResolution, r.RemovedComponentInfos[0].Reason);
            Assert.False(r.RemovedComponentInfos[0].Resolvable);
            Assert.Equal(Reasons.ZeroVolume, r.RemovedComponentInfos[1].Reason);
            Assert.False(r.RemovedComponentInfos[1].Resolvable);
            Assert.Equal(4, r.RemovedComponentInfos[1].Triangles);
            Assert.InRange(r.RemovedComponentInfos[1].ThicknessUlps, 0.0, 0.1);
        }

        /// <summary>
        /// Similarity.All() invariance: 2^k scales produce bit-identical removal reasons, areas (scaled by s^2),
        /// volumes (scaled by s^3), thickness in ulps, and zero repair effort on both a FanCylZ difference and a
        /// combined BelowResolution + ZeroVolume mesh.
        /// </summary>
        [Fact]
        public void SimilarityAll_ExactBitIdentityAtPowerOfTwoScales()
        {
            DMesh3 cyl = MakeFanCylinderZ(256);
            ContactResult cr = ContactTransforms.Build(cyl, cyl, ContactVariant.UlpShift, 2, 1, 0);
            Assert.Null(cr.Error);

            // Base run at identity
            var baseOp = new ExactMeshBoolean(cr.A, cr.B, Ops.Difference);
            Assert.True(baseOp.Compute(), baseOp.Error);
            MeshRoundingRepair baseR = baseOp.Rounding;
            MeshRoundingRepair.RemovedComponentInfo baseInfo = Assert.Single(baseR.RemovedComponentInfos);
            Assert.Equal(0, baseR.PairTests);

            foreach (Similarity s in Similarity.All()) {
                if (s.IsExact == false)
                    continue;
                DMesh3 sa = Invariance.Transformed(cr.A, s);
                DMesh3 sb = Invariance.Transformed(cr.B, s);
                var op = new ExactMeshBoolean(sa, sb, Ops.Difference);
                Assert.True(op.Compute(), $"{s}: {op.Error}");
                Assert.True(op.RoundingClean, $"{s}: not clean");
                Assert.Equal(0, op.Result.TriangleCount);
                MeshRoundingRepair r = op.Rounding;
                Assert.Equal(0, r.PairTests);
                Assert.Equal(0, r.Evaluations);
                Assert.Equal(0, r.Collapses);
                Assert.Equal(baseR.RemovedComponents, r.RemovedComponents);
                Assert.Equal(baseR.RemovedTriangles, r.RemovedTriangles);
                Assert.Equal(baseR.RemovedResolvable, r.RemovedResolvable);
                MeshRoundingRepair.RemovedComponentInfo info = Assert.Single(r.RemovedComponentInfos);
                Assert.Equal(baseInfo.Reason, info.Reason);
                Assert.Equal(baseInfo.Resolvable, info.Resolvable);
                Assert.Equal(baseInfo.Triangles, info.Triangles);
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseInfo.Area * s.Scale * s.Scale), BitConverter.DoubleToInt64Bits(info.Area));
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseInfo.Volume * s.Scale * s.Scale * s.Scale), BitConverter.DoubleToInt64Bits(info.Volume));
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseInfo.Thickness * s.Scale), BitConverter.DoubleToInt64Bits(info.Thickness));
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseInfo.ThicknessUlps), BitConverter.DoubleToInt64Bits(info.ThicknessUlps));
            }

            // Also verify direct MeshRoundingRepair on a 2-component (BelowResolution + ZeroVolume) mesh across Similarity.All()
            double ulp = ContactTransforms.NextUp(1.5) - 1.5;
            DMesh3 pair = ThinSlabWithNeedle(new Vector3d(1, 0, 0), 0.5, 0.5, 2 * ulp);
            AppendZeroVolumeTet(pair, new Vector3d(3, 0, 0), 0.5, Math.Pow(2.0, -55));
            DMesh3 m0 = new DMesh3(pair);
            var r0 = new MeshRoundingRepair(m0);
            Assert.True(r0.Apply());
            Assert.Equal(0, r0.PairTests);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 ms = Invariance.Transformed(pair, s);
                var rs = new MeshRoundingRepair(ms);
                bool clean = rs.Apply();
                Assert.True(clean, $"{s}: not clean");
                Assert.Equal(0, ms.TriangleCount);
                Assert.Equal(0, rs.RemovedResolvable);
                if (s.IsExact) {
                    Assert.Equal(0, rs.PairTests);
                    Assert.Equal(0, rs.Evaluations);
                    Assert.Equal(r0.RemovedComponents, rs.RemovedComponents);
                    Assert.Equal(r0.RemovedTriangles, rs.RemovedTriangles);
                    for (int i = 0; i < r0.RemovedComponentInfos.Count; ++i) {
                        Assert.Equal(r0.RemovedComponentInfos[i].Reason, rs.RemovedComponentInfos[i].Reason);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(r0.RemovedComponentInfos[i].Area * s.Scale * s.Scale),
                            BitConverter.DoubleToInt64Bits(rs.RemovedComponentInfos[i].Area));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(r0.RemovedComponentInfos[i].Volume * s.Scale * s.Scale * s.Scale),
                            BitConverter.DoubleToInt64Bits(rs.RemovedComponentInfos[i].Volume));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(r0.RemovedComponentInfos[i].ThicknessUlps),
                            BitConverter.DoubleToInt64Bits(rs.RemovedComponentInfos[i].ThicknessUlps));
                    }
                }
            }
        }

        /// <summary>
        /// Determinism (parallel == serial bit-for-bit) and instance reuse on ExactMeshBoolean and MeshRoundingRepair.
        /// </summary>
        [Fact]
        public void ParallelEqualsSerial_AndReuse()
        {
            DMesh3 cyl = MakeFanCylinderZ(512);
            ContactResult cr = ContactTransforms.Build(cyl, cyl, ContactVariant.UlpShift, 2, 1, 0);
            Assert.Null(cr.Error);

            ExactMeshBoolean Run(bool serial)
            {
                bool prev = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = serial;
                try {
                    var op = new ExactMeshBoolean(cr.A, cr.B, Ops.Difference);
                    Assert.True(op.Compute(), op.Error);
                    return op;
                } finally {
                    gParallel.SerialOnThisThread = prev;
                }
            }

            ExactMeshBoolean par = Run(false);
            ExactMeshBoolean ser = Run(true);
            Assert.Equal(0, par.Result.TriangleCount);
            Assert.Equal(0, ser.Result.TriangleCount);
            Assert.Equal(0, par.Rounding.PairTests);
            Assert.Equal(0, ser.Rounding.PairTests);
            Assert.Equal(par.Rounding.RemovedComponents, ser.Rounding.RemovedComponents);
            Assert.Equal(par.Rounding.RemovedTriangles, ser.Rounding.RemovedTriangles);
            MeshRoundingRepair.RemovedComponentInfo pi = Assert.Single(par.Rounding.RemovedComponentInfos);
            MeshRoundingRepair.RemovedComponentInfo si = Assert.Single(ser.Rounding.RemovedComponentInfos);
            Assert.Equal(pi.Reason, si.Reason);
            Assert.Equal(BitConverter.DoubleToInt64Bits(pi.Area), BitConverter.DoubleToInt64Bits(si.Area));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pi.Volume), BitConverter.DoubleToInt64Bits(si.Volume));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pi.ThicknessUlps), BitConverter.DoubleToInt64Bits(si.ThicknessUlps));

            // Reuse ExactMeshBoolean instance twice
            Assert.True(par.Compute(), par.Error);
            Assert.True(par.RoundingClean);
            Assert.Equal(0, par.Result.TriangleCount);
            Assert.Equal(0, par.Rounding.PairTests);
            Assert.Equal(1, par.Rounding.RemovedComponents);

            // Reuse MeshRoundingRepair on a doomed mesh then on a healthy sphere
            double ulp = ContactTransforms.NextUp(1.5) - 1.5;
            DMesh3 doomed = ThinSlabWithNeedle(new Vector3d(1, 0, 0), 0.5, 0.5, 2 * ulp);
            var repair = new MeshRoundingRepair(doomed);
            Assert.True(repair.Apply());
            Assert.Equal(0, doomed.TriangleCount);
            Assert.Equal(0, repair.PairTests);

            DMesh3 sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 6, Radius = 1 }.Generate().MakeDMesh();
            int sphereTris = sphere.TriangleCount;
            repair.Mesh = sphere;
            Assert.True(repair.Apply());
            Assert.Equal(sphereTris, sphere.TriangleCount);
            Assert.Equal(0, repair.RemovedComponents);
        }

        // Builds the C1 + C2 sub-resolution counterexample (#2478 review finding 1):
        // C1 is a 2-ulp thin box at [0, 1] x [0, 1]; C2 is a 2-ulp outward tetrahedron at x = 25 with 1 degenerate face.
        // Without the early exit, fix_degenerate inflates C2's apex by ~8.35e-6 (< maxLength) into ScaleDisparity (non-clean).
        internal static DMesh3 MakeSubResolutionBoxAndTetC1C2()
        {
            double ulp1 = ContactTransforms.NextUp(1.0) - 1.0;
            double ulp25 = ContactTransforms.NextUp(25.0) - 25.0;
            DMesh3 m = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 2 * ulp1)))
            }.Generate().MakeDMesh();
            int a = m.AppendVertex(new Vector3d(25, 0, 0));
            int b = m.AppendVertex(new Vector3d(25 + 3e-4, 0, 0));
            int c = m.AppendVertex(new Vector3d(25, 3e-4, 0));
            int d = m.AppendVertex(new Vector3d(25 + 1.5e-4, 0, 2 * ulp25));
            m.AppendTriangle(a, c, b);
            m.AppendTriangle(a, b, d);
            m.AppendTriangle(b, c, d);
            m.AppendTriangle(c, a, d);
            Assert.True(m.IsClosed());
            return m;
        }

        /// <summary>
        /// Owner option A (#2478): when every closed component is sub-resolution before repair edits (C1 + C2),
        /// the result is empty and clean (whereas master inflates C2 into a non-clean ScaleDisparity tetrahedron).
        /// Uses only public API so new_tests_on_base.py verifies it fails on origin/master.
        /// </summary>
        [Fact]
        public void AllSubResolutionC1C2_IsEmptyAndClean_NotInflatedIntoScaleDisparity()
        {
            DMesh3 m = MakeSubResolutionBoxAndTetC1C2();
            var r = new MeshRoundingRepair(m);
            Assert.True(r.Apply());
            Assert.Equal(0, m.TriangleCount);
            Assert.Equal(0, r.ScaleDisparity);
            Assert.Equal(0, r.RemovedResolvable);
            Assert.Equal(2, r.RemovedComponents);
            Assert.Equal(0, r.PairTests);
            Assert.Equal(0, r.Moves);
            Assert.Equal(2, r.RemovedComponentInfos.Count);
            Assert.Equal(Reasons.BelowResolution, r.RemovedComponentInfos[0].Reason);
            Assert.Equal(Reasons.BelowResolution, r.RemovedComponentInfos[1].Reason);
        }
    }
}
