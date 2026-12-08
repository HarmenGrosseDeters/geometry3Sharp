// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2371 (PR 3): in ExactMeshBoolean.trace_open_winding, when antipodal_value at the exact centroid returns
    /// status == 1 (centroid on or next to a boundary segment), resolve the rim branch directly without casting
    /// direct_reference's redundant front_crossings ray, while keeping far[loc[q]] = -1 and chi[loc[q]] = 0 so
    /// downstream BFS stays bit-identical. Procedural inputs only.
    /// </summary>
    public class ExactMeshBooleanTestsRedundantRay
    {
        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op = Ops.Intersection, bool unresolvedByFwn = true)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                UnresolvedByFastWinding = unresolvedByFwn
            };
        }

        static void AssertValidOpenResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, true);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        // L2-reached rim slivers (status == 1) resolve directly without casting direct_reference's redundant ray,
        // matching direct per-piece Antipodal evaluation bit-for-bit (both with farM.Tree == null and with the
        // hierarchical tree active) and keeping VerifyTracedOpenWinding clean on all carried/status==0 pieces.
        [Fact]
        public void RimPiecesReachedByL2_SkipRedundantRay_AndVerifyClean()
        {
            DMesh3 open = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            DMesh3 rim = ExactMeshBooleanTestsIssue1587.RimBox(4);
            ExactMeshBoolean r = NewOp(open, rim, Ops.Intersection);
            r.VerifyTracedOpenWinding = true;
            Assert.True(r.Compute(), r.Error);
            AssertValidOpenResult(r, "RimBox(4)");
            Assert.True(r.TracedStatus1RaySkipped > 0, $"expected skipped redundant rays, got {r.TracedStatus1RaySkipped}");
            Assert.True(r.TracedStatus1RaySkipped <= r.Counts["antipodal_fast_winding"]);
            Assert.Equal(r.Counts["antipodal_unresolved"], r.Counts["antipodal_fast_winding"]);
            Assert.Equal(r.Counts["antipodal_unresolved"], r.Counts["antipodal_undecided"]);
            Assert.Equal(0L, r.TracedMismatches);
            Assert.Equal(1L, r.AntipodalWindingTreeBuilds(0));

            ExactMeshBoolean plain = NewOp(open, rim, Ops.Intersection);
            plain.PerPatchOpenWinding = false;
            plain.TracedOpenWinding = false;
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal("", Invariance.Difference(plain.Result, r.Result));

            // Exercise farM.Tree != null alongside the status == 1 skip branch
            ExactMeshBoolean rTree = NewOp(open, rim, Ops.Intersection);
            rTree.AntipodalTreeMinSegments = 8;
            Assert.True(rTree.Compute(), rTree.Error);
            AssertValidOpenResult(rTree, "RimBox(4) hierarchical");
            Assert.True(rTree.TracedStatus1RaySkipped > 0);
            Assert.Equal("", Invariance.Difference(plain.Result, rTree.Result));
            Assert.Equal(r.TracedStatus1RaySkipped, rTree.TracedStatus1RaySkipped);
        }

        // Open mesh in MeshB (m = 1, j = 0) with a closed MeshA face coplanar to MeshB's wall: moving MeshB's
        // z = 2/3 ring to z = 1 - 1e-15 splits MeshA's coplanar x = 1 face into a large piece p (far from the rim,
        // status == 0) and a coplanar 1e-15 rim sliver q (reached by L2 with status == 1 and stack[q] containing
        // MeshB's oppositely oriented wall). Kills swapping m <-> j and dropping stack[q] -> null in
        // front_generalized_winding (w = 0.25 + 0.5 = 0.75 vs 0.25).
        [Fact]
        public void OpenMeshB_CoplanarRimSliver_PreservesMeshIndexAndStack()
        {
            DMesh3 closedA = ExactMeshBooleanTestsIssue1587.ClosedBox(
                new Vector3d(1, 0.4, 0.5), new Vector3d(1.5, 0.6, 1.0), 2);
            DMesh3 openB = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            foreach (int vid in openB.VertexIndices()) {
                Vector3d v = openB.GetVertex(vid);
                if (Math.Abs(v.z - 2.0 / 3.0) < 1e-6)
                    openB.SetVertex(vid, new Vector3d(v.x, v.y, 1.0 - 1e-15));
            }

            ExactMeshBoolean r = NewOp(closedA, openB, Ops.Union);
            Assert.True(r.Compute(), r.Error);
            AssertValidOpenResult(r, "OpenMeshB coplanar rim sliver");
            Assert.True(r.TracedStatus1RaySkipped > 0, $"expected status==1 skips, got {r.TracedStatus1RaySkipped}");
            Assert.Equal(r.Counts["antipodal_unresolved"], r.Counts["antipodal_fast_winding"]);

            ExactMeshBoolean plain = NewOp(closedA, openB, Ops.Union);
            plain.PerPatchOpenWinding = false;
            plain.TracedOpenWinding = false;
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal("", Invariance.Difference(plain.Result, r.Result));
        }

        // Sliver INSIDE the open box on the rim, reached by L2 (status == 1) from an outside neighbour in the same
        // input triangle:
        // - UnresolvedByFastWinding = true resolves via front_generalized_winding (~5/8 > 0.5 => thr = 1, kept in
        //   intersection; matches TracedOpenWinding = false bit-for-bit; kills forcing rimW = 0.5 or thr = 0).
        // - UnresolvedByFastWinding = false refuses with Status OpenInput (kills ignoring UnresolvedByFastWinding).
        [Fact]
        public void RimPiecesReachedByL2_UnresolvedByFastWinding_BothModesExact()
        {
            DMesh3 open = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            // B spans x in [1 - 1e-15, 1.5], z in [0.5, 1 - 1e-15]: the wall x = 1 cuts B's top face z = 1 - 1e-15
            // into a big outside piece (far from the rim, status == 0) and a 1e-15 inside rim sliver (status == 1,
            // FWN ~ 5/8 > 0.5 => threshold 1, dropped from Union; forcing thr = 0 or rimW = 0.5 keeps it).
            DMesh3 rim = ExactMeshBooleanTestsIssue1587.ClosedBox(
                new Vector3d(1 - 1e-15, 0.4, 0.5), new Vector3d(1.5, 0.6, 1 - 1e-15), 4);

            ExactMeshBoolean keep = NewOp(open, rim, Ops.Union, unresolvedByFwn: true);
            Assert.True(keep.Compute(), keep.Error);
            AssertValidOpenResult(keep, "rim keep");
            Assert.True(keep.TracedStatus1RaySkipped > 0, $"expected L2 status==1 skips, got {keep.TracedStatus1RaySkipped}");
            Assert.Equal(keep.Counts["antipodal_unresolved"], keep.Counts["antipodal_fast_winding"]);
            // Verify the fast-winding route matches TracedOpenWinding = false (direct per-piece antipodal_front_winding) bit-for-bit
            ExactMeshBoolean plain = NewOp(open, rim, Ops.Union, unresolvedByFwn: true);
            plain.PerPatchOpenWinding = false;
            plain.TracedOpenWinding = false;
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal("", Invariance.Difference(plain.Result, keep.Result));

            ExactMeshBoolean strict = NewOp(open, rim, Ops.Union, unresolvedByFwn: false);
            Assert.False(strict.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.OpenInput, strict.Status);
            Assert.Null(strict.Result);
            Assert.True(strict.TracedStatus1RaySkipped > 0);
            Assert.True(strict.Counts["antipodal_unresolved"] > 0);
            Assert.Equal(0L, strict.Counts["antipodal_fast_winding"]);
        }

        // Sliver at distance d = 1e-10 / 1e-12 from the open rim, reached by L2 from a far piece in the SAME input
        // triangle: antipodal_value at the exact centroid returns status == 2 (NOT status == 1), so it must still
        // fall through to direct_reference's wide-bound rescue rather than entering the rim branch
        // (kills widening `status == 1` to `status != 0`).
        [Theory]
        [InlineData(1e-10)]
        [InlineData(1e-12)]
        public void Status2CarriedRay_FallsBackToDirectReference_NotRimBranch(double d)
        {
            DMesh3 open = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            // B spans x in [0.5, 1 + d], z in [0.5, 1 - d]: the wall x = 1 cuts B's top face z = 1 - d into a big
            // inside piece (far from the rim, status == 0, far >= 0) and a narrow sliver of width d next to the rim
            // (centroid ~d from (1, y, 1), reached by L2 carried step with status == 2).
            DMesh3 box = ExactMeshBooleanTestsIssue1587.ClosedBox(
                new Vector3d(0.5, 0.4, 0.5), new Vector3d(1 + d, 0.6, 1 - d), 2);

            ExactMeshBoolean r = NewOp(open, box, Ops.Intersection, unresolvedByFwn: false);
            Assert.True(r.Compute(), r.Error);
            AssertValidOpenResult(r, $"d={d:R}");
            Assert.Equal(0L, r.TracedStatus1RaySkipped);
            Assert.Equal(0L, r.Counts["antipodal_unresolved"]);
            Assert.True(r.Counts["antipodal_wide"] > 0, "expected wide-bound decisions via direct_reference");
            ExactMeshBoolean plain = NewOp(open, box, Ops.Intersection, unresolvedByFwn: false);
            plain.PerPatchOpenWinding = false;
            plain.TracedOpenWinding = false;
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal("", Invariance.Difference(plain.Result, r.Result));
        }

        // Preserving far[loc[q]] = -1 and incrementing direct on status == 1 keeps downstream BFS identical to
        // direct_reference: a piece r reached ONLY across a status == 1 rim sliver q (two open boxes separated by a
        // 1e-15 gap, crossed by B's top face z = 1 - 1e-15) must take direct_reference (counted in l2_direct), not a
        // carried step from p. Removing `far[loc[q]] = -1` lets r step with p's carried ray, shifting l2_direct into
        // l2_traced; omitting `direct++` drops l2_direct below master's count.
        [Fact]
        public void Status1_PreservesFarNeg1_DownstreamBfsCountsMatchDirectReference()
        {
            DMesh3 open = OpenBox(Vector3d.Zero, Vector3d.One, 4, openTop: true);
            DMesh3 open2 = OpenBox(new Vector3d(1 + 1e-15, 0, 0), new Vector3d(2 + 1e-15, 1, 1), 4, openTop: true);
            MeshEditor.Append(open, open2);
            DMesh3 across = ExactMeshBooleanTestsIssue1587.ClosedBox(
                new Vector3d(0.5, 0.4, 0.5), new Vector3d(1.5, 0.6, 1 - 1e-15), 2);

            ExactMeshBoolean r = NewOp(open, across, Ops.Intersection);
            Assert.True(r.Compute(), r.Error);
            AssertValidOpenResult(r, "two open boxes across rim gap");
            Assert.True(r.TracedStatus1RaySkipped > 0, $"expected status==1 skips, got {r.TracedStatus1RaySkipped}");
            Assert.Equal(r.Counts["antipodal_unresolved"], r.Counts["antipodal_fast_winding"]);

            // Compare bit-for-bit against direct per-piece Antipodal evaluation
            ExactMeshBoolean plain = NewOp(open, across, Ops.Intersection);
            plain.PerPatchOpenWinding = false;
            plain.TracedOpenWinding = false;
            Assert.True(plain.Compute(), plain.Error);
            Assert.Equal("", Invariance.Difference(plain.Result, r.Result));

            // Pin the exact L2 partition matching master's direct_reference BFS (serial == parallel too).
            // (On master direct = 32, traced = 93, carried = 7: deleting `far[loc[q]] = -1` shifts 3 downstream
            // pieces from direct to traced (29 / 96); deleting `direct++` drops direct to 29.)
            Assert.Equal(32L, r.Counts["l2_direct"]);
            Assert.Equal(93L, r.Counts["l2_traced"]);
            Assert.Equal(7L, r.Counts["l2_carried"]);
            Assert.Equal(10L, r.Counts["antipodal_unresolved"]);
            bool savedSerial = gParallel.SerialOnThisThread;
            int savedOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                ExactMeshBoolean s = NewOp(open, across, Ops.Intersection);
                Assert.True(s.Compute(), s.Error);
                Assert.Equal("", Invariance.Difference(r.Result, s.Result));
                Assert.Equal(s.Counts["l2_direct"], r.Counts["l2_direct"]);
                Assert.Equal(s.Counts["l2_traced"], r.Counts["l2_traced"]);
                Assert.Equal(s.Counts["l2_carried"], r.Counts["l2_carried"]);
                Assert.Equal(s.TracedStatus1RaySkipped, r.TracedStatus1RaySkipped);
            } finally {
                gParallel.SerialOrderOnThisThread = savedOrder;
                gParallel.SerialOnThisThread = savedSerial;
            }
        }

        // Serial (1 thread + order-adversary permutations) equals parallel bit-for-bit, repeated runs match,
        // and Compute() twice on one instance resets TracedStatus1RaySkipped cleanly (including A -> B closed).
        [Fact]
        public void SerialEqualsParallel_Repeated_AndReusedInstance_BitIdentical()
        {
            DMesh3 open = OpenBox(Vector3d.Zero, Vector3d.One, 8, openTop: true);
            DMesh3 rim = ExactMeshBooleanTestsIssue1587.RimBox(5);

            ExactMeshBoolean serial = NewOp(open, rim, Ops.Intersection);
            bool savedSerial = gParallel.SerialOnThisThread;
            int savedOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                Assert.True(serial.Compute(), serial.Error);
                AssertValidOpenResult(serial, "serial");
                Assert.True(serial.TracedStatus1RaySkipped > 0);

                foreach (int seed in new[] { -1, 1, 2 }) {
                    ExactMeshBoolean adv = NewOp(open, rim, Ops.Intersection);
                    gParallel.SerialOrderOnThisThread = seed;
                    Assert.True(adv.Compute(), adv.Error);
                    Assert.Equal("", Invariance.Difference(serial.Result, adv.Result));
                    Assert.Equal(serial.TracedStatus1RaySkipped, adv.TracedStatus1RaySkipped);
                    Assert.Equal(serial.Counts["l2_direct"], adv.Counts["l2_direct"]);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = savedOrder;
                gParallel.SerialOnThisThread = savedSerial;
            }

            ExactMeshBoolean reused = NewOp(open, rim, Ops.Intersection);
            for (int run = 0; run < 3; ++run) {
                Assert.True(reused.Compute(), reused.Error);
                Assert.Equal("", Invariance.Difference(serial.Result, reused.Result));
                Assert.Equal(serial.TracedStatus1RaySkipped, reused.TracedStatus1RaySkipped);
                Assert.Equal(serial.Counts["l2_direct"], reused.Counts["l2_direct"]);
                Assert.Equal(serial.Counts["antipodal_fast_winding"], reused.Counts["antipodal_fast_winding"]);
            }

            // Reuse A -> B (closed inputs): TracedStatus1RaySkipped resets to 0.
            DMesh3 closedA = ExactMeshBooleanTestsIssue1587.ClosedBox(Vector3d.Zero, Vector3d.One, 3);
            DMesh3 closedB = ExactMeshBooleanTestsIssue1587.ClosedBox(new Vector3d(0.4, 0.4, 0.4), new Vector3d(1.4, 1.4, 1.4), 3);
            ExactMeshBoolean freshClosed = NewOp(closedA, closedB, Ops.Intersection);
            Assert.True(freshClosed.Compute(), freshClosed.Error);

            reused.MeshA = new DMesh3(closedA);
            reused.MeshB = new DMesh3(closedB);
            Assert.True(reused.Compute(), reused.Error);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, reused.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reused.Result, true));
            Assert.Equal("", Invariance.Difference(freshClosed.Result, reused.Result));
            Assert.Equal(0L, reused.TracedStatus1RaySkipped);
        }

        // Invariance over Similarity.All(): valid on every frame, bit-identical output and identical skip count on 2^k scales.
        [Fact]
        public void UnderSimilarityAll_ExactScalesBitIdentical_AndSkipCountMatches()
        {
            DMesh3 a = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            DMesh3 b = ExactMeshBooleanTestsIssue1587.RimBox(4);
            ExactMeshBoolean plain = NewOp(a, b, Ops.Intersection);
            Assert.True(plain.Compute(), plain.Error);
            AssertValidOpenResult(plain, "identity");
            Assert.True(plain.TracedStatus1RaySkipped > 0);

            int exactFrames = 0;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 sa = Invariance.Transformed(a, sim), sb = Invariance.Transformed(b, sim);
                ExactMeshBoolean r = NewOp(sa, sb, Ops.Intersection);
                Assert.True(r.Compute(), $"{sim.Name}: {r.Error}");
                AssertValidOpenResult(r, sim.Name);
                ExactMeshBoolean direct = NewOp(sa, sb, Ops.Intersection);
                direct.PerPatchOpenWinding = false;
                direct.TracedOpenWinding = false;
                Assert.True(direct.Compute(), $"{sim.Name} direct: {direct.Error}");
                Assert.Equal("", Invariance.Difference(direct.Result, r.Result));
                if (sim.IsExact) {
                    exactFrames++;
                    Assert.Equal("", Invariance.Difference(plain.Result, Invariance.MappedBack(r.Result, sim)));
                    Assert.Equal(plain.TracedStatus1RaySkipped, r.TracedStatus1RaySkipped);
                    Assert.Equal(plain.Counts["antipodal_fast_winding"], r.Counts["antipodal_fast_winding"]);
                }
            }
            Assert.True(exactFrames >= 3);
        }
    }
}
