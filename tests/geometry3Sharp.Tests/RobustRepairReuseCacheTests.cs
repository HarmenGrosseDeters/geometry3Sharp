using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2431: per-Apply bit-identical reuse levers in MeshRobustRepair / MeshPostRepairCleanup / MeshRoundingRepair:
    ///   1. FindInvertedComponents per-Apply cache keyed on (mesh, ShapeTimestamp) + skipping redundant orientation check before degenerate cleanup.
    ///   2. WindingContouring.OrientedCopy reuse across callers within Apply() (including oriented_by_reference and SolidReference).
    ///   3. Single lost_part check + unoriented SolidReference reuse across volume_check and lost_part.
    ///   4. Local non-exact initial pair scan in SeparatedRounding when the first rounding certified 0 intersections.
    /// Verifies bit-identical SHA-256 output hashes against the uncached path on procedural stand-ins and pinned repair
    /// cases, explicit cache hit counters, ShapeTimestamp invalidation, instance reuse, determinism and Similarity.All invariance.
    /// </summary>
    public class RobustRepairReuseCacheTests
    {
        readonly ITestOutputHelper output;
        public RobustRepairReuseCacheTests(ITestOutputHelper output) { this.output = output; }

        static string MeshHash(DMesh3 m)
        {
            using (var sha = SHA256.Create())
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(m.VertexCount);
                bw.Write(m.MaxVertexID);
                bw.Write(m.TriangleCount);
                bw.Write(m.MaxTriangleID);
                foreach (int vid in m.VertexIndices()) {
                    bw.Write(vid);
                    Vector3d v = m.GetVertex(vid);
                    bw.Write(BitConverter.DoubleToInt64Bits(v.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(v.z));
                }
                foreach (int tid in m.TriangleIndices()) {
                    bw.Write(tid);
                    Index3i t = m.GetTriangle(tid);
                    bw.Write(t.a); bw.Write(t.b); bw.Write(t.c);
                }
                bw.Flush();
                return BitConverter.ToString(sha.ComputeHash(ms.ToArray())).Replace("-", "");
            }
        }

        static DMesh3 MakeGridBox(Vector3d center, double half, int edgeVerts = 5)
        {
            var g = new GridBox3Generator { Box = new Box3d(center, new Vector3d(half, half, half)), EdgeVertices = edgeVerts };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeSphere(Vector3d center, double radius, int slices = 16, int stacks = 12)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = Math.Max(3, slices / 4) };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        // Stand-in 1: closed overlapping shells + nested cavity (triggers FindInvertedComponents + exact resolve + volume check).
        static DMesh3 MakeNestedOverlappingStandIn()
        {
            DMesh3 outer = MakeGridBox(Vector3d.Zero, 10.0, 5);
            DMesh3 cavity = MakeGridBox(Vector3d.Zero, 4.0, 4);
            cavity.ReverseOrientation(false);
            DMesh3 tab = MakeGridBox(new Vector3d(9.5, 0, 0), 2.5, 4);
            MeshEditor.Append(outer, cavity);
            MeshEditor.Append(outer, tab);
            return outer;
        }

        // Stand-in 2 (215386 / #2454 stand-in): hollow shell whose outer face indents slightly across its inner cavity,
        // forcing resolve_exactly attempt 1 (OrientedCopy) -> volume rejection -> attempt 2 (oriented_by_reference).
        static DMesh3 MakeHollowIndentedStandIn()
        {
            DMesh3 outer = MakeGridBox(Vector3d.Zero, 10.0, 5);
            int dentV = outer.VertexIndices().OrderBy(v => outer.GetVertex(v).Distance(new Vector3d(10, 0, 0))).First();
            outer.SetVertex(dentV, new Vector3d(9.4, 0, 0));

            DMesh3 inner = MakeGridBox(Vector3d.Zero, 9.5, 5);
            inner.ReverseOrientation(false);

            MeshEditor.Append(outer, inner);
            return outer;
        }

        // Stand-in 3: open mesh with a tiny hole + an overlapping closed box + a tiny sliver box inside it so
        // global_scale_share(input) > 0 sets lostPartInput != null while the exact resolve succeeds cleanly
        // -> triggers volume_check, lost_part, UnorientedSolid reuse and SkippedSecondLostPart.
        static DMesh3 MakeOpenDisparityStandIn()
        {
            DMesh3 main = MakeSphere(Vector3d.Zero, 10.0, 16, 12);
            // remove 1 triangle to make it open
            main.RemoveTriangle(main.TriangleIndices().First(), false, false);
            // add an overlapping box so exact resolve runs and produces a clean single solid
            DMesh3 tab = MakeGridBox(new Vector3d(9.0, 0, 0), 2.5, 4);
            // tiny closed sliver box inside 'tab' so global_scale_share(input) > 0 (area < 1e-12 * diag^2)
            DMesh3 tinySliver = MakeGridBox(new Vector3d(9.0, 0, 0), 1e-6, 2);
            MeshEditor.Append(main, tab);
            MeshEditor.Append(main, tinySliver);
            return main;
        }

        // Stand-in 3b (90151 / 87674 unwelded stand-in): unwelded face-soup box (NoSharedVertices = true, so
        // WeldedOriented != null and lostPartInput != reference) + overlapping box + tiny sliver box.
        static DMesh3 MakeUnweldedDisparityStandIn()
        {
            var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10)), NoSharedVertices = true };
            g.Generate();
            DMesh3 main = g.MakeDMesh();
            DMesh3 tab = MakeGridBox(new Vector3d(9.0, 0, 0), 2.5, 4);
            DMesh3 tinySliver = MakeGridBox(new Vector3d(9.0, 0, 0), 1e-6, 2);
            MeshEditor.Append(main, tab);
            MeshEditor.Append(main, tinySliver);
            return main;
        }

        // Stand-in 4: two subdivided boxes meeting along a shared corner vertex (and an intersecting tab) so
        // ExactMeshBoolean produces a non-manifold contact vertex that SeparateTouchingVertices separates -> SeparatedRounding local scan.
        static DMesh3 MakeTouchingContactStandIn()
        {
            // Two boxes meeting at a single corner (1, 1, 1): Union produces two manifold sheets touching at (1, 1, 1)
            // with duplicated vertices, which SeparateTouchingVertices moves, triggering SeparatedRounding!
            DMesh3 a = MakeGridBox(new Vector3d(0, 0, 0), 1.0, 5);
            DMesh3 b = MakeGridBox(new Vector3d(2, 2, 2), 1.0, 5);
            // Add a small overlapping box on 'a' so MeshAutoRepair leaves self-intersections and ExactResolve runs.
            DMesh3 tab = MakeGridBox(new Vector3d(-0.9, 0, 0), 0.35, 3);
            MeshEditor.Append(a, b);
            MeshEditor.Append(a, tab);
            return a;
        }

        static (bool ok, MeshRobustRepair repair, string hash) RunRepair(DMesh3 input, bool disableCache, bool measureIoU = false, bool checkRounding = false)
        {
            bool prevDisable = MeshRobustRepair.DisableApplyCacheOnThisThread;
            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRobustRepair.DisableApplyCacheOnThisThread = disableCache;
            MeshRoundingRepair.CheckOnThisThread = checkRounding;
            try {
                var r = new MeshRobustRepair(new DMesh3(input)) { MeasureResultVolumeIoU = measureIoU };
                bool ok = r.Apply();
                return (ok, r, MeshHash(r.Mesh));
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = prevDisable;
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }
        }

        static void AssertCleanFinite(DMesh3 m)
        {
            Assert.True(m.TriangleCount > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertex(vid).IsFinite);
        }

        static void AssertBitIdentical(
            (bool ok, MeshRobustRepair repair, string hash) uncached,
            (bool ok, MeshRobustRepair repair, string hash) cached)
        {
            Assert.Equal(uncached.ok, cached.ok);
            Assert.Equal(uncached.hash, cached.hash);
            Assert.Equal(uncached.repair.ResultPath, cached.repair.ResultPath);
            Assert.Equal(uncached.repair.ResultReason, cached.repair.ResultReason);
            Assert.Equal(uncached.repair.ExactResolveRoundsUsed, cached.repair.ExactResolveRoundsUsed);
            Assert.Equal(uncached.repair.ExactRoundingEdits, cached.repair.ExactRoundingEdits);
            if (double.IsNaN(uncached.repair.RepairVolumeIoU))
                Assert.True(double.IsNaN(cached.repair.RepairVolumeIoU));
            else
                Assert.Equal(uncached.repair.RepairVolumeIoU, cached.repair.RepairVolumeIoU);
        }

        // Pinned SHA-256 output hashes measured on clean unmodified origin/master (08a965e2f).
        const string MasterHash_NestedOverlapping = "AC14DEB3DD09C1517F4EA60740634F796AEFCDA4C5609AF5EF54FD86BB621BA4";
        const string MasterHash_HollowIndented = "2DB3B63E3AAD80BA532CE921E4523CDC0248EC47620D6E46FD47782B09083507";
        const string MasterHash_OpenDisparity = "21E6609C73DB604DA7392750D123878CF5D6C994559D727E96FF7D192239EA9B";
        const string MasterHash_UnweldedDisparity = "C32A4583346BBEB59BA185D7B3B9BF107156DAA59F49566BC99693BDC1655063";
        const string MasterHash_TouchingContact = "00EFF2A7FE767216583609EA574F5BCF8D41A442AC0000EBFD792C363A7A61C3";

        [Fact]
        public void NestedOverlapping_BitIdentical_AndReusesInvertedCache()
        {
            DMesh3 input = MakeNestedOverlappingStandIn();
            var uncached = RunRepair(input, disableCache: true, measureIoU: true);
            var cached = RunRepair(input, disableCache: false, measureIoU: true);

            Assert.True(cached.ok, cached.repair.ResultReason);
            AssertCleanFinite(cached.repair.Mesh);
            Assert.Equal(MasterHash_NestedOverlapping, cached.hash);
            AssertBitIdentical(uncached, cached);
            Assert.True(cached.repair.ApplyCacheInvertedHits >= 1,
                $"Expected FindInvertedComponents cache hit, got {cached.repair.ApplyCacheInvertedHits}");
            Assert.True(cached.repair.ApplyCacheUnorientedSolidHits >= 1,
                $"Expected UnorientedSolid cache hit with MeasureResultVolumeIoU, got {cached.repair.ApplyCacheUnorientedSolidHits}");
        }

        [Fact]
        public void HollowIndented_215386StandIn_BitIdentical_AndReusesOrientedCopyAcrossAttempts()
        {
            DMesh3 input = MakeHollowIndentedStandIn();
            var uncached = RunRepair(input, disableCache: true);
            var cached = RunRepair(input, disableCache: false);

            Assert.True(cached.ok, cached.repair.ResultReason);
            AssertCleanFinite(cached.repair.Mesh);
            Assert.Equal(MasterHash_HollowIndented, cached.hash);
            AssertBitIdentical(uncached, cached);
            // (#2609: the repair result is oriented by the input before the first resolve, so the master's second attempt, oriented by the input, is not needed
            // any more: the same bits in one round)
            Assert.True(cached.repair.ExactResolveRoundsUsed == 1,
                $"Expected one exact-resolve round on 215386 stand-in, got {cached.repair.ExactResolveRoundsUsed}");
            Assert.True(cached.repair.ApplyCacheOrientedCopyHits == 1,
                $"Expected an OrientedCopy cache hit (the repair result's orientation by the input and the resolve), got {cached.repair.ApplyCacheOrientedCopyHits}");
            Assert.True(cached.repair.ApplyCacheInvertedHits >= 1,
                $"Expected FindInvertedComponents cache hit, got {cached.repair.ApplyCacheInvertedHits}");
        }

        [Fact]
        public void OpenDisparity_BitIdentical_SkipsSecondLostPart_AndReusesUnorientedSolid()
        {
            // Two components with a tiny sliver on the main open body so global_scale_share > 0 triggers lostPartInput.
            DMesh3 input = MakeOpenDisparityStandIn();
            var uncached = RunRepair(input, disableCache: true);
            var cached = RunRepair(input, disableCache: false);

            output.WriteLine($"OpenDisparity: ok={cached.ok} path={cached.repair.ResultPath} reason='{cached.repair.ResultReason}' " +
                $"hits inv={cached.repair.ApplyCacheInvertedHits} oc={cached.repair.ApplyCacheOrientedCopyHits} " +
                $"sol={cached.repair.ApplyCacheUnorientedSolidHits} skipLP={cached.repair.ApplyCacheSkippedSecondLostPart}");

            Assert.Equal(MasterHash_OpenDisparity, cached.hash);
            AssertBitIdentical(uncached, cached);
            Assert.True(cached.ok, cached.repair.ResultReason);
            AssertCleanFinite(cached.repair.Mesh);
            Assert.Equal(1, cached.repair.ApplyCacheSkippedSecondLostPart);
            Assert.Equal(1, cached.repair.LostPartCallsRun);
            Assert.Equal(2, uncached.repair.LostPartCallsRun);
            Assert.True(cached.repair.ApplyCacheUnorientedSolidHits >= 1,
                $"Expected UnorientedSolid reuse between volume_check and lost_part, got {cached.repair.ApplyCacheUnorientedSolidHits}");
        }

        [Fact]
        public void UnweldedDisparity_90151StandIn_BitIdenticalToMaster_AndReusesCaches()
        {
            // Unwelded face-soup disparity input: WeldedOriented != null so lostPartInput != reference;
            // keeps master's lost_part(lostPartInput, Mesh) check intact while reusing OrientedCopy and UnorientedSolid.
            DMesh3 input = MakeUnweldedDisparityStandIn();
            Assert.NotNull(MeshRobustRepair.OrientedReference(input));

            var uncached = RunRepair(input, disableCache: true);
            var cached = RunRepair(input, disableCache: false);

            Assert.Equal(MasterHash_UnweldedDisparity, cached.hash);
            AssertBitIdentical(uncached, cached);
            Assert.True(cached.ok, cached.repair.ResultReason);
            AssertCleanFinite(cached.repair.Mesh);
            Assert.Equal(0, cached.repair.ApplyCacheSkippedSecondLostPart);
            Assert.Equal(2, cached.repair.LostPartCallsRun);
            Assert.True(cached.repair.ApplyCacheOrientedCopyHits >= 1,
                $"Expected OrientedCopy reuse on unwelded reference, got {cached.repair.ApplyCacheOrientedCopyHits}");
            Assert.True(cached.repair.ApplyCacheUnorientedSolidHits >= 2,
                $"Expected UnorientedSolid reuse across volume_check and both lost_part calls, got {cached.repair.ApplyCacheUnorientedSolidHits}");
        }

        [Fact]
        public void TouchingContact_SeparatedRounding_UsesLocalScan_CheckedAgainstFull_AndBitIdentical()
        {
            DMesh3 input = MakeTouchingContactStandIn();
            var uncached = RunRepair(input, disableCache: true);
            // CheckOnThisThread compares intersecting_pairs_local against intersecting_pairs_all(skipExact: false)
            var cached = RunRepair(input, disableCache: false, checkRounding: true);

            Assert.True(cached.ok, cached.repair.ResultReason);
            AssertCleanFinite(cached.repair.Mesh);
            Assert.Equal(MasterHash_TouchingContact, cached.hash);
            AssertBitIdentical(uncached, cached);
            Assert.True(cached.repair.ApplyCacheSeparatedLocalScans >= 1,
                $"Expected SeparatedRounding to use local non-exact scan, got {cached.repair.ApplyCacheSeparatedLocalScans}");
            Assert.NotNull(cached.repair.SeparatedRounding);
            Assert.True(cached.repair.SeparatedRounding.UsedLocalNonExactScan);
        }

        [Fact]
        public void MeshRoundingRepair_LocalNonExactScan_CleanAndIntersectingCases_MatchFullSearch()
        {
            // Build a subdivided box (> 100 tris) and move 1 vertex slightly:
            // (a) tiny non-intersecting move -> 0 pairs, lazy tree never built.
            // (b) inward push crossing opposite/adjacent triangles -> >0 pairs, lazy rebuild_tree() + full repair matches uncached bit-for-bit.
            DMesh3 baseMesh = MakeGridBox(Vector3d.Zero, 1.0, 6);
            int targetV = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(1, 0, 0))).First();

            foreach (Vector3d newPos in new[] { new Vector3d(1.0001, 0, 0), new Vector3d(-1.05, 0, 0) }) {
                DMesh3 mFull = new DMesh3(baseMesh);
                mFull.SetVertex(targetV, newPos);
                DMesh3 mLocal = new DMesh3(mFull);

                bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
                MeshRoundingRepair.CheckOnThisThread = true;
                try {
                    var rFull = new MeshRoundingRepair(mFull);
                    bool okFull = rFull.Apply();

                    var rLocal = new MeshRoundingRepair(mLocal) {
                        CleanUntouchedVertexF = v => v != targetV
                    };
                    bool okLocal = rLocal.Apply();

                    Assert.True(rLocal.UsedLocalNonExactScan);
                    Assert.Equal(okFull, okLocal);
                    Assert.Equal(rFull.InitialIntersections, rLocal.InitialIntersections);
                    Assert.Equal(rFull.RemainingIntersections, rLocal.RemainingIntersections);
                    Assert.Equal(rFull.InitialDegenerate, rLocal.InitialDegenerate);
                    Assert.Equal(rFull.RemainingDegenerate, rLocal.RemainingDegenerate);
                    Assert.Equal(MeshHash(mFull), MeshHash(mLocal));
                } finally {
                    MeshRoundingRepair.CheckOnThisThread = prevCheck;
                }
            }
        }

        [Fact]
        public void MeshRoundingRepair_LocalNonExactScan_MultiBlockParallelAndDeterminism()
        {
            // EdgeVertices = 20 -> 4332 triangles (> TriangleBlock = 4096 -> blocks = 2), exercising gParallel.ForRange in intersecting_pairs_local.
            DMesh3 baseMesh = MakeGridBox(Vector3d.Zero, 1.0, 20);
            Assert.True(baseMesh.TriangleCount > 4096);
            int v1 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(1, 0, 0))).First();
            int v2 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(-1, 0, 0))).First();
            // Push two opposite-face vertices across the box so two non-exact (moved) triangles intersect each other AND exact triangles.
            baseMesh.SetVertex(v1, new Vector3d(-0.2, 0.0, 0.0));
            baseMesh.SetVertex(v2, new Vector3d(0.2, 0.0, 0.0));

            Func<int, bool> cleanF = v => v != v1 && v != v2;

            string RunLocal(bool serial, int order, bool check)
            {
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
                gParallel.SerialOnThisThread = serial;
                gParallel.SerialOrderOnThisThread = order;
                MeshRoundingRepair.CheckOnThisThread = check;
                try {
                    DMesh3 m = new DMesh3(baseMesh);
                    var r = new MeshRoundingRepair(m) { CleanUntouchedVertexF = cleanF };
                    r.Apply();
                    Assert.True(r.UsedLocalNonExactScan);
                    Assert.True(r.InitialIntersections > 0);
                    return MeshHash(m);
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    MeshRoundingRepair.CheckOnThisThread = prevCheck;
                }
            }

            string hPar = RunLocal(serial: false, order: 0, check: true);
            string hSer = RunLocal(serial: true, order: 0, check: false);
            string hRev = RunLocal(serial: true, order: -1, check: false);
            Assert.Equal(hPar, hSer);
            Assert.Equal(hPar, hRev);

            // Also verify bit-identity against uncached full search (CleanUntouchedVertexF == null).
            DMesh3 mFull = new DMesh3(baseMesh);
            new MeshRoundingRepair(mFull).Apply();
            Assert.Equal(MeshHash(mFull), hPar);
        }

        [Fact]
        public void MeshRoundingRepair_LocalNonExactScan_EdgeCasesAndInstanceReuse()
        {
            // 1. Empty nonExactTids (all vertices untouched) & instance reuse (second Apply resets CleanUntouchedVertexF and UsedLocalNonExactScan).
            DMesh3 box = MakeGridBox(Vector3d.Zero, 1.0, 6);
            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var r = new MeshRoundingRepair(new DMesh3(box)) { CleanUntouchedVertexF = _ => true };
                Assert.True(r.Apply());
                Assert.True(r.UsedLocalNonExactScan);
                Assert.Equal(0, r.InitialIntersections);

                // Second Apply on the same instance without setting CleanUntouchedVertexF again must run the full search.
                Assert.True(r.Apply());
                Assert.False(r.UsedLocalNonExactScan);
                Assert.Equal(0, r.InitialIntersections);

                // 2. Non-compact mesh (MaxTriangleID > TriangleCount, MaxVertexID > VertexCount) + all-degenerate moved triangles.
                DMesh3 nonCompact = new DMesh3(box);
                int removedTri = nonCompact.TriangleIndices().First();
                nonCompact.RemoveTriangle(removedTri, true, false);
                Assert.True(nonCompact.MaxTriangleID > nonCompact.TriangleCount);
                // Collapse one vertex onto a neighbor to create degenerate moved triangles with 0 intersections (also tests lazy rebuild_tree when bad.Count > 0 && pairs.Count == 0).
                int degenV = nonCompact.VertexIndices().First(v => !nonCompact.IsBoundaryVertex(v));
                int nbrV = nonCompact.VtxVerticesItr(degenV).First();
                nonCompact.SetVertex(degenV, nonCompact.GetVertex(nbrV));

                DMesh3 ncFull = new DMesh3(nonCompact);
                var rNcFull = new MeshRoundingRepair(ncFull);
                bool okFull = rNcFull.Apply();

                DMesh3 ncLocal = new DMesh3(nonCompact);
                var rNcLocal = new MeshRoundingRepair(ncLocal) { CleanUntouchedVertexF = v => v != degenV };
                bool okLocal = rNcLocal.Apply();

                Assert.True(rNcLocal.UsedLocalNonExactScan);
                Assert.Equal(okFull, okLocal);
                Assert.Equal(rNcFull.InitialDegenerate, rNcLocal.InitialDegenerate);
                Assert.Equal(rNcFull.InitialIntersections, rNcLocal.InitialIntersections);
                Assert.Equal(MeshHash(ncFull), MeshHash(ncLocal));

                // 3. localCap boundary: Mesh.TriangleCount = 300 -> localCap = (300 - 1) / 16 = 18.
                // Collect vertices until incident non-exact triangles exceed localCap.
                DMesh3 capMesh = MakeGridBox(Vector3d.Zero, 1.0, 6); // 300 tris
                int localCap = (capMesh.TriangleCount - 1) / 16;
                var movedVerts = new HashSet<int>();
                var movedTris = new HashSet<int>();
                foreach (int vid in capMesh.VertexIndices()) {
                    var next = new HashSet<int>(movedTris);
                    foreach (int tid in capMesh.VtxTrianglesItr(vid))
                        next.Add(tid);
                    if (next.Count <= localCap) {
                        movedVerts.Add(vid);
                        movedTris = next;
                    }
                    if (movedTris.Count == localCap)
                        break;
                }
                var rAtCap = new MeshRoundingRepair(new DMesh3(capMesh)) { CleanUntouchedVertexF = v => !movedVerts.Contains(v) };
                Assert.True(rAtCap.Apply());
                Assert.True(rAtCap.UsedLocalNonExactScan);

                // Adding one more vertex pushes moved triangles > localCap -> falls back to full BVH with identical result.
                int extraV = capMesh.VertexIndices().First(v => !movedVerts.Contains(v) && capMesh.VtxTrianglesItr(v).Any(t => !movedTris.Contains(t)));
                movedVerts.Add(extraV);
                var rOverCap = new MeshRoundingRepair(new DMesh3(capMesh)) { CleanUntouchedVertexF = v => !movedVerts.Contains(v) };
                Assert.True(rOverCap.Apply());
                Assert.False(rOverCap.UsedLocalNonExactScan);
                Assert.Equal(MeshHash(rAtCap.Mesh), MeshHash(rOverCap.Mesh));
            } finally {
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }
        }

        [Fact]
        public void MeshRoundingRepair_LocalNonExactScan_LastMovedClusterFarApart_DetectedUnderCheck()
        {
            // Kills M3b (union box omitting the last moved triangle):
            // Cluster 1 near (0,0,0) has a non-intersecting moved vertex (low triangle IDs);
            // Cluster 2 far away at (100,0,0) has a stationary box crossed ONLY by the very last moved triangle (highest tid).
            DMesh3 mesh = MakeGridBox(Vector3d.Zero, 1.0, 5); // 192 tris
            int v1 = mesh.VertexIndices().First();
            mesh.SetVertex(v1, mesh.GetVertex(v1) + new Vector3d(1e-4, 0, 0));

            DMesh3 farBox = MakeGridBox(new Vector3d(100.0, 0.0, 0.0), 1.0, 3); // 48 tris
            MeshEditor.Append(mesh, farBox);

            // Append a single isolated triangle as the highest triangle ID, crossing through farBox.
            int va = mesh.AppendVertex(new Vector3d(98.5, 0.0, 0.0));
            int vb = mesh.AppendVertex(new Vector3d(101.5, 0.5, 0.0));
            int vc = mesh.AppendVertex(new Vector3d(101.5, -0.5, 0.0));
            mesh.AppendTriangle(va, vb, vc);

            DMesh3 mFull = new DMesh3(mesh);
            DMesh3 mLocal = new DMesh3(mesh);

            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var rFull = new MeshRoundingRepair(mFull);
                bool okFull = rFull.Apply();

                var rLocal = new MeshRoundingRepair(mLocal) {
                    CleanUntouchedVertexF = v => v != v1 && v != va
                };
                bool okLocal = rLocal.Apply();

                Assert.True(rLocal.UsedLocalNonExactScan);
                Assert.True(rLocal.InitialIntersections > 0);
                Assert.Equal(okFull, okLocal);
                Assert.Equal(rFull.InitialIntersections, rLocal.InitialIntersections);
                Assert.Equal(rFull.RemainingIntersections, rLocal.RemainingIntersections);
                Assert.Equal(MeshHash(mFull), MeshHash(mLocal));
            } finally {
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }
        }

        [Fact]
        public void RepairApplyCache_GetOrientedCopy_And_GetUnorientedSolid_InvalidateOnShapeTimestampChange()
        {
            // Kills M2 (GetOrientedCopy ignoring ShapeTimestamp) and M7 (GetUnorientedSolid ignoring ShapeTimestamp).
            var cache = new MeshRobustRepair.RepairApplyCache();

            // 1. GetOrientedCopy: hit on unchanged stamp, miss + fresh result after SetVertex and after ReverseOrientation.
            DMesh3 box = MakeGridBox(Vector3d.Zero, 1.0, 3);
            DMesh3 oc1 = cache.GetOrientedCopy(box);
            Assert.Equal(1, cache.OrientedCopyMisses);
            Assert.Equal(0, cache.OrientedCopyHits);

            DMesh3 oc2 = cache.GetOrientedCopy(box);
            Assert.Equal(1, cache.OrientedCopyHits);
            Assert.True(ReferenceEquals(oc1, oc2));

            // Mutate vertex positions in place (shifts box to x in [9, 11], bumping ShapeTimestamp).
            foreach (int vid in box.VertexIndices())
                box.SetVertex(vid, box.GetVertex(vid) + new Vector3d(10.0, 0.0, 0.0));
            DMesh3 oc3 = cache.GetOrientedCopy(box);
            Assert.Equal(2, cache.OrientedCopyMisses);
            Assert.Equal(1, cache.OrientedCopyHits);
            Assert.False(ReferenceEquals(oc1, oc3));
            Assert.True(oc3.GetBounds().Center.x > 9.5);

            // Reverse orientation of box in place (bumps ShapeTimestamp): cache must miss and recompute outward copy.
            box.ReverseOrientation(false);
            DMesh3 oc4 = cache.GetOrientedCopy(box);
            Assert.Equal(3, cache.OrientedCopyMisses);
            Assert.Equal(1, cache.OrientedCopyHits);
            Assert.False(ReferenceEquals(oc3, oc4));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(oc4));

            // Aliasing contract check: mutating a cached oriented copy must trigger CheckOnThisThread (and never return stale under normal mode).
            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                DMesh3 clean = MakeGridBox(Vector3d.Zero, 1.0, 2);
                DMesh3 shared = cache.GetOrientedCopy(clean);
                shared.ReverseOrientation(false);
                Assert.Throws<InvalidOperationException>(() => cache.GetOrientedCopy(clean));
            } finally {
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }

            // 2. GetUnorientedSolid: hit on unchanged stamp, miss + fresh Inside() after translating mesh in place.
            DMesh3 solidMesh = MakeGridBox(Vector3d.Zero, 1.0, 3);
            var s1 = cache.GetUnorientedSolid(solidMesh);
            Assert.Equal(1, cache.UnorientedSolidMisses);
            Assert.Equal(0, cache.UnorientedSolidHits);
            Assert.True(s1.Inside(Vector3d.Zero));
            Assert.False(s1.Inside(new Vector3d(5.0, 0.0, 0.0)));

            var s2 = cache.GetUnorientedSolid(solidMesh);
            Assert.Equal(1, cache.UnorientedSolidHits);
            Assert.True(ReferenceEquals(s1, s2));

            foreach (int vid in solidMesh.VertexIndices())
                solidMesh.SetVertex(vid, solidMesh.GetVertex(vid) + new Vector3d(5.0, 0.0, 0.0));
            var s3 = cache.GetUnorientedSolid(solidMesh);
            Assert.Equal(2, cache.UnorientedSolidMisses);
            Assert.Equal(1, cache.UnorientedSolidHits);
            Assert.False(ReferenceEquals(s1, s3));
            Assert.False(s3.Inside(Vector3d.Zero));
            Assert.True(s3.Inside(new Vector3d(5.0, 0.0, 0.0)));
        }

        [Fact]
        public void LostPartSkip_InvalidatesWhenMeshMutatedAfterApplyCore()
        {
            // Kills M5 (lost_part skip ignoring ShapeTimestamp).
            DMesh3 input = MakeOpenDisparityStandIn();
            bool prevDisable = MeshRobustRepair.DisableApplyCacheOnThisThread;
            MeshRobustRepair.DisableApplyCacheOnThisThread = false;
            try {
                var r = new MeshRobustRepair(new DMesh3(input)) {
                    AfterApplyCoreTestHook = (m) => {
                        // Translate the repaired mesh completely off the input so lost_part MUST re-run and reject it.
                        foreach (int vid in m.VertexIndices())
                            m.SetVertex(vid, m.GetVertex(vid) + new Vector3d(100.0, 0.0, 0.0));
                    }
                };
                bool ok = r.Apply();
                Assert.False(ok);
                Assert.Equal(MeshRobustRepair.LostFarPart, r.ResultReason);
                Assert.Equal(0, r.ApplyCacheSkippedSecondLostPart);
                Assert.Equal(2, r.LostPartCallsRun);
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = prevDisable;
            }
        }

        [Fact]
        public void NonCompactMesh_And_UnchangedSeeding_MatchUncached()
        {
            // Kills M6 (IsCompact guard on FindInvertedComponents cache in WindingContouring.OrientedCopy and cleanup seeds)
            // and M9 (seeding only when unchanged == true).
            var cache = new MeshRobustRepair.RepairApplyCache();

            // 1. Non-compact mesh with 12 unused leading triangle IDs before a big outward box (ids 12..23) and a small
            //    inverted box (ids 24..35). InsideOutAsAWhole is false (net volume > 0), and all inverted IDs 24..35 are
            //    >= copy.MaxTriangleID (24), so dropping m.IsCompact leaves the small box unflipped!
            DMesh3 nonCompact = MakeGridBox(new Vector3d(50.0, 0.0, 0.0), 1.0, 2); // 12 tris: ids 0..11 (removed)
            DMesh3 bigOutward = MakeGridBox(new Vector3d(-30.0, 0.0, 0.0), 10.0, 2); // 12 tris: ids 12..23
            DMesh3 invertedBox = MakeGridBox(Vector3d.Zero, 1.0, 2);                 // 12 tris: ids 24..35
            invertedBox.ReverseOrientation(false);
            MeshEditor.Append(nonCompact, bigOutward);
            MeshEditor.Append(nonCompact, invertedBox);
            for (int t = 0; t < 12; ++t)
                nonCompact.RemoveTriangle(t, true, false);
            Assert.False(nonCompact.IsCompact);
            Assert.True(nonCompact.MaxTriangleID == 36 && nonCompact.TriangleCount == 24);

            // Warm cache with uncompacted triangle IDs (24..35) on nonCompact.
            var invCached = MeshPostRepairCleanup.OrientationFlips(nonCompact, cache.Inverted);
            Assert.Single(invCached);
            Assert.All(invCached[0], tid => Assert.True(tid >= 24));

            DMesh3 expected = WindingContouring.OrientedCopy(nonCompact);
            DMesh3 actual = WindingContouring.OrientedCopy(nonCompact, cache.Inverted, out bool unchanged);
            Assert.False(unchanged);
            Assert.Equal(MeshHash(expected), MeshHash(actual));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(actual));

            // Non-compact mesh through MeshAutoRepair with InvertedCache must also stay clean and match uncached.
            DMesh3 autoUncached = new DMesh3(nonCompact);
            new MeshAutoRepair(autoUncached) { PostRepairCleanup = true }.Apply();
            DMesh3 autoCached = new DMesh3(nonCompact);
            new MeshAutoRepair(autoCached) { PostRepairCleanup = true, InvertedCache = cache.Inverted }.Apply();
            Assert.Equal(MeshHash(autoUncached), MeshHash(autoCached));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(autoCached, cache.Inverted));

            // 2. M9 direction A: when unchanged == true, copy is seeded in both Inverted and orientedCopies.
            DMesh3 outward = MakeGridBox(Vector3d.Zero, 1.0, 3);
            var cacheA = new MeshRobustRepair.RepairApplyCache();
            DMesh3 copyA = cacheA.GetOrientedCopy(outward);
            int hitsBefore = cacheA.Inverted.Hits;
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(copyA, cacheA.Inverted));
            Assert.Equal(hitsBefore + 1, cacheA.Inverted.Hits);
            DMesh3 copyA2 = cacheA.GetOrientedCopy(copyA);
            Assert.Equal(1, cacheA.OrientedCopyHits);
            Assert.True(ReferenceEquals(copyA, copyA2));

            // 3. M9 direction B: when unchanged == false (InsideOutAsAWhole flips the whole mesh, leaving a small
            //    closed component inverted), copy MUST NOT be seeded as clean/self-oriented!
            DMesh3 inwardOpen = MakeGridBox(Vector3d.Zero, 10.0, 3);
            inwardOpen.RemoveTriangle(inwardOpen.TriangleIndices().First(), false, false);
            inwardOpen.ReverseOrientation(false);
            DMesh3 smallOutward = MakeGridBox(new Vector3d(30.0, 0.0, 0.0), 1.0, 2);
            MeshEditor.Append(inwardOpen, smallOutward);
            // (an open triangle beyond it: a closed part apart from every open one would keep its direction)
            var sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(60, -10, -10)), sheet.AppendVertex(new Vector3d(60, 10, -10)),
                sheet.AppendVertex(new Vector3d(60, 0, 10)));
            MeshEditor.Append(inwardOpen, sheet);

            var cacheB = new MeshRobustRepair.RepairApplyCache();
            DMesh3 copyB = cacheB.GetOrientedCopy(inwardOpen);
            // InsideOutAsAWhole flipped everything, so smallOutward is now inverted in copyB.
            var invOnCopyB = MeshPostRepairCleanup.OrientationFlips(copyB, cacheB.Inverted);
            Assert.Single(invOnCopyB);
            DMesh3 reorientedB = cacheB.GetOrientedCopy(copyB);
            Assert.Equal(MeshHash(WindingContouring.OrientedCopy(copyB)), MeshHash(reorientedB));
            Assert.Empty(MeshPostRepairCleanup.FindInvertedComponents(reorientedB));
        }

        [Fact]
        public void InvertedComponentsCache_InvalidatesOnShapeTimestampChange()
        {
            DMesh3 box = MakeGridBox(Vector3d.Zero, 1.0, 3);
            var cache = new MeshPostRepairCleanup.InvertedComponentsCache();

            var first = MeshPostRepairCleanup.OrientationFlips(box, cache);
            Assert.Empty(first);
            Assert.Equal(0, cache.Hits);
            Assert.Equal(1, cache.Misses);

            var second = MeshPostRepairCleanup.OrientationFlips(box, cache);
            Assert.Empty(second);
            Assert.Equal(1, cache.Hits);
            Assert.Equal(1, cache.Misses);

            // Mutate orientation (increments ShapeTimestamp): cache must miss and detect the inverted box.
            box.ReverseOrientation(false);
            var third = MeshPostRepairCleanup.OrientationFlips(box, cache);
            Assert.Single(third);
            Assert.Equal(1, cache.Hits);
            Assert.Equal(2, cache.Misses);

            // Query again at new ShapeTimestamp: cache hits again.
            var fourth = MeshPostRepairCleanup.OrientationFlips(box, cache);
            Assert.Single(fourth);
            Assert.Equal(2, cache.Hits);
            Assert.Equal(2, cache.Misses);
        }

        [Fact]
        public void Reuse_SameInstanceAppliedTwice_AndMutatedBetweenCalls_NoStaleCache()
        {
            DMesh3 meshA = MakeNestedOverlappingStandIn();
            DMesh3 meshB = MakeHollowIndentedStandIn();

            string expectedA = RunRepair(meshA, disableCache: true).hash;
            string expectedB = RunRepair(meshB, disableCache: true).hash;

            var r = new MeshRobustRepair(new DMesh3(meshA));
            Assert.True(r.Apply(), r.ResultReason);
            AssertCleanFinite(r.Mesh);
            Assert.Equal(expectedA, MeshHash(r.Mesh));

            // Re-run on the same instance with a different mesh (and again on meshA): must not reuse stale per-Apply state.
            r.Mesh = new DMesh3(meshB);
            Assert.True(r.Apply(), r.ResultReason);
            AssertCleanFinite(r.Mesh);
            Assert.Equal(expectedB, MeshHash(r.Mesh));

            r.Mesh = new DMesh3(meshA);
            Assert.True(r.Apply(), r.ResultReason);
            AssertCleanFinite(r.Mesh);
            Assert.Equal(expectedA, MeshHash(r.Mesh));
        }

        [Fact]
        public void Determinism_Parallel_Serial_ReverseSerial_AreBitIdentical()
        {
            DMesh3[] cases = {
                MakeNestedOverlappingStandIn(),
                MakeHollowIndentedStandIn(),
                MakeTouchingContactStandIn()
            };

            foreach (DMesh3 input in cases) {
                string hashParallel = RunWithSchedule(input, serial: false, order: 0, smallBudget: 1);
                string hashSerial = RunWithSchedule(input, serial: true, order: 0, smallBudget: -1);
                string hashReverse = RunWithSchedule(input, serial: true, order: -1, smallBudget: -1);
                Assert.Equal(hashParallel, hashSerial);
                Assert.Equal(hashParallel, hashReverse);
            }
        }

        static string RunWithSchedule(DMesh3 input, bool serial, int order, long smallBudget)
        {
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            long prevBudget = gParallel.SmallLoopBudgetTicksOnThisThread;
            gParallel.SerialOnThisThread = serial;
            gParallel.SerialOrderOnThisThread = order;
            gParallel.SmallLoopBudgetTicksOnThisThread = smallBudget;
            try {
                var r = new MeshRobustRepair(new DMesh3(input));
                Assert.True(r.Apply(), r.ResultReason);
                AssertCleanFinite(r.Mesh);
                return MeshHash(r.Mesh);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SmallLoopBudgetTicksOnThisThread = prevBudget;
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SimilarityAll_BitIdenticalToUncached_AndClean(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 transformed = Invariance.Transformed(MakeTouchingContactStandIn(), s);
            var uncached = RunRepair(transformed, disableCache: true);
            var cached = RunRepair(transformed, disableCache: false);

            Assert.True(cached.ok, $"{name}: {cached.repair.ResultReason}");
            AssertCleanFinite(cached.repair.Mesh);
            AssertBitIdentical(uncached, cached);
        }

        [Fact]
        public void Invariance_Pow2Scales_BitIdenticalToIdentity()
        {
            // CLAUDE.md 2^k bit-identity rule: Pow2Small and Pow2Large mapped back must match Identity bit for bit.
            foreach (var (label, input, expectLocalScan) in new[] {
                ("TouchingContact", MakeTouchingContactStandIn(), true),
                ("NestedOverlapping", MakeNestedOverlappingStandIn(), false)
            }) {
                var r0 = RunRepair(input, disableCache: false);
                Assert.True(r0.ok, $"{label} Identity: {r0.repair.ResultReason}");
                AssertCleanFinite(r0.repair.Mesh);
                if (expectLocalScan)
                    Assert.True(r0.repair.ApplyCacheSeparatedLocalScans >= 1);

                foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                    var rs = RunRepair(Invariance.Transformed(input, s), disableCache: false);
                    Assert.True(rs.ok, $"{label} {s.Name}: {rs.repair.ResultReason}");
                    AssertCleanFinite(rs.repair.Mesh);
                    if (expectLocalScan)
                        Assert.True(rs.repair.ApplyCacheSeparatedLocalScans >= 1, $"{label} {s.Name}: expected local scan");
                    DMesh3 back = Invariance.MappedBack(rs.repair.Mesh, s);
                    Assert.Equal("", Invariance.Difference(r0.repair.Mesh, back));
                    Assert.Equal(r0.hash, MeshHash(back));
                }
            }
        }

        [Fact]
        public void PinnedRepairCases_BitIdenticalWithAndWithoutCache()
        {
            // Pinned repair scenarios: clean pass-through, inverted shell, outward nested shell, open box with slit, intersecting boxes.
            DMesh3 clean = MakeGridBox(Vector3d.Zero, 1.0, 3);

            DMesh3 inverted = MakeGridBox(Vector3d.Zero, 1.0, 3);
            inverted.ReverseOrientation(false);

            DMesh3 outwardNested = MakeGridBox(new Vector3d(1, 1, 1), 1.0, 2);
            MeshEditor.Append(outwardNested, MakeGridBox(new Vector3d(1, 1, 1), 0.5, 2));

            DMesh3 openBox = MakeGridBox(Vector3d.Zero, 1.0, 3);
            openBox.RemoveTriangle(openBox.TriangleIndices().First(), false, false);

            DMesh3 overlappingBoxes = MakeGridBox(Vector3d.Zero, 1.0, 3);
            MeshEditor.Append(overlappingBoxes, MakeGridBox(new Vector3d(0.7, 0.3, 0.2), 1.0, 3));

            foreach (DMesh3 input in new[] { clean, inverted, outwardNested, openBox, overlappingBoxes }) {
                var uncached = RunRepair(input, disableCache: true, measureIoU: true);
                var cached = RunRepair(input, disableCache: false, measureIoU: true);
                AssertBitIdentical(uncached, cached);
                if (cached.ok)
                    AssertCleanFinite(cached.repair.Mesh);
            }
        }
    }
}
