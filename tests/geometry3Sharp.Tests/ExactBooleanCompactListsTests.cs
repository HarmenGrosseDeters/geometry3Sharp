using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit, high-degree wrap-around, CellGraph/classification parity, reuse, cancel/exception,
    /// and invariance/determinism tests for #4570 PR 2 (CompactPieceStacks, CompactPieceDeltas,
    /// sentinel beStart, clamped byte boundary vertex degree, in-place cgParent->cgPatch compaction,
    /// and compact degree-4 chain state arrays).
    /// </summary>
    [Collection("GParallelCallerFirst")]
    public class ExactBooleanCompactListsTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)))
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeOpenBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = MakeBox(x0, y0, z0, x1, y1, z1);
            var drop = new List<int>();
            foreach (int tid in m.TriangleIndices()) {
                if (Math.Abs(m.GetTriCentroid(tid).z - z1) < 1e-9)
                    drop.Add(tid);
            }
            foreach (int tid in drop)
                m.RemoveTriangle(tid);
            return m;
        }

        static DMesh3 MakeSheet(double z, double lo, double hi)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(lo, lo, z));
            int v1 = m.AppendVertex(new Vector3d(hi, lo, z));
            int v2 = m.AppendVertex(new Vector3d(hi, hi, z));
            int v3 = m.AppendVertex(new Vector3d(lo, hi, z));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        /// <summary>
        /// Builds a closed outward-oriented zig-zag star cone with <paramref name="sides"/> (even) triangles
        /// meeting at apex (0,0,0), oscillating between z = +0.5 and z = -0.5 on radius 2 so that the z = 0
        /// plane cuts all <paramref name="sides"/> lateral faces along <paramref name="sides"/> distinct radial rays
        /// all meeting at vertex (0,0,0).
        /// </summary>
        static DMesh3 MakeZigZagCone(int sides)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(0, 0, 0));
            int botCenter = m.AppendVertex(new Vector3d(0, 0, -2.0));
            var rimTop = new int[sides];
            var rimBot = new int[sides];
            for (int k = 0; k < sides; ++k) {
                double ang = (2.0 * Math.PI * k) / sides;
                double x = 2.0 * Math.Cos(ang);
                double y = 2.0 * Math.Sin(ang);
                double z = (k % 2 == 0) ? 0.5 : -0.5;
                rimTop[k] = m.AppendVertex(new Vector3d(x, y, z));
                rimBot[k] = m.AppendVertex(new Vector3d(x, y, -2.0));
            }
            for (int k = 0; k < sides; ++k) {
                int kn = (k + 1) % sides;
                // Outward-oriented top cone face (normal has +z component when apex->rimTop[k]->rimTop[kn] is CCW from +z).
                m.AppendTriangle(apex, rimTop[k], rimTop[kn]);
                // Outward-oriented cylindrical skirt at r = 2.
                m.AppendTriangle(rimTop[k], rimBot[k], rimBot[kn]);
                m.AppendTriangle(rimTop[k], rimBot[kn], rimTop[kn]);
                // Outward-oriented bottom disk at z = -2 (normal points -z).
                m.AppendTriangle(botCenter, rimBot[kn], rimBot[k]);
            }
            return m;
        }

        static void AssertCleanClosed(DMesh3 mesh, string context)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, context + ": empty mesh");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, true));
        }

        [Fact]
        public void CompactPieceStacks_SparseDenseEmpty_MatchesReferenceSemantics()
        {
            // 1. Empty sentinel.
            CompactPieceStacks none = CompactPieceStacks.None;
            Assert.True(none.Empty);
            Assert.Equal(-1, none.OffsetOf(0));
            Assert.False(none.HasStack(0));
            Assert.False(none.TryGet(0, out _, out _, out _));
            Assert.True(none.SameStack(0, 5));
            Assert.Null(none.ToListOrNull(0));

            // 2. Sparse mode (n >= 4096 and 3 * 16 < n) combining block and walk inputs.
            var blkP = new List<int>[] { new List<int> { 4, 20 }, null };
            var blkD = new List<int>[] { new List<int> { 2, 10, 15, 3, 10, 15, 22 }, null };
            var walkP = new List<int>[] { new List<int> { 50 } };
            var walkD = new List<int>[] { new List<int> { 2, 10, 15 } };
            CompactPieceStacks sparse = CompactPieceStacks.Build(4096, blkP, blkD, walkP, walkD);
            Assert.False(sparse.Empty);
            Assert.True(sparse.IsSparse);
            Assert.True(sparse.HasStack(4));
            Assert.True(sparse.HasStack(20));
            Assert.True(sparse.HasStack(50));
            Assert.False(sparse.HasStack(0));
            Assert.True(sparse.SameStack(4, 50));
            Assert.True(sparse.SameStack(0, 1));
            Assert.False(sparse.SameStack(4, 20));
            Assert.False(sparse.SameStack(4, 0));
            Assert.Equal(new List<int> { 10, 15 }, sparse.ToListOrNull(4));
            Assert.Equal(new List<int> { 10, 15, 22 }, sparse.ToListOrNull(20));
            Assert.Null(sparse.ToListOrNull(7));
            Assert.True(sparse.TryGet(20, out int[] buf, out int start, out int count));
            Assert.Equal(3, count);
            Assert.Equal(10, buf[start]);
            Assert.Equal(15, buf[start + 1]);
            Assert.Equal(22, buf[start + 2]);

            // 3. Dense mode (small n < 4096 always uses dense O(1) lookup).
            var dP = new List<int>[] { new List<int> { 1, 2, 5, 9 } };
            var dD = new List<int>[] { new List<int> { 2, 3, 7, 2, 3, 7, 2, 3, 8, 1, 3 } };
            CompactPieceStacks dense = CompactPieceStacks.Build(10, dP, dD, null, null);
            Assert.False(dense.Empty);
            Assert.False(dense.IsSparse);
            Assert.True(dense.SameStack(1, 2));
            Assert.False(dense.SameStack(1, 5));
            Assert.False(dense.SameStack(1, 9));
            Assert.False(dense.SameStack(1, 0));
            Assert.True(dense.SameStack(0, 8));
            Assert.Equal(new List<int> { 3, 8 }, dense.ToListOrNull(5));
        }

        [Fact]
        public void CompactPieceDeltas_SparseDenseEmptyDefault_MatchesReferenceAndRemap()
        {
            var output = new List<ExactMeshArrangement.OutputTriangle>();
            for (int i = 0; i < 4096; ++i)
                output.Add(new ExactMeshArrangement.OutputTriangle { Mesh = i % 2 });

            // 1. AllDefault sentinel.
            CompactPieceDeltas allDef = CompactPieceDeltas.AllDefaultInstance;
            Assert.True(allDef.AllDefault);
            Assert.True(allDef.SameDelta(output, 0, 2));
            Assert.False(allDef.SameDelta(output, 0, 1));
            Assert.Same(allDef, allDef.RemapToPatches(new[] { 0, 1 }));
            var w = new int[3];
            int nz = 0;
            allDef.ApplyDelta(output, new[] { 0, 1 }, w, ref nz, 0, +1);
            Assert.Equal(1, w[0]);
            Assert.Equal(1, nz);
            allDef.ApplyDelta(output, new[] { 0, 1 }, w, ref nz, 0, -1);
            Assert.Equal(0, w[0]);
            Assert.Equal(0, nz);

            // 2. Sparse mode (n >= 4096 and 4 * 16 < n) with EmptyDeltaOff (kind 0), explicit [(0, 1)] matching default of mesh 0, and multi-entry [(0, 2), (1, -3)].
            var blkIds = new List<int>[] { new List<int> { 2, 4, 6 }, new List<int> { 8 } };
            var blkKind = new List<int>[] { new List<int> { 0, 1, 1 }, new List<int> { 0 } };
            var blkData = new List<int>[] { new List<int> { 2, 0, 1, 4, 0, 2, 1, -3 }, new List<int>() };
            CompactPieceDeltas sparse = CompactPieceDeltas.Build(4096, blkIds, blkKind, blkData);
            Assert.False(sparse.AllDefault);
            Assert.True(sparse.IsSparse);
            Assert.Equal(CompactPieceDeltas.EmptyDeltaOff, sparse.OffsetOf(2));
            Assert.Equal(CompactPieceDeltas.DefaultOff, sparse.OffsetOf(0));
            // EmptyDeltaOff must NEVER equal DefaultOff, and must equal another EmptyDeltaOff.
            Assert.False(sparse.SameDelta(output, 0, 2));
            Assert.False(sparse.SameDelta(output, 2, 0));
            Assert.True(sparse.SameDelta(output, 2, 8));
            // Explicit [(0, 1)] matches DefaultOff on a mesh-0 piece (0), not mesh-1 piece (1).
            Assert.True(sparse.SameDelta(output, 0, 4));
            Assert.True(sparse.SameDelta(output, 4, 0));
            Assert.False(sparse.SameDelta(output, 1, 4));
            Assert.False(sparse.SameDelta(output, 6, 4));
            Assert.False(sparse.SameDelta(output, 6, 2));

            // 3. RemapToPatches into dense mode (4 patches: [0 (default), 2 (empty), 6 (multi), 8 (empty)] -> 3 non-default out of 4).
            int[] firstPiece = { 0, 2, 6, 8 };
            CompactPieceDeltas patchDeltas = sparse.RemapToPatches(firstPiece);
            Assert.False(patchDeltas.AllDefault);
            Assert.False(patchDeltas.IsSparse);
            // Apply empty delta -> no change.
            patchDeltas.ApplyDelta(output, firstPiece, w, ref nz, 1, +1);
            Assert.Equal(0, nz);
            Assert.Equal(0, w[0]);
            Assert.Equal(0, w[1]);
            // Apply multi-entry delta [(0, 2), (1, -3)] forward and undo.
            patchDeltas.ApplyDelta(output, firstPiece, w, ref nz, 2, +1);
            Assert.Equal(2, nz);
            Assert.Equal(2, w[0]);
            Assert.Equal(-3, w[1]);
            patchDeltas.ApplyDelta(output, firstPiece, w, ref nz, 2, -1);
            Assert.Equal(0, nz);
            Assert.Equal(0, w[0]);
            Assert.Equal(0, w[1]);
        }

        [Fact]
        public void HighDegreeBoundaryVertex_ClampedByteDegree_DoesNotWrapAt256()
        {
            // 258 zig-zag cone faces meet at apex (0,0,0), creating 258 radial degree-4 boundary edges at (0,0,0)
            // when intersected with the z = 0 face of slab B (258 % 256 == 2 would falsely chain across apex if unwrapped).
            DMesh3 cone = MakeZigZagCone(258);
            DMesh3 slab = MakeBox(-3, -3, -1, 3, 3, 0);

            var cgDedup = new ExactMeshBoolean(cone, slab, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1,
                CellGraphChainDedup = true
            };
            var cgNoDedup = new ExactMeshBoolean(cone, slab, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1,
                CellGraphChainDedup = false
            };
            var perPatch = new ExactMeshBoolean(cone, slab, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 999
            };

            Assert.True(cgDedup.Compute(), cgDedup.Error);
            Assert.True(cgNoDedup.Compute(), cgNoDedup.Error);
            Assert.True(perPatch.Compute(), perPatch.Error);

            Assert.True(cgDedup.UsedCellGraph);
            Assert.False(perPatch.UsedCellGraph);
            AssertCleanClosed(cgDedup.Result, "258-valent cone union");
            Assert.Equal("", Invariance.Difference(perPatch.Result, cgDedup.Result));
            Assert.Equal("", Invariance.Difference(cgNoDedup.Result, cgDedup.Result));
            // Outer rim chains reuse 1034 degree-4 edges; none of the 258 radial rays may falsely chain across the 258-valent apex.
            Assert.Equal(1034, cgDedup.CellGraphChainReused);
        }

        [Fact]
        public void CellGraph_ChainsZeroNetWeightsRegionClipCertInsideOutPredicate_MatchReferenceBitForBit()
        {
            // 1. Closed degree-4 chain: narrow pillar piercing straight through the interior of a wide flat slab.
            DMesh3 wide = MakeBox(0, 0, 0, 4, 4, 1);
            DMesh3 pillar = MakeBox(1, 1, -1, 3, 3, 2);
            var closedChainCompact = new ExactMeshBoolean(wide, pillar, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2, CellGraphMinPatches = 1, CellGraphChainDedup = true
            };
            var closedChainRetain = new ExactMeshBoolean(wide, pillar, ExactMeshBoolean.Operations.Union) {
                RetainClassification = true, CellGraphMinMeshes = 999
            };
            Assert.True(closedChainCompact.Compute(), closedChainCompact.Error);
            Assert.True(closedChainRetain.Compute(), closedChainRetain.Error);
            Assert.True(closedChainCompact.UsedCellGraph);
            Assert.True(closedChainCompact.CellGraphChainReused > 0, "Expected closed degree-4 chain reuse");
            AssertCleanClosed(closedChainCompact.Result, "closed chain union");
            Assert.Equal("", Invariance.Difference(closedChainRetain.Result, closedChainCompact.Result));

            // 2. Open degree-4 chain + coplanar faces + CoplanarWalk + RecordCertificate.
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 1);
            DMesh3 b = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 1);
            var openWalkCert = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                CullOutsideA = false,
                ArrangementLinearCoplanarPairs = false,
                RegionClipping = false,
                CoplanarWalk = true,
                CoplanarWalkMinPieces = 0,
                CoplanarWalkMinCoplanar = 0,
                RecordCertificate = true,
                ComputeExactVertices = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            var openRef = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                CullOutsideA = false,
                ArrangementLinearCoplanarPairs = false,
                RegionClipping = false,
                CoplanarWalk = true,
                CoplanarWalkMinPieces = 0,
                CoplanarWalkMinCoplanar = 0,
                RetainClassification = true,
                CellGraphMinMeshes = 999
            };
            Assert.True(openWalkCert.Compute(), openWalkCert.Error);
            Assert.True(openRef.Compute(), openRef.Error);
            Assert.True(openWalkCert.UsedCellGraph);
            AssertCleanClosed(openWalkCert.Result, "open walk cert diff");
            Assert.Equal("", Invariance.Difference(openRef.Result, openWalkCert.Result));
            Assert.Equal(openRef.Counts["coplanar_tests"], openWalkCert.Counts["coplanar_tests"]);
            Assert.Equal("", BooleanCertificate.From(openWalkCert).Check());

            // 2b. Non-walk scan: compact coplanar_stack_buf matches retained coplanar_stack counts bit-for-bit.
            var scanCompact = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                CullOutsideA = false, ArrangementLinearCoplanarPairs = false, RegionClipping = false, CoplanarWalk = false,
                CellGraphMinMeshes = 2, CellGraphMinPatches = 1
            };
            var scanRetain = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
                CullOutsideA = false, ArrangementLinearCoplanarPairs = false, RegionClipping = false, CoplanarWalk = false,
                RetainClassification = true, CellGraphMinMeshes = 999
            };
            Assert.True(scanCompact.Compute(), scanCompact.Error);
            Assert.True(scanRetain.Compute(), scanRetain.Error);
            Assert.Equal("", Invariance.Difference(scanRetain.Result, scanCompact.Result));
            Assert.Equal(scanRetain.Counts["coplanar_tests"], scanCompact.Counts["coplanar_tests"]);

            // 3. Zero-net coplanar stack: two touching boxes sharing a face with opposite orientations (cancels to EmptyDeltaOff).
            DMesh3 left = MakeBox(0, 0, 0, 1, 1, 1);
            DMesh3 right = MakeBox(1, 0, 0, 2, 1, 1);
            var touchCompact = new ExactMeshBoolean(left, right, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2, CellGraphMinPatches = 1
            };
            var touchRetain = new ExactMeshBoolean(left, right, ExactMeshBoolean.Operations.Union) {
                RetainClassification = true, CellGraphMinMeshes = 999
            };
            Assert.True(touchCompact.Compute(), touchCompact.Error);
            Assert.True(touchRetain.Compute(), touchRetain.Error);
            Assert.True(touchCompact.UsedCellGraph);
            AssertCleanClosed(touchCompact.Result, "touching opposite coplanar union");
            Assert.Equal("", Invariance.Difference(touchRetain.Result, touchCompact.Result));

            // 4. RegionClipping + linear coplanar pairs on subdivided coplanar boxes.
            DMesh3 subA = MakeBox(0, 0, 0, 2, 2, 1);
            DMesh3 subB = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 1);
            var rcCompact = new ExactMeshBoolean(subA, subB, ExactMeshBoolean.Operations.Intersection) {
                RegionClipping = true, CellGraphMinMeshes = 2, CellGraphMinPatches = 1
            };
            var rcRetain = new ExactMeshBoolean(subA, subB, ExactMeshBoolean.Operations.Intersection) {
                RegionClipping = true, RetainClassification = true, CellGraphMinMeshes = 999
            };
            Assert.True(rcCompact.Compute(), rcCompact.Error);
            Assert.True(rcRetain.Compute(), rcRetain.Error);
            AssertCleanClosed(rcCompact.Result, "region clip intersection");
            Assert.Equal("", Invariance.Difference(rcRetain.Result, rcCompact.Result));

            // 5. Custom WindingPredicate (symmetric difference XOR) on compact stack path.
            var xorCompact = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                WindingPredicate = w => (w[0] > 0) ^ (w[1] > 0),
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            var xorRetain = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                WindingPredicate = w => (w[0] > 0) ^ (w[1] > 0),
                RetainClassification = true,
                CellGraphMinMeshes = 999
            };
            Assert.True(xorCompact.Compute(), xorCompact.Error);
            Assert.True(xorRetain.Compute(), xorRetain.Error);
            Assert.True(xorCompact.Result.TriangleCount > 0);
            Assert.True(ExactMeshBoolean.IsWindingClosed(xorCompact.Result));
            Assert.Empty(SolidBooleanPipeline.CrossingTrianglesOfAll(xorCompact.Result));
            Assert.Equal("", Invariance.Difference(xorRetain.Result, xorCompact.Result));

            // 6. Inside-out closed input refusal on compact stack path (matches RetainClassification).
            DMesh3 flippedB = MakeBox(0.5, 0.5, 0.5, 2.5, 2.5, 2.5);
            flippedB.ReverseOrientation();
            var ioCompact = new ExactMeshBoolean(MakeBox(0, 0, 0, 2, 2, 2), flippedB, ExactMeshBoolean.Operations.Union) {
                RefuseInsideOutInputs = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            var ioRetain = new ExactMeshBoolean(MakeBox(0, 0, 0, 2, 2, 2), flippedB, ExactMeshBoolean.Operations.Union) {
                RefuseInsideOutInputs = true,
                RetainClassification = true,
                CellGraphMinMeshes = 999
            };
            Assert.False(ioCompact.Compute());
            Assert.False(ioRetain.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.InsideOutInput, ioCompact.Status);
            Assert.Equal(ioRetain.Status, ioCompact.Status);

            // 7. TriangleWeights path via ExactMeshSweptVolume (MergePlanes = true).
            var sv = new ExactMeshSweptVolume(MakeBox(0, 0, 0, 1, 1, 1), new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(2, 1, 0), new Vector3d(2, 2, 0)
            }) { MergePlanes = true };
            var svNoMerge = new ExactMeshSweptVolume(MakeBox(0, 0, 0, 1, 1, 1), new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(2, 1, 0), new Vector3d(2, 2, 0)
            }) { MergePlanes = false };
            Assert.True(sv.Compute(), sv.Error);
            Assert.True(svNoMerge.Compute(), svNoMerge.Error);
            AssertCleanClosed(sv.Result, "swept volume MergePlanes");
            Assert.True(Math.Abs(Invariance.Volume(sv.Result) - Invariance.Volume(svNoMerge.Result)) < 1e-6);
        }

        [Fact]
        public void Reuse_CancelException_OpenCoplanarSheets_InvarianceAndDeterminism()
        {
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 1);
            DMesh3 b = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 1);
            DMesh3 c = MakeBox(1.0, -0.5, -0.5, 1.5, 2.5, 1.5);

            // 1. Second Compute() on same ExactMeshBoolean instance.
            var op = new ExactMeshBoolean(new List<DMesh3> { a, b, c }, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCellGraph);
            AssertCleanClosed(op.Result, "3-box run 1");
            DMesh3 first = new DMesh3(op.Result);
            var firstCounts = new Dictionary<string, long>(op.Counts);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(firstCounts.Count, op.Counts.Count);
            foreach (var kv in firstCounts)
                Assert.Equal(kv.Value, op.Counts[kv.Key]);

            // 2. Cancel and exception mid-run followed by clean reuse.
            using (var cts = new CancellationTokenSource()) {
                var cop = new ExactMeshBoolean(new List<DMesh3> { a, b, c }, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1,
                    Cancellation = cts.Token,
                    PatchesReadyForTests = () => cts.Cancel()
                };
                Assert.False(cop.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, cop.Status);
                cop.Cancellation = CancellationToken.None;
                cop.PatchesReadyForTests = () => throw new InvalidOperationException("injected compact-lists fault");
                Assert.Throws<InvalidOperationException>(() => cop.Compute());
                cop.PatchesReadyForTests = null;
                Assert.True(cop.Compute(), cop.Error);
                Assert.Equal("", Invariance.Difference(first, cop.Result));
            }

            // 3. Open inputs and sheets cleanly bypass CompactPieceStacks (fallback to List<int>[]) and match retained reference.
            DMesh3 openB = MakeOpenBox(0.5, 0.5, 0.2, 2.5, 2.5, 1.5);
            var openOp = new ExactMeshBoolean(a, openB, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
            var openRef = new ExactMeshBoolean(a, openB, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, RetainClassification = true };
            Assert.True(openOp.Compute(), openOp.Error);
            Assert.True(openRef.Compute(), openRef.Error);
            Assert.Equal("", Invariance.Difference(openRef.Result, openOp.Result));

            DMesh3 sheet = MakeSheet(0.5, -1, 3);
            var sheetOp = new ExactMeshBoolean(a, sheet, ExactMeshBoolean.Operations.Difference) {
                Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }
            };
            var sheetRef = new ExactMeshBoolean(a, sheet, ExactMeshBoolean.Operations.Difference) {
                Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
                RetainClassification = true
            };
            Assert.True(sheetOp.Compute(), sheetOp.Error);
            Assert.True(sheetRef.Compute(), sheetRef.Error);
            AssertCleanClosed(sheetOp.Result, "sheet difference");
            Assert.Equal("", Invariance.Difference(sheetRef.Result, sheetOp.Result));

            // 4. Similarity.All() invariance + serial vs parallel determinism.
            double baseVol = Invariance.Volume(first);
            foreach (Similarity frame in Similarity.All()) {
                var fop = new ExactMeshBoolean(new List<DMesh3> {
                    Invariance.Transformed(a, frame),
                    Invariance.Transformed(b, frame),
                    Invariance.Transformed(c, frame)
                }, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 1
                };
                Assert.True(fop.Compute(), frame.Name + ": " + fop.Error);
                AssertCleanClosed(fop.Result, "invariance " + frame.Name);
                DMesh3 back = Invariance.MappedBack(fop.Result, frame);
                if (frame == Similarity.Identity || frame == Similarity.Pow2Small || frame == Similarity.Pow2Large)
                    Assert.Equal("", Invariance.Difference(first, back));
                else
                    Assert.True(Math.Abs(Invariance.Volume(back) - baseVol) < 1e-4, frame.Name + ": volume drift");
            }

            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var ser = new ExactMeshBoolean(new List<DMesh3> { a, b, c }, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2, CellGraphMinPatches = 1
                };
                Assert.True(ser.Compute(), ser.Error);
                gParallel.SerialOnThisThread = false;
                var par = new ExactMeshBoolean(new List<DMesh3> { a, b, c }, ExactMeshBoolean.Operations.Union) {
                    CellGraphMinMeshes = 2, CellGraphMinPatches = 1
                };
                Assert.True(par.Compute(), par.Error);
                Assert.Equal("", Invariance.Difference(ser.Result, par.Result));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }
    }
}
