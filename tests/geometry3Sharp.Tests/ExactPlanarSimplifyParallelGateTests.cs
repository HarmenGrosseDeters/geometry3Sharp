using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the ExactPlanarSimplify.try_run_parallel pre-BFS single-component and global BFS/norm/probe work gate (#2232):
    /// bit-identity against master (ungated) and serial on both #2232 LongHoleGrid / localized-plate inputs and multi-component
    /// parallel inputs, size-series work bounds, exact budget boundaries, determinism, reuse, and Similarity.All() invariance.
    /// </summary>
    public class ExactPlanarSimplifyParallelGateTests
    {
        static DMesh3 HoleGridBox(Vector3d min, Vector3d max) =>
            new TrivialBox3Generator {
                Box = new Box3d((min + max) * 0.5, (max - min) * 0.5),
                NoSharedVertices = false
            }.Generate().MakeDMesh();

        static DMesh3 HoleGridCylinder(double cx, double cy, double z0, double height, double radius, int slices)
        {
            var m = new CappedCylinderGenerator {
                BaseRadius = (float)radius,
                TopRadius = (float)radius,
                Height = (float)height,
                Slices = slices,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisX, 90));
            MeshTransforms.Translate(m, new Vector3d(cx, cy, z0));
            return m;
        }

        static DMesh3 SubdividedBox(double x0, double y0, double z0, double x1, double y1, double z1, int div)
        {
            var m = new DMesh3();
            var map = new Dictionary<(int, int, int), int>();
            Func<int, int, int, int> vert = (ix, iy, iz) => {
                var key = (ix, iy, iz);
                if (map.TryGetValue(key, out int id)) return id;
                id = m.AppendVertex(new Vector3d(
                    x0 + (x1 - x0) * ix / div,
                    y0 + (y1 - y0) * iy / div,
                    z0 + (z1 - z0) * iz / div));
                map[key] = id;
                return id;
            };
            Action<int, int, int, int> quad = (a, b, c, d) => {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            };
            for (int u = 0; u < div; ++u)
                for (int v = 0; v < div; ++v) {
                    quad(vert(u, v, 0), vert(u, v + 1, 0), vert(u + 1, v + 1, 0), vert(u + 1, v, 0));
                    quad(vert(u, v, div), vert(u + 1, v, div), vert(u + 1, v + 1, div), vert(u, v + 1, div));
                    quad(vert(u, 0, v), vert(u + 1, 0, v), vert(u + 1, 0, v + 1), vert(u, 0, v + 1));
                    quad(vert(u, div, v), vert(u, div, v + 1), vert(u + 1, div, v + 1), vert(u + 1, div, v));
                    quad(vert(0, u, v), vert(0, u, v + 1), vert(0, u + 1, v + 1), vert(0, u + 1, v));
                    quad(vert(div, u, v), vert(div, u + 1, v), vert(div, u + 1, v + 1), vert(div, u, v + 1));
                }
            return m;
        }

        // Flat grid of gridN x gridN quads on z = z0 (normal +z if !flip else -z), optionally shifted in x.
        static void AppendFlatGrid(DMesh3 m, int gridN, double x0, double z0, bool flip)
        {
            int vBase = m.VertexCount;
            for (int iy = 0; iy <= gridN; ++iy)
                for (int ix = 0; ix <= gridN; ++ix)
                    m.AppendVertex(new Vector3d(x0 + ix, iy, z0));
            for (int iy = 0; iy < gridN; ++iy)
                for (int ix = 0; ix < gridN; ++ix) {
                    int a = vBase + iy * (gridN + 1) + ix;
                    int b = a + 1;
                    int c = a + (gridN + 1) + 1;
                    int d = a + (gridN + 1);
                    if (!flip) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, c, b); m.AppendTriangle(a, d, c); }
                }
        }

        static void BuildSimplifyInput(DMesh3 mesh, Func<Vector3d, bool> keepVertex, out ExactMeshArrangement arr,
            out List<Index3i> tris, out List<int> source, out List<bool> flipped, out bool[] keep)
        {
            arr = new ExactMeshArrangement(new List<DMesh3> { mesh });
            arr.Compute();
            tris = new List<Index3i>(mesh.TriangleCount);
            source = new List<int>(mesh.TriangleCount);
            flipped = new List<bool>(mesh.TriangleCount);
            keep = new bool[arr.PointCount];
            foreach (int vid in mesh.VertexIndices())
                keep[arr.Canonical(arr.VertexPoints[0][vid])] = keepVertex(mesh.GetVertex(vid));
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                Index3i f = mesh.GetTriangle(t);
                tris.Add(new Index3i(
                    arr.Canonical(arr.VertexPoints[0][f.a]),
                    arr.Canonical(arr.VertexPoints[0][f.b]),
                    arr.Canonical(arr.VertexPoints[0][f.c])));
                source.Add(arr.MeshTriangles[0][t]);
                flipped.Add(false);
            }
        }

        static void AssertBitIdentical(ExactPlanarSimplify a, ExactPlanarSimplify b, List<Index3i> aRes, List<Index3i> bRes)
        {
            Assert.Equal(a.Removed, b.Removed);
            Assert.Equal(a.Flips, b.Flips);
            Assert.Equal(a.EarTests, b.EarTests);
            Assert.Equal(a.EarExactOrients, b.EarExactOrients);
            Assert.Equal(a.Tris.Count, b.Tris.Count);
            for (int i = 0; i < a.Tris.Count; ++i)
                Assert.Equal(a.Tris[i], b.Tris[i]);
            Assert.Equal(aRes.Count, bRes.Count);
            for (int i = 0; i < aRes.Count; ++i)
                Assert.Equal(aRes[i], bRes[i]);
        }

        [Fact]
        public void ShippedDefaultBudgetFactor_IsPinned()
        {
            Assert.Equal(4, ExactPlanarSimplify.DefaultParallelBfsBudgetFactor);
            DMesh3 box = SubdividedBox(0, 0, 0, 1, 1, 1, 1);
            BuildSimplifyInput(box, _ => true, out var arr, out var tris, out var src, out var flp, out _);
            var s = new ExactPlanarSimplify(arr, tris, src, flp);
            Assert.True(s.ParallelGate);
            Assert.Equal(ExactPlanarSimplify.DefaultParallelBfsBudgetFactor, s.ParallelBfsBudgetFactor);
        }

        [Fact]
        public void SingleComponentPreCheck_SkipsWholeMeshBfs_AndMatchesUngatedAndSerial()
        {
            // Growing 1-plate grid (12, 24, 36) with removable vertices only in a localized 4x4 patch (16 >= DefaultParallelFrom).
            // All candidate stars are connected via same-group star edges -> Check 1 proves localComps == 1 with 0 BFS visits.
            // Also test two candidate stars separated by 1 shared edge (no common candidate vertex, connected only via edgeOwner):
            // kills mutating both Check 1 and its edgeOwner union loop.
            foreach (int gridN in new[] { 12, 24, 36 }) {
                var plate = new DMesh3();
                AppendFlatGrid(plate, gridN, 0.0, 0.0, false);
                Func<Vector3d, bool> keepF = p => !(p.x >= 1 && p.x <= 4 && p.y >= 1 && p.y <= 4);
                BuildSimplifyInput(plate, keepF, out var arr, out var tris, out var src, out var flp, out var keep);

                var ser = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
                ser.Run(keep);
                var ungated = new ExactPlanarSimplify(arr, tris, src, flp) { ParallelGate = false };
                ungated.Run(keep);
                var gated = new ExactPlanarSimplify(arr, tris, src, flp);
                gated.Run(keep);

                Assert.Equal(16, gated.Removed);
                Assert.True(gated.ParallelGateSkipped);
                Assert.Equal(0, gated.ParallelBfsVisited);
                Assert.Equal(0, gated.ParallelComponents);
                Assert.Equal(plate.TriangleCount, ungated.ParallelBfsVisited);
                AssertBitIdentical(ser, gated, ser.Result(), gated.Result());
                AssertBitIdentical(ungated, gated, ungated.Result(), gated.Result());
            }

            // Two candidate vertices (1,1) and (3,2) on a 10x10 grid: neither is in the other's star,
            // so star-union alone leaves 2 components; their stars share the same-group edge (2,1)-(2,2),
            // so ONLY the edgeOwner same-group edge union merges them to localComps == 1 (kills M2).
            var g10 = new DMesh3();
            AppendFlatGrid(g10, 10, 0.0, 0.0, false);
            Func<Vector3d, bool> keepTwoEdgeAdj = p => !((p.x == 1 && p.y == 1) || (p.x == 3 && p.y == 2));
            BuildSimplifyInput(g10, keepTwoEdgeAdj, out var arrE, out var trisE, out var srcE, out var flpE, out var keepE);
            var gatedE = new ExactPlanarSimplify(arrE, trisE, srcE, flpE) { ParallelFrom = 2 };
            gatedE.Run(keepE);
            var serE = new ExactPlanarSimplify(arrE, trisE, srcE, flpE) { Parallel = false };
            serE.Run(keepE);
            Assert.Equal(2, gatedE.Removed);
            Assert.True(gatedE.ParallelGateSkipped);
            Assert.Equal(0, gatedE.ParallelBfsVisited);
            AssertBitIdentical(serE, gatedE, serE.Result(), gatedE.Result());
        }

        [Fact]
        public void LocalizedTwoPlates_SizeSeries_CapsBfsAndNormWork_BitIdenticalToMaster()
        {
            // Two-plate slab (z = 0 and z = 5) growing across 3 sizes (16, 32, 48 => 1024, 4096, 9216 tris),
            // with localized removable candidates on both plates (localComps == 2, so Check 1 passes and Check 2 caps work).
            // Ungated BFS grows O(N) (1024 -> 4096 -> 9216); gated BFS stays strictly constant O(1) across all 3 sizes.
            int prevGatedVisited = -1;
            foreach (int gridN in new[] { 16, 32, 48 }) {
                var slab = new DMesh3();
                AppendFlatGrid(slab, gridN, 0.0, 5.0, false);
                AppendFlatGrid(slab, gridN, 0.0, 0.0, true);
                Func<Vector3d, bool> keepF = p => !(p.x >= 1 && p.x <= 3 && p.y >= 1 && p.y <= 3);
                BuildSimplifyInput(slab, keepF, out var arr, out var tris, out var src, out var flp, out var keep);

                var ser = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
                ser.Run(keep);
                var ungated = new ExactPlanarSimplify(arr, tris, src, flp) { ParallelGate = false };
                ungated.Run(keep);
                var gated = new ExactPlanarSimplify(arr, tris, src, flp);
                gated.Run(keep);

                Assert.Equal(18, gated.Removed);
                Assert.True(gated.ParallelGateSkipped);
                Assert.Equal(0, gated.ParallelComponents);
                Assert.Equal(slab.TriangleCount, ungated.ParallelBfsVisited);
                Assert.True(gated.ParallelBfsVisited > 0 && gated.ParallelBfsVisited < 200,
                    $"expected O(1) capped BFS visits, got {gated.ParallelBfsVisited} at gridN={gridN}");
                if (prevGatedVisited >= 0)
                    Assert.Equal(prevGatedVisited, gated.ParallelBfsVisited);
                prevGatedVisited = gated.ParallelBfsVisited;

                AssertBitIdentical(ser, gated, ser.Result(), gated.Result());
                AssertBitIdentical(ungated, gated, ungated.Result(), gated.Result());
            }
        }

        [Fact]
        public void BfsBudget_ExactBoundary_EnforcesLimitAndKillsOffByOne()
        {
            // Two disjoint 3x3 flat grids (18 tris each, 36 total), sharing ONE source triangle per plate so normBudget
            // never fires (0 new normalizations during BFS), isolating bfsBudget directly.
            // 1 candidate at (1,1) per plate => candStarCount = 12 (6 tris per star), total visited = 36 = 3 * candStarCount.
            var mesh = new DMesh3();
            AppendFlatGrid(mesh, 3, 0.0, 0.0, false);
            AppendFlatGrid(mesh, 3, 10.0, 0.0, false);
            BuildSimplifyInput(mesh, p => !((p.x == 1 && p.y == 1) || (p.x == 11 && p.y == 1)),
                out var arr, out var tris, out var src, out var flp, out var keep);
            // Share one source id per plate so same_group_as takes the same-source fast path (0 new normalizations during BFS).
            int srcPlate0 = src[0];
            int srcPlate1 = src[18];
            for (int i = 0; i < 18; ++i) src[i] = srcPlate0;
            for (int i = 18; i < 36; ++i) src[i] = srcPlate1;

            // candStarCount = 12, total visited = 36:
            // At factor = 3: bfsBudget = 36 == visited -> MUST take parallel path (kills `>=` off-by-one).
            var atCap = new ExactPlanarSimplify(arr, tris, src, flp) { ParallelFrom = 2, ParallelBfsBudgetFactor = 3 };
            atCap.Run(keep);
            Assert.False(atCap.ParallelGateSkipped);
            Assert.Equal(2, atCap.ParallelComponents);
            Assert.Equal(36, atCap.ParallelBfsVisited);

            // At factor = 2: bfsBudget = 24 < 36 -> MUST bail out at 25 visited (kills disabling bfsBudget).
            var overCap = new ExactPlanarSimplify(arr, tris, src, flp) { ParallelFrom = 2, ParallelBfsBudgetFactor = 2 };
            overCap.Run(keep);
            Assert.True(overCap.ParallelGateSkipped);
            Assert.Equal(0, overCap.ParallelComponents);
            Assert.Equal(25, overCap.ParallelBfsVisited);

            // Shipped default factor = 4 on two 4x4 grids (64 tris > 4 * 12 = 48, shared source per plate so normBudget is 0):
            // enforces bfsBudget at shipped default without lowering ParallelBfsBudgetFactor.
            var meshDef = new DMesh3();
            AppendFlatGrid(meshDef, 4, 0.0, 0.0, false);
            AppendFlatGrid(meshDef, 4, 10.0, 0.0, false);
            BuildSimplifyInput(meshDef, p => !((p.x == 2 && p.y == 2) || (p.x == 12 && p.y == 2)),
                out var arrD, out var trisD, out var srcD, out var flpD, out var keepD);
            int sd0 = srcD[0], sd1 = srcD[32];
            for (int i = 0; i < 32; ++i) srcD[i] = sd0;
            for (int i = 32; i < 64; ++i) srcD[i] = sd1;
            var defOver = new ExactPlanarSimplify(arrD, trisD, srcD, flpD) { ParallelFrom = 2 };
            defOver.Run(keepD);
            var serD = new ExactPlanarSimplify(arrD, trisD, srcD, flpD) { Parallel = false };
            serD.Run(keepD);
            Assert.True(defOver.ParallelGateSkipped);
            Assert.Equal(0, defOver.ParallelComponents);
            Assert.Equal(49, defOver.ParallelBfsVisited);
            AssertBitIdentical(serD, defOver, serD.Result(), defOver.Result());

            var ser = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            ser.Run(keep);
            AssertBitIdentical(ser, atCap, ser.Result(), atCap.Result());
            AssertBitIdentical(ser, overCap, ser.Result(), overCap.Result());
        }

        [Fact]
        public void NormBudget_AndProbeBudget_EnforceLimitsIndependently()
        {
            // 1. NormBudget exact boundary with non-coplanar distinct-source border triangles (same_group_as returns false):
            // two 2x2 plates (8 tris each, candStarCount = 12, shared source per plate => baseSrcGroups = 2, normBudget = 64,
            // bfsBudget = 4 * 12 = 48 >= 16, probeBudget = 768). Attach K distinct-source non-coplanar fins to border edge
            // (0,0,0)-(1,0,0) of plate 0: at K = 64 (exact boundary) parallel runs; at K = 65 normBudget bails out!
            // This exercises non-coplanar same_group_as==false normalizations and kills both disabling normBudget and `>=` off-by-one.
            foreach (int finCount in new[] { 64, 65 }) {
                var meshN = new DMesh3();
                AppendFlatGrid(meshN, 2, 0.0, 0.0, false);
                AppendFlatGrid(meshN, 2, 10.0, 0.0, false);
                var finTids = new int[finCount];
                var finTips = new int[finCount];
                for (int f = 0; f < finCount; ++f) {
                    int a = meshN.AppendVertex(new Vector3d(20.0 + f * 3.0, 0.0, 0.0));
                    int b = meshN.AppendVertex(new Vector3d(21.0 + f * 3.0, 0.0, 0.0));
                    int c = meshN.AppendVertex(new Vector3d(20.5 + f * 3.0, -0.5, 1.0 + 0.01 * f));
                    finTips[f] = c;
                    finTids[f] = meshN.AppendTriangle(a, b, c);
                }
                BuildSimplifyInput(meshN, p => !((p.x == 1 && p.y == 1) || (p.x == 11 && p.y == 1)),
                    out var arrN, out var trisN, out var srcN, out var flpN, out var keepN);
                // Keep only the 16 plate triangles (shared 1 source per plate), then attach finCount distinct-source fins on edge (0,1).
                var pTris = trisN.Take(16).ToList();
                var pSrc = Enumerable.Repeat(srcN[0], 8).Concat(Enumerable.Repeat(srcN[8], 8)).ToList();
                var pFlp = Enumerable.Repeat(false, 16).ToList();
                int pA = arrN.Canonical(arrN.VertexPoints[0][0]);
                int pB = arrN.Canonical(arrN.VertexPoints[0][1]);
                for (int f = 0; f < finCount; ++f) {
                    pTris.Add(new Index3i(pA, pB, arrN.Canonical(arrN.VertexPoints[0][finTips[f]])));
                    pSrc.Add(srcN[finTids[f]]);
                    pFlp.Add(false);
                }
                var gatedN = new ExactPlanarSimplify(arrN, pTris, pSrc, pFlp) { ParallelFrom = 2 };
                gatedN.Run(keepN);
                var serN = new ExactPlanarSimplify(arrN, pTris, pSrc, pFlp) { Parallel = false };
                serN.Run(keepN);
                if (finCount == 64) {
                    Assert.False(gatedN.ParallelGateSkipped);
                    Assert.Equal(2, gatedN.ParallelComponents);
                } else {
                    Assert.True(gatedN.ParallelGateSkipped);
                    Assert.Equal(0, gatedN.ParallelComponents);
                }
                AssertBitIdentical(serN, gatedN, serN.Result(), gatedN.Result());
            }

            // 2. ProbeBudget test (including rejected vertex-star scans): two 2x2 plates (16 tris <= bfsBudget = 48,
            // probeBudget = 16 * 48 = 768, shared 1 source per plate => 0 new plate norms). Attach 800 triangles touching
            // vertex (0,0,0) and 800 touching vertex (1,0,0) WITHOUT sharing edge (0,0)-(1,0), all mapped to one fin source
            // (so new norms = 0, bfsVisited <= 16, and ONLY scanning the high-degree vertex star pushes bfsProbes > 768).
            var meshP = new DMesh3();
            AppendFlatGrid(meshP, 2, 0.0, 0.0, false);
            AppendFlatGrid(meshP, 2, 10.0, 0.0, false);
            int f0 = meshP.AppendVertex(new Vector3d(0.0, -2.0, 0.0));
            int f1 = meshP.AppendVertex(new Vector3d(1.0, -2.0, 0.0));
            int f2 = meshP.AppendVertex(new Vector3d(0.5, -2.0, 1.0));
            int finTid = meshP.AppendTriangle(f0, f1, f2);
            Assert.True(finTid >= 0);
            BuildSimplifyInput(meshP, p => !((p.x == 1 && p.y == 1) || (p.x == 11 && p.y == 1)),
                out var arrP, out var trisP, out var srcP, out var flpP, out var keepP);
            int s0 = srcP[0], s1 = srcP[8], sFin = srcP[finTid];
            for (int i = 0; i < 8; ++i) srcP[i] = s0;
            for (int i = 8; i < 16; ++i) srcP[i] = s1;
            int vA = arrP.Canonical(arrP.VertexPoints[0][0]);
            int vB = arrP.Canonical(arrP.VertexPoints[0][1]);
            int vF0 = arrP.Canonical(arrP.VertexPoints[0][f0]);
            int vF1 = arrP.Canonical(arrP.VertexPoints[0][f1]);
            int vF2 = arrP.Canonical(arrP.VertexPoints[0][f2]);
            // Rejected scan entries at BOTH ends of edge (vA, vB) so min(da, db) > 768 while none contains the other endpoint!
            for (int f = 0; f < 800; ++f) {
                trisP.Add(new Index3i(vA, vF0, vF2));
                srcP.Add(sFin);
                flpP.Add(false);
                trisP.Add(new Index3i(vB, vF1, vF2));
                srcP.Add(sFin);
                flpP.Add(false);
            }

            var gatedP = new ExactPlanarSimplify(arrP, trisP, srcP, flpP) { ParallelFrom = 2 };
            gatedP.Run(keepP);
            var serP = new ExactPlanarSimplify(arrP, trisP, srcP, flpP) { Parallel = false };
            serP.Run(keepP);
            Assert.True(gatedP.ParallelGateSkipped);
            Assert.Equal(0, gatedP.ParallelComponents);
            Assert.True(gatedP.ParallelBfsProbes > 768);
            AssertBitIdentical(serP, gatedP, serP.Result(), gatedP.Result());

            // 3. Exact probeBudget boundary sweep (B - 1 / B / B + 1) using ParallelBfsProbeLimit:
            // asserts try_run_parallel skips iff bfsProbes > B (kills M14: `bfsProbes > probeBudget` -> `>=`).
            var meshB = new DMesh3();
            AppendFlatGrid(meshB, 2, 0.0, 0.0, false);
            AppendFlatGrid(meshB, 2, 10.0, 0.0, false);
            BuildSimplifyInput(meshB, p => !((p.x == 1 && p.y == 1) || (p.x == 11 && p.y == 1)),
                out var arrB, out var trisB, out var srcB, out var flpB, out var keepB);
            var baseB = new ExactPlanarSimplify(arrB, trisB, srcB, flpB) { ParallelFrom = 2 };
            baseB.Run(keepB);
            Assert.False(baseB.ParallelGateSkipped);
            Assert.Equal(2, baseB.ParallelComponents);
            long exactProbes = baseB.ParallelBfsProbes;
            Assert.True(exactProbes > 10, $"Expected > 10 BFS probes, got {exactProbes}");
            var serB = new ExactPlanarSimplify(arrB, trisB, srcB, flpB) { Parallel = false };
            serB.Run(keepB);

            foreach (long limit in new[] { exactProbes - 1, exactProbes, exactProbes + 1 }) {
                var runB = new ExactPlanarSimplify(arrB, trisB, srcB, flpB) {
                    ParallelFrom = 2,
                    ParallelBfsProbeLimit = limit
                };
                runB.Run(keepB);
                bool expectSkip = exactProbes > limit;
                Assert.Equal(expectSkip, runB.ParallelGateSkipped);
                Assert.Equal(expectSkip ? 0 : 2, runB.ParallelComponents);
                Assert.Equal(exactProbes, runB.ParallelBfsProbes);
                AssertBitIdentical(serB, runB, serB.Result(), runB.Result());
            }
        }

        [Fact]
        public void MultiComponentInputs_TakeParallelPath_AndAreDeterministic()
        {
            // 6-face subdivided box (div = 4 => 192 tris, 54 candidates across 6 components), plus SetGroupKeys and EnablePreserveSources.
            DMesh3 box = SubdividedBox(0, 0, 0, 2, 2, 2, 4);
            Func<Vector3d, bool> keepEdges = p =>
                ((p.x == 0 || p.x == 2 ? 1 : 0) + (p.y == 0 || p.y == 2 ? 1 : 0) + (p.z == 0 || p.z == 2 ? 1 : 0)) >= 2;
            BuildSimplifyInput(box, keepEdges, out var arr, out var tris, out var src, out var flp, out var keep);

            var ser = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            ser.Run(keep);
            var ungated = new ExactPlanarSimplify(arr, tris, src, flp) { ParallelGate = false };
            ungated.Run(keep);
            var gated = new ExactPlanarSimplify(arr, tris, src, flp);
            gated.Run(keep);

            Assert.False(gated.ParallelGateSkipped);
            Assert.Equal(6, gated.ParallelComponents);
            Assert.Equal(ungated.ParallelBfsVisited, gated.ParallelBfsVisited);
            AssertBitIdentical(ser, gated, ser.Result(), gated.Result());
            AssertBitIdentical(ungated, gated, ungated.Result(), gated.Result());

            // SetGroupKeys and EnablePreserveSources modes: gated equals ungated and serial bit for bit.
            var keys = new int[arr.Triangles.Count];
            for (int ti = 0; ti < keys.Length; ++ti) keys[ti] = ti % 2;
            var serK = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            serK.SetGroupKeys(keys); serK.Run(keep);
            var gatK = new ExactPlanarSimplify(arr, tris, src, flp);
            gatK.SetGroupKeys(keys); gatK.Run(keep);
            AssertBitIdentical(serK, gatK, serK.Result(out var skOut), gatK.Result(out var gkOut));
            Assert.Equal(skOut, gkOut);

            var serP = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            serP.EnablePreserveSources(); serP.Run(keep);
            var gatP = new ExactPlanarSimplify(arr, tris, src, flp);
            gatP.EnablePreserveSources(); gatP.Run(keep);
            AssertBitIdentical(serP, gatP, serP.Result(out var spSrc, out var spFlp), gatP.Result(out var gpSrc, out var gpFlp));
            Assert.Equal(spSrc, gpSrc);
            Assert.Equal(spFlp, gpFlp);

            // Determinism of the parallel path: repeated parallel runs and order adversary seeds.
            List<Index3i> expected = gated.Result();
            for (int run = 0; run < 4; ++run) {
                var par = new ExactPlanarSimplify(arr, tris, src, flp);
                par.Run(keep);
                Assert.Equal(6, par.ParallelComponents);
                Assert.False(par.ParallelGateSkipped);
                AssertBitIdentical(gated, par, expected, par.Result());
            }
            foreach (int seed in new[] { 0, -1, 1, 7 }) {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = seed;
                try {
                    var adv = new ExactPlanarSimplify(arr, tris, src, flp);
                    adv.Run(keep);
                    Assert.Equal(6, adv.ParallelComponents);
                    Assert.False(adv.ParallelGateSkipped);
                    AssertBitIdentical(gated, adv, expected, adv.Result());
                } finally {
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.SerialOnThisThread = false;
                }
            }
        }

        [Fact]
        public void Reuse_ResetsGateDiagnosticsAndMatchesFreshInstance()
        {
            // Re-running Run() on one ExactPlanarSimplify instance after a gate-skipped run resets ParallelBfsVisited and ParallelGateSkipped.
            var slab = new DMesh3();
            AppendFlatGrid(slab, 16, 0.0, 5.0, false);
            AppendFlatGrid(slab, 16, 0.0, 0.0, true);
            Func<Vector3d, bool> keepF = p => !(p.x >= 1 && p.x <= 3 && p.y >= 1 && p.y <= 3);
            BuildSimplifyInput(slab, keepF, out var arr, out var tris, out var src, out var flp, out var keep);

            var simp = new ExactPlanarSimplify(arr, tris, src, flp);
            simp.Run(keep);
            Assert.True(simp.ParallelGateSkipped);
            Assert.True(simp.ParallelBfsVisited > 0);
            Assert.True(simp.ParallelBfsProbes > 0);

            var keepAll = Enumerable.Repeat(true, keep.Length).ToArray();
            simp.Run(keepAll);
            Assert.False(simp.ParallelGateSkipped);
            Assert.Equal(0, simp.ParallelBfsVisited);
            Assert.Equal(0, simp.ParallelBfsProbes);
            Assert.Equal(0, simp.ParallelComponents);
        }

        [Fact]
        public void LongHoleGrid_Chain_IsBitIdenticalToSerialAndClean()
        {
            // 3x3 = 9 sequential 20-gon cylinder holes in a plate (exact #2232 LongHoleGrid construction):
            // gated parallel equals serial bit for bit at every step, and every result is closed, manifold, finite.
            const int n = 3;
            DMesh3 curPar = HoleGridBox(Vector3d.Zero, new Vector3d(10 * n + 10, 10 * n + 10, 5));
            DMesh3 curSer = new DMesh3(curPar);
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    DMesh3 cyl = HoleGridCylinder(10 + 10 * i, 10 + 10 * j, -1, 6, 2.5, 20);
                    var bPar = new ExactMeshBoolean(curPar, cyl, Ops.Difference) { RegionClipping = true };
                    Assert.True(bPar.Compute(), bPar.Error);
                    curPar = bPar.Result;
                    ResultChecks.AssertClosed(curPar, $"hole ({i},{j})");
                    Assert.True(Invariance.AllFinite(curPar));

                    gParallel.SerialOnThisThread = true;
                    try {
                        var bSer = new ExactMeshBoolean(curSer, cyl, Ops.Difference) { RegionClipping = true };
                        Assert.True(bSer.Compute(), bSer.Error);
                        curSer = bSer.Result;
                    } finally {
                        gParallel.SerialOnThisThread = false;
                    }
                    Assert.Equal("", Invariance.Difference(curSer, curPar));
                }

            // Reuse check on the final hole boolean instance (Compute() twice gives bit-identical closed result).
            DMesh3 lastCyl = HoleGridCylinder(10 * n, 10 * n, -1, 6, 2.5, 20);
            var reuseOp = new ExactMeshBoolean(curPar, lastCyl, Ops.Difference) { RegionClipping = true };
            Assert.True(reuseOp.Compute(), reuseOp.Error);
            DMesh3 first = new DMesh3(reuseOp.Result);
            ResultChecks.AssertClosed(first);
            Assert.True(reuseOp.Compute(), reuseOp.Error);
            Assert.Equal("", Invariance.Difference(first, reuseOp.Result));
        }

        [Fact]
        public void LongHoleGrid_InvariantOverSimilarityAll()
        {
            // Build a 2-hole plate, then punch a 3rd hole across all frames of Similarity.All():
            // 2^k scales must match bit for bit; all frames must be closed, manifold, finite with matching volume.
            DMesh3 plate = HoleGridBox(Vector3d.Zero, new Vector3d(40, 40, 5));
            for (int h = 0; h < 2; ++h) {
                var init = new ExactMeshBoolean(plate, HoleGridCylinder(10 + 10 * h, 10, -1, 6, 2.5, 20), Ops.Difference) { RegionClipping = true };
                Assert.True(init.Compute(), init.Error);
                plate = init.Result;
            }
            DMesh3 hole3 = HoleGridCylinder(20, 20, -1, 6, 2.5, 20);
            var baseOp = new ExactMeshBoolean(plate, hole3, Ops.Difference) { RegionClipping = true };
            Assert.True(baseOp.Compute(), baseOp.Error);
            DMesh3 baseRes = baseOp.Result;
            ResultChecks.AssertClosed(baseRes);
            Assert.True(Invariance.AllFinite(baseRes));
            double baseVol = Invariance.Volume(baseRes);

            foreach (Similarity sim in Similarity.All()) {
                var op = new ExactMeshBoolean(Invariance.Transformed(plate, sim), Invariance.Transformed(hole3, sim), Ops.Difference) { RegionClipping = true };
                Assert.True(op.Compute(), $"{sim.Name}: {op.Error}");
                DMesh3 res = op.Result;
                ResultChecks.AssertClosed(res, sim.Name);
                Assert.True(Invariance.AllFinite(res), sim.Name);
                DMesh3 back = Invariance.MappedBack(res, sim);
                if (sim.IsExact) {
                    Assert.Equal("", Invariance.Difference(baseRes, back));
                } else {
                    double tol = Math.Max(1e-6, 1e-4 * baseVol);
                    Assert.True(Math.Abs(baseVol - Invariance.Volume(back)) <= tol,
                        $"{sim.Name}: vol {Invariance.Volume(back)} vs {baseVol}");
                }
            }
        }
    }
}
