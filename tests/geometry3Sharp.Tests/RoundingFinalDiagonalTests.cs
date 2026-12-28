using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Tests for two fixes from the MeshMiteredOffset robustness measurement:
    // 1) MeshRoundingRepair refreshing its degenerate-area diagonal to the final triangle bounds so it
    //    never reports IsClean = true while MeshRobustRepair.NotCleanReason reports "degenerate triangles"
    //    (observed on Thingi10K 70832 Outward 0.02).
    // 2) MeshMiteredOffset DoubleSided wording: closed inputs with uncancelled degenerate/sliver triangles
    //    report "closed mesh" instead of "open sheet" (observed on Thingi10K 1224387).
    public class RoundingFinalDiagonalTests
    {
        // Unit cube [0,1]^3 (initial diagonal sqrt(3) => 1e-12 * diag^2 = 3.0e-12) with:
        // - on z = 0: a borderline sliver triangle (v0, pSliver, v1) whose area is just above 1e-12 * initDiag^2
        //   (so initially clean) and strictly below 1e-12 * finalDiag^2 once pBump moves outward along -X.
        // - on x = 0: a tiny outward bump triangle (e0, e1, pBump) with fixed e0, e1 and locked edges so
        //   fix_degenerate moves pBump outward to x ≈ -6e-6, strictly expanding the bounding-box diagonal.
        static DMesh3 MakeDiagonalGrowthCube(out int[] sliverVerts, out int[] fixedVerts, out int[] lockedBumpVerts, double sliverArea = 3.000005e-12)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 0, 1));
            int v5 = m.AppendVertex(new Vector3d(1, 0, 1));
            int v6 = m.AppendVertex(new Vector3d(1, 1, 1));
            int v7 = m.AppendVertex(new Vector3d(0, 1, 1));

            // Bottom face z=0 split with borderline sliver (v0, pSliver, v1): area = 0.5 * 1.0 * h = sliverArea.
            double h = 2.0 * sliverArea;
            int pSliver = m.AppendVertex(new Vector3d(0.5, h, 0));
            m.AppendTriangle(v0, pSliver, v1);
            m.AppendTriangle(v1, pSliver, v2);
            m.AppendTriangle(v2, pSliver, v3);
            m.AppendTriangle(v3, pSliver, v0);

            // Top face z=1 (outward +Z)
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);

            // Front face y=0 (outward -Y)
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);

            // Back face y=1 (outward +Y)
            m.AppendTriangle(v2, v3, v7);
            m.AppendTriangle(v2, v7, v6);

            // Right face x=1 (outward +X)
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);

            // Left face x=0 (outward -X) with degenerate outward bump triangle (e0, e1, pBump):
            // base = 2e-6, height = 1e-13, area = 1e-19 << 3e-12; fix_degenerate moves pBump along (-1, 0, 0)
            // by s0 = 2 * (2 * 3e-12 / 2e-6) = 6e-6, growing the bounding-box diagonal.
            int e0 = m.AppendVertex(new Vector3d(0, 0.5 - 1e-6, 0.5));
            int e1 = m.AppendVertex(new Vector3d(0, 0.5 + 1e-6, 0.5));
            int pBump = m.AppendVertex(new Vector3d(-1e-13, 0.5, 0.5));
            m.AppendTriangle(v0, v4, e0);
            m.AppendTriangle(v4, v7, e1);
            m.AppendTriangle(v4, e1, e0);
            m.AppendTriangle(v7, v3, e1);
            m.AppendTriangle(v3, v0, e0);
            m.AppendTriangle(v3, e0, pBump);
            m.AppendTriangle(v3, pBump, e1);
            m.AppendTriangle(e0, e1, pBump);

            sliverVerts = new[] { v0, v1, pSliver };
            fixedVerts = new[] { v0, v3, v4, v7, e0, e1 };
            lockedBumpVerts = new[] { e0, e1, pBump };
            return m;
        }

        static Func<int, int, bool> BumpEdgeLock(int[] bumpVerts)
        {
            int e0 = bumpVerts[0], e1 = bumpVerts[1], p = bumpVerts[2];
            return (a, b) => {
                int lo = Math.Min(a, b), hi = Math.Max(a, b);
                return (lo == Math.Min(e0, e1) && hi == Math.Max(e0, e1))
                    || (lo == Math.Min(e0, p) && hi == Math.Max(e0, p))
                    || (lo == Math.Min(e1, p) && hi == Math.Max(e1, p));
            };
        }

        static DMesh3 ClosedCubeWithUncancelledSliver()
        {
            var cube = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            // Insert a sliver triangle strictly inside one bottom-face triangle near edge (v0, v1).
            int v0 = -1, v1 = -1, v2 = -1, tSplit = -1;
            foreach (int t in cube.TriangleIndices()) {
                Index3i tv = cube.GetTriangle(t);
                Vector3d a = cube.GetVertex(tv.a), b = cube.GetVertex(tv.b), c = cube.GetVertex(tv.c);
                if (a.z == 0 && b.z == 0 && c.z == 0) {
                    tSplit = t; v0 = tv.a; v1 = tv.b; v2 = tv.c;
                    break;
                }
            }
            Assert.True(tSplit >= 0);
            Vector3d mid = 0.5 * (cube.GetVertex(v0) + cube.GetVertex(v1));
            Vector3d towardC = (cube.GetVertex(v2) - mid).Normalized;
            int p = cube.AppendVertex(mid + 1e-13 * towardC);
            cube.RemoveTriangle(tSplit);
            cube.AppendTriangle(v0, v1, p);
            cube.AppendTriangle(v1, v2, p);
            cube.AppendTriangle(v2, v0, p);
            return cube;
        }

        [Fact]
        public void DiagonalGrowthDuringRepair_RepairsBorderlineSliver_MatchesNotCleanReason()
        {
            var mesh = MakeDiagonalGrowthCube(out int[] sliverV, out int[] fixedV, out int[] bumpV);
            double initDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            Assert.Equal(Math.Sqrt(3.0), initDiag, 11);
            double sliverArea = MathUtil.Area(mesh.GetVertex(sliverV[0]), mesh.GetVertex(sliverV[1]), mesh.GetVertex(sliverV[2]));
            Assert.True(sliverArea >= 1e-12 * initDiag * initDiag, $"sliver must start clean: area={sliverArea:R} eps={1e-12 * initDiag * initDiag:R}");

            var fixSet = new HashSet<int>(fixedV);
            var repair = new MeshRoundingRepair(mesh) {
                FixedVertexF = v => fixSet.Contains(v),
                FixedHard = true,
                LockedEdgeF = BumpEdgeLock(bumpV),
                RemoveTinyComponents = false,
                MaxDisplacement = 1e-5
            };
            bool ok = repair.Apply();
            double finalDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            Assert.True(finalDiag > initDiag, $"expected diagonal growth: init={initDiag:R} final={finalDiag:R}");
            Assert.True(ok, repair.NotCleanReason);
            Assert.True(repair.IsClean);
            Assert.Equal(0, repair.RemainingDegenerate);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.Equal(1.0, MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x, 4);
        }

        static Func<int, int, bool> TriEdgeLock(int[] a, int[] b = null)
        {
            bool InTri(int x, int y, int[] t)
            {
                if (t == null) return false;
                int lo = Math.Min(x, y), hi = Math.Max(x, y);
                return (lo == Math.Min(t[0], t[1]) && hi == Math.Max(t[0], t[1]))
                    || (lo == Math.Min(t[0], t[2]) && hi == Math.Max(t[0], t[2]))
                    || (lo == Math.Min(t[1], t[2]) && hi == Math.Max(t[1], t[2]));
            }
            return (x, y) => InTri(x, y, a) || InTri(x, y, b);
        }

        [Fact]
        public void DiagonalGrowthDuringRepair_LockedBorderlineSliver_ReportsUnclean()
        {
            var mesh = MakeDiagonalGrowthCube(out int[] sliverV, out int[] fixedV, out int[] bumpV);
            double initDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            var fixSet = new HashSet<int>(fixedV);
            foreach (int v in sliverV) fixSet.Add(v);

            var repair = new MeshRoundingRepair(mesh) {
                FixedVertexF = v => fixSet.Contains(v),
                FixedHard = true,
                LockedEdgeF = TriEdgeLock(bumpV, sliverV),
                RemoveTinyComponents = false,
                MaxDisplacement = 1e-5
            };
            bool ok = repair.Apply();
            double finalDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            Assert.True(finalDiag > initDiag, $"expected diagonal growth: init={initDiag:R} final={finalDiag:R}");
            Assert.False(ok);
            Assert.False(repair.IsClean);
            Assert.True(repair.RemainingDegenerate >= 1);
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        [Fact]
        public void DiagonalGrowthDuringRepair_InvarianceReuseDeterminism()
        {
            var baseMesh = MakeDiagonalGrowthCube(out _, out int[] fixedV, out int[] bumpV);
            var fixSet = new HashSet<int>(fixedV);
            var bumpLock = BumpEdgeLock(bumpV);

            double baselineVol = double.NaN;
            int baselineTris = -1;
            foreach (var sim in Similarity.All()) {
                var m = new DMesh3(baseMesh);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, sim.Apply(m.GetVertex(v)));
                var repair = new MeshRoundingRepair(m) {
                    FixedVertexF = v => fixSet.Contains(v),
                    FixedHard = true,
                    LockedEdgeF = bumpLock,
                    RemoveTinyComponents = false,
                    MaxDisplacement = 1e-5
                };
                Assert.True(repair.Apply(), $"{sim.Name}: {repair.NotCleanReason}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
                double vol = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x / (sim.Scale * sim.Scale * sim.Scale);
                if (double.IsNaN(baselineVol)) {
                    baselineVol = vol;
                    baselineTris = m.TriangleCount;
                } else if (sim.IsExact) {
                    Assert.Equal(baselineVol, vol, 12);
                    Assert.Equal(baselineTris, m.TriangleCount);
                } else {
                    Assert.Equal(baselineVol, vol, 3);
                }
            }

            // Reuse & determinism on fresh copy
            var r1Mesh = new DMesh3(baseMesh);
            var r2Mesh = new DMesh3(baseMesh);
            var r = new MeshRoundingRepair(r1Mesh) {
                FixedVertexF = v => fixSet.Contains(v), FixedHard = true, LockedEdgeF = bumpLock, RemoveTinyComponents = false, MaxDisplacement = 1e-5
            };
            Assert.True(r.Apply());
            r.Mesh = r2Mesh;
            Assert.True(r.Apply());
            Assert.Equal(r1Mesh.TriangleCount, r2Mesh.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r2Mesh, checkSelfIntersections: true));
            foreach (int v in r1Mesh.VertexIndices()) {
                Assert.Equal(r1Mesh.GetVertex(v), r2Mesh.GetVertex(v));
            }
        }

        [Fact]
        public void DoubleSided_ClosedMeshWithSliver_ReportsClosedMeshNotOpenSheet()
        {
            var closed = ClosedCubeWithUncancelledSliver();
            Assert.True(ExactMeshBoolean.IsWindingClosed(closed));

            var ds = new MeshMiteredOffset { Mesh = closed, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05 };
            Assert.False(ds.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InvalidInput, ds.Status);
            Assert.Contains("closed mesh contains uncancelled degenerate or sliver triangles", ds.Error);
            Assert.DoesNotContain("open sheet", ds.Error);

            // Reuse: calling Compute() again returns the exact same status and message.
            string firstError = ds.Error;
            Assert.False(ds.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InvalidInput, ds.Status);
            Assert.Equal(firstError, ds.Error);

            // Open sheet with an uncancelled sliver keeps its "open sheet" message.
            var sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(0, 0, 0)), b = sheet.AppendVertex(new Vector3d(1, 0, 0)), c = sheet.AppendVertex(new Vector3d(1, 1, 0));
            int dd = sheet.AppendVertex(new Vector3d(0, 1, 0)), p = sheet.AppendVertex(new Vector3d(0.5, 0.5 - 1e-13, 0));
            sheet.AppendTriangle(a, b, p);
            sheet.AppendTriangle(b, c, p);
            sheet.AppendTriangle(a, p, c);
            sheet.AppendTriangle(a, c, dd);
            var openDs = new MeshMiteredOffset { Mesh = sheet, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05 };
            Assert.False(openDs.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.InvalidInput, openDs.Status);
            Assert.Contains("open sheet contains uncancelled degenerate or sliver triangles", openDs.Error);
        }

        [Fact]
        public void DegenerateAreaDiagonal_DoesNotRefreshToFinalDiagonal()
        {
            // With DegenerateAreaDiagonal explicitly set to the initial diagonal sqrt(3), the borderline sliver
            // (area 3.000005e-12 > 1e-12 * 3) stays clean even after pBump expands the mesh's own diagonal.
            var mesh = MakeDiagonalGrowthCube(out int[] sliverV, out int[] fixedV, out int[] bumpV);
            double initDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            var fixSet = new HashSet<int>(fixedV);
            foreach (int v in sliverV) fixSet.Add(v);

            var repair = new MeshRoundingRepair(mesh) {
                FixedVertexF = v => fixSet.Contains(v),
                FixedHard = true,
                LockedEdgeF = TriEdgeLock(bumpV, sliverV),
                RemoveTinyComponents = false,
                MaxDisplacement = 1e-5,
                DegenerateAreaDiagonal = initDiag
            };
            bool ok = repair.Apply();
            double finalDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            Assert.True(finalDiag > initDiag, $"expected diagonal growth: init={initDiag:R} final={finalDiag:R}");
            Assert.True(ok, repair.NotCleanReason);
            Assert.Equal(0, repair.RemainingDegenerate);
        }

        [Fact]
        public void DiagonalGrowthDuringRepair_RaisesTheThresholdOfEveryPart()
        {
            // two cubes side by side; the box of both grows, and only the second cube has a sliver just above 1e-12 * diag^2
            var mesh = MakeDiagonalGrowthCube(out int[] sliverA, out int[] fixedA, out int[] bumpA, 3e-11);
            var second = MakeDiagonalGrowthCube(out int[] sliverB, out int[] fixedB, out int[] bumpB, 1.1e-11 * (1 + 2e-6));
            foreach (int v in second.VertexIndices())
                second.SetVertex(v, second.GetVertex(v) + new Vector3d(2, 0, 0));
            new MeshEditor(mesh).AppendMesh(second, out int[] map);
            sliverB = Array.ConvertAll(sliverB, v => map[v]);
            bumpB = Array.ConvertAll(bumpB, v => map[v]);
            var fixSet = new HashSet<int>(fixedA);
            fixSet.UnionWith(sliverA);
            fixSet.UnionWith(sliverB);
            foreach (int v in fixedB)
                fixSet.Add(map[v]);
            Func<int, int, bool> lockA = TriEdgeLock(bumpA, sliverA), lockB = TriEdgeLock(bumpB, sliverB);
            double initDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            double area = MathUtil.Area(mesh.GetVertex(sliverB[0]), mesh.GetVertex(sliverB[1]), mesh.GetVertex(sliverB[2]));
            Assert.True(area >= 1e-12 * initDiag * initDiag);

            var repair = new MeshRoundingRepair(mesh) {
                FixedVertexF = v => fixSet.Contains(v),
                FixedHard = true,
                LockedEdgeF = (a, b) => lockA(a, b) || lockB(a, b),
                RemoveTinyComponents = false,
                MaxDisplacement = 1e-4
            };
            bool ok = repair.Apply();
            double finalDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            Assert.True(area < 1e-12 * finalDiag * finalDiag, $"expected diagonal growth: init={initDiag:R} final={finalDiag:R}");
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.False(ok);
            Assert.Equal(1, repair.RemainingDegenerate);
        }
    }
}
