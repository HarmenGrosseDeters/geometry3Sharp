using System;
using g3;
using Godot;
using gs;
using Xunit;

namespace geometry3Sharp.Godot.Tests
{
    public class GodotCollisionDataTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var mesh = new DMesh3(false, false, false, false);
            mesh.AppendVertex(new Vector3d(min.x, min.y, min.z));
            mesh.AppendVertex(new Vector3d(max.x, min.y, min.z));
            mesh.AppendVertex(new Vector3d(max.x, max.y, min.z));
            mesh.AppendVertex(new Vector3d(min.x, max.y, min.z));
            mesh.AppendVertex(new Vector3d(min.x, min.y, max.z));
            mesh.AppendVertex(new Vector3d(max.x, min.y, max.z));
            mesh.AppendVertex(new Vector3d(max.x, max.y, max.z));
            mesh.AppendVertex(new Vector3d(min.x, max.y, max.z));

            int[][] tris =
            {
                new[] { 0, 2, 1 }, new[] { 0, 3, 2 },
                new[] { 4, 5, 6 }, new[] { 4, 6, 7 },
                new[] { 0, 1, 5 }, new[] { 0, 5, 4 },
                new[] { 3, 6, 2 }, new[] { 3, 7, 6 },
                new[] { 0, 4, 7 }, new[] { 0, 7, 3 },
                new[] { 1, 2, 6 }, new[] { 1, 6, 5 },
            };
            foreach (int[] t in tris)
                mesh.AppendTriangle(t[0], t[1], t[2]);
            return mesh;
        }

        static DMesh3 MakeLShapeSolid()
        {
            // Extruded L-shape in XY from z=0..1: base [0,2]x[0,1] plus arm [0,1]x[1,2] (volume = 3).
            var m = new DMesh3(false, false, false, false);
            Vector2d[] ring =
            {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1),
                new Vector2d(1, 1), new Vector2d(1, 2), new Vector2d(0, 2)
            };
            for (int i = 0; i < 6; ++i)
                m.AppendVertex(new Vector3d(ring[i].x, ring[i].y, 0));
            for (int i = 0; i < 6; ++i)
                m.AppendVertex(new Vector3d(ring[i].x, ring[i].y, 1));

            // Bottom (z=0, normal -Z) and top (z=1, normal +Z) split into 4 triangles each.
            int[][] caps =
            {
                new[] { 0, 2, 1 }, new[] { 0, 3, 2 }, new[] { 0, 4, 3 }, new[] { 0, 5, 4 },
            };
            foreach (int[] t in caps)
            {
                m.AppendTriangle(t[0], t[1], t[2]);
                m.AppendTriangle(t[0] + 6, t[2] + 6, t[1] + 6);
            }
            for (int i = 0; i < 6; ++i)
            {
                int next = (i + 1) % 6;
                m.AppendTriangle(i, next, next + 6);
                m.AppendTriangle(i, next + 6, i + 6);
            }
            return m;
        }

        static double SoupSignedVolume(Vector3[] soup)
        {
            double sum = 0.0;
            for (int i = 0; i < soup.Length; i += 3)
                sum += soup[i].ToG3d().Dot(soup[i + 1].ToG3d().Cross(soup[i + 2].ToG3d()));
            return sum / 6.0;
        }

        [Fact]
        public void FromConvexHull_ExtractsPointsWithOriginOffset()
        {
            var uncomputed = new ConvexHull3(new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ });
            Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexHull(uncomputed));

            var offset = new Vector3d(500_000.0, 5_600_000.0, 120.0);
            DMesh3 box = MakeBox(offset, offset + new Vector3d(2.0, 3.0, 4.0));
            var hull = new ConvexHull3(box) { BuildMesh = false };
            Assert.True(hull.Compute());

            Vector3[] pts = GodotCollisionData.FromConvexHull(hull, offset);
            Assert.Equal(8, pts.Length);
            foreach (Vector3 p in pts)
            {
                Assert.True(p.X == 0.0f || p.X == 2.0f);
                Assert.True(p.Y == 0.0f || p.Y == 3.0f);
                Assert.True(p.Z == 0.0f || p.Z == 4.0f);
            }
        }

        [Fact]
        public void FromConvexDecomposition_ExtractsPieceHulls()
        {
            DMesh3 lShape = MakeLShapeSolid();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(lShape, checkSelfIntersections: true));

            var decomp = new MeshConvexDecomposition(lShape)
            {
                ConcavityThreshold = 0.02,
                MaxHulls = 8,
                MaxThreads = 1
            };
            Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(decomp));
            Assert.True(decomp.Compute(), decomp.Error);
            Assert.True(decomp.Pieces.Count >= 2);

            Vector3[][] hullsFromDecomp = GodotCollisionData.FromConvexDecomposition(decomp);
            Vector3[][] hullsFromPieces = GodotCollisionData.FromConvexDecomposition(decomp.Pieces);
            Vector3[][] hullsFromMeshes = GodotCollisionData.FromConvexMeshes(decomp.Hulls);
            Assert.Equal(decomp.Pieces.Count, hullsFromDecomp.Length);
            Assert.Equal(hullsFromDecomp.Length, hullsFromPieces.Length);
            Assert.Equal(hullsFromDecomp.Length, hullsFromMeshes.Length);

            for (int i = 0; i < hullsFromDecomp.Length; ++i)
            {
                Assert.True(hullsFromDecomp[i].Length >= 4);
                Assert.Equal(hullsFromDecomp[i], hullsFromPieces[i]);
                Assert.Equal(hullsFromDecomp[i], hullsFromMeshes[i]);
            }
        }

        [Fact]
        public void FromConvexDecomposition_AppliesOriginOffsetToAllHulls()
        {
            var offset = new Vector3d(500_000.0, 5_600_000.0, 120.0);
            DMesh3 lShape = MakeLShapeSolid();
            MeshTransforms.Translate(lShape, offset);

            var decomp = new MeshConvexDecomposition(lShape)
            {
                ConcavityThreshold = 0.02,
                MaxHulls = 8,
                MaxThreads = 1
            };
            Assert.True(decomp.Compute(), decomp.Error);
            Assert.True(decomp.Pieces.Count >= 2);

            Vector3[][] fromDecomp = GodotCollisionData.FromConvexDecomposition(decomp, offset);
            Vector3[][] fromPieces = GodotCollisionData.FromConvexDecomposition(decomp.Pieces, offset);
            Assert.Equal(decomp.Pieces.Count, fromDecomp.Length);
            Assert.Equal(fromDecomp.Length, fromPieces.Length);

            for (int i = 0; i < fromDecomp.Length; ++i)
            {
                Assert.True(fromDecomp[i].Length >= 4);
                Assert.Equal(fromDecomp[i], fromPieces[i]);
                foreach (Vector3 p in fromDecomp[i])
                {
                    Assert.InRange(p.X, -1e-3f, 2.001f);
                    Assert.InRange(p.Y, -1e-3f, 2.001f);
                    Assert.InRange(p.Z, -1e-3f, 1.001f);
                }
            }
        }

        [Fact]
        public void FromConvexMeshes_SkipsUnreferencedVerticesAndHandlesEmpty()
        {
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            int dangling = box.AppendVertex(new Vector3d(999, 999, 999));
            Assert.True(box.IsVertex(dangling));

            Vector3[][] hulls = GodotCollisionData.FromConvexMeshes(new[] { new DMesh3(), box });
            Assert.Equal(2, hulls.Length);
            Assert.Empty(hulls[0]);
            Assert.Equal(8, hulls[1].Length);
            foreach (Vector3 p in hulls[1])
                Assert.True(p.X <= 1.0f);
        }

        [Fact]
        public void ToConcaveTriangleSoup_WindingSparseIdsAndUtmOffset()
        {
            Assert.Empty(GodotCollisionData.ToConcaveTriangleSoup(new DMesh3()));

            var offset = new Vector3d(100_000_000.0, 50_000_000.0, 250.0);
            DMesh3 box = MakeBox(offset, offset + new Vector3d(2.0, 3.0, 4.0));
            DMesh3 extra = MakeBox(offset + new Vector3d(10, 0, 0), offset + new Vector3d(11, 1, 1));
            new MeshEditor(box).AppendMesh(extra);
            foreach (int tid in new System.Collections.Generic.List<int>(box.TriangleIndices()))
            {
                Index3i t = box.GetTriangle(tid);
                if (box.GetVertex(t.a).x > offset.x + 5.0)
                    box.RemoveTriangle(tid, bRemoveIsolatedVertices: false);
            }
            Assert.False(box.IsCompact);

            Vector3[] cwSoup = GodotCollisionData.ToConcaveTriangleSoup(box, flipWinding: true, originOffset: offset);
            Vector3[] ccwSoup = GodotCollisionData.ToConcaveTriangleSoup(box, flipWinding: false, originOffset: offset);
            Assert.Equal(36, cwSoup.Length);
            Assert.Equal(36, ccwSoup.Length);
            Assert.Equal(-24.0, SoupSignedVolume(cwSoup), 6);
            Assert.Equal(24.0, SoupSignedVolume(ccwSoup), 6);

            // Non-finite and float-overflow rejected.
            var bad = new DMesh3();
            int a = bad.AppendVertex(new Vector3d(1e40, 0, 0));
            int b = bad.AppendVertex(new Vector3d(1e40 + 1, 0, 0));
            int c = bad.AppendVertex(new Vector3d(1e40, 1, 0));
            bad.AppendTriangle(a, b, c);
            Assert.Throws<ArgumentException>(() => GodotCollisionData.ToConcaveTriangleSoup(bad));
            Assert.Throws<ArgumentException>(() => GodotCollisionData.FromConvexMeshes(new[] { bad }));
        }

        [Fact]
        public void FromConvexDecomposition_StatusValidation()
        {
            // InvalidInput (empty mesh)
            var invalid = new MeshConvexDecomposition(new DMesh3());
            Assert.False(invalid.Compute());
            Assert.Equal(ConvexDecompositionStatus.InvalidInput, invalid.Status);
            var exInv = Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(invalid));
            Assert.Contains("InvalidInput", exInv.Message);

            // NotCleanInput (single open triangle)
            var open = new DMesh3();
            int v0 = open.AppendVertex(Vector3d.Zero);
            int v1 = open.AppendVertex(Vector3d.AxisX);
            int v2 = open.AppendVertex(Vector3d.AxisY);
            open.AppendTriangle(v0, v1, v2);
            var notClean = new MeshConvexDecomposition(open);
            Assert.False(notClean.Compute());
            Assert.Equal(ConvexDecompositionStatus.NotCleanInput, notClean.Status);
            var exNc = Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(notClean));
            Assert.Contains("NotCleanInput", exNc.Message);

            // Cancelled (pre-cancelled token)
            using (var cts = new System.Threading.CancellationTokenSource())
            {
                cts.Cancel();
                var cancelled = new MeshConvexDecomposition(MakeLShapeSolid()) { Cancellation = cts.Token };
                Assert.False(cancelled.Compute());
                Assert.Equal(ConvexDecompositionStatus.Cancelled, cancelled.Status);
                var exCan = Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(cancelled));
                Assert.Contains("Cancelled", exCan.Message);
            }

            // CutFailed (two disjoint unit spheres whose simplified 8-vertex hulls overlap)
            var sphereGen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 };
            DMesh3 sA = sphereGen.Generate().MakeDMesh();
            DMesh3 sB = sphereGen.Generate().MakeDMesh();
            MeshTransforms.Translate(sB, new Vector3d(1.44, 1.44, 0.0));
            MeshEditor.Append(sA, sB);
            var cutFailed = new MeshConvexDecomposition(sA)
            {
                ConcavityThreshold = 0.9,
                MaxVerticesPerHull = 8,
                PreventHullOverlap = true,
                AllowOverlapFallback = false,
                MergeHulls = false,
                CertifyConcavity = false,
                MaxThreads = 1
            };
            Assert.False(cutFailed.Compute());
            Assert.Equal(ConvexDecompositionStatus.CutFailed, cutFailed.Status);
            var exCut = Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(cutFailed));
            Assert.Contains("CutFailed", exCut.Message);

            // BudgetExceeded (MaxHulls = 1 on concave L-shape): refused by default; opt-in via allowBestEffort: true.
            var budget = new MeshConvexDecomposition(MakeLShapeSolid())
            {
                ConcavityThreshold = 0.01,
                MaxHulls = 1,
                MaxThreads = 1
            };
            Assert.False(budget.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, budget.Status);
            var exBudget = Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(budget));
            Assert.Contains("BudgetExceeded", exBudget.Message);
            Assert.Contains("allowBestEffort", exBudget.Message);

            Vector3[][] bestEffort = GodotCollisionData.FromConvexDecomposition(budget, allowBestEffort: true);
            Assert.Single(bestEffort);
            Assert.True(bestEffort[0].Length >= 4);

            // Hard failure statuses still throw even when allowBestEffort is true.
            Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(invalid, allowBestEffort: true));
            Assert.Throws<InvalidOperationException>(() => GodotCollisionData.FromConvexDecomposition(cutFailed, allowBestEffort: true));
        }
    }
}
