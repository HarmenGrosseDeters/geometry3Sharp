// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Godot;
using gs;
using Xunit;

namespace geometry3Sharp.Godot.Tests
{
    public class GodotZUpTests
    {
        static readonly Vector3d LargeAsymmetricOffset = new Vector3d(500_000.0, 5_600_000.0, 300.0);

        static DMesh3 MakeBaselineBox(Vector3d offset, bool withNormals)
        {
            var box = new TrivialBox3Generator
            {
                Box = new Box3d(offset + new Vector3d(10.0, 20.0, 30.0), new Vector3d(1.0, 1.75, 2.625))
            }.Generate().MakeDMesh();
            if (withNormals)
            {
                box.EnableVertexNormals(Vector3f.AxisZ);
                MeshNormals.QuickCompute(box);
                for (int vid = 0; vid < box.MaxVertexID; ++vid)
                {
                    if (box.IsVertex(vid))
                    {
                        Vector3f n = box.GetVertexNormal(vid);
                        box.SetVertexNormal(vid, n);
                    }
                }
            }
            else
            {
                box.DiscardVertexNormals();
            }
            box.EnableTriangleGroups();
            int k = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, k++ < 6 ? 7 : 42);
            return box;
        }

        static DPolyMesh MakeBaselinePolyBox(Vector3d offset)
        {
            Vector3d lo = offset + new Vector3d(10.0, 20.0, 30.0);
            Vector3d hi = offset + new Vector3d(12.0, 23.5, 35.25);
            var pm = new DPolyMesh();
            int[] v =
            {
                pm.AppendVertex(new Vector3d(lo.x, lo.y, lo.z)),
                pm.AppendVertex(new Vector3d(hi.x, lo.y, lo.z)),
                pm.AppendVertex(new Vector3d(hi.x, hi.y, lo.z)),
                pm.AppendVertex(new Vector3d(lo.x, hi.y, lo.z)),
                pm.AppendVertex(new Vector3d(lo.x, lo.y, hi.z)),
                pm.AppendVertex(new Vector3d(hi.x, lo.y, hi.z)),
                pm.AppendVertex(new Vector3d(hi.x, hi.y, hi.z)),
                pm.AppendVertex(new Vector3d(lo.x, hi.y, hi.z))
            };
            int[][] q =
            {
                new[] { v[0], v[3], v[2], v[1] },
                new[] { v[4], v[5], v[6], v[7] },
                new[] { v[0], v[1], v[5], v[4] },
                new[] { v[2], v[3], v[7], v[6] },
                new[] { v[0], v[4], v[7], v[3] },
                new[] { v[1], v[2], v[6], v[5] }
            };
            for (int i = 0; i < q.Length; ++i)
                pm.AppendFace(q[i], i < 3 ? 7 : 42);
            return pm;
        }

        static int[] FloatBits(Vector3[] vs)
            => vs.SelectMany(v => new[] { BitConverter.SingleToInt32Bits(v.X), BitConverter.SingleToInt32Bits(v.Y), BitConverter.SingleToInt32Bits(v.Z) }).ToArray();

        static long[] DoubleBits(Vector3d[] vs)
            => vs.SelectMany(v => new[] { BitConverter.DoubleToInt64Bits(v.x), BitConverter.DoubleToInt64Bits(v.y), BitConverter.DoubleToInt64Bits(v.z) }).ToArray();

        static Vector3[] SortedUnique(IEnumerable<Vector3> pts)
            => pts
                .Distinct()
                .OrderBy(p => p.X).ThenBy(p => p.Y).ThenBy(p => p.Z)
                .ToArray();

        static void AssertVec3Near(Vector3 expected, Vector3 actual, float tol = 1e-5f)
        {
            Assert.True(Math.Abs(expected.X - actual.X) <= tol, $"X mismatch: expected {expected}, got {actual}");
            Assert.True(Math.Abs(expected.Y - actual.Y) <= tol, $"Y mismatch: expected {expected}, got {actual}");
            Assert.True(Math.Abs(expected.Z - actual.Z) <= tol, $"Z mismatch: expected {expected}, got {actual}");
        }

        static void AssertVec3dNear(Vector3d expected, Vector3d actual, double tol = 1e-5)
        {
            Assert.True(Math.Abs(expected.x - actual.x) <= tol, $"x mismatch: expected {expected}, got {actual}");
            Assert.True(Math.Abs(expected.y - actual.y) <= tol, $"y mismatch: expected {expected}, got {actual}");
            Assert.True(Math.Abs(expected.z - actual.z) <= tol, $"z mismatch: expected {expected}, got {actual}");
        }

        static void AssertPointSetsMatch(Vector3[] expected, Vector3[] actual, string label, float tol = 1e-5f)
        {
            Vector3[] se = SortedUnique(expected);
            Vector3[] sa = SortedUnique(actual);
            Assert.True(se.Length == sa.Length, $"{label}: unique vertex count expected {se.Length}, got {sa.Length}");
            for (int i = 0; i < se.Length; ++i)
                AssertVec3Near(se[i], sa[i], tol);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ZUpTriangle_XYPlaneFacingPlusZ_FacesPlusYWithGodotClockwiseWinding(bool storedNormals)
        {
            var mesh = new DMesh3(false, false, false, false);
            if (storedNormals)
                mesh.EnableVertexNormals(Vector3f.AxisZ);
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendTriangle(v0, v1, v2);
            if (storedNormals)
            {
                mesh.SetVertexNormal(v0, Vector3f.AxisZ);
                mesh.SetVertexNormal(v1, Vector3f.AxisZ);
                mesh.SetVertexNormal(v2, Vector3f.AxisZ);
            }

            GodotMeshData data = mesh.ToGodotMeshData(new GodotMeshExportOptions { ZUpMesh = true });
            GodotSurfaceData s = Assert.Single(data.Surfaces);

            Assert.Equal(new[] { 0, 2, 1 }, s.Indices);
            AssertVec3Near(new Vector3(0, 0, 0), s.Vertices[0]);
            AssertVec3Near(new Vector3(1, 0, 0), s.Vertices[1]);
            AssertVec3Near(new Vector3(0, 0, -1), s.Vertices[2]);

            Assert.NotNull(s.Normals);
            for (int i = 0; i < 3; ++i)
                AssertVec3Near(new Vector3(0, 1, 0), s.Normals![i]);

            // With Godot CW front winding (a, b, c) = (0, 2, 1), (p2 - p0) x (p1 - p0) points outward (+Y),
            // matching (v[idx0] - v[idx2]) x (v[idx1] - v[idx0]).
            Vector3 p0 = s.Vertices[s.Indices[0]];
            Vector3 p1 = s.Vertices[s.Indices[1]];
            Vector3 p2 = s.Vertices[s.Indices[2]];
            Vector3 cwOutward = (p2 - p0).Cross(p1 - p0);
            AssertVec3Near(new Vector3(0, 1, 0), cwOutward);
            AssertVec3Near(new Vector3(0, -1, 0), (p1 - p0).Cross(p2 - p0));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ZUpAsymmetricBox_AllPathsProduceIdenticalPositions(bool useLargeOffset)
        {
            Vector3d offset = useLargeOffset ? LargeAsymmetricOffset : Vector3d.Zero;
            DMesh3 box = MakeBaselineBox(offset, withNormals: true);
            DPolyMesh polyBox = MakePolyBox(offset + new Vector3d(9.0, 18.25, 27.375), offset + new Vector3d(11.0, 21.75, 32.625));

            Vector3[] expected = box.VertexIndices()
                .Select(vid => box.GetVertex(vid).ToGodotFromZUp(offset))
                .ToArray();
            Assert.Equal(8, SortedUnique(expected).Length);

            // Confirm Z-up differs from identity Y-up mapping on this asymmetric box.
            Vector3[] yUpDefault = box.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset }).Surfaces.SelectMany(s => s.Vertices).ToArray();
            Assert.False(SortedUnique(expected).SequenceEqual(SortedUnique(yUpDefault)));

            // 1. DMesh3 export
            GodotMeshData dmeshData = box.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset, ZUpMesh = true });
            AssertPointSetsMatch(expected, dmeshData.Surfaces.SelectMany(s => s.Vertices).ToArray(), "DMesh3");

            // 2. DPolyMesh export (catches forgotten ZUpMesh copy inside FromDPolyMesh)
            GodotMeshData dpolyData = polyBox.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset, ZUpMesh = true });
            AssertPointSetsMatch(expected, dpolyData.Surfaces.SelectMany(s => s.Vertices).ToArray(), "DPolyMesh");

            // 3. ConvexHull3
            var hull = new ConvexHull3(box) { BuildMesh = false };
            Assert.True(hull.Compute());
            AssertPointSetsMatch(expected, GodotCollisionData.FromConvexHull(hull, offset, zUpMesh: true), "FromConvexHull");

            // 4. FromConvexMeshes
            AssertPointSetsMatch(expected, GodotCollisionData.FromConvexMeshes(new[] { box }, offset, zUpMesh: true)[0], "FromConvexMeshes");

            // 5. FromConvexDecomposition (both overloads)
            var decomp = new MeshConvexDecomposition(box) { MaxHulls = 1, ConcavityThreshold = 1.0 };
            Assert.True(decomp.Compute());
            AssertPointSetsMatch(expected, GodotCollisionData.FromConvexDecomposition(decomp.Pieces, offset, zUpMesh: true).SelectMany(p => p).ToArray(), "FromConvexDecomposition(pieces)");
            AssertPointSetsMatch(expected, GodotCollisionData.FromConvexDecomposition(decomp, offset, allowBestEffort: false, zUpMesh: true).SelectMany(p => p).ToArray(), "FromConvexDecomposition(decomp)");

            // 6. ToConcaveTriangleSoup
            AssertPointSetsMatch(expected, GodotCollisionData.ToConcaveTriangleSoup(box, flipWinding: true, originOffset: offset, zUpMesh: true), "ToConcaveTriangleSoup");

            // 7. Single points inverse round-trip
            foreach (Vector3d w in box.Vertices())
                AssertVec3dNear(w, w.ToGodotFromZUp(offset).ToG3dZUp(offset), 1e-4);
        }

        static DPolyMesh MakePolyBox(Vector3d lo, Vector3d hi)
        {
            var pm = new DPolyMesh();
            int[] v =
            {
                pm.AppendVertex(new Vector3d(lo.x, lo.y, lo.z)),
                pm.AppendVertex(new Vector3d(hi.x, lo.y, lo.z)),
                pm.AppendVertex(new Vector3d(hi.x, hi.y, lo.z)),
                pm.AppendVertex(new Vector3d(lo.x, hi.y, lo.z)),
                pm.AppendVertex(new Vector3d(lo.x, lo.y, hi.z)),
                pm.AppendVertex(new Vector3d(hi.x, lo.y, hi.z)),
                pm.AppendVertex(new Vector3d(hi.x, hi.y, hi.z)),
                pm.AppendVertex(new Vector3d(lo.x, hi.y, hi.z))
            };
            int[][] q =
            {
                new[] { v[0], v[3], v[2], v[1] },
                new[] { v[4], v[5], v[6], v[7] },
                new[] { v[0], v[1], v[5], v[4] },
                new[] { v[2], v[3], v[7], v[6] },
                new[] { v[0], v[4], v[7], v[3] },
                new[] { v[1], v[2], v[6], v[5] }
            };
            for (int i = 0; i < q.Length; ++i)
                pm.AppendFace(q[i], i < 3 ? 7 : 42);
            return pm;
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void ZUpRoundTrip_ExportAndImport_PreservesPositionsNormalsUVsColorsAndFaceGroups(bool useLargeOffset, bool weld)
        {
            Vector3d offset = useLargeOffset ? LargeAsymmetricOffset : Vector3d.Zero;
            DMesh3 src = MakeBaselineBox(offset, withNormals: true);
            src.EnableVertexUVs(Vector2f.Zero);
            src.EnableVertexColors(Vector3f.One);
            foreach (int vid in src.VertexIndices())
            {
                src.SetVertexUV(vid, new Vector2f(0.125f * (vid + 1), 0.25f * (vid % 3)));
                src.SetVertexColor(vid, new Vector3f(0.2f + 0.05f * vid, 0.4f, 0.8f - 0.04f * vid));
            }

            GodotMeshData exported = src.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset, ZUpMesh = true });
            DMesh3 imported = exported.ToDMesh3(new GodotMeshImportOptions { OriginOffset = offset, ZUpMesh = true, WeldVertices = weld, WeldTolerance = 1e-5 });

            Assert.Equal(src.TriangleCount, imported.TriangleCount);
            Assert.True(imported.HasVertexNormals);
            Assert.True(imported.HasVertexUVs);
            Assert.True(imported.HasVertexColors);
            Assert.True(imported.HasTriangleGroups);

            // Check face groups match
            var srcGroups = src.TriangleIndices().GroupBy(tid => src.GetTriangleGroup(tid)).ToDictionary(g => g.Key, g => g.Count());
            var impGroups = imported.TriangleIndices().GroupBy(tid => imported.GetTriangleGroup(tid)).ToDictionary(g => g.Key, g => g.Count());
            Assert.Equal(srcGroups, impGroups);

            // Check positions, normals, UVs, and colors match original Z-up source.
            foreach (int iv in imported.VertexIndices())
            {
                Vector3d p = imported.GetVertex(iv);
                Vector3f n = imported.GetVertexNormal(iv);
                Vector2f uv = imported.GetVertexUV(iv);
                Vector3f col = imported.GetVertexColor(iv);

                int best = src.VertexIndices().OrderBy(sv => (src.GetVertex(sv) - p).LengthSquared).First();
                AssertVec3dNear(src.GetVertex(best), p, 1e-4);
                Vector3f sn = src.GetVertexNormal(best);
                AssertVec3Near(new Vector3(sn.x, sn.y, sn.z), new Vector3(n.x, n.y, n.z), 1e-4f);
                Vector2f suv = src.GetVertexUV(best);
                Assert.True(Math.Abs(suv.x - uv.x) < 1e-5f && Math.Abs(suv.y - uv.y) < 1e-5f);
                Vector3f sc = src.GetVertexColor(best);
                Assert.True(Math.Abs(sc.x - col.x) < 1e-5f && Math.Abs(sc.y - col.y) < 1e-5f && Math.Abs(sc.z - col.z) < 1e-5f);
            }

            if (useLargeOffset)
            {
                // Converting before subtracting shifts the exported local coordinate by millions of units.
                Vector3d w0 = src.GetVertex(0);
                Vector3 correctLocal = w0.ToGodotFromZUp(offset);
                Vector3 convertedFirst = w0.ToGodotFromZUp(Vector3d.Zero) - new Vector3((float)offset.x, (float)offset.y, (float)offset.z);
                Assert.True((convertedFirst - correctLocal).Length() > 1_000_000.0f);
            }
        }

        [Fact]
        public void ZUpImport_MissingNormalFallback_RotatesGodotUpToG3ZUp()
        {
            var s0 = new GodotSurfaceData(
                new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, -1) },
                new[] { 0, 2, 1 },
                faceGroupId: 1,
                normals: new[] { new Vector3(0, 1, 0), new Vector3(0, 1, 0), new Vector3(0, 1, 0) });
            var s1 = new GodotSurfaceData(
                new[] { new Vector3(2, 0, 0), new Vector3(3, 0, 0), new Vector3(2, 0, -1) },
                new[] { 0, 2, 1 },
                faceGroupId: 2,
                normals: null);
            DMesh3 m = new GodotMeshData(new[] { s0, s1 }).ToDMesh3(new GodotMeshImportOptions { ZUpMesh = true, WeldVertices = false });
            for (int vid = 3; vid < 6; ++vid)
            {
                Vector3f n = m.GetVertexNormal(vid);
                AssertVec3Near(new Vector3(0, 0, 1), new Vector3(n.x, n.y, n.z), 1e-6f);
            }
        }

        [Fact]
        public void ZUpImport_WeldedMixedNormals_LateFillAndFallbackBothRotateToG3ZUp()
        {
            // s0 has no normals and creates the shared vertices (1,0,0) and (0,0,-1) via the welded new-vertex fallback.
            // s1 shares those two vertices (with opposite shared-edge orientation so the welded mesh is manifold) and
            // supplies normals (0,1,0), exercising the welded late-fill branch for existing vertices.
            // s2 has its own disjoint vertices with no normals, exercising the welded fallback independently of late fill.
            var s0 = new GodotSurfaceData(
                new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(0, 0, -1) },
                new[] { 0, 2, 1 },
                faceGroupId: 1,
                normals: null);
            var s1 = new GodotSurfaceData(
                new[] { new Vector3(1, 0, 0), new Vector3(1, 0, -1), new Vector3(0, 0, -1) },
                new[] { 0, 2, 1 },
                faceGroupId: 2,
                normals: new[] { new Vector3(0, 1, 0), new Vector3(0, 1, 0), new Vector3(0, 1, 0) });
            var s2 = new GodotSurfaceData(
                new[] { new Vector3(5, 0, 0), new Vector3(6, 0, 0), new Vector3(5, 0, -1) },
                new[] { 0, 2, 1 },
                faceGroupId: 3,
                normals: null);

            DMesh3 m = new GodotMeshData(new[] { s0, s1, s2 }).ToDMesh3(new GodotMeshImportOptions
            {
                ZUpMesh = true,
                WeldVertices = true,
                WeldTolerance = 1e-6
            });

            Assert.Equal(3, m.TriangleCount);
            Assert.Equal(7, m.VertexCount);
            Assert.True(m.HasVertexNormals);
            foreach (int vid in m.VertexIndices())
            {
                Vector3f n = m.GetVertexNormal(vid);
                AssertVec3Near(new Vector3(0, 0, 1), new Vector3(n.x, n.y, n.z), 1e-6f);
            }
        }

        [Fact]
        public void ZUpNormals_StoredAndComputed_BothConvertIdentically()
        {
            DMesh3 stored = MakeBaselineBox(LargeAsymmetricOffset, withNormals: true);
            DMesh3 computed = MakeBaselineBox(LargeAsymmetricOffset, withNormals: false);
            var opt = new GodotMeshExportOptions { OriginOffset = LargeAsymmetricOffset, ZUpMesh = true, ComputeNormalsIfMissing = true };

            GodotMeshData ds = stored.ToGodotMeshData(opt);
            GodotMeshData dc = computed.ToGodotMeshData(opt);

            Assert.Equal(ds.Surfaces.Count, dc.Surfaces.Count);
            for (int si = 0; si < ds.Surfaces.Count; ++si)
            {
                Assert.NotNull(ds.Surfaces[si].Normals);
                Assert.NotNull(dc.Surfaces[si].Normals);
                for (int i = 0; i < ds.Surfaces[si].Normals!.Length; ++i)
                    AssertVec3Near(ds.Surfaces[si].Normals![i], dc.Surfaces[si].Normals![i], 1e-5f);
            }

            // Also confirm DPolyMesh computed normals rotate cleanly (+Z face -> +Y normal).
            DPolyMesh pm = MakeBaselinePolyBox(LargeAsymmetricOffset);
            GodotMeshData dp = pm.ToGodotMeshData(opt);
            GodotMeshData dpYUp = pm.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = LargeAsymmetricOffset, ZUpMesh = false });
            Assert.Equal(dpYUp.Surfaces.Count, dp.Surfaces.Count);
            for (int si = 0; si < dp.Surfaces.Count; ++si)
            {
                for (int i = 0; i < dp.Surfaces[si].Normals!.Length; ++i)
                {
                    Vector3 ny = dpYUp.Surfaces[si].Normals![i];
                    AssertVec3Near(new Vector3(ny.X, ny.Z, -ny.Y), dp.Surfaces[si].Normals![i], 1e-6f);
                }
            }
        }

        [Fact]
        public void DefaultZUpFalse_BitIdenticalToMasterBaseline()
        {
            DMesh3 stored = MakeBaselineBox(LargeAsymmetricOffset, withNormals: true);
            GodotMeshData ds = stored.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = LargeAsymmetricOffset });
            Assert.Equal(new[] { 1091567616, 1100087296, 1104871424, 1093664768, 1100087296, 1104871424, 1093664768, 1101922304, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1100087296, 1107460096, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1107460096, 1091567616, 1101922304, 1107460096 }, FloatBits(ds.Surfaces[0].Vertices));
            Assert.Equal(new[] { -1084536153, -1090871690, -1104735153, 1060725018, -1093411663, -1089651253, 1062947495, 1056611958, -1104735153, -1086758630, 1054071985, -1089651253, -1086758630, -1093411663, 1057832395, 1062947495, -1090871690, 1042748495, 1060725018, 1054071985, 1057832395, -1084536153, 1056611958, 1042748495 }, FloatBits(ds.Surfaces[0].Normals!));
            Assert.Equal(new[] { 1, 3, 0, 1, 2, 3, 4, 6, 5, 4, 7, 6, 0, 7, 4, 0, 3, 7 }, ds.Surfaces[0].Indices);
            Assert.Equal(new[] { 1091567616, 1100087296, 1104871424, 1093664768, 1100087296, 1104871424, 1093664768, 1101922304, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1100087296, 1107460096, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1107460096, 1091567616, 1101922304, 1107460096 }, FloatBits(ds.Surfaces[1].Vertices));
            Assert.Equal(new[] { -1084536153, -1090871690, -1104735153, 1060725018, -1093411663, -1089651253, 1062947495, 1056611958, -1104735153, -1086758630, 1054071985, -1089651253, -1086758630, -1093411663, 1057832395, 1062947495, -1090871690, 1042748495, 1060725018, 1054071985, 1057832395, -1084536153, 1056611958, 1042748495 }, FloatBits(ds.Surfaces[1].Normals!));
            Assert.Equal(new[] { 5, 2, 1, 5, 6, 2, 0, 5, 1, 0, 4, 5, 7, 2, 6, 7, 3, 2 }, ds.Surfaces[1].Indices);

            // Repeatability & non-mutation check
            GodotMeshData ds2 = stored.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = LargeAsymmetricOffset });
            Assert.Equal(FloatBits(ds.Surfaces[0].Vertices), FloatBits(ds2.Surfaces[0].Vertices));
            Assert.Equal(FloatBits(ds.Surfaces[0].Normals!), FloatBits(ds2.Surfaces[0].Normals!));

            DMesh3 comp = MakeBaselineBox(LargeAsymmetricOffset, withNormals: false);
            GodotMeshData dc = comp.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = LargeAsymmetricOffset });
            Assert.Equal(new[] { 1091567616, 1100087296, 1104871424, 1093664768, 1100087296, 1104871424, 1093664768, 1101922304, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1100087296, 1107460096, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1107460096, 1091567616, 1101922304, 1107460096 }, FloatBits(dc.Surfaces[0].Vertices));
            Assert.Equal(new[] { -1084536153, -1090871690, -1104735153, 1060725018, -1093411663, -1089651253, 1062947495, 1056611958, -1104735153, -1086758630, 1054071985, -1089651253, -1086758630, -1093411663, 1057832395, 1062947495, -1090871690, 1042748495, 1060725018, 1054071985, 1057832395, -1084536153, 1056611958, 1042748495 }, FloatBits(dc.Surfaces[0].Normals!));
            Assert.Equal(new[] { 1, 3, 0, 1, 2, 3, 4, 6, 5, 4, 7, 6, 0, 7, 4, 0, 3, 7 }, dc.Surfaces[0].Indices);

            DPolyMesh pm = MakeBaselinePolyBox(LargeAsymmetricOffset);
            GodotMeshData dp = pm.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = LargeAsymmetricOffset });
            Assert.Equal(new[] { 1092616192, 1101004800, 1106247680, 1094713344, 1101004800, 1106247680, 1094713344, 1102839808, 1106247680, 1092616192, 1102839808, 1106247680, 1092616192, 1101004800, 1108148224, 1094713344, 1101004800, 1108148224, 1094713344, 1102839808, 1108148224, 1092616192, 1102839808, 1108148224 }, FloatBits(dp.Surfaces[0].Vertices));
            Assert.Equal(new[] { -1085077818, -1091490736, -1096759243, 1064443764, -1098228962, -1103595139, 1058450725, 1059861399, -1092249057, -1085077818, 1055992912, -1096759243, -1086758630, -1093411663, 1057832395, 1059291843, -1086660970, 1048127688, 1063723486, 1048843098, 1051728334, -1084536153, 1056611958, 1042748495 }, FloatBits(dp.Surfaces[0].Normals!));
            Assert.Equal(new[] { 0, 2, 3, 0, 1, 2, 4, 6, 5, 4, 7, 6, 0, 5, 1, 0, 4, 5 }, dp.Surfaces[0].Indices);

            var hull = new ConvexHull3(stored) { BuildMesh = false };
            Assert.True(hull.Compute());
            Assert.Equal(new[] { 1091567616, 1100087296, 1104871424, 1091567616, 1100087296, 1107460096, 1091567616, 1101922304, 1104871424, 1091567616, 1101922304, 1107460096, 1093664768, 1100087296, 1104871424, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1104871424, 1093664768, 1101922304, 1107460096 }, FloatBits(GodotCollisionData.FromConvexHull(hull, LargeAsymmetricOffset)));
            Assert.Equal(new[] { 1091567616, 1100087296, 1104871424, 1093664768, 1100087296, 1104871424, 1093664768, 1101922304, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1100087296, 1107460096, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1107460096, 1091567616, 1101922304, 1107460096 }, FloatBits(GodotCollisionData.FromConvexMeshes(new[] { stored }, LargeAsymmetricOffset)[0]));
            Assert.Equal(new[] { 1093664768, 1100087296, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1100087296, 1104871424, 1093664768, 1100087296, 1104871424, 1093664768, 1101922304, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1100087296, 1107460096, 1093664768, 1101922304, 1107460096, 1093664768, 1100087296, 1107460096, 1091567616, 1100087296, 1107460096, 1091567616, 1101922304, 1107460096, 1093664768, 1101922304, 1107460096, 1091567616, 1100087296, 1104871424, 1091567616, 1101922304, 1107460096, 1091567616, 1100087296, 1107460096, 1091567616, 1100087296, 1104871424, 1091567616, 1101922304, 1104871424, 1091567616, 1101922304, 1107460096, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1104871424, 1093664768, 1100087296, 1104871424, 1093664768, 1100087296, 1107460096, 1093664768, 1101922304, 1107460096, 1093664768, 1101922304, 1104871424, 1091567616, 1100087296, 1104871424, 1093664768, 1100087296, 1107460096, 1093664768, 1100087296, 1104871424, 1091567616, 1100087296, 1104871424, 1091567616, 1100087296, 1107460096, 1093664768, 1100087296, 1107460096, 1091567616, 1101922304, 1107460096, 1093664768, 1101922304, 1104871424, 1093664768, 1101922304, 1107460096, 1091567616, 1101922304, 1107460096, 1091567616, 1101922304, 1104871424, 1093664768, 1101922304, 1104871424 }, FloatBits(GodotCollisionData.ToConcaveTriangleSoup(stored, true, LargeAsymmetricOffset)));

            DMesh3 rt = ds.ToDMesh3(new GodotMeshImportOptions { OriginOffset = LargeAsymmetricOffset });
            Vector3d[] rtVs = rt.VertexIndices().OrderBy(i => i).Select(i => rt.GetVertex(i)).ToArray();
            Vector3[] rtNs = rt.VertexIndices().OrderBy(i => i).Select(i => new Vector3(rt.GetVertexNormal(i).x, rt.GetVertexNormal(i).y, rt.GetVertexNormal(i).z)).ToArray();
            int[] rtIs = rt.TriangleIndices().OrderBy(i => i).SelectMany(i => { var t = rt.GetTriangle(i); return new[] { t.a, t.b, t.c }; }).ToArray();
            Assert.Equal(new long[] { 4692333701676138496, 4707770984784986112, 4644466858097901568, 4692333736035876864, 4707770984784986112, 4644466858097901568, 4692333736035876864, 4707770988543082496, 4644466858097901568, 4692333701676138496, 4707770988543082496, 4644466858097901568, 4692333701676138496, 4707770984784986112, 4644559217074634752, 4692333736035876864, 4707770984784986112, 4644559217074634752, 4692333736035876864, 4707770988543082496, 4644559217074634752, 4692333701676138496, 4707770988543082496, 4644559217074634752, 4692333701676138496, 4707770984784986112, 4644466858097901568, 4692333736035876864, 4707770984784986112, 4644466858097901568, 4692333736035876864, 4707770988543082496, 4644466858097901568, 4692333701676138496, 4707770988543082496, 4644466858097901568, 4692333701676138496, 4707770984784986112, 4644559217074634752, 4692333736035876864, 4707770984784986112, 4644559217074634752, 4692333736035876864, 4707770988543082496, 4644559217074634752, 4692333701676138496, 4707770988543082496, 4644559217074634752 }, DoubleBits(rtVs));
            Assert.Equal(new[] { -1084536153, -1090871690, -1104735153, 1060725018, -1093411663, -1089651253, 1062947495, 1056611958, -1104735153, -1086758630, 1054071985, -1089651253, -1086758630, -1093411663, 1057832395, 1062947495, -1090871690, 1042748495, 1060725018, 1054071985, 1057832395, -1084536153, 1056611958, 1042748495, -1084536153, -1090871690, -1104735153, 1060725018, -1093411663, -1089651253, 1062947495, 1056611958, -1104735153, -1086758630, 1054071985, -1089651253, -1086758630, -1093411663, 1057832395, 1062947495, -1090871690, 1042748495, 1060725018, 1054071985, 1057832395, -1084536153, 1056611958, 1042748495 }, FloatBits(rtNs));
            Assert.Equal(new[] { 1, 0, 3, 1, 3, 2, 4, 5, 6, 4, 6, 7, 0, 4, 7, 0, 7, 3, 13, 9, 10, 13, 10, 14, 8, 9, 13, 8, 13, 12, 15, 14, 10, 15, 10, 11 }, rtIs);
        }
    }
}
