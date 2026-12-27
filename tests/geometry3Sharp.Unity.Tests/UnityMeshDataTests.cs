#nullable enable
using System;
using System.Collections.Generic;
using g3;
using geometry3Sharp.Tests;
using Xunit;

namespace geometry3Sharp.Unity.Tests
{
    public class UnityMeshDataTests
    {
        static DMesh3 CreateProceduralBox(double size = 2.0, bool withAttributes = false)
        {
            DMesh3 box = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(size * 0.5, size * 0.5, size * 0.5)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();

            if (withAttributes)
            {
                MeshNormals.QuickCompute(box);
                box.EnableVertexUVs(Vector2f.Zero);
                box.EnableVertexColors(Vector3f.One);
                box.EnableTriangleGroups(0);

                foreach (int vid in box.VertexIndices())
                {
                    Vector3d p = box.GetVertex(vid);
                    box.SetVertexUV(vid, new Vector2f((float)(p.x * 0.25 + 0.5), (float)(p.y * 0.25 + 0.5)));
                    box.SetVertexColor(vid, new Vector3f(
                        (float)(0.5 + 0.2 * p.x),
                        (float)(0.5 + 0.2 * p.y),
                        (float)(0.5 + 0.2 * p.z)));
                }

                int idx = 0;
                int[] groups = { 10, -1, 3, 0, 10, 3 };
                foreach (int tid in box.TriangleIndices())
                {
                    box.SetTriangleGroup(tid, groups[idx % groups.Length]);
                    idx++;
                }
            }

            return box;
        }

        [Theory]
        [InlineData(true, UnityHandednessFlipAxis.NegateZ)]
        [InlineData(true, UnityHandednessFlipAxis.NegateX)]
        [InlineData(false, UnityHandednessFlipAxis.NegateZ)]
        public void DMesh3_RoundTrip_PreservesVolume_Manifoldness_Attributes_And_Groups(
            bool flipHandedness,
            UnityHandednessFlipAxis flipAxis)
        {
            DMesh3 original = CreateProceduralBox(2.0, withAttributes: true);
            Assert.True(original.IsClosed());
            Assert.True(original.CheckValidity(false, FailMode.ReturnOnly));
            Vector2d origVA = MeshMeasurements.VolumeArea(original, original.TriangleIndices(), original.GetVertex);

            var exportOpts = new UnityMeshExportOptions
            {
                FlipHandedness = flipHandedness,
                FlipAxis = flipAxis,
                FlipV = true
            };
            UnityMeshData unityData = UnityMeshData.FromDMesh3(original, exportOpts);

            Assert.Equal(original.VertexCount, unityData.VertexCount);
            Assert.Equal(original.TriangleCount, unityData.TriangleCount);
            Assert.Equal(UnityIndexFormat.UInt16, unityData.IndexFormat);
            Assert.NotNull(unityData.Normals);
            Assert.NotNull(unityData.UVs);
            Assert.NotNull(unityData.Colors);

            // Verify FlipV = true directly on exported UnityMeshData.UVs (kills ignore-FlipV mutants)
            foreach (int vid in original.VertexIndices())
            {
                Vector2f origUv = original.GetVertexUV(vid);
                Assert.Equal(new Vector2f(origUv.x, 1.0f - origUv.y), unityData.UVs![vid]);
            }

            // Submeshes must be strictly sorted ascending by FaceGroupId: -1, 0, 3, 10
            Assert.Equal(4, unityData.SubMeshCount);
            Assert.Equal(new[] { -1, 0, 3, 10 },
                new[]
                {
                    unityData.SubMeshes[0].FaceGroupId,
                    unityData.SubMeshes[1].FaceGroupId,
                    unityData.SubMeshes[2].FaceGroupId,
                    unityData.SubMeshes[3].FaceGroupId
                });

            if (flipHandedness)
            {
                // Flipped winding + reflected normals must point outward in LH space
                for (int k = 0; k < unityData.Indices.Length; k += 3)
                {
                    int i0 = unityData.Indices[k];
                    int i1 = unityData.Indices[k + 1];
                    int i2 = unityData.Indices[k + 2];
                    Vector3f p0 = unityData.Vertices[i0];
                    Vector3f p1 = unityData.Vertices[i1];
                    Vector3f p2 = unityData.Vertices[i2];
                    Vector3f lhOutward = (p1 - p0).Cross(p2 - p0);
                    Assert.True(lhOutward.Dot(unityData.Normals![i0]) > 0.0f);
                }
            }
            else
            {
                // FlipHandedness == false must keep exact RH vertex coordinates, RH normals, and RH CCW winding
                foreach (int vid in original.VertexIndices())
                {
                    Assert.Equal((Vector3f)original.GetVertex(vid), unityData.Vertices[vid]);
                    Assert.Equal(original.GetVertexNormal(vid), unityData.Normals![vid]);
                }
                for (int k = 0; k < unityData.Indices.Length; k += 3)
                {
                    int i0 = unityData.Indices[k];
                    int i1 = unityData.Indices[k + 1];
                    int i2 = unityData.Indices[k + 2];
                    Vector3f p0 = unityData.Vertices[i0];
                    Vector3f p1 = unityData.Vertices[i1];
                    Vector3f p2 = unityData.Vertices[i2];
                    Vector3f rhOutward = (p1 - p0).Cross(p2 - p0);
                    Assert.True(rhOutward.Dot(unityData.Normals![i0]) > 0.0f);
                }
            }

            var importOpts = new UnityMeshImportOptions
            {
                FlipHandedness = flipHandedness,
                FlipAxis = flipAxis,
                FlipV = true
            };
            DMesh3 roundTrip = unityData.ToDMesh3(importOpts);

            Assert.True(roundTrip.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(roundTrip.IsClosed());
            Assert.True(roundTrip.HasVertexNormals);
            Assert.True(roundTrip.HasVertexUVs);
            Assert.True(roundTrip.HasVertexColors);
            Assert.True(roundTrip.HasTriangleGroups);
            Assert.Equal(original.VertexCount, roundTrip.VertexCount);
            Assert.Equal(original.TriangleCount, roundTrip.TriangleCount);

            Vector2d rtVA = MeshMeasurements.VolumeArea(roundTrip, roundTrip.TriangleIndices(), roundTrip.GetVertex);
            Assert.True(Math.Abs(origVA.x - rtVA.x) < 1e-5, $"Volume mismatch: {origVA.x} vs {rtVA.x}");
            Assert.True(Math.Abs(origVA.y - rtVA.y) < 1e-5, $"Area mismatch: {origVA.y} vs {rtVA.y}");

            foreach (int vid in roundTrip.VertexIndices())
            {
                Assert.True(original.GetVertex(vid).Distance(roundTrip.GetVertex(vid)) < 1e-6);
                Assert.True(original.GetVertexNormal(vid).Distance(roundTrip.GetVertexNormal(vid)) < 1e-6f);
                Assert.True(original.GetVertexUV(vid).Distance(roundTrip.GetVertexUV(vid)) < 1e-6f);
                Assert.True(original.GetVertexColor(vid).Distance(roundTrip.GetVertexColor(vid)) < 1e-6f);
            }

            // Exact per-triangle group preservation (each original (a, b, c) -> group must match roundTrip)
            var expectedTriGroups = new Dictionary<(int, int, int), int>();
            foreach (int tid in original.TriangleIndices())
                expectedTriGroups[ToTuple(original.GetTriangle(tid))] = original.GetTriangleGroup(tid);

            foreach (int tid in roundTrip.TriangleIndices())
            {
                (int, int, int) key = ToTuple(roundTrip.GetTriangle(tid));
                Assert.True(expectedTriGroups.TryGetValue(key, out int expectedGroup), $"Unexpected triangle {key}");
                Assert.Equal(expectedGroup, roundTrip.GetTriangleGroup(tid));
            }
        }

        static (int, int, int) ToTuple(Index3i t) => (t.a, t.b, t.c);

        [Fact]
        public void FragmentedSparseDMesh3_CompactsIDs_And_SortsSubMeshesDeterministically()
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 5 }.Generate().MakeDMesh();
            mesh.DiscardVertexNormals();
            mesh.EnableTriangleGroups(0);

            // Create sparse ID gaps in both vertices and triangles
            int[] initialTris = new int[mesh.TriangleCount];
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices())
                initialTris[ti++] = tid;

            for (int i = 0; i < initialTris.Length; ++i)
                mesh.SetTriangleGroup(initialTris[i], (i % 3 == 0) ? 7 : ((i % 3 == 1) ? -2 : 4));

            // Remove a vertex and its incident triangles, leaving gaps in VertexIndices & TriangleIndices
            int victimVid = 3;
            mesh.RemoveVertex(victimVid, true);
            Assert.False(mesh.IsCompact);
            Assert.True(mesh.MaxVertexID > mesh.VertexCount);
            Assert.True(mesh.MaxTriangleID > mesh.TriangleCount);

            // Source mesh lacks normals; ComputeNormalsIfMissing must NOT mutate source mesh
            UnityMeshData data = UnityMeshData.FromDMesh3(mesh);
            Assert.False(mesh.HasVertexNormals);
            Assert.NotNull(data.Normals);
            Assert.Equal(mesh.VertexCount, data.VertexCount);
            Assert.Equal(mesh.TriangleCount, data.TriangleCount);
            Assert.Equal(3, data.SubMeshCount);
            Assert.Equal(-2, data.SubMeshes[0].FaceGroupId);
            Assert.Equal(4, data.SubMeshes[1].FaceGroupId);
            Assert.Equal(7, data.SubMeshes[2].FaceGroupId);

            DMesh3 rt = data.ToDMesh3();
            Assert.True(rt.IsCompact);
            Assert.True(rt.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(mesh.VertexCount, rt.VertexCount);
            Assert.Equal(mesh.TriangleCount, rt.TriangleCount);
            Assert.True(Invariance.VertexDistance(mesh, rt) < 1e-5);
        }

        [Fact]
        public void SingleNonZeroFaceGroup_And_DisabledOptions_AreRespected()
        {
            DMesh3 box = CreateProceduralBox(2.0, withAttributes: false);
            box.DiscardTriangleGroups();
            box.EnableTriangleGroups(42);
            UnityMeshData sole = UnityMeshData.FromDMesh3(box);
            Assert.Equal(1, sole.SubMeshCount);
            Assert.Equal(42, sole.SubMeshes[0].FaceGroupId);
            DMesh3 rtSole = sole.ToDMesh3();
            foreach (int tid in rtSole.TriangleIndices())
                Assert.Equal(42, rtSole.GetTriangleGroup(tid));

            DMesh3 attrBox = CreateProceduralBox(2.0, withAttributes: true);
            UnityMeshData singleSubMesh = UnityMeshData.FromDMesh3(attrBox, new UnityMeshExportOptions
            {
                SplitSubMeshesByFaceGroup = false,
                IncludeNormals = false,
                IncludeUVs = false,
                IncludeColors = false
            });

            Assert.Equal(1, singleSubMesh.SubMeshCount);
            Assert.Equal(0, singleSubMesh.SubMeshes[0].FaceGroupId);
            Assert.Null(singleSubMesh.Normals);
            Assert.Null(singleSubMesh.UVs);
            Assert.Null(singleSubMesh.Colors);

            DMesh3 noGroups = singleSubMesh.ToDMesh3(new UnityMeshImportOptions { PreserveFaceGroups = false });
            Assert.False(noGroups.HasTriangleGroups);
            Assert.False(noGroups.HasVertexNormals);
            Assert.False(noGroups.HasVertexUVs);
            Assert.False(noGroups.HasVertexColors);
            Assert.True(noGroups.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(noGroups.IsClosed());
        }

        [Fact]
        public void DPolyMesh_Export_PreservesVolume_Groups_And_OutwardNormals()
        {
            // Build a closed unit cube as a DPolyMesh of 6 quads with descending group IDs
            var poly = new DPolyMesh();
            poly.AppendVertex(0, 0, 0); // 0
            poly.AppendVertex(1, 0, 0); // 1
            poly.AppendVertex(1, 1, 0); // 2
            poly.AppendVertex(0, 1, 0); // 3
            poly.AppendVertex(0, 0, 1); // 4
            poly.AppendVertex(1, 0, 1); // 5
            poly.AppendVertex(1, 1, 1); // 6
            poly.AppendVertex(0, 1, 1); // 7

            // Outward CCW faces
            poly.AppendQuad(0, 3, 2, 1, group: 50); // -Z
            poly.AppendQuad(4, 5, 6, 7, group: 10); // +Z
            poly.AppendQuad(0, 1, 5, 4, group: 30); // -Y
            poly.AppendQuad(2, 3, 7, 6, group: 10); // +Y
            poly.AppendQuad(0, 4, 7, 3, group: -5); // -X
            poly.AppendQuad(1, 2, 6, 5, group: 50); // +X

            UnityMeshData data = UnityMeshData.FromDPolyMesh(poly);
            Assert.Equal(8, data.VertexCount);
            Assert.Equal(12, data.TriangleCount);
            Assert.NotNull(data.Normals);
            Assert.Equal(4, data.SubMeshCount);
            Assert.Equal(new[] { -5, 10, 30, 50 },
                new[]
                {
                    data.SubMeshes[0].FaceGroupId,
                    data.SubMeshes[1].FaceGroupId,
                    data.SubMeshes[2].FaceGroupId,
                    data.SubMeshes[3].FaceGroupId
                });

            DMesh3 rt = data.ToDMesh3();
            Assert.True(rt.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(rt.IsClosed());
            Vector2d va = MeshMeasurements.VolumeArea(rt, rt.TriangleIndices(), rt.GetVertex);
            Assert.True(Math.Abs(va.x - 1.0) < 1e-6, $"Expected unit cube volume 1.0, got {va.x}");
            Assert.True(Math.Abs(va.y - 6.0) < 1e-6, $"Expected unit cube area 6.0, got {va.y}");

            // Check that computed normals point outward from cube center (0.5, 0.5, 0.5)
            var center = new Vector3d(0.5, 0.5, 0.5);
            foreach (int vid in rt.VertexIndices())
            {
                Vector3d outward = (rt.GetVertex(vid) - center).Normalized;
                Assert.True(((Vector3d)rt.GetVertexNormal(vid)).Dot(outward) > 0.9);
            }

            // FlipHandedness = false + OriginOffset + single group on DPolyMesh
            var offset = new Vector3d(100000000.0, 200000000.0, 50000000.0);
            var shiftedPoly = new DPolyMesh();
            for (int v = 0; v < poly.VertexCount; ++v)
                shiftedPoly.AppendVertex(poly.GetVertex(v) + offset);
            for (int f = 0; f < poly.FaceCount; ++f)
                shiftedPoly.AppendFace(poly.GetFace(f), group: 7);

            UnityMeshData rhData = UnityMeshData.FromDPolyMesh(shiftedPoly, new UnityMeshExportOptions
            {
                FlipHandedness = false,
                OriginOffset = offset
            });
            Assert.Equal(1, rhData.SubMeshCount);
            Assert.Equal(7, rhData.SubMeshes[0].FaceGroupId);
            DMesh3 rtShifted = rhData.ToDMesh3(new UnityMeshImportOptions
            {
                FlipHandedness = false,
                OriginOffset = offset
            });
            Assert.True(rtShifted.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(rtShifted.IsClosed());
            Assert.True(Math.Abs(MeshMeasurements.VolumeArea(rtShifted, rtShifted.TriangleIndices(), rtShifted.GetVertex).x - 1.0) < 1e-6);
        }

        [Fact]
        public void DPolyMesh_EdgeAvoidance_6Vertex7Face_ClosedManifold_Succeeds()
        {
            // Regression test for Finding 2: 6-vertex, 7-face closed manifold DPolyMesh (1 quad + 6 triangles, 11 edges).
            // Quad (0, 3, 2, 1) has diagonal 0-2 which already exists as the shared edge of triangles (2,0,4) and (0,2,5).
            // Naive EarClip without edge avoidance cuts diagonal 0-2 and creates a non-manifold edge with 4 faces!
            var poly = new DPolyMesh();
            poly.AppendVertex(-1, 0, 0);   // 0
            poly.AppendVertex(0, -1, -1);  // 1
            poly.AppendVertex(1, 0, 0);    // 2
            poly.AppendVertex(0, 1, -1);   // 3
            poly.AppendVertex(0, -1, 1);   // 4
            poly.AppendVertex(0, 1, 1);    // 5

            poly.AppendQuad(0, 3, 2, 1, group: 2);
            poly.AppendTriangle(0, 1, 4, group: 1);
            poly.AppendTriangle(1, 2, 4, group: 1);
            poly.AppendTriangle(2, 0, 4, group: 1);
            poly.AppendTriangle(3, 0, 5, group: 3);
            poly.AppendTriangle(2, 3, 5, group: 3);
            poly.AppendTriangle(0, 2, 5, group: 3);

            UnityMeshData data = UnityMeshData.FromDPolyMesh(poly);
            Assert.Equal(6, data.VertexCount);
            Assert.Equal(8, data.TriangleCount);
            Assert.Equal(3, data.SubMeshCount);

            DMesh3 rt = data.ToDMesh3();
            Assert.True(rt.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(rt.IsClosed());
            Vector2d va = MeshMeasurements.VolumeArea(rt, rt.TriangleIndices(), rt.GetVertex);
            Assert.True(va.x > 0.5, $"Expected positive closed volume, got {va.x}");
        }

        [Fact]
        public void ExtremeScale_ComputedNormals_NeverUnderflowOrOverflow()
        {
            // Tiny scale 2^-540 (cross product without scaling would be 2^-1080 == 0 in double!)
            double tiny = Math.Pow(2.0, -540);
            var tinyTet = new DMesh3(bWantNormals: false);
            int t0 = tinyTet.AppendVertex(new Vector3d(0, 0, 0));
            int t1 = tinyTet.AppendVertex(new Vector3d(tiny, 0, 0));
            int t2 = tinyTet.AppendVertex(new Vector3d(0, tiny, 0));
            int t3 = tinyTet.AppendVertex(new Vector3d(0, 0, tiny));
            tinyTet.AppendTriangle(t0, t2, t1);
            tinyTet.AppendTriangle(t0, t1, t3);
            tinyTet.AppendTriangle(t1, t2, t3);
            tinyTet.AppendTriangle(t2, t0, t3);

            UnityMeshData tinyData = UnityMeshData.FromDMesh3(tinyTet);
            Assert.NotNull(tinyData.Normals);
            for (int i = 0; i < tinyData.VertexCount; ++i)
            {
                Assert.True(tinyData.Normals![i].IsFinite);
                Assert.True(Math.Abs(tinyData.Normals[i].Length - 1.0f) < 1e-5f, $"Expected unit normal at 2^-540, got {tinyData.Normals[i]}");
            }

            // Huge scale 2^540 (cross product without scaling would be 2^1080 == +Infinity in double!)
            double huge = Math.Pow(2.0, 540);
            var hugeTet = new DMesh3(bWantNormals: false);
            int h0 = hugeTet.AppendVertex(new Vector3d(0, 0, 0));
            int h1 = hugeTet.AppendVertex(new Vector3d(huge, 0, 0));
            int h2 = hugeTet.AppendVertex(new Vector3d(0, huge, 0));
            int h3 = hugeTet.AppendVertex(new Vector3d(0, 0, huge));
            hugeTet.AppendTriangle(h0, h2, h1);
            hugeTet.AppendTriangle(h0, h1, h3);
            hugeTet.AppendTriangle(h1, h2, h3);
            hugeTet.AppendTriangle(h2, h0, h3);

            UnityMeshData hugeData = UnityMeshData.FromDMesh3(hugeTet, new UnityMeshExportOptions { RejectNonFinite = false });
            Assert.NotNull(hugeData.Normals);
            for (int i = 0; i < hugeData.VertexCount; ++i)
            {
                Assert.True(hugeData.Normals![i].IsFinite);
                Assert.True(Math.Abs(hugeData.Normals[i].Length - 1.0f) < 1e-5f, $"Expected unit normal at 2^540, got {hugeData.Normals[i]}");
            }

            // Mixed scales meeting at vertex 0: 2^-520 (normal +Z) and 2^-400 (normal +Y)
            double sSmall = Math.Pow(2.0, -520);
            double sLarge = Math.Pow(2.0, -400);
            var mixed = new DMesh3(bWantNormals: false);
            int m0 = mixed.AppendVertex(new Vector3d(0, 0, 0));
            int m1 = mixed.AppendVertex(new Vector3d(sSmall, 0, 0));
            int m2 = mixed.AppendVertex(new Vector3d(0, sSmall, 0));
            int m3 = mixed.AppendVertex(new Vector3d(0, 0, sLarge));
            int m4 = mixed.AppendVertex(new Vector3d(sLarge, 0, 0));
            mixed.AppendTriangle(m0, m1, m2); // +Z, scale 2^-1040
            mixed.AppendTriangle(m0, m3, m4); // +Y, scale 2^-800
            UnityMeshData mixedData = UnityMeshData.FromDMesh3(mixed);
            Assert.True(mixedData.Normals![0].IsFinite);
            Assert.True(Math.Abs(mixedData.Normals[0].Length - 1.0f) < 1e-5f);
            Assert.True(mixedData.Normals[0].Distance(Vector3f.AxisY) < 1e-5f);
        }

        [Theory]
        [InlineData(65535, UnityIndexFormat.UInt16)]
        [InlineData(65536, UnityIndexFormat.UInt32)]
        public void IndexFormat_AutoSelects_At_65535_Threshold(int vertexCount, UnityIndexFormat expected)
        {
            var mesh = new DMesh3(bWantNormals: false);
            for (int i = 0; i < vertexCount; ++i)
                mesh.AppendVertex(new Vector3d(i, 0, 0));
            mesh.AppendTriangle(0, 1, 2);

            UnityMeshData data = UnityMeshData.FromDMesh3(mesh, new UnityMeshExportOptions { IncludeNormals = false });
            Assert.Equal(vertexCount, data.VertexCount);
            Assert.Equal(expected, data.IndexFormat);
        }

        [Fact]
        public void Constructor_Validates_SubMeshes_Arrays_And_IndexFormat()
        {
            var verts3 = new[] { Vector3f.Zero, Vector3f.AxisX, Vector3f.AxisY };
            var indices6 = new[] { 0, 1, 2, 0, 2, 1 };

            // Explicit UInt16 at exactly 65535 vertices succeeds; at 65536 throws
            var verts65535 = new Vector3f[65535];
            var ok65535 = new UnityMeshData(verts65535, new[] { 0, 1, 2 }, indexFormat: UnityIndexFormat.UInt16);
            Assert.Equal(UnityIndexFormat.UInt16, ok65535.IndexFormat);
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                new UnityMeshData(new Vector3f[65536], new[] { 0, 1, 2 }, indexFormat: UnityIndexFormat.UInt16));
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                new UnityMeshData(verts3, new[] { 0, 1, 2 }, indexFormat: (UnityIndexFormat)99));

            // SubMesh partitioning checks (Finding 3)
            Assert.Throws<ArgumentException>(() =>
                new UnityMeshData(verts3, indices6, subMeshes: Array.Empty<UnitySubMeshData>()));
            Assert.Throws<ArgumentException>(() =>
                new UnityMeshData(verts3, indices6, subMeshes: new[] { new UnitySubMeshData(0, 3, 0) })); // incomplete
            Assert.Throws<ArgumentException>(() =>
                new UnityMeshData(verts3, new[] { 0, 1, 2, 0, 1, 2, 0, 1, 2 },
                    subMeshes: new[] { new UnitySubMeshData(0, 3, 0), new UnitySubMeshData(6, 3, 1) })); // gap
            Assert.Throws<ArgumentException>(() =>
                new UnityMeshData(verts3, indices6,
                    subMeshes: new[] { new UnitySubMeshData(0, 6, 0), new UnitySubMeshData(3, 3, 1) })); // overlap
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                new UnityMeshData(verts3, indices6,
                    subMeshes: new[] { new UnitySubMeshData(3, 6, 0) })); // exceeds Indices length
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                new UnityMeshData(Array.Empty<Vector3f>(), Array.Empty<int>(),
                    subMeshes: new[] { new UnitySubMeshData(0, 3, 0) })); // non-zero submesh on empty indices

            // Out-of-order complete partition is accepted
            var unordered = new UnityMeshData(verts3, indices6,
                subMeshes: new[] { new UnitySubMeshData(3, 3, 1), new UnitySubMeshData(0, 3, 0) });
            Assert.Equal(2, unordered.SubMeshCount);

            // UnitySubMeshData constructor guards
            Assert.Throws<ArgumentOutOfRangeException>(() => new UnitySubMeshData(-1, 3, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => new UnitySubMeshData(0, -3, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => new UnitySubMeshData(0, 4, 0));

            // Null / mismatched attribute array lengths
            Assert.Throws<ArgumentNullException>(() => new UnityMeshData(null!, Array.Empty<int>()));
            Assert.Throws<ArgumentNullException>(() => new UnityMeshData(verts3, null!));
            Assert.Throws<ArgumentException>(() => new UnityMeshData(verts3, new[] { 0, 1 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => new UnityMeshData(verts3, new[] { 0, 1, 99 }));
            Assert.Throws<ArgumentException>(() => new UnityMeshData(verts3, new[] { 0, 1, 2 }, normals: Array.Empty<Vector3f>()));
            Assert.Throws<ArgumentException>(() => new UnityMeshData(verts3, new[] { 0, 1, 2 }, tangents: Array.Empty<Vector4f>()));
            Assert.Throws<ArgumentException>(() => new UnityMeshData(verts3, new[] { 0, 1, 2 }, uvs: Array.Empty<Vector2f>()));
            Assert.Throws<ArgumentException>(() => new UnityMeshData(verts3, new[] { 0, 1, 2 }, colors: Array.Empty<Colorf>()));
        }

        [Fact]
        public void Utm_LargeCoordinates_1e8_PreservePrecision_WithOriginOffset()
        {
            var offset = new Vector3d(100000000.0, 200000000.0, 50000000.0);
            DMesh3 localBox = CreateProceduralBox(2.0, withAttributes: false);
            DMesh3 worldBox = new DMesh3(localBox);
            MeshTransforms.Translate(worldBox, offset);

            Vector2d expectedVA = MeshMeasurements.VolumeArea(localBox, localBox.TriangleIndices(), localBox.GetVertex);

            UnityMeshData data = UnityMeshData.FromDMesh3(worldBox, new UnityMeshExportOptions { OriginOffset = offset });
            DMesh3 rtWorld = data.ToDMesh3(new UnityMeshImportOptions { OriginOffset = offset });

            Assert.True(rtWorld.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(rtWorld.IsClosed());
            Vector2d rtVA = MeshMeasurements.VolumeArea(rtWorld, rtWorld.TriangleIndices(), rtWorld.GetVertex);
            Assert.True(Math.Abs(expectedVA.x - rtVA.x) < 1e-5);
            Assert.True(Invariance.VertexDistance(worldBox, rtWorld) < 1e-6);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarity_All_Invariance_WithOriginOffset(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            DMesh3 baseMesh = CreateProceduralBox(2.0, withAttributes: false);
            DMesh3 transformed = Invariance.Transformed(baseMesh, s);

            Vector3d offset = s.Translation;
            UnityMeshData data = UnityMeshData.FromDMesh3(transformed, new UnityMeshExportOptions { OriginOffset = offset });
            DMesh3 rt = data.ToDMesh3(new UnityMeshImportOptions { OriginOffset = offset });

            Assert.True(rt.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(rt.IsClosed());
            Assert.True(Invariance.AllFinite(rt));

            DMesh3 mappedBack = Invariance.MappedBack(rt, s);
            double maxErr = Invariance.VertexDistance(baseMesh, mappedBack);
            Assert.True(maxErr < 1e-5, $"{simName}: mapped-back distance {maxErr}");

            // Exact power-of-two scale (without rotation or translation) gives bit-identical result vs Identity round-trip
            if (s.IsExact)
            {
                DMesh3 rtIdentity = UnityMeshData.FromDMesh3(baseMesh).ToDMesh3();
                Assert.Equal("", Invariance.Difference(rtIdentity, mappedBack));
            }
        }

        [Fact]
        public void Empty_Isolated_And_DegenerateCollinear_Inputs_BehaveCleanly()
        {
            // Empty DMesh3 & DPolyMesh
            var empty = new DMesh3();
            UnityMeshData emptyData = UnityMeshData.FromDMesh3(empty);
            Assert.Equal(0, emptyData.VertexCount);
            Assert.Equal(0, emptyData.TriangleCount);
            Assert.Equal(0, emptyData.SubMeshCount);
            Assert.Equal(UnityIndexFormat.UInt16, emptyData.IndexFormat);
            DMesh3 emptyRt = emptyData.ToDMesh3();
            Assert.Equal(0, emptyRt.VertexCount);
            Assert.Equal(0, emptyRt.TriangleCount);

            var emptyPoly = new DPolyMesh();
            UnityMeshData emptyPolyData = UnityMeshData.FromDPolyMesh(emptyPoly);
            Assert.Equal(0, emptyPolyData.VertexCount);
            Assert.Equal(0, emptyPolyData.TriangleCount);

            // Isolated vertices (0 triangles)
            var isolated = new DMesh3(bWantNormals: false);
            isolated.AppendVertex(new Vector3d(1, 2, 3));
            isolated.AppendVertex(new Vector3d(4, 5, 6));
            UnityMeshData isolatedData = UnityMeshData.FromDMesh3(isolated);
            Assert.Equal(2, isolatedData.VertexCount);
            Assert.Equal(0, isolatedData.TriangleCount);
            Assert.Equal(0, isolatedData.SubMeshCount);
            Assert.NotNull(isolatedData.Normals);
            Assert.Equal(Vector3f.Zero, isolatedData.Normals![0]);

            // Collinear zero-area triangle -> no NaN normals
            var collinear = new DMesh3(bWantNormals: false);
            int v0 = collinear.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = collinear.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = collinear.AppendVertex(new Vector3d(2, 0, 0));
            collinear.AppendTriangle(v0, v1, v2);
            UnityMeshData colData = UnityMeshData.FromDMesh3(collinear);
            for (int i = 0; i < colData.VertexCount; ++i)
                Assert.True(colData.Normals![i].IsFinite);
        }

        [Fact]
        public void Rejects_NonFinite_FloatOverflow_NonManifold_And_DegenerateIndices()
        {
            // NaN vertex in DMesh3
            var nanMesh = new DMesh3(bWantNormals: false);
            nanMesh.AppendVertex(new Vector3d(double.NaN, 0, 0));
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDMesh3(nanMesh));

            // Float overflow: finite in double (1e40), +Infinity in float
            var hugeMesh = new DMesh3(bWantNormals: false);
            hugeMesh.AppendVertex(new Vector3d(1e40, 0, 0));
            Assert.Throws<OverflowException>(() => UnityMeshData.FromDMesh3(hugeMesh));

            // OriginOffset subtraction overflow in double
            var extremeMesh = new DMesh3(bWantNormals: false);
            extremeMesh.AppendVertex(new Vector3d(1e308, 0, 0));
            Assert.Throws<OverflowException>(() => UnityMeshData.FromDMesh3(
                extremeMesh, new UnityMeshExportOptions { OriginOffset = new Vector3d(-1e308, 0, 0) }));

            // Non-finite normal in DMesh3
            var nanNormal = new DMesh3(bWantNormals: true);
            nanNormal.AppendVertex(new NewVertexInfo(Vector3d.Zero, new Vector3f(float.PositiveInfinity, 0, 0)));
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDMesh3(nanNormal));

            // Non-finite UV in DMesh3
            var nanUv = new DMesh3(bWantNormals: false, bWantColors: false, bWantUVs: true, bWantTriGroups: false);
            nanUv.AppendVertex(new NewVertexInfo { v = Vector3d.Zero, bHaveUV = true, uv = new Vector2f(float.NaN, 0) });
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDMesh3(nanUv));

            // Non-finite color in DMesh3
            var nanColor = new DMesh3(bWantNormals: false, bWantColors: true, bWantUVs: false, bWantTriGroups: false);
            nanColor.AppendVertex(new NewVertexInfo { v = Vector3d.Zero, bHaveC = true, c = new Vector3f(1, float.NegativeInfinity, 0) });
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDMesh3(nanColor));

            // Non-finite DPolyMesh & faces without vertices & non-manifold DPolyMesh
            var nanPoly = new DPolyMesh();
            nanPoly.AppendVertex(0, double.NaN, 0);
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDPolyMesh(nanPoly));

            var noVertsPoly = new DPolyMesh();
            noVertsPoly.AppendTriangle(0, 1, 2);
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDPolyMesh(noVertsPoly));

            var badPoly = new DPolyMesh();
            badPoly.AppendVertex(0, 0, 0);
            badPoly.AppendVertex(1, 0, 0);
            badPoly.AppendFace(new[] { 0, 1 });
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDPolyMesh(badPoly));

            var nonManifoldPoly = new DPolyMesh();
            nonManifoldPoly.AppendVertex(0, 0, 0);
            nonManifoldPoly.AppendVertex(1, 0, 0);
            nonManifoldPoly.AppendVertex(0, 1, 0);
            nonManifoldPoly.AppendVertex(0, -1, 0);
            nonManifoldPoly.AppendVertex(0, 0, 1);
            nonManifoldPoly.AppendTriangle(0, 1, 2);
            nonManifoldPoly.AppendTriangle(0, 1, 3);
            nonManifoldPoly.AppendTriangle(0, 1, 4);
            Assert.Throws<InvalidOperationException>(() => UnityMeshData.FromDPolyMesh(nonManifoldPoly));

            // Non-manifold edge in UnityMeshData -> ToDMesh3 MUST throw (AppendTriangle < 0 check)
            var nonManifoldVerts = new[]
            {
                new Vector3f(0, 0, 0),
                new Vector3f(1, 0, 0),
                new Vector3f(0, 1, 0),
                new Vector3f(0, -1, 0),
                new Vector3f(0, 0, 1)
            };
            var nonManifoldIndices = new[]
            {
                0, 1, 2,
                0, 1, 3,
                0, 1, 4 // 3rd triangle on edge (0, 1) -> NonManifoldID (-2)
            };
            var nonManifoldData = new UnityMeshData(nonManifoldVerts, nonManifoldIndices);
            Assert.Throws<InvalidOperationException>(() => nonManifoldData.ToDMesh3());

            // Repeated-vertex degenerate triangle -> ToDMesh3 MUST throw (AppendTriangle == InvalidID)
            var degenData = new UnityMeshData(
                new[] { Vector3f.Zero, Vector3f.AxisX, Vector3f.AxisY },
                new[] { 0, 0, 1 });
            Assert.Throws<InvalidOperationException>(() => degenData.ToDMesh3());
        }

        [Fact]
        public void ExportAndImport_AreBitIdentical_AcrossRepeatedRuns()
        {
            DMesh3 box = CreateProceduralBox(2.0, withAttributes: true);

            UnityMeshData a = UnityMeshData.FromDMesh3(box);
            UnityMeshData b = UnityMeshData.FromDMesh3(box);

            Assert.Equal(a.Vertices, b.Vertices);
            Assert.Equal(a.Normals, b.Normals);
            Assert.Equal(a.UVs, b.UVs);
            Assert.Equal(a.Colors, b.Colors);
            Assert.Equal(a.Indices, b.Indices);
            Assert.Equal(a.SubMeshes, b.SubMeshes);

            DMesh3 d1 = a.ToDMesh3();
            DMesh3 d2 = b.ToDMesh3();
            Assert.Equal("", Invariance.Difference(d1, d2));
        }
    }
}
