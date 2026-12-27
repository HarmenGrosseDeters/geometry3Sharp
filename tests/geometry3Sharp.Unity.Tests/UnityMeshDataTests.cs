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

            // When FlipHandedness == true, flipped winding + reflected normals must point outward in LH space
            // (in LH space, Unity front-face clockwise triangle (a, c, b) has (c - a) x (b - a) == M * n_RH)
            if (flipHandedness)
            {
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
        }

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
        public void SplitSubMeshesFalse_And_PreserveFaceGroupsFalse_AreRespected()
        {
            DMesh3 box = CreateProceduralBox(2.0, withAttributes: true);
            UnityMeshData singleSubMesh = UnityMeshData.FromDMesh3(box, new UnityMeshExportOptions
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
        public void Constructor_Rejects_UInt16_Above_65535_Vertices()
        {
            var verts = new Vector3f[65536];
            var indices = new[] { 0, 1, 2 };
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                new UnityMeshData(verts, indices, indexFormat: UnityIndexFormat.UInt16));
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
            // Empty mesh
            var empty = new DMesh3();
            UnityMeshData emptyData = UnityMeshData.FromDMesh3(empty);
            Assert.Equal(0, emptyData.VertexCount);
            Assert.Equal(0, emptyData.TriangleCount);
            Assert.Equal(0, emptyData.SubMeshCount);
            Assert.Equal(UnityIndexFormat.UInt16, emptyData.IndexFormat);
            DMesh3 emptyRt = emptyData.ToDMesh3();
            Assert.Equal(0, emptyRt.VertexCount);
            Assert.Equal(0, emptyRt.TriangleCount);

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

            // Non-finite DPolyMesh
            var nanPoly = new DPolyMesh();
            nanPoly.AppendVertex(0, double.NaN, 0);
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDPolyMesh(nanPoly));

            // Invalid DPolyMesh face
            var badPoly = new DPolyMesh();
            badPoly.AppendVertex(0, 0, 0);
            badPoly.AppendVertex(1, 0, 0);
            badPoly.AppendFace(new[] { 0, 1 });
            Assert.Throws<ArgumentException>(() => UnityMeshData.FromDPolyMesh(badPoly));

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

            // Constructor validation checks
            Assert.Throws<ArgumentException>(() => new UnityMeshData(new[] { Vector3f.Zero }, new[] { 0, 0 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => new UnityMeshData(new[] { Vector3f.Zero }, new[] { 0, 0, 1 }));
            Assert.Throws<ArgumentException>(() => new UnityMeshData(new[] { Vector3f.Zero }, new[] { 0, 0, 0 }, normals: Array.Empty<Vector3f>()));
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
