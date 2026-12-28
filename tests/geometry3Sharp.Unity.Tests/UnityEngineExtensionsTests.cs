#nullable enable
using System;
using System.Collections.Generic;
using System.IO;
using System.Text.RegularExpressions;
using g3;
using UnityEngine;
using UnityEngine.Rendering;
using Xunit;

namespace geometry3Sharp.Unity.Tests
{
    public class UnityEngineExtensionsTests
    {
        private static DMesh3 CreateProceduralBoxWithAttributes()
        {
            DMesh3 box = new GridBox3Generator
            {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.5, 2.0)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();

            MeshNormals.QuickCompute(box);
            box.EnableVertexUVs(Vector2f.Zero);
            box.EnableVertexColors(Vector3f.One);
            box.EnableTriangleGroups(0);

            foreach (int vid in box.VertexIndices())
            {
                Vector3d p = box.GetVertex(vid);
                box.SetVertexUV(vid, new Vector2f((float)(p.x * 0.25 + 0.5), (float)(p.y * 0.2 + 0.5)));
                box.SetVertexColor(vid, new Vector3f(
                    (float)(0.5 + 0.2 * p.x),
                    (float)(0.5 + 0.15 * p.y),
                    (float)(0.5 + 0.1 * p.z)));
            }

            int[] groups = { 10, -1, 3, 0 };
            int idx = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, groups[idx++ % groups.Length]);

            return box;
        }

        [Theory]
        [InlineData(true, UnityHandednessFlipAxis.NegateZ)]
        [InlineData(true, UnityHandednessFlipAxis.NegateX)]
        [InlineData(false, UnityHandednessFlipAxis.NegateZ)]
        public void Mesh_RoundTrip_PreservesHandedness_Winding_Normals_UVs_Colors_And_SubMeshes(
            bool flipHandedness,
            UnityHandednessFlipAxis flipAxis)
        {
            DMesh3 original = CreateProceduralBoxWithAttributes();
            Vector2d origVA = MeshMeasurements.VolumeArea(original, original.TriangleIndices(), original.GetVertex);

            var exportOpts = new UnityMeshExportOptions
            {
                FlipHandedness = flipHandedness,
                FlipAxis = flipAxis,
                FlipV = true
            };
            Mesh unityMesh = original.ToUnityMesh(exportOpts, "ProceduralBox");

            Assert.Equal("ProceduralBox", unityMesh.name);
            Assert.Equal(IndexFormat.UInt16, unityMesh.indexFormat);
            Assert.Equal(original.VertexCount, unityMesh.vertexCount);
            Assert.Equal(4, unityMesh.subMeshCount);
            Assert.Equal(original.VertexCount, unityMesh.normals.Length);
            Assert.Equal(original.VertexCount, unityMesh.uv.Length);
            Assert.Equal(original.VertexCount, unityMesh.colors.Length);

            // Verify reflected/original outward winding directly on the UnityEngine.Mesh buffers.
            Vector3[] verts = unityMesh.vertices;
            Vector3[] norms = unityMesh.normals;
            for (int s = 0; s < unityMesh.subMeshCount; ++s)
            {
                Assert.Equal(MeshTopology.Triangles, unityMesh.GetTopology(s));
                int[] tris = unityMesh.GetTriangles(s);
                for (int k = 0; k < tris.Length; k += 3)
                {
                    Vector3 e1 = verts[tris[k + 1]] - verts[tris[k]];
                    Vector3 e2 = verts[tris[k + 2]] - verts[tris[k]];
                    Vector3 cross = new Vector3(
                        e1.y * e2.z - e1.z * e2.y,
                        e1.z * e2.x - e1.x * e2.z,
                        e1.x * e2.y - e1.y * e2.x);
                    Vector3 n0 = norms[tris[k]];
                    float dot = cross.x * n0.x + cross.y * n0.y + cross.z * n0.z;
                    Assert.True(dot > 0f, $"Expected outward normal agreement on submesh {s}, tri {k / 3}, dot={dot}");
                }
            }

            // Bounds must enclose every exported vertex.
            for (int i = 0; i < verts.Length; ++i)
            {
                Assert.True(verts[i].x >= unityMesh.bounds.min.x - 1e-6f && verts[i].x <= unityMesh.bounds.max.x + 1e-6f);
                Assert.True(verts[i].y >= unityMesh.bounds.min.y - 1e-6f && verts[i].y <= unityMesh.bounds.max.y + 1e-6f);
                Assert.True(verts[i].z >= unityMesh.bounds.min.z - 1e-6f && verts[i].z <= unityMesh.bounds.max.z + 1e-6f);
            }

            var importOpts = new UnityMeshImportOptions
            {
                FlipHandedness = flipHandedness,
                FlipAxis = flipAxis,
                FlipV = true
            };
            DMesh3 roundTrip = unityMesh.ToDMesh3(importOpts);
            Assert.True(roundTrip.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(roundTrip.IsClosed());
            Assert.True(roundTrip.HasVertexNormals);
            Assert.True(roundTrip.HasVertexUVs);
            Assert.True(roundTrip.HasVertexColors);
            Assert.True(roundTrip.HasTriangleGroups);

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

            // Unity Mesh submeshes are indexed sequentially 0..subMeshCount-1.
            var seenGroups = new HashSet<int>();
            foreach (int tid in roundTrip.TriangleIndices())
                seenGroups.Add(roundTrip.GetTriangleGroup(tid));
            Assert.Equal(new HashSet<int> { 0, 1, 2, 3 }, seenGroups);
        }

        [Fact]
        public void DPolyMesh_ToUnityMesh_And_Back_PreservesVolumeAndClosedness()
        {
            var poly = new DPolyMesh();
            poly.AppendVertex(0, 0, 0);
            poly.AppendVertex(1, 0, 0);
            poly.AppendVertex(1, 1, 0);
            poly.AppendVertex(0, 1, 0);
            poly.AppendVertex(0, 0, 1);
            poly.AppendVertex(1, 0, 1);
            poly.AppendVertex(1, 1, 1);
            poly.AppendVertex(0, 1, 1);
            poly.AppendQuad(0, 3, 2, 1, group: 0);
            poly.AppendQuad(4, 5, 6, 7, group: 1);
            poly.AppendQuad(0, 1, 5, 4, group: 0);
            poly.AppendQuad(2, 3, 7, 6, group: 1);
            poly.AppendQuad(0, 4, 7, 3, group: 0);
            poly.AppendQuad(1, 2, 6, 5, group: 1);

            Mesh unityMesh = poly.ToUnityMesh(name: "PolyCube");
            Assert.Equal("PolyCube", unityMesh.name);
            Assert.Equal(8, unityMesh.vertexCount);
            Assert.Equal(2, unityMesh.subMeshCount);

            DMesh3 rt = unityMesh.ToDMesh3();
            Assert.True(rt.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(rt.IsClosed());
            Vector2d va = MeshMeasurements.VolumeArea(rt, rt.TriangleIndices(), rt.GetVertex);
            Assert.True(Math.Abs(va.x - 1.0) < 1e-6);
            Assert.True(Math.Abs(va.y - 6.0) < 1e-6);
        }

        [Fact]
        public void Mesh_And_WritableMeshData_RoundTrip_AllAttributesIncludingTangents_And_Subsets()
        {
            var verts = new[]
            {
                new Vector3f(0f, 0f, 0f),
                new Vector3f(1f, 0f, 0f),
                new Vector3f(0f, 1f, 0f),
                new Vector3f(1f, 1f, 0f)
            };
            var norms = new[]
            {
                Vector3f.AxisZ, Vector3f.AxisZ, Vector3f.AxisZ, Vector3f.AxisZ
            };
            var tangs = new[]
            {
                new Vector4f(1f, 0f, 0f, -1f),
                new Vector4f(1f, 0f, 0f, 1f),
                new Vector4f(0f, 1f, 0f, -1f),
                new Vector4f(0f, 1f, 0f, 1f)
            };
            var uvs = new[]
            {
                new Vector2f(0f, 0f),
                new Vector2f(1f, 0f),
                new Vector2f(0f, 1f),
                new Vector2f(1f, 1f)
            };
            var colors = new[]
            {
                new Colorf(1f, 0f, 0f, 0.25f),
                new Colorf(0f, 1f, 0f, 0.5f),
                new Colorf(0f, 0f, 1f, 0.75f),
                new Colorf(1f, 1f, 1f, 1f)
            };
            var indices = new[] { 0, 1, 2, 1, 3, 2 };
            var subs = new[] { new UnitySubMeshData(0, 3, 0), new UnitySubMeshData(3, 3, 1) };

            var fullData = new UnityMeshData(verts, indices, norms, tangs, uvs, colors, subs);

            // Path 1: Mesh.ApplyTo / ToUnityMeshData
            Mesh directMesh = fullData.ToUnityMesh("Direct");
            UnityMeshData fromDirect = directMesh.ToUnityMeshData();
            Assert.Equal(fullData.Vertices, fromDirect.Vertices);
            Assert.Equal(fullData.Normals, fromDirect.Normals);
            Assert.Equal(fullData.Tangents, fromDirect.Tangents);
            Assert.Equal(fullData.UVs, fromDirect.UVs);
            Assert.Equal(fullData.Colors, fromDirect.Colors);
            Assert.Equal(fullData.Indices, fromDirect.Indices);
            Assert.Equal(fullData.SubMeshes, fromDirect.SubMeshes);
            Assert.Equal(0, directMesh.GetSubMesh(0).indexStart);
            Assert.Equal(3, directMesh.GetSubMesh(1).indexStart);

            // Path 2: Writable Mesh.MeshData buffer
            Mesh.MeshDataArray mda = Mesh.AllocateWritableMeshData(1);
            fullData.ApplyTo(mda[0]);
            var viaMeshData = new Mesh();
            Mesh.ApplyAndDisposeWritableMeshData(mda, viaMeshData);
            UnityMeshData fromMeshData = viaMeshData.ToUnityMeshData();
            Assert.Equal(fullData.Vertices, fromMeshData.Vertices);
            Assert.Equal(fullData.Normals, fromMeshData.Normals);
            Assert.Equal(fullData.Tangents, fromMeshData.Tangents);
            Assert.Equal(fullData.UVs, fromMeshData.UVs);
            Assert.Equal(fullData.Colors, fromMeshData.Colors);
            Assert.Equal(fullData.Indices, fromMeshData.Indices);
            Assert.Equal(fullData.SubMeshes, fromMeshData.SubMeshes);

            // Subset attributes (positions + UVs only) verify stride/layout computation.
            var subsetData = new UnityMeshData(verts, indices, uvs: uvs);
            Mesh.MeshDataArray mdaSub = Mesh.AllocateWritableMeshData(1);
            subsetData.ApplyTo(mdaSub[0]);
            var subMesh = new Mesh();
            Mesh.ApplyAndDisposeWritableMeshData(mdaSub, subMesh);
            UnityMeshData fromSub = subMesh.ToUnityMeshData();
            Assert.Equal(verts, fromSub.Vertices);
            Assert.Null(fromSub.Normals);
            Assert.Null(fromSub.Tangents);
            Assert.Null(fromSub.Colors);
            Assert.Equal(uvs, fromSub.UVs);
        }

        [Fact]
        public void LargeMesh_Over_65535_Vertices_Uses_UInt32_On_Both_Mesh_And_MeshData()
        {
            // Boundary check at exactly 65,535 vertices (max index 65,534) -> UInt16.
            const int max16 = 65535;
            var verts16 = new Vector3f[max16];
            for (int i = 0; i < max16; ++i)
                verts16[i] = new Vector3f(i, 0f, 0f);
            var data16 = new UnityMeshData(verts16, new[] { max16 - 3, max16 - 2, max16 - 1 });
            Mesh mesh16 = data16.ToUnityMesh();
            Assert.Equal(IndexFormat.UInt16, mesh16.indexFormat);
            Assert.Equal(new[] { max16 - 3, max16 - 2, max16 - 1 }, mesh16.GetTriangles(0));

            // > 65,535 vertices with triangles referencing indices >= 65,535 -> UInt32.
            const int n = 66000;
            var g3Mesh = new DMesh3(bWantNormals: false);
            for (int i = 0; i < n; ++i)
                g3Mesh.AppendVertex(new Vector3d(i & 255, i >> 8, (i % 7) * 0.25));
            g3Mesh.AppendTriangle(0, 1, 2);
            g3Mesh.AppendTriangle(65534, 65535, 65536);
            g3Mesh.AppendTriangle(65536, 65998, 65999);

            UnityMeshData exported = UnityMeshData.FromDMesh3(g3Mesh, new UnityMeshExportOptions { IncludeNormals = false });
            Assert.Equal(UnityIndexFormat.UInt32, exported.IndexFormat);

            // Direct Mesh path.
            Mesh mesh32 = exported.ToUnityMesh("Large32");
            Assert.Equal(IndexFormat.UInt32, mesh32.indexFormat);
            Assert.Equal(n, mesh32.vertexCount);
            UnityMeshData rt32 = mesh32.ToUnityMeshData();
            Assert.Equal(UnityIndexFormat.UInt32, rt32.IndexFormat);
            Assert.Equal(exported.Indices, rt32.Indices);
            Assert.Equal(exported.Vertices[65999], rt32.Vertices[65999]);

            // Writable Mesh.MeshData path.
            Mesh.MeshDataArray mda = Mesh.AllocateWritableMeshData(1);
            exported.ApplyTo(mda[0]);
            var meshData32 = new Mesh();
            Mesh.ApplyAndDisposeWritableMeshData(mda, meshData32);
            Assert.Equal(IndexFormat.UInt32, meshData32.indexFormat);
            UnityMeshData rtMeshData32 = meshData32.ToUnityMeshData();
            Assert.Equal(UnityIndexFormat.UInt32, rtMeshData32.IndexFormat);
            Assert.Equal(exported.Indices, rtMeshData32.Indices);
            Assert.Equal(exported.Vertices[65536], rtMeshData32.Vertices[65536]);
        }

        [Theory]
        [InlineData(UnityHandednessFlipAxis.NegateZ)]
        [InlineData(UnityHandednessFlipAxis.NegateX)]
        public void ValueTypeConversions_And_HandednessHelpers_RoundTrip(UnityHandednessFlipAxis axis)
        {
            var v2 = new Vector2f(1.25f, -2.5f);
            Assert.Equal(v2, v2.ToUnity().ToG3());

            var v3 = new Vector3f(1.25f, -2.5f, 3.75f);
            Assert.Equal(v3, v3.ToUnity().ToG3());
            Assert.Equal(v3, v3.ToUnityPosition(axis).ToG3Position(axis));

            var v4 = new Vector4f(1f, -2f, 3f, -4f);
            Assert.Equal(v4, v4.ToUnity().ToG3());

            var q = new Quaternionf(new Vector3f(1f, 2f, -3f).Normalized, 42.5f);
            Assert.Equal(q, q.ToUnity().ToG3());
            Assert.Equal(q, q.ToUnityQuaternion(axis).ToG3Quaternion(axis));

            var c = new Colorf(0.1f, 0.2f, 0.3f, 0.4f);
            Assert.Equal(c, c.ToUnity().ToG3());

            // UTM OriginOffset double <-> Unity float position helpers.
            var offset = new Vector3d(100000000.0, 200000000.0, 50000000.0);
            var worldPos = offset + new Vector3d(1.25, -2.5, 3.75);
            Assert.Equal(worldPos, worldPos.ToUnityPosition(offset, axis).ToG3Position(offset, axis));

            // Bounds round-trip, empty box, and invalid bounds guards.
            var box = new AxisAlignedBox3f(-1f, -2f, -3f, 4f, 5f, 6f);
            Assert.Equal(box, box.ToUnity().ToG3());
            Assert.Equal(box, box.ToUnityBounds(axis).ToG3Bounds(axis));
            Assert.Equal(default(Bounds), AxisAlignedBox3f.Empty.ToUnity());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox3f(float.NaN, 0f, 0f, 1f, 1f, 1f).ToUnity());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox3f(1f, float.NaN, 0f, 0f, 1f, 1f).ToUnity());
            Assert.Throws<ArgumentException>(() => new AxisAlignedBox3f(float.MinValue, 0f, 0f, float.MaxValue, 0f, 0f).ToUnity());

            // Ray round-trip.
            var ray = new Ray3f(new Vector3f(1f, 2f, 3f), new Vector3f(1f, -2f, 3f).Normalized);
            Ray3f rayRt = ray.ToUnity().ToG3();
            Assert.True(ray.Origin.Distance(rayRt.Origin) < 1e-6f);
            Assert.True(ray.Direction.Distance(rayRt.Direction) < 1e-6f);
            Ray3f rayHandedRt = ray.ToUnityRay(axis).ToG3Ray(axis);
            Assert.True(ray.Origin.Distance(rayHandedRt.Origin) < 1e-6f);
            Assert.True(ray.Direction.Distance(rayHandedRt.Direction) < 1e-6f);
        }

        [Fact]
        public void ErrorPaths_And_EmptyOrReplacedMeshes_BehaveCleanly()
        {
            var emptyData = new UnityMeshData(Array.Empty<Vector3f>(), Array.Empty<int>());
            var mesh = CreateProceduralBoxWithAttributes().ToUnityMesh(name: "Initial");
            mesh.indexFormat = IndexFormat.UInt32;
            Assert.True(mesh.vertexCount > 0);
            Assert.True(mesh.subMeshCount > 0);

            emptyData.ApplyTo(mesh);
            Assert.Equal(0, mesh.vertexCount);
            Assert.Equal(0, mesh.subMeshCount);
            Assert.Equal(IndexFormat.UInt16, mesh.indexFormat);

            // Stub rejects index 65535 (0xFFFF) when IndexFormat is UInt16.
            var strictMesh = new Mesh { indexFormat = IndexFormat.UInt16, vertices = new Vector3[65535], subMeshCount = 1 };
            Assert.Throws<InvalidOperationException>(() => strictMesh.SetTriangles(new[] { 0, 1, 65535 }, 0, 3, 0));

            Mesh.MeshDataArray mda = Mesh.AllocateWritableMeshData(1);
            emptyData.ApplyTo(mda[0]);
            var emptyViaMd = new Mesh();
            Mesh.ApplyAndDisposeWritableMeshData(mda, emptyViaMd);
            Assert.Equal(0, emptyViaMd.vertexCount);
            Assert.Equal(0, emptyViaMd.subMeshCount);

            // Null checks.
            UnityMeshData? nullData = null;
            Mesh? nullMesh = null;
            Assert.Throws<ArgumentNullException>(() => nullData!.ApplyTo(mesh));
            Assert.Throws<ArgumentNullException>(() => emptyData.ApplyTo(nullMesh!));
            Assert.Throws<ArgumentNullException>(() => nullData!.ToUnityMesh());
            Assert.Throws<ArgumentNullException>(() => nullMesh!.ToUnityMeshData());
            Assert.Throws<ArgumentNullException>(() => nullMesh!.ToDMesh3());

            // Non-triangle submesh topology is rejected.
            var lineMesh = new Mesh();
            lineMesh.vertices = new[] { new Vector3(0f, 0f, 0f), new Vector3(1f, 0f, 0f) };
            lineMesh.subMeshCount = 1;
            lineMesh.SetIndices(new[] { 0, 1 }, MeshTopology.Lines, 0);
            Assert.Throws<NotSupportedException>(() => lineMesh.ToUnityMeshData());
        }

        private static string FindRepoRoot()
        {
            var dir = new DirectoryInfo(AppContext.BaseDirectory);
            while (dir != null)
            {
                string probe = Path.Combine(dir.FullName, "addons", "geometry3Sharp.Unity", "package.json");
                if (File.Exists(probe))
                    return dir.FullName;
                dir = dir.Parent;
            }
            throw new DirectoryNotFoundException("Could not locate repository root containing addons/geometry3Sharp.Unity/package.json.");
        }

        private static bool IsBuildOutputDir(string dirName)
            => string.Equals(dirName, "bin", StringComparison.OrdinalIgnoreCase)
            || string.Equals(dirName, "obj", StringComparison.OrdinalIgnoreCase)
            || dirName.StartsWith(".", StringComparison.Ordinal);

        [Fact]
        public void UpmPackage_Metadata_And_MetaFiles_AreComplete_Valid_And_Unique()
        {
            string root = FindRepoRoot();
            string pkgDir = Path.Combine(root, "addons", "geometry3Sharp.Unity");
            string forbidden = "gradient" + "space";

            // package.json must use neutral name, repository directory, and omit forbidden token.
            string packageJson = File.ReadAllText(Path.Combine(pkgDir, "package.json"));
            Assert.Contains("\"name\": \"com.geometry3sharp.robust.unity\"", packageJson);
            Assert.Contains("\"unity\": \"2021.3\"", packageJson);
            Assert.Contains("\"license\": \"BSL-1.0\"", packageJson);
            Assert.Contains("\"directory\": \"addons/geometry3Sharp.Unity\"", packageJson);
            Assert.DoesNotContain(forbidden, packageJson, StringComparison.OrdinalIgnoreCase);
            Assert.True(File.Exists(Path.Combine(pkgDir, "LICENSE.md")), "Missing LICENSE.md in UPM package directory.");

            // No file in the Unity add-on or its tests may mention the old company/package identifier.
            foreach (string sub in new[]
            {
                Path.Combine("addons", "geometry3Sharp.Unity"),
                Path.Combine("tests", "geometry3Sharp.Unity.Tests"),
                Path.Combine("tests", "UnityPackageSmokeTest")
            })
            {
                VerifyNoForbiddenToken(Path.Combine(root, sub), forbidden);
            }

            var guids = new HashSet<string>(StringComparer.Ordinal);
            var guidRegex = new Regex(@"^guid:\s*([0-9a-f]{32})\s*$", RegexOptions.Multiline);
            int checkedAssets = 0;

            void CheckDirectory(string dir)
            {
                foreach (string subDir in Directory.GetDirectories(dir))
                {
                    string name = Path.GetFileName(subDir);
                    if (IsBuildOutputDir(name))
                        continue;

                    string dirMeta = subDir + ".meta";
                    Assert.True(File.Exists(dirMeta), $"Missing folder .meta file: {dirMeta}");
                    ValidateMeta(dirMeta, "folderAsset: yes", guidRegex, guids);
                    checkedAssets++;
                    CheckDirectory(subDir);
                }

                foreach (string file in Directory.GetFiles(dir))
                {
                    string name = Path.GetFileName(file);
                    if (name.StartsWith(".", StringComparison.Ordinal))
                        continue;

                    if (name.EndsWith(".meta", StringComparison.Ordinal))
                    {
                        string target = file.Substring(0, file.Length - ".meta".Length);
                        Assert.True(File.Exists(target) || Directory.Exists(target), $"Orphaned .meta file: {file}");
                        continue;
                    }

                    string metaPath = file + ".meta";
                    Assert.True(File.Exists(metaPath), $"Missing .meta file for UPM asset: {file}");

                    string expectedSection;
                    if (name.EndsWith(".cs", StringComparison.OrdinalIgnoreCase))
                        expectedSection = "MonoImporter:";
                    else if (name.EndsWith(".asmdef", StringComparison.OrdinalIgnoreCase))
                        expectedSection = "AssemblyDefinitionImporter:";
                    else if (name.EndsWith(".json", StringComparison.OrdinalIgnoreCase) || name.EndsWith(".md", StringComparison.OrdinalIgnoreCase))
                        expectedSection = "TextScriptImporter:";
                    else
                        expectedSection = "DefaultImporter:";

                    ValidateMeta(metaPath, expectedSection, guidRegex, guids);
                    checkedAssets++;
                }
            }

            CheckDirectory(pkgDir);
            Assert.True(checkedAssets >= 8, $"Expected at least 8 UPM assets with .meta files, found {checkedAssets}.");
        }

        private static void ValidateMeta(string metaPath, string expectedToken, Regex guidRegex, HashSet<string> guids)
        {
            string text = File.ReadAllText(metaPath);
            Assert.Contains("fileFormatVersion: 2", text);
            Assert.Contains(expectedToken, text);
            Match m = guidRegex.Match(text);
            Assert.True(m.Success, $"Invalid or missing 32-lowercase-hex guid in {metaPath}");
            string guid = m.Groups[1].Value;
            Assert.True(guids.Add(guid), $"Duplicate Unity GUID {guid} in {metaPath}");
        }

        private static void VerifyNoForbiddenToken(string dir, string forbidden)
        {
            foreach (string subDir in Directory.GetDirectories(dir))
            {
                if (IsBuildOutputDir(Path.GetFileName(subDir)))
                    continue;
                VerifyNoForbiddenToken(subDir, forbidden);
            }
            foreach (string file in Directory.GetFiles(dir))
            {
                string name = Path.GetFileName(file);
                if (name.StartsWith(".", StringComparison.Ordinal))
                    continue;
                string text = File.ReadAllText(file);
                Assert.DoesNotContain(forbidden, text, StringComparison.OrdinalIgnoreCase);
            }
        }
    }
}
