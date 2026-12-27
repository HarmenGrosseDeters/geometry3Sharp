#nullable enable

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using g3;
using g3.SharpGLTF;
using SharpGLTF.Schema2;
using Xunit;

namespace geometry3Sharp.SharpGLTF.Tests
{
    public class GltfSceneBridgeTests
    {
        // Valid 1x1 RGBA8 PNG (red pixel)
        private static readonly byte[] RedPng1x1 =
        {
            0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A,
            0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
            0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
            0x08, 0x06, 0x00, 0x00, 0x00, 0x1F, 0x15, 0xC4,
            0x89, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x44, 0x41,
            0x54, 0x78, 0x9C, 0x63, 0xF8, 0xCF, 0xC0, 0xF0,
            0x1F, 0x00, 0x05, 0x00, 0x01, 0xFF, 0x89, 0x99,
            0x3D, 0x1D, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45,
            0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82
        };

        // Valid 1x1 RGBA8 PNG (neutral tangent-space normal pixel)
        private static readonly byte[] NormalPng1x1 =
        {
            0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A,
            0x00, 0x00, 0x00, 0x0D, 0x49, 0x48, 0x44, 0x52,
            0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
            0x08, 0x06, 0x00, 0x00, 0x00, 0x1F, 0x15, 0xC4,
            0x89, 0x00, 0x00, 0x00, 0x0D, 0x49, 0x44, 0x41,
            0x54, 0x78, 0x9C, 0x63, 0x68, 0x68, 0xF8, 0xFF,
            0x1F, 0x00, 0x06, 0x82, 0x02, 0xFF, 0xB3, 0xBE,
            0x51, 0x33, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45,
            0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82
        };

        private static DMesh3 MakeUnitBoxWithAttributes(bool assignTwoGroups = false)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            box.EnableVertexNormals(Vector3f.AxisY);
            box.EnableVertexUVs(Vector2f.Zero);
            box.EnableVertexColors(Vector3f.One);
            foreach (int vid in box.VertexIndices())
            {
                Vector3d p = box.GetVertex(vid);
                box.SetVertexNormal(vid, (Vector3f)p.Normalized);
                box.SetVertexUV(vid, new Vector2f((float)(0.5 * (p.x + 1.0)), (float)(0.5 * (p.y + 1.0))));
                box.SetVertexColor(vid, new Vector3f(0.25f, 0.5f, 0.75f));
            }
            if (assignTwoGroups)
            {
                box.EnableTriangleGroups(0);
                int idx = 0;
                foreach (int tid in box.TriangleIndices())
                    box.SetTriangleGroup(tid, idx++ < box.TriangleCount / 2 ? 0 : 1);
            }
            return box;
        }

        private static double MaxWorldVertexDistance(GltfSceneNode expected, Vector3d expOffset, GltfSceneNode actual, Vector3d actOffset)
        {
            Assert.Equal(expected.Mesh.VertexCount, actual.Mesh.VertexCount);
            double maxDist = 0.0;
            int[] ev = expected.Mesh.VertexIndices().ToArray();
            int[] av = actual.Mesh.VertexIndices().ToArray();
            for (int i = 0; i < ev.Length; ++i)
            {
                Vector3d we = expected.Transform.FromFrameP(expected.Mesh.GetVertex(ev[i])) + expOffset;
                Vector3d wa = actual.Transform.FromFrameP(actual.Mesh.GetVertex(av[i])) + actOffset;
                maxDist = Math.Max(maxDist, we.Distance(wa));
            }
            return maxDist;
        }

        [Fact]
        public void MultiNode_Hierarchy_AndStreamRemainsOpen()
        {
            // Build a single-node GLB with a valid box mesh, then attach it to a true parent -> child hierarchy
            GltfMeshScene seed = new GltfMeshScene(new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes()) });
            ModelRoot seedModel = GltfSceneBridge.ExportToModelRoot(seed);
            ArraySegment<byte> seedGlb = seedModel.WriteGLB();
            ModelRoot hierarchy = ModelRoot.ParseGLB(seedGlb);
            Mesh boxMesh = hierarchy.LogicalMeshes[0];
            Scene rootScene = hierarchy.DefaultScene!;
            Node origNode = rootScene.VisualChildren.First();
            origNode.Name = "parent";
            origNode.Mesh = null;
            origNode.LocalTransform = new global::SharpGLTF.Transforms.AffineTransform(
                Vector3.One,
                Quaternion.CreateFromAxisAngle(Vector3.UnitY, (float)(Math.PI * 0.5)),
                new Vector3(10.0f, 0.0f, 0.0f));
            Node child = origNode.CreateNode("child");
            child.LocalTransform = new global::SharpGLTF.Transforms.AffineTransform(
                Vector3.One,
                Quaternion.Identity,
                new Vector3(0.0f, 2.0f, 5.0f));
            child.Mesh = boxMesh;

            GltfMeshScene loadedHier = GltfSceneBridge.Load(hierarchy);
            GltfSceneNode childLoaded = Assert.Single(loadedHier.Nodes);
            Assert.Equal("child", childLoaded.Name);
            Assert.True(childLoaded.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(childLoaded.Mesh.IsClosed());
            // (0,2,5) rotated +90 deg around Y -> (5,2,0), then translated (10,0,0) -> (15,2,0)
            Assert.True(childLoaded.Transform.Origin.Distance(new Vector3d(15, 2, 0)) < 1e-5, childLoaded.Transform.Origin.ToString());

            // Also round-trip two nodes through WriteGlbToStream -> LoadFromStream and verify streams remain open
            Frame3d parentFrame = new Frame3d(new Vector3d(10, 0, 0), new Quaterniond(Vector3d.AxisY, 90.0));
            Frame3d childFrame = new Frame3d(parentFrame.FromFrameP(new Vector3d(0, 2, 5)), parentFrame.Rotation);
            GltfMeshScene outScene = new GltfMeshScene(new[]
            {
                new GltfSceneNode("parent_box", parentFrame, MakeUnitBoxWithAttributes()),
                new GltfSceneNode("child_box", childFrame, MakeUnitBoxWithAttributes())
            });

            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(outScene, ms);
            Assert.True(ms.CanRead && ms.CanWrite);
            ms.Position = 0;

            GltfMeshScene roundTripped = GltfSceneBridge.LoadFromStream(ms);
            Assert.True(ms.CanRead && ms.CanWrite);
            Assert.Equal(2, roundTripped.Nodes.Count);
            Assert.Equal("parent_box", roundTripped.Nodes[0].Name);
            Assert.Equal("child_box", roundTripped.Nodes[1].Name);

            for (int i = 0; i < 2; ++i)
            {
                DMesh3 m = roundTripped.Nodes[i].Mesh;
                Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(m.IsClosed());
                Assert.True(MaxWorldVertexDistance(outScene.Nodes[i], outScene.OriginOffset, roundTripped.Nodes[i], roundTripped.OriginOffset) < 1e-5);
            }
            Assert.True(roundTripped.Nodes[1].Transform.Origin.Distance(new Vector3d(15, 2, 0)) < 1e-5);
        }

        [Fact]
        public void MultiMaterial_Pbr_AndEmbeddedPngBytes_RoundTrip()
        {
            GltfTextureAsset albedoTex = new GltfTextureAsset("albedo.png", "image/png", RedPng1x1);
            GltfTextureAsset normalTex = new GltfTextureAsset("normal.png", "image/png", NormalPng1x1);

            // Verify defensive copy on GltfTextureAsset
            byte[] copy = albedoTex.GetBytes();
            copy[0] = 0x00;
            Assert.Equal(0x89, albedoTex.GetBytes()[0]);

            PbrMaterial metalMat = new PbrMaterial
            {
                name = "brushed_metal",
                BaseColorFactor = new Vector4f(0.8f, 0.4f, 0.2f, 1.0f),
                MetallicFactor = 0.9f,
                RoughnessFactor = 0.3f,
                EmissiveFactor = new Vector3f(0.05f, 0.1f, 0.15f),
                AlphaMode = PbrAlphaMode.Opaque,
                DoubleSided = false,
                BaseColorTextureUri = "embedded:0",
                NormalTextureUri = "embedded:1"
            };
            PbrMaterial maskMat = new PbrMaterial
            {
                name = "cutout_decal",
                BaseColorFactor = new Vector4f(0.2f, 0.9f, 0.3f, 0.8f),
                MetallicFactor = 0.0f,
                RoughnessFactor = 0.7f,
                AlphaMode = PbrAlphaMode.Mask,
                AlphaCutoff = 0.4f,
                DoubleSided = true,
                BaseColorTextureUri = "albedo.png"
            };

            DMesh3 box = MakeUnitBoxWithAttributes(assignTwoGroups: true);
            Dictionary<int, PbrMaterial> groupMats = new Dictionary<int, PbrMaterial>
            {
                [0] = metalMat,
                [1] = maskMat
            };

            GltfMeshScene scene = new GltfMeshScene(
                new[] { new GltfSceneNode("multi", Frame3d.Identity, box, metalMat, groupMats) },
                Vector3d.Zero,
                new[] { metalMat, maskMat },
                new[] { albedoTex, normalTex });

            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(scene, ms);
            ms.Position = 0;

            GltfMeshScene loaded = GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions { MergePrimitivesPerNode = true });
            Assert.Equal(2, loaded.Textures.Count);
            Assert.Equal("image/png", loaded.Textures[0].MimeType);
            Assert.Equal("image/png", loaded.Textures[1].MimeType);
            Assert.Equal(RedPng1x1, loaded.Textures[0].GetBytes());
            Assert.Equal(NormalPng1x1, loaded.Textures[1].GetBytes());

            Assert.Equal(2, loaded.Materials.Count);
            GltfSceneNode node = Assert.Single(loaded.Nodes);
            Assert.NotNull(node.GroupMaterials);
            Assert.Equal(2, node.GroupMaterials!.Count);

            PbrMaterial lm0 = node.GroupMaterials[0];
            Assert.Equal("brushed_metal", lm0.name);
            Assert.Equal(0.9f, lm0.MetallicFactor, 5);
            Assert.Equal(0.3f, lm0.RoughnessFactor, 5);
            Assert.Equal(0.8f, lm0.BaseColorFactor.x, 5);
            Assert.Equal(0.05f, lm0.EmissiveFactor.x, 5);
            Assert.Equal("embedded:0", lm0.BaseColorTextureUri);
            Assert.Equal("embedded:1", lm0.NormalTextureUri);

            PbrMaterial lm1 = node.GroupMaterials[1];
            Assert.Equal("cutout_decal", lm1.name);
            Assert.Equal(PbrAlphaMode.Mask, lm1.AlphaMode);
            Assert.Equal(0.4f, lm1.AlphaCutoff, 5);
            Assert.True(lm1.DoubleSided);
            Assert.Equal("embedded:0", lm1.BaseColorTextureUri);

            // Also test MergePrimitivesPerNode = false
            ms.Position = 0;
            GltfMeshScene split = GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions { MergePrimitivesPerNode = false });
            Assert.Equal(2, split.Nodes.Count);
            Assert.Equal("brushed_metal", split.Nodes[0].Material!.name);
            Assert.Equal("cutout_decal", split.Nodes[1].Material!.name);
        }

        [Fact]
        public void Utm_1e8_OriginOffset_And_AutoCenterOrigin_KeepSubMillimeterPrecision()
        {
            Vector3d utm = new Vector3d(1e8 + 1.25, 2e7 + 0.5, -3.75);
            DMesh3 box = MakeUnitBoxWithAttributes();
            MeshTransforms.Translate(box, utm);

            GltfMeshScene rawScene = new GltfMeshScene(new[] { new GltfSceneNode("utm_box", Frame3d.Identity, box) });

            // AutoCenterOrigin computes double-precision offset and avoids float32 quantization (spacing at 1e8 is 8.0)
            using (MemoryStream ms = new MemoryStream())
            {
                ModelRoot model = GltfSceneBridge.ExportToModelRoot(rawScene, new GltfSceneExportOptions { AutoCenterOrigin = true }, out Vector3d applied);
                Assert.True(applied.Distance(utm) < 1e-6);
                ArraySegment<byte> bytes = model.WriteGLB();
                ms.Write(bytes.Array!, bytes.Offset, bytes.Count);
                ms.Position = 0;

                GltfMeshScene loaded = GltfSceneBridge.LoadFromStream(ms);
                Assert.True(loaded.OriginOffset.Distance(applied) < 1e-6);
                double err = MaxWorldVertexDistance(rawScene.Nodes[0], rawScene.OriginOffset, loaded.Nodes[0], loaded.OriginOffset);
                Assert.True(err < 1e-5, "AutoCenterOrigin world error was " + err);
            }

            // Explicit OriginOffset
            Vector3d explicitOffset = new Vector3d(1e8, 2e7, 0.0);
            using (MemoryStream ms = new MemoryStream())
            {
                GltfSceneBridge.WriteGlbToStream(rawScene, ms, new GltfSceneExportOptions { OriginOffset = explicitOffset });
                ms.Position = 0;
                GltfMeshScene loaded = GltfSceneBridge.LoadFromStream(ms);
                Assert.Equal(explicitOffset, loaded.OriginOffset);
                double err = MaxWorldVertexDistance(rawScene.Nodes[0], rawScene.OriginOffset, loaded.Nodes[0], loaded.OriginOffset);
                Assert.True(err < 1e-5, "Explicit OriginOffset world error was " + err);
            }
        }

        [Fact]
        public void NegativeScale_Node_FlipsWinding_PreservingPositiveVolume()
        {
            GltfMeshScene seed = new GltfMeshScene(new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes()) });
            ModelRoot model = GltfSceneBridge.ExportToModelRoot(seed);
            model.DefaultScene!.VisualChildren.First().LocalTransform = new global::SharpGLTF.Transforms.AffineTransform(
                new Vector3(-1.0f, 1.0f, 1.0f), Quaternion.Identity, Vector3.Zero);

            GltfMeshScene loaded = GltfSceneBridge.Load(model);
            DMesh3 m = Assert.Single(loaded.Nodes).Mesh;
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            double vol = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            Assert.True(vol > 7.9 && vol < 8.1, "Expected positive volume ~8, got " + vol);
        }

        [Fact]
        public void FlipV_RoundTrips_UVs()
        {
            DMesh3 box = MakeUnitBoxWithAttributes();
            int idx = 0;
            foreach (int vid in box.VertexIndices())
            {
                float u = 0.1f + 0.05f * (idx % 7);
                float v = 0.13f + 0.09f * (idx % 8); // never 0.5 (closest is 0.49 vs 0.51)
                box.SetVertexUV(vid, new Vector2f(u, v));
                idx++;
            }

            GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("uv_box", Frame3d.Identity, box) });
            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(scene, ms, new GltfSceneExportOptions { FlipV = true });

            int[] ev = box.VertexIndices().ToArray();

            // Loading with FlipV = false must expose flipped V = 1 - orig.y (kills ignore-FlipV mutants)
            ms.Position = 0;
            GltfMeshScene rawFlipped = GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions { FlipV = false });
            int[] rv = rawFlipped.Nodes[0].Mesh.VertexIndices().ToArray();
            for (int i = 0; i < ev.Length; ++i)
            {
                Vector2f orig = box.GetVertexUV(ev[i]);
                Vector2f actual = rawFlipped.Nodes[0].Mesh.GetVertexUV(rv[i]);
                Assert.True(Math.Abs(actual.x - orig.x) < 1e-6f);
                Assert.True(Math.Abs(actual.y - (1.0f - orig.y)) < 1e-6f);
                Assert.True(Math.Abs(actual.y - orig.y) > 0.01f);
            }

            // Loading with FlipV = true restores original UVs
            ms.Position = 0;
            GltfMeshScene unflipped = GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions { FlipV = true });
            int[] av = unflipped.Nodes[0].Mesh.VertexIndices().ToArray();
            for (int i = 0; i < ev.Length; ++i)
                Assert.True(box.GetVertexUV(ev[i]).Distance(unflipped.Nodes[0].Mesh.GetVertexUV(av[i])) < 1e-6);
        }

        [Fact]
        public void TransferSceneAttributes_CarriesUVsAndTriangleGroups()
        {
            DMesh3 source = MakeUnitBoxWithAttributes();
            source.EnableTriangleGroups(2);
            int half = source.TriangleCount / 2;
            int gIdx = 0;
            foreach (int tid in source.TriangleIndices())
                source.SetTriangleGroup(tid, gIdx++ < half ? 2 : 5); // neither group is 0 so fallback group 0 is unmistakable

            DMesh3 modified = new DMesh3(source, false, MeshComponents.None);
            modified.DiscardTriangleGroups();
            // Note: modified starts without normals, UVs, colors, or triangle groups
            Assert.False(modified.HasVertexUVs);
            Assert.False(modified.HasTriangleGroups);

            int splits = GltfSceneBridge.TransferSceneAttributes(source, modified);
            Assert.Equal(0, splits);
            Assert.True(modified.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(modified.HasVertexUVs);
            Assert.True(modified.HasVertexNormals);
            Assert.True(modified.HasVertexColors);
            Assert.True(modified.HasTriangleGroups);

            int[] sv = source.VertexIndices().ToArray();
            int[] mv = modified.VertexIndices().ToArray();
            Assert.Equal(sv.Length, mv.Length);
            for (int i = 0; i < sv.Length; ++i)
            {
                Assert.True(source.GetVertexUV(sv[i]).Distance(modified.GetVertexUV(mv[i])) < 1e-5f);
                Assert.True(source.GetVertexNormal(sv[i]).Distance(modified.GetVertexNormal(mv[i])) < 1e-5f);
                Assert.True(source.GetVertexColor(sv[i]).Distance(modified.GetVertexColor(mv[i])) < 1e-5f);
            }

            int[] st = source.TriangleIndices().ToArray();
            int[] mt = modified.TriangleIndices().ToArray();
            Assert.Equal(st.Length, mt.Length);
            for (int i = 0; i < st.Length; ++i)
                Assert.Equal(source.GetTriangleGroup(st[i]), modified.GetTriangleGroup(mt[i]));

            // Explicit SourceMap with SplitAttributeSeams enabled preserves group IDs and corner attributes
            SourceMap map = SourceMap.Identity(source);
            DMesh3 splitTarget = new DMesh3(modified);
            int groupSplits = GltfSceneBridge.TransferSceneAttributes(
                source,
                splitTarget,
                map,
                new AttributeTransferOptions { SplitAttributeSeams = true, SplitGroupSeams = true });
            Assert.True(groupSplits > 0);
            Assert.True(splitTarget.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(source.TriangleCount, splitTarget.TriangleCount);
            int[] spt = splitTarget.TriangleIndices().ToArray();
            for (int i = 0; i < st.Length; ++i)
            {
                Assert.Equal(source.GetTriangleGroup(st[i]), splitTarget.GetTriangleGroup(spt[i]));
                Index3i srcTri = source.GetTriangle(st[i]);
                Index3i dstTri = splitTarget.GetTriangle(spt[i]);
                int[] srcV = { srcTri.a, srcTri.b, srcTri.c };
                int[] dstV = { dstTri.a, dstTri.b, dstTri.c };
                for (int c = 0; c < 3; ++c)
                {
                    Assert.True(splitTarget.GetVertex(dstV[c]).IsFinite);
                    Assert.True(source.GetVertexUV(srcV[c]).Distance(splitTarget.GetVertexUV(dstV[c])) < 1e-5f);
                    Assert.True(source.GetVertexNormal(srcV[c]).Distance(splitTarget.GetVertexNormal(dstV[c])) < 1e-5f);
                    Assert.True(source.GetVertexColor(srcV[c]).Distance(splitTarget.GetVertexColor(dstV[c])) < 1e-5f);
                }
            }

            // Non-identical edit with sourceMap == null exercises SourceTracker: unmatched triangle (SourceKind.Unknown) gets group 0
            DMesh3 editedAuto = new DMesh3(source, false, MeshComponents.None);
            editedAuto.DiscardTriangleGroups();
            int nv0 = editedAuto.AppendVertex(new Vector3d(10, 10, 10));
            int nv1 = editedAuto.AppendVertex(new Vector3d(11, 10, 10));
            int nv2 = editedAuto.AppendVertex(new Vector3d(10, 11, 10));
            int extraTid = editedAuto.AppendTriangle(nv0, nv1, nv2);
            GltfSceneBridge.TransferSceneAttributes(source, editedAuto);
            Assert.True(editedAuto.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, editedAuto.GetTriangleGroup(extraTid));
            for (int i = 0; i < st.Length; ++i)
                Assert.Equal(source.GetTriangleGroup(st[i]), editedAuto.GetTriangleGroup(mt[i]));

            // Non-identical edit with explicit SourceKind.New gets group 0 while original triangles retain groups 2/5
            DMesh3 editedNew = new DMesh3(source, false, MeshComponents.None);
            editedNew.DiscardTriangleGroups();
            int ev0 = editedNew.AppendVertex(new Vector3d(10, 10, 10));
            int ev1 = editedNew.AppendVertex(new Vector3d(11, 10, 10));
            int ev2 = editedNew.AppendVertex(new Vector3d(10, 11, 10));
            int newTid = editedNew.AppendTriangle(ev0, ev1, ev2);
            SourceMap explicitMap = new SourceTracker(source).Trace(editedNew, new[] { newTid });
            Assert.Equal(SourceKind.New, explicitMap.Kind(newTid));
            GltfSceneBridge.TransferSceneAttributes(source, editedNew, explicitMap);
            Assert.True(editedNew.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, editedNew.GetTriangleGroup(newTid));
            for (int i = 0; i < st.Length; ++i)
                Assert.Equal(source.GetTriangleGroup(st[i]), editedNew.GetTriangleGroup(mt[i]));
        }

        [Fact]
        public void Invalid_Corrupt_And_OversizedInputs_ThrowCleanly()
        {
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.Load(null!));
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.LoadFromStream(null!));
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.ExportToModelRoot(null!));
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.WriteGlbToStream(null!, new MemoryStream()));
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.WriteGlbToStream(new GltfMeshScene(Array.Empty<GltfSceneNode>()), null!));
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.TransferSceneAttributes(null!, new DMesh3()));
            Assert.Throws<ArgumentNullException>(() => GltfSceneBridge.TransferSceneAttributes(new DMesh3(), null!));

            // Corrupt bytes
            using (MemoryStream bad = new MemoryStream(new byte[] { 1, 2, 3, 4, 5, 6, 7, 8 }))
                Assert.ThrowsAny<Exception>(() => GltfSceneBridge.LoadFromStream(bad));

            // Non-finite vertex rejected on export
            DMesh3 nanMesh = MakeUnitBoxWithAttributes();
            nanMesh.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            GltfMeshScene nanScene = new GltfMeshScene(new[] { new GltfSceneNode("nan", Frame3d.Identity, nanMesh) });
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.ExportToModelRoot(nanScene));

            // Non-finite material factor rejected on export
            PbrMaterial badMat = new PbrMaterial { RoughnessFactor = float.NaN };
            GltfMeshScene badMatScene = new GltfMeshScene(new[] { new GltfSceneNode("bm", Frame3d.Identity, MakeUnitBoxWithAttributes(), badMat) });
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.ExportToModelRoot(badMatScene));

            // MaxVertices / MaxTriangles boundary checks
            DMesh3 box = MakeUnitBoxWithAttributes();
            GltfMeshScene okScene = new GltfMeshScene(new[] { new GltfSceneNode("ok", Frame3d.Identity, box) });
            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(okScene, ms);

            ms.Position = 0;
            GltfMeshScene atCap = GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions
            {
                MaxVertices = box.VertexCount,
                MaxTriangles = box.TriangleCount
            });
            Assert.Single(atCap.Nodes);

            ms.Position = 0;
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions
            {
                MaxVertices = box.VertexCount - 1
            }));

            ms.Position = 0;
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions
            {
                MaxTriangles = box.TriangleCount - 1
            }));
        }

        [Fact]
        public void Determinism_RepeatedExportAndLoad_AreByteIdentical()
        {
            GltfTextureAsset tex = new GltfTextureAsset("albedo.png", "image/png", RedPng1x1);
            PbrMaterial mat = new PbrMaterial { name = "det", BaseColorTextureUri = "embedded:0", MetallicFactor = 0.5f, RoughnessFactor = 0.5f };
            GltfMeshScene scene = new GltfMeshScene(
                new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes(), mat) },
                Vector3d.Zero,
                new[] { mat },
                new[] { tex });

            byte[] glb1, glb2;
            using (MemoryStream ms1 = new MemoryStream())
            {
                GltfSceneBridge.WriteGlbToStream(scene, ms1);
                glb1 = ms1.ToArray();
            }
            using (MemoryStream ms2 = new MemoryStream())
            {
                GltfSceneBridge.WriteGlbToStream(scene, ms2);
                glb2 = ms2.ToArray();
            }
            Assert.Equal(glb1, glb2);

            GltfMeshScene l1 = GltfSceneBridge.LoadFromStream(new MemoryStream(glb1));
            GltfMeshScene l2 = GltfSceneBridge.LoadFromStream(new MemoryStream(glb2));
            Assert.Equal(l1.Nodes[0].Mesh.VertexCount, l2.Nodes[0].Mesh.VertexCount);
            Assert.Equal(l1.Textures[0].GetBytes(), l2.Textures[0].GetBytes());
        }

        private static DMesh3 MakeSingleTriangleWithNormal(Vector3d a, Vector3d b, Vector3d c, Vector3f normal)
        {
            DMesh3 m = new DMesh3();
            m.EnableVertexNormals(Vector3f.AxisY);
            int ia = m.AppendVertex(a);
            int ib = m.AppendVertex(b);
            int ic = m.AppendVertex(c);
            m.SetVertexNormal(ia, normal);
            m.SetVertexNormal(ib, normal);
            m.SetVertexNormal(ic, normal);
            m.AppendTriangle(ia, ib, ic);
            return m;
        }

        private static DMesh3 LoadWithLocalMatrix(DMesh3 mesh, Matrix4x4 localMatrix)
        {
            GltfMeshScene seed = new GltfMeshScene(new[] { new GltfSceneNode("mat_node", Frame3d.Identity, mesh) });
            ModelRoot model = GltfSceneBridge.ExportToModelRoot(seed);
            model.DefaultScene!.VisualChildren.First().LocalMatrix = localMatrix;
            GltfMeshScene loaded = GltfSceneBridge.Load(model);
            return Assert.Single(loaded.Nodes).Mesh;
        }

        private static byte[] PatchOriginOffsetJson(byte[] glb, string replacementJsonValue)
        {
            int jsonLen = BitConverter.ToInt32(glb, 12);
            string json = Encoding.UTF8.GetString(glb, 20, jsonLen);
            const string key = "\"g3OriginOffset\":";
            int keyIdx = json.IndexOf(key, StringComparison.Ordinal);
            Assert.True(keyIdx >= 0, "Expected g3OriginOffset in exported GLB JSON.");
            int valStart = keyIdx + key.Length;
            int valEnd = json.IndexOf(']', valStart);
            Assert.True(valEnd > valStart, "Expected closing bracket for g3OriginOffset array.");
            string patchedJson = json.Substring(0, valStart) + replacementJsonValue + json.Substring(valEnd + 1);

            byte[] rawJson = Encoding.UTF8.GetBytes(patchedJson);
            int paddedJsonLen = (rawJson.Length + 3) & ~3;
            byte[] paddedJson = new byte[paddedJsonLen];
            System.Buffer.BlockCopy(rawJson, 0, paddedJson, 0, rawJson.Length);
            for (int i = rawJson.Length; i < paddedJsonLen; ++i)
                paddedJson[i] = 0x20; // ASCII space padding required by GLB spec

            int binOffset = 20 + jsonLen;
            int binLen = glb.Length - binOffset;
            int totalLen = 20 + paddedJsonLen + binLen;
            byte[] result = new byte[totalLen];
            System.Buffer.BlockCopy(glb, 0, result, 0, 12);
            System.Buffer.BlockCopy(BitConverter.GetBytes(totalLen), 0, result, 8, 4);
            System.Buffer.BlockCopy(BitConverter.GetBytes(paddedJsonLen), 0, result, 12, 4);
            System.Buffer.BlockCopy(glb, 16, result, 16, 4); // JSON chunk type
            System.Buffer.BlockCopy(paddedJson, 0, result, 20, paddedJsonLen);
            if (binLen > 0)
                System.Buffer.BlockCopy(glb, binOffset, result, 20 + paddedJsonLen, binLen);
            return result;
        }

        [Fact]
        public void ExtremeNormals_1e20_And_1eMinus20_NormalizeCleanly()
        {
            DMesh3 box = MakeUnitBoxWithAttributes();
            int[] vids = box.VertexIndices().ToArray();
            foreach (int vid in vids)
                box.SetVertexNormal(vid, Vector3f.AxisY);
            box.SetVertexNormal(vids[0], new Vector3f(1e20f, 0.0f, 0.0f));
            box.SetVertexNormal(vids[1], new Vector3f(0.0f, 1e-20f, 0.0f));
            box.SetVertexNormal(vids[2], new Vector3f(0.0f, 0.0f, -1e-20f));

            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(new GltfMeshScene(new[] { new GltfSceneNode("ext_n", Frame3d.Identity, box) }), ms);
            ms.Position = 0;

            DMesh3 loaded = Assert.Single(GltfSceneBridge.LoadFromStream(ms).Nodes).Mesh;
            int[] lv = loaded.VertexIndices().ToArray();
            foreach (int vid in lv)
            {
                Vector3f n = loaded.GetVertexNormal(vid);
                Assert.True(n.IsFinite);
                Assert.True(Math.Abs(n.Length - 1.0f) < 1e-5f);
            }
            Assert.True(loaded.GetVertexNormal(lv[0]).Distance(Vector3f.AxisX) < 1e-5f);
            Assert.True(loaded.GetVertexNormal(lv[1]).Distance(Vector3f.AxisY) < 1e-5f);
            Assert.True(loaded.GetVertexNormal(lv[2]).Distance(-Vector3f.AxisZ) < 1e-5f);
        }

        [Fact]
        public void NodeMatrix_RigidTolerance_NonUniformScale_Shear_ThinScale_And_Reflection()
        {
            // Uniform scale 1.00004 must be baked (not dropped by old 1e-4 rigid tolerance)
            DMesh3 scaledTiny = LoadWithLocalMatrix(
                MakeSingleTriangleWithNormal(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3f.AxisZ),
                Matrix4x4.CreateScale(1.00004f));
            Assert.True(Math.Abs(scaledTiny.GetVertex(1).x - 1.00004) < 1e-6);
            Assert.True(Math.Abs(scaledTiny.GetVertex(1).x - 1.0) > 3e-5);

            // Non-uniform scale (1, 1, 4): normal (1,0,1)/sqrt(2) -> (1,0,0.25) normalized
            Vector3f slopedXZ = new Vector3f(1, 0, 1).Normalized;
            DMesh3 nonUniform = LoadWithLocalMatrix(
                MakeSingleTriangleWithNormal(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisZ, slopedXZ),
                Matrix4x4.CreateScale(1.0f, 1.0f, 4.0f));
            Assert.True(Math.Abs(nonUniform.GetVertex(2).z - 4.0) < 1e-5);
            Vector3d expNonUniformN = new Vector3d(1.0, 0.0, 0.25).Normalized;
            Assert.True(((Vector3d)nonUniform.GetVertexNormal(0)).Distance(expNonUniformN) < 1e-5);

            // Small shear M21 = 5e-5 (row-vector convention: (x,y,z) -> (x + 5e-5*y, y, z))
            Matrix4x4 shear = new Matrix4x4(
                1.0f, 0.0f, 0.0f, 0.0f,
                5e-5f, 1.0f, 0.0f, 0.0f,
                0.0f, 0.0f, 1.0f, 0.0f,
                0.0f, 0.0f, 0.0f, 1.0f);
            DMesh3 sheared = LoadWithLocalMatrix(
                MakeSingleTriangleWithNormal(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3f.AxisX),
                shear);
            Assert.True(Math.Abs(sheared.GetVertex(2).x - 5e-5) < 1e-6);
            Assert.True(sheared.GetVertex(2).x > 4e-5);
            Vector3d expShearN = new Vector3d(1.0, -5e-5, 0.0).Normalized;
            Assert.True(((Vector3d)sheared.GetVertexNormal(0)).Distance(expShearN) < 1e-6);

            // Thin anisotropic scale (1e-5, 1e-5, 1): column scaling prevents det=1e-10 collapse to identity
            DMesh3 thin = LoadWithLocalMatrix(
                MakeSingleTriangleWithNormal(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisZ, slopedXZ),
                Matrix4x4.CreateScale(1e-5f, 1e-5f, 1.0f));
            Assert.True(Math.Abs(thin.GetVertex(1).x - 1e-5) < 1e-7);
            Vector3d expThinN = new Vector3d(1e5, 0.0, 1.0).Normalized;
            Assert.True(((Vector3d)thin.GetVertexNormal(0)).Distance(expThinN) < 1e-5);

            // Negative non-uniform scale (-1, 2, 1): flips winding and transforms normal direction accurately
            Vector3f slopedXY = new Vector3f(1, 1, 0).Normalized;
            DMesh3 reflected = LoadWithLocalMatrix(
                MakeSingleTriangleWithNormal(new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(1, 0, 1), slopedXY),
                Matrix4x4.CreateScale(-1.0f, 2.0f, 1.0f));
            Assert.True(reflected.GetVertex(0).Distance(new Vector3d(-1, 0, 0)) < 1e-5);
            Assert.True(reflected.GetVertex(1).Distance(new Vector3d(-1, 2, 0)) < 1e-5);
            Assert.Equal(new Index3i(0, 2, 1), reflected.GetTriangle(0));
            Vector3d expReflN = new Vector3d(-1.0, 0.5, 0.0).Normalized;
            Assert.True(((Vector3d)reflected.GetVertexNormal(0)).Distance(expReflN) < 1e-5);
        }

        [Fact]
        public void OriginDelta_Overflow_ThrowsInvalidDataException()
        {
            Vector3d bigOffset = new Vector3d(1e308, 0, 0);
            GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes()) }, bigOffset);
            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(scene, ms, new GltfSceneExportOptions { OriginOffset = bigOffset });
            ms.Position = 0;

            InvalidDataException ex = Assert.Throws<InvalidDataException>(() => GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions
            {
                OriginOffset = new Vector3d(-1e308, 0, 0)
            }));
            Assert.Contains("Origin offset delta", ex.Message);
        }

        [Fact]
        public void Quaternion_Invalid_And_ExtremeScales_HandledCleanly()
        {
            DMesh3 box = MakeUnitBoxWithAttributes();
            MeshTransforms.Translate(box, new Vector3d(5, 0, 0));

            GltfMeshScene nanQuat = new GltfMeshScene(new[]
            {
                new GltfSceneNode("nan_q", new Frame3d(Vector3d.Zero, new Quaterniond(double.NaN, 0, 0, 1)), box)
            });
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.ExportToModelRoot(nanQuat));

            GltfMeshScene zeroQuat = new GltfMeshScene(new[]
            {
                new GltfSceneNode("zero_q", new Frame3d(Vector3d.Zero, new Quaterniond(0, 0, 0, 0)), box)
            });
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.ExportToModelRoot(zeroQuat));

            Quaterniond unitQ = new Quaterniond(Vector3d.AxisY, 90.0);
            GltfMeshScene unitScene = new GltfMeshScene(new[] { new GltfSceneNode("u", new Frame3d(Vector3d.Zero, unitQ), box) });
            ModelRoot unitModel = GltfSceneBridge.ExportToModelRoot(unitScene, new GltfSceneExportOptions { AutoCenterOrigin = true }, out Vector3d appliedUnit);
            GltfMeshScene unitLoaded = GltfSceneBridge.Load(unitModel);

            double[] scales = { Math.Pow(2.0, 540), Math.Pow(2.0, -540) };
            foreach (double s in scales)
            {
                Quaterniond scaledQ = new Quaterniond(unitQ.x * s, unitQ.y * s, unitQ.z * s, unitQ.w * s);
                GltfMeshScene scaledScene = new GltfMeshScene(new[] { new GltfSceneNode("s", new Frame3d(Vector3d.Zero, scaledQ), box) });
                ModelRoot scaledModel = GltfSceneBridge.ExportToModelRoot(scaledScene, new GltfSceneExportOptions { AutoCenterOrigin = true }, out Vector3d appliedScaled);
                Assert.True(appliedScaled.Distance(appliedUnit) < 1e-6);
                GltfMeshScene scaledLoaded = GltfSceneBridge.Load(scaledModel);
                Assert.True(MaxWorldVertexDistance(unitLoaded.Nodes[0], unitLoaded.OriginOffset, scaledLoaded.Nodes[0], scaledLoaded.OriginOffset) < 1e-5);
            }
        }

        [Theory]
        [InlineData("\"bad\"")]
        [InlineData("[1,2]")]
        [InlineData("[1,\"x\",3]")]
        [InlineData("[1,null,3]")]
        public void Malformed_OriginOffsetExtra_ThrowsWhenRejectNonFinite(string badJsonValue)
        {
            GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes()) });
            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                GltfSceneBridge.WriteGlbToStream(scene, ms, new GltfSceneExportOptions { OriginOffset = new Vector3d(10, 20, 30) });
                glb = ms.ToArray();
            }

            byte[] patched = PatchOriginOffsetJson(glb, badJsonValue);
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.LoadFromStream(new MemoryStream(patched)));

            GltfMeshScene permissive = GltfSceneBridge.LoadFromStream(new MemoryStream(patched), new GltfSceneLoadOptions { RejectNonFinite = false });
            Assert.Equal(Vector3d.Zero, permissive.OriginOffset);
        }

        [Fact]
        public void InvalidPbrMaterial_OutOfRange_And_InvalidAlphaMode_ThrowOnExport()
        {
            DMesh3 box = MakeUnitBoxWithAttributes();
            PbrMaterial[] badMaterials =
            {
                new PbrMaterial { MetallicFactor = 1.5f },
                new PbrMaterial { RoughnessFactor = -0.01f },
                new PbrMaterial { BaseColorFactor = new Vector4f(-0.1f, 0.5f, 0.5f, 1.0f) },
                new PbrMaterial { EmissiveFactor = new Vector3f(0.0f, 0.0f, 2.0f) },
                new PbrMaterial { AlphaMode = (PbrAlphaMode)99 },
                new PbrMaterial { AlphaCutoff = -0.1f }
            };

            foreach (PbrMaterial bad in badMaterials)
            {
                GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("bm", Frame3d.Identity, box, bad) });
                Assert.Throws<InvalidDataException>(() => GltfSceneBridge.ExportToModelRoot(scene));
            }
        }

        [Fact]
        public void MaxStreamBytes_And_MaxNodeDepth_Boundaries()
        {
            GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes()) });
            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                GltfSceneBridge.WriteGlbToStream(scene, ms);
                glb = ms.ToArray();
            }

            GltfMeshScene ok = GltfSceneBridge.LoadFromStream(new MemoryStream(glb), new GltfSceneLoadOptions { MaxStreamBytes = glb.Length });
            Assert.Single(ok.Nodes);
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.LoadFromStream(new MemoryStream(glb), new GltfSceneLoadOptions { MaxStreamBytes = glb.Length - 1 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => GltfSceneBridge.LoadFromStream(new MemoryStream(glb), new GltfSceneLoadOptions { MaxStreamBytes = -1 }));

            // Build a hierarchy reaching exactly depth 256 (allowed), then extend to depth 257 (rejected)
            ModelRoot model = ModelRoot.ParseGLB(new ArraySegment<byte>(glb));
            Mesh boxMesh = model.LogicalMeshes[0];
            Node root = model.DefaultScene!.VisualChildren.First();
            root.Mesh = null;
            Node current = root;
            for (int depth = 1; depth <= 256; ++depth)
                current = current.CreateNode("n" + depth);
            current.Mesh = boxMesh;

            GltfMeshScene atDepthCap = GltfSceneBridge.Load(model);
            Assert.Single(atDepthCap.Nodes);

            Node tooDeep = current.CreateNode("n257");
            tooDeep.Mesh = boxMesh;
            Assert.Throws<InvalidDataException>(() => GltfSceneBridge.Load(model));
        }

        [Fact]
        public void UnusedOutlierVertex_DoesNotSkew_AutoCenterOrigin()
        {
            DMesh3 box = MakeUnitBoxWithAttributes();
            Vector3d center = new Vector3d(10, 20, 30);
            MeshTransforms.Translate(box, center);
            box.AppendVertex(new Vector3d(1e12, 0, 0)); // unreferenced by any triangle

            GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("outlier", Frame3d.Identity, box) });
            GltfSceneBridge.ExportToModelRoot(scene, new GltfSceneExportOptions { AutoCenterOrigin = true }, out Vector3d applied);
            Assert.True(applied.Distance(center) < 1e-5, "Expected center near " + center + ", got " + applied);
        }

        [Fact]
        public void TextureNamed_Embedded1_DoesNotShadow_TextureIndex1()
        {
            GltfTextureAsset tex0 = new GltfTextureAsset("embedded:1", "image/png", RedPng1x1);
            GltfTextureAsset tex1 = new GltfTextureAsset("second.png", "image/png", NormalPng1x1);
            PbrMaterial mat = new PbrMaterial
            {
                name = "shadow_check",
                BaseColorTextureUri = "embedded:0",
                NormalTextureUri = "embedded:1"
            };
            GltfMeshScene scene = new GltfMeshScene(
                new[] { new GltfSceneNode("box", Frame3d.Identity, MakeUnitBoxWithAttributes(), mat) },
                Vector3d.Zero,
                new[] { mat },
                new[] { tex0, tex1 });

            ModelRoot model = GltfSceneBridge.ExportToModelRoot(scene);
            Material exportedMat = Assert.Single(model.LogicalMaterials);
            Assert.Equal(RedPng1x1, exportedMat.FindChannel("BaseColor")!.Value.Texture!.PrimaryImage!.Content.Content.ToArray());
            Assert.Equal(NormalPng1x1, exportedMat.FindChannel("Normal")!.Value.Texture!.PrimaryImage!.Content.Content.ToArray());

            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(scene, ms);
            ms.Position = 0;
            GltfMeshScene loaded = GltfSceneBridge.LoadFromStream(ms);
            Assert.Equal(RedPng1x1, loaded.Textures[0].GetBytes());
            Assert.Equal(NormalPng1x1, loaded.Textures[1].GetBytes());
            Assert.Equal("embedded:0", loaded.Materials[0].BaseColorTextureUri);
            Assert.Equal("embedded:1", loaded.Materials[0].NormalTextureUri);
        }
    }
}
