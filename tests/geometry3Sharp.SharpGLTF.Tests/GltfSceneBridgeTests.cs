#nullable enable

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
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
            GltfMeshScene scene = new GltfMeshScene(new[] { new GltfSceneNode("uv_box", Frame3d.Identity, box) });
            using MemoryStream ms = new MemoryStream();
            GltfSceneBridge.WriteGlbToStream(scene, ms, new GltfSceneExportOptions { FlipV = true });
            ms.Position = 0;

            GltfMeshScene unflipped = GltfSceneBridge.LoadFromStream(ms, new GltfSceneLoadOptions { FlipV = true });
            int[] ev = box.VertexIndices().ToArray();
            int[] av = unflipped.Nodes[0].Mesh.VertexIndices().ToArray();
            for (int i = 0; i < ev.Length; ++i)
                Assert.True(box.GetVertexUV(ev[i]).Distance(unflipped.Nodes[0].Mesh.GetVertexUV(av[i])) < 1e-6);
        }

        [Fact]
        public void TransferSceneAttributes_CarriesUVsAndTriangleGroups()
        {
            DMesh3 source = MakeUnitBoxWithAttributes(assignTwoGroups: true);
            DMesh3 modified = new DMesh3(source, false, MeshComponents.None);
            modified.DiscardTriangleGroups();
            // Note: modified starts without normals, UVs, colors, or triangle groups
            Assert.False(modified.HasVertexUVs);
            Assert.False(modified.HasTriangleGroups);

            int splits = GltfSceneBridge.TransferSceneAttributes(source, modified);
            Assert.Equal(0, splits);
            Assert.True(modified.HasVertexUVs);
            Assert.True(modified.HasVertexNormals);
            Assert.True(modified.HasVertexColors);
            Assert.True(modified.HasTriangleGroups);

            int[] st = source.TriangleIndices().ToArray();
            int[] mt = modified.TriangleIndices().ToArray();
            Assert.Equal(st.Length, mt.Length);
            for (int i = 0; i < st.Length; ++i)
                Assert.Equal(source.GetTriangleGroup(st[i]), modified.GetTriangleGroup(mt[i]));

            // Explicit SourceMap with SplitAttributeSeams enabled
            SourceMap map = SourceMap.Identity(source);
            DMesh3 splitTarget = new DMesh3(modified);
            int groupSplits = GltfSceneBridge.TransferSceneAttributes(
                source,
                splitTarget,
                map,
                new AttributeTransferOptions { SplitAttributeSeams = true, SplitGroupSeams = true });
            Assert.True(groupSplits > 0);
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
    }
}
