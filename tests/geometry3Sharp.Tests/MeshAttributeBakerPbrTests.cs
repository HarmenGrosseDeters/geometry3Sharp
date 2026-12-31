// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#pragma warning disable G3EXP007
using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshAttributeBakerPbrTests
    {
        static DMesh3 MakeUnitQuad(double zOffset = 0.0, bool flipWinding = false, double uMin = 0.0, double uMax = 1.0, double vMin = 0.0, double vMax = 1.0)
        {
            var m = new DMesh3();
            m.EnableVertexNormals(flipWinding ? -Vector3f.AxisZ : Vector3f.AxisZ);
            m.EnableVertexUVs(Vector2f.Zero);
            int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, zOffset), flipWinding ? -Vector3f.AxisZ : Vector3f.AxisZ, Vector3f.One, new Vector2f((float)uMin, (float)vMin)));
            int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, zOffset), flipWinding ? -Vector3f.AxisZ : Vector3f.AxisZ, Vector3f.One, new Vector2f((float)uMax, (float)vMin)));
            int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, zOffset), flipWinding ? -Vector3f.AxisZ : Vector3f.AxisZ, Vector3f.One, new Vector2f((float)uMax, (float)vMax)));
            int v3 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, zOffset), flipWinding ? -Vector3f.AxisZ : Vector3f.AxisZ, Vector3f.One, new Vector2f((float)uMin, (float)vMax)));
            if (!flipWinding)
            {
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
            }
            else
            {
                m.AppendTriangle(v0, v2, v1);
                m.AppendTriangle(v0, v3, v2);
            }
            return m;
        }

        static BakeTexture MakeSolidTex(int w, int h, byte r, byte g, byte b, byte a = 255, TextureWrapMode ws = TextureWrapMode.Repeat, TextureWrapMode wt = TextureWrapMode.Repeat, bool isSrgb = true)
        {
            var data = new byte[w * h * 4];
            for (int i = 0; i < w * h; ++i)
            {
                data[4 * i] = r;
                data[4 * i + 1] = g;
                data[4 * i + 2] = b;
                data[4 * i + 3] = a;
            }
            return new BakeTexture(w, h, data, ws, wt, isSrgb);
        }

        static BakeTexture MakeSplitColorTex(int w, int h, byte[] left, byte[] right, TextureWrapMode ws = TextureWrapMode.Repeat, TextureWrapMode wt = TextureWrapMode.Repeat)
        {
            var data = new byte[w * h * 4];
            for (int y = 0; y < h; ++y)
            {
                for (int x = 0; x < w; ++x)
                {
                    byte[] c = x < w / 2 ? left : right;
                    int d = (y * w + x) * 4;
                    data[d] = c[0];
                    data[d + 1] = c[1];
                    data[d + 2] = c[2];
                    data[d + 3] = c[3];
                }
            }
            return new BakeTexture(w, h, data, ws, wt, isSrgb: true);
        }

        static DMesh3 MakeDisplacedUvBox(bool skipTopFace, double uvPad = 0.04)
        {
            // 6 (or 5) disjoint face quads placed in a 3x2 atlas grid so UV islands have clear gutters.
            var m = new DMesh3();
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.EnableVertexUVs(Vector2f.Zero);

            Vector3d[][] faces = new[]
            {
                new[] { new Vector3d(1,0,0), new Vector3d(1,1,0), new Vector3d(1,1,1), new Vector3d(1,0,1) }, // +X
                new[] { new Vector3d(0,1,0), new Vector3d(0,0,0), new Vector3d(0,0,1), new Vector3d(0,1,1) }, // -X
                new[] { new Vector3d(0,1,0), new Vector3d(0,1,1), new Vector3d(1,1,1), new Vector3d(1,1,0) }, // +Y
                new[] { new Vector3d(0,0,1), new Vector3d(0,0,0), new Vector3d(1,0,0), new Vector3d(1,0,1) }, // -Y
                new[] { new Vector3d(0,0,0), new Vector3d(0,1,0), new Vector3d(1,1,0), new Vector3d(1,0,0) }, // -Z
                new[] { new Vector3d(0,0,1), new Vector3d(1,0,1), new Vector3d(1,1,1), new Vector3d(0,1,1) }, // +Z (top lid)
            };
            Vector3d[] norms = new[]
            {
                Vector3d.AxisX, -Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisY, -Vector3d.AxisZ, Vector3d.AxisZ
            };
            int count = skipTopFace ? 5 : 6;
            double cellW = 1.0 / 3.0;
            double cellH = 0.5;
            for (int f = 0; f < count; ++f)
            {
                int col = f % 3;
                int row = f / 3;
                double u0 = col * cellW + uvPad * cellW;
                double u1 = (col + 1) * cellW - uvPad * cellW;
                double v0 = row * cellH + uvPad * cellH;
                double v1 = (row + 1) * cellH - uvPad * cellH;
                Vector2f[] uvs = {
                    new Vector2f((float)u0, (float)v0),
                    new Vector2f((float)u1, (float)v0),
                    new Vector2f((float)u1, (float)v1),
                    new Vector2f((float)u0, (float)v1)
                };
                Vector3f nf = (Vector3f)norms[f];
                int a = m.AppendVertex(new NewVertexInfo(faces[f][0], nf, Vector3f.One, uvs[0]));
                int b = m.AppendVertex(new NewVertexInfo(faces[f][1], nf, Vector3f.One, uvs[1]));
                int c = m.AppendVertex(new NewVertexInfo(faces[f][2], nf, Vector3f.One, uvs[2]));
                int d = m.AppendVertex(new NewVertexInfo(faces[f][3], nf, Vector3f.One, uvs[3]));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            return m;
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_LegacyDefaultsUnchanged_AndValidation()
        {
            var def = new MeshAttributeBaker();
            Assert.Equal(512, def.Width);
            Assert.Equal(512, def.Height);
            Assert.Equal(8, def.DilationPixels);
            Assert.Equal(BakeChannels.TangentSpaceNormal, def.Channels);
            Assert.Equal(BakeChannels.TangentSpaceNormal | BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion | BakeChannels.SignedHeight | BakeChannels.Curvature, BakeChannels.All);

            DMesh3 q = MakeUnitQuad();
            // Width = 0 and DilationPixels = -1 remain invalid for legacy geometric channels.
            Assert.False(new MeshAttributeBaker(q, q) { Width = 0, Height = 8, Channels = BakeChannels.TangentSpaceNormal }.Compute());
            Assert.False(new MeshAttributeBaker(q, q) { Width = 8, Height = 8, DilationPixels = -1, Channels = BakeChannels.TangentSpaceNormal }.Compute());

            // PBR channels require SourceMaterials and valid material IDs/factors.
            Assert.False(new MeshAttributeBaker(q, q) { Width = 8, Height = 8, Channels = BakeChannels.BaseColor }.Compute());
            Assert.False(new MeshAttributeBaker(q, q)
            {
                Width = 8, Height = 8, Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1.2f, 1, 1, 1) } }
            }.Compute());
            Assert.False(new MeshAttributeBaker(q, q)
            {
                Width = 8, Height = 8, Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial() },
                HighPolyTriangleMaterialIds = new[] { 0, 5 }
            }.Compute());
            Assert.False(new MeshAttributeBaker(q, q)
            {
                Width = 8, Height = 8, Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial() },
                HighPolyCornerUVs = new Vector2d[1]
            }.Compute());

            // BakeTexture validates dimensions and byte length.
            Assert.Throws<ArgumentOutOfRangeException>(() => new BakeTexture(0, 1, new byte[0]));
            Assert.Throws<ArgumentException>(() => new BakeTexture(2, 2, new byte[8]));
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_ThinWallTieBreak_PrefersSameFacingSide()
        {
            // Two opposite-facing coincident quads at z = 0: tri 0..1 face -Z (blue), tri 2..3 face +Z (red).
            var high = new DMesh3();
            high.EnableVertexNormals(Vector3f.AxisZ);
            high.EnableVertexUVs(Vector2f.Zero);
            int[] triMats = new int[4];

            int b0 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), -Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
            int b1 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), -Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
            int b2 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), -Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
            int b3 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), -Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
            triMats[high.AppendTriangle(b0, b2, b1)] = 0; // -Z blue (lower triangle IDs!)
            triMats[high.AppendTriangle(b0, b3, b2)] = 0;

            int r0 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
            int r1 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
            int r2 = high.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
            int r3 = high.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
            triMats[high.AppendTriangle(r0, r1, r2)] = 1; // +Z red (higher triangle IDs)
            triMats[high.AppendTriangle(r0, r2, r3)] = 1;

            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) }
            };
            DMesh3 lowPos = MakeUnitQuad(0.0, flipWinding: false);

            var baker = new MeshAttributeBaker(high, lowPos)
            {
                Width = 16, Height = 16, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = triMats
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.UnmatchedTexelCount);
            byte[] rgba = baker.EncodeBaseColorRgba8();
            int center = (8 * 16 + 8) * 4;
            Assert.Equal(255, rgba[center]);
            Assert.Equal(0, rgba[center + 2]);

            // Low-poly facing -Z must pick the blue side.
            DMesh3 lowNeg = MakeUnitQuad(0.0, flipWinding: true);
            baker.LowPoly = lowNeg;
            Assert.True(baker.Compute(), baker.Error);
            rgba = baker.EncodeBaseColorRgba8();
            Assert.Equal(0, rgba[center]);
            Assert.Equal(255, rgba[center + 2]);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_InvertedSource_StillMatchesWithoutHoles()
        {
            // Single green source quad wound -Z; target faces +Z. Must still match instead of dropping to unmatched.
            DMesh3 high = MakeUnitQuad(0.0, flipWinding: true);
            DMesh3 low = MakeUnitQuad(0.0, flipWinding: false);
            var baker = new MeshAttributeBaker(high, low)
            {
                Width = 16, Height = 16, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(0, 1, 0, 1) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.UnmatchedTexelCount);
            Assert.Equal(16 * 16, baker.CoveredTexelCount);
            byte[] rgba = baker.EncodeBaseColorRgba8();
            int center = (8 * 16 + 8) * 4;
            Assert.Equal(0, rgba[center]);
            Assert.Equal(255, rgba[center + 1]);
            Assert.Equal(0, rgba[center + 2]);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AlphaWrapLid_ReportsUnmatchedAndNeverSilentlyFills()
        {
            DMesh3 openBox = MakeDisplacedUvBox(skipTopFace: true);
            DMesh3 closedBox = MakeDisplacedUvBox(skipTopFace: false);
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) }
            };

            var baker = new MeshAttributeBaker(openBox, closedBox)
            {
                Width = 96, Height = 64, DilationPixels = 8,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(baker.Compute(), baker.Error);

            // Auto distance derived from bulk exact faces (<< 0.25 * sqrt(3) ~ 0.433).
            Assert.True(baker.EffectiveMaxMatchDistance < 0.02, $"Expected tight auto distance, got {baker.EffectiveMaxMatchDistance}");
            Assert.True(baker.UnmatchedTexelCount > 50, $"Expected unmatched lid texels, got {baker.UnmatchedTexelCount}");

            // Sample center of the missing +Z top lid island (col=2, row=1 in 3x2 grid).
            int lidX = (int)(96 * (2.5 / 3.0));
            int lidY = (int)(64 * 0.75);
            int lidIdx = lidY * 96 + lidX;
            Assert.True(baker.RasterizedMask[lidIdx]);
            Assert.True(baker.UnmatchedMask[lidIdx]);
            Assert.False(baker.CoverageMask[lidIdx]);
            Assert.Equal(0.0f, baker.BaseColor[4 * lidIdx]);
            Assert.Equal(0.0f, baker.BaseColor[4 * lidIdx + 3]);

            // Every unmatched texel must remain unfilled even though DilationPixels = 8.
            for (int i = 0; i < 96 * 64; ++i)
            {
                if (baker.UnmatchedMask[i])
                {
                    Assert.Equal(0.0f, baker.BaseColor[4 * i]);
                    Assert.Equal(0.0f, baker.BaseColor[4 * i + 1]);
                    Assert.Equal(0.0f, baker.BaseColor[4 * i + 2]);
                    Assert.Equal(0.0f, baker.BaseColor[4 * i + 3]);
                }
            }

            // Comparison: ray mode with 0.25 * diag would bridge/miss differently and ignores auto bulk distance.
            var rayBaker = new MeshAttributeBaker(openBox, closedBox)
            {
                Width = 96, Height = 64, DilationPixels = 8,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                ForceRayMatchForPbr = true
            };
            Assert.True(rayBaker.Compute(), rayBaker.Error);
            Assert.True(rayBaker.EffectiveMaxMatchDistance > 0.4);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_MultiMaterial_WrapModes_Factor_Alpha_AndColorSpaces()
        {
            // Two side-by-side triangles on a quad with distinct materials and HighPolyCornerUVs.
            DMesh3 mesh = MakeUnitQuad(0.0);
            var cornerUvs = new Vector2d[mesh.MaxTriangleID * 3];
            // tri 0 -> u in [0, 1.5] to test wrap modes
            cornerUvs[0] = new Vector2d(0.0, 0.0);
            cornerUvs[1] = new Vector2d(1.5, 0.0);
            cornerUvs[2] = new Vector2d(1.5, 1.0);
            // tri 1 -> solid material 1 with emissive and MR
            cornerUvs[3] = new Vector2d(0.0, 0.0);
            cornerUvs[4] = new Vector2d(1.0, 0.0);
            cornerUvs[5] = new Vector2d(0.0, 1.0);

            BakeTexture splitRepeat = MakeSplitColorTex(4, 2, new byte[] { 255, 0, 0, 128 }, new byte[] { 0, 0, 255, 255 }, TextureWrapMode.Repeat, TextureWrapMode.ClampToEdge);
            BakeTexture splitClamp = MakeSplitColorTex(4, 2, new byte[] { 255, 0, 0, 128 }, new byte[] { 0, 0, 255, 255 }, TextureWrapMode.ClampToEdge, TextureWrapMode.ClampToEdge);
            BakeTexture splitMirror = MakeSplitColorTex(4, 2, new byte[] { 255, 0, 0, 128 }, new byte[] { 0, 0, 255, 255 }, TextureWrapMode.MirroredRepeat, TextureWrapMode.ClampToEdge);
            BakeTexture mrTex = MakeSolidTex(2, 2, 255, 128, 64, 255, isSrgb: false); // G=rough~0.502, B=metal~0.251
            BakeTexture emTex = MakeSolidTex(2, 2, 128, 128, 128, 255, isSrgb: true);

            var m1 = new BakeMaterial
            {
                BaseColorFactor = new Vector4f(0.5f, 1.0f, 0.5f, 0.5f),
                MetallicFactor = 0.5f,
                RoughnessFactor = 0.5f,
                EmissiveFactor = new Vector3f(1.0f, 0.5f, 0.0f),
                AlphaMode = PbrAlphaMode.Opaque,
                MetallicRoughnessTexture = mrTex,
                EmissiveTexture = emTex
            };

            // Sample point inside tri 0 where u = 1.25 (near x=0.833, y=0.1):
            // Repeat: 1.25 -> 0.25 (left=red); Clamp: 1.25 -> 1.0 (right=blue); Mirror: 1.25 -> 0.75 (right=blue).
            int sx = (int)(32 * 0.85);
            int sy = (int)(32 * 0.12);
            int spix = (sy * 32 + sx) * 4;

            var bRep = new MeshAttributeBaker(mesh, mesh)
            {
                Width = 32, Height = 32, DilationPixels = 0,
                Channels = BakeChannels.BaseColor | BakeChannels.MetallicRoughness | BakeChannels.Emissive,
                HighPolyCornerUVs = cornerUvs,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = splitRepeat, AlphaMode = PbrAlphaMode.Blend }, m1 },
                HighPolyTriangleMaterialIds = new[] { 0, 1 }
            };
            Assert.True(bRep.Compute(), bRep.Error);
            byte[] repRgba = bRep.EncodeBaseColorRgba8();
            Assert.True(repRgba[spix] > 200 && repRgba[spix + 2] < 30, $"Repeat expected red at u~1.25, got ({repRgba[spix]},{repRgba[spix + 1]},{repRgba[spix + 2]})");
            Assert.InRange(repRgba[spix + 3], 125, 131); // Blend preserves alpha ~128

            // Tri 1 center (x=0.15, y=0.85): Opaque forces alpha=1, linear MR multiplied by factors, Emissive sRGB decoded & multiplied.
            int t1pix = (int)(32 * 0.85) * 32 + (int)(32 * 0.15);
            Assert.Equal(1.0f, bRep.BaseColor[4 * t1pix + 3]);
            Assert.InRange(bRep.BaseColor[4 * t1pix], 0.49f, 0.51f);
            byte[] mrRgba = bRep.EncodeMetallicRoughnessRgba8();
            Assert.Equal(0, mrRgba[4 * t1pix]);
            Assert.InRange(mrRgba[4 * t1pix + 1], 62, 66); // (128/255)*0.5*255 ~ 64
            Assert.InRange(mrRgba[4 * t1pix + 2], 30, 34); // (64/255)*0.5*255 ~ 32
            Assert.Equal(255, mrRgba[4 * t1pix + 3]);
            byte[] emRgba = bRep.EncodeEmissiveRgba8();
            Assert.InRange(emRgba[4 * t1pix], 126, 130); // sRGB 128 * 1.0 -> sRGB 128
            Assert.InRange(emRgba[4 * t1pix + 1], 90, 96); // linear(128/255)*0.5 -> sRGB ~93
            Assert.Equal(0, emRgba[4 * t1pix + 2]);

            var bClamp = new MeshAttributeBaker(mesh, mesh)
            {
                Width = 32, Height = 32, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                HighPolyCornerUVs = cornerUvs,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = splitClamp, AlphaMode = PbrAlphaMode.Blend }, m1 },
                HighPolyTriangleMaterialIds = new[] { 0, 1 }
            };
            Assert.True(bClamp.Compute(), bClamp.Error);
            byte[] clampRgba = bClamp.EncodeBaseColorRgba8();
            Assert.True(clampRgba[spix + 2] > 200 && clampRgba[spix] < 30, $"Clamp expected blue at u~1.25");

            // Test MirroredRepeat directly on u in [0.5, 1.5] where u=1.25 mirrors to 0.75 (blue) and u=1.75 mirrors to 0.25 (red).
            DMesh3 mirrorQuad = MakeUnitQuad(0.0, uMin: 1.0, uMax: 2.0);
            var bMirror = new MeshAttributeBaker(mirrorQuad, MakeUnitQuad(0.0))
            {
                Width = 32, Height = 32, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = splitMirror } }
            };
            Assert.True(bMirror.Compute(), bMirror.Error);
            byte[] mirRgba = bMirror.EncodeBaseColorRgba8();
            int mLeft = (16 * 32 + 4) * 4;  // u~1.14 -> mirror 0.86 -> right (blue)
            int mRight = (16 * 32 + 27) * 4; // u~1.86 -> mirror 0.14 -> left (red)
            Assert.True(mirRgba[mLeft + 2] > 200 && mirRgba[mRight] > 200, $"MirroredRepeat failed: L=({mirRgba[mLeft]},{mirRgba[mLeft + 2]}) R=({mirRgba[mRight]},{mirRgba[mRight + 2]})");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoResolution_And_AutoDilation_RespectCap()
        {
            DMesh3 q = MakeUnitQuad();
            var small = new MeshAttributeBaker(q, q)
            {
                Width = 0, Height = 0, DilationPixels = -1,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = MakeSolidTex(32, 32, 200, 100, 50) } }
            };
            Assert.True(small.Compute(), small.Error);
            Assert.Equal(64, small.EffectiveWidth);
            Assert.Equal(64, small.EffectiveHeight);
            Assert.Equal(4, small.EffectiveDilationPixels);

            var huge = new MeshAttributeBaker(q, q)
            {
                Width = 0, Height = 0, DilationPixels = -1,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = MakeSolidTex(4096, 1024, 200, 100, 50) } }
            };
            Assert.True(huge.Compute(), huge.Error);
            Assert.Equal(MeshAttributeBaker.MaxAutoResolution, huge.EffectiveWidth);
            Assert.Equal(MeshAttributeBaker.MaxAutoResolution, huge.EffectiveHeight);
            Assert.Equal(MeshAttributeBaker.MaxAutoResolution / 128, huge.EffectiveDilationPixels);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_Invariance_Determinism_And_Reuse()
        {
            DMesh3 src = MakeDisplacedUvBox(skipTopFace: false);
            var tex = MakeSplitColorTex(16, 16, new byte[] { 220, 80, 40, 255 }, new byte[] { 40, 140, 220, 255 });
            var mrTex = MakeSolidTex(8, 8, 0, 180, 60, 255, isSrgb: false);
            var emTex = MakeSolidTex(8, 8, 90, 20, 150, 255, isSrgb: true);
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial
                {
                    BaseColorFactor = new Vector4f(0.9f, 0.95f, 1.0f, 1.0f),
                    BaseColorTexture = tex,
                    MetallicRoughnessTexture = mrTex,
                    EmissiveFactor = Vector3f.One,
                    EmissiveTexture = emTex
                }
            };

            BakeChannels ch = BakeChannels.BaseColor | BakeChannels.MetallicRoughness | BakeChannels.Emissive;
            var ser = new MeshAttributeBaker(src, src) { Width = 32, Height = 32, SuperSampling = 2, DilationPixels = 2, Channels = ch, SourceMaterials = mats, Parallel = false };
            var par = new MeshAttributeBaker(src, src) { Width = 32, Height = 32, SuperSampling = 2, DilationPixels = 2, Channels = ch, SourceMaterials = mats, Parallel = true };
            Assert.True(ser.Compute(), ser.Error);
            Assert.True(par.Compute(), par.Error);
            Assert.Equal(ser.BaseColor, par.BaseColor);
            Assert.Equal(ser.MetallicRoughness, par.MetallicRoughness);
            Assert.Equal(ser.Emissive, par.Emissive);
            Assert.Equal(ser.CoverageMask, par.CoverageMask);
            Assert.Equal(ser.UnmatchedMask, par.UnmatchedMask);
            Assert.Equal(ser.UnhitSourceTriangleCount, par.UnhitSourceTriangleCount);

            // Similarity.All(): exact 2^k scales must be bit-identical for all PBR buffers & masks.
            MeshAttributeBaker refSim = par;
            foreach (Similarity s in Similarity.All())
            {
                DMesh3 m = Invariance.Transformed(src, s);
                var b = new MeshAttributeBaker(m, m) { Width = 32, Height = 32, SuperSampling = 2, DilationPixels = 2, Channels = ch, SourceMaterials = mats, Parallel = false };
                Assert.True(b.Compute(), $"{s.Name}: {b.Error}");
                Assert.Equal(refSim.CoverageMask, b.CoverageMask);
                Assert.Equal(refSim.UnmatchedMask, b.UnmatchedMask);
                if (s.IsExact)
                {
                    Assert.Equal(refSim.BaseColor, b.BaseColor);
                    Assert.Equal(refSim.MetallicRoughness, b.MetallicRoughness);
                    Assert.Equal(refSim.Emissive, b.Emissive);
                }
            }

            // Reuse: switching to legacy channel clears PBR arrays; cancellation mid-run leaves instance reusable.
            var reused = new MeshAttributeBaker(src, src) { Width = 32, Height = 32, DilationPixels = 2, Channels = ch, SourceMaterials = mats };
            Assert.True(reused.Compute(), reused.Error);
            Assert.NotEmpty(reused.BaseColor);
            reused.Channels = BakeChannels.TangentSpaceNormal;
            Assert.True(reused.Compute(), reused.Error);
            Assert.Empty(reused.BaseColor);
            Assert.Empty(reused.MetallicRoughness);
            Assert.Empty(reused.Emissive);

            reused.Channels = ch;
            reused.Parallel = false;
            int ticks = 0;
            reused.Cancel = new ProgressCancel(() => ++ticks >= 6);
            Assert.False(reused.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Cancelled, reused.Status);
            Assert.Empty(reused.BaseColor);
            reused.Cancel = null;
            reused.Parallel = true;
            Assert.True(reused.Compute(), reused.Error);
            Assert.Equal(par.BaseColor.Length, reused.BaseColor.Length);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_FlatDominatedDecimation_And_MovedLidFence()
        {
            // Grid of 10x10 quads (200 triangles) on z = 0 as source (red).
            DMesh3 src = new DMesh3();
            src.EnableVertexNormals(Vector3f.AxisZ);
            src.EnableVertexUVs(Vector2f.Zero);
            int n = 10;
            for (int j = 0; j <= n; ++j)
            {
                for (int i = 0; i <= n; ++i)
                {
                    double x = (double)i / n;
                    double y = (double)j / n;
                    src.AppendVertex(new NewVertexInfo(new Vector3d(x, y, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)x, (float)y)));
                }
            }
            int stride = n + 1;
            for (int j = 0; j < n; ++j)
            {
                for (int i = 0; i < n; ++i)
                {
                    int a = j * stride + i, b = a + 1, c = a + stride + 1, d = a + stride;
                    src.AppendTriangle(a, b, c);
                    src.AppendTriangle(a, c, d);
                }
            }

            // Target 1: flat-dominated moved mesh (mimics af1504fd (b) where q50=0, q75~5e-4*diag, smooth upper tail up to ~0.0045*diag).
            // Old q50+4*spread clamped at 2e-3*diag and left the shifted strip unmatched.
            DMesh3 movedTail = new DMesh3(src);
            double diag = src.CachedBounds.DiagonalLength; // sqrt(2)
            foreach (int vid in movedTail.VertexIndices())
            {
                Vector3d p = movedTail.GetVertex(vid);
                double z = 0.0;
                if (p.x > 0.55)
                {
                    double t = (p.x - 0.55) / 0.45;
                    z = 0.0045 * diag * t * t;
                }
                movedTail.SetVertex(vid, new Vector3d(p.x, p.y, z));
            }
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };
            var bakerTail = new MeshAttributeBaker(src, movedTail)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bakerTail.Compute(), bakerTail.Error);
            Assert.True(bakerTail.EffectiveMaxMatchDistance > 0.0045 * diag, $"Expected autoDist > 0.0045*diag, got {bakerTail.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.Equal(0, bakerTail.UnmatchedTexelCount);

            // Target 2: moved mesh (all vertices offset by 0.002*diag) plus a 10% AlphaWrap-style lid raised to 0.06*diag.
            // Outlier fence on q95/q98 must keep autoDist below 0.06*diag so the lid stays unmatched (never silently filled).
            DMesh3 movedWithLid = new DMesh3(src);
            foreach (int vid in movedWithLid.VertexIndices())
            {
                Vector3d p = movedWithLid.GetVertex(vid);
                double z = p.x >= 0.9 ? 0.06 * diag : 0.002 * diag;
                movedWithLid.SetVertex(vid, new Vector3d(p.x, p.y, z));
            }
            var bakerLid = new MeshAttributeBaker(src, movedWithLid)
            {
                Width = 64, Height = 64, DilationPixels = 4,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bakerLid.Compute(), bakerLid.Error);
            Assert.True(bakerLid.EffectiveMaxMatchDistance < 0.05 * diag, $"Expected fenced autoDist < 0.05*diag, got {bakerLid.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.True(bakerLid.UnmatchedTexelCount > 100, $"Expected lid unmatched texels, got {bakerLid.UnmatchedTexelCount}");
            // Verify a texel in the middle of the raised lid (x~0.95, y~0.5) stayed unmatched and unfilled.
            int lidIdx = 32 * 64 + 61;
            Assert.True(bakerLid.UnmatchedMask[lidIdx]);
            Assert.Equal(0.0f, bakerLid.BaseColor[4 * lidIdx + 3]);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_TinyChartsMovedArea_And_LargeCapRepairGuard()
        {
            // Source: unit square [0, 1]^2 at z = 0 (red).
            DMesh3 src = new DMesh3();
            src.EnableVertexNormals(Vector3f.AxisZ);
            src.EnableVertexUVs(Vector2f.Zero);
            int sv0 = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
            int sv1 = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
            int sv2 = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
            int sv3 = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
            src.AppendTriangle(sv0, sv1, sv2);
            src.AppendTriangle(sv0, sv2, sv3);
            double diag = src.CachedBounds.DiagonalLength; // sqrt(2)
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };

            static void AppendQuad(DMesh3 m, double x0, double y0, double x1, double y1, double z, double u0, double v0, double u1, double v1)
            {
                int a = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y0, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u0, (float)v0)));
                int b = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y0, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u1, (float)v0)));
                int c = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y1, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u1, (float)v1)));
                int d = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y1, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u0, (float)v1)));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }

            // Target 1 (mimics multi-component decimation like 0114/0125): 96 tiny triangles slightly shifted (0.0005*diag),
            // plus 1 large quad covering >90% of area shifted by 0.01*diag. Count-only quantiles stay near 0.0005*diag
            // (limit ~0.002*diag) and miss the large quad; area-weighted tail in Regime 2 matches all of it.
            DMesh3 decimated = new DMesh3();
            decimated.EnableVertexNormals(Vector3f.AxisZ);
            decimated.EnableVertexUVs(Vector2f.Zero);
            for (int i = 0; i < 48; ++i)
            {
                double x = 0.02 + (i % 12) * 0.015;
                double y = 0.02 + (i / 12) * 0.015;
                AppendQuad(decimated, x, y, x + 0.01, y + 0.01, 0.0005 * diag, 0.0, 0.0, 0.01, 0.01);
            }
            AppendQuad(decimated, 0.2, 0.0, 1.0, 1.0, 0.01 * diag, 0.2, 0.0, 1.0, 1.0);

            var bakerDec = new MeshAttributeBaker(src, decimated)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bakerDec.Compute(), bakerDec.Error);
            Assert.True(bakerDec.EffectiveCertainMatchDistance < 0.01 * diag, $"Expected count-only certain limit < 0.01*diag, got {bakerDec.EffectiveCertainMatchDistance / diag:G4}*diag");
            Assert.True(bakerDec.EffectiveMaxMatchDistance > 0.01 * diag, $"Expected area-weighted autoDist > 0.01*diag, got {bakerDec.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.Equal(0, bakerDec.UnmatchedTexelCount);
            Assert.True(bakerDec.UncertainTexelCount > 2000, $"Expected large shifted quad texels flagged uncertain, got {bakerDec.UncertainTexelCount}");
            int uncIdx = 32 * 64 + 40;
            Assert.True(bakerDec.UncertainMask[uncIdx]);
            Assert.False(bakerDec.CoverageMask[uncIdx]);
            Assert.False(bakerDec.UnmatchedMask[uncIdx]);
            // Uncertain texels keep their baked colour (red, opaque) instead of being blanked out.
            Assert.Equal(1.0f, bakerDec.BaseColor[4 * uncIdx], 3);
            Assert.Equal(0.0f, bakerDec.BaseColor[4 * uncIdx + 1], 3);
            Assert.Equal(0.0f, bakerDec.BaseColor[4 * uncIdx + 2], 3);
            Assert.Equal(1.0f, bakerDec.BaseColor[4 * uncIdx + 3], 3);
            int rasterCount = 0;
            for (int i = 0; i < bakerDec.RasterizedMask.Length; ++i)
                if (bakerDec.RasterizedMask[i]) rasterCount++;
            Assert.Equal(rasterCount, bakerDec.CoveredTexelCount + bakerDec.UncertainTexelCount + bakerDec.UnmatchedTexelCount);

            // Target 2 (mimics AlphaWrap/Solidify like 0100/0160/0171): 96 tiny triangles exact at z = 0,
            // plus 1 large capping quad covering >90% of area at z = 0.04*diag. Count q75 gate (< 1e-4*diag)
            // must keep Regime 1 so the large cap stays unmatched instead of being filled via area weighting.
            DMesh3 repairCap = new DMesh3();
            repairCap.EnableVertexNormals(Vector3f.AxisZ);
            repairCap.EnableVertexUVs(Vector2f.Zero);
            for (int i = 0; i < 48; ++i)
            {
                double x = 0.02 + (i % 12) * 0.015;
                double y = 0.02 + (i / 12) * 0.015;
                AppendQuad(repairCap, x, y, x + 0.01, y + 0.01, 0.0, 0.0, 0.0, 0.01, 0.01);
            }
            AppendQuad(repairCap, 0.2, 0.0, 1.0, 1.0, 0.04 * diag, 0.2, 0.0, 1.0, 1.0);

            var bakerCap = new MeshAttributeBaker(src, repairCap)
            {
                Width = 64, Height = 64, DilationPixels = 4,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bakerCap.Compute(), bakerCap.Error);
            Assert.True(bakerCap.EffectiveMaxMatchDistance < 0.002 * diag, $"Expected Regime 1 repair limit < 0.002*diag, got {bakerCap.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.Equal(bakerCap.EffectiveMaxMatchDistance, bakerCap.EffectiveCertainMatchDistance);
            Assert.Equal(0, bakerCap.UncertainTexelCount);
            Assert.True(bakerCap.UnmatchedTexelCount > 2000, $"Expected large cap unmatched texels, got {bakerCap.UnmatchedTexelCount}");
            int capIdx = 32 * 64 + 40;
            Assert.True(bakerCap.UnmatchedMask[capIdx]);
            Assert.Equal(0.0f, bakerCap.BaseColor[4 * capIdx + 3]);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_ConflictingMaterialTriangles_Reported()
        {
            DMesh3 src = new DMesh3();
            src.EnableVertexNormals(Vector3f.AxisZ);
            src.EnableVertexUVs(Vector2f.Zero);
            int AddTri(Vector3d p0, Vector3d p1, Vector3d p2)
            {
                int a = src.AppendVertex(new NewVertexInfo(p0, Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
                int b = src.AppendVertex(new NewVertexInfo(p1, Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
                int c = src.AppendVertex(new NewVertexInfo(p2, Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
                return src.AppendTriangle(a, b, c);
            }

            // Triangle pair 1: exact same vertices (reversed winding + negative zero) with conflicting materials 0 and 1.
            int t0 = AddTri(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0), new Vector3d(0.0, 1.0, 0.0));
            int t1 = AddTri(new Vector3d(-0.0, 1.0, 0.0), new Vector3d(1.0, 0.0, -0.0), new Vector3d(0.0, -0.0, 0.0));
            // Triangle pair 2: exact duplicate with same material 0 (not a conflict).
            int t2 = AddTri(new Vector3d(2.0, 0.0, 0.0), new Vector3d(3.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 0.0));
            int t3 = AddTri(new Vector3d(2.0, 0.0, 0.0), new Vector3d(3.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 0.0));

            DMesh3 low = new DMesh3(src);
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var triMats = new int[src.MaxTriangleID];
            triMats[t0] = 0;
            triMats[t1] = 1;
            triMats[t2] = 0;
            triMats[t3] = 0;

            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 32, Height = 32, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = triMats
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(2, baker.ConflictingMaterialTriangleCount);

            // Setting all triangles to the same material clears the conflict count on reuse.
            triMats[t1] = 0;
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.ConflictingMaterialTriangleCount);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_ThinWallSharedVertex_UsesFaceNormalForOrientationTieBreak()
        {
            // Two opposite-facing parallel source walls separated by a thin gap:
            // red front (+Z) at z = +0.00105, blue back (-Z) at z = -0.00100.
            // Because the back wall is slightly closer, closest-point matching only picks
            // the red front wall if the orientation tie-break sees the front triangle's +Z normal.
            DMesh3 src = new DMesh3();
            src.EnableVertexUVs(Vector2f.Zero);
            int AddSrcQuad(double z, bool flip, Vector2f u0, Vector2f u1)
            {
                int a = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, z)) { bHaveUV = true, uv = u0 });
                int b = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, z)) { bHaveUV = true, uv = new Vector2f(u1.x, u0.y) });
                int c = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, z)) { bHaveUV = true, uv = u1 });
                int d = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, z)) { bHaveUV = true, uv = new Vector2f(u0.x, u1.y) });
                if (!flip)
                {
                    src.AppendTriangle(a, b, c);
                    src.AppendTriangle(a, c, d);
                }
                else
                {
                    src.AppendTriangle(a, c, b);
                    src.AppendTriangle(a, d, c);
                }
                return src.MaxTriangleID - 2;
            }

            int frontStart = AddSrcQuad(0.00105, flip: false, new Vector2f(0, 0), new Vector2f(1, 1));
            int backStart = AddSrcQuad(-0.00100, flip: true, new Vector2f(0, 0), new Vector2f(1, 1));
            var triMats = new int[src.MaxTriangleID];
            triMats[frontStart] = 0;
            triMats[frontStart + 1] = 0;
            triMats[backStart] = 1;
            triMats[backStart + 1] = 1;
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            // Low-poly mesh has NO vertex normals, so BuildNormalizedCopy synthesizes normals via
            // position-grouped averaging. Two extra -Z flap triangles share positions (0,0,0),
            // (1,0,0), and (0,1,0) with the +Z target triangle, pulling its synthesized vertex
            // normals to -Z even though its geometric face normal is +Z.
            DMesh3 low = new DMesh3();
            low.EnableVertexUVs(Vector2f.Zero);
            int AddLowTri(Vector3d p0, Vector3d p1, Vector3d p2, Vector2f u0, Vector2f u1, Vector2f u2)
            {
                int a = low.AppendVertex(new NewVertexInfo(p0) { bHaveUV = true, uv = u0 });
                int b = low.AppendVertex(new NewVertexInfo(p1) { bHaveUV = true, uv = u1 });
                int c = low.AppendVertex(new NewVertexInfo(p2) { bHaveUV = true, uv = u2 });
                return low.AppendTriangle(a, b, c);
            }

            AddLowTri(
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0),
                new Vector2f(0.05f, 0.05f), new Vector2f(0.45f, 0.05f), new Vector2f(0.05f, 0.45f));
            // Two -Z triangles sharing the exact 3D corners so posAccum sums 1*(+Z) + 2*(-Z) = -Z.
            AddLowTri(
                new Vector3d(0, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, 0, 0),
                new Vector2f(0.55f, 0.55f), new Vector2f(0.55f, 0.95f), new Vector2f(0.95f, 0.55f));
            AddLowTri(
                new Vector3d(0, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, 0, 0),
                new Vector2f(0.55f, 0.05f), new Vector2f(0.55f, 0.45f), new Vector2f(0.95f, 0.05f));

            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = triMats,
                Parallel = false
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.UnmatchedTexelCount);

            // Sample well inside the +Z target triangle (UV ~ (0.15, 0.15)): must match red front wall.
            int tx = 10, ty = 10;
            int idx = ty * 64 + tx;
            Assert.True(baker.CoverageMask[idx]);
            Assert.True(baker.BaseColor[4 * idx] > 0.9f, $"Expected red front wall, got ({baker.BaseColor[4 * idx]:F2},{baker.BaseColor[4 * idx + 1]:F2},{baker.BaseColor[4 * idx + 2]:F2})");
            Assert.True(baker.BaseColor[4 * idx + 2] < 0.1f);

            // Parallel execution must remain bit-identical to serial.
            var ser = (float[])baker.BaseColor.Clone();
            baker.Parallel = true;
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(ser, baker.BaseColor);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_ThinPlateBelowMidplane_WrongSideMarkedUncertain()
        {
            // F1: outer red (+Z) wall at z = +0.02, inner blue (-Z) wall at z = -0.02.
            // Low-poly quad faces +Z at z = -0.005 (closer to blue, beyond 5% tie window, red still within match limit).
            DMesh3 src = new DMesh3();
            src.EnableVertexUVs(Vector2f.Zero);
            int AddSrcQuad(double z, bool flip)
            {
                int a = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, z)) { bHaveUV = true, uv = new Vector2f(0, 0) });
                int b = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, z)) { bHaveUV = true, uv = new Vector2f(1, 0) });
                int c = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, z)) { bHaveUV = true, uv = new Vector2f(1, 1) });
                int d = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, z)) { bHaveUV = true, uv = new Vector2f(0, 1) });
                if (!flip) { src.AppendTriangle(a, b, c); src.AppendTriangle(a, c, d); }
                else { src.AppendTriangle(a, c, b); src.AppendTriangle(a, d, c); }
                return src.MaxTriangleID - 2;
            }
            int redStart = AddSrcQuad(0.02, flip: false);
            int blueStart = AddSrcQuad(-0.02, flip: true);
            var triMats = new int[src.MaxTriangleID];
            triMats[redStart] = 0; triMats[redStart + 1] = 0;
            triMats[blueStart] = 1; triMats[blueStart + 1] = 1;
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            DMesh3 low = MakeUnitQuad(-0.005, flipWinding: false);
            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 16, Height = 16, DilationPixels = 0,
                MaxRayDistance = 0.05,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = triMats
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.CoveredTexelCount);
            Assert.Equal(16 * 16, baker.UncertainTexelCount);
            Assert.Equal(0, baker.UnmatchedTexelCount);
            // Colour from closest (blue) wall is preserved, but never counted as certain.
            int center = 8 * 16 + 8;
            Assert.True(baker.UncertainMask[center]);
            Assert.False(baker.CoverageMask[center]);
            Assert.True(baker.BaseColor[4 * center + 2] > 0.9f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_TexturedMaterialWithoutSourceUVs_ReturnsInvalidInput()
        {
            // F2: source has neither vertex UVs nor HighPolyCornerUVs, but requested material carries a BaseColorTexture.
            DMesh3 src = new DMesh3();
            int a = src.AppendVertex(new Vector3d(0, 0, 0));
            int b = src.AppendVertex(new Vector3d(1, 0, 0));
            int c = src.AppendVertex(new Vector3d(1, 1, 0));
            int d = src.AppendVertex(new Vector3d(0, 1, 0));
            src.AppendTriangle(a, b, c);
            src.AppendTriangle(a, c, d);
            DMesh3 low = MakeUnitQuad(0.0);

            var textured = new BakeMaterial { BaseColorTexture = MakeSolidTex(2, 2, 255, 0, 0) };
            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 16, Height = 16, Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { textured }
            };
            Assert.False(baker.Compute());
            Assert.Equal(MeshAttributeBakerStatus.InvalidInput, baker.Status);

            // Constant-factor material without texture remains valid even without source UVs.
            baker.SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };
            Assert.True(baker.Compute(), baker.Error);

            // Supplying HighPolyCornerUVs satisfies the textured material requirement.
            var uvs = new Vector2d[src.MaxTriangleID * 3];
            uvs[0] = new Vector2d(0, 0); uvs[1] = new Vector2d(1, 0); uvs[2] = new Vector2d(1, 1);
            uvs[3] = new Vector2d(0, 0); uvs[4] = new Vector2d(1, 1); uvs[5] = new Vector2d(0, 1);
            baker.SourceMaterials = new List<BakeMaterial> { textured };
            baker.HighPolyCornerUVs = uvs;
            Assert.True(baker.Compute(), baker.Error);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_FarSpeck_DoesNotInflateAutoMatchLimit()
        {
            // F3: unit cube + a 0.01 speck at distance 1000 on both source and low mesh,
            // plus a low-poly top layer raised 0.2 away from the source.
            // Area-based match scale keeps the automatic limit tight so the 0.2 layer stays unmatched.
            static DMesh3 MakeBoxWithSpeck(bool raiseTopLayer, double speckOffset)
            {
                var m = new DMesh3();
                m.EnableVertexNormals(Vector3f.AxisZ);
                m.EnableVertexUVs(Vector2f.Zero);
                var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
                foreach (int v in box.VertexIndices())
                {
                    Vector3d p = box.GetVertex(v);
                    m.AppendVertex(new NewVertexInfo(p, Vector3f.AxisZ, Vector3f.One, new Vector2f((float)(0.05 + 0.4 * MathUtil.Clamp(p.x, 0, 1)), (float)(0.05 + 0.4 * MathUtil.Clamp(p.y, 0, 1)))));
                }
                foreach (int t in box.TriangleIndices())
                {
                    Index3i tr = box.GetTriangle(t);
                    m.AppendTriangle(tr.a, tr.b, tr.c);
                }
                // Separate top-face quad in its own UV cell [0.55, 0.95]^2; raised 0.2 in low-poly.
                double zq = raiseTopLayer ? 1.2 : 1.0;
                int q0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, zq), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.55f, 0.55f)));
                int q1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, zq), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.95f, 0.55f)));
                int q2 = m.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, zq), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.95f, 0.95f)));
                int q3 = m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, zq), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.55f, 0.95f)));
                m.AppendTriangle(q0, q1, q2);
                m.AppendTriangle(q0, q2, q3);
                // Distant 0.01 speck triangle.
                int s0 = m.AppendVertex(new NewVertexInfo(new Vector3d(speckOffset, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.01f, 0.01f)));
                int s1 = m.AppendVertex(new NewVertexInfo(new Vector3d(speckOffset + 0.01, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.02f, 0.01f)));
                int s2 = m.AppendVertex(new NewVertexInfo(new Vector3d(speckOffset, 0.01, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.01f, 0.02f)));
                m.AppendTriangle(s0, s1, s2);
                return m;
            }

            DMesh3 src = MakeBoxWithSpeck(raiseTopLayer: false, speckOffset: 1000.0);
            DMesh3 low = MakeBoxWithSpeck(raiseTopLayer: true, speckOffset: 1000.0);
            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 64, Height = 64, DilationPixels = 4,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.True(baker.EffectiveMaxMatchDistance < 0.1, $"Expected tight speck-resistant limit < 0.1, got {baker.EffectiveMaxMatchDistance:G4}");
            Assert.True(baker.UnmatchedTexelCount > 50, $"Expected raised 0.2 layer texels unmatched, got {baker.UnmatchedTexelCount}");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AddingBaseColor_DoesNotChangeGeometricMaps()
        {
            // F4: adding BakeChannels.BaseColor must leave TangentSpaceNormals, ObjectSpaceNormals,
            // SignedHeight, and EncodeHeightRgba8 bit-identical to geometric-only baking.
            DMesh3 high = MakeDisplacedUvBox(skipTopFace: false);
            DMesh3 low = MakeDisplacedUvBox(skipTopFace: false);
            foreach (int vid in low.VertexIndices())
                low.SetVertex(vid, low.GetVertex(vid) + new Vector3d(0.03, 0.02, -0.01));
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(0.2f, 0.7f, 0.3f, 1.0f) } };

            BakeChannels geomOnly = BakeChannels.TangentSpaceNormal | BakeChannels.ObjectSpaceNormal | BakeChannels.SignedHeight | BakeChannels.Curvature;
            var bGeom = new MeshAttributeBaker(high, low)
            {
                Width = 32, Height = 32, DilationPixels = 4,
                Channels = geomOnly
            };
            var bBoth = new MeshAttributeBaker(high, low)
            {
                Width = 32, Height = 32, DilationPixels = 4,
                Channels = geomOnly | BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bGeom.Compute(), bGeom.Error);
            Assert.True(bBoth.Compute(), bBoth.Error);
            Assert.Equal(bGeom.TangentSpaceNormals, bBoth.TangentSpaceNormals);
            Assert.Equal(bGeom.ObjectSpaceNormals, bBoth.ObjectSpaceNormals);
            Assert.Equal(bGeom.SignedHeight, bBoth.SignedHeight);
            Assert.Equal(bGeom.Curvature, bBoth.Curvature);
            Assert.Equal(bGeom.EncodeHeightRgba8(), bBoth.EncodeHeightRgba8());
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_InvertedLowWindingWithSuppliedOutwardNormals_PicksFrontWall()
        {
            // F7: thin plate with red front (+Z) at z = +0.02 and blue back (-Z) at z = -0.02.
            // Low quad is at z = -0.0005 (inside the 5% tie window around midplane), wound -Z,
            // but carries explicit outward (+Z) vertex normals: supplied normals must orient the tie-break.
            DMesh3 src = new DMesh3();
            src.EnableVertexUVs(Vector2f.Zero);
            int AddSrcQuad(double z, bool flip)
            {
                int a = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, z)) { bHaveUV = true, uv = new Vector2f(0, 0) });
                int b = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, z)) { bHaveUV = true, uv = new Vector2f(1, 0) });
                int c = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, z)) { bHaveUV = true, uv = new Vector2f(1, 1) });
                int d = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, z)) { bHaveUV = true, uv = new Vector2f(0, 1) });
                if (!flip) { src.AppendTriangle(a, b, c); src.AppendTriangle(a, c, d); }
                else { src.AppendTriangle(a, c, b); src.AppendTriangle(a, d, c); }
                return src.MaxTriangleID - 2;
            }
            int redStart = AddSrcQuad(0.02, flip: false);
            int blueStart = AddSrcQuad(-0.02, flip: true);
            var triMats = new int[src.MaxTriangleID];
            triMats[redStart] = 0; triMats[redStart + 1] = 0;
            triMats[blueStart] = 1; triMats[blueStart + 1] = 1;
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            DMesh3 low = new DMesh3();
            low.EnableVertexNormals(Vector3f.AxisZ);
            low.EnableVertexUVs(Vector2f.Zero);
            int v0 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, -0.0002), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
            int v1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, -0.0002), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
            int v2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, -0.0002), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
            int v3 = low.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, -0.0002), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
            low.AppendTriangle(v0, v2, v1); // inverted winding (-Z)
            low.AppendTriangle(v0, v3, v2);

            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 16, Height = 16, DilationPixels = 0,
                MaxRayDistance = 0.05,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = triMats
            };
            Assert.True(baker.Compute(), baker.Error);
            int center = 8 * 16 + 8;
            Assert.True(baker.CoverageMask[center]);
            Assert.False(baker.UncertainMask[center]);
            Assert.True(baker.BaseColor[4 * center] > 0.9f, $"Expected red (+Z) wall from supplied normals, got ({baker.BaseColor[4 * center]:F2},{baker.BaseColor[4 * center + 1]:F2},{baker.BaseColor[4 * center + 2]:F2})");
            Assert.True(baker.BaseColor[4 * center + 2] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_WrapPixelRepeatAcrossBorder_WrapsIndexInsteadOfClamping()
        {
            // F8: 2x1 Repeat texture [red, blue] sampled near u = 0.01 (and 1.01) has fx = -0.48,
            // so x0 = -1 must wrap to pixel index 1 (blue) rather than clamping to 0 (red).
            var texData = new byte[] { 255, 0, 0, 255, 0, 0, 255, 255 };
            var repTex = new BakeTexture(2, 1, texData, TextureWrapMode.Repeat, TextureWrapMode.Repeat, isSrgb: true);
            var clampTex = new BakeTexture(2, 1, texData, TextureWrapMode.ClampToEdge, TextureWrapMode.ClampToEdge, isSrgb: true);

            DMesh3 src = MakeUnitQuad(0.0, uMin: 1.0, uMax: 1.5);
            DMesh3 low = MakeUnitQuad(0.0);
            var bRep = new MeshAttributeBaker(src, low)
            {
                Width = 32, Height = 4, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = repTex } }
            };
            var bClamp = new MeshAttributeBaker(src, low)
            {
                Width = 32, Height = 4, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorTexture = clampTex } }
            };
            Assert.True(bRep.Compute(), bRep.Error);
            Assert.True(bClamp.Compute(), bClamp.Error);

            // At pixel x = 0 (center 0.5/32 = 0.015625), source u = 1.0078125 -> wraps to 0.0078125 -> fx = -0.484375.
            // Repeat blends index 1 (blue) at ~0.484 weight with index 0 (red); Clamp clamps 1.0078125 to 1.0 (pure blue).
            byte[] repRgba = bRep.EncodeBaseColorRgba8();
            byte[] clampRgba = bClamp.EncodeBaseColorRgba8();
            int px = (2 * 32 + 0) * 4;
            Assert.True(repRgba[px] > 120 && repRgba[px + 2] > 120, $"Repeat across UV border should blend red and wrapped blue pixel (x0=-1 -> 1), got ({repRgba[px]},{repRgba[px + 1]},{repRgba[px + 2]})");
            Assert.Equal(0, clampRgba[px]);
            Assert.Equal(255, clampRgba[px + 2]);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_ThinWallAveragedSuppliedNormals_KeepsFrontWallCertain()
        {
            // Two opposite-facing parallel source walls separated by a thin gap:
            // red front (+Z) at z = +0.00105, blue back (-Z) at z = -0.00100.
            // Because the back wall is slightly closer, flipping the front triangle's face normal
            // makes it match the blue back wall and still report certain.
            DMesh3 src = new DMesh3();
            src.EnableVertexUVs(Vector2f.Zero);
            int AddSrcQuad(double z, bool flip)
            {
                int a = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, z)) { bHaveUV = true, uv = new Vector2f(0, 0) });
                int b = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, z)) { bHaveUV = true, uv = new Vector2f(1, 0) });
                int c = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, z)) { bHaveUV = true, uv = new Vector2f(1, 1) });
                int d = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, z)) { bHaveUV = true, uv = new Vector2f(0, 1) });
                if (!flip) { src.AppendTriangle(a, b, c); src.AppendTriangle(a, c, d); }
                else { src.AppendTriangle(a, c, b); src.AppendTriangle(a, d, c); }
                return src.MaxTriangleID - 2;
            }
            int redStart = AddSrcQuad(0.00105, flip: false);
            int blueStart = AddSrcQuad(-0.00100, flip: true);
            var triMats = new int[src.MaxTriangleID];
            triMats[redStart] = 0; triMats[redStart + 1] = 0;
            triMats[blueStart] = 1; triMats[blueStart + 1] = 1;
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            static DMesh3 BuildThinWallLow(int backFlapCount)
            {
                var low = new DMesh3();
                low.EnableVertexNormals(-Vector3f.AxisZ);
                low.EnableVertexUVs(Vector2f.Zero);
                int AddTri(Vector3d p0, Vector3d p1, Vector3d p2, Vector2f u0, Vector2f u1, Vector2f u2)
                {
                    int a = low.AppendVertex(new NewVertexInfo(p0, -Vector3f.AxisZ, Vector3f.One, u0));
                    int b = low.AppendVertex(new NewVertexInfo(p1, -Vector3f.AxisZ, Vector3f.One, u1));
                    int c = low.AppendVertex(new NewVertexInfo(p2, -Vector3f.AxisZ, Vector3f.One, u2));
                    return low.AppendTriangle(a, b, c);
                }
                // One front (+Z) triangle whose supplied normals point -Z (as averaged normals do).
                AddTri(
                    new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0),
                    new Vector2f(0.05f, 0.05f), new Vector2f(0.45f, 0.05f), new Vector2f(0.05f, 0.45f));
                for (int i = 0; i < backFlapCount; ++i)
                {
                    float vBase = i == 0 ? 0.55f : 0.05f;
                    AddTri(
                        new Vector3d(0, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, 0, 0),
                        new Vector2f(0.55f, vBase), new Vector2f(0.55f, vBase + 0.40f), new Vector2f(0.95f, vBase));
                }
                return low;
            }

            // 2 back flaps (-Z) + 1 front triangle (+Z): 1/3 of area disagrees (<= 1/2),
            // and 1 back flap + 1 front triangle: exact 1/2 disagrees (must not flip either).
            foreach (int backFlaps in new[] { 2, 1 })
            {
                DMesh3 low = BuildThinWallLow(backFlaps);
                var baker = new MeshAttributeBaker(src, low)
                {
                    Width = 64, Height = 64, DilationPixels = 0,
                    Channels = BakeChannels.BaseColor,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = triMats
                };
                Assert.True(baker.Compute(), baker.Error);
                Assert.Equal(0, baker.UnmatchedTexelCount);
                Assert.Equal(0, baker.UncertainTexelCount);

                int idx = 10 * 64 + 10; // inside front (+Z) triangle
                Assert.True(baker.CoverageMask[idx]);
                Assert.False(baker.UncertainMask[idx]);
                Assert.True(baker.BaseColor[4 * idx] > 0.9f, $"backFlaps={backFlaps}: expected red front wall, got ({baker.BaseColor[4 * idx]:F2},{baker.BaseColor[4 * idx + 1]:F2},{baker.BaseColor[4 * idx + 2]:F2})");
                Assert.True(baker.BaseColor[4 * idx + 2] < 0.1f);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_InvertedSourceWithLargeMaxRayDistance_BoundsWrongSideSearch()
        {
            // Case 1: closed inverted box with MaxRayDistance = 10 (far larger than box extent).
            // Same-facing search must stay bounded to 0.05 * matchScale so the opposite wall
            // (~1.0 away) does not flag every texel uncertain on an inverted single-sided source.
            DMesh3 invertedBox = MakeDisplacedUvBox(skipTopFace: false);
            invertedBox.ReverseOrientation(bFlipNormals: false);
            DMesh3 outwardBox = MakeDisplacedUvBox(skipTopFace: false);
            var redMat = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };

            var bInv = new MeshAttributeBaker(invertedBox, outwardBox)
            {
                Width = 32, Height = 32, DilationPixels = 0,
                MaxRayDistance = 10.0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = redMat
            };
            Assert.True(bInv.Compute(), bInv.Error);
            int rasterCount = 0;
            for (int i = 0; i < bInv.RasterizedMask.Length; ++i)
                if (bInv.RasterizedMask[i]) rasterCount++;
            Assert.True(rasterCount > 0);
            Assert.Equal(0, bInv.UncertainTexelCount);
            Assert.Equal(rasterCount, bInv.CoveredTexelCount);
            Assert.Equal(0, bInv.UnmatchedTexelCount);

            // Case 2: thin plate where MaxRayDistance (0.02) is smaller than 0.05 * matchScale (~0.071)
            // and smaller than the distance to the same-facing wall (0.025). The search must still respect
            // min(maxMatchDistLocal, 0.05 * matchScale) and stay certain.
            DMesh3 src = new DMesh3();
            src.EnableVertexUVs(Vector2f.Zero);
            int AddSrcQuad(double z, bool flip)
            {
                int a = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, z)) { bHaveUV = true, uv = new Vector2f(0, 0) });
                int b = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, z)) { bHaveUV = true, uv = new Vector2f(1, 0) });
                int c = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, z)) { bHaveUV = true, uv = new Vector2f(1, 1) });
                int d = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, z)) { bHaveUV = true, uv = new Vector2f(0, 1) });
                if (!flip) { src.AppendTriangle(a, b, c); src.AppendTriangle(a, c, d); }
                else { src.AppendTriangle(a, c, b); src.AppendTriangle(a, d, c); }
                return src.MaxTriangleID - 2;
            }
            int redStart = AddSrcQuad(0.02, flip: false);
            int blueStart = AddSrcQuad(-0.02, flip: true);
            var triMats = new int[src.MaxTriangleID];
            triMats[redStart] = 0; triMats[redStart + 1] = 0;
            triMats[blueStart] = 1; triMats[blueStart + 1] = 1;
            var mats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var bTight = new MeshAttributeBaker(src, MakeUnitQuad(-0.005, flipWinding: false))
            {
                Width = 16, Height = 16, DilationPixels = 0,
                MaxRayDistance = 0.02,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = triMats
            };
            Assert.True(bTight.Compute(), bTight.Error);
            Assert.Equal(16 * 16, bTight.CoveredTexelCount);
            Assert.Equal(0, bTight.UncertainTexelCount);
            Assert.Equal(0, bTight.UnmatchedTexelCount);
        }

        static void AppendLayerQuad(DMesh3 m, double z, bool otherDiag, double scale = 1.0, double uMin = 0.0, double uMax = 1.0, double vMin = 0.0, double vMax = 1.0, bool flip = false)
        {
            var pts = new[] {
                (0.0, 0.0, uMin, vMin),
                (1.0, 0.0, uMax, vMin),
                (1.0, 1.0, uMax, vMax),
                (0.0, 1.0, uMin, vMax)
            };
            int[] v = new int[4];
            for (int i = 0; i < 4; ++i)
            {
                v[i] = m.AppendVertex(new NewVertexInfo(new Vector3d(pts[i].Item1 * scale, pts[i].Item2 * scale, z * scale))
                {
                    bHaveUV = true,
                    uv = new Vector2f((float)pts[i].Item3, (float)pts[i].Item4)
                });
            }
            if (!otherDiag)
            {
                if (!flip) { m.AppendTriangle(v[0], v[1], v[2]); m.AppendTriangle(v[0], v[2], v[3]); }
                else { m.AppendTriangle(v[0], v[2], v[1]); m.AppendTriangle(v[0], v[3], v[2]); }
            }
            else
            {
                if (!flip) { m.AppendTriangle(v[0], v[1], v[3]); m.AppendTriangle(v[1], v[2], v[3]); }
                else { m.AppendTriangle(v[0], v[3], v[1]); m.AppendTriangle(v[1], v[3], v[2]); }
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_GapsAndOrder()
        {
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            // Exact #4733 procedural case: gaps 0, 0.001, 0.01 (both layer orders).
            // matchScale = sqrt(0.5) = 0.7071; EffectiveCertainMatchDistance = 0.0007071; layerDist = 0.01061.
            // So gap=0 is coplanar (uncertain), and gap=0.001/0.01 resolve to blue (outer) and stay uncertain (> 0.0007071).
            foreach (double gap in new[] { 0.0, 0.001, 0.01 })
            {
                foreach (bool blueFirst in new[] { false, true })
                {
                    var hi = new DMesh3(MeshComponents.VertexUVs);
                    var ids = new List<int>();
                    if (blueFirst)
                    {
                        AppendLayerQuad(hi, gap, otherDiag: true); ids.Add(1); ids.Add(1);
                        AppendLayerQuad(hi, 0.0, otherDiag: false); ids.Add(0); ids.Add(0);
                    }
                    else
                    {
                        AppendLayerQuad(hi, 0.0, otherDiag: false); ids.Add(0); ids.Add(0);
                        AppendLayerQuad(hi, gap, otherDiag: true); ids.Add(1); ids.Add(1);
                    }
                    var lo = new DMesh3(MeshComponents.VertexUVs);
                    AppendLayerQuad(lo, 0.0, otherDiag: false);

                    var b = new MeshAttributeBaker(hi, lo)
                    {
                        Channels = BakeChannels.BaseColor,
                        Width = 64, Height = 64, DilationPixels = 0,
                        SourceMaterials = mats,
                        HighPolyTriangleMaterialIds = ids.ToArray(),
                        Parallel = false
                    };
                    Assert.True(b.Compute(), b.Error);
                    Assert.Equal(0, b.CoveredTexelCount);
                    Assert.Equal(4096, b.UncertainTexelCount);
                    Assert.Equal(0, b.UnmatchedTexelCount);
                    if (gap > 0.0)
                    {
                        for (int i = 0; i < 4096; ++i)
                        {
                            Assert.True(b.BaseColor[4 * i + 2] > 0.9f, $"gap={gap} blueFirst={blueFirst} px={i}: expected blue outer layer");
                            Assert.True(b.BaseColor[4 * i] < 0.1f, $"gap={gap} blueFirst={blueFirst} px={i}: expected non-red outer layer");
                        }
                    }

                    // Reuse with Parallel = true must be bit-identical.
                    var ser = (float[])b.BaseColor.Clone();
                    var serUnc = (bool[])b.UncertainMask.Clone();
                    b.Parallel = true;
                    Assert.True(b.Compute(), b.Error);
                    Assert.Equal(ser, b.BaseColor);
                    Assert.Equal(serUnc, b.UncertainMask);
                }
            }

            // gap = 0.0005 (inside EffectiveCertainMatchDistance = 0.0007071): outer blue still wins,
            // and because it differs from the closest red hit it is marked uncertain (changes pre-registered #4733 rule).
            foreach (bool blueFirst in new[] { false, true })
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                var ids = new List<int>();
                if (blueFirst)
                {
                    AppendLayerQuad(hi, 0.0005, otherDiag: true); ids.Add(1); ids.Add(1);
                    AppendLayerQuad(hi, 0.0, otherDiag: false); ids.Add(0); ids.Add(0);
                }
                else
                {
                    AppendLayerQuad(hi, 0.0, otherDiag: false); ids.Add(0); ids.Add(0);
                    AppendLayerQuad(hi, 0.0005, otherDiag: true); ids.Add(1); ids.Add(1);
                }
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false);

                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 32, Height = 32, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = ids.ToArray()
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(0, b.CoveredTexelCount);
                Assert.Equal(1024, b.UncertainTexelCount);
                for (int i = 0; i < 1024; ++i)
                    Assert.True(b.BaseColor[4 * i + 2] > 0.9f && b.BaseColor[4 * i] < 0.1f);
            }

            // Scale invariance across 2^k scales (0.125 and 8.0) on gap = 0.0005.
            float[] refColor = null;
            bool[] refUnc = null;
            foreach (double sc in new[] { 0.125, 1.0, 8.0 })
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false, scale: sc);
                AppendLayerQuad(hi, 0.0005, otherDiag: true, scale: sc);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false, scale: sc);
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 16, Height = 16, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                if (refColor == null) { refColor = b.BaseColor; refUnc = b.UncertainMask; }
                else { Assert.Equal(refColor, b.BaseColor); Assert.Equal(refUnc, b.UncertainMask); }
            }

            // gap = 0.05 (beyond layerDist = 0.01061): distant layer is outside search distance; red stays certain.
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false);
                AppendLayerQuad(hi, 0.05, otherDiag: true);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false);
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 16, Height = 16, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(256, b.CoveredTexelCount);
                Assert.Equal(0, b.UncertainTexelCount);
                for (int i = 0; i < 256; ++i)
                    Assert.True(b.BaseColor[4 * i] > 0.9f && b.BaseColor[4 * i + 2] < 0.1f);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_SameColour_NoWarning()
        {
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) }
            };
            foreach (double gap in new[] { 0.0, 0.001 })
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false);
                AppendLayerQuad(hi, gap, otherDiag: true);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false);

                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 64, Height = 64, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(4096, b.CoveredTexelCount);
                Assert.Equal(0, b.UncertainTexelCount);
                Assert.Equal(0, b.UnmatchedTexelCount);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_SingleSurfaceColourBoundary_NoNewUncertain()
        {
            // One flat unit square split along x = y: triangle 0 is red, triangle 1 is blue.
            // At 64x64, all 64 diagonal texels sit directly on the shared edge.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 64, Height = 64, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 1 }
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(4096, b.CoveredTexelCount);
            Assert.Equal(0, b.UncertainTexelCount);
            Assert.Equal(0, b.UnmatchedTexelCount);

            // Check deep interior of both halves.
            int redIdx = 8 * 64 + 50;
            int blueIdx = 50 * 64 + 8;
            Assert.True(b.BaseColor[4 * redIdx] > 0.9f && b.BaseColor[4 * redIdx + 2] < 0.1f);
            Assert.True(b.BaseColor[4 * blueIdx + 2] > 0.9f && b.BaseColor[4 * blueIdx] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_ThinWallOppositeSides_AndSeparateSlats()
        {
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            // Part 1: thin wall with opposite-facing red (+Z) and blue (-Z) sides.
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.001, otherDiag: false, flip: false);
                AppendLayerQuad(hi, -0.001, otherDiag: true, flip: true);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.001, otherDiag: false, uMin: 0.0, uMax: 0.45, vMin: 0.0, vMax: 1.0, flip: false);
                AppendLayerQuad(lo, -0.001, otherDiag: true, uMin: 0.55, uMax: 1.0, vMin: 0.0, vMax: 1.0, flip: true);

                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 64, Height = 32, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(0, b.UncertainTexelCount);
                Assert.Equal(0, b.UnmatchedTexelCount);
                int frontIdx = 16 * 64 + 14;
                int backIdx = 16 * 64 + 50;
                Assert.True(b.BaseColor[4 * frontIdx] > 0.9f && b.BaseColor[4 * frontIdx + 2] < 0.1f);
                Assert.True(b.BaseColor[4 * backIdx + 2] > 0.9f && b.BaseColor[4 * backIdx] < 0.1f);
            }

            // Part 2: two separate closed slats separated by an air gap (0.004):
            // red slat [-0.002, 0.000], blue slat [0.004, 0.006] (its -Z bottom face lies strictly between 0 and 0.006).
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                var ids = new List<int>();
                static void AddBox(DMesh3 dst, List<int> triIds, double z0, double z1, int matId)
                {
                    var box = new TrivialBox3Generator
                    {
                        Box = new Box3d(new Vector3d(0.5, 0.5, 0.5 * (z0 + z1)), new Vector3d(0.5, 0.5, 0.5 * (z1 - z0)))
                    }.Generate().MakeDMesh();
                    var map = new Dictionary<int, int>();
                    foreach (int vid in box.VertexIndices())
                    {
                        Vector3d p = box.GetVertex(vid);
                        map[vid] = dst.AppendVertex(new NewVertexInfo(p) { bHaveUV = true, uv = new Vector2f((float)p.x, (float)p.y) });
                    }
                    foreach (int tid in box.TriangleIndices())
                    {
                        Index3i tr = box.GetTriangle(tid);
                        dst.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]);
                        triIds.Add(matId);
                    }
                }
                AddBox(hi, ids, -0.002, 0.0, 0);
                AddBox(hi, ids, 0.004, 0.006, 1);

                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false);
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 32, Height = 32, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = ids.ToArray()
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(1024, b.CoveredTexelCount);
                Assert.Equal(0, b.UncertainTexelCount);
                int center = 16 * 32 + 16;
                Assert.True(b.BaseColor[4 * center] > 0.9f && b.BaseColor[4 * center + 2] < 0.1f,
                    $"Expected red slat to stay protected by blue slat's back face, got ({b.BaseColor[4 * center]:F2},{b.BaseColor[4 * center + 1]:F2},{b.BaseColor[4 * center + 2]:F2})");
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingLayers_AlphaBlendAndMask()
        {
            // Case 1: semi-transparent Blend blue layer at z = 0.0004 over opaque red at z = 0 -> uncertain.
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false);
                AppendLayerQuad(hi, 0.0004, otherDiag: true);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false);
                var mats = new[]
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 0.5f), AlphaMode = PbrAlphaMode.Blend }
                };
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 32, Height = 32, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(0, b.CoveredTexelCount);
                Assert.Equal(1024, b.UncertainTexelCount);
                Assert.Equal(0, b.UnmatchedTexelCount);
            }

            // Case 2: cutout Mask blue layer with alpha = 0 (below cutoff 0.5) over opaque red -> ignored, red stays certain.
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false);
                AppendLayerQuad(hi, 0.0004, otherDiag: true);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, 0.0, otherDiag: false);
                var mats = new[]
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 0.0f), AlphaMode = PbrAlphaMode.Mask, AlphaCutoff = 0.5f }
                };
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 32, Height = 32, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(1024, b.CoveredTexelCount);
                Assert.Equal(0, b.UncertainTexelCount);
                Assert.True(b.BaseColor[4 * (16 * 32 + 16)] > 0.9f && b.BaseColor[4 * (16 * 32 + 16) + 2] < 0.1f);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_BothLayersPresentInLow_KeepsEachLayerCertain()
        {
            // Both opaque red (z = 0) and blue (z = 0.003) exist in BOTH source and lowWork.
            // Each low layer must keep its own source colour and stay certain without stealing the other layer.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.003, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false, uMin: 0.0, uMax: 0.45, vMin: 0.0, vMax: 1.0);
            AppendLayerQuad(lo, 0.003, otherDiag: true, uMin: 0.55, uMax: 1.0, vMin: 0.0, vMax: 1.0);

            foreach (var upperAlphaMode in new[] { PbrAlphaMode.Opaque, PbrAlphaMode.Blend })
            {
                float upperAlpha = upperAlphaMode == PbrAlphaMode.Blend ? 0.5f : 1.0f;
                var mats = new[]
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, upperAlpha), AlphaMode = upperAlphaMode }
                };
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 64, Height = 32, DilationPixels = 0,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(0, b.UncertainTexelCount);
                Assert.Equal(0, b.UnmatchedTexelCount);
                int lowIdx = 16 * 64 + 14;
                int upIdx = 16 * 64 + 50;
                Assert.True(b.CoverageMask[lowIdx]);
                Assert.True(b.CoverageMask[upIdx]);
                Assert.True(b.BaseColor[4 * lowIdx] > 0.9f && b.BaseColor[4 * lowIdx + 2] < 0.1f,
                    $"alphaMode={upperAlphaMode}: expected lower quad red, got ({b.BaseColor[4 * lowIdx]:F2},{b.BaseColor[4 * lowIdx + 1]:F2},{b.BaseColor[4 * lowIdx + 2]:F2})");
                Assert.True(b.BaseColor[4 * upIdx + 2] > 0.9f && b.BaseColor[4 * upIdx] < 0.1f,
                    $"alphaMode={upperAlphaMode}: expected upper quad blue, got ({b.BaseColor[4 * upIdx]:F2},{b.BaseColor[4 * upIdx + 1]:F2},{b.BaseColor[4 * upIdx + 2]:F2})");
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_TiltedFace_NeverCertainWrong()
        {
            // Review #1: red unit plane at z = 0, blue face leaning up from z = 0.0005
            // with normal 60 degrees from +Z (dot = 0.5 >= 0.25), height = 0.012.
            // Any texel where the tilted blue face wins over the closest red plane must be marked uncertain.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            double y0 = 0.5009;
            double dy = 0.012 / Math.Sqrt(3.0);
            double dz = 0.012;
            int a = hi.AppendVertex(new NewVertexInfo(new Vector3d(0.0, y0, 0.0005)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int b = hi.AppendVertex(new NewVertexInfo(new Vector3d(1.0, y0, 0.0005)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int c = hi.AppendVertex(new NewVertexInfo(new Vector3d(1.0, y0 + dy, 0.0005 + dz)) { bHaveUV = true, uv = new Vector2f(1, 1) });
            int d = hi.AppendVertex(new NewVertexInfo(new Vector3d(0.0, y0 + dy, 0.0005 + dz)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            hi.AppendTriangle(a, b, c);
            hi.AppendTriangle(a, c, d);
            // Sanity: tilted face normal has dot ~0.5 with +Z.
            Vector3d tn = (hi.GetVertex(b) - hi.GetVertex(a)).Cross(hi.GetVertex(c) - hi.GetVertex(a)).Normalized;
            Assert.InRange(tn.Dot(Vector3d.AxisZ), 0.49, 0.51);

            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var baker = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 512, Height = 512, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(baker.Compute(), baker.Error);
            int blueCertain = 0;
            int blueUncertain = 0;
            for (int i = 0; i < 512 * 512; ++i)
            {
                bool isBlue = baker.BaseColor[4 * i + 2] > 0.5f && baker.BaseColor[4 * i] < 0.5f;
                if (isBlue)
                {
                    if (baker.CoverageMask[i]) blueCertain++;
                    if (baker.UncertainMask[i]) blueUncertain++;
                }
            }
            Assert.True(blueUncertain > 0, "Expected tilted blue face at dot=0.5 to be seen and marked uncertain (also kills 0.9 grazing threshold).");
            Assert.Equal(0, blueCertain);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_InsideOut_NeverCertainWrong()
        {
            // Review #2: two layers (red at z = 0, blue at z = 0.001 / 0.005), all windings reversed (-Z normals),
            // low mesh = outer layer (blue), MaxRayDistance = 0.05. Must never mark red (hidden layer) certain.
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            foreach (double gap in new[] { 0.001, 0.005 })
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false, flip: true);
                AppendLayerQuad(hi, gap, otherDiag: true, flip: true);
                var lo = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(lo, gap, otherDiag: true, flip: true);

                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 32, Height = 32, DilationPixels = 0,
                    MaxRayDistance = 0.05,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                };
                Assert.True(b.Compute(), b.Error);
                int wrongCertain = 0;
                for (int i = 0; i < 1024; ++i)
                    if (b.CoverageMask[i] && b.BaseColor[4 * i] > 0.5f && b.BaseColor[4 * i + 2] < 0.5f)
                        wrongCertain++;
                Assert.Equal(0, wrongCertain);
                Assert.Equal(1024, b.UncertainTexelCount);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_InvisibleClosestHit_MarkedUncertain()
        {
            // Review #3: red opaque base, blue Mask/Blend layer with alpha = 0.
            // Both coplanar (gap = 0, invisible layer appended second) and deterministic closest (lo and invisible layer at z = 0.0002, red at z = 0).
            foreach (var mode in new[] { PbrAlphaMode.Mask, PbrAlphaMode.Blend })
            {
                foreach (double invZ in new[] { 0.0, 0.0002 })
                {
                    var hi = new DMesh3(MeshComponents.VertexUVs);
                    AppendLayerQuad(hi, 0.0, otherDiag: false);
                    AppendLayerQuad(hi, invZ, otherDiag: true);
                    var lo = new DMesh3(MeshComponents.VertexUVs);
                    AppendLayerQuad(lo, invZ, otherDiag: invZ > 0.0);

                    var mats = new[]
                    {
                        new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                        new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 0.0f), AlphaMode = mode, AlphaCutoff = 0.5f }
                    };
                    var b = new MeshAttributeBaker(hi, lo)
                    {
                        Channels = BakeChannels.BaseColor,
                        Width = 32, Height = 32, DilationPixels = 0,
                        SourceMaterials = mats,
                        HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
                    };
                    Assert.True(b.Compute(), b.Error);
                    if (invZ > 0.0)
                        Assert.Equal(1024, b.UncertainTexelCount);
                    else
                        Assert.True(b.UncertainTexelCount > 0, $"mode={mode} invZ={invZ}: expected invisible closest hit to flag texels uncertain");
                    int invCertain = 0;
                    for (int i = 0; i < 1024; ++i)
                        if (b.CoverageMask[i] && b.BaseColor[4 * i + 2] > 0.5f && b.BaseColor[4 * i] < 0.5f)
                            invCertain++;
                    Assert.Equal(0, invCertain);
                }
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_SingleTexturedMaterial()
        {
            // Mutant: skipping overlap check when SourceMaterials.Count == 1 even if textured.
            var tex = new BakeTexture(2, 1, new byte[] { 255, 0, 0, 255, 0, 0, 255, 255 }, TextureWrapMode.ClampToEdge, TextureWrapMode.ClampToEdge, isSrgb: true);
            var mats = new[] { new BakeMaterial { BaseColorTexture = tex } };

            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false, uMin: 0.0, uMax: 0.25);   // samples pure red pixel 0
            AppendLayerQuad(hi, 0.001, otherDiag: true, uMin: 0.75, uMax: 1.0);  // samples pure blue pixel 1
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);

            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(0, b.CoveredTexelCount);
            Assert.Equal(1024, b.UncertainTexelCount);
            for (int i = 0; i < 1024; ++i)
                Assert.True(b.BaseColor[4 * i + 2] > 0.9f && b.BaseColor[4 * i] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_BlendAlphaZeroSkipped()
        {
            // Mutant: removing Blend alpha <= 0.01 invisible skip.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.0004, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 0.0f), AlphaMode = PbrAlphaMode.Blend }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(1024, b.CoveredTexelCount);
            Assert.Equal(0, b.UncertainTexelCount);
            for (int i = 0; i < 1024; ++i)
                Assert.True(b.BaseColor[4 * i] > 0.9f && b.BaseColor[4 * i + 2] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_MetallicRoughnessCompared()
        {
            // Mutant: removing MetallicRoughness comparison in PbrValuesDiffer.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.001, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);

            var diffMats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), RoughnessFactor = 0.2f, MetallicFactor = 0.0f },
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), RoughnessFactor = 0.9f, MetallicFactor = 1.0f }
            };
            var bDiff = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.MetallicRoughness,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = diffMats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(bDiff.Compute(), bDiff.Error);
            Assert.Equal(0, bDiff.CoveredTexelCount);
            Assert.Equal(1024, bDiff.UncertainTexelCount);
            Assert.InRange(bDiff.MetallicRoughness[0], 0.89f, 0.91f);
            Assert.InRange(bDiff.MetallicRoughness[1], 0.99f, 1.01f);

            var sameMats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), RoughnessFactor = 0.4f, MetallicFactor = 0.5f },
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), RoughnessFactor = 0.4f, MetallicFactor = 0.5f }
            };
            var bSame = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.MetallicRoughness,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = sameMats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(bSame.Compute(), bSame.Error);
            Assert.Equal(1024, bSame.CoveredTexelCount);
            Assert.Equal(0, bSame.UncertainTexelCount);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_EmissiveCompared()
        {
            // Mutant: removing Emissive comparison in PbrValuesDiffer.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.001, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);

            var diffMats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), EmissiveFactor = new Vector3f(0, 0, 0) },
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), EmissiveFactor = new Vector3f(1, 0, 0) }
            };
            var bDiff = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.Emissive,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = diffMats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(bDiff.Compute(), bDiff.Error);
            Assert.Equal(0, bDiff.CoveredTexelCount);
            Assert.Equal(1024, bDiff.UncertainTexelCount);
            Assert.True(bDiff.Emissive[0] > 0.9f && bDiff.Emissive[1] < 0.1f && bDiff.Emissive[2] < 0.1f);

            var sameMats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), EmissiveFactor = new Vector3f(0.2f, 0.3f, 0.4f) },
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 1, 1, 1), EmissiveFactor = new Vector3f(0.2f, 0.3f, 0.4f) }
            };
            var bSame = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.Emissive,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = sameMats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(bSame.Compute(), bSame.Error);
            Assert.Equal(1024, bSame.CoveredTexelCount);
            Assert.Equal(0, bSame.UncertainTexelCount);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_ColorToleranceThreshold()
        {
            // Mutant: loosening LayerColorTolerance from 2/255 to 20/255.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.0, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);

            // 10/255 sRGB difference (128 vs 138) must be uncertain.
            var mats10 = new[]
            {
                new BakeMaterial { BaseColorTexture = new BakeTexture(1, 1, new byte[] { 128, 0, 0, 255 }, isSrgb: true) },
                new BakeMaterial { BaseColorTexture = new BakeTexture(1, 1, new byte[] { 138, 0, 0, 255 }, isSrgb: true) }
            };
            var b10 = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats10,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(b10.Compute(), b10.Error);
            Assert.Equal(0, b10.CoveredTexelCount);
            Assert.Equal(1024, b10.UncertainTexelCount);

            // 1/255 sRGB difference (128 vs 129) must remain certain.
            var mats1 = new[]
            {
                new BakeMaterial { BaseColorTexture = new BakeTexture(1, 1, new byte[] { 128, 0, 0, 255 }, isSrgb: true) },
                new BakeMaterial { BaseColorTexture = new BakeTexture(1, 1, new byte[] { 129, 0, 0, 255 }, isSrgb: true) }
            };
            var b1 = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats1,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(b1.Compute(), b1.Error);
            Assert.Equal(1024, b1.CoveredTexelCount);
            Assert.Equal(0, b1.UncertainTexelCount);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_MaxRayDistanceCapsSearch()
        {
            // Mutant: ignoring MaxRayDistance cap on layerDistLocal.
            // Default layerDistLocal is 0.015 * 0.7071 = 0.01061, which would reach gap = 0.008.
            // Setting MaxRayDistance = 0.004 must exclude the blue layer so red stays certain.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.008, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                MaxRayDistance = 0.004,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(1024, b.CoveredTexelCount);
            Assert.Equal(0, b.UncertainTexelCount);
            for (int i = 0; i < 1024; ++i)
                Assert.True(b.BaseColor[4 * i] > 0.9f && b.BaseColor[4 * i + 2] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_OwnershipRadiusHalfGap()
        {
            // Mutant: widening ownership radius from 0.5 * gap to 2.0 * gap.
            // Source: red at z = 0, blue at z = 0.003 (gap = 0.003, halfGap = 0.0015).
            // Low: quad at z = 0 (u in [0, 0.45]) plus second same-facing quad at z = -0.002 (u in [0.55, 1.0]).
            // |-0.002 - 0.003| = 0.005 is > 0.5*gap (0.0015) and < 2.0*gap (0.006).
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            AppendLayerQuad(hi, 0.003, otherDiag: true);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false, uMin: 0.0, uMax: 0.45, vMin: 0.0, vMax: 1.0);
            AppendLayerQuad(lo, -0.002, otherDiag: true, uMin: 0.55, uMax: 1.0, vMin: 0.0, vMax: 1.0);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 64, Height = 32, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(b.Compute(), b.Error);
            int idx = 16 * 64 + 14; // interior of z = 0 quad
            Assert.True(b.UncertainMask[idx], "Expected z=0 quad to remain uncertain (blue at 0.003 is not owned by low quad at -0.002).");
            Assert.True(b.BaseColor[4 * idx + 2] > 0.9f && b.BaseColor[4 * idx] < 0.1f,
                $"Expected outer blue colour on z=0 quad, got ({b.BaseColor[4 * idx]:F2},{b.BaseColor[4 * idx + 1]:F2},{b.BaseColor[4 * idx + 2]:F2})");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_CustomBarycentricsUsed()
        {
            // Mutant: dropping customBary and falling back to closest-point barycentrics on outer.Tid.
            // Flat red base at z = 0, tilted 45-degree outer quad spanning y in [0.2, 0.208], z in [0.002, 0.010].
            // At texel (64, 52) (x = 64.5/256 = 0.25195, y = 52.5/256 = 0.20508), pLow lies above diagonal a->c
            // (y_diag = 0.20202) in tri (a,c,d). Normal-line hit has v = 0.635 (fy = 9.66, blue),
            // whereas closest point on tri (a,c,d) clamps to diagonal v = 0.252 (fy = 3.53, green).
            var rgba = new byte[16 * 4];
            for (int r = 0; r < 16; ++r)
            {
                bool blue = r >= 8;
                rgba[4 * r] = 0;
                rgba[4 * r + 1] = blue ? (byte)0 : (byte)255;
                rgba[4 * r + 2] = blue ? (byte)255 : (byte)0;
                rgba[4 * r + 3] = 255;
            }
            var ramp = new BakeTexture(1, 16, rgba, TextureWrapMode.ClampToEdge, TextureWrapMode.ClampToEdge, isSrgb: true);

            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            int a = hi.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 0.200, 0.002)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int bv = hi.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.200, 0.002)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int c = hi.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.208, 0.010)) { bHaveUV = true, uv = new Vector2f(1, 1) });
            int d = hi.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 0.208, 0.010)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            hi.AppendTriangle(a, bv, c);
            hi.AppendTriangle(a, c, d);

            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorTexture = ramp }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 256, Height = 256, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1 }
            };
            Assert.True(b.Compute(), b.Error);
            int idx = 52 * 256 + 64;
            Assert.True(b.UncertainMask[idx], "Expected tilted outer quad texel to be marked uncertain.");
            Assert.True(b.BaseColor[4 * idx + 2] > 0.8f && b.BaseColor[4 * idx + 1] < 0.1f,
                $"Expected normal-line blue hit (customBary), got ({b.BaseColor[4 * idx]:F2},{b.BaseColor[4 * idx + 1]:F2},{b.BaseColor[4 * idx + 2]:F2})");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_AnchorFallbackOffNormalLine()
        {
            // Mutant: removing fallback anchor search when closest triangle (pbrHitTid) is off the normal line.
            // At texel (32, 32) (x = 32.5/64 = 0.5078125), closest tri is red at x <= 0.5075 (off the line, dist 0.0003125).
            // Along normal line: green (+Z) at -0.005, back-face (-Z) at -0.0025, blue (+Z) at +0.006.
            // With fallback, sAnchor = -0.005 so back-face at -0.0025 blocks blue -> texel stays certain red.
            // Without fallback, sAnchor = 0 so back-face does NOT block blue -> uncertain blue.
            static void AppendSubQuad(DMesh3 m, double x0, double x1, double z, bool flip)
            {
                int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, 0, z)) { bHaveUV = true, uv = new Vector2f(0, 0) });
                int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, 0, z)) { bHaveUV = true, uv = new Vector2f(1, 0) });
                int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, 1, z)) { bHaveUV = true, uv = new Vector2f(1, 1) });
                int v3 = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, 1, z)) { bHaveUV = true, uv = new Vector2f(0, 1) });
                if (!flip) { m.AppendTriangle(v0, v1, v2); m.AppendTriangle(v0, v2, v3); }
                else { m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2); }
            }

            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendSubQuad(hi, 0.0, 0.5075, 0.0, flip: false);        // red, mat 0
            AppendSubQuad(hi, 0.5075, 1.0, -0.005, flip: false);     // green, mat 1
            AppendSubQuad(hi, 0.5075, 1.0, -0.0025, flip: true);     // back-face, mat 1
            AppendSubQuad(hi, 0.5075, 1.0, 0.006, flip: false);      // blue, mat 2

            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 1, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 64, Height = 64, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1, 1, 1, 2, 2 }
            };
            Assert.True(b.Compute(), b.Error);
            int idx = 32 * 64 + 32;
            Assert.True(b.CoverageMask[idx], "Expected off-line anchor texel to remain certain red.");
            Assert.False(b.UncertainMask[idx], "Expected back-face between fallback anchor (-0.005) and outer blue (+0.006) to block blue.");
            Assert.True(b.BaseColor[4 * idx] > 0.9f && b.BaseColor[4 * idx + 2] < 0.1f,
                $"Expected red anchor colour, got ({b.BaseColor[4 * idx]:F2},{b.BaseColor[4 * idx + 1]:F2},{b.BaseColor[4 * idx + 2]:F2})");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_BackFaceLowerBound()
        {
            // Mutant: removing lower bound (sBack > sAnchor + coplanarEps) in back-face guard.
            // A back-face behind sAnchor (z = -0.002) must NOT block the outer front layer at z = +0.005.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(hi, 0.0, otherDiag: false, flip: false);   // red, mat 0
            AppendLayerQuad(hi, 0.005, otherDiag: true, flip: false);  // blue, mat 1
            AppendLayerQuad(hi, -0.002, otherDiag: false, flip: true); // back-face behind red, mat 0

            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1, 0, 0 }
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(0, b.CoveredTexelCount);
            Assert.Equal(1024, b.UncertainTexelCount);
            for (int i = 0; i < 1024; ++i)
                Assert.True(b.BaseColor[4 * i + 2] > 0.9f && b.BaseColor[4 * i] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_ManyStackedLayers()
        {
            // 36 stacked quads (72 source triangles) within layerDistLocal: the outer one wins, Parallel==Serial.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            var ids = new List<int>();
            AppendLayerQuad(hi, 0.0, otherDiag: false);
            ids.Add(0); ids.Add(0);
            for (int k = 1; k <= 34; ++k)
            {
                AppendLayerQuad(hi, 0.0001 * k, otherDiag: (k & 1) != 0);
                ids.Add(0); ids.Add(0);
            }
            AppendLayerQuad(hi, 0.005, otherDiag: true);
            ids.Add(1); ids.Add(1);

            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = ids.ToArray(),
                Parallel = false
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(0, b.CoveredTexelCount);
            Assert.Equal(1024, b.UncertainTexelCount);
            for (int i = 0; i < 1024; ++i)
                Assert.True(b.BaseColor[4 * i + 2] > 0.9f && b.BaseColor[4 * i] < 0.1f);

            var serColor = (float[])b.BaseColor.Clone();
            var serUnc = (bool[])b.UncertainMask.Clone();
            var serCov = (bool[])b.CoverageMask.Clone();
            b.Parallel = true;
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(serColor, b.BaseColor);
            Assert.Equal(serUnc, b.UncertainMask);
            Assert.Equal(serCov, b.CoverageMask);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_TwoTrianglesExact()
        {
            // The smallest overlap: exactly 2 same-facing source triangles.
            var hi = new DMesh3(MeshComponents.VertexUVs);
            int r0 = hi.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int r1 = hi.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int r2 = hi.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            hi.AppendTriangle(r0, r1, r2);
            int b0 = hi.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0.001)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int b1 = hi.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0.001)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int b2 = hi.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0.001)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            hi.AppendTriangle(b0, b1, b2);

            var lo = new DMesh3(MeshComponents.VertexUVs);
            int l0 = lo.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0)) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int l1 = lo.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int l2 = lo.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0)) { bHaveUV = true, uv = new Vector2f(0, 1) });
            lo.AppendTriangle(l0, l1, l2);

            var mats = new[]
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 32, Height = 32, DilationPixels = 0,
                SourceMaterials = mats,
                HighPolyTriangleMaterialIds = new[] { 0, 1 }
            };
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(0, b.CoveredTexelCount);
            Assert.True(b.UncertainTexelCount > 400);
            int idx = 4 * 32 + 4;
            Assert.True(b.UncertainMask[idx]);
            Assert.True(b.BaseColor[4 * idx + 2] > 0.9f && b.BaseColor[4 * idx] < 0.1f);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_HiddenLayer_DoesNotMoveSample()
        {
            // Striped plane on top, blue plane 0.008 below it, low mesh zigzagging through the striped plane.
            // The striped plane is both the closest and the outer layer: the sample stays at the closest point.
            var rgba = new byte[64 * 4];
            for (int x = 0; x < 64; ++x)
            {
                rgba[4 * x + ((x & 1) == 0 ? 0 : 1)] = 255;
                rgba[4 * x + 3] = 255;
            }
            var mats = new[]
            {
                new BakeMaterial { BaseColorTexture = new BakeTexture(64, 1, rgba) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            var lo = new DMesh3(MeshComponents.VertexUVs);
            const int strips = 96;
            for (int i = 0; i <= strips; ++i)
            {
                double x = (double)i / strips;
                double z = (i & 1) == 0 ? -0.003 : 0.003;
                for (int k = 0; k < 2; ++k)
                    lo.AppendVertex(new NewVertexInfo(new Vector3d(x, k, z)) { bHaveUV = true, uv = new Vector2f((float)x, k) });
            }
            for (int i = 0; i < strips; ++i)
            {
                lo.AppendTriangle(2 * i, 2 * i + 2, 2 * i + 3);
                lo.AppendTriangle(2 * i, 2 * i + 3, 2 * i + 1);
            }

            MeshAttributeBaker Bake(bool withHidden)
            {
                var hi = new DMesh3(MeshComponents.VertexUVs);
                AppendLayerQuad(hi, 0.0, otherDiag: false);
                if (withHidden)
                    AppendLayerQuad(hi, -0.008, otherDiag: true);
                var b = new MeshAttributeBaker(hi, lo)
                {
                    Channels = BakeChannels.BaseColor,
                    Width = 1024, Height = 16, DilationPixels = 0,
                    MaxRayDistance = 0.05,
                    SourceMaterials = mats,
                    HighPolyTriangleMaterialIds = withHidden ? new[] { 0, 0, 1, 1 } : new[] { 0, 0 }
                };
                Assert.True(b.Compute(), b.Error);
                return b;
            }

            MeshAttributeBaker alone = Bake(withHidden: false);
            MeshAttributeBaker both = Bake(withHidden: true);
            Assert.True(both.CoveredTexelCount > 8000);
            for (int i = 0; i < 1024 * 16; ++i)
            {
                if (!both.CoverageMask[i])
                    continue;
                for (int c = 0; c < 4; ++c)
                    Assert.Equal(alone.BaseColor[4 * i + c], both.BaseColor[4 * i + c]);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_OverlappingSourceLayers_ClosestHitOffNormalLine_MarkedUncertain()
        {
            // Texel (32, 32) lies at x = 0.5078125. The closest triangle is red (x <= 0.5075, distance 0.0003125),
            // which the normal line misses; on the line lie green (z = -0.0005) and blue (z = +0.0005).
            // The outer blue is taken although it was never compared with the closest hit, so it is not certain.
            static void AppendStrip(DMesh3 m, double x0, double x1, double z)
            {
                int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, 0, z)) { bHaveUV = true, uv = new Vector2f(0, 0) });
                int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, 0, z)) { bHaveUV = true, uv = new Vector2f(1, 0) });
                int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, 1, z)) { bHaveUV = true, uv = new Vector2f(1, 1) });
                int v3 = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, 1, z)) { bHaveUV = true, uv = new Vector2f(0, 1) });
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
            }

            var hi = new DMesh3(MeshComponents.VertexUVs);
            AppendStrip(hi, 0.0, 0.5075, 0.0);
            AppendStrip(hi, 0.5075, 1.0, -0.0005);
            AppendStrip(hi, 0.5075, 1.0, 0.0005);
            var lo = new DMesh3(MeshComponents.VertexUVs);
            AppendLayerQuad(lo, 0.0, otherDiag: false);
            var b = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 64, Height = 64, DilationPixels = 0,
                SourceMaterials = new[]
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 1, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
                },
                HighPolyTriangleMaterialIds = new[] { 0, 0, 1, 1, 2, 2 }
            };
            Assert.True(b.Compute(), b.Error);
            int idx = 32 * 64 + 32;
            Assert.True(b.BaseColor[4 * idx + 2] > 0.9f, "Expected the outer blue layer.");
            Assert.True(b.UncertainMask[idx], "Expected a texel whose closest hit is off the normal line to be uncertain.");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_ExactUntouchedIslandsAndMovedBulk_MatchesWithoutHoles()
        {
            // Mirrors row 608: >80% of triangles by count are exact untouched tiny islands (cntQ75 == 0),
            // while >90% of surface area moved smoothly within [0.0005, 0.005]*diag.
            // Regime 1 returns ~0.00045*diag and misses the moved bulk; areaBulkMoved opens Regime 2
            // while keeping EffectiveCertainMatchDistance at the tight count-only limit.
            DMesh3 src = new DMesh3();
            src.EnableVertexNormals(Vector3f.AxisZ);
            src.EnableVertexUVs(Vector2f.Zero);
            int sv0 = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
            int sv1 = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
            int sv2 = src.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
            int sv3 = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
            src.AppendTriangle(sv0, sv1, sv2);
            src.AppendTriangle(sv0, sv2, sv3);
            double diag = src.CachedBounds.DiagonalLength;
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };

            static void AppendQuad(DMesh3 m, double x0, double y0, double x1, double y1, double z, double u0, double v0, double u1, double v1)
            {
                int a = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y0, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u0, (float)v0)));
                int b = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y0, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u1, (float)v0)));
                int c = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y1, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u1, (float)v1)));
                int d = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y1, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)u0, (float)v1)));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }

            DMesh3 low = new DMesh3();
            low.EnableVertexNormals(Vector3f.AxisZ);
            low.EnableVertexUVs(Vector2f.Zero);
            for (int i = 0; i < 48; ++i)
            {
                double x = 0.02 + (i % 12) * 0.015;
                double y = 0.02 + (i / 12) * 0.015;
                AppendQuad(low, x, y, x + 0.01, y + 0.01, 0.0, x, y, x + 0.01, y + 0.01);
            }
            AppendQuad(low, 0.2, 0.0, 1.0, 1.0, 0.005 * diag, 0.2, 0.0, 1.0, 1.0);

            var baker = new MeshAttributeBaker(src, low)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.UnmatchedTexelCount);
            Assert.True(baker.EffectiveMaxMatchDistance > 0.005 * diag, $"Expected widened autoDist > 0.005*diag, got {baker.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.True(baker.EffectiveCertainMatchDistance < 0.002 * diag, $"Expected tight certain limit < 0.002*diag, got {baker.EffectiveCertainMatchDistance / diag:G4}*diag");
            Assert.True(baker.UncertainTexelCount > 2000, $"Expected moved bulk flagged uncertain, got {baker.UncertainTexelCount}");
            int bulkIdx = 32 * 64 + 40;
            Assert.True(baker.UncertainMask[bulkIdx]);
            Assert.False(baker.UnmatchedMask[bulkIdx]);
            Assert.Equal(1.0f, baker.BaseColor[4 * bulkIdx], 3);
            Assert.Equal(1.0f, baker.BaseColor[4 * bulkIdx + 3], 3);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_SubdividedThinWallCutout_BackFaceFilterBlocksBleed()
        {
            static void AppendQuadRect(DMesh3 m, List<int> triMats, int matId, Vector3f nrm, double x0, double y0, double x1, double y1, double z, double u0, double v0, double u1, double v1)
            {
                int a = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y0, z), nrm, Vector3f.One, new Vector2f((float)u0, (float)v0)));
                int b = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y0, z), nrm, Vector3f.One, new Vector2f((float)u1, (float)v0)));
                int c = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y1, z), nrm, Vector3f.One, new Vector2f((float)u1, (float)v1)));
                int d = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y1, z), nrm, Vector3f.One, new Vector2f((float)u0, (float)v1)));
                if (nrm.z >= 0)
                {
                    m.AppendTriangle(a, b, c); triMats.Add(matId);
                    m.AppendTriangle(a, c, d); triMats.Add(matId);
                }
                else
                {
                    m.AppendTriangle(a, c, b); triMats.Add(matId);
                    m.AppendTriangle(a, d, c); triMats.Add(matId);
                }
            }

            double diag = Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var rbMats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            // 10x10 subdivided thin walls where ~10% of front-wall centroids land inside a missing cutout
            // strip [0.4, 0.5] x [0, 1] and hit the opposite-facing blue back wall (kills M4: disabling filterBackFacing).
            foreach (double thick in new[] { 0.004, 0.002, 0.001 })
            {
                DMesh3 hi = new DMesh3();
                hi.EnableVertexNormals(Vector3f.AxisZ);
                hi.EnableVertexUVs(Vector2f.Zero);
                var triMats = new List<int>();
                double zFront = 0.5 * thick * diag;
                double zBack = -0.5 * thick * diag;
                AppendQuadRect(hi, triMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.4, 1.0, zFront, 0, 0, 1, 1);
                AppendQuadRect(hi, triMats, 0, Vector3f.AxisZ, 0.5, 0.0, 1.0, 1.0, zFront, 0, 0, 1, 1);
                AppendQuadRect(hi, triMats, 1, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, zBack, 0, 0, 1, 1);

                DMesh3 lo = new DMesh3();
                lo.EnableVertexNormals(Vector3f.AxisZ);
                lo.EnableVertexUVs(Vector2f.Zero);
                for (int iy = 0; iy < 10; ++iy)
                {
                    for (int ix = 0; ix < 10; ++ix)
                    {
                        double x0 = ix / 10.0, x1 = (ix + 1) / 10.0;
                        double y0 = iy / 10.0, y1 = (iy + 1) / 10.0;
                        AppendQuadRect(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, zFront + 0.0003 * diag, 0.48 * x0, y0, 0.48 * x1, y1);
                    }
                }
                AppendQuadRect(lo, unusedMats, 0, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, zBack, 0.52, 0.0, 1.0, 1.0);

                var baker = new MeshAttributeBaker(hi, lo)
                {
                    Width = 64, Height = 64, DilationPixels = 0,
                    Channels = BakeChannels.BaseColor,
                    SourceMaterials = rbMats,
                    HighPolyTriangleMaterialIds = triMats.ToArray()
                };
                Assert.True(baker.Compute(), baker.Error);
                int certainWrongBlue = 0;
                for (int y = 0; y < 64; ++y)
                    for (int x = 0; x < 31; ++x)
                    {
                        int i = y * 64 + x;
                        if (baker.RasterizedMask[i] && !baker.UnmatchedMask[i] && !baker.UncertainMask[i] && baker.BaseColor[4 * i + 2] > 0.5f)
                            certainWrongBlue++;
                    }
                Assert.True(baker.EffectiveCertainMatchDistance < thick * diag, $"Expected subdivided thin-wall ({thick:G4}*diag) certainDist < {thick:G4}*diag, got {baker.EffectiveCertainMatchDistance / diag:G4}*diag");
                Assert.Equal(0, certainWrongBlue);
            }

            // Inverted single-sided source (all hits opposite-facing): filterBackFacing must stay off so
            // the shifted low mesh still matches cleanly.
            DMesh3 invHi = new DMesh3();
            invHi.EnableVertexNormals(-Vector3f.AxisZ);
            invHi.EnableVertexUVs(Vector2f.Zero);
            AppendQuadRect(invHi, unusedMats, 0, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0);

            DMesh3 invLo = new DMesh3();
            invLo.EnableVertexNormals(Vector3f.AxisZ);
            invLo.EnableVertexUVs(Vector2f.Zero);
            AppendQuadRect(invLo, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.003 * diag, 0.0, 0.0, 1.0, 1.0);

            var invBaker = new MeshAttributeBaker(invHi, invLo)
            {
                Width = 32, Height = 32, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(0, 1, 0, 1) } }
            };
            Assert.True(invBaker.Compute(), invBaker.Error);
            Assert.Equal(0, invBaker.UnmatchedTexelCount);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_ThinWallAndNarrowGap_NoWrongSideCrossOver()
        {
            static void AppendQuadRect(DMesh3 m, List<int> triMats, int matId, Vector3f nrm, double x0, double y0, double x1, double y1, double z, double u0, double v0, double u1, double v1)
            {
                int a = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y0, z), nrm, Vector3f.One, new Vector2f((float)u0, (float)v0)));
                int b = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y0, z), nrm, Vector3f.One, new Vector2f((float)u1, (float)v0)));
                int c = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y1, z), nrm, Vector3f.One, new Vector2f((float)u1, (float)v1)));
                int d = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y1, z), nrm, Vector3f.One, new Vector2f((float)u0, (float)v1)));
                if (nrm.z >= 0)
                {
                    m.AppendTriangle(a, b, c); triMats.Add(matId);
                    m.AppendTriangle(a, c, d); triMats.Add(matId);
                }
                else
                {
                    m.AppendTriangle(a, c, b); triMats.Add(matId);
                    m.AppendTriangle(a, d, c); triMats.Add(matId);
                }
            }

            double diag = Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var rbMats = new List<BakeMaterial>
            {
                new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
            };

            // (a) Thin walls (0.004, 0.002, and 0.001*diag thick): red front (+Z) with a hole at [0.4, 0.6]^2,
            // solid blue back (-Z). Slightly shifted low front (+0.0003*diag) must keep autoDist below each wall
            // thickness so 0 front-wall texels take blue from the wrong side (0.001*diag kills M5: 2e-3 floor).
            int holeIdx = 32 * 64 + 15; // (x~0.5, y~0.5) on front wall UV chart
            foreach (double thick in new[] { 0.004, 0.002, 0.001 })
            {
                DMesh3 wallHi = new DMesh3();
                wallHi.EnableVertexNormals(Vector3f.AxisZ);
                wallHi.EnableVertexUVs(Vector2f.Zero);
                var wallTriMats = new List<int>();
                double zFront = 0.5 * thick * diag;
                double zBack = -0.5 * thick * diag;
                AppendQuadRect(wallHi, wallTriMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.4, 1.0, zFront, 0, 0, 1, 1);
                AppendQuadRect(wallHi, wallTriMats, 0, Vector3f.AxisZ, 0.6, 0.0, 1.0, 1.0, zFront, 0, 0, 1, 1);
                AppendQuadRect(wallHi, wallTriMats, 0, Vector3f.AxisZ, 0.4, 0.0, 0.6, 0.4, zFront, 0, 0, 1, 1);
                AppendQuadRect(wallHi, wallTriMats, 0, Vector3f.AxisZ, 0.4, 0.6, 0.6, 1.0, zFront, 0, 0, 1, 1);
                AppendQuadRect(wallHi, wallTriMats, 1, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, zBack, 0, 0, 1, 1);

                DMesh3 wallLo = new DMesh3();
                wallLo.EnableVertexNormals(Vector3f.AxisZ);
                wallLo.EnableVertexUVs(Vector2f.Zero);
                AppendQuadRect(wallLo, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, zFront + 0.0003 * diag, 0.0, 0.0, 0.48, 1.0);
                AppendQuadRect(wallLo, unusedMats, 0, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, zBack, 0.52, 0.0, 1.0, 1.0);

                var wallAuto = new MeshAttributeBaker(wallHi, wallLo)
                {
                    Width = 64, Height = 64, DilationPixels = 0,
                    Channels = BakeChannels.BaseColor,
                    SourceMaterials = rbMats,
                    HighPolyTriangleMaterialIds = wallTriMats.ToArray()
                };
                Assert.True(wallAuto.Compute(), wallAuto.Error);
                int certainWrongBlue = 0;
                for (int y = 0; y < 64; ++y)
                    for (int x = 0; x < 31; ++x)
                    {
                        int i = y * 64 + x;
                        if (wallAuto.RasterizedMask[i] && !wallAuto.UnmatchedMask[i] && !wallAuto.UncertainMask[i] && wallAuto.BaseColor[4 * i + 2] > 0.5f)
                            certainWrongBlue++;
                    }
                Assert.True(wallAuto.EffectiveCertainMatchDistance < thick * diag, $"Expected thin-wall ({thick:G4}*diag) certainDist < {thick:G4}*diag, got {wallAuto.EffectiveCertainMatchDistance / diag:G4}*diag");
                Assert.Equal(0, certainWrongBlue);
                Assert.False(wallAuto.CoverageMask[holeIdx], $"Front wall cutout ({thick:G4}*diag) must never be certain when grabbing the blue back side.");

                if (thick == 0.004)
                {
                    var wallFixed2Pct = new MeshAttributeBaker(wallHi, wallLo)
                    {
                        Width = 64, Height = 64, DilationPixels = 0,
                        MaxRayDistance = 0.02 * diag,
                        Channels = BakeChannels.BaseColor,
                        SourceMaterials = rbMats,
                        HighPolyTriangleMaterialIds = wallTriMats.ToArray()
                    };
                    Assert.True(wallFixed2Pct.Compute(), wallFixed2Pct.Error);
                    Assert.False(wallFixed2Pct.UnmatchedMask[holeIdx]);
                    Assert.True(wallFixed2Pct.BaseColor[4 * holeIdx + 2] > 0.9f, "Fixed 2% distance should cross-contaminate the thin wall.");
                }
            }

            // (b) Narrow gap (0.006*diag) between two same-facing sheets (red at z=0 with cutout, green at z=0.006*diag).
            DMesh3 gapHi = new DMesh3();
            gapHi.EnableVertexNormals(Vector3f.AxisZ);
            gapHi.EnableVertexUVs(Vector2f.Zero);
            var gapTriMats = new List<int>();
            AppendQuadRect(gapHi, gapTriMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.4, 1.0, 0.0, 0, 0, 1, 1);
            AppendQuadRect(gapHi, gapTriMats, 0, Vector3f.AxisZ, 0.6, 0.0, 1.0, 1.0, 0.0, 0, 0, 1, 1);
            AppendQuadRect(gapHi, gapTriMats, 1, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.006 * diag, 0, 0, 1, 1);

            DMesh3 gapLo = new DMesh3();
            gapLo.EnableVertexNormals(Vector3f.AxisZ);
            gapLo.EnableVertexUVs(Vector2f.Zero);
            AppendQuadRect(gapLo, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.0003 * diag, 0.0, 0.0, 0.48, 1.0);
            AppendQuadRect(gapLo, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.006 * diag, 0.52, 0.0, 1.0, 1.0);

            var gapAuto = new MeshAttributeBaker(gapHi, gapLo)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = rbMats,
                HighPolyTriangleMaterialIds = gapTriMats.ToArray()
            };
            Assert.True(gapAuto.Compute(), gapAuto.Error);
            int wrongGap = 0;
            for (int y = 0; y < 64; ++y)
                for (int x = 0; x < 31; ++x)
                {
                    int i = y * 64 + x;
                    if (gapAuto.RasterizedMask[i] && !gapAuto.UnmatchedMask[i] && gapAuto.BaseColor[4 * i + 2] > 0.5f)
                        wrongGap++;
                }
            Assert.True(gapAuto.EffectiveMaxMatchDistance < 0.006 * diag, $"Expected narrow-gap autoDist < 0.006*diag, got {gapAuto.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.Equal(0, wrongGap);
            Assert.True(gapAuto.UnmatchedMask[holeIdx], "Narrow-gap bridge must stay unmatched instead of grabbing the far sheet.");

            // (c) Solidify-style 35%-area cap at 0.008*diag (~0.016*matchScale < 0.02*matchScale) above src with 65% exact at z = 0
            // (areaQ50 == 0, areaQ75 == 0.016*matchScale). Must stay in Regime 1 (kills M3: gating on areaQ75 instead of areaQ50).
            DMesh3 solHi = new DMesh3();
            solHi.EnableVertexNormals(Vector3f.AxisZ);
            solHi.EnableVertexUVs(Vector2f.Zero);
            AppendQuadRect(solHi, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0);

            DMesh3 solLo = new DMesh3();
            solLo.EnableVertexNormals(Vector3f.AxisZ);
            solLo.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 4; ++iy)
            {
                for (int ix = 0; ix < 4; ++ix)
                {
                    double x0 = 0.65 * ix / 4.0, x1 = 0.65 * (ix + 1) / 4.0;
                    double y0 = iy / 4.0, y1 = (iy + 1) / 4.0;
                    AppendQuadRect(solLo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0, x0, y0, x1, y1);
                }
            }
            AppendQuadRect(solLo, unusedMats, 0, Vector3f.AxisZ, 0.65, 0.0, 1.0, 1.0, 0.008 * diag, 0.65, 0.0, 1.0, 1.0);

            var solAuto = new MeshAttributeBaker(solHi, solLo)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } }
            };
            Assert.True(solAuto.Compute(), solAuto.Error);
            Assert.True(solAuto.EffectiveMaxMatchDistance < 0.002 * diag, $"Expected Solidify 35%-cap to stay in Regime 1, got {solAuto.EffectiveMaxMatchDistance / diag:G4}*diag");
            Assert.Equal(solAuto.EffectiveMaxMatchDistance, solAuto.EffectiveCertainMatchDistance);
            int solCapIdx = 32 * 64 + 54;
            Assert.True(solAuto.UnmatchedMask[solCapIdx], "Solidify cap texel must remain unmatched.");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_ScaleInvariance_ParallelAndReuse()
        {
            static (DMesh3 src, DMesh3 low) BuildScaled(double scale)
            {
                DMesh3 src = new DMesh3();
                src.EnableVertexNormals(Vector3f.AxisZ);
                src.EnableVertexUVs(Vector2f.Zero);
                int sv0 = src.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 0)));
                int sv1 = src.AppendVertex(new NewVertexInfo(new Vector3d(scale, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 0)));
                int sv2 = src.AppendVertex(new NewVertexInfo(new Vector3d(scale, scale, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(1, 1)));
                int sv3 = src.AppendVertex(new NewVertexInfo(new Vector3d(0, scale, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0, 1)));
                src.AppendTriangle(sv0, sv1, sv2);
                src.AppendTriangle(sv0, sv2, sv3);
                double diag = Math.Sqrt(2.0) * scale;

                static void AppendQuad(DMesh3 m, double s, double x0, double y0, double x1, double y1, double z)
                {
                    int a = m.AppendVertex(new NewVertexInfo(new Vector3d(x0 * s, y0 * s, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)x0, (float)y0)));
                    int b = m.AppendVertex(new NewVertexInfo(new Vector3d(x1 * s, y0 * s, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)x1, (float)y0)));
                    int c = m.AppendVertex(new NewVertexInfo(new Vector3d(x1 * s, y1 * s, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)x1, (float)y1)));
                    int d = m.AppendVertex(new NewVertexInfo(new Vector3d(x0 * s, y1 * s, z), Vector3f.AxisZ, Vector3f.One, new Vector2f((float)x0, (float)y1)));
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }

                DMesh3 low = new DMesh3();
                low.EnableVertexNormals(Vector3f.AxisZ);
                low.EnableVertexUVs(Vector2f.Zero);
                for (int i = 0; i < 48; ++i)
                {
                    double x = 0.02 + (i % 12) * 0.015;
                    double y = 0.02 + (i / 12) * 0.015;
                    AppendQuad(low, scale, x, y, x + 0.01, y + 0.01, 0.0);
                }
                AppendQuad(low, scale, 0.2, 0.0, 1.0, 1.0, 0.005 * diag);
                return (src, low);
            }

            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(0.8f, 0.2f, 0.1f, 1.0f) } };
            var (s1, l1) = BuildScaled(1.0);
            var bRef = new MeshAttributeBaker(s1, l1) { Width = 32, Height = 32, DilationPixels = 0, Channels = BakeChannels.BaseColor, SourceMaterials = mats, Parallel = false };
            Assert.True(bRef.Compute(), bRef.Error);

            var bPar = new MeshAttributeBaker(s1, l1) { Width = 32, Height = 32, DilationPixels = 0, Channels = BakeChannels.BaseColor, SourceMaterials = mats, Parallel = true };
            Assert.True(bPar.Compute(), bPar.Error);
            Assert.Equal(bRef.EffectiveMaxMatchDistance, bPar.EffectiveMaxMatchDistance);
            Assert.Equal(bRef.EffectiveCertainMatchDistance, bPar.EffectiveCertainMatchDistance);
            Assert.Equal(bRef.BaseColor, bPar.BaseColor);
            Assert.Equal(bRef.CoverageMask, bPar.CoverageMask);
            Assert.Equal(bRef.UncertainMask, bPar.UncertainMask);
            Assert.Equal(bRef.UnmatchedMask, bPar.UnmatchedMask);

            foreach (double sc in new[] { 1.0 / 1024.0, 1024.0 })
            {
                var (sS, lS) = BuildScaled(sc);
                var bS = new MeshAttributeBaker(sS, lS) { Width = 32, Height = 32, DilationPixels = 0, Channels = BakeChannels.BaseColor, SourceMaterials = mats, Parallel = false };
                Assert.True(bS.Compute(), bS.Error);
                Assert.Equal(bRef.EffectiveMaxMatchDistance * sc, bS.EffectiveMaxMatchDistance, 12);
                Assert.Equal(bRef.EffectiveCertainMatchDistance * sc, bS.EffectiveCertainMatchDistance, 12);
                Assert.Equal(bRef.BaseColor, bS.BaseColor);
                Assert.Equal(bRef.CoverageMask, bS.CoverageMask);
                Assert.Equal(bRef.UncertainMask, bS.UncertainMask);
                Assert.Equal(bRef.UnmatchedMask, bS.UnmatchedMask);
            }

            // Reuse with an exact copy resets back to tight Regime 1 with zero uncertain/unmatched texels.
            bRef.LowPoly = s1;
            Assert.True(bRef.Compute(), bRef.Error);
            Assert.Equal(0, bRef.UnmatchedTexelCount);
            Assert.Equal(0, bRef.UncertainTexelCount);
            Assert.Equal(bRef.EffectiveMaxMatchDistance, bRef.EffectiveCertainMatchDistance);
            Assert.True(bRef.EffectiveMaxMatchDistance < 0.002 * Math.Sqrt(2.0));
        }

        static void AppendAutoDistQuad(DMesh3 m, List<int> triMats, int matId, Vector3f nrm, double x0, double y0, double x1, double y1, double z, double u0, double v0, double u1, double v1)
        {
            int a = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y0, z), nrm, Vector3f.One, new Vector2f((float)u0, (float)v0)));
            int b = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y0, z), nrm, Vector3f.One, new Vector2f((float)u1, (float)v0)));
            int c = m.AppendVertex(new NewVertexInfo(new Vector3d(x1, y1, z), nrm, Vector3f.One, new Vector2f((float)u1, (float)v1)));
            int d = m.AppendVertex(new NewVertexInfo(new Vector3d(x0, y1, z), nrm, Vector3f.One, new Vector2f((float)u0, (float)v1)));
            if (nrm.z >= 0)
            {
                m.AppendTriangle(a, b, c); triMats.Add(matId);
                m.AppendTriangle(a, c, d); triMats.Add(matId);
            }
            else
            {
                m.AppendTriangle(a, c, b); triMats.Add(matId);
                m.AppendTriangle(a, d, c); triMats.Add(matId);
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_TurnedSourcePart_NeverDropsBelowUnfilteredSearchDistance()
        {
            // Plate with 20% of its area wound the other way in the source only; low mesh lies 0.0005*diag
            // off the plate and 0.002*diag off the turned part. Must keep 0 unmatched texels (fails on 795ace6d
            // and if Math.Max(newMax, unfilteredMax) is removed) while keeping EffectiveCertainMatchDistance tight.
            double diag = Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var hi = new DMesh3();
            hi.EnableVertexNormals(Vector3f.AxisZ);
            hi.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hi, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.8, 1.0, 0.0, 0.0, 0.0, 0.8, 1.0);
            AppendAutoDistQuad(hi, unusedMats, 0, -Vector3f.AxisZ, 0.8, 0.0, 1.0, 1.0, 0.0, 0.8, 0.0, 1.0, 1.0);

            var lo = new DMesh3();
            lo.EnableVertexNormals(Vector3f.AxisZ);
            lo.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 10; ++iy)
            {
                for (int ix = 0; ix < 10; ++ix)
                {
                    double x0 = ix / 10.0, x1 = (ix + 1) / 10.0;
                    double y0 = iy / 10.0, y1 = (iy + 1) / 10.0;
                    double z = ix >= 8 ? 0.002 * diag : 0.0005 * diag;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, z, x0, y0, x1, y1);
                }
            }

            var baker = new MeshAttributeBaker(hi, lo)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(0, baker.UnmatchedTexelCount);
            Assert.True(baker.EffectiveCertainMatchDistance < 0.002 * diag, $"Expected tight certain limit < 0.002*diag, got {baker.EffectiveCertainMatchDistance / diag:G4}*diag");
            Assert.True(baker.EffectiveMaxMatchDistance >= 0.002 * diag, $"Expected search limit >= 0.002*diag, got {baker.EffectiveMaxMatchDistance / diag:G4}*diag");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_BackFaceFilter_75PercentCountAndAreaThresholds()
        {
            double diag = Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };

            // (a) 40% of low triangles on 10% of area turned in source (kills removing the 75% count check).
            var hiCount = new DMesh3();
            hiCount.EnableVertexNormals(Vector3f.AxisZ);
            hiCount.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hiCount, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.9, 1.0, 0.0, 0.0, 0.0, 0.9, 1.0);
            AppendAutoDistQuad(hiCount, unusedMats, 0, -Vector3f.AxisZ, 0.9, 0.0, 1.0, 1.0, 0.0, 0.9, 0.0, 1.0, 1.0);

            var loCount = new DMesh3();
            loCount.EnableVertexNormals(Vector3f.AxisZ);
            loCount.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 10; ++iy)
            {
                double y0 = iy / 10.0, y1 = (iy + 1) / 10.0;
                for (int ix = 0; ix < 3; ++ix)
                {
                    double x0 = 0.9 * ix / 3.0, x1 = 0.9 * (ix + 1) / 3.0;
                    AppendAutoDistQuad(loCount, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0002 * diag, x0, y0, x1, y1);
                }
                for (int ix = 0; ix < 2; ++ix)
                {
                    double x0 = 0.9 + 0.1 * ix / 2.0, x1 = 0.9 + 0.1 * (ix + 1) / 2.0;
                    AppendAutoDistQuad(loCount, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.002 * diag, x0, y0, x1, y1);
                }
            }

            var bCount = new MeshAttributeBaker(hiCount, loCount)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bCount.Compute(), bCount.Error);
            Assert.True(bCount.EffectiveCertainMatchDistance > 0.002 * diag, $"Expected unfiltered certain limit > 0.002*diag when 40% count turned, got {bCount.EffectiveCertainMatchDistance / diag:G4}*diag");

            // (b) 10% of low triangles on 40% of area turned in source (kills removing the 75% area check).
            var hiArea = new DMesh3();
            hiArea.EnableVertexNormals(Vector3f.AxisZ);
            hiArea.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hiArea, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.6, 1.0, 0.0, 0.0, 0.0, 0.6, 1.0);
            AppendAutoDistQuad(hiArea, unusedMats, 0, -Vector3f.AxisZ, 0.6, 0.0, 1.0, 1.0, 0.0, 0.6, 0.0, 1.0, 1.0);

            var loArea = new DMesh3();
            loArea.EnableVertexNormals(Vector3f.AxisZ);
            loArea.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 5; ++iy)
            {
                double y0 = iy / 5.0, y1 = (iy + 1) / 5.0;
                for (int ix = 0; ix < 9; ++ix)
                {
                    double x0 = 0.6 * ix / 9.0, x1 = 0.6 * (ix + 1) / 9.0;
                    AppendAutoDistQuad(loArea, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0002 * diag, x0, y0, x1, y1);
                }
                AppendAutoDistQuad(loArea, unusedMats, 0, Vector3f.AxisZ, 0.6, y0, 1.0, y1, 0.002 * diag, 0.6, y0, 1.0, y1);
            }

            var bArea = new MeshAttributeBaker(hiArea, loArea)
            {
                Width = 64, Height = 64, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = mats
            };
            Assert.True(bArea.Compute(), bArea.Error);
            Assert.True(bArea.EffectiveCertainMatchDistance > 0.002 * diag, $"Expected unfiltered certain limit > 0.002*diag when 40% area turned, got {bArea.EffectiveCertainMatchDistance / diag:G4}*diag");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_BulkMoved_AreaQ50Boundary_45Vs55Percent()
        {
            // 90% of triangles untouched at z = 0; 10% moved by 0.004*diag.
            // 45% moved area stays tight (kills areaQ50 read at 0.40); 55% opens bulk rule (kills 0.60).
            double diag = Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };
            var hi = new DMesh3();
            hi.EnableVertexNormals(Vector3f.AxisZ);
            hi.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hi, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0);

            foreach (double movedFrac in new[] { 0.45, 0.55 })
            {
                var lo = new DMesh3();
                lo.EnableVertexNormals(Vector3f.AxisZ);
                lo.EnableVertexUVs(Vector2f.Zero);
                double split = 1.0 - movedFrac;
                for (int iy = 0; iy < 5; ++iy)
                {
                    double y0 = iy / 5.0, y1 = (iy + 1) / 5.0;
                    for (int ix = 0; ix < 9; ++ix)
                    {
                        double x0 = split * ix / 9.0, x1 = split * (ix + 1) / 9.0;
                        AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0, x0, y0, x1, y1);
                    }
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, split, y0, 1.0, y1, 0.004 * diag, split, y0, 1.0, y1);
                }

                var baker = new MeshAttributeBaker(hi, lo)
                {
                    Width = 64, Height = 64, DilationPixels = 0,
                    Channels = BakeChannels.BaseColor,
                    SourceMaterials = mats
                };
                Assert.True(baker.Compute(), baker.Error);
                if (movedFrac < 0.50)
                {
                    Assert.True(baker.EffectiveMaxMatchDistance < 0.002 * diag, $"Expected 45% moved area to stay tight, got {baker.EffectiveMaxMatchDistance / diag:G4}*diag");
                    Assert.True(baker.UnmatchedTexelCount > 1000, $"Expected 45% moved patch unmatched, got {baker.UnmatchedTexelCount}");
                }
                else
                {
                    Assert.True(baker.EffectiveMaxMatchDistance > 0.004 * diag, $"Expected 55% moved area to open bulk rule, got {baker.EffectiveMaxMatchDistance / diag:G4}*diag");
                    Assert.Equal(0, baker.UnmatchedTexelCount);
                }
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_BulkMoved_AreaQ75CapBoundary_003Vs0015()
        {
            // 90% of triangles untouched on 20% of area; 10% on 80% of area moved by 0.03*matchScale (stays tight,
            // kills cap 0.04) vs 0.015*matchScale (opens bulk rule, kills cap 0.01).
            double matchScale = 1.0 / Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var mats = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } };
            var hi = new DMesh3();
            hi.EnableVertexNormals(Vector3f.AxisZ);
            hi.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hi, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0);

            foreach (double offsetScale in new[] { 0.03, 0.015 })
            {
                var lo = new DMesh3();
                lo.EnableVertexNormals(Vector3f.AxisZ);
                lo.EnableVertexUVs(Vector2f.Zero);
                for (int iy = 0; iy < 5; ++iy)
                {
                    double y0 = iy / 5.0, y1 = (iy + 1) / 5.0;
                    for (int ix = 0; ix < 9; ++ix)
                    {
                        double x0 = 0.2 * ix / 9.0, x1 = 0.2 * (ix + 1) / 9.0;
                        AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0, x0, y0, x1, y1);
                    }
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, 0.2, y0, 1.0, y1, offsetScale * matchScale, 0.2, y0, 1.0, y1);
                }

                var baker = new MeshAttributeBaker(hi, lo)
                {
                    Width = 64, Height = 64, DilationPixels = 0,
                    Channels = BakeChannels.BaseColor,
                    SourceMaterials = mats
                };
                Assert.True(baker.Compute(), baker.Error);
                if (offsetScale > 0.02)
                {
                    Assert.True(baker.EffectiveMaxMatchDistance < 0.005 * matchScale, $"Expected 0.03*matchScale moved area to stay tight, got {baker.EffectiveMaxMatchDistance / matchScale:G4}*matchScale");
                    Assert.True(baker.UnmatchedTexelCount > 2000);
                }
                else
                {
                    Assert.True(baker.EffectiveMaxMatchDistance > 0.015 * matchScale, $"Expected 0.015*matchScale moved area to open bulk rule, got {baker.EffectiveMaxMatchDistance / matchScale:G4}*matchScale");
                    Assert.Equal(0, baker.UnmatchedTexelCount);
                }
            }
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_CertainLimitFloor_1e3_FailsFor0And14e3()
        {
            // 99% of triangles (198/200 quads) sit at 2e-4*matchScale, so cntQ75 = cntQ95 = cntQ98 = 2e-4*matchScale
            // and 2.5*tailRef = 5e-4*matchScale. The 1e-3*matchScale floor must keep the 0.8e-3*matchScale quad
            // certain (kills floor 0) and mark the 1.2e-3*matchScale quad uncertain (kills floor 1.4e-3).
            double matchScale = 1.0 / Math.Sqrt(2.0);
            var unusedMats = new List<int>();
            var hi = new DMesh3();
            hi.EnableVertexNormals(Vector3f.AxisZ);
            hi.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hi, unusedMats, 0, Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0);

            var lo = new DMesh3();
            lo.EnableVertexNormals(Vector3f.AxisZ);
            lo.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 20; ++iy)
            {
                double y0 = iy / 20.0, y1 = (iy + 1) / 20.0;
                for (int ix = 0; ix < 10; ++ix)
                {
                    double x0 = ix / 10.0, x1 = (ix + 1) / 10.0;
                    double z = (iy == 0 && ix == 0) ? 0.8e-3 * matchScale
                        : (iy == 0 && ix == 1) ? 1.2e-3 * matchScale
                        : 2e-4 * matchScale;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, z, x0, y0, x1, y1);
                }
            }

            var baker = new MeshAttributeBaker(hi, lo)
            {
                Width = 200, Height = 200, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial> { new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            double certRatio = baker.EffectiveCertainMatchDistance / matchScale;
            Assert.InRange(certRatio, 0.95e-3, 1.05e-3);
            double maxRatio = baker.EffectiveMaxMatchDistance / matchScale;
            Assert.InRange(maxRatio, 1.90e-3, 2.10e-3);
            Assert.Equal(0, baker.UnmatchedTexelCount);

            int idx08 = 5 * 200 + 10; // center of quad (0, 0) at 0.8e-3*matchScale
            int idx12 = 5 * 200 + 30; // center of quad (1, 0) at 1.2e-3*matchScale
            Assert.True(baker.CoverageMask[idx08], "0.8e-3*matchScale quad must be certain under 1e-3 floor.");
            Assert.False(baker.UncertainMask[idx08]);
            Assert.True(baker.UncertainMask[idx12], "1.2e-3*matchScale quad must be uncertain under 1e-3 floor.");
            Assert.False(baker.UnmatchedMask[idx12]);
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_HoleOverBackSide_WithTurnedUntouchedPart_NoCertainBlue()
        {
            // Front plate [0,1]^2 (red) with [0.4,0.6]^2 hole, blue back side 0.0002*diag behind it facing away.
            // Beside it an untouched plate [2.0,2.98]x[0,1] with a part wound the other way in the source only.
            // Low mesh: 1,000 tris facing +Z (240 on front plate at +0.0003*diag, 100 exact on turned part, 660 exact untouched).
            // Fails on ea971355 and if Math.Min(newCertain, unfilteredCertain) is removed.
            double diag = Math.Sqrt(2.98 * 2.98 + 1.0);
            double xSplit = 2.0 + 0.98 * (5.0 / 38.0);
            double uSplit = 0.52 + 0.48 * (5.0 / 38.0);
            var triMats = new List<int>();
            var unusedMats = new List<int>();

            var hi = new DMesh3();
            hi.EnableVertexNormals(Vector3f.AxisZ);
            hi.EnableVertexUVs(Vector2f.Zero);
            // Red front plate with 0.2x0.2 hole at [0.4, 0.6]^2.
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.4, 1.0, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.6, 0.0, 1.0, 1.0, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.4, 0.0, 0.6, 0.4, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.4, 0.6, 0.6, 1.0, 0.0, 0, 0, 1, 1);
            // Blue back side 0.0002*diag behind front plate, facing away.
            AppendAutoDistQuad(hi, triMats, 1, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, -0.0002 * diag, 0, 0, 1, 1);
            // Untouched plate beside it: turned part (-Z) and untouched part (+Z).
            AppendAutoDistQuad(hi, triMats, 0, -Vector3f.AxisZ, 2.0, 0.0, xSplit, 1.0, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, xSplit, 0.0, 2.98, 1.0, 0.0, 0, 0, 1, 1);

            var lo = new DMesh3();
            lo.EnableVertexNormals(Vector3f.AxisZ);
            lo.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 10; ++iy)
            {
                double y0 = iy / 10.0, y1 = (iy + 1) / 10.0;
                for (int ix = 0; ix < 12; ++ix)
                {
                    double x0 = ix / 12.0, x1 = (ix + 1) / 12.0;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0003 * diag, 0.48 * x0, y0, 0.48 * x1, y1);
                }
                for (int ix = 0; ix < 5; ++ix)
                {
                    double t0 = ix / 5.0, t1 = (ix + 1) / 5.0;
                    double x0 = 2.0 + (xSplit - 2.0) * t0, x1 = 2.0 + (xSplit - 2.0) * t1;
                    double u0 = 0.52 + (uSplit - 0.52) * t0, u1 = 0.52 + (uSplit - 0.52) * t1;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0, u0, y0, u1, y1);
                }
                for (int ix = 0; ix < 33; ++ix)
                {
                    double t0 = ix / 33.0, t1 = (ix + 1) / 33.0;
                    double x0 = xSplit + (2.98 - xSplit) * t0, x1 = xSplit + (2.98 - xSplit) * t1;
                    double u0 = uSplit + (1.0 - uSplit) * t0, u1 = uSplit + (1.0 - uSplit) * t1;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0, u0, y0, u1, y1);
                }
            }
            Assert.Equal(1000, lo.TriangleCount);

            var baker = new MeshAttributeBaker(hi, lo)
            {
                Width = 128, Height = 128, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial>
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
                },
                HighPolyTriangleMaterialIds = triMats.ToArray()
            };
            Assert.True(baker.Compute(), baker.Error);

            int certainBlue = 0;
            for (int y = 0; y < 128; ++y)
            {
                for (int x = 0; x < 61; ++x)
                {
                    int i = y * 128 + x;
                    if (baker.RasterizedMask[i] && baker.CoverageMask[i] && !baker.UncertainMask[i] && baker.BaseColor[4 * i + 2] > 0.5f)
                        certainBlue++;
                }
            }
            int uncertainBlueOverHole = 0;
            for (int y = 54; y <= 73; ++y)
            {
                for (int x = 27; x <= 34; ++x)
                {
                    int i = y * 128 + x;
                    if (baker.RasterizedMask[i] && baker.UncertainMask[i] && !baker.UnmatchedMask[i] && baker.BaseColor[4 * i + 2] > 0.5f)
                        uncertainBlueOverHole++;
                }
            }
            Assert.Equal(0, certainBlue);
            Assert.True(uncertainBlueOverHole > 100, $"Expected blue hole texels marked uncertain, got {uncertainBlueOverHole}");
        }

        [Fact]
        public void MeshAttributeBaker_Pbr_AutoDist_HoleOverBackSide_WithoutTurnedPart_HoleStaysUnmatched()
        {
            // Same scene as above without the turned part: 200 low tris on the front plate (+0.0003*diag),
            // 800 exact on the untouched plate [2.0,2.98]x[0,1]. Texels over the hole must stay unmatched.
            // Kills allowBulkMoved: true in the unfiltered call and totalAllArea in place of keptArea in the filtered call.
            double diag = Math.Sqrt(2.98 * 2.98 + 1.0);
            var triMats = new List<int>();
            var unusedMats = new List<int>();

            var hi = new DMesh3();
            hi.EnableVertexNormals(Vector3f.AxisZ);
            hi.EnableVertexUVs(Vector2f.Zero);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.0, 0.0, 0.4, 1.0, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.6, 0.0, 1.0, 1.0, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.4, 0.0, 0.6, 0.4, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 0.4, 0.6, 0.6, 1.0, 0.0, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 1, -Vector3f.AxisZ, 0.0, 0.0, 1.0, 1.0, -0.0002 * diag, 0, 0, 1, 1);
            AppendAutoDistQuad(hi, triMats, 0, Vector3f.AxisZ, 2.0, 0.0, 2.98, 1.0, 0.0, 0, 0, 1, 1);

            var lo = new DMesh3();
            lo.EnableVertexNormals(Vector3f.AxisZ);
            lo.EnableVertexUVs(Vector2f.Zero);
            for (int iy = 0; iy < 10; ++iy)
            {
                double y0 = iy / 10.0, y1 = (iy + 1) / 10.0;
                for (int ix = 0; ix < 10; ++ix)
                {
                    double x0 = ix / 10.0, x1 = (ix + 1) / 10.0;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0003 * diag, 0.48 * x0, y0, 0.48 * x1, y1);
                }
            }
            for (int iy = 0; iy < 20; ++iy)
            {
                double y0 = iy / 20.0, y1 = (iy + 1) / 20.0;
                for (int ix = 0; ix < 20; ++ix)
                {
                    double t0 = ix / 20.0, t1 = (ix + 1) / 20.0;
                    double x0 = 2.0 + 0.98 * t0, x1 = 2.0 + 0.98 * t1;
                    double u0 = 0.52 + 0.48 * t0, u1 = 0.52 + 0.48 * t1;
                    AppendAutoDistQuad(lo, unusedMats, 0, Vector3f.AxisZ, x0, y0, x1, y1, 0.0, u0, y0, u1, y1);
                }
            }
            Assert.Equal(1000, lo.TriangleCount);

            var baker = new MeshAttributeBaker(hi, lo)
            {
                Width = 128, Height = 128, DilationPixels = 0,
                Channels = BakeChannels.BaseColor,
                SourceMaterials = new List<BakeMaterial>
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
                },
                HighPolyTriangleMaterialIds = triMats.ToArray()
            };
            Assert.True(baker.Compute(), baker.Error);

            int unmatchedOverHole = 0;
            int matchedOverHole = 0;
            for (int y = 54; y <= 73; ++y)
            {
                for (int x = 27; x <= 34; ++x)
                {
                    int i = y * 128 + x;
                    if (!baker.RasterizedMask[i])
                        continue;
                    if (baker.UnmatchedMask[i])
                        unmatchedOverHole++;
                    else
                        matchedOverHole++;
                }
            }
            Assert.Equal(0, matchedOverHole);
            Assert.True(unmatchedOverHole > 100, $"Expected hole texels to stay unmatched, got {unmatchedOverHole}");
        }

        static DMesh3 MakeUnitQuadYRange(double yMax, double z, double scale = 1.0)
        {
            var m = new DMesh3(MeshComponents.VertexUVs);
            int v0 = m.AppendVertex(new NewVertexInfo(new Vector3d(0.0, 0.0, z) * scale) { bHaveUV = true, uv = new Vector2f(0, 0) });
            int v1 = m.AppendVertex(new NewVertexInfo(new Vector3d(1.0, 0.0, z) * scale) { bHaveUV = true, uv = new Vector2f(1, 0) });
            int v2 = m.AppendVertex(new NewVertexInfo(new Vector3d(1.0, yMax, z) * scale) { bHaveUV = true, uv = new Vector2f(1, (float)yMax) });
            int v3 = m.AppendVertex(new NewVertexInfo(new Vector3d(0.0, yMax, z) * scale) { bHaveUV = true, uv = new Vector2f(0, (float)yMax) });
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        [Fact]
        public void Pbr_PartialSuccess_FullMatch_ReturnsSuccess()
        {
            DMesh3 hi = MakeUnitQuadYRange(1.0, 0.0);
            DMesh3 lo = MakeUnitQuadYRange(1.0, 0.0);
            var baker = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 100, DilationPixels = 0,
                MaxRayDistance = 0.001,
                SourceMaterials = new[] { new BakeMaterial { BaseColorFactor = new Vector4f(0.2f, 0.6f, 0.9f, 1.0f) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);
            Assert.Equal(string.Empty, baker.Error);
            Assert.Equal(0, baker.UnmatchedTexelCount);
            Assert.Equal(10000, baker.CoveredTexelCount);
            byte[] rgba = baker.EncodeBaseColorRgba8();
            Assert.Equal(100 * 100 * 4, rgba.Length);
            Assert.Equal(255, rgba[3]);
        }

        [Fact]
        public void Pbr_PartialSuccess_JustBelowLimit_ReturnsSuccess()
        {
            // 5 uncovered rows out of 101 -> 500 / 10,100 = 4.95% < 5.0%
            DMesh3 hi = MakeUnitQuadYRange(96.0 / 101.0, 0.0);
            DMesh3 lo = MakeUnitQuadYRange(1.0, 0.0);
            var baker = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 101, DilationPixels = 0,
                MaxRayDistance = 0.001,
                SourceMaterials = new[] { new BakeMaterial { BaseColorFactor = new Vector4f(0.8f, 0.3f, 0.1f, 1.0f) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(500, baker.UnmatchedTexelCount);
            Assert.Equal(9600, baker.CoveredTexelCount + baker.UncertainTexelCount);
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);
            Assert.Equal(string.Empty, baker.Error);
            byte[] rgba = baker.EncodeBaseColorRgba8();
            Assert.Equal(100 * 101 * 4, rgba.Length);
        }

        [Fact]
        public void Pbr_PartialSuccess_JustAboveLimit_ReturnsPartialSuccessAndKeepsImage()
        {
            // 5 uncovered rows out of 99 -> 500 / 9,900 = 5.05% >= 5.0%
            DMesh3 hi = MakeUnitQuadYRange(94.0 / 99.0, 0.0);
            DMesh3 lo = MakeUnitQuadYRange(1.0, 0.0);
            var mat = new[] { new BakeMaterial { BaseColorFactor = new Vector4f(0.25f, 0.75f, 0.5f, 1.0f) } };

            var ser = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 99, DilationPixels = 0,
                MaxRayDistance = 0.001, Parallel = false,
                SourceMaterials = mat
            };
            Assert.True(ser.Compute(), ser.Error);
            Assert.Equal(500, ser.UnmatchedTexelCount);
            Assert.Equal(9400, ser.CoveredTexelCount + ser.UncertainTexelCount);
            Assert.Equal(MeshAttributeBakerStatus.PartialSuccess, ser.Status);
            Assert.Contains("500 of 9900", ser.Error);
            Assert.Contains("5.1%", ser.Error);
            byte[] rgba = ser.EncodeBaseColorRgba8();
            Assert.Equal(100 * 99 * 4, rgba.Length);
            Assert.Equal(255, rgba[3]);
            int topIdx = 98 * 100 + 50;
            Assert.True(ser.UnmatchedMask[topIdx]);
            Assert.Equal(0, rgba[4 * topIdx + 3]);

            // Serial == Parallel determinism
            var par = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 99, DilationPixels = 0,
                MaxRayDistance = 0.001, Parallel = true,
                SourceMaterials = mat
            };
            Assert.True(par.Compute(), par.Error);
            Assert.Equal(ser.Status, par.Status);
            Assert.Equal(ser.Error, par.Error);
            Assert.Equal(ser.BaseColor, par.BaseColor);

            // Power-of-two scale invariance
            DMesh3 hiScaled = MakeUnitQuadYRange(94.0 / 99.0, 0.0, scale: 8.0);
            DMesh3 loScaled = MakeUnitQuadYRange(1.0, 0.0, scale: 8.0);
            var scaled = new MeshAttributeBaker(hiScaled, loScaled)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 99, DilationPixels = 0,
                MaxRayDistance = 0.001, Parallel = true,
                SourceMaterials = mat
            };
            Assert.True(scaled.Compute(), scaled.Error);
            Assert.Equal(MeshAttributeBakerStatus.PartialSuccess, scaled.Status);
            Assert.Equal(ser.Error, scaled.Error);
            Assert.Equal(ser.BaseColor, scaled.BaseColor);

            // Reuse: PartialSuccess -> Success clears Status/Error -> PartialSuccess restores them
            ser.HighPoly = MakeUnitQuadYRange(1.0, 0.0);
            Assert.True(ser.Compute(), ser.Error);
            Assert.Equal(MeshAttributeBakerStatus.Success, ser.Status);
            Assert.Equal(string.Empty, ser.Error);
            Assert.Equal(0, ser.UnmatchedTexelCount);

            ser.HighPoly = hi;
            Assert.True(ser.Compute(), ser.Error);
            Assert.Equal(MeshAttributeBakerStatus.PartialSuccess, ser.Status);
            Assert.Contains("500 of 9900", ser.Error);
        }

        [Fact]
        public void Pbr_PartialSuccess_NoSourceAtAll_ReturnsPartialSuccessAndKeepsImage()
        {
            DMesh3 hi = MakeUnitQuadYRange(1.0, 10.0);
            DMesh3 lo = MakeUnitQuadYRange(1.0, 0.0);
            var baker = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 100, DilationPixels = 0,
                MaxRayDistance = 0.001,
                SourceMaterials = new[] { new BakeMaterial { BaseColorFactor = new Vector4f(1.0f, 0.0f, 0.0f, 1.0f) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(MeshAttributeBakerStatus.PartialSuccess, baker.Status);
            Assert.Contains("10000 of 10000", baker.Error);
            Assert.Contains("100.0%", baker.Error);
            Assert.Equal(0, baker.CoveredTexelCount);
            Assert.Equal(10000, baker.UnmatchedTexelCount);
            byte[] rgba = baker.EncodeBaseColorRgba8();
            Assert.Equal(100 * 100 * 4, rgba.Length);
            for (int i = 0; i < 10000; ++i) {
                Assert.True(baker.UnmatchedMask[i]);
                Assert.Equal(0, rgba[4 * i + 3]);
            }

            // Legacy geometric-only bake stays Success with empty Error
            var geom = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.All,
                Width = 16, Height = 16, DilationPixels = 0,
                MaxRayDistance = 0.001
            };
            Assert.True(geom.Compute(), geom.Error);
            Assert.Equal(MeshAttributeBakerStatus.Success, geom.Status);
            Assert.Equal(string.Empty, geom.Error);
        }

        [Fact]
        public void Pbr_PartialSuccess_ExactLimit_ReturnsPartialSuccess()
        {
            // Exactly 5 uncovered rows out of 100 -> 500 / 10,000 = 5.0% exact boundary (>= triggers PartialSuccess).
            DMesh3 hi = MakeUnitQuadYRange(0.95, 0.0);
            DMesh3 lo = MakeUnitQuadYRange(1.0, 0.0);
            var baker = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 100, DilationPixels = 0,
                MaxRayDistance = 0.001,
                SourceMaterials = new[] { new BakeMaterial { BaseColorFactor = new Vector4f(0.3f, 0.6f, 0.9f, 1.0f) } }
            };
            Assert.True(baker.Compute(), baker.Error);
            Assert.Equal(500, baker.UnmatchedTexelCount);
            Assert.Equal(9500, baker.CoveredTexelCount + baker.UncertainTexelCount);
            Assert.Equal(10000L * MeshAttributeBaker.PartialSuccessUnmatchedPercent, (long)baker.UnmatchedTexelCount * 100L);
            Assert.Equal(MeshAttributeBakerStatus.PartialSuccess, baker.Status);
            Assert.Contains("500 of 10000", baker.Error);
            Assert.Contains("5.0%", baker.Error);
            Assert.Contains("MaxRayDistance", baker.Error);
        }

        [Fact]
        public void Pbr_PartialSuccess_HighUncertainLowUnmatched_ReturnsSuccess()
        {
            // Coplanar differing layers on y in [0, 0.50] mark ~5,000 texels uncertain (kills M1: uncertain counted as missing).
            // Single layer on y in [0.50, 0.96] covers ~4,600 texels; y in (0.96, 1.0] leaves 400 texels unmatched:
            //   400 / 10,000 = 4.0% < 5% (Success), while 400 / (4,600 + 400) = 8.0% >= 5% (kills M2: uncertain dropped from denominator).
            var hi = new DMesh3(MeshComponents.VertexUVs);
            var matIds = new List<int>();
            static void AddRect(DMesh3 dst, List<int> ids, double y0, double y1, double z, int matId)
            {
                int v0 = dst.AppendVertex(new NewVertexInfo(new Vector3d(0.0, y0, z)) { bHaveUV = true, uv = new Vector2f(0, (float)y0) });
                int v1 = dst.AppendVertex(new NewVertexInfo(new Vector3d(1.0, y0, z)) { bHaveUV = true, uv = new Vector2f(1, (float)y0) });
                int v2 = dst.AppendVertex(new NewVertexInfo(new Vector3d(1.0, y1, z)) { bHaveUV = true, uv = new Vector2f(1, (float)y1) });
                int v3 = dst.AppendVertex(new NewVertexInfo(new Vector3d(0.0, y1, z)) { bHaveUV = true, uv = new Vector2f(0, (float)y1) });
                dst.AppendTriangle(v0, v1, v2); ids.Add(matId);
                dst.AppendTriangle(v0, v2, v3); ids.Add(matId);
            }
            AddRect(hi, matIds, 0.0, 0.50, 0.0, 0);
            AddRect(hi, matIds, 0.0, 0.50, 0.0, 1);
            AddRect(hi, matIds, 0.50, 0.96, 0.0, 0);
            DMesh3 lo = MakeUnitQuadYRange(1.0, 0.0);

            var baker = new MeshAttributeBaker(hi, lo)
            {
                Channels = BakeChannels.BaseColor,
                Width = 100, Height = 100, DilationPixels = 0,
                MaxRayDistance = 0.001,
                SourceMaterials = new[]
                {
                    new BakeMaterial { BaseColorFactor = new Vector4f(1.0f, 0.0f, 0.0f, 1.0f) },
                    new BakeMaterial { BaseColorFactor = new Vector4f(0.0f, 0.0f, 1.0f, 1.0f) }
                },
                HighPolyTriangleMaterialIds = matIds.ToArray()
            };
            Assert.True(baker.Compute(), baker.Error);
            long total = baker.CoveredTexelCount + baker.UncertainTexelCount + baker.UnmatchedTexelCount;
            Assert.Equal(10000L, total);
            Assert.Equal(400, baker.UnmatchedTexelCount);
            Assert.Equal(5000, baker.UncertainTexelCount);
            Assert.Equal(4600, baker.CoveredTexelCount);
            Assert.True((long)baker.UnmatchedTexelCount * 100L < total * MeshAttributeBaker.PartialSuccessUnmatchedPercent);
            Assert.True((long)(baker.UnmatchedTexelCount + baker.UncertainTexelCount) * 100L >= total * MeshAttributeBaker.PartialSuccessUnmatchedPercent);
            Assert.True((long)baker.UnmatchedTexelCount * 100L >= (long)(baker.CoveredTexelCount + baker.UnmatchedTexelCount) * MeshAttributeBaker.PartialSuccessUnmatchedPercent);
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);
            Assert.Equal(string.Empty, baker.Error);
        }
    }
}
