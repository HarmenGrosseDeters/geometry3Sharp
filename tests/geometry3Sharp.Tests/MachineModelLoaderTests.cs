using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Numerics;
using System.Text;
using System.Text.Json;
using System.Threading.Tasks;
using G3Demos.Demos;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MachineModelLoaderTests
    {
        // ---- In-memory GLB 2.0 builder (no mesh files ever committed to the repository) ----

        static byte[] BuildGlb(string jsonText, byte[] binChunk = null)
        {
            byte[] jsonBytes = Encoding.UTF8.GetBytes(jsonText);
            int jsonPad = (4 - (jsonBytes.Length % 4)) % 4;
            int jsonChunkLen = jsonBytes.Length + jsonPad;

            int binPad = binChunk != null ? (4 - (binChunk.Length % 4)) % 4 : 0;
            int binChunkLen = binChunk != null ? binChunk.Length + binPad : 0;

            int totalLen = 12 + 8 + jsonChunkLen + (binChunk != null ? 8 + binChunkLen : 0);
            using var ms = new MemoryStream(totalLen);
            using var bw = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true);

            bw.Write(MachineModelLoader.GlbMagic);
            bw.Write(MachineModelLoader.GlbVersion2);
            bw.Write((uint)totalLen);

            bw.Write((uint)jsonChunkLen);
            bw.Write(MachineModelLoader.ChunkJson);
            bw.Write(jsonBytes);
            for (int i = 0; i < jsonPad; ++i) bw.Write((byte)0x20);

            if (binChunk != null) {
                bw.Write((uint)binChunkLen);
                bw.Write(MachineModelLoader.ChunkBin);
                bw.Write(binChunk);
                for (int i = 0; i < binPad; ++i) bw.Write((byte)0x00);
            }

            bw.Flush();
            return ms.ToArray();
        }

        // Builds a box mesh in glTF Y-up coordinates (x = length, y = up, z = width)
        static void AppendBoxYUp(List<Vector3> verts, List<uint> indices, Vector3 min, Vector3 max)
        {
            uint b = (uint)verts.Count;
            verts.Add(new Vector3(min.X, min.Y, min.Z)); // 0
            verts.Add(new Vector3(max.X, min.Y, min.Z)); // 1
            verts.Add(new Vector3(max.X, max.Y, min.Z)); // 2
            verts.Add(new Vector3(min.X, max.Y, min.Z)); // 3
            verts.Add(new Vector3(min.X, min.Y, max.Z)); // 4
            verts.Add(new Vector3(max.X, min.Y, max.Z)); // 5
            verts.Add(new Vector3(max.X, max.Y, max.Z)); // 6
            verts.Add(new Vector3(min.X, max.Y, max.Z)); // 7
            uint[] tris = {
                0,2,1, 0,3,2, // -Z
                4,5,6, 4,6,7, // +Z
                0,1,5, 0,5,4, // -Y
                3,6,2, 3,7,6, // +Y
                0,4,7, 0,7,3, // -X
                1,2,6, 1,6,5  // +X
            };
            foreach (uint t in tris) indices.Add(b + t);
        }

        static byte[] BuildMultiNodeGlb(IReadOnlyList<(string name, Vector3[] verts, uint[] indices)> parts)
        {
            using var binMs = new MemoryStream();
            using var binBw = new BinaryWriter(binMs, Encoding.UTF8, leaveOpen: true);
            var bufferViews = new List<object>();
            var accessors = new List<object>();
            var meshes = new List<object>();
            var nodes = new List<object>();
            var sceneNodes = new List<int>();

            for (int p = 0; p < parts.Count; ++p) {
                var (name, verts, idx) = parts[p];
                int vOff = (int)binMs.Position;
                Vector3 mn = new Vector3(float.PositiveInfinity), mx = new Vector3(float.NegativeInfinity);
                foreach (var v in verts) {
                    binBw.Write(v.X); binBw.Write(v.Y); binBw.Write(v.Z);
                    mn = Vector3.Min(mn, v); mx = Vector3.Max(mx, v);
                }
                int vLen = verts.Length * 12;
                int vBv = bufferViews.Count;
                bufferViews.Add(new { buffer = 0, byteOffset = vOff, byteLength = vLen });
                int vAcc = accessors.Count;
                accessors.Add(new {
                    bufferView = vBv, componentType = 5126, count = verts.Length, type = "VEC3",
                    min = new[] { mn.X, mn.Y, mn.Z }, max = new[] { mx.X, mx.Y, mx.Z }
                });

                int iOff = (int)binMs.Position;
                foreach (uint i in idx) binBw.Write(i);
                int iLen = idx.Length * 4;
                int iBv = bufferViews.Count;
                bufferViews.Add(new { buffer = 0, byteOffset = iOff, byteLength = iLen });
                int iAcc = accessors.Count;
                accessors.Add(new { bufferView = iBv, componentType = 5125, count = idx.Length, type = "SCALAR" });

                meshes.Add(new { primitives = new[] { new { attributes = new { POSITION = vAcc }, indices = iAcc, mode = 4 } } });
                nodes.Add(new { name, mesh = p });
                sceneNodes.Add(p);
            }
            binBw.Flush();
            byte[] bin = binMs.ToArray();

            var doc = new {
                asset = new { version = "2.0" },
                scene = 0,
                scenes = new[] { new { nodes = sceneNodes } },
                nodes,
                meshes,
                accessors,
                bufferViews,
                buffers = new[] { new { byteLength = bin.Length } }
            };
            return BuildGlb(JsonSerializer.Serialize(doc), bin);
        }

        // ---- 1. Valid multi-node GLB + Tier 1 NamedNodes split ----

        [Fact]
        public void ParseAndSplit_FiveNamedNodes_UsesTier1NamedNodes()
        {
            var vU1 = new List<Vector3>(); var iU1 = new List<uint>(); AppendBoxYUp(vU1, iU1, new Vector3(-20, 0, -22), new Vector3(20, 10, -5));
            var vU2 = new List<Vector3>(); var iU2 = new List<uint>(); AppendBoxYUp(vU2, iU2, new Vector3(-20, 0, 5), new Vector3(20, 10, 22));
            var vS = new List<Vector3>(); var iS = new List<uint>(); AppendBoxYUp(vS, iS, new Vector3(-60, 10, -15), new Vector3(10, 90, 15));
            var vB = new List<Vector3>(); var iB = new List<uint>(); AppendBoxYUp(vB, iB, new Vector3(10, 22, -4), new Vector3(120, 32, 4));
            var vW = new List<Vector3>(); var iW = new List<uint>(); AppendBoxYUp(vW, iW, new Vector3(120, 14, -5), new Vector3(145, 38, 5));

            byte[] glb = BuildMultiNodeGlb(new[] {
                ("undercarriage_left", vU1.ToArray(), iU1.ToArray()),
                ("undercarriage_right", vU2.ToArray(), iU2.ToArray()),
                ("superstructure_tower", vS.ToArray(), iS.ToArray()),
                ("bucket_boom", vB.ToArray(), iB.ToArray()),
                ("bucket_wheel", vW.ToArray(), iW.ToArray())
            });

            var scene = MachineModelLoader.ParseGlb(glb);
            Assert.Equal(5, scene.Nodes.Count);
            Assert.Equal(60, scene.TotalTriangles);

            var fitted = MachineModelLoader.FitAndSplitExcavator(scene, ExcavatorSpec.Bagger288);
            Assert.Equal(MachineSplitTier.NamedNodes, fitted.SplitTier);
            Assert.Equal(0.0, fitted.MaxSeamGapAtMaxPitchM);
            Assert.Equal(24, fitted.Parts[MachinePartKind.Undercarriage].TriangleCount);
            Assert.Equal(12, fitted.Parts[MachinePartKind.Superstructure].TriangleCount);
            Assert.Equal(12, fitted.Parts[MachinePartKind.Boom].TriangleCount);
            Assert.Equal(12, fitted.Parts[MachinePartKind.Wheel].TriangleCount);
            Assert.InRange(fitted.FittedBoundsSize.X, 219.5f, 220.5f);
        }

        // ---- 2. Untrusted-input bounds & explicit feature refusals ----

        [Fact]
        public void ParseGlb_RefusesTruncatedMalformedAndUnsupportedFeatures()
        {
            // Truncated buffer
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(new byte[10]));

            // Bad magic
            byte[] badMagic = new byte[32];
            BitConverter.GetBytes(0xDEADBEEFu).CopyTo(badMagic, 0);
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(badMagic));

            // Oversized cap refusal
            var v = new List<Vector3>(); var ix = new List<uint>(); AppendBoxYUp(v, ix, Vector3.Zero, Vector3.One);
            byte[] tinyValid = BuildMultiNodeGlb(new[] { ("box", v.ToArray(), ix.ToArray()) });
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(tinyValid, maxFileBytes: 64));

            // Draco extension refusal
            byte[] draco = BuildGlb("{\"asset\":{\"version\":\"2.0\"},\"extensionsRequired\":[\"KHR_draco_mesh_compression\"],\"meshes\":[]}");
            var exDraco = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(draco));
            Assert.Contains("KHR_draco_mesh_compression", exDraco.Message);

            // Meshopt extension refusal
            byte[] meshopt = BuildGlb("{\"asset\":{\"version\":\"2.0\"},\"extensionsUsed\":[\"EXT_meshopt_compression\"],\"meshes\":[]}");
            var exMeshopt = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(meshopt));
            Assert.Contains("EXT_meshopt_compression", exMeshopt.Message);

            // Sparse accessor refusal
            byte[] sparse = BuildGlb("{\"asset\":{\"version\":\"2.0\"},\"bufferViews\":[{\"buffer\":0,\"byteLength\":12}],\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":1,\"type\":\"VEC3\",\"sparse\":{\"count\":1}}],\"meshes\":[]}", new byte[16]);
            var exSparse = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(sparse));
            Assert.Contains("sparse", exSparse.Message, StringComparison.OrdinalIgnoreCase);

            // Skins refusal
            byte[] skins = BuildGlb("{\"asset\":{\"version\":\"2.0\"},\"skins\":[{\"joints\":[0]}],\"meshes\":[]}");
            var exSkins = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(skins));
            Assert.Contains("skins", exSkins.Message, StringComparison.OrdinalIgnoreCase);

            // External URI / path traversal refusal
            byte[] extUri = BuildGlb("{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":12,\"uri\":\"../secret.bin\"}],\"meshes\":[]}");
            var exUri = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(extUri));
            Assert.Contains("URI", exUri.Message, StringComparison.OrdinalIgnoreCase);
        }

        // ---- 3. Tier 2 connected components ----

        [Fact]
        public void FitAndSplit_SingleUnnamedMeshWithFourDisconnectedParts_UsesTier2ConnectedComponents()
        {
            var v = new List<Vector3>(); var ix = new List<uint>();
            AppendBoxYUp(v, ix, new Vector3(-20, 0, -20), new Vector3(20, 8, 20));      // Undercarriage (low Z)
            AppendBoxYUp(v, ix, new Vector3(-60, 15, -15), new Vector3(5, 85, 15));    // Superstructure
            AppendBoxYUp(v, ix, new Vector3(15, 24, -4), new Vector3(115, 32, 4));     // Boom
            AppendBoxYUp(v, ix, new Vector3(122, 16, -4), new Vector3(145, 38, 4));    // Wheel

            byte[] glb = BuildMultiNodeGlb(new[] { ("unnamed_mesh_0", v.ToArray(), ix.ToArray()) });
            var scene = MachineModelLoader.ParseGlb(glb);
            var fitted = MachineModelLoader.FitAndSplitExcavator(scene, ExcavatorSpec.Bagger288);

            Assert.Equal(MachineSplitTier.ConnectedComponents, fitted.SplitTier);
            Assert.Equal(0.0, fitted.MaxSeamGapAtMaxPitchM);
            Assert.True(fitted.Parts[MachinePartKind.Undercarriage].TriangleCount > 0);
            Assert.True(fitted.Parts[MachinePartKind.Superstructure].TriangleCount > 0);
            Assert.True(fitted.Parts[MachinePartKind.Boom].TriangleCount > 0);
            Assert.True(fitted.Parts[MachinePartKind.Wheel].TriangleCount > 0);
        }

        // ---- 4. Tier 3 cutting planes: narrow hinge passes <= 0.5 m; wide seam exceeds 0.5 m and falls back to Tier 4 rigid ----

        static byte[] BuildFusedTubeMesh(float neckHalfHeightM, float totalLenM = 220f)
        {
            // Single connected tubular mesh along X in [-100, +120] with cross-section radius neckHalfHeightM at the boom cut plane X = +14.4
            // Using Y-up coordinates (Y = vertical height, Z = width)
            float[] xs = { -100f, -20f, 10f, 15f, 20f, 80f, 92f, 120f };
            float[] hs = { 24f, 35f, neckHalfHeightM, neckHalfHeightM, neckHalfHeightM, 6f, 10f, 10f };
            float[] yc = { 28f, 36f, 28f, 28f, 28f, 24f, 16f, 16f };
            float[] ws = { 10f, 12f, MathF.Min(4f, neckHalfHeightM), MathF.Min(4f, neckHalfHeightM), MathF.Min(4f, neckHalfHeightM), 4f, 4f, 4f };

            var verts = new List<Vector3>();
            var indices = new List<uint>();

            // Add a small undercarriage foot connected at bottom of ring 1
            for (int r = 0; r < xs.Length; ++r) {
                float x = xs[r], y0 = MathF.Max(0f, yc[r] - hs[r]), y1 = yc[r] + hs[r], w = ws[r];
                if (r == 1) y0 = 0f; // ground contact for undercarriage
                verts.Add(new Vector3(x, y0, -w));
                verts.Add(new Vector3(x, y0, +w));
                verts.Add(new Vector3(x, y1, +w));
                verts.Add(new Vector3(x, y1, -w));
            }
            for (int r = 0; r + 1 < xs.Length; ++r) {
                uint a = (uint)(r * 4), b = (uint)((r + 1) * 4);
                for (int k = 0; k < 4; ++k) {
                    uint k1 = (uint)((k + 1) % 4);
                    indices.Add(a + (uint)k); indices.Add(b + (uint)k); indices.Add(b + k1);
                    indices.Add(a + (uint)k); indices.Add(b + k1); indices.Add(a + k1);
                }
            }
            _ = totalLenM;
            return BuildMultiNodeGlb(new[] { ("fused_excavator", verts.ToArray(), indices.ToArray()) });
        }

        [Fact]
        public void FitAndSplit_FusedMesh_PassesTier3WhenSeamGapUnderHalfMetre_AndFallsBackToTier4WhenOver()
        {
            // Case A: narrow 0.8 m half-height boom hinge -> at 0.34 rad pitch, seam gap ~ 0.8 * 2 * sin(0.17) = 0.27 m <= 0.5 m -> Tier 3 accepted!
            byte[] goodGlb = BuildFusedTubeMesh(neckHalfHeightM: 0.8f);
            var goodScene = MachineModelLoader.ParseGlb(goodGlb);
            var goodFit = MachineModelLoader.FitAndSplitExcavator(goodScene, ExcavatorSpec.Bagger288);
            Assert.Equal(MachineSplitTier.CuttingPlanes, goodFit.SplitTier);
            Assert.InRange(goodFit.MaxSeamGapAtMaxPitchM, 0.0, 0.5);

            // Case B: wide 12 m half-height solid wall crossing the boom cut plane -> at 0.34 rad pitch, seam gap ~ 4.0 m > 0.5 m -> Tier 4 rigid fallback!
            byte[] badGlb = BuildFusedTubeMesh(neckHalfHeightM: 12.0f);
            var badScene = MachineModelLoader.ParseGlb(badGlb);
            var badFit = MachineModelLoader.FitAndSplitExcavator(badScene, ExcavatorSpec.Bagger288);
            Assert.Equal(MachineSplitTier.RigidFallback, badFit.SplitTier);
            Assert.True(badFit.MaxSeamGapAtMaxPitchM > 0.5, $"Expected seam gap > 0.5 m, got {badFit.MaxSeamGapAtMaxPitchM:F3} m");
            Assert.Contains("0.50 m", badFit.SplitDiagnostic);
        }

        [Fact]
        public void FitAndSplit_CubeModel_EmitsAspectRatioWarning()
        {
            var v = new List<Vector3>(); var ix = new List<uint>();
            AppendBoxYUp(v, ix, Vector3.Zero, new Vector3(1, 1, 1));
            byte[] glb = BuildMultiNodeGlb(new[] { ("cube", v.ToArray(), ix.ToArray()) });
            var scene = MachineModelLoader.ParseGlb(glb);
            var fit = MachineModelLoader.FitAndSplitExcavator(scene, ExcavatorSpec.Bagger288);
            Assert.False(string.IsNullOrEmpty(fit.ScaleWarning));
            Assert.Contains(">15%", fit.ScaleWarning);
        }

        // ---- 5. Loopback HTTP stub cache & SHA-256 pin tests ----

        static int GetFreeTcpPort()
        {
            var l = new TcpListener(IPAddress.Loopback, 0);
            l.Start();
            int port = ((IPEndPoint)l.LocalEndpoint).Port;
            l.Stop();
            return port;
        }

        internal static byte[] BuildSampleGlbForFuzz()
        {
            var uV = new List<Vector3>(); var uI = new List<uint>();
            var sV = new List<Vector3>(); var sI = new List<uint>();
            var bV = new List<Vector3>(); var bI = new List<uint>();
            var wV = new List<Vector3>(); var wI = new List<uint>();
            AppendBoxYUp(uV, uI, new Vector3(-20, 0, -15), new Vector3(20, 8, 15));
            AppendBoxYUp(sV, sI, new Vector3(-15, 8, -10), new Vector3(15, 35, 10));
            AppendBoxYUp(bV, bI, new Vector3(15, 16, -4), new Vector3(90, 26, 4));
            AppendBoxYUp(wV, wI, new Vector3(90, 10, -2), new Vector3(112, 32, 2));
            return BuildMultiNodeGlb(new[] {
                ("undercarriage", uV.ToArray(), uI.ToArray()),
                ("superstructure", sV.ToArray(), sI.ToArray()),
                ("boom", bV.ToArray(), bI.ToArray()),
                ("wheel", wV.ToArray(), wI.ToArray())
            });
        }

        [Fact]
        public void DownloadVerifiedCc0Async_CachesValidHash_AndRejectsMismatch() => SyncAsync.Run(DownloadVerifiedCc0Async_CachesValidHash_AndRejectsMismatchAsync);   // (#2752: no test method returns a Task)

        async Task DownloadVerifiedCc0Async_CachesValidHash_AndRejectsMismatchAsync()
        {
            var v = new List<Vector3>(); var ix = new List<uint>();
            AppendBoxYUp(v, ix, Vector3.Zero, new Vector3(2, 1, 1));
            byte[] payload = BuildMultiNodeGlb(new[] { ("stub_box", v.ToArray(), ix.ToArray()) });
            string expectedHash = MachineModelLoader.ComputeSha256Hex(payload);

            int port = GetFreeTcpPort();
            using var listener = new HttpListener();
            listener.Prefixes.Add($"http://127.0.0.1:{port}/");
            listener.Start();

            var serverTask = Task.Run(async () => {
                for (int k = 0; k < 3; ++k) {
                    var ctx = await listener.GetContextAsync();
                    if (ctx.Request.Url?.AbsolutePath == "/redirect-other-host") {
                        ctx.Response.StatusCode = 302;
                        ctx.Response.RedirectLocation = "https://example.invalid/evil.glb";
                        ctx.Response.Close();
                        continue;
                    }
                    ctx.Response.ContentType = "model/gltf-binary";
                    ctx.Response.ContentLength64 = payload.Length;
                    await ctx.Response.OutputStream.WriteAsync(payload, 0, payload.Length);
                    ctx.Response.Close();
                }
            });

            string tempCache = Path.Combine(Path.GetTempPath(), "g3_model_cache_test_" + Guid.NewGuid().ToString("N"));
            try {
                var uri = new Uri($"http://127.0.0.1:{port}/model.glb");

                // 0. Public API refuses loopback HTTP (loopback HTTP is allowed only via test entry point)
                var exHttp = await Assert.ThrowsAsync<InvalidDataException>(() =>
                    MachineModelLoader.DownloadVerifiedCc0Async(uri, expectedHash, "test_refused_http.glb", tempCache));
                Assert.Contains("HTTPS", exHttp.Message, StringComparison.OrdinalIgnoreCase);

                // 1. Valid SHA-256 -> downloads, caches, parses cleanly (via test-only loopback helper)
                string cached = await MachineModelLoader.DownloadVerifiedCc0ForTestsAsync(uri, expectedHash, "test_valid.glb", tempCache);
                Assert.True(File.Exists(cached));
                Assert.True(MachineModelLoader.VerifyFileSha256(cached, expectedHash));
                var parsed = MachineModelLoader.LoadGlbFile(cached);
                Assert.Equal(12, parsed.TotalTriangles);

                // 2. Wrong SHA-256 -> rejected, no cached file or temp file left behind
                string wrongHash = new string('0', 64);
                var ex = await Assert.ThrowsAsync<InvalidDataException>(() =>
                    MachineModelLoader.DownloadVerifiedCc0ForTestsAsync(uri, wrongHash, "test_bad.glb", tempCache));
                Assert.Contains("SHA-256 mismatch", ex.Message);
                Assert.False(File.Exists(Path.Combine(tempCache, "test_bad.glb")));
                Assert.Empty(Directory.GetFiles(tempCache, "*.tmp"));

                // 3. HTTP 302 redirect to another host -> refused cleanly, no cached/temp file left behind
                var redirUri = new Uri($"http://127.0.0.1:{port}/redirect-other-host");
                var exRedir = await Assert.ThrowsAsync<InvalidDataException>(() =>
                    MachineModelLoader.DownloadVerifiedCc0ForTestsAsync(redirUri, expectedHash, "test_redir.glb", tempCache));
                Assert.Contains("redirect", exRedir.Message, StringComparison.OrdinalIgnoreCase);
                Assert.False(File.Exists(Path.Combine(tempCache, "test_redir.glb")));
                Assert.Empty(Directory.GetFiles(tempCache, "*.tmp"));

                // 4. Redirect host policy: same host / strict subdomain allowed (mint.gg -> cdn.mint.gg); other/suffix-spoofed hosts refused
                Assert.True(MachineModelLoader.IsAllowedRedirectHost(new Uri("https://mint.gg/a"), new Uri("https://mint.gg/b")));
                Assert.True(MachineModelLoader.IsAllowedRedirectHost(new Uri("https://mint.gg/a"), new Uri("https://cdn.mint.gg/b")));
                Assert.False(MachineModelLoader.IsAllowedRedirectHost(new Uri("https://mint.gg/a"), new Uri("https://evilmint.gg/b")));
                Assert.False(MachineModelLoader.IsAllowedRedirectHost(new Uri("https://mint.gg/a"), new Uri("https://example.com/b")));

                await serverTask;
            } finally {
                try { listener.Stop(); } catch { }
                try { if (Directory.Exists(tempCache)) Directory.Delete(tempCache, recursive: true); } catch { }
            }
        }

        [Fact]
        public void ParseGlb_RejectsDagExponentialExpansion_MalformedJsonTypes_ZeroQuat_AndIndexCountCap()
        {
            // 1. Exponential empty-node DAG (2^30 paths from 31 nodes, depth 30 < MaxNodeDepth 64):
            //    must hit MaxNodes (4096) visit cap immediately instead of hanging!
            var dagNodes = new List<string>();
            for (int i = 0; i < 30; ++i)
                dagNodes.Add($"{{\"children\":[{i + 1},{i + 1}]}}");
            dagNodes.Add("{}");
            string dagJson = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":["
                + string.Join(",", dagNodes)
                + "],\"meshes\":[{\"primitives\":[]}]}";
            var exDag = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(dagJson, Array.Empty<byte>())));
            Assert.Contains("DAG", exDag.Message);

            // 2. Hostile JSON types (string byteLength, missing attributes, zero-length quaternion):
            //    must throw InvalidDataException, never KeyNotFoundException / InvalidOperationException / FormatException.
            string badBvJson = "{\"asset\":{\"version\":\"2.0\"},\"bufferViews\":[{\"buffer\":0,\"byteLength\":\"oops\"}],\"meshes\":[{\"primitives\":[]}]}";
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(badBvJson, new byte[16])));

            string zeroQuatJson = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"rotation\":[0,0,0,0]}],\"meshes\":[{\"primitives\":[]}]}";
            var exQ = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(zeroQuatJson, Array.Empty<byte>())));
            Assert.Contains("quaternion", exQ.Message, StringComparison.OrdinalIgnoreCase);

            // 3. Index accessor claiming count > MaxIndices (6,000,000) with 1-byte indices inside a small BIN buffer:
            //    must reject BEFORE allocating a 24+ MB uint[] array.
            byte[] posBin = new byte[36];
            string hugeIdxJson = "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":36}],\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},{\"bufferView\":0,\"componentType\":5121,\"count\":7000000,\"type\":\"SCALAR\"}],"
                + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1}]}]}";
            var exIdx = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(hugeIdxJson, posBin)));
            Assert.Contains("cap", exIdx.Message, StringComparison.OrdinalIgnoreCase);

            // 4. Non-string entry in extensionsUsed must throw InvalidDataException (not InvalidOperationException)
            string nonStrExtJson = "{\"asset\":{\"version\":\"2.0\"},\"extensionsUsed\":[123],\"meshes\":[{\"primitives\":[]}]}";
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(nonStrExtJson, Array.Empty<byte>())));

            // 5. Material baseColorTexture index / texture source out of range vs images count must throw InvalidDataException
            string badTexSrcJson = "{\"asset\":{\"version\":\"2.0\"},\"images\":[],\"textures\":[{\"source\":0}],\"meshes\":[{\"primitives\":[]}]}";
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(badTexSrcJson, Array.Empty<byte>())));

            string badMatTexJson = "{\"asset\":{\"version\":\"2.0\"},\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":5}}}],\"meshes\":[{\"primitives\":[]}]}";
            Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(badMatTexJson, Array.Empty<byte>())));

            // 6. bufferView byteStride must be in [4, 252] and a multiple of 4 (glTF 2.0 §3.6.2.4)
            foreach (int badStride in new[] { 0, 2, 6, 15, 256 }) {
                string badStrideJson = $"{{\"asset\":{{\"version\":\"2.0\"}},\"buffers\":[{{\"byteLength\":64}}],\"bufferViews\":[{{\"buffer\":0,\"byteOffset\":0,\"byteLength\":64,\"byteStride\":{badStride}}}],\"meshes\":[{{\"primitives\":[]}}]}}";
                var exSt = Assert.Throws<InvalidDataException>(() => MachineModelLoader.ParseGlb(BuildGlb(badStrideJson, new byte[64])));
                Assert.Contains("byteStride", exSt.Message);
            }

            // Valid byteStride = 16 (multiple of 4 within [4, 252]) succeeds
            byte[] strideBin = new byte[48];
            BitConverter.GetBytes(1f).CopyTo(strideBin, 16);
            BitConverter.GetBytes(1f).CopyTo(strideBin, 36);
            string okStrideJson = "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":48}],\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":48,\"byteStride\":16}],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
                + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]}";
            var okScene = MachineModelLoader.ParseGlb(BuildGlb(okStrideJson, strideBin));
            Assert.Equal(1, okScene.TotalTriangles);
        }
    }
}
