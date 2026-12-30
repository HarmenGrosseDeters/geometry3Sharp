using System.Diagnostics;
using System.Security.Cryptography;
using System.Text.Json;
using g3;
using gs;

namespace BakerEvalBench;

class MetaModel
{
    public string id { get; set; } = "";
    public int idx { get; set; }
    public string glbFile { get; set; } = "";
    public List<MetaMaterial> materials { get; set; } = new();
}

class MetaImage
{
    public int index { get; set; }
    public string file { get; set; } = "";
    public int width { get; set; }
    public int height { get; set; }
}

class MetaMaterial
{
    public int index { get; set; }
    public double[] baseColorFactor { get; set; } = [1, 1, 1, 1];
    public double metallicFactor { get; set; } = 1.0;
    public double roughnessFactor { get; set; } = 1.0;
    public double[] emissiveFactor { get; set; } = [0, 0, 0];
    public MetaImage? baseColorImage { get; set; }
    public MetaImage? metallicRoughnessImage { get; set; }
    public MetaImage? emissiveImage { get; set; }
    public int wrapS { get; set; } = 10497;
    public int wrapT { get; set; } = 10497;
    public int mrWrapS { get; set; } = 10497;
    public int mrWrapT { get; set; } = 10497;
    public int emWrapS { get; set; } = 10497;
    public int emWrapT { get; set; } = 10497;
    public string alphaMode { get; set; } = "OPAQUE";
    public double alphaCutoff { get; set; } = 0.5;
}

struct ViewCam
{
    public Vector3d Eye, Forward, Right, Up;
    public double TanHalfFov;
}

sealed class LoadedImage
{
    public int Index;
    public int Width;
    public int Height;
    public byte[] Data = Array.Empty<byte>();
}

sealed class PrepMaterial
{
    public float[] BaseColorFactor = [1, 1, 1, 1];
    public float MetallicFactor = 1f;
    public float RoughnessFactor = 1f;
    public float[] EmissiveFactor = [0, 0, 0];
    public int BaseColorImg = -1;
    public int MrImg = -1;
    public int EmImg = -1;
    public int WrapS = 10497, WrapT = 10497;
    public int MrWrapS = 10497, MrWrapT = 10497;
    public int EmWrapS = 10497, EmWrapT = 10497;
    public string AlphaMode = "OPAQUE";
    public float AlphaCutoff = 0.5f;
}

sealed class PrepCase
{
    public string Name = "";
    public string UvStatus = "";
    public double UvCoverage;
    public int UvCharts;
    public long UvMs;
    public DMesh3? Mesh;
}

sealed class PrepBundle
{
    public int Idx;
    public string Id = "";
    public bool HasMr;
    public bool HasEm;
    public DMesh3 Src = new();
    public int[] TriMat = Array.Empty<int>();
    public List<LoadedImage> Images = new();
    public List<PrepMaterial> Materials = new();
    public ViewCam[] Views = Array.Empty<ViewCam>();
    public List<PrepCase> Cases = new();
}

static class Program
{
    const int ViewRes = 512;

    static int Main(string[] args)
    {
        if (args.Length == 0)
        {
            Console.Error.WriteLine("Usage: prep|eval|compare ...");
            return 2;
        }
        try
        {
            return args[0] switch
            {
                "prep" => CmdPrep(args),
                "eval" => CmdEval(args),
                "compare" => CmdCompare(args),
                _ => throw new ArgumentException("Unknown command: " + args[0])
            };
        }
        catch (Exception ex)
        {
            Console.Error.WriteLine(ex.ToString());
            return 1;
        }
    }

    static string GetArg(string[] args, string key, string? def = null)
    {
        for (int i = 1; i + 1 < args.Length; ++i)
            if (args[i] == key) return args[i + 1];
        if (def != null) return def;
        throw new ArgumentException("Missing arg " + key);
    }

    static bool HasFlag(string[] args, string key) => args.Contains(key);

    static int CmdPrep(string[] args)
    {
        string metaPath = GetArg(args, "--meta");
        string modelDir = Path.GetDirectoryName(Path.GetFullPath(metaPath))!;
        string outDir = GetArg(args, "--out-dir");
        int uvTimeoutSec = int.Parse(GetArg(args, "--uv-timeout", "120"));
        Directory.CreateDirectory(outDir);

        var meta = JsonSerializer.Deserialize<MetaModel>(File.ReadAllText(metaPath))!;
        var bundle = new PrepBundle
        {
            Idx = meta.idx,
            Id = meta.id,
            HasMr = meta.materials.Any(m => m.metallicRoughnessImage != null),
            HasEm = meta.materials.Any(m => m.emissiveImage != null)
        };

        var imgByIdx = new Dictionary<int, LoadedImage>();
        void LoadImg(MetaImage? mi)
        {
            if (mi == null || imgByIdx.ContainsKey(mi.index)) return;
            var li = new LoadedImage
            {
                Index = mi.index,
                Width = mi.width,
                Height = mi.height,
                Data = File.ReadAllBytes(Path.Combine(modelDir, mi.file))
            };
            imgByIdx[mi.index] = li;
            bundle.Images.Add(li);
        }

        foreach (MetaMaterial m in meta.materials)
        {
            LoadImg(m.baseColorImage);
            LoadImg(m.metallicRoughnessImage);
            LoadImg(m.emissiveImage);
            bundle.Materials.Add(new PrepMaterial
            {
                BaseColorFactor = [(float)m.baseColorFactor[0], (float)m.baseColorFactor[1], (float)m.baseColorFactor[2], (float)m.baseColorFactor[3]],
                MetallicFactor = (float)m.metallicFactor,
                RoughnessFactor = (float)m.roughnessFactor,
                EmissiveFactor = [(float)m.emissiveFactor[0], (float)m.emissiveFactor[1], (float)m.emissiveFactor[2]],
                BaseColorImg = m.baseColorImage?.index ?? -1,
                MrImg = m.metallicRoughnessImage?.index ?? -1,
                EmImg = m.emissiveImage?.index ?? -1,
                WrapS = m.wrapS, WrapT = m.wrapT,
                MrWrapS = m.mrWrapS, MrWrapT = m.mrWrapT,
                EmWrapS = m.emWrapS, EmWrapT = m.emWrapT,
                AlphaMode = m.alphaMode,
                AlphaCutoff = (float)m.alphaCutoff
            });
        }

        var builder = new DMesh3Builder();
        var reader = new GLTFReader { ReadMaterials = true };
        using (var fs = File.OpenRead(meta.glbFile))
        {
            IOReadResult rr = reader.Read(fs, new ReadOptions { ReadMaterials = true }, builder);
            if (rr.code != IOCode.Ok)
            {
                File.WriteAllText(Path.Combine(outDir, "prep_meta.json"), JsonSerializer.Serialize(new { idx = meta.idx, id = meta.id, status = "read_failed", error = rr.message }));
                Console.WriteLine($"PREP [{meta.idx:D4}] read_failed: {rr.message}");
                return 0;
            }
        }

        bool anyVN = builder.Meshes.Any(m => m.HasVertexNormals);
        bool anyUV = builder.Meshes.Any(m => m.HasVertexUVs);
        var merged = new DMesh3(anyVN, false, anyUV, true);
        var triMat = new List<int>();
        for (int mi = 0; mi < builder.Meshes.Count; ++mi)
        {
            DMesh3 m = builder.Meshes[mi];
            int ma = mi < builder.MaterialAssignment.Count ? builder.MaterialAssignment[mi] : -1;
            int gltfMatId = (ma >= 0 && ma < builder.Materials.Count) ? builder.Materials[ma].id : 0;
            if (gltfMatId < 0 || gltfMatId >= bundle.Materials.Count) gltfMatId = 0;
            var vmap = new int[m.MaxVertexID];
            Array.Fill(vmap, -1);
            foreach (int vid in m.VertexIndices())
            {
                var info = new NewVertexInfo(m.GetVertex(vid));
                if (anyVN) { info.bHaveN = true; info.n = m.HasVertexNormals ? m.GetVertexNormal(vid) : Vector3f.AxisY; }
                if (anyUV) { info.bHaveUV = true; info.uv = m.HasVertexUVs ? m.GetVertexUV(vid) : Vector2f.Zero; }
                vmap[vid] = merged.AppendVertex(info);
            }
            foreach (int tid in m.TriangleIndices())
            {
                Index3i t = m.GetTriangle(tid);
                int ntid = merged.AppendTriangle(vmap[t.a], vmap[t.b], vmap[t.c], gltfMatId);
                if (ntid >= 0)
                {
                    while (triMat.Count <= ntid) triMat.Add(0);
                    triMat[ntid] = gltfMatId;
                }
            }
        }

        // Compact source mesh so triangle IDs are 0..T-1 for deterministic HighPolyTriangleMaterialIds.
        var srcCompact = new DMesh3(false, false, anyUV, false);
        var svmap = new int[merged.MaxVertexID];
        Array.Fill(svmap, -1);
        foreach (int vid in merged.VertexIndices())
        {
            var info = new NewVertexInfo(merged.GetVertex(vid));
            if (anyUV) { info.bHaveUV = true; info.uv = merged.GetVertexUV(vid); }
            svmap[vid] = srcCompact.AppendVertex(info);
        }
        var compactTriMat = new List<int>(merged.TriangleCount);
        foreach (int tid in merged.TriangleIndices())
        {
            Index3i t = merged.GetTriangle(tid);
            int ntid = srcCompact.AppendTriangle(svmap[t.a], svmap[t.b], svmap[t.c]);
            if (ntid >= 0) compactTriMat.Add(tid < triMat.Count ? triMat[tid] : 0);
        }
        bundle.Src = srcCompact;
        bundle.TriMat = compactTriMat.ToArray();
        bundle.Views = Build12Views(srcCompact.CachedBounds);

        // Build welded target mesh for UVAtlasGenerator & Reducer.
        var target = new DMesh3(false, false, false, false);
        var tvmap = new int[srcCompact.MaxVertexID];
        Array.Fill(tvmap, -1);
        foreach (int vid in srcCompact.VertexIndices()) tvmap[vid] = target.AppendVertex(srcCompact.GetVertex(vid));
        foreach (int tid in srcCompact.TriangleIndices())
        {
            Index3i t = srcCompact.GetTriangle(tid);
            target.AppendTriangle(tvmap[t.a], tvmap[t.b], tvmap[t.c]);
        }
        var merge = new MergeCoincidentEdges(target) { MergeDistance = 0.0 };
        merge.Apply();

        // Case (a): unchanged
        bundle.Cases.Add(RunUvCase("a", new DMesh3(target), uvTimeoutSec));

        // Case (b): reduced to 25%
        var redMesh = new DMesh3(target);
        int redTarget = Math.Max(4, target.TriangleCount / 4);
        bool redOk = true;
        try { if (redMesh.TriangleCount > 4) new Reducer(redMesh).ReduceToTriangleCount(redTarget); }
        catch { redOk = false; }
        if (redOk && redMesh.TriangleCount > 0)
            bundle.Cases.Add(RunUvCase("b", redMesh, uvTimeoutSec));
        else
            bundle.Cases.Add(new PrepCase { Name = "b", UvStatus = "reducer_failed" });

        // Render original 12 views once.
        byte[][] origFrames = RenderOrigViews(bundle.Src, bundle.TriMat, bundle.Materials, imgByIdx, bundle.Views, ViewRes);
        using (var bw = new BinaryWriter(File.Create(Path.Combine(outDir, "orig_views.bin"))))
        {
            bw.Write(origFrames.Length);
            bw.Write(ViewRes);
            foreach (byte[] f in origFrames) bw.Write(f);
        }

        // Serialize bundle.
        SavePrepBundle(Path.Combine(outDir, "prep.bin"), bundle);

        var summary = new
        {
            idx = bundle.Idx,
            id = bundle.Id,
            status = "ok",
            src_verts = bundle.Src.VertexCount,
            src_tris = bundle.Src.TriangleCount,
            mats = bundle.Materials.Count,
            has_mr = bundle.HasMr,
            has_em = bundle.HasEm,
            cases = bundle.Cases.Select(c => new
            {
                name = c.Name,
                uv_status = c.UvStatus,
                uv_cov = Math.Round(c.UvCoverage, 4),
                uv_charts = c.UvCharts,
                uv_ms = c.UvMs,
                low_verts = c.Mesh?.VertexCount ?? 0,
                low_tris = c.Mesh?.TriangleCount ?? 0
            }).ToList()
        };
        File.WriteAllText(Path.Combine(outDir, "prep_meta.json"), JsonSerializer.Serialize(summary, new JsonSerializerOptions { WriteIndented = true }));
        Console.WriteLine($"PREP [{bundle.Idx:D4}] {bundle.Id[..8]} srcT={bundle.Src.TriangleCount} mats={bundle.Materials.Count} a={bundle.Cases[0].UvStatus}({bundle.Cases[0].UvCoverage:F2}) b={bundle.Cases[1].UvStatus}({bundle.Cases[1].UvCoverage:F2})");

        if (bundle.Cases.Any(c => c.UvStatus == "timeout"))
            Environment.Exit(0); // stop leaked UV thread cleanly
        return 0;
    }

    static PrepCase RunUvCase(string name, DMesh3 target, int timeoutSec)
    {
        var sw = Stopwatch.StartNew();
        var gen = new UVAtlasGenerator(target) { Pack = true, Padding = 0.005 };
        bool finished = false;
        bool ok = false;
        string err = "";
        try
        {
            var t = Task.Run(() => gen.Compute());
            finished = t.Wait(TimeSpan.FromSeconds(timeoutSec));
            if (finished) { ok = t.Result; err = gen.Error ?? ""; }
        }
        catch (Exception ex) { finished = true; err = ex.Message; }
        sw.Stop();
        if (!finished) return new PrepCase { Name = name, UvStatus = "timeout", UvMs = sw.ElapsedMilliseconds };
        if (gen.AtlasMesh == null || gen.UV == null || gen.Status == UVAtlasStatus.Failed || gen.Coverage < 0.10)
            return new PrepCase { Name = name, UvStatus = !ok ? "failed" : (gen.Coverage < 0.10 ? "low_cov" : "failed"), UvCoverage = gen.Coverage, UvCharts = gen.ChartCount, UvMs = sw.ElapsedMilliseconds };

        DMesh3 atlas = gen.AtlasMesh;
        Vector2d[] uvs = gen.UV;
        var low = new DMesh3(false, false, true, false);
        var vmap = new int[atlas.MaxVertexID];
        Array.Fill(vmap, -1);
        foreach (int vid in atlas.VertexIndices())
        {
            Vector2d uv = uvs[vid];
            vmap[vid] = low.AppendVertex(new NewVertexInfo(atlas.GetVertex(vid)) { bHaveUV = true, uv = new Vector2f((float)uv.x, (float)uv.y) });
        }
        foreach (int tid in atlas.TriangleIndices())
        {
            Index3i tr = atlas.GetTriangle(tid);
            low.AppendTriangle(vmap[tr.a], vmap[tr.b], vmap[tr.c]);
        }
        return new PrepCase
        {
            Name = name,
            UvStatus = "ok",
            UvCoverage = gen.Coverage,
            UvCharts = gen.ChartCount,
            UvMs = sw.ElapsedMilliseconds,
            Mesh = low
        };
    }

    static int CmdEval(string[] args)
    {
        string prepDir = GetArg(args, "--prep-dir");
        string dllTag = GetArg(args, "--dll-tag");
        string caseName = GetArg(args, "--case");
        int res = int.Parse(GetArg(args, "--res", "2048"));
        string outJson = GetArg(args, "--out");
        string? saveFrames = HasFlag(args, "--save-frames") ? GetArg(args, "--frames-out") : null;

        PrepBundle bundle = LoadPrepBundle(Path.Combine(prepDir, "prep.bin"));
        PrepCase? pc = bundle.Cases.FirstOrDefault(c => c.Name == caseName && c.Mesh != null);
        if (pc == null || pc.Mesh == null)
        {
            File.WriteAllText(outJson, JsonSerializer.Serialize(new { dll_tag = dllTag, id = bundle.Id, idx = bundle.Idx, case_name = caseName, status = "skipped" }));
            return 0;
        }

        var imgDict = new Dictionary<int, BakeTexture>();
        foreach (LoadedImage li in bundle.Images)
        {
            // Determine sRGB usage lazily per material slot below; cache both variants if needed.
        }
        BakeTexture? GetTex(int imgIdx, bool isSrgb, int wrapS, int wrapT)
        {
            if (imgIdx < 0) return null;
            LoadedImage li = bundle.Images.First(x => x.Index == imgIdx);
            return new BakeTexture(li.Width, li.Height, li.Data, MapWrap(wrapS), MapWrap(wrapT), isSrgb);
        }

        var bakeMats = new BakeMaterial[bundle.Materials.Count];
        for (int i = 0; i < bundle.Materials.Count; ++i)
        {
            PrepMaterial m = bundle.Materials[i];
            bakeMats[i] = new BakeMaterial
            {
                BaseColorFactor = new Vector4f(m.BaseColorFactor[0], m.BaseColorFactor[1], m.BaseColorFactor[2], m.BaseColorFactor[3]),
                MetallicFactor = m.MetallicFactor,
                RoughnessFactor = m.RoughnessFactor,
                EmissiveFactor = new Vector3f(m.EmissiveFactor[0], m.EmissiveFactor[1], m.EmissiveFactor[2]),
                BaseColorTexture = GetTex(m.BaseColorImg, true, m.WrapS, m.WrapT),
                MetallicRoughnessTexture = GetTex(m.MrImg, false, m.MrWrapS, m.MrWrapT),
                EmissiveTexture = GetTex(m.EmImg, true, m.EmWrapS, m.EmWrapT),
                AlphaMode = m.AlphaMode switch
                {
                    "MASK" => PbrAlphaMode.Mask,
                    "BLEND" => PbrAlphaMode.Blend,
                    _ => PbrAlphaMode.Opaque
                },
                AlphaCutoff = m.AlphaCutoff
            };
        }

        BakeChannels ch = BakeChannels.BaseColor;
        if (bundle.HasMr) ch |= BakeChannels.MetallicRoughness;
        if (bundle.HasEm) ch |= BakeChannels.Emissive;

        // Warm-up at 64x64 to eliminate JIT time from the measured bake.
        var warm = new MeshAttributeBaker(bundle.Src, pc.Mesh)
        {
            Channels = ch,
            Width = 64, Height = 64,
            DilationPixels = -1,
            Parallel = true,
            SourceMaterials = bakeMats,
            HighPolyTriangleMaterialIds = bundle.TriMat
        };
        warm.Compute();

        var baker = new MeshAttributeBaker(bundle.Src, pc.Mesh)
        {
            Channels = ch,
            Width = res, Height = res,
            DilationPixels = -1,
            Parallel = true,
            SourceMaterials = bakeMats,
            HighPolyTriangleMaterialIds = bundle.TriMat
        };
        var sw = Stopwatch.StartNew();
        bool ok = baker.Compute();
        sw.Stop();
        if (!ok)
        {
            File.WriteAllText(outJson, JsonSerializer.Serialize(new { dll_tag = dllTag, id = bundle.Id, idx = bundle.Idx, case_name = caseName, status = "bake_failed", error = baker.Error }));
            return 0;
        }

        byte[] bcRgba = baker.EncodeBaseColorRgba8();
        string hBc = Sha256Floats(baker.BaseColor);
        string hMr = bundle.HasMr ? Sha256Floats(baker.MetallicRoughness) : "";
        string hEm = bundle.HasEm ? Sha256Floats(baker.Emissive) : "";
        string hCov = Sha256Bools(baker.CoverageMask);
        string hUnc = Sha256Bools(baker.UncertainMask);

        if (saveFrames != null)
        {
            byte[][] frames = RenderBakedViews(pc.Mesh, bcRgba, baker.CoverageMask, baker.UncertainMask, res, res, bundle.Views, ViewRes);
            using var bw = new BinaryWriter(File.Create(saveFrames));
            bw.Write(frames.Length);
            bw.Write(ViewRes);
            foreach (byte[] f in frames) bw.Write(f);
        }

        var result = new
        {
            dll_tag = dllTag,
            idx = bundle.Idx,
            id = bundle.Id,
            case_name = caseName,
            status = "ok",
            bake_ms = sw.Elapsed.TotalMilliseconds,
            covered_texels = baker.CoveredTexelCount,
            uncertain_texels = baker.UncertainTexelCount,
            unmatched_texels = baker.UnmatchedTexelCount,
            hash_bc = hBc,
            hash_mr = hMr,
            hash_em = hEm,
            hash_cov = hCov,
            hash_unc = hUnc
        };
        File.WriteAllText(outJson, JsonSerializer.Serialize(result));
        Console.WriteLine($"EVAL [{bundle.Idx:D4}] {caseName} {dllTag,-12} {sw.Elapsed.TotalMilliseconds,8:F1}ms cov={baker.CoveredTexelCount} unc={baker.UncertainTexelCount} unm={baker.UnmatchedTexelCount} bc={hBc[..8]}");
        return 0;
    }

    static int CmdCompare(string[] args)
    {
        string origPath = GetArg(args, "--orig");
        string masterPath = GetArg(args, "--master");
        string targetPath = GetArg(args, "--target");
        string outJson = GetArg(args, "--out");

        byte[][] orig = ReadFrames(origPath, out int res);
        byte[][] master = ReadFrames(masterPath, out _);
        byte[][] target = ReadFrames(targetPath, out _);

        long inter = 0;
        long mWrongCert = 0, mRightUnc = 0, mWrongUnc = 0, mRightCert = 0;
        long tWrongCert = 0, tRightUnc = 0, tWrongUnc = 0, tRightCert = 0;
        long betterPx = 0, worsePx = 0;
        double mSumErr = 0, tSumErr = 0;

        for (int vi = 0; vi < orig.Length; ++vi)
        {
            byte[] fo = orig[vi], fm = master[vi], ft = target[vi];
            for (int i = 0; i < res * res; ++i)
            {
                int d = i * 4;
                if (fo[d + 3] == 0 || fm[d + 3] == 0 || ft[d + 3] == 0) continue;
                inter++;
                int mErr = Math.Max(Math.Abs(fo[d] - fm[d]), Math.Max(Math.Abs(fo[d + 1] - fm[d + 1]), Math.Abs(fo[d + 2] - fm[d + 2])));
                int tErr = Math.Max(Math.Abs(fo[d] - ft[d]), Math.Max(Math.Abs(fo[d + 1] - ft[d + 1]), Math.Abs(fo[d + 2] - ft[d + 2])));
                mSumErr += mErr; tSumErr += tErr;

                bool mWrong = mErr > 25;
                bool tWrong = tErr > 25;
                byte mFlag = fm[d + 3]; // 1=certain, 2=uncertain, 3=unmatched
                byte tFlag = ft[d + 3];

                if (mFlag == 1) { if (mWrong) mWrongCert++; else mRightCert++; }
                else if (mFlag == 2) { if (mWrong) mWrongUnc++; else mRightUnc++; }

                if (tFlag == 1) { if (tWrong) tWrongCert++; else tRightCert++; }
                else if (tFlag == 2) { if (tWrong) tWrongUnc++; else tRightUnc++; }

                if (mWrong && !tWrong) betterPx++;
                else if (!mWrong && tWrong) worsePx++;
            }
        }

        var cmp = new
        {
            overlap_px = inter,
            master_wrong_certain = mWrongCert,
            master_right_certain = mRightCert,
            master_wrong_uncertain = mWrongUnc,
            master_right_uncertain = mRightUnc,
            target_wrong_certain = tWrongCert,
            target_right_certain = tRightCert,
            target_wrong_uncertain = tWrongUnc,
            target_right_uncertain = tRightUnc,
            better_vs_master = betterPx,
            worse_vs_master = worsePx,
            master_mean_maxchan = inter > 0 ? Math.Round(mSumErr / inter, 2) : 0.0,
            target_mean_maxchan = inter > 0 ? Math.Round(tSumErr / inter, 2) : 0.0
        };
        File.WriteAllText(outJson, JsonSerializer.Serialize(cmp));
        return 0;
    }

    static TextureWrapMode MapWrap(int gltf) => gltf switch
    {
        33071 => TextureWrapMode.ClampToEdge,
        33648 => TextureWrapMode.MirroredRepeat,
        _ => TextureWrapMode.Repeat
    };

    static string Sha256Floats(float[] arr)
    {
        var bytes = new byte[arr.Length * 4];
        Buffer.BlockCopy(arr, 0, bytes, 0, bytes.Length);
        return Convert.ToHexString(SHA256.HashData(bytes)).ToLowerInvariant();
    }

    static string Sha256Bools(bool[] arr)
    {
        var bytes = new byte[arr.Length];
        for (int i = 0; i < arr.Length; ++i) bytes[i] = arr[i] ? (byte)1 : (byte)0;
        return Convert.ToHexString(SHA256.HashData(bytes)).ToLowerInvariant();
    }

    static byte[][] ReadFrames(string path, out int res)
    {
        using var br = new BinaryReader(File.OpenRead(path));
        int count = br.ReadInt32();
        res = br.ReadInt32();
        var frames = new byte[count][];
        for (int i = 0; i < count; ++i) frames[i] = br.ReadBytes(res * res * 4);
        return frames;
    }

    static void SavePrepBundle(string path, PrepBundle b)
    {
        using var bw = new BinaryWriter(File.Create(path));
        bw.Write(b.Idx);
        bw.Write(b.Id);
        bw.Write(b.HasMr);
        bw.Write(b.HasEm);
        WriteMesh(bw, b.Src);
        bw.Write(b.TriMat.Length);
        foreach (int m in b.TriMat) bw.Write(m);
        bw.Write(b.Images.Count);
        foreach (var im in b.Images)
        {
            bw.Write(im.Index); bw.Write(im.Width); bw.Write(im.Height);
            bw.Write(im.Data.Length); bw.Write(im.Data);
        }
        bw.Write(b.Materials.Count);
        foreach (var m in b.Materials)
        {
            foreach (float x in m.BaseColorFactor) bw.Write(x);
            bw.Write(m.MetallicFactor); bw.Write(m.RoughnessFactor);
            foreach (float x in m.EmissiveFactor) bw.Write(x);
            bw.Write(m.BaseColorImg); bw.Write(m.MrImg); bw.Write(m.EmImg);
            bw.Write(m.WrapS); bw.Write(m.WrapT);
            bw.Write(m.MrWrapS); bw.Write(m.MrWrapT);
            bw.Write(m.EmWrapS); bw.Write(m.EmWrapT);
            bw.Write(m.AlphaMode); bw.Write(m.AlphaCutoff);
        }
        bw.Write(b.Views.Length);
        foreach (var v in b.Views)
        {
            WriteVec(bw, v.Eye); WriteVec(bw, v.Forward); WriteVec(bw, v.Right); WriteVec(bw, v.Up);
            bw.Write(v.TanHalfFov);
        }
        bw.Write(b.Cases.Count);
        foreach (var c in b.Cases)
        {
            bw.Write(c.Name); bw.Write(c.UvStatus); bw.Write(c.UvCoverage); bw.Write(c.UvCharts); bw.Write(c.UvMs);
            bw.Write(c.Mesh != null);
            if (c.Mesh != null) WriteMesh(bw, c.Mesh);
        }
    }

    static PrepBundle LoadPrepBundle(string path)
    {
        using var br = new BinaryReader(File.OpenRead(path));
        var b = new PrepBundle
        {
            Idx = br.ReadInt32(),
            Id = br.ReadString(),
            HasMr = br.ReadBoolean(),
            HasEm = br.ReadBoolean(),
            Src = ReadMesh(br)
        };
        int tmLen = br.ReadInt32();
        b.TriMat = new int[tmLen];
        for (int i = 0; i < tmLen; ++i) b.TriMat[i] = br.ReadInt32();
        int imCnt = br.ReadInt32();
        for (int i = 0; i < imCnt; ++i)
        {
            var im = new LoadedImage { Index = br.ReadInt32(), Width = br.ReadInt32(), Height = br.ReadInt32() };
            im.Data = br.ReadBytes(br.ReadInt32());
            b.Images.Add(im);
        }
        int mCnt = br.ReadInt32();
        for (int i = 0; i < mCnt; ++i)
        {
            var m = new PrepMaterial
            {
                BaseColorFactor = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle(), br.ReadSingle()],
                MetallicFactor = br.ReadSingle(),
                RoughnessFactor = br.ReadSingle(),
                EmissiveFactor = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()],
                BaseColorImg = br.ReadInt32(), MrImg = br.ReadInt32(), EmImg = br.ReadInt32(),
                WrapS = br.ReadInt32(), WrapT = br.ReadInt32(),
                MrWrapS = br.ReadInt32(), MrWrapT = br.ReadInt32(),
                EmWrapS = br.ReadInt32(), EmWrapT = br.ReadInt32(),
                AlphaMode = br.ReadString(), AlphaCutoff = br.ReadSingle()
            };
            b.Materials.Add(m);
        }
        int vCnt = br.ReadInt32();
        b.Views = new ViewCam[vCnt];
        for (int i = 0; i < vCnt; ++i)
            b.Views[i] = new ViewCam { Eye = ReadVec(br), Forward = ReadVec(br), Right = ReadVec(br), Up = ReadVec(br), TanHalfFov = br.ReadDouble() };
        int cCnt = br.ReadInt32();
        for (int i = 0; i < cCnt; ++i)
        {
            var c = new PrepCase { Name = br.ReadString(), UvStatus = br.ReadString(), UvCoverage = br.ReadDouble(), UvCharts = br.ReadInt32(), UvMs = br.ReadInt64() };
            if (br.ReadBoolean()) c.Mesh = ReadMesh(br);
            b.Cases.Add(c);
        }
        return b;
    }

    static void WriteVec(BinaryWriter bw, Vector3d v) { bw.Write(v.x); bw.Write(v.y); bw.Write(v.z); }
    static Vector3d ReadVec(BinaryReader br) => new(br.ReadDouble(), br.ReadDouble(), br.ReadDouble());

    static void WriteMesh(BinaryWriter bw, DMesh3 m)
    {
        bw.Write(m.HasVertexUVs);
        bw.Write(m.VertexCount);
        var map = new int[m.MaxVertexID]; Array.Fill(map, -1);
        int idx = 0;
        foreach (int vid in m.VertexIndices())
        {
            map[vid] = idx++;
            WriteVec(bw, m.GetVertex(vid));
            if (m.HasVertexUVs) { var uv = m.GetVertexUV(vid); bw.Write(uv.x); bw.Write(uv.y); }
        }
        bw.Write(m.TriangleCount);
        foreach (int tid in m.TriangleIndices())
        {
            Index3i t = m.GetTriangle(tid);
            bw.Write(map[t.a]); bw.Write(map[t.b]); bw.Write(map[t.c]);
        }
    }

    static DMesh3 ReadMesh(BinaryReader br)
    {
        bool hasUv = br.ReadBoolean();
        int vc = br.ReadInt32();
        var m = new DMesh3(false, false, hasUv, false);
        for (int i = 0; i < vc; ++i)
        {
            var info = new NewVertexInfo(ReadVec(br));
            if (hasUv) { info.bHaveUV = true; info.uv = new Vector2f(br.ReadSingle(), br.ReadSingle()); }
            m.AppendVertex(info);
        }
        int tc = br.ReadInt32();
        for (int i = 0; i < tc; ++i) m.AppendTriangle(br.ReadInt32(), br.ReadInt32(), br.ReadInt32());
        return m;
    }

    static ViewCam[] Build12Views(AxisAlignedBox3d bounds)
    {
        Vector3d center = bounds.Center;
        double radius = 0.5 * bounds.DiagonalLength; if (!(radius > 0)) radius = 1.0;
        double fovRad = 40.0 * Math.PI / 180.0, tanHalf = Math.Tan(fovRad * 0.5);
        double dist = (radius / Math.Sin(fovRad * 0.5)) * 1.12;
        var dirs = new List<(double az, double el)>();
        for (int i = 0; i < 8; ++i) dirs.Add((i * 45.0, 15.0));
        dirs.Add((45.0, -30.0)); dirs.Add((225.0, -30.0)); dirs.Add((0.0, 80.0)); dirs.Add((0.0, -80.0));
        var cams = new ViewCam[dirs.Count];
        for (int i = 0; i < dirs.Count; ++i)
        {
            double az = dirs[i].az * Math.PI / 180.0, el = dirs[i].el * Math.PI / 180.0;
            Vector3d off = new(Math.Cos(el) * Math.Sin(az), Math.Sin(el), Math.Cos(el) * Math.Cos(az));
            Vector3d eye = center + off * dist;
            Vector3d fwd = (center - eye).Normalized;
            Vector3d right = fwd.Cross(Vector3d.AxisY).Normalized;
            Vector3d up = right.Cross(fwd).Normalized;
            cams[i] = new ViewCam { Eye = eye, Forward = fwd, Right = right, Up = up, TanHalfFov = tanHalf };
        }
        return cams;
    }

    static double Edge(Vector2d a, Vector2d b, Vector2d p) => (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);

    static double SrgbToLin(byte b)
    {
        double c = b / 255.0;
        return c <= 0.04045 ? c / 12.92 : Math.Pow((c + 0.055) / 1.055, 2.4);
    }

    static byte LinToSrgb(double x)
    {
        x = Math.Clamp(x, 0.0, 1.0);
        double s = x <= 0.0031308 ? 12.92 * x : 1.055 * Math.Pow(x, 1.0 / 2.4) - 0.055;
        return (byte)Math.Clamp((int)Math.Round(s * 255.0), 0, 255);
    }

    static double ApplyWrap(double t, int mode)
    {
        if (!double.IsFinite(t)) return 0;
        if (mode == 33071) return Math.Clamp(t, 0.0, 1.0);
        if (mode == 33648)
        {
            double m = t - 2.0 * Math.Floor(t * 0.5);
            return m <= 1.0 ? m : 2.0 - m;
        }
        double r = t - Math.Floor(t);
        return r < 0 ? r + 1.0 : r;
    }

    static int WrapPx(int p, int size, int mode)
    {
        if (mode == 33071) return Math.Clamp(p, 0, size - 1);
        int m = p % size;
        return m < 0 ? m + size : m;
    }

    static Vector4d SampleImgLinear(LoadedImage img, double u, double v, int ws, int wt)
    {
        double su = ApplyWrap(u, ws), sv = ApplyWrap(v, wt);
        double fx = su * img.Width - 0.5, fy = sv * img.Height - 0.5;
        int x0 = (int)Math.Floor(fx), y0 = (int)Math.Floor(fy);
        double tx = fx - x0, ty = fy - y0;
        int ix0 = WrapPx(x0, img.Width, ws), ix1 = WrapPx(x0 + 1, img.Width, ws);
        int iy0 = WrapPx(y0, img.Height, wt), iy1 = WrapPx(y0 + 1, img.Height, wt);
        Vector4d Read(int x, int y)
        {
            int idx = (y * img.Width + x) * 4;
            return new Vector4d(SrgbToLin(img.Data[idx]), SrgbToLin(img.Data[idx + 1]), SrgbToLin(img.Data[idx + 2]), img.Data[idx + 3] / 255.0);
        }
        return (Read(ix0, iy0) * (1 - tx) + Read(ix1, iy0) * tx) * (1 - ty)
             + (Read(ix0, iy1) * (1 - tx) + Read(ix1, iy1) * tx) * ty;
    }

    static byte[][] RenderOrigViews(DMesh3 mesh, int[] triMat, List<PrepMaterial> mats, Dictionary<int, LoadedImage> imgs, ViewCam[] views, int res)
    {
        var frames = new byte[views.Length][];
        for (int vi = 0; vi < views.Length; ++vi)
        {
            ViewCam cam = views[vi];
            var fb = new byte[res * res * 4];
            var zbuf = new double[res * res];
            Array.Fill(zbuf, double.PositiveInfinity);
            double invS = 1.0 / cam.TanHalfFov, half = 0.5 * res;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d v0 = mesh.GetVertex(tv.a) - cam.Eye, v1 = mesh.GetVertex(tv.b) - cam.Eye, v2 = mesh.GetVertex(tv.c) - cam.Eye;
                double z0 = v0.Dot(cam.Forward), z1 = v1.Dot(cam.Forward), z2 = v2.Dot(cam.Forward);
                if (z0 <= 1e-6 || z1 <= 1e-6 || z2 <= 1e-6) continue;
                double iz0 = 1.0 / z0, iz1 = 1.0 / z1, iz2 = 1.0 / z2;
                Vector2d s0 = new((v0.Dot(cam.Right) * iz0 * invS + 1.0) * half, (1.0 - v0.Dot(cam.Up) * iz0 * invS) * half);
                Vector2d s1 = new((v1.Dot(cam.Right) * iz1 * invS + 1.0) * half, (1.0 - v1.Dot(cam.Up) * iz1 * invS) * half);
                Vector2d s2 = new((v2.Dot(cam.Right) * iz2 * invS + 1.0) * half, (1.0 - v2.Dot(cam.Up) * iz2 * invS) * half);
                double area2 = Edge(s0, s1, s2); if (area2 == 0 || !double.IsFinite(area2)) continue;
                bool swap = area2 < 0; Vector2d a = s0, b = swap ? s2 : s1, c = swap ? s1 : s2; double invA = 1.0 / (swap ? -area2 : area2);
                int x0 = Math.Max(0, (int)Math.Floor(Math.Min(s0.x, Math.Min(s1.x, s2.x))));
                int x1 = Math.Min(res - 1, (int)Math.Floor(Math.Max(s0.x, Math.Max(s1.x, s2.x))));
                int y0 = Math.Max(0, (int)Math.Floor(Math.Min(s0.y, Math.Min(s1.y, s2.y))));
                int y1 = Math.Min(res - 1, (int)Math.Floor(Math.Max(s0.y, Math.Max(s1.y, s2.y))));
                Vector2d uv0 = mesh.HasVertexUVs ? (Vector2d)mesh.GetVertexUV(tv.a) : Vector2d.Zero;
                Vector2d uv1 = mesh.HasVertexUVs ? (Vector2d)mesh.GetVertexUV(tv.b) : Vector2d.Zero;
                Vector2d uv2 = mesh.HasVertexUVs ? (Vector2d)mesh.GetVertexUV(tv.c) : Vector2d.Zero;
                int matIdx = tid < triMat.Length ? triMat[tid] : 0;
                PrepMaterial m = mats[Math.Clamp(matIdx, 0, mats.Count - 1)];
                for (int y = y0; y <= y1; ++y)
                {
                    double py = y + 0.5; int row = y * res;
                    for (int x = x0; x <= x1; ++x)
                    {
                        Vector2d p = new(x + 0.5, py);
                        double e0 = Edge(a, b, p); if (e0 < 0) continue;
                        double e1 = Edge(b, c, p); if (e1 < 0) continue;
                        double e2 = Edge(c, a, p); if (e2 < 0) continue;
                        double w0 = e1 * invA, w1 = (swap ? e0 : e2) * invA, w2 = (swap ? e2 : e0) * invA;
                        double z = 1.0 / (w0 * iz0 + w1 * iz1 + w2 * iz2);
                        int pix = row + x; if (z >= zbuf[pix]) continue;
                        double u = (w0 * uv0.x * iz0 + w1 * uv1.x * iz1 + w2 * uv2.x * iz2) * z;
                        double v = (w0 * uv0.y * iz0 + w1 * uv1.y * iz1 + w2 * uv2.y * iz2) * z;
                        Vector4d col = new(m.BaseColorFactor[0], m.BaseColorFactor[1], m.BaseColorFactor[2], m.BaseColorFactor[3]);
                        if (m.BaseColorImg >= 0 && imgs.TryGetValue(m.BaseColorImg, out LoadedImage? img))
                        {
                            Vector4d tc = SampleImgLinear(img, u, v, m.WrapS, m.WrapT);
                            col = new(tc.x * col.x, tc.y * col.y, tc.z * col.z, tc.w * col.w);
                        }
                        if (m.AlphaMode == "MASK" && col.w < m.AlphaCutoff) continue;
                        zbuf[pix] = z;
                        int d = pix * 4;
                        fb[d] = LinToSrgb(col.x); fb[d + 1] = LinToSrgb(col.y); fb[d + 2] = LinToSrgb(col.z); fb[d + 3] = 255;
                    }
                }
            }
            frames[vi] = fb;
        }
        return frames;
    }

    static byte[][] RenderBakedViews(DMesh3 mesh, byte[] baked, bool[] covMask, bool[] uncMask, int bw, int bh, ViewCam[] views, int res)
    {
        var frames = new byte[views.Length][];
        for (int vi = 0; vi < views.Length; ++vi)
        {
            ViewCam cam = views[vi];
            var fb = new byte[res * res * 4];
            var zbuf = new double[res * res];
            Array.Fill(zbuf, double.PositiveInfinity);
            double invS = 1.0 / cam.TanHalfFov, half = 0.5 * res;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d v0 = mesh.GetVertex(tv.a) - cam.Eye, v1 = mesh.GetVertex(tv.b) - cam.Eye, v2 = mesh.GetVertex(tv.c) - cam.Eye;
                double z0 = v0.Dot(cam.Forward), z1 = v1.Dot(cam.Forward), z2 = v2.Dot(cam.Forward);
                if (z0 <= 1e-6 || z1 <= 1e-6 || z2 <= 1e-6) continue;
                double iz0 = 1.0 / z0, iz1 = 1.0 / z1, iz2 = 1.0 / z2;
                Vector2d s0 = new((v0.Dot(cam.Right) * iz0 * invS + 1.0) * half, (1.0 - v0.Dot(cam.Up) * iz0 * invS) * half);
                Vector2d s1 = new((v1.Dot(cam.Right) * iz1 * invS + 1.0) * half, (1.0 - v1.Dot(cam.Up) * iz1 * invS) * half);
                Vector2d s2 = new((v2.Dot(cam.Right) * iz2 * invS + 1.0) * half, (1.0 - v2.Dot(cam.Up) * iz2 * invS) * half);
                double area2 = Edge(s0, s1, s2); if (area2 == 0 || !double.IsFinite(area2)) continue;
                bool swap = area2 < 0; Vector2d a = s0, b = swap ? s2 : s1, c = swap ? s1 : s2; double invA = 1.0 / (swap ? -area2 : area2);
                int x0 = Math.Max(0, (int)Math.Floor(Math.Min(s0.x, Math.Min(s1.x, s2.x))));
                int x1 = Math.Min(res - 1, (int)Math.Floor(Math.Max(s0.x, Math.Max(s1.x, s2.x))));
                int y0 = Math.Max(0, (int)Math.Floor(Math.Min(s0.y, Math.Min(s1.y, s2.y))));
                int y1 = Math.Min(res - 1, (int)Math.Floor(Math.Max(s0.y, Math.Max(s1.y, s2.y))));
                Vector2d uv0 = (Vector2d)mesh.GetVertexUV(tv.a);
                Vector2d uv1 = (Vector2d)mesh.GetVertexUV(tv.b);
                Vector2d uv2 = (Vector2d)mesh.GetVertexUV(tv.c);
                for (int y = y0; y <= y1; ++y)
                {
                    double py = y + 0.5; int row = y * res;
                    for (int x = x0; x <= x1; ++x)
                    {
                        Vector2d p = new(x + 0.5, py);
                        double e0 = Edge(a, b, p); if (e0 < 0) continue;
                        double e1 = Edge(b, c, p); if (e1 < 0) continue;
                        double e2 = Edge(c, a, p); if (e2 < 0) continue;
                        double w0 = e1 * invA, w1 = (swap ? e0 : e2) * invA, w2 = (swap ? e2 : e0) * invA;
                        double z = 1.0 / (w0 * iz0 + w1 * iz1 + w2 * iz2);
                        int pix = row + x; if (z >= zbuf[pix]) continue;
                        double u = (w0 * uv0.x * iz0 + w1 * uv1.x * iz1 + w2 * uv2.x * iz2) * z;
                        double v = (w0 * uv0.y * iz0 + w1 * uv1.y * iz1 + w2 * uv2.y * iz2) * z;
                        double su = Math.Clamp(u, 0, 1) * bw - 0.5, sv = Math.Clamp(v, 0, 1) * bh - 0.5;
                        int xA = Math.Clamp((int)Math.Floor(su), 0, bw - 1), yA = Math.Clamp((int)Math.Floor(sv), 0, bh - 1);
                        int xB = Math.Clamp(xA + 1, 0, bw - 1), yB = Math.Clamp(yA + 1, 0, bh - 1);
                        double fx = Math.Clamp(su - xA, 0, 1), fy = Math.Clamp(sv - yA, 0, 1);
                        int i00 = (yA * bw + xA) * 4, i10 = (yA * bw + xB) * 4, i01 = (yB * bw + xA) * 4, i11 = (yB * bw + xB) * 4;
                        byte r = (byte)Math.Clamp((int)Math.Round((baked[i00] * (1 - fx) + baked[i10] * fx) * (1 - fy) + (baked[i01] * (1 - fx) + baked[i11] * fx) * fy), 0, 255);
                        byte g = (byte)Math.Clamp((int)Math.Round((baked[i00 + 1] * (1 - fx) + baked[i10 + 1] * fx) * (1 - fy) + (baked[i01 + 1] * (1 - fx) + baked[i11 + 1] * fx) * fy), 0, 255);
                        byte bl = (byte)Math.Clamp((int)Math.Round((baked[i00 + 2] * (1 - fx) + baked[i10 + 2] * fx) * (1 - fy) + (baked[i01 + 2] * (1 - fx) + baked[i11 + 2] * fx) * fy), 0, 255);
                        int nx = Math.Clamp((int)Math.Round(su), 0, bw - 1), ny = Math.Clamp((int)Math.Round(sv), 0, bh - 1);
                        int ti = ny * bw + nx;
                        byte flag = covMask[ti] ? (byte)1 : (uncMask[ti] ? (byte)2 : (byte)3);
                        zbuf[pix] = z;
                        int d = pix * 4;
                        fb[d] = r; fb[d + 1] = g; fb[d + 2] = bl; fb[d + 3] = flag;
                    }
                }
            }
            frames[vi] = fb;
        }
        return frames;
    }
}
