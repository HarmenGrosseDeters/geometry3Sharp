using System.Diagnostics;
using System.Text.Json;
using g3;
using gs;

namespace TextureTransferBench;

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
    public int origWidth { get; set; }
    public int origHeight { get; set; }
    public bool resized { get; set; }
}

class MetaMaterial
{
    public int index { get; set; }
    public string name { get; set; } = "";
    public double[] baseColorFactor { get; set; } = [1, 1, 1, 1];
    public double metallicFactor { get; set; } = 1.0;
    public double roughnessFactor { get; set; } = 1.0;
    public double[] emissiveFactor { get; set; } = [0, 0, 0];
    public MetaImage? baseColorImage { get; set; }
    public MetaImage? metallicRoughnessImage { get; set; }
    public MetaImage? emissiveImage { get; set; }
    public int wrapS { get; set; } = 10497;
    public int wrapT { get; set; } = 10497;
    public string alphaMode { get; set; } = "OPAQUE";
    public double alphaCutoff { get; set; } = 0.5;
    public bool doubleSided { get; set; }
}

sealed class RgbaImage
{
    public int Width;
    public int Height;
    public byte[] Data = Array.Empty<byte>();

    public static RgbaImage Load(string path, int w, int h) =>
        new() { Width = w, Height = h, Data = File.ReadAllBytes(path) };

    public Vector4d SampleLinear(double u, double v, int wrapS, int wrapT)
    {
        double su = ApplyWrap(u, wrapS), sv = ApplyWrap(v, wrapT);
        double fx = su * Width - 0.5, fy = sv * Height - 0.5;
        int x0 = (int)Math.Floor(fx), y0 = (int)Math.Floor(fy);
        double tx = fx - x0, ty = fy - y0;
        int ix0 = WrapPixel(x0, Width, wrapS), ix1 = WrapPixel(x0 + 1, Width, wrapS);
        int iy0 = WrapPixel(y0, Height, wrapT), iy1 = WrapPixel(y0 + 1, Height, wrapT);
        Vector4d c00 = ReadLinear(ix0, iy0), c10 = ReadLinear(ix1, iy0);
        Vector4d c01 = ReadLinear(ix0, iy1), c11 = ReadLinear(ix1, iy1);
        return (c00 * (1 - tx) + c10 * tx) * (1 - ty) + (c01 * (1 - tx) + c11 * tx) * ty;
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

    static int WrapPixel(int p, int size, int mode)
    {
        if (mode == 33071) return Math.Clamp(p, 0, size - 1);
        int m = p % size;
        return m < 0 ? m + size : m;
    }

    Vector4d ReadLinear(int x, int y)
    {
        int i = (y * Width + x) * 4;
        return new Vector4d(
            SrgbToLinear(Data[i] / 255.0),
            SrgbToLinear(Data[i + 1] / 255.0),
            SrgbToLinear(Data[i + 2] / 255.0),
            Data[i + 3] / 255.0);
    }

    public static double SrgbToLinear(double s)
    {
        s = Math.Clamp(s, 0.0, 1.0);
        return s <= 0.04045 ? s / 12.92 : Math.Pow((s + 0.055) / 1.055, 2.4);
    }

    public static byte LinearToSrgbByte(double l)
    {
        l = Math.Clamp(l, 0.0, 1.0);
        double s = l <= 0.0031308 ? l * 12.92 : 1.055 * Math.Pow(l, 1.0 / 2.4) - 0.055;
        return (byte)Math.Clamp((int)Math.Round(s * 255.0), 0, 255);
    }
}

sealed class SourceModel
{
    public DMesh3 Merged = new(true, false, true, true);
    public int[] TriMat = Array.Empty<int>();
    public List<MetaMaterial> Materials = new();
    public Dictionary<int, RgbaImage> Images = new();
    public DMeshAABBTree3 Tree = null!;
    public Vector3d[] TriNormals = Array.Empty<Vector3d>();
    public AxisAlignedBox3d Bounds;
    public double Diag;
    public int MeshCount;
    public int OriginalVerts;
    public int OriginalTris;
    public int RawComponents;
    public int UniquePositions;
    public int DistinctMatsUsed;
    public int OutOfUnitUvTris;

    public Vector4d SampleBaseColorLinear(int matIdx, Vector2d uv)
    {
        if (matIdx < 0 || matIdx >= Materials.Count) return new Vector4d(1, 1, 1, 1);
        MetaMaterial m = Materials[matIdx];
        double r = m.baseColorFactor.Length > 0 ? m.baseColorFactor[0] : 1.0;
        double g = m.baseColorFactor.Length > 1 ? m.baseColorFactor[1] : 1.0;
        double b = m.baseColorFactor.Length > 2 ? m.baseColorFactor[2] : 1.0;
        double a = m.baseColorFactor.Length > 3 ? m.baseColorFactor[3] : 1.0;
        if (m.baseColorImage != null && Images.TryGetValue(m.baseColorImage.index, out RgbaImage? img))
        {
            Vector4d tex = img.SampleLinear(uv.x, uv.y, m.wrapS, m.wrapT);
            return new Vector4d(tex.x * r, tex.y * g, tex.z * b, tex.w * a);
        }
        return new Vector4d(r, g, b, a);
    }
}

sealed class Program
{
    const int BakeRes = 1024;
    const int ViewRes = 256;
    const int DilatePx = 8;

    static int Main(string[] args)
    {
        string? dataDir = GetArg(args, "--data-dir");
        if (string.IsNullOrEmpty(dataDir))
        {
            Console.Error.WriteLine("Missing --data-dir");
            return 2;
        }
        string mode = GetArg(args, "--mode") ?? "bake";
        string weldMode = GetArg(args, "--weld") ?? "exact";
        string bakeMode = GetArg(args, "--bake-mode") ?? "ray";
        string? onlyId = GetArg(args, "--only");
        string outTag = GetArg(args, "--out-tag") ?? "run";
        int uvTimeoutSec = int.Parse(GetArg(args, "--uv-timeout") ?? "120");
        int repairTimeoutSec = int.Parse(GetArg(args, "--repair-timeout") ?? "90");

        using JsonDocument mdoc = JsonDocument.Parse(File.ReadAllText(Path.Combine(dataDir, "manifest.json")));
        JsonElement selected = mdoc.RootElement.GetProperty("selected");

        if (mode == "roundtrip")
        {
            RunRoundTrip(dataDir, selected, outTag);
            return 0;
        }

        RunBake(dataDir, selected, weldMode, bakeMode, onlyId, outTag, uvTimeoutSec, repairTimeoutSec);
        return 0;
    }

    static string? GetArg(string[] args, string name)
    {
        for (int i = 0; i + 1 < args.Length; ++i)
            if (args[i] == name) return args[i + 1];
        return null;
    }

    static void RunRoundTrip(string dataDir, JsonElement selected, string outTag)
    {
        var models = new List<object>();
        int okRead = 0, allTexRead = 0, okWrite = 0, allTexRT = 0;
        foreach (JsonElement el in selected.EnumerateArray())
        {
            string id = el.GetProperty("id").GetString()!;
            int idx = el.GetProperty("idx").GetInt32();
            string file = el.GetProperty("file").GetString()!;
            int expImgs = el.GetProperty("images").GetInt32();
            int expRefs = el.GetProperty("tex_refs").GetInt32();
            string path = Path.Combine(dataDir, "models", file);

            var builder = new DMesh3Builder();
            var warnings = new List<string>();
            var reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            IOReadResult rr;
            using (var fs = File.OpenRead(path))
                rr = reader.Read(fs, new ReadOptions { ReadMaterials = true }, builder);

            int texUris = 0;
            foreach (PbrMaterial pm in builder.Materials.OfType<PbrMaterial>())
            {
                if (!string.IsNullOrEmpty(pm.BaseColorTextureUri)) texUris++;
                if (!string.IsNullOrEmpty(pm.MetallicRoughnessTextureUri)) texUris++;
                if (!string.IsNullOrEmpty(pm.NormalTextureUri)) texUris++;
                if (!string.IsNullOrEmpty(pm.OcclusionTextureUri)) texUris++;
                if (!string.IsNullOrEmpty(pm.EmissiveTextureUri)) texUris++;
            }
            int embWarn = warnings.Count(w => w.Contains("embedded", StringComparison.OrdinalIgnoreCase));
            bool hasAllRead = rr.code == IOCode.Ok && texUris >= expRefs && embWarn == 0;
            if (rr.code == IOCode.Ok) okRead++;
            if (hasAllRead) allTexRead++;

            var vMeshes = new List<WriteMesh>();
            for (int mi = 0; mi < builder.Meshes.Count; ++mi)
            {
                var wm = new WriteMesh(builder.Meshes[mi], $"mesh_{mi}");
                int ma = mi < builder.MaterialAssignment.Count ? builder.MaterialAssignment[mi] : -1;
                if (ma >= 0 && ma < builder.Materials.Count)
                    wm.Materials = new List<GenericMaterial> { builder.Materials[ma] };
                vMeshes.Add(wm);
            }
            using var ms = new MemoryStream();
            var writer = new GLTFWriter { WriteMaterials = true };
            IOWriteResult wr = writer.WriteGLB(ms, vMeshes, new WriteOptions { bWriteMaterials = true, bPerVertexNormals = true, bPerVertexUVs = true, bPerVertexColors = true });
            bool writeOk = wr.code == IOCode.Ok;
            if (writeOk) okWrite++;

            int outImgs = 0, outBv = 0, outUri = 0, reTexUris = 0;
            bool reReadOk = false;
            if (writeOk)
            {
                byte[] outBytes = ms.ToArray();
                (outImgs, outBv, outUri) = InspectGlbImages(outBytes);
                var b2 = new DMesh3Builder();
                var r2 = new GLTFReader { ReadMaterials = true };
                using (var rms = new MemoryStream(outBytes))
                    reReadOk = r2.Read(rms, new ReadOptions { ReadMaterials = true }, b2).code == IOCode.Ok;
                foreach (PbrMaterial pm in b2.Materials.OfType<PbrMaterial>())
                {
                    if (!string.IsNullOrEmpty(pm.BaseColorTextureUri)) reTexUris++;
                    if (!string.IsNullOrEmpty(pm.MetallicRoughnessTextureUri)) reTexUris++;
                    if (!string.IsNullOrEmpty(pm.NormalTextureUri)) reTexUris++;
                    if (!string.IsNullOrEmpty(pm.OcclusionTextureUri)) reTexUris++;
                    if (!string.IsNullOrEmpty(pm.EmissiveTextureUri)) reTexUris++;
                }
            }
            bool hasAllRT = writeOk && reReadOk && outImgs >= expImgs && reTexUris >= expRefs;
            if (hasAllRT) allTexRT++;
            Console.WriteLine($"RT [{idx:D4}] {id[..8]}: read={rr.code} tex={texUris}/{expRefs} embWarn={embWarn} | write={wr.code} outImgs={outImgs}(bv={outBv},uri={outUri}) reRead={reReadOk} reTex={reTexUris}");
            models.Add(new { idx, id, read_ok = rr.code == IOCode.Ok, tex_uris_read = texUris, expected_refs = expRefs, expected_images = expImgs, emb_warn = embWarn, write_ok = writeOk, out_imgs = outImgs, out_bv = outBv, out_uri = outUri, re_read_ok = reReadOk, re_tex_uris = reTexUris, all_read = hasAllRead, all_rt = hasAllRT });
        }
        int total = models.Count;
        Console.WriteLine($"RT SUMMARY: readOk={okRead}/{total} allTexRead={allTexRead}/{total} writeOk={okWrite}/{total} allTexRT={allTexRT}/{total}");
        File.WriteAllText(Path.Combine(dataDir, $"roundtrip_{outTag}.json"), JsonSerializer.Serialize(new { okRead, allTexRead, okWrite, allTexRT, total, models }, new JsonSerializerOptions { WriteIndented = true }));
    }

    static (int imgs, int bv, int uri) InspectGlbImages(byte[] data)
    {
        if (data.Length < 20) return (0, 0, 0);
        uint jsonLen = BitConverter.ToUInt32(data, 12);
        using var doc = JsonDocument.Parse(System.Text.Encoding.UTF8.GetString(data, 20, (int)jsonLen));
        if (!doc.RootElement.TryGetProperty("images", out var imEl)) return (0, 0, 0);
        int imgs = 0, bv = 0, uri = 0;
        foreach (var im in imEl.EnumerateArray())
        {
            imgs++;
            if (im.TryGetProperty("bufferView", out _)) bv++;
            else if (im.TryGetProperty("uri", out _)) uri++;
        }
        return (imgs, bv, uri);
    }

    static void RunBake(string dataDir, JsonElement selected, string weldMode, string bakeMode, string? onlyId, string outTag, int uvTimeoutSec, int repairTimeoutSec)
    {
        string resDir = Path.Combine(dataDir, $"results_{outTag}");
        string renderDir = Path.Combine(dataDir, $"renders_{outTag}");
        Directory.CreateDirectory(resDir);
        Directory.CreateDirectory(renderDir);

        foreach (JsonElement el in selected.EnumerateArray())
        {
            string id = el.GetProperty("id").GetString()!;
            if (onlyId != null && !id.StartsWith(onlyId, StringComparison.OrdinalIgnoreCase)) continue;
            int idx = el.GetProperty("idx").GetInt32();
            string mdir = Path.Combine(dataDir, "extracted", id);
            var meta = JsonSerializer.Deserialize<MetaModel>(File.ReadAllText(Path.Combine(mdir, "meta.json")))!;
            SourceModel src = LoadSourceModel(meta, mdir);

            var (targetBase, weldStats) = weldMode == "exact" ? WeldExactPositions(src.Merged) : (new DMesh3(src.Merged), new { mode = "none", raw_verts = src.OriginalVerts, unique_pos = src.UniquePositions, welded_verts = src.OriginalVerts, raw_tris = src.OriginalTris, welded_tris = src.OriginalTris, raw_comps = src.RawComponents, welded_comps = src.RawComponents, split_copies = 0 });
            Console.WriteLine($"  [{idx:D4}] {id[..8]}: raw(V={src.OriginalVerts}, T={src.OriginalTris}, C={src.RawComponents}) -> uniquePos={src.UniquePositions} -> target(V={targetBase.VertexCount}, T={targetBase.TriangleCount}, C={CountComponents(targetBase)}) mats={src.DistinctMatsUsed}/{src.Materials.Count}");

            ViewCam[] views = Build12Views(src.Bounds);
            byte[][] origFrames = RenderViews(src.Merged, src.TriMat, src.Materials, src.Images, null, 0, 0, views, ViewRes, true);
            var stripRows = new List<(string label, byte[][] frames)> { ("orig", origFrames) };

            var cases = new Dictionary<string, object>();
            string outJson = Path.Combine(resDir, $"{id[..8]}.json");
            void SaveNow()
            {
                var docObj = new
                {
                    idx, id, weld_mode = weldMode, bake_mode = bakeMode,
                    original = new { meshes = src.MeshCount, verts = src.OriginalVerts, unique_pos = src.UniquePositions, tris = src.OriginalTris, comps = src.RawComponents, distinct_mats = src.DistinctMatsUsed, total_mats = src.Materials.Count, out_of_unit_uv_tris = src.OutOfUnitUvTris, diag = src.Diag },
                    weld = weldStats,
                    cases
                };
                File.WriteAllText(outJson, JsonSerializer.Serialize(docObj, new JsonSerializerOptions { WriteIndented = true }));
            }

            // Case (a): unchanged target (welded if weld==exact) + UVAtlasGenerator
            bool leakedThread = false;
            cases["a_unchanged_reuv"] = RunCase("a", src, new DMesh3(targetBase), isUnchanged: true, bakeMode, views, origFrames, stripRows, uvTimeoutSec, out bool ltA);
            leakedThread |= ltA;
            SaveNow();

            // Case (b): Reducer to 25% + UVAtlasGenerator
            var redMesh = new DMesh3(targetBase);
            int targetTris = Math.Max(4, targetBase.TriangleCount / 4);
            var swRed = Stopwatch.StartNew();
            bool redOk = true; string redErr = "";
            try { if (redMesh.TriangleCount > 4) new Reducer(redMesh).ReduceToTriangleCount(targetTris); }
            catch (Exception e) { redOk = false; redErr = e.Message; }
            swRed.Stop();
            Console.WriteLine($"  [b] Reducer target={targetTris} actual={redMesh.TriangleCount} ok={redOk} ms={swRed.ElapsedMilliseconds} err={redErr}");
            if (redOk && redMesh.TriangleCount > 0)
                cases["b_reduced_25pct"] = RunCase("b", src, redMesh, isUnchanged: false, bakeMode, views, origFrames, stripRows, uvTimeoutSec, out bool ltB,
                    prepInfo: new { target_tris = targetTris, actual_tris = redMesh.TriangleCount, prep_ms = swRed.ElapsedMilliseconds, prep_err = redErr });
            else
                cases["b_reduced_25pct"] = new { status = "failed", failed_reason = "reducer_failed", target_tris = targetTris, actual_tris = redMesh.TriangleCount, prep_ms = swRed.ElapsedMilliseconds, prep_err = redErr };
            leakedThread |= false;
            SaveNow();

            // Case (c): MeshRobustRepair + UVAtlasGenerator
            var repMesh = new DMesh3(targetBase);
            var swRep = Stopwatch.StartNew();
            bool repOk = false, repTimedOut = false;
            string repPath = "", repReason = "", repNotClean = "", repErr = "";
            try
            {
                var repair = new MeshRobustRepair(repMesh);
                repair.CancelF = () => { if (swRep.Elapsed.TotalSeconds > repairTimeoutSec) { repTimedOut = true; return true; } return false; };
                repOk = repair.Apply();
                repPath = repair.ResultPath.ToString();
                repReason = repair.ResultReason ?? "";
                if (repOk && repMesh.TriangleCount > 0)
                    repNotClean = MeshRobustRepair.NotCleanReason(repMesh, checkSelfIntersections: false);
            }
            catch (Exception e) { repErr = e.Message; }
            swRep.Stop();
            Console.WriteLine($"  [c] Repair ok={repOk} path={repPath} tris={repMesh.TriangleCount} timedOut={repTimedOut} notClean='{repNotClean}' reason='{repReason}' ms={swRep.ElapsedMilliseconds} err='{repErr}'");
            if (repOk && repMesh.TriangleCount > 0)
                cases["c_repaired"] = RunCase("c", src, repMesh, isUnchanged: false, bakeMode, views, origFrames, stripRows, uvTimeoutSec, out bool ltC,
                    prepInfo: new { repair_ok = repOk, repair_path = repPath, repair_reason = repReason, repair_not_clean = repNotClean, actual_tris = repMesh.TriangleCount, prep_ms = swRep.ElapsedMilliseconds, timed_out = repTimedOut, prep_err = repErr });
            else
                cases["c_repaired"] = new { status = "failed", failed_reason = repTimedOut ? "repair_timeout" : "repair_refused", repair_ok = repOk, repair_path = repPath, repair_reason = repReason, actual_tris = repMesh.TriangleCount, prep_ms = swRep.ElapsedMilliseconds, timed_out = repTimedOut, prep_err = repErr };
            SaveNow();

            SaveContactSheetRaw(Path.Combine(renderDir, $"{idx:D4}_{id[..8]}.raw"), stripRows, ViewRes);

            // If any UVAtlasGenerator thread timed out, exit cleanly now so it stops burning CPU.
            if (leakedThread || cases.Values.Any(v => JsonSerializer.Serialize(v).Contains("\"uv_timeout\"")))
                Environment.Exit(0);
        }
    }

    static object RunCase(
        string tag,
        SourceModel src,
        DMesh3 targetMesh,
        bool isUnchanged,
        string bakeMode,
        ViewCam[] views,
        byte[][] origFrames,
        List<(string label, byte[][] frames)> stripRows,
        int uvTimeoutSec,
        out bool timedOut,
        object? prepInfo = null)
    {
        timedOut = false;
        int targetComps = CountComponents(targetMesh);
        var swUv = Stopwatch.StartNew();
        var uvGen = new UVAtlasGenerator(targetMesh) { Pack = true, Padding = 0.005 };
        bool uvOk = false;
        string uvErr = "";
        try
        {
            var t = Task.Run(() => uvGen.Compute());
            if (!t.Wait(TimeSpan.FromSeconds(uvTimeoutSec)))
            {
                timedOut = true;
                uvErr = $"timeout_{uvTimeoutSec}s";
            }
            else
            {
                uvOk = t.Result;
                uvErr = uvGen.Error ?? "";
            }
        }
        catch (Exception e) { uvErr = e.Message; }
        swUv.Stop();

        bool hasAtlas = !timedOut && uvGen.AtlasMesh != null && uvGen.UV != null && uvGen.Status != UVAtlasStatus.Failed;
        double cov = hasAtlas ? uvGen.Coverage : 0.0;
        bool failedLowCov = hasAtlas && cov < 0.10;
        string failReason = timedOut ? "uv_timeout" : !hasAtlas ? "uv_failed" : failedLowCov ? "coverage_below_10pct" : "";

        Console.WriteLine($"  [{tag}] UV status={(timedOut ? "TIMEOUT" : uvGen.Status.ToString())} ok={uvOk} comps={targetComps} charts={uvGen.ChartCount}(over={uvGen.ChartsOverLimit}) cov={cov:F3} pad={uvGen.AchievedPadding:F5}(lowered={uvGen.PaddingLowered}) floatDef={uvGen.FloatRoundingDefects} ms={swUv.ElapsedMilliseconds} fail={failReason} err={uvErr}");

        if (!hasAtlas || failedLowCov)
        {
            return new
            {
                status = "failed",
                failed_reason = failReason,
                prep = prepInfo,
                uv = new
                {
                    status = timedOut ? "Timeout" : uvGen.Status.ToString(),
                    error = uvErr,
                    ms = swUv.ElapsedMilliseconds,
                    target_verts = targetMesh.VertexCount,
                    target_tris = targetMesh.TriangleCount,
                    target_comps = targetComps,
                    charts = uvGen.ChartCount,
                    charts_over_limit = uvGen.ChartsOverLimit,
                    coverage = cov,
                    achieved_padding = uvGen.AchievedPadding,
                    padding_lowered = uvGen.PaddingLowered,
                }
            };
        }

        DMesh3 atlas = uvGen.AtlasMesh!;
        Vector3d[] atlasNormals = ComputeAutoNormals(atlas);
        double atlasDiag = atlas.CachedBounds.DiagonalLength;
        if (!(atlasDiag > 0)) atlasDiag = src.Diag;
        double maxRayDist = 0.25 * atlasDiag;

        object? rayRes = null, closestRes = null, orientRes = null;
        if (bakeMode is "ray" or "both")
        {
            var b = BakeBaseColor(src, atlas, uvGen.UV!, atlasNormals, maxRayDist, mode: "ray", dilatePx: DilatePx, res: BakeRes);
            var fr = RenderViews(atlas, null, src.Materials, src.Images, b.Rgba, BakeRes, BakeRes, views, ViewRes, false);
            var cmp = CompareViews(origFrames, fr, ViewRes);
            stripRows.Add(($"{tag}_ray", fr));
            Console.WriteLine($"  [{tag}] RAY: {FormatCmp(cmp)} cov={b.CoveredTexels} missInUV={b.MissedInsideUvTexels} wrong={b.WrongSideHits} far={b.FarHits} unhitA={b.UnhitSourceAreaFrac:P1} ms={b.Ms}");
            rayRes = new { bake = b.ToSummary(), compare = cmp };
        }
        if (bakeMode is "orient")
        {
            var b = BakeBaseColor(src, atlas, uvGen.UV!, atlasNormals, maxRayDist, mode: "orient", dilatePx: DilatePx, res: BakeRes);
            var fr = RenderViews(atlas, null, src.Materials, src.Images, b.Rgba, BakeRes, BakeRes, views, ViewRes, false);
            var cmp = CompareViews(origFrames, fr, ViewRes);
            stripRows.Add(($"{tag}_ori", fr));
            Console.WriteLine($"  [{tag}] ORIENT: {FormatCmp(cmp)} missInUV={b.MissedInsideUvTexels} wrong={b.WrongSideHits} ms={b.Ms}");
            orientRes = new { bake = b.ToSummary(), compare = cmp };
        }
        if (bakeMode is "closest" or "both")
        {
            var b = BakeBaseColor(src, atlas, uvGen.UV!, atlasNormals, maxRayDist, mode: "closest", dilatePx: DilatePx, res: BakeRes);
            var fr = RenderViews(atlas, null, src.Materials, src.Images, b.Rgba, BakeRes, BakeRes, views, ViewRes, false);
            var cmp = CompareViews(origFrames, fr, ViewRes);
            stripRows.Add(($"{tag}_cls", fr));
            Console.WriteLine($"  [{tag}] CLOSEST: {FormatCmp(cmp)} cov={b.CoveredTexels} missInUV={b.MissedInsideUvTexels} wrong={b.WrongSideHits} unhitA={b.UnhitSourceAreaFrac:P1} ms={b.Ms}");
            closestRes = new { bake = b.ToSummary(), compare = cmp };
        }

        return new
        {
            status = "ok",
            prep = prepInfo,
            uv = new
            {
                status = uvGen.Status.ToString(),
                error = uvErr,
                ms = swUv.ElapsedMilliseconds,
                target_verts = targetMesh.VertexCount,
                target_tris = targetMesh.TriangleCount,
                target_comps = targetComps,
                atlas_verts = atlas.VertexCount,
                atlas_tris = atlas.TriangleCount,
                charts = uvGen.ChartCount,
                charts_over_limit = uvGen.ChartsOverLimit,
                coverage = cov,
                requested_padding = uvGen.Padding,
                achieved_padding = uvGen.AchievedPadding,
                padding_lowered = uvGen.PaddingLowered,
                float_rounding_defects = uvGen.FloatRoundingDefects,
                mean_area_distortion = uvGen.Distortion?.MeanAreaDistortion ?? 0,
                mean_conformal = uvGen.Distortion?.MeanConformal ?? 0,
            },
            ray = rayRes,
            orient = orientRes,
            closest = closestRes,
        };
    }

    static (DMesh3 welded, object stats) WeldExactPositions(DMesh3 src)
    {
        var map = new Dictionary<(long, long, long), int>(src.VertexCount);
        var uniquePos = new List<double>(src.VertexCount * 3);
        var vToUnique = new int[src.MaxVertexID];
        Array.Fill(vToUnique, -1);

        foreach (int vid in src.VertexIndices())
        {
            Vector3d p = src.GetVertex(vid);
            var key = (NormBits(p.x), NormBits(p.y), NormBits(p.z));
            if (!map.TryGetValue(key, out int uid))
            {
                uid = uniquePos.Count / 3;
                map[key] = uid;
                uniquePos.Add(p.x == 0 ? 0.0 : p.x);
                uniquePos.Add(p.y == 0 ? 0.0 : p.y);
                uniquePos.Add(p.z == 0 ? 0.0 : p.z);
            }
            vToUnique[vid] = uid;
        }

        var indices = new List<int>(src.TriangleCount * 3);
        int collapsed = 0;
        foreach (int tid in src.TriangleIndices())
        {
            Index3i t = src.GetTriangle(tid);
            int a = vToUnique[t.a], b = vToUnique[t.b], c = vToUnique[t.c];
            if (a == b || b == c || a == c) { collapsed++; continue; }
            indices.Add(a); indices.Add(b); indices.Add(c);
        }

        MeshBufferImportResult imp = DMesh3Buffers.FromIndexedTriangles(
            uniquePos.ToArray(),
            indices.ToArray(),
            new MeshBufferImportOptions
            {
                NonManifoldPolicy = NonManifoldPolicy.SplitVertices,
                SplitHighValenceVertices = true,
                SkipDegenerateTriangles = false,
                RejectNonFinite = true
            });
        if (!imp.Succeeded || imp.Mesh == null)
            throw new Exception("FromIndexedTriangles failed: " + imp.Error);

        DMesh3 w = imp.Mesh;
        int rawC = CountComponents(src);
        int welC = CountComponents(w);
        int uniqueCnt = uniquePos.Count / 3;
        return (w, new
        {
            mode = "exact",
            raw_verts = src.VertexCount,
            unique_pos = uniqueCnt,
            welded_verts = w.VertexCount,
            split_copies = w.VertexCount - uniqueCnt,
            collapsed_zero_edge_tris = collapsed,
            raw_tris = src.TriangleCount,
            welded_tris = w.TriangleCount,
            raw_comps = rawC,
            welded_comps = welC,
        });
    }

    static long NormBits(double v) => v == 0.0 ? 0L : BitConverter.DoubleToInt64Bits(v);

    static int CountComponents(DMesh3 mesh)
    {
        var cc = new MeshConnectedComponents(mesh);
        cc.FindConnectedT();
        return cc.Count;
    }

    sealed class BakeOutput
    {
        public byte[] Rgba = Array.Empty<byte>();
        public int CoveredTexels, MissedInsideUvTexels, GutterTexels, DilatedTexels, WrongSideHits, FarHits, UnhitSourceTris;
        public double UnhitSourceAreaFrac;
        public long Ms;
        public object ToSummary() => new
        {
            covered_texels = CoveredTexels,
            missed_inside_uv_texels = MissedInsideUvTexels,
            gutter_texels = GutterTexels,
            dilated_texels = DilatedTexels,
            wrong_side_hits = WrongSideHits,
            far_hits = FarHits,
            unhit_source_tris = UnhitSourceTris,
            unhit_source_area_frac = UnhitSourceAreaFrac,
            bake_ms = Ms
        };
    }

    static BakeOutput BakeBaseColor(SourceModel src, DMesh3 atlas, Vector2d[] atlasUV, Vector3d[] atlasNormals, double maxRayDist, string mode, int dilatePx, int res)
    {
        var sw = Stopwatch.StartNew();
        int nPix = res * res;
        var covered = new bool[nPix];
        var winTri = new int[nPix];
        var winW0 = new double[nPix];
        var winW1 = new double[nPix];
        var winW2 = new double[nPix];
        Array.Fill(winTri, -1);

        for (int tid = 0; tid < atlas.MaxTriangleID; ++tid)
        {
            if (!atlas.IsTriangle(tid)) continue;
            Index3i tv = atlas.GetTriangle(tid);
            Vector2d u0 = atlasUV[tv.a], u1 = atlasUV[tv.b], u2 = atlasUV[tv.c];
            Vector2d p0 = new(u0.x * res, u0.y * res), p1 = new(u1.x * res, u1.y * res), p2 = new(u2.x * res, u2.y * res);
            double area2 = Edge(p0, p1, p2);
            if (area2 == 0 || !double.IsFinite(area2)) continue;
            bool swapped = area2 < 0;
            Vector2d a = p0, b = swapped ? p2 : p1, c = swapped ? p1 : p2;
            double invArea2 = 1.0 / (swapped ? -area2 : area2);
            bool tl0 = IsTopLeft(a, b), tl1 = IsTopLeft(b, c), tl2 = IsTopLeft(c, a);
            int x0 = Math.Max(0, (int)Math.Floor(Math.Min(p0.x, Math.Min(p1.x, p2.x))));
            int x1 = Math.Min(res - 1, (int)Math.Floor(Math.Max(p0.x, Math.Max(p1.x, p2.x))));
            int y0 = Math.Max(0, (int)Math.Floor(Math.Min(p0.y, Math.Min(p1.y, p2.y))));
            int y1 = Math.Min(res - 1, (int)Math.Floor(Math.Max(p0.y, Math.Max(p1.y, p2.y))));
            for (int y = y0; y <= y1; ++y)
            {
                double py = y + 0.5; int row = y * res;
                for (int x = x0; x <= x1; ++x)
                {
                    Vector2d sp = new(x + 0.5, py);
                    double e0 = Edge(a, b, sp); if (e0 < 0 || (e0 == 0 && !tl0)) continue;
                    double e1 = Edge(b, c, sp); if (e1 < 0 || (e1 == 0 && !tl1)) continue;
                    double e2 = Edge(c, a, sp); if (e2 < 0 || (e2 == 0 && !tl2)) continue;
                    int pix = row + x;
                    if (winTri[pix] >= 0) continue;
                    winTri[pix] = tid;
                    winW0[pix] = e1 * invArea2;
                    winW1[pix] = (swapped ? e0 : e2) * invArea2;
                    winW2[pix] = (swapped ? e2 : e0) * invArea2;
                }
            }
        }

        var linBuf = new double[nPix * 4];
        var srcTriHit = new bool[src.Merged.MaxTriangleID];
        int coveredCnt = 0, missInsideCnt = 0, gutterCnt = 0, wrongSide = 0, farHits = 0;
        double farThresh = 0.02 * src.Diag;

        for (int i = 0; i < nPix; ++i)
        {
            int tid = winTri[i];
            if (tid < 0) { gutterCnt++; continue; }
            double w0 = winW0[i], w1 = winW1[i], w2 = winW2[i];
            Index3i tv = atlas.GetTriangle(tid);
            Vector3d pLow = w0 * atlas.GetVertex(tv.a) + w1 * atlas.GetVertex(tv.b) + w2 * atlas.GetVertex(tv.c);
            Vector3d nLow = (w0 * atlasNormals[tv.a] + w1 * atlasNormals[tv.b] + w2 * atlasNormals[tv.c]).Normalized;
            if (nLow == Vector3d.Zero) nLow = FaceNormal(atlas.GetVertex(tv.a), atlas.GetVertex(tv.b), atlas.GetVertex(tv.c));
            if (nLow == Vector3d.Zero) nLow = Vector3d.AxisY;

            int hitTid = DMesh3.InvalidID;
            double hitDist = double.MaxValue;
            Vector3d hw = Vector3d.Zero;
            if (mode == "ray")
            {
                Ray3d rOut = new(pLow, nLow), rIn = new(pLow, -nLow);
                int idOut = src.Tree.FindNearestHitTriangle(rOut, maxRayDist);
                int idIn = src.Tree.FindNearestHitTriangle(rIn, maxRayDist);
                double tOut = idOut != DMesh3.InvalidID ? RayHitT(src.Merged, idOut, ref rOut) : double.MaxValue;
                double tIn = idIn != DMesh3.InvalidID ? RayHitT(src.Merged, idIn, ref rIn) : double.MaxValue;
                bool vOut = idOut != DMesh3.InvalidID && double.IsFinite(tOut) && tOut <= maxRayDist;
                bool vIn = idIn != DMesh3.InvalidID && double.IsFinite(tIn) && tIn <= maxRayDist;
                Vector3d dir = nLow;
                if (vOut && (!vIn || tOut <= tIn)) { hitTid = idOut; hitDist = tOut; dir = nLow; }
                else if (vIn) { hitTid = idIn; hitDist = tIn; dir = -nLow; }
                if (hitTid != DMesh3.InvalidID)
                {
                    Index3i htv = src.Merged.GetTriangle(hitTid);
                    hw = MeshAttributeTransfer.LocalBarycentric(pLow + hitDist * dir, src.Merged.GetVertex(htv.a), src.Merged.GetVertex(htv.b), src.Merged.GetVertex(htv.c), clamp: true);
                }
            }
            else if (mode == "closest")
            {
                hitTid = src.Tree.FindNearestTriangle(pLow, out double dSq, new IMeshSpatial.QueryOptions { MaxDistance = maxRayDist });
                if (hitTid != DMesh3.InvalidID)
                {
                    hitDist = Math.Sqrt(dSq);
                    DistPoint3Triangle3 q = MeshQueries.TriangleDistance(src.Merged, hitTid, pLow);
                    hw = q.TriangleBaryCoords;
                }
            }

            if (hitTid == DMesh3.InvalidID) { missInsideCnt++; continue; }
            if (src.TriNormals[hitTid].Dot(nLow) < 0) wrongSide++;
            if (hitDist > farThresh) farHits++;
            covered[i] = true; coveredCnt++; srcTriHit[hitTid] = true;

            Index3i st = src.Merged.GetTriangle(hitTid);
            Vector2d suv = src.Merged.HasVertexUVs
                ? hw.x * (Vector2d)src.Merged.GetVertexUV(st.a) + hw.y * (Vector2d)src.Merged.GetVertexUV(st.b) + hw.z * (Vector2d)src.Merged.GetVertexUV(st.c)
                : Vector2d.Zero;
            Vector4d col = src.SampleBaseColorLinear(src.TriMat[hitTid], suv);
            int d = i * 4;
            linBuf[d] = col.x; linBuf[d + 1] = col.y; linBuf[d + 2] = col.z; linBuf[d + 3] = col.w;
        }

        int unhitTris = 0; double totArea = 0, unhitArea = 0;
        foreach (int tid in src.Merged.TriangleIndices())
        {
            double a = src.Merged.GetTriArea(tid);
            totArea += a;
            if (!srcTriHit[tid]) { unhitTris++; unhitArea += a; }
        }
        int dilCnt = dilatePx > 0 && coveredCnt > 0 && coveredCnt < nPix ? DilateRgbaLinear(covered, linBuf, res, res, dilatePx) : 0;
        var rgba = new byte[nPix * 4];
        for (int i = 0; i < nPix; ++i)
        {
            int d = i * 4;
            if (covered[i])
            {
                rgba[d] = RgbaImage.LinearToSrgbByte(linBuf[d]);
                rgba[d + 1] = RgbaImage.LinearToSrgbByte(linBuf[d + 1]);
                rgba[d + 2] = RgbaImage.LinearToSrgbByte(linBuf[d + 2]);
                rgba[d + 3] = (byte)Math.Clamp((int)Math.Round(linBuf[d + 3] * 255.0), 0, 255);
            }
            else { rgba[d] = 255; rgba[d + 1] = 0; rgba[d + 2] = 255; rgba[d + 3] = 255; }
        }
        sw.Stop();
        return new BakeOutput { Rgba = rgba, CoveredTexels = coveredCnt, MissedInsideUvTexels = missInsideCnt, GutterTexels = gutterCnt, DilatedTexels = dilCnt, WrongSideHits = wrongSide, FarHits = farHits, UnhitSourceTris = unhitTris, UnhitSourceAreaFrac = totArea > 0 ? unhitArea / totArea : 0, Ms = sw.ElapsedMilliseconds };
    }

    static double RayHitT(DMesh3 mesh, int tid, ref Ray3d ray)
    {
        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
        mesh.GetTriVertices(tid, ref a, ref b, ref c);
        return IntrRay3Triangle3.Intersects(ref ray, ref a, ref b, ref c, out double t) ? t : double.MaxValue;
    }

    static int DilateRgbaLinear(bool[] filled, double[] buf, int w, int h, int passes)
    {
        var frontier = new List<int>();
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
            {
                int i = y * w + x; if (!filled[i]) continue;
                bool emp = false;
                for (int dy = -1; dy <= 1 && !emp; ++dy)
                {
                    int ny = y + dy; if (ny < 0 || ny >= h) continue;
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0) continue;
                        int nx = x + dx; if (nx < 0 || nx >= w) continue;
                        if (!filled[ny * w + nx]) { emp = true; break; }
                    }
                }
                if (emp) frontier.Add(i);
            }
        var seen = new int[w * h]; Array.Fill(seen, -1); int total = 0;
        for (int p = 0; p < passes && frontier.Count > 0; ++p)
        {
            var next = new List<int>();
            foreach (int idx in frontier)
            {
                int x = idx % w, y = idx / w;
                for (int dy = -1; dy <= 1; ++dy)
                {
                    int ny = y + dy; if (ny < 0 || ny >= h) continue;
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0) continue;
                        int nx = x + dx; if (nx < 0 || nx >= w) continue;
                        int ni = ny * w + nx;
                        if (filled[ni] || seen[ni] == p) continue;
                        seen[ni] = p; next.Add(ni);
                    }
                }
            }
            if (next.Count == 0) break;
            var ring = new double[next.Count * 4];
            for (int k = 0; k < next.Count; ++k)
            {
                int ni = next[k]; int nx = ni % w, ny = ni / w;
                double r = 0, g = 0, b = 0, a = 0; int cnt = 0;
                for (int dy = -1; dy <= 1; ++dy)
                {
                    int yy = ny + dy; if (yy < 0 || yy >= h) continue;
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0) continue;
                        int xx = nx + dx; if (xx < 0 || xx >= w) continue;
                        int si = yy * w + xx; if (!filled[si]) continue;
                        int sd = si * 4;
                        r += buf[sd]; g += buf[sd + 1]; b += buf[sd + 2]; a += buf[sd + 3]; cnt++;
                    }
                }
                if (cnt > 0) { double inv = 1.0 / cnt; ring[k * 4] = r * inv; ring[k * 4 + 1] = g * inv; ring[k * 4 + 2] = b * inv; ring[k * 4 + 3] = a * inv; }
            }
            for (int k = 0; k < next.Count; ++k)
            {
                int ni = next[k]; filled[ni] = true;
                int dd = ni * 4;
                buf[dd] = ring[k * 4]; buf[dd + 1] = ring[k * 4 + 1]; buf[dd + 2] = ring[k * 4 + 2]; buf[dd + 3] = ring[k * 4 + 3];
            }
            total += next.Count; frontier = next;
        }
        return total;
    }

    struct ViewCam { public Vector3d Eye, Forward, Right, Up; public double TanHalfFov; }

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

    static byte[][] RenderViews(DMesh3 mesh, int[]? triMat, List<MetaMaterial> mats, Dictionary<int, RgbaImage> imgs, byte[]? baked, int bw, int bh, ViewCam[] views, int res, bool useOrig)
    {
        var frames = new byte[views.Length][];
        for (int vi = 0; vi < views.Length; ++vi)
        {
            ViewCam cam = views[vi];
            var fb = new byte[res * res * 4]; var zbuf = new double[res * res];
            Array.Fill(zbuf, double.PositiveInfinity);
            for (int i = 0; i < res * res; ++i) { fb[4 * i] = 32; fb[4 * i + 1] = 36; fb[4 * i + 2] = 44; }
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
                int matIdx = (triMat != null && tid < triMat.Length) ? triMat[tid] : 0;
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
                        byte r, g, bl;
                        if (useOrig && matIdx >= 0 && matIdx < mats.Count)
                        {
                            MetaMaterial m = mats[matIdx];
                            Vector4d col = new(m.baseColorFactor[0], m.baseColorFactor[1], m.baseColorFactor[2], m.baseColorFactor[3]);
                            if (m.baseColorImage != null && imgs.TryGetValue(m.baseColorImage.index, out RgbaImage? img))
                            {
                                Vector4d tc = img.SampleLinear(u, v, m.wrapS, m.wrapT);
                                col = new(tc.x * col.x, tc.y * col.y, tc.z * col.z, tc.w * col.w);
                            }
                            if (m.alphaMode == "MASK" && col.w < m.alphaCutoff) continue;
                            r = RgbaImage.LinearToSrgbByte(col.x); g = RgbaImage.LinearToSrgbByte(col.y); bl = RgbaImage.LinearToSrgbByte(col.z);
                        }
                        else if (!useOrig && baked != null)
                        {
                            double su = Math.Clamp(u, 0, 1) * bw - 0.5, sv = Math.Clamp(v, 0, 1) * bh - 0.5;
                            int xA = Math.Clamp((int)Math.Floor(su), 0, bw - 1), yA = Math.Clamp((int)Math.Floor(sv), 0, bh - 1);
                            int xB = Math.Clamp(xA + 1, 0, bw - 1), yB = Math.Clamp(yA + 1, 0, bh - 1);
                            double fx = Math.Clamp(su - xA, 0, 1), fy = Math.Clamp(sv - yA, 0, 1);
                            int i00 = (yA * bw + xA) * 4, i10 = (yA * bw + xB) * 4, i01 = (yB * bw + xA) * 4, i11 = (yB * bw + xB) * 4;
                            r = (byte)Math.Clamp((int)Math.Round((baked[i00] * (1 - fx) + baked[i10] * fx) * (1 - fy) + (baked[i01] * (1 - fx) + baked[i11] * fx) * fy), 0, 255);
                            g = (byte)Math.Clamp((int)Math.Round((baked[i00 + 1] * (1 - fx) + baked[i10 + 1] * fx) * (1 - fy) + (baked[i01 + 1] * (1 - fx) + baked[i11 + 1] * fx) * fy), 0, 255);
                            bl = (byte)Math.Clamp((int)Math.Round((baked[i00 + 2] * (1 - fx) + baked[i10 + 2] * fx) * (1 - fy) + (baked[i01 + 2] * (1 - fx) + baked[i11 + 2] * fx) * fy), 0, 255);
                        }
                        else { r = 200; g = 200; bl = 200; }
                        zbuf[pix] = z;
                        int d = pix * 4; fb[d] = r; fb[d + 1] = g; fb[d + 2] = bl; fb[d + 3] = 255;
                    }
                }
            }
            frames[vi] = fb;
        }
        return frames;
    }

    static object CompareViews(byte[][] a, byte[][] b, int res)
    {
        long union = 0, inter = 0, gt20 = 0; double sumAbs = 0, sumSq = 0; int maxErr = 0; var hist = new long[256];
        for (int vi = 0; vi < a.Length; ++vi)
        {
            byte[] fa = a[vi], fb = b[vi];
            for (int i = 0; i < res * res; ++i)
            {
                int d = i * 4; bool ma = fa[d + 3] > 0, mb = fb[d + 3] > 0;
                if (ma || mb) union++;
                if (ma && mb)
                {
                    inter++;
                    int dr = Math.Abs(fa[d] - fb[d]), dg = Math.Abs(fa[d + 1] - fb[d + 1]), db = Math.Abs(fa[d + 2] - fb[d + 2]);
                    sumAbs += (dr + dg + db) / 3.0; sumSq += (dr * dr + dg * dg + db * db) / 3.0;
                    int mx = Math.Max(dr, Math.Max(dg, db));
                    if (mx > maxErr) maxErr = mx;
                    if (mx > 20) gt20++;
                    hist[mx]++;
                }
            }
        }
        int p95 = 0; long acc = 0, tgt = (long)Math.Ceiling(inter * 0.95);
        for (int k = 0; k < 256; ++k) { acc += hist[k]; if (acc >= tgt) { p95 = k; break; } }
        return new
        {
            silhouette_iou = Math.Round(union > 0 ? (double)inter / union : 1.0, 4),
            overlap_pixels = inter,
            mae_255 = Math.Round(inter > 0 ? sumAbs / inter : 0.0, 2),
            rmse_255 = Math.Round(inter > 0 ? Math.Sqrt(sumSq / inter) : 0.0, 2),
            p95_maxchan_255 = p95,
            max_chan_255 = maxErr,
            frac_gt20 = Math.Round(inter > 0 ? (double)gt20 / inter : 0.0, 4)
        };
    }

    static string FormatCmp(object o)
    {
        var j = JsonSerializer.SerializeToElement(o);
        return $"IoU={j.GetProperty("silhouette_iou").GetDouble():F3} MAE={j.GetProperty("mae_255").GetDouble():F2} RMSE={j.GetProperty("rmse_255").GetDouble():F2} P95={j.GetProperty("p95_maxchan_255").GetInt32()} >20={j.GetProperty("frac_gt20").GetDouble():P1}";
    }

    static void SaveContactSheetRaw(string path, List<(string label, byte[][] frames)> rows, int res)
    {
        using var bw = new BinaryWriter(File.Create(path));
        bw.Write(rows.Count); bw.Write(rows[0].frames.Length); bw.Write(res);
        foreach (var (label, frames) in rows)
        {
            byte[] lb = System.Text.Encoding.ASCII.GetBytes(label);
            bw.Write(lb.Length); bw.Write(lb);
            foreach (byte[] f in frames) bw.Write(f);
        }
    }

    static SourceModel LoadSourceModel(MetaModel meta, string mdir)
    {
        var src = new SourceModel { Materials = meta.materials };
        foreach (MetaMaterial m in meta.materials)
            if (m.baseColorImage != null && !src.Images.ContainsKey(m.baseColorImage.index))
                src.Images[m.baseColorImage.index] = RgbaImage.Load(Path.Combine(mdir, m.baseColorImage.file), m.baseColorImage.width, m.baseColorImage.height);

        var builder = new DMesh3Builder();
        var reader = new GLTFReader { ReadMaterials = true };
        using (var fs = File.OpenRead(meta.glbFile))
        {
            IOReadResult rr = reader.Read(fs, new ReadOptions { ReadMaterials = true }, builder);
            if (rr.code != IOCode.Ok) throw new Exception("GLTFReader failed: " + rr.message);
        }
        src.MeshCount = builder.Meshes.Count;
        bool anyVN = builder.Meshes.Any(m => m.HasVertexNormals);
        bool anyUV = builder.Meshes.Any(m => m.HasVertexUVs);
        var merged = new DMesh3(anyVN, false, anyUV, true);
        var triMat = new List<int>();
        var usedMats = new HashSet<int>();
        var posSet = new HashSet<(long, long, long)>();
        int outOfUnit = 0;

        for (int mi = 0; mi < builder.Meshes.Count; ++mi)
        {
            DMesh3 m = builder.Meshes[mi];
            int ma = mi < builder.MaterialAssignment.Count ? builder.MaterialAssignment[mi] : -1;
            int gltfMatId = (ma >= 0 && ma < builder.Materials.Count) ? builder.Materials[ma].id : -1;
            var vmap = new int[m.MaxVertexID]; Array.Fill(vmap, -1);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d p = m.GetVertex(vid);
                posSet.Add((NormBits(p.x), NormBits(p.y), NormBits(p.z)));
                var info = new NewVertexInfo(p);
                if (anyVN) { info.bHaveN = true; info.n = m.HasVertexNormals ? m.GetVertexNormal(vid) : Vector3f.AxisY; }
                if (anyUV) { info.bHaveUV = true; info.uv = m.HasVertexUVs ? m.GetVertexUV(vid) : Vector2f.Zero; }
                vmap[vid] = merged.AppendVertex(info);
            }
            foreach (int tid in m.TriangleIndices())
            {
                Index3i t = m.GetTriangle(tid);
                int ntid = merged.AppendTriangle(vmap[t.a], vmap[t.b], vmap[t.c], gltfMatId >= 0 ? gltfMatId : 0);
                if (ntid >= 0)
                {
                    while (triMat.Count <= ntid) triMat.Add(-1);
                    triMat[ntid] = gltfMatId;
                    if (gltfMatId >= 0) usedMats.Add(gltfMatId);
                    if (m.HasVertexUVs)
                    {
                        Vector2f u0 = m.GetVertexUV(t.a), u1 = m.GetVertexUV(t.b), u2 = m.GetVertexUV(t.c);
                        if (u0.x < 0 || u0.x > 1 || u0.y < 0 || u0.y > 1 || u1.x < 0 || u1.x > 1 || u1.y < 0 || u1.y > 1 || u2.x < 0 || u2.x > 1 || u2.y < 0 || u2.y > 1)
                            outOfUnit++;
                    }
                }
            }
        }
        src.Merged = merged; src.TriMat = triMat.ToArray(); src.OriginalVerts = merged.VertexCount; src.OriginalTris = merged.TriangleCount;
        src.UniquePositions = posSet.Count; src.RawComponents = CountComponents(merged); src.DistinctMatsUsed = usedMats.Count; src.OutOfUnitUvTris = outOfUnit;
        src.Bounds = merged.CachedBounds; src.Diag = src.Bounds.DiagonalLength; src.Tree = new DMeshAABBTree3(merged, autoBuild: true);
        src.TriNormals = new Vector3d[merged.MaxTriangleID];
        foreach (int tid in merged.TriangleIndices())
        {
            Index3i t = merged.GetTriangle(tid);
            src.TriNormals[tid] = FaceNormal(merged.GetVertex(t.a), merged.GetVertex(t.b), merged.GetVertex(t.c));
        }
        return src;
    }

    static Vector3d FaceNormal(Vector3d a, Vector3d b, Vector3d c)
    {
        Vector3d n = (b - a).Cross(c - a); double len = n.Length;
        return len > 0 && double.IsFinite(len) ? n / len : Vector3d.Zero;
    }

    static Vector3d[] ComputeAutoNormals(DMesh3 mesh)
    {
        var nrm = new Vector3d[mesh.MaxVertexID];
        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d fn = FaceNormal(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
            nrm[t.a] += fn; nrm[t.b] += fn; nrm[t.c] += fn;
        }
        foreach (int v in mesh.VertexIndices())
        {
            Vector3d u = nrm[v].Normalized;
            nrm[v] = u == Vector3d.Zero ? Vector3d.AxisY : u;
        }
        return nrm;
    }

    static double Edge(Vector2d a, Vector2d b, Vector2d p) => (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    static bool IsTopLeft(Vector2d a, Vector2d b) { double dy = b.y - a.y; return dy < 0 || (dy == 0 && b.x - a.x < 0); }
}
