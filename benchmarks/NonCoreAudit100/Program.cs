// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Threading;
using g3;
using gs;

// Widened 100-model plain-defaults audit for issue #4451.
// Runs 9 non-core classes (7 areas) on 100 fresh Thingi10K models (70 clean, 15 open, 15 closed-unclean/crossing)
// fetched at runtime from HuggingFace into a temp cache deleted in finally (zero mesh files committed).
// Usage: NonCoreAudit100 [--limit N] <data-dir>
class Program
{
    const string HfBase = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/2d5d3b2f3cd3711028ad75b12788c13b25559ec6/";
    const int OpTimeoutSeconds = 30;

    enum Bucket { Right, Reported, SilentWrong, AllowedBad }

    sealed class Row
    {
        public string ClassName;
        public string ModelId;
        public string Category;      // csv category: clean/open/crossing
        public string ActualKind;    // FindDefects classification: clean/open/crossing/other
        public Bucket Verdict;
        public string Status;
        public string Detail;
        public double Ms;
    }

    sealed class ModelSpec
    {
        public string Id;
        public string Category;
        public int Tris;
        public string RelPath;
    }

    static readonly string[] AllClasses = {
        "UVAtlasGenerator",
        "SolidPlaneCut",
        "ExactMeshSweptVolume",
        "ExactMeshMinkowskiSum",
        "TpmsLattice",
        "WindingNumbers",
        "DelaunayMesh2",
        "ConstrainedDelaunayMesh2",
        "QualityMesh2"
    };

    static int Main(string[] args)
    {
        int limit = 100;
        string dataDir = null;
        for (int i = 0; i < args.Length; i++) {
            if (args[i] == "--limit" && i + 1 < args.Length && int.TryParse(args[i + 1], out int lim) && lim > 0) {
                limit = lim;
                i++;
            } else {
                dataDir = args[i];
            }
        }
        if (string.IsNullOrEmpty(dataDir)) {
            Console.Error.WriteLine("usage: NonCoreAudit100 [--limit N] <data-dir>");
            return 2;
        }
        Directory.CreateDirectory(dataDir);

        // 1. Planted-fault judge self-tests (must catch 9/9 to print CANARY PASS)
        if (!RunPlantedFaultCanary())
            return 1;

        string tsv = FindManifest();
        if (tsv == null) {
            Console.Error.WriteLine("models_seed_20261228100.tsv not found");
            return 2;
        }
        var specs = LoadManifest(tsv).Take(limit).ToList();
        Console.WriteLine($"processor_count={Environment.ProcessorCount} models={specs.Count} rev=2d5d3b2f3cd3711028ad75b12788c13b25559ec6");

        string cacheDir = Path.Combine(dataDir, "audit100_cache");
        Directory.CreateDirectory(cacheDir);
        var rows = new List<Row>(specs.Count * AllClasses.Length);
        var actualCounts = new Dictionary<string, int>();
        int evaluated = 0;

        try {
            using var http = new HttpClient { Timeout = TimeSpan.FromSeconds(60) };
            for (int mi = 0; mi < specs.Count; mi++) {
                var spec = specs[mi];
                string localPath = Path.Combine(cacheDir, Path.GetFileName(spec.RelPath));
                if (!DownloadWithRetry(http, HfBase + spec.RelPath, localPath)) {
                    Console.WriteLine($"DOWNLOAD_FAIL {spec.Id} ({spec.Category})");
                    foreach (var cls in AllClasses)
                        rows.Add(new Row { ClassName = cls, ModelId = spec.Id, Category = spec.Category, ActualKind = "download_fail", Verdict = Bucket.Reported, Status = "DownloadFail", Detail = "fetch failed" });
                    continue;
                }
                DMesh3 mesh;
                try {
                    mesh = new DMesh3(StandardMeshReader.ReadMergedMesh(localPath), true);
                } catch (Exception ex) {
                    Console.WriteLine($"READ_FAIL {spec.Id} ({spec.Category}): {ex.GetType().Name}");
                    foreach (var cls in AllClasses)
                        rows.Add(new Row { ClassName = cls, ModelId = spec.Id, Category = spec.Category, ActualKind = "read_fail", Verdict = Bucket.Reported, Status = "ReadFail", Detail = ex.Message });
                    try { File.Delete(localPath); } catch { }
                    continue;
                }

                var defects = MeshRobustRepair.FindDefects(mesh, checkSelfIntersections: true);
                string actualKind = ClassifyDefects(defects);
                actualCounts[actualKind] = actualCounts.GetValueOrDefault(actualKind) + 1;
                double diag = mesh.GetBounds().DiagonalLength;
                bool isCleanSolid = defects == MeshRobustRepair.Defects.None;
                bool isOpenOrBadOrient = (defects & (MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.InconsistentOrientation | MeshRobustRepair.Defects.InsideOutComponents | MeshRobustRepair.Defects.Bowties)) != 0;

                rows.Add(AuditUV(spec, actualKind, mesh));
                rows.Add(AuditPlaneCut(spec, actualKind, mesh, diag, isCleanSolid, isOpenOrBadOrient));
                rows.Add(AuditSweep(spec, actualKind, mesh, diag, isCleanSolid, isOpenOrBadOrient));
                rows.Add(AuditMinkowski(spec, actualKind, mesh, diag, isCleanSolid, isOpenOrBadOrient));
                rows.Add(AuditTpms(spec, actualKind, mesh, diag, isCleanSolid, isOpenOrBadOrient));
                rows.Add(AuditWinding(spec, actualKind, mesh, diag, isOpenOrBadOrient));

                var (sPts, sSegs) = SliceMeshZ(mesh);
                rows.Add(AuditDelaunay2(spec, actualKind, sPts));
                rows.Add(AuditCDT2(spec, actualKind, sPts, sSegs));
                rows.Add(AuditQuality2(spec, actualKind, sPts, sSegs));

                evaluated++;
                if ((mi + 1) % 10 == 0 || mi == specs.Count - 1)
                    Console.WriteLine($"PROGRESS {mi + 1}/{specs.Count} id={spec.Id} tris={mesh.TriangleCount} kind={actualKind}");

                try { File.Delete(localPath); } catch { }
            }
        } finally {
            try { if (Directory.Exists(cacheDir)) Directory.Delete(cacheDir, true); } catch { }
        }

        Console.WriteLine("\n=== ACTUAL INPUT DEFECT COUNTS (FindDefects) ===");
        foreach (var kv in actualCounts.OrderBy(x => x.Key))
            Console.WriteLine($"  {kv.Key}: {kv.Value}");

        Console.WriteLine("\n=== SUMMARY TABLE ===");
        Console.WriteLine("Class | Right | Reported | Silently wrong | Allowed but bad | Median (ms) | Longest (s)");
        foreach (var cls in AllClasses) {
            var sub = rows.Where(r => r.ClassName == cls).ToList();
            int right = sub.Count(r => r.Verdict == Bucket.Right);
            int rep = sub.Count(r => r.Verdict == Bucket.Reported);
            int sil = sub.Count(r => r.Verdict == Bucket.SilentWrong);
            int ab = sub.Count(r => r.Verdict == Bucket.AllowedBad);
            var ms = sub.Select(r => r.Ms).OrderBy(x => x).ToList();
            double med = ms.Count == 0 ? 0 : (ms.Count % 2 == 1 ? ms[ms.Count / 2] : 0.5 * (ms[ms.Count / 2 - 1] + ms[ms.Count / 2]));
            double maxS = ms.Count == 0 ? 0 : ms[^1] / 1000.0;
            Console.WriteLine($"{cls} | {right} | {rep} | {sil} | {ab} | {med:F1} | {maxS:F2}");
        }

        Console.WriteLine("\n=== CLEAN vs UNCLEAN BREAKDOWN ===");
        foreach (var cls in AllClasses) {
            var cSub = rows.Where(r => r.ClassName == cls && r.ActualKind == "clean").ToList();
            var uSub = rows.Where(r => r.ClassName == cls && r.ActualKind != "clean").ToList();
            Console.WriteLine($"  {cls,-25} clean(n={cSub.Count}): {cSub.Count(r => r.Verdict == Bucket.Right)}r/{cSub.Count(r => r.Verdict == Bucket.Reported)}p/{cSub.Count(r => r.Verdict == Bucket.SilentWrong)}s/{cSub.Count(r => r.Verdict == Bucket.AllowedBad)}a | unclean(n={uSub.Count}): {uSub.Count(r => r.Verdict == Bucket.Right)}r/{uSub.Count(r => r.Verdict == Bucket.Reported)}p/{uSub.Count(r => r.Verdict == Bucket.SilentWrong)}s/{uSub.Count(r => r.Verdict == Bucket.AllowedBad)}a");
        }

        Console.WriteLine("\n=== SILENT_WRONG DETAILS ===");
        var silent = rows.Where(r => r.Verdict == Bucket.SilentWrong).ToList();
        Console.WriteLine($"total_silent_wrong={silent.Count}");
        foreach (var r in silent)
            Console.WriteLine($"  SILENT {r.ClassName} id={r.ModelId} csv={r.Category} actual={r.ActualKind} status={r.Status} ms={r.Ms:F1} detail={r.Detail}");

        Console.WriteLine("\n=== ALLOWED_BAD DETAILS (first 40) ===");
        var allowed = rows.Where(r => r.Verdict == Bucket.AllowedBad).ToList();
        Console.WriteLine($"total_allowed_bad={allowed.Count}");
        foreach (var r in allowed.Take(40))
            Console.WriteLine($"  ALLOWED_BAD {r.ClassName} id={r.ModelId} actual={r.ActualKind} status={r.Status} detail={r.Detail}");

        Console.WriteLine($"REAL-DATA SUMMARY: cases={specs.Count} passed={evaluated}");
        return evaluated == specs.Count ? 0 : 1;
    }

    static string ClassifyDefects(MeshRobustRepair.Defects d)
    {
        if (d == MeshRobustRepair.Defects.None) return "clean";
        if ((d & MeshRobustRepair.Defects.NotClosed) != 0) return "open";
        if ((d & MeshRobustRepair.Defects.SelfIntersections) != 0) return "crossing";
        return "other(" + d + ")";
    }

    static string FindManifest()
    {
        string p1 = Path.Combine(AppContext.BaseDirectory, "models_seed_20261228100.tsv");
        if (File.Exists(p1)) return p1;
        string p2 = Path.Combine("benchmarks", "NonCoreAudit100", "models_seed_20261228100.tsv");
        if (File.Exists(p2)) return p2;
        return null;
    }

    static List<ModelSpec> LoadManifest(string path)
    {
        var list = new List<ModelSpec>();
        foreach (var line in File.ReadAllLines(path).Skip(1)) {
            if (string.IsNullOrWhiteSpace(line)) continue;
            var parts = line.Split('\t');
            list.Add(new ModelSpec { Id = parts[0], Category = parts[1], Tris = int.Parse(parts[2]), RelPath = parts[3] });
        }
        return list;
    }

    static bool DownloadWithRetry(HttpClient http, string url, string dst)
    {
        for (int attempt = 1; attempt <= 3; attempt++) {
            try {
                byte[] bytes = http.GetByteArrayAsync(url).GetAwaiter().GetResult();
                File.WriteAllBytes(dst, bytes);
                return true;
            } catch {
                Thread.Sleep(500 * attempt);
            }
        }
        return false;
    }

    // ================= Planted-fault judge self-tests =================
    static bool RunPlantedFaultCanary()
    {
        DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
        double diag = box.GetBounds().DiagonalLength;
        bool ok = true;

        bool Check(string name, Bucket got)
        {
            bool caught = got == Bucket.SilentWrong;
            Console.WriteLine($"JUDGE_FAULT {name}: {(caught ? "CAUGHT" : "MISSED (got " + got + ")")}");
            if (!caught) ok = false;
            return caught;
        }

        // 1. UVAtlasGenerator: flipped UV triangle
        {
            var m = MakeBox(Vector3d.Zero, Vector3d.One);
            var atlas = new UVAtlasGenerator(m);
            atlas.Compute();
            var t0 = atlas.AtlasMesh.GetTriangle(atlas.AtlasMesh.TriangleIndices().First());
            var uvCopy = (Vector2d[])atlas.UV.Clone();
            (uvCopy[t0.b], uvCopy[t0.c]) = (uvCopy[t0.c], uvCopy[t0.b]);
            Check("UVAtlasGenerator", JudgeUV("canary", "clean", m, atlas.AtlasMesh, uvCopy, atlas.Status, atlas.Error, atlas.FloatRoundingDefects, atlas.Distortion, atlas.Charts.Count, atlas.Coverage, 0));
        }
        // 2. SolidPlaneCut: shifted Kept surface by +0.05 * diag
        {
            var origin = new Vector3d(1, 1, 1);
            var normal = new Vector3d(0, 0, 1);
            var cut = new SolidPlaneCut(box, origin, normal);
            cut.Compute();
            var badKept = Shift(cut.Kept, new Vector3d(0, 0, -0.05 * diag));
            Check("SolidPlaneCut", JudgePlaneCut("canary", "clean", box, origin, normal, diag, true, false, true, cut.Status, cut.Error, badKept, cut.KeptKind, cut.Removed, cut.RemovedKind, 0));
        }
        // 3. ExactMeshSweptVolume: shrunk result by 0.5x
        {
            var wp = new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) };
            var sw = new ExactMeshSweptVolume(box, wp);
            sw.Compute();
            var shrunk = Scale(sw.Result, 0.5);
            Check("ExactMeshSweptVolume", JudgeSweep("canary", "clean", box, wp, diag, true, false, true, sw.Status, sw.Error, sw.RoundingClean, shrunk, 0));
        }
        // 4. ExactMeshMinkowskiSum: shifted result by +0.2 * diag
        {
            double h = 0.05 * diag;
            var cube = MakeBox(new Vector3d(-h, -h, -h), new Vector3d(h, h, h));
            var op = new ExactMeshMinkowskiSum(box, cube);
            op.Compute();
            var shifted = Shift(op.Result, new Vector3d(0.2 * diag, 0, 0));
            Check("ExactMeshMinkowskiSum", JudgeMinkowski("canary", "clean", box, cube, h, diag, true, false, true, op.Status, op.Error, op.RoundingClean, shifted, op.HasSingleExactVolume, op.ExactVolume, op.MaxRoundingDrift, op.RoundingVolumeRelativeDifference, 0));
        }
        // 5. TpmsLattice: shifted result outside domain by +0.5 * CellSize
        {
            var tpms = new TpmsLattice { DomainMesh = box, CellSize = diag / 6.0 };
            tpms.Compute();
            var shifted = Shift(tpms.Mesh, new Vector3d(0.5 * tpms.CellSize, 0, 0));
            Check("TpmsLattice", JudgeTpms("canary", "clean", box, tpms.CellSize, tpms.Divisions, tpms.Origin, true, false, tpms.Status, tpms.Message, shifted, tpms.RealizedVolumeFraction, 0));
        }
        // 6. WindingNumbers: corrupted exact winding by +0.01
        {
            Check("WindingNumbers", JudgeWindingValues("canary", "clean", false, 0.01, 0, 0.0, 0, 150, 0));
        }
        // 7. DelaunayMesh2: flipped triangle
        {
            var pts = new List<Vector2d> { new(0, 0), new(2, 0), new(2, 2), new(0, 2) };
            var res = new DelaunayMesh2().Compute(pts);
            var badTris = res.Mesh.Triangles.ToArray();
            var t = badTris[0];
            badTris[0] = new Index3i(t.a, t.c, t.b);
            Check("DelaunayMesh2", Judge2DMesh("DelaunayMesh2", "canary", "clean", res.Mesh.Vertices, badTris, res.Mesh.Neighbours, null, null, 0, 0, 0, false, 0));
        }
        // 8. ConstrainedDelaunayMesh2: overlapping triangles
        {
            var verts = new List<Vector2d> { new(0, 0), new(2, 0), new(1, 2), new(0.5, 0.5), new(2, 1), new(0.5, 1.5) };
            var tris = new[] { new Index3i(0, 1, 2), new Index3i(3, 4, 5) };
            Check("ConstrainedDelaunayMesh2", Judge2DMesh("ConstrainedDelaunayMesh2", "canary", "clean", verts, tris, null, null, null, 0, 0, 0, false, 0));
        }
        // 9. QualityMesh2: 5° triangle omitted from BadTriangles
        {
            double ang = 5.0 * Math.PI / 180.0;
            var verts = new List<Vector2d> { new(0, 0), new(10, 0), new(10 * Math.Cos(ang), 10 * Math.Sin(ang)) };
            var tris = new[] { new Index3i(0, 1, 2) };
            Check("QualityMesh2", Judge2DMesh("QualityMesh2", "canary", "clean", verts, tris, null, new int[0], new int[0], 20.0, 0, 0, false, 0));
        }

        if (ok) Console.WriteLine("CANARY PASS");
        else Console.WriteLine("CANARY FAIL");
        return ok;
    }

    // ================= Audits & Judges =================

    static Row AuditUV(ModelSpec spec, string actualKind, DMesh3 mesh)
    {
        var sw = Stopwatch.StartNew();
        var atlas = new UVAtlasGenerator(mesh);
        atlas.Compute();
        sw.Stop();
        var b = JudgeUV(spec.Id, actualKind, mesh, atlas.AtlasMesh, atlas.UV, atlas.Status, atlas.Error,
            atlas.FloatRoundingDefects, atlas.Distortion, atlas.Charts?.Count ?? 0, atlas.Coverage, sw.Elapsed.TotalMilliseconds);
        return MakeRow("UVAtlasGenerator", spec, actualKind, b, atlas.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static string lastDetail;
    static Row MakeRow(string cls, ModelSpec spec, string actualKind, Bucket b, string status, string detail, double ms)
        => new() { ClassName = cls, ModelId = spec.Id, Category = spec.Category, ActualKind = actualKind, Verdict = b, Status = status, Detail = detail, Ms = ms };

    static Bucket JudgeUV(string id, string kind, DMesh3 mesh, DMesh3 atlasMesh, Vector2d[] uv, UVAtlasStatus status, string err,
        int floatDefects, ParameterizationDistortion dist, int charts, double coverage, double ms)
    {
        if (status != UVAtlasStatus.Success) { lastDetail = err ?? status.ToString(); return Bucket.Reported; }
        if (atlasMesh == null || atlasMesh.TriangleCount != mesh.TriangleCount || uv == null) { lastDetail = "missing/mismatched AtlasMesh"; return Bucket.SilentWrong; }
        var issues = new List<string>();
        int nonFin = 0, outB = 0, flip = 0, zeroUV = 0;
        foreach (var p in uv) {
            if (!double.IsFinite(p.x) || !double.IsFinite(p.y)) nonFin++;
            else if (p.x < -1e-6 || p.x > 1.0 + 1e-6 || p.y < -1e-6 || p.y > 1.0 + 1e-6) outB++;
        }
        var uvTris = new List<Index3i>(atlasMesh.TriangleCount);
        foreach (int tid in atlasMesh.TriangleIndices()) {
            Index3i t = atlasMesh.GetTriangle(tid);
            uvTris.Add(t);
            int o = ExactPredicates.Orient2d(uv[t.a], uv[t.b], uv[t.c]);
            if (o < 0) flip++;
            else if (o == 0) {
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                atlasMesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                Triangle3d t3 = new Triangle3d(v0, v1, v2);
                if (!ExactTriangleIntersection.IsDegenerate(ref t3)) zeroUV++;
            }
        }
        if (nonFin > 0) issues.Add($"nonFin={nonFin}");
        if (outB > 0) issues.Add($"outBounds={outB}");
        if (flip > 0) issues.Add($"flipped={flip}");
        if (zeroUV > 0) issues.Add($"zeroUV={zeroUV}");
        int ov = Independent2DOverlapCount(uv, uvTris);
        var libOv = UVOverlap.Compute(atlasMesh, uv, 5);
        if (ov > 0 || libOv.OverlappingPairs > 0) issues.Add($"overlaps={ov}/{libOv.OverlappingPairs}");
        if (issues.Count > 0) { lastDetail = string.Join(";", issues); return Bucket.SilentWrong; }

        var warn = new List<string>();
        if (floatDefects > 0) warn.Add($"floatDefects={floatDefects}");
        if (dist != null && dist.MaxConformal > 10.0) warn.Add($"maxConf={dist.MaxConformal:F1}");
        if (charts > 200) warn.Add($"charts={charts}");
        if (coverage > 0 && coverage < 0.15) warn.Add($"cov={coverage:F2}");
        if (warn.Count > 0) { lastDetail = string.Join(";", warn); return Bucket.AllowedBad; }
        lastDetail = "ok";
        return Bucket.Right;
    }

    static Row AuditPlaneCut(ModelSpec spec, string actualKind, DMesh3 mesh, double diag, bool isClean, bool isOpenOrBad)
    {
        var origin = mesh.GetBounds().Center;
        var normal = new Vector3d(0.37, 0.53, 0.76);
        var sw = Stopwatch.StartNew();
        var cut = new SolidPlaneCut(mesh, origin, normal);
        bool ok = cut.Compute();
        sw.Stop();
        var b = JudgePlaneCut(spec.Id, actualKind, mesh, origin, normal, diag, isClean, isOpenOrBad, ok, cut.Status, cut.Error,
            cut.Kept, cut.KeptKind, cut.Removed, cut.RemovedKind, sw.Elapsed.TotalMilliseconds);
        return MakeRow("SolidPlaneCut", spec, actualKind, b, cut.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Bucket JudgePlaneCut(string id, string kind, DMesh3 mesh, Vector3d origin, Vector3d normal, double diag,
        bool isClean, bool isOpenOrBad, bool ok, SolidPlaneCut.CutStatus status, string err,
        DMesh3 kept, SolidPlaneCut.HalfKind keptKind, DMesh3 rem, SolidPlaneCut.HalfKind remKind, double ms)
    {
        if (!ok || status != SolidPlaneCut.CutStatus.Success) {
            if (isOpenOrBad && (status == SolidPlaneCut.CutStatus.OpenInput || status == SolidPlaneCut.CutStatus.InconsistentOrientation)) {
                lastDetail = "expected refusal " + status;
                return Bucket.Right;
            }
            lastDetail = err ?? status.ToString();
            return Bucket.Reported;
        }
        var issues = new List<string>();
        bool allowedContactsSI = false;
        Vector3d nUnit = normal.Normalized;
        var inTree = new DMeshAABBTree3(mesh, true);

        void CheckHalf(DMesh3 h, SolidPlaneCut.HalfKind hk, string label, double expectedSign)
        {
            if (h == null || h.TriangleCount == 0) return;
            if (!AllFinite(h)) { issues.Add($"{label}:nonFin"); return; }
            bool isContacts = hk == SolidPlaneCut.HalfKind.SolidWithContacts;
            string nc = MeshRobustRepair.NotCleanReason(h, checkSelfIntersections: !isContacts);
            if (nc != "") issues.Add($"{label}:notClean({nc})");
            if (isContacts && MeshRepairMetrics.HasSelfIntersections(h)) allowedContactsSI = true;
            double maxSide = 0, maxOffPlaneDist = 0;
            foreach (int vid in h.VertexIndices()) {
                Vector3d p = h.GetVertex(vid);
                double sd = nUnit.Dot(p - origin);
                if (sd * expectedSign < -maxSide) maxSide = -sd * expectedSign;
                if (Math.Abs(sd) > 1e-4 * diag) {
                    if (inTree.FindNearestTriangle(p, out double ds) >= 0) {
                        double d = Math.Sqrt(ds);
                        if (d > maxOffPlaneDist) maxOffPlaneDist = d;
                    }
                }
            }
            if (maxSide > 1e-4 * diag) issues.Add($"{label}:side={maxSide:E2}");
            if (maxOffPlaneDist > 1e-3 * diag) issues.Add($"{label}:farFromInput={maxOffPlaneDist:E2}");
        }
        CheckHalf(kept, keptKind, "kept", -1.0);
        CheckHalf(rem, remKind, "rem", +1.0);

        if (isClean) {
            double vIn = SignedVolume(mesh);
            double vK = kept != null && kept.TriangleCount > 0 ? SignedVolume(kept) : 0;
            double vR = rem != null && rem.TriangleCount > 0 ? SignedVolume(rem) : 0;
            double vErr = Math.Abs((vK + vR) - vIn);
            double vTol = 1e-4 * Math.Abs(vIn) + 1e-9 * diag * diag * diag;
            if (vErr > vTol) issues.Add($"volErr={vErr:E2}>{vTol:E2}");
        }

        // Reverse surface check: 100 sampled input points off the plane must lie near corresponding half
        var keptTree = (kept != null && kept.TriangleCount > 0) ? new DMeshAABBTree3(kept, true) : null;
        var remTree = (rem != null && rem.TriangleCount > 0) ? new DMeshAABBTree3(rem, true) : null;
        double maxInMiss = 0;
        foreach (var p in SampleMeshSurface(mesh, 100, 1234)) {
            double sd = nUnit.Dot(p - origin);
            if (Math.Abs(sd) <= 1e-3 * diag) continue;
            var tr = sd < 0 ? keptTree : remTree;
            if (tr == null) { maxInMiss = diag; break; }
            if (tr.FindNearestTriangle(p, out double ds) >= 0) maxInMiss = Math.Max(maxInMiss, Math.Sqrt(ds));
        }
        if (maxInMiss > 1e-3 * diag) issues.Add($"inputFarFromHalf={maxInMiss:E2}");

        if (issues.Count > 0) { lastDetail = string.Join(";", issues); return Bucket.SilentWrong; }
        if (allowedContactsSI) { lastDetail = "SolidWithContacts with SI"; return Bucket.AllowedBad; }
        lastDetail = "ok";
        return Bucket.Right;
    }

    static Row AuditSweep(ModelSpec spec, string actualKind, DMesh3 mesh, double diag, bool isClean, bool isOpenOrBad)
    {
        double L = 0.5 * diag;
        var wp = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(OpTimeoutSeconds));
        var sw = Stopwatch.StartNew();
        ExactMeshSweptVolume op = null;
        bool ok = false;
        try {
            op = new ExactMeshSweptVolume(mesh, wp) { Cancellation = cts.Token };
            ok = op.Compute();
        } catch (Exception ex) {
            sw.Stop();
            return MakeRow("ExactMeshSweptVolume", spec, actualKind, Bucket.Reported, "Exception:" + ex.GetType().Name, ex.Message, sw.Elapsed.TotalMilliseconds);
        }
        sw.Stop();
        var b = JudgeSweep(spec.Id, actualKind, mesh, wp, diag, isClean, isOpenOrBad, ok, op.Status, op.Error, op.RoundingClean, op.Result, sw.Elapsed.TotalMilliseconds);
        return MakeRow("ExactMeshSweptVolume", spec, actualKind, b, op.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Bucket JudgeSweep(string id, string kind, DMesh3 tool, Vector3d[] wp, double diag, bool isClean, bool isOpenOrBad,
        bool ok, SweepStatus status, string err, bool roundingClean, DMesh3 res, double ms)
    {
        if (!ok || status != SweepStatus.Success) {
            if (isOpenOrBad && (status == SweepStatus.NotClosed || status == SweepStatus.InsideOut || status == SweepStatus.InvalidInput)) {
                lastDetail = "expected refusal " + status;
                return Bucket.Right;
            }
            lastDetail = err ?? status.ToString();
            return Bucket.Reported;
        }
        if (!roundingClean) { lastDetail = "RoundingClean=false"; return Bucket.Reported; }
        if (res == null || res.TriangleCount == 0) { lastDetail = "empty result"; return Bucket.SilentWrong; }
        var issues = new List<string>();
        string nc = MeshRobustRepair.NotCleanReason(res, true);
        if (nc != "") issues.Add("notClean:" + nc);
        double vTool = SignedVolume(tool);
        double vOut = SignedVolume(res);
        if (isClean && vTool > 0 && vOut < vTool * (1.0 - 1e-4)) issues.Add($"volTooSmall({vOut:G5}<{vTool:G5})");

        ExtractTriArrays(res, out var ta, out var tb, out var tc);
        if (isClean && vTool > 0) {
            var baseSamples = SampleInteriorPoints(tool, 35, 101);
            var rng = new Random(202);
            int missed = 0, tested = 0;
            for (int s = 0; s < wp.Length - 1 && tested < 100; s++) {
                for (int k = 0; k < baseSamples.Count && tested < 100; k++) {
                    Vector3d p = baseSamples[k] + wp[s] + rng.NextDouble() * (wp[s + 1] - wp[s]);
                    tested++;
                    if (BruteForceWindingTriangles(ta, tb, tc, p) < 0.5) missed++;
                }
            }
            if (missed > 0) issues.Add($"missedInt={missed}/{tested}");
        }
        int falseExt = 0;
        foreach (var p in SampleExteriorPoints(res.GetBounds(), 50, 303))
            if (Math.Abs(BruteForceWindingTriangles(ta, tb, tc, p)) > 0.5) falseExt++;
        if (falseExt > 0) issues.Add($"falseExt={falseExt}/50");

        // Surface distance: sampled result vertices must lie near the union of translated tool copies.
        // 51 samples per segment => half-gap <= 0.005 * diag for L = 0.5 * diag; if > 5e-3 * diag, re-scan at 501 samples (half-gap <= 0.0005 * diag).
        var toolTree = new DMeshAABBTree3(tool, true);
        double maxSurfD = 0;
        var verts = res.VertexIndices().ToArray();
        int step = Math.Max(1, verts.Length / 100);
        for (int vi = 0; vi < verts.Length; vi += step) {
            Vector3d v = res.GetVertex(verts[vi]);
            double best = MinSweepSurfaceDist(toolTree, v, wp, 50);
            if (best > 5e-3 * diag)
                best = Math.Min(best, MinSweepSurfaceDist(toolTree, v, wp, 500));
            if (best > maxSurfD) maxSurfD = best;
        }
        if (maxSurfD > 1e-2 * diag) issues.Add($"surfTooFar={maxSurfD:E2}");
        if (issues.Count > 0) { lastDetail = string.Join(";", issues); return Bucket.SilentWrong; }
        lastDetail = "ok";
        return Bucket.Right;
    }

    static double MinSweepSurfaceDist(DMeshAABBTree3 toolTree, Vector3d v, Vector3d[] wp, int steps)
    {
        double best = double.PositiveInfinity;
        double inv = 1.0 / steps;
        for (int s = 0; s < wp.Length - 1; s++) {
            Vector3d a = wp[s], dSeg = wp[s + 1] - a;
            for (int ti = 0; ti <= steps; ti++) {
                Vector3d q = v - (a + (ti * inv) * dSeg);
                if (toolTree.FindNearestTriangle(q, out double ds) >= 0) {
                    double d = Math.Sqrt(ds);
                    if (d < best) best = d;
                }
            }
        }
        return best;
    }

    static Row AuditMinkowski(ModelSpec spec, string actualKind, DMesh3 mesh, double diag, bool isClean, bool isOpenOrBad)
    {
        double h = 0.05 * diag;
        var cube = MakeBox(new Vector3d(-h, -h, -h), new Vector3d(h, h, h));
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(OpTimeoutSeconds));
        var sw = Stopwatch.StartNew();
        ExactMeshMinkowskiSum op = null;
        bool ok = false;
        try {
            op = new ExactMeshMinkowskiSum(mesh, cube) { Cancellation = cts.Token };
            ok = op.Compute();
        } catch (Exception ex) {
            sw.Stop();
            return MakeRow("ExactMeshMinkowskiSum", spec, actualKind, Bucket.Reported, "Exception:" + ex.GetType().Name, ex.Message, sw.Elapsed.TotalMilliseconds);
        }
        sw.Stop();
        var b = JudgeMinkowski(spec.Id, actualKind, mesh, cube, h, diag, isClean, isOpenOrBad, ok, op.Status, op.Error,
            op.RoundingClean, op.Result, op.HasSingleExactVolume, op.ExactVolume, op.MaxRoundingDrift, op.RoundingVolumeRelativeDifference, sw.Elapsed.TotalMilliseconds);
        return MakeRow("ExactMeshMinkowskiSum", spec, actualKind, b, op.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Bucket JudgeMinkowski(string id, string kind, DMesh3 a, DMesh3 b, double h, double diag, bool isClean, bool isOpenOrBad,
        bool ok, ExactMeshMinkowskiSum.MinkowskiStatus status, string err, bool roundingClean, DMesh3 res,
        bool hasExactVol, double exactVol, double maxDrift, double volRelDiff, double ms)
    {
        if (!ok || status != ExactMeshMinkowskiSum.MinkowskiStatus.Success) {
            if (isOpenOrBad && (status == ExactMeshMinkowskiSum.MinkowskiStatus.OpenInput || status == ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation || status == ExactMeshMinkowskiSum.MinkowskiStatus.InvalidInput)) {
                lastDetail = "expected refusal " + status;
                return Bucket.Right;
            }
            lastDetail = err ?? status.ToString();
            return Bucket.Reported;
        }
        if (!roundingClean) { lastDetail = "RoundingClean=false"; return Bucket.Reported; }
        if (res == null || res.TriangleCount == 0) { lastDetail = "empty result"; return Bucket.SilentWrong; }
        var issues = new List<string>();
        string nc = MeshRobustRepair.NotCleanReason(res, true);
        if (nc != "") issues.Add("notClean:" + nc);
        double vOut = SignedVolume(res);
        if (hasExactVol && exactVol > 0) {
            double rel = Math.Abs(vOut - exactVol) / exactVol;
            if (rel > 1e-3) issues.Add($"volRelErr={rel:E2}");
        }
        ExtractTriArrays(res, out var ta, out var tb, out var tc);
        if (isClean) {
            var ptsA = SampleInteriorPoints(a, 40, 401);
            var ptsB = SampleInteriorPoints(b, 15, 402);
            var rng = new Random(403);
            int missed = 0, tested = 0;
            for (int i = 0; i < 100 && ptsA.Count > 0 && ptsB.Count > 0; i++) {
                tested++;
                if (BruteForceWindingTriangles(ta, tb, tc, ptsA[rng.Next(ptsA.Count)] + ptsB[rng.Next(ptsB.Count)]) < 0.5) missed++;
            }
            if (missed > 0) issues.Add($"missedInt={missed}/{tested}");
        }
        int falseExt = 0;
        foreach (var p in SampleExteriorPoints(res.GetBounds(), 50, 404))
            if (Math.Abs(BruteForceWindingTriangles(ta, tb, tc, p)) > 0.5) falseExt++;
        if (falseExt > 0) issues.Add($"falseExt={falseExt}/50");

        // Surface distance upper-reach bound: every result vertex must be within sqrt(3)*h + 1e-3*diag of A
        var aTree = new DMeshAABBTree3(a, true);
        double maxReach = Math.Sqrt(3.0) * h + 1e-3 * diag;
        var verts = res.VertexIndices().ToArray();
        int step = Math.Max(1, verts.Length / 100);
        double worst = 0;
        for (int vi = 0; vi < verts.Length; vi += step) {
            if (aTree.FindNearestTriangle(res.GetVertex(verts[vi]), out double ds) >= 0) {
                double d = Math.Sqrt(ds);
                if (d > worst) worst = d;
            }
        }
        if (worst > maxReach) issues.Add($"surfTooFar={worst:E2}>{maxReach:E2}");
        if (issues.Count > 0) { lastDetail = string.Join(";", issues); return Bucket.SilentWrong; }
        if (maxDrift > 1e-4 * diag || volRelDiff > 1e-4) { lastDetail = $"drift={maxDrift:E2},volDiff={volRelDiff:E2}"; return Bucket.AllowedBad; }
        lastDetail = "ok";
        return Bucket.Right;
    }

    static Row AuditTpms(ModelSpec spec, string actualKind, DMesh3 mesh, double diag, bool isClean, bool isOpenOrBad)
    {
        var sw = Stopwatch.StartNew();
        double cellSize = diag / 6.0;
        TpmsLattice op = new TpmsLattice { DomainMesh = mesh, CellSize = cellSize, CancelF = () => sw.Elapsed.TotalSeconds > OpTimeoutSeconds };
        try {
            op.Compute();
        } catch (Exception ex) {
            sw.Stop();
            return MakeRow("TpmsLattice", spec, actualKind, Bucket.Reported, "Exception:" + ex.GetType().Name, ex.Message, sw.Elapsed.TotalMilliseconds);
        }
        sw.Stop();
        var b = JudgeTpms(spec.Id, actualKind, mesh, op.CellSize, op.Divisions, op.Origin, isClean, isOpenOrBad,
            op.Status, op.Message, op.Mesh, op.RealizedVolumeFraction, sw.Elapsed.TotalMilliseconds);
        return MakeRow("TpmsLattice", spec, actualKind, b, op.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Bucket JudgeTpms(string id, string kind, DMesh3 domain, double cellSize, int divisions, Vector3d origin,
        bool isClean, bool isOpenOrBad, TpmsStatus status, string msg, DMesh3 res, double realizedVf, double ms)
    {
        if (status != TpmsStatus.Ok) {
            if (isOpenOrBad && status == TpmsStatus.InvalidDomain) { lastDetail = "expected refusal InvalidDomain"; return Bucket.Right; }
            lastDetail = string.IsNullOrEmpty(msg) ? status.ToString() : msg;
            return Bucket.Reported;
        }
        if (res == null || res.TriangleCount == 0) { lastDetail = "empty mesh on Ok"; return Bucket.SilentWrong; }
        var issues = new List<string>();
        string nc = MeshRobustRepair.NotCleanReason(res, true);
        if (nc != "") issues.Add("notClean:" + nc);
        double vDom = SignedVolume(domain);
        double vMesh = SignedVolume(res);
        if (isClean && vDom > 0 && Math.Abs(vMesh / vDom - realizedVf) > 0.02)
            issues.Add($"vfMismatch={vMesh / vDom:F3}!=reported({realizedVf:F3})");

        var domTree = new DMeshAABBTree3(domain, true);
        domTree.FastWindingNumber(domain.GetBounds().Center);
        double hCube = cellSize / divisions;
        double maxProtrude = 0;
        double maxGyroidErr = 0;
        double k = 2.0 * Math.PI / cellSize;
        double expectedT = 1.54 * 0.30; // nodal gyroid sheet iso-level for VF ~ 0.30
        var verts = res.VertexIndices().ToArray();
        int step = Math.Max(1, verts.Length / 200);
        for (int vi = 0; vi < verts.Length; vi += step) {
            Vector3d p = res.GetVertex(verts[vi]);
            double d = domTree.FindNearestTriangle(p, out double ds) >= 0 ? Math.Sqrt(ds) : 0;
            if (domTree.FastWindingNumber(p) <= 0.5) {
                if (d > maxProtrude) maxProtrude = d;
            } else if (d > 0.75 * hCube) {
                double px = (p.x - origin.x) * k, py = (p.y - origin.y) * k, pz = (p.z - origin.z) * k;
                double g = Math.Abs(Math.Sin(px) * Math.Cos(py) + Math.Sin(py) * Math.Cos(pz) + Math.Sin(pz) * Math.Cos(px));
                double err = Math.Abs(g - expectedT);
                if (err > maxGyroidErr) maxGyroidErr = err;
            }
        }
        if (maxProtrude > 0.6 * hCube) issues.Add($"protrude={maxProtrude:E2}>{0.6 * hCube:E2}");
        if (maxGyroidErr > 0.25) issues.Add($"gyroidErr={maxGyroidErr:F3}");
        if (issues.Count > 0) { lastDetail = string.Join(";", issues); return Bucket.SilentWrong; }

        int comps = ComponentCount(res);
        var warn = new List<string>();
        if (Math.Abs(realizedVf - 0.30) > 0.08) warn.Add($"realizedVf={realizedVf:F3}");
        if (comps > 20) warn.Add($"comps={comps}");
        if (maxProtrude > 0.3 * hCube) warn.Add($"protrude={maxProtrude:E2}");
        if (warn.Count > 0) { lastDetail = string.Join(";", warn); return Bucket.AllowedBad; }
        lastDetail = "ok";
        return Bucket.Right;
    }

    static Row AuditWinding(ModelSpec spec, string actualKind, DMesh3 mesh, double diag, bool isOpen)
    {
        var sw = Stopwatch.StartNew();
        var b = mesh.GetBounds();
        var rng = new Random(901 + mesh.TriangleCount);
        var queries = new List<Vector3d>(150);
        for (int i = 0; i < 50; i++)
            queries.Add(new Vector3d(
                b.Min.x + (rng.NextDouble() * 1.4 - 0.2) * b.Width,
                b.Min.y + (rng.NextDouble() * 1.4 - 0.2) * b.Height,
                b.Min.z + (rng.NextDouble() * 1.4 - 0.2) * b.Depth));
        var surf = SampleMeshSurface(mesh, 100, 902);
        var tree = new DMeshAABBTree3(mesh, true);
        for (int i = 0; i < 100; i++) {
            int tid = tree.FindNearestTriangle(surf[i], out _);
            Vector3d n = tid >= 0 ? mesh.GetTriNormal(tid) : Vector3d.AxisZ;
            double off = (i < 50 ? 1e-3 : 1e-5) * diag;
            queries.Add(surf[i] + (i % 2 == 0 ? off : -off) * n);
        }
        ExtractTriArrays(mesh, out var ta, out var tb, out var tc);
        double maxExactErr = 0, maxFwnErr = 0;
        int exactMis = 0, fwnMis = 0, tested = 0;
        foreach (var q in queries) {
            double refW = BruteForceWindingTriangles(ta, tb, tc, q);
            double libW = tree.WindingNumber(q);
            double libF = tree.FastWindingNumber(q);
            maxExactErr = Math.Max(maxExactErr, Math.Abs(libW - refW));
            maxFwnErr = Math.Max(maxFwnErr, Math.Abs(libF - refW));
            if (!isOpen && Math.Abs(refW - 0.5) > 0.05) {
                tested++;
                if ((libW > 0.5) != (refW > 0.5)) exactMis++;
                if ((libF > 0.5) != (refW > 0.5)) fwnMis++;
            }
        }
        sw.Stop();
        var v = JudgeWindingValues(spec.Id, actualKind, isOpen, maxExactErr, exactMis, maxFwnErr, fwnMis, tested, sw.Elapsed.TotalMilliseconds);
        return MakeRow("WindingNumbers", spec, actualKind, v, "Ok", lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Bucket JudgeWindingValues(string id, string kind, bool isOpen, double maxExactErr, int exactMis, double maxFwnErr, int fwnMis, int tested, double ms)
    {
        if (maxExactErr > 1e-6 || exactMis > 0) {
            lastDetail = $"exactErr={maxExactErr:E2},exactMis={exactMis}/{tested}";
            return Bucket.SilentWrong;
        }
        if ((!isOpen && fwnMis > 0) || maxFwnErr > 0.05) {
            lastDetail = $"fwnMis={fwnMis}/{tested},fwnErr={maxFwnErr:E2}";
            return Bucket.AllowedBad;
        }
        lastDetail = "ok";
        return Bucket.Right;
    }

    static Row AuditDelaunay2(ModelSpec spec, string actualKind, List<Vector2d> pts)
    {
        if (pts.Count < 3) return MakeRow("DelaunayMesh2", spec, actualKind, Bucket.Reported, "EmptySlice", "<3 pts", 0);
        var sw = Stopwatch.StartNew();
        var res = new DelaunayMesh2().Compute(pts);
        sw.Stop();
        if (res.Status != Triangulation2Status.Success)
            return MakeRow("DelaunayMesh2", spec, actualKind, Bucket.Reported, res.Status.ToString(), res.FailureDetail ?? res.FailureKind.ToString(), sw.Elapsed.TotalMilliseconds);
        var m = res.Mesh;
        var b = Judge2DMesh("DelaunayMesh2", spec.Id, actualKind, m.Vertices, m.Triangles, m.Neighbours, null, null, 0, 0, 0, false, sw.Elapsed.TotalMilliseconds);
        return MakeRow("DelaunayMesh2", spec, actualKind, b, res.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Row AuditCDT2(ModelSpec spec, string actualKind, List<Vector2d> pts, List<Index2i> segs)
    {
        if (pts.Count < 3) return MakeRow("ConstrainedDelaunayMesh2", spec, actualKind, Bucket.Reported, "EmptySlice", "<3 pts", 0);
        var inp = new ConstrainedMesh2Input();
        inp.Points.AddRange(pts);
        foreach (var s in segs) inp.Segments.Add(new Mesh2Segment(s.a, s.b));
        var sw = Stopwatch.StartNew();
        var res = new ConstrainedDelaunayMesh2().Compute(inp);
        sw.Stop();
        if (res.Status != Triangulation2Status.Success)
            return MakeRow("ConstrainedDelaunayMesh2", spec, actualKind, Bucket.Reported, res.Status.ToString(), res.FailureDetail ?? res.FailureKind.ToString(), sw.Elapsed.TotalMilliseconds);
        var m = res.Mesh;
        var b = Judge2DMesh("ConstrainedDelaunayMesh2", spec.Id, actualKind, m.Vertices, m.Triangles, m.Neighbours, null, null, 0, res.Diagnostics?.Count ?? 0, 0, false, sw.Elapsed.TotalMilliseconds);
        return MakeRow("ConstrainedDelaunayMesh2", spec, actualKind, b, res.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Row AuditQuality2(ModelSpec spec, string actualKind, List<Vector2d> pts, List<Index2i> segs)
    {
        if (pts.Count < 3) return MakeRow("QualityMesh2", spec, actualKind, Bucket.Reported, "EmptySlice", "<3 pts", 0);
        var inp = new ConstrainedMesh2Input();
        inp.Points.AddRange(pts);
        foreach (var s in segs) inp.Segments.Add(new Mesh2Segment(s.a, s.b));
        var sw = Stopwatch.StartNew();
        var res = new QualityMesh2().Compute(inp);
        sw.Stop();
        if (res.Status != Triangulation2Status.Success)
            return MakeRow("QualityMesh2", spec, actualKind, Bucket.Reported, res.Status.ToString(), res.FailureDetail ?? res.FailureKind.ToString(), sw.Elapsed.TotalMilliseconds);
        var m = res.Mesh;
        var b = Judge2DMesh("QualityMesh2", spec.Id, actualKind, m.Vertices, m.Triangles, m.Neighbours, m.BadTriangles, m.InputAngleExemptedTriangles, 20.0, res.Diagnostics?.Count ?? 0, m.BadTriangles.Count, m.SteinerLimitReached, sw.Elapsed.TotalMilliseconds);
        return MakeRow("QualityMesh2", spec, actualKind, b, res.Status.ToString(), lastDetail, sw.Elapsed.TotalMilliseconds);
    }

    static Bucket Judge2DMesh(string cls, string id, string kind, IReadOnlyList<Vector2d> verts, IReadOnlyList<Index3i> tris,
        IReadOnlyList<Index3i> nbrs, IReadOnlyList<int> badTris, IReadOnlyList<int> exemptTris, double minAngleDeg,
        int diagCount, int badCount, bool steinerLimit, double ms)
    {
        var issues = new List<string>();
        int nonFin = 0, badOrient = 0, unreportedLt20 = 0, incircle = 0;
        foreach (var v in verts)
            if (!double.IsFinite(v.x) || !double.IsFinite(v.y)) nonFin++;
        if (nonFin > 0) issues.Add($"nonFin={nonFin}");

        var badSet = badTris != null ? new HashSet<int>(badTris) : null;
        var exemptSet = exemptTris != null ? new HashSet<int>(exemptTris) : null;
        for (int ti = 0; ti < tris.Count; ti++) {
            var t = tris[ti];
            Vector2d a = verts[t.a], b = verts[t.b], c = verts[t.c];
            if (ExactPredicates.Orient2d(a, b, c) <= 0) badOrient++;
            if (minAngleDeg > 0 && (badSet == null || !badSet.Contains(ti)) && (exemptSet == null || !exemptSet.Contains(ti))) {
                double mA = Math.Min(AngleDeg(b - a, c - a), Math.Min(AngleDeg(c - b, a - b), AngleDeg(a - c, b - c)));
                if (mA < minAngleDeg - 1e-9) unreportedLt20++;
            }
            if (cls == "DelaunayMesh2" && nbrs != null) {
                var nb = nbrs[ti];
                for (int k = 0; k < 3; k++) {
                    int nt = nb[k];
                    if (nt < 0 || nt <= ti) continue;
                    var t2 = tris[nt];
                    int va = t[(k + 1) % 3], vb = t[(k + 2) % 3], opp = -1;
                    for (int m = 0; m < 3; m++) if (t2[m] != va && t2[m] != vb) opp = t2[m];
                    if (opp >= 0 && ExactPredicates.InCircle(a, b, c, verts[opp]) > 0) incircle++;
                }
            }
        }
        if (badOrient > 0) issues.Add($"badOrient={badOrient}");
        if (unreportedLt20 > 0) issues.Add($"unreportedLt20={unreportedLt20}");
        if (incircle > 0) issues.Add($"incircle={incircle}");
        int ov = Independent2DOverlapCount(verts, tris);
        if (ov > 0) issues.Add($"overlaps={ov}");
        if (issues.Count > 0) { lastDetail = string.Join(";", issues); return Bucket.SilentWrong; }

        var warn = new List<string>();
        if (cls != "QualityMesh2" && diagCount > 0) warn.Add($"diagnostics={diagCount}");
        if (cls == "QualityMesh2") {
            if (badCount > 0) warn.Add($"badTris={badCount}");
            if (steinerLimit) warn.Add("steinerLimit");
            if (tris.Count > 50000) warn.Add($"tris={tris.Count}");
        }
        if (warn.Count > 0) { lastDetail = string.Join(";", warn); return Bucket.AllowedBad; }
        lastDetail = "ok";
        return Bucket.Right;
    }

    // ================= Geometry helpers =================

    static DMesh3 MakeBox(Vector3d min, Vector3d max)
        => new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();

    static DMesh3 Shift(DMesh3 m, Vector3d d)
    {
        var c = new DMesh3(m, true);
        foreach (int vid in c.VertexIndices()) c.SetVertex(vid, c.GetVertex(vid) + d);
        return c;
    }

    static DMesh3 Scale(DMesh3 m, double s)
    {
        var c = new DMesh3(m, true);
        foreach (int vid in c.VertexIndices()) c.SetVertex(vid, c.GetVertex(vid) * s);
        return c;
    }

    static bool AllFinite(DMesh3 m)
    {
        foreach (int vid in m.VertexIndices()) {
            var v = m.GetVertex(vid);
            if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z)) return false;
        }
        return true;
    }

    static double SignedVolume(DMesh3 m)
    {
        if (m == null || m.TriangleCount == 0) return 0;
        Vector3d o = m.GetBounds().Center;
        double v6 = 0;
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            v6 += (m.GetVertex(t.a) - o).Dot((m.GetVertex(t.b) - o).Cross(m.GetVertex(t.c) - o));
        }
        return v6 / 6.0;
    }

    static int ComponentCount(DMesh3 m)
    {
        var cc = new MeshConnectedComponents(m);
        cc.FindConnectedT();
        return cc.Count;
    }

    static void ExtractTriArrays(DMesh3 m, out Vector3d[] a, out Vector3d[] b, out Vector3d[] c)
    {
        int n = m.TriangleCount;
        a = new Vector3d[n]; b = new Vector3d[n]; c = new Vector3d[n];
        int k = 0;
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            a[k] = m.GetVertex(t.a); b[k] = m.GetVertex(t.b); c[k] = m.GetVertex(t.c); k++;
        }
    }

    static double BruteForceWindingTriangles(Vector3d[] ta, Vector3d[] tb, Vector3d[] tc, Vector3d p)
    {
        double sum = 0.0;
        for (int i = 0; i < ta.Length; i++) {
            Vector3d a = ta[i] - p, b = tb[i] - p, c = tc[i] - p;
            double la = a.Length, lb = b.Length, lc = c.Length;
            if (la == 0 || lb == 0 || lc == 0) continue;
            sum += 2.0 * Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
        }
        return sum / (4.0 * Math.PI);
    }

    static List<Vector3d> SampleMeshSurface(DMesh3 m, int count, int seed)
    {
        var rng = new Random(seed);
        var tids = m.TriangleIndices().ToArray();
        var cdf = new double[tids.Length];
        double total = 0;
        for (int i = 0; i < tids.Length; i++) {
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            m.GetTriVertices(tids[i], ref v0, ref v1, ref v2);
            total += 0.5 * (v1 - v0).Cross(v2 - v0).Length;
            cdf[i] = total;
        }
        var pts = new List<Vector3d>(count);
        for (int s = 0; s < count && total > 0; s++) {
            int idx = Array.BinarySearch(cdf, rng.NextDouble() * total);
            if (idx < 0) idx = ~idx;
            if (idx >= tids.Length) idx = tids.Length - 1;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            m.GetTriVertices(tids[idx], ref v0, ref v1, ref v2);
            double r1 = Math.Sqrt(rng.NextDouble()), r2 = rng.NextDouble();
            pts.Add((1 - r1) * v0 + r1 * (1 - r2) * v1 + r1 * r2 * v2);
        }
        return pts;
    }

    static List<Vector3d> SampleInteriorPoints(DMesh3 m, int count, int seed)
    {
        var rng = new Random(seed);
        var b = m.GetBounds();
        var tree = new DMeshAABBTree3(m, true);
        tree.FastWindingNumber(b.Center);
        var pts = new List<Vector3d>(count);
        for (int i = 0; i < count * 150 && pts.Count < count; i++) {
            var p = new Vector3d(b.Min.x + rng.NextDouble() * b.Width, b.Min.y + rng.NextDouble() * b.Height, b.Min.z + rng.NextDouble() * b.Depth);
            if (tree.FastWindingNumber(p) > 0.7 && tree.WindingNumber(p) > 0.8) pts.Add(p);
        }
        return pts;
    }

    static List<Vector3d> SampleExteriorPoints(AxisAlignedBox3d b, int count, int seed)
    {
        var rng = new Random(seed);
        var pts = new List<Vector3d>(count);
        double w = Math.Max(b.Width, 1e-6), h = Math.Max(b.Height, 1e-6), d = Math.Max(b.Depth, 1e-6);
        for (int i = 0; i < count; i++) {
            double u = rng.NextDouble() * 1.4 - 0.2, v = rng.NextDouble() * 1.4 - 0.2, off = 0.2 + 0.5 * rng.NextDouble();
            pts.Add((i % 6) switch {
                0 => new Vector3d(b.Min.x - off * w, b.Min.y + u * h, b.Min.z + v * d),
                1 => new Vector3d(b.Max.x + off * w, b.Min.y + u * h, b.Min.z + v * d),
                2 => new Vector3d(b.Min.x + u * w, b.Min.y - off * h, b.Min.z + v * d),
                3 => new Vector3d(b.Min.x + u * w, b.Max.y + off * h, b.Min.z + v * d),
                4 => new Vector3d(b.Min.x + u * w, b.Min.y + v * h, b.Min.z - off * d),
                _ => new Vector3d(b.Min.x + u * w, b.Min.y + v * h, b.Max.z + off * d),
            });
        }
        return pts;
    }

    static bool Triangles2DOverlapExact(Vector2d a0, Vector2d a1, Vector2d a2, Vector2d b0, Vector2d b1, Vector2d b2)
    {
        if (ExactPredicates.Orient2d(a0, a1, a2) < 0) (a1, a2) = (a2, a1);
        if (ExactPredicates.Orient2d(b0, b1, b2) < 0) (b1, b2) = (b2, b1);
        if (ExactPredicates.Orient2d(a0, a1, a2) == 0 || ExactPredicates.Orient2d(b0, b1, b2) == 0) return false;
        return !Sep(a0, a1, b0, b1, b2) && !Sep(a1, a2, b0, b1, b2) && !Sep(a2, a0, b0, b1, b2)
            && !Sep(b0, b1, a0, a1, a2) && !Sep(b1, b2, a0, a1, a2) && !Sep(b2, b0, a0, a1, a2);
    }
    static bool Sep(Vector2d e0, Vector2d e1, Vector2d p0, Vector2d p1, Vector2d p2)
        => ExactPredicates.Orient2d(e0, e1, p0) <= 0 && ExactPredicates.Orient2d(e0, e1, p1) <= 0 && ExactPredicates.Orient2d(e0, e1, p2) <= 0;

    static int Independent2DOverlapCount(IReadOnlyList<Vector2d> verts, IReadOnlyList<Index3i> tris)
    {
        int n = tris.Count;
        if (n == 0) return 0;
        var items = new (double minX, double maxX, double minY, double maxY, int idx)[n];
        for (int i = 0; i < n; i++) {
            var t = tris[i];
            var p0 = verts[t.a]; var p1 = verts[t.b]; var p2 = verts[t.c];
            items[i] = (Math.Min(p0.x, Math.Min(p1.x, p2.x)), Math.Max(p0.x, Math.Max(p1.x, p2.x)),
                Math.Min(p0.y, Math.Min(p1.y, p2.y)), Math.Max(p0.y, Math.Max(p1.y, p2.y)), i);
        }
        Array.Sort(items, (x, y) => x.minX.CompareTo(y.minX));
        int ov = 0;
        for (int i = 0; i < n; i++) {
            var a = items[i]; var ta = tris[a.idx];
            Vector2d a0 = verts[ta.a], a1 = verts[ta.b], a2 = verts[ta.c];
            for (int j = i + 1; j < n; j++) {
                var b = items[j];
                if (b.minX >= a.maxX) break;
                if (b.maxY <= a.minY || b.minY >= a.maxY) continue;
                var tb = tris[b.idx];
                if (Triangles2DOverlapExact(a0, a1, a2, verts[tb.a], verts[tb.b], verts[tb.c])) ov++;
            }
        }
        return ov;
    }

    static double AngleDeg(Vector2d u, Vector2d v)
    {
        double lu = u.Length, lv = v.Length;
        return (lu == 0 || lv == 0) ? 0 : Math.Acos(Math.Clamp(u.Dot(v) / (lu * lv), -1.0, 1.0)) * (180.0 / Math.PI);
    }

    static (List<Vector2d> pts, List<Index2i> segs) SliceMeshZ(DMesh3 m)
    {
        var b = m.GetBounds();
        var r = SliceAtZ(m, b.Center.z);
        if (r.pts.Count >= 3) return r;
        return SliceAtZ(m, b.Min.z + 0.37 * b.Depth);
    }

    static (List<Vector2d> pts, List<Index2i> segs) SliceAtZ(DMesh3 m, double zPlane)
    {
        var pts = new List<Vector2d>();
        var keyToIdx = new Dictionary<(long, long), int>();
        var segs = new List<Index2i>();
        int GetIdx(Vector2d p)
        {
            var k = ((long)Math.Round(p.x * 1e6), (long)Math.Round(p.y * 1e6));
            if (keyToIdx.TryGetValue(k, out int id)) return id;
            id = pts.Count; pts.Add(p); keyToIdx[k] = id; return id;
        }
        foreach (int tid in m.TriangleIndices()) {
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            m.GetTriVertices(tid, ref v0, ref v1, ref v2);
            double d0 = v0.z - zPlane, d1 = v1.z - zPlane, d2 = v2.z - zPlane;
            var hits = new List<Vector2d>(3);
            void Edge(Vector3d a, double da, Vector3d b, double db)
            {
                if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                    double t = da / (da - db);
                    hits.Add(new Vector2d(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)));
                } else if (da == 0) hits.Add(new Vector2d(a.x, a.y));
            }
            Edge(v0, d0, v1, d1); Edge(v1, d1, v2, d2); Edge(v2, d2, v0, d0);
            if (hits.Count >= 2) {
                int i0 = GetIdx(hits[0]), i1 = GetIdx(hits[1]);
                if (i0 != i1) segs.Add(new Index2i(i0, i1));
            }
        }
        return (pts, segs);
    }
}
