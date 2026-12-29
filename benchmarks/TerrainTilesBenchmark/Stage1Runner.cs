using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using g3;
using gs;

namespace TerrainTilesBenchmark
{
    public static class Stage1Runner
    {
        public static int Run(string dataDir, string resultsDir, bool includeBaselineVerify)
        {
            Directory.CreateDirectory(resultsDir);
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

            var sb = new StringBuilder();
            string sha = GetGitSha();
            sb.AppendLine($"# Stage 1 Measurement Output (`{sha}`)");
            sb.AppendLine();

            Console.WriteLine($"Stage 1 running on SHA {sha} (CPU affinity mask = 0x{Process.GetCurrentProcess().ProcessorAffinity.ToInt64():X}, logical CPUs = {Environment.ProcessorCount})");

            // 1. Synthetic / adversarial checks (tilted plane, cliffs 1 cell beside edge, corners, E2 counterexample search, planted cracks)
            Console.WriteLine("\n=== Synthetic & Adversarial Checks ===");
            var checks = new List<CheckSummary>
            {
                AdversarialTests.CheckTiltedPlane(0, 0, "local"),
                AdversarialTests.CheckTiltedPlane(632117.25, 5712043.5, "utm")
            };
            checks.AddRange(AdversarialTests.CheckMadeCliffsAndCorners());
            checks.Add(AdversarialTests.CheckPlantedCracks());
            foreach (var c in checks)
                Console.WriteLine($"  [{(c.Passed ? "PASS" : "FAIL")}] {c.Name}: {c.Detail}");

            // 2. Load the 5 real USGS terrains
            var grids = new Dictionary<string, HeightGrid>();
            foreach (var spec in UsgsFetcher.Specs)
                grids[spec.Name] = UsgsFetcher.LoadGrid(dataDir, spec.Name);

            // 3. Main matrix: 5 terrains x {2^level, 4^level} x {E1, E2}, 4 levels, TileSize = 128
            double[] sched2 = { 0.1, 0.2, 0.4, 0.8 };
            double[] sched4 = { 0.1, 0.4, 1.6, 6.4 };
            var schedules = new (string name, double[] eps)[] { ("2^level", sched2), ("4^level", sched4) };
            int tileSize = 128;

            // Cache whole-terrain TerrainGridTin & plain-grid results by (terrain, eps)
            var wholeCache = new Dictionary<(string, double), (int tris, int verts, double node, double surf, double sec, TerrainGridTinStatus status)>();
            var plainCache = new Dictionary<(string, double), PlainGridResult>();

            var allRows = new List<object>();
            var viewRows = new List<object>();
            var crackRows = new List<object>();

            foreach (var spec in UsgsFetcher.Specs)
            {
                HeightGrid g = grids[spec.Name];
                Console.WriteLine($"\n=== Terrain: {spec.Name} ({g.NX}x{g.NY}, origin=({g.X0},{g.Y0}), cell={g.CellSize}) ===");

                // Collect unique epsilons for baselines
                foreach (double eps in sched2.Concat(sched4).Distinct().OrderBy(x => x))
                {
                    var sw = Stopwatch.StartNew();
                    var w = new TerrainGridTin { Grid = g, Epsilon = eps };
                    w.Compute();
                    sw.Stop();
                    wholeCache[(spec.Name, eps)] = (
                        w.Result?.TriangleCount ?? 0, w.Result?.VertexCount ?? 0,
                        w.NodeError, w.SurfaceError, sw.Elapsed.TotalSeconds, w.Status);
                    plainCache[(spec.Name, eps)] = PlainGridBaseline.FindBestStride(g, eps);
                    Console.WriteLine($"  baseline eps={eps:F2}: whole={wholeCache[(spec.Name, eps)].tris,6} tris ({sw.Elapsed.TotalSeconds:F2}s) | " +
                        $"plain s={plainCache[(spec.Name, eps)].Stride,2} ({plainCache[(spec.Name, eps)].Triangles,6} tris, surf={plainCache[(spec.Name, eps)].SurfaceError:F4})");
                }

                foreach (var sched in schedules)
                {
                    foreach (var rule in new[] { EdgeRule.E1, EdgeRule.E2 })
                    {
                        var res = TiledTinPrototype.Build(g, tileSize, sched.eps, rule, maxThreads: 4, buildOrder: "forward", verifyEveryTile: true);
                        int L = sched.eps.Length;

                        // Per-level stats
                        var avgBasePerTile = new double[L];
                        var avgSkirtPerTile = new double[L];
                        var avgStripPerSeam = new double[L];
                        double worstCrossLevelGap = 0.0;
                        int crossLevelPairsChecked = 0;
                        int stripFails = 0;
                        string firstStripErr = "";
                        double maxF32CenterGap = 0.0, maxF32DatumGap = 0.0;
                        int sameLevelFails = 0;
                        string firstSameErr = "";

                        double globalMidZ = Math.Round(0.5 * (g.Z.Where(HeightGrid.IsData).Min() + g.Z.Where(HeightGrid.IsData).Max()));

                        // Build shared interior seam counts & verify all level pairs
                        for (int l = 0; l < L; ++l)
                        {
                            int tris = 0, verts = 0, violTiles = 0, skirtTrisSum = 0;
                            double maxNode = 0, maxSurf = 0;
                            int validTileCnt = 0;
                            for (int ty = 0; ty < res.TilesY; ++ty)
                            {
                                for (int tx = 0; tx < res.TilesX; ++tx)
                                {
                                    var t = res.Tiles[tx, ty, l];
                                    if (!t.HasData || t.Mesh == null) continue;
                                    validTileCnt++;
                                    tris += t.Mesh.TriangleCount;
                                    verts += t.Mesh.VertexCount;
                                    maxNode = Math.Max(maxNode, t.CheckedNodeError);
                                    maxSurf = Math.Max(maxSurf, t.CheckedSurfaceError);
                                    if (t.CheckedSurfaceError > sched.eps[l] + 1e-12) violTiles++;
                                    var sharedSegs = TiledTinPrototype.ExtractSharedInteriorEdges(res, tx, ty, l);
                                    skirtTrisSum += 2 * sharedSegs.Count;
                                }
                            }
                            avgBasePerTile[l] = validTileCnt > 0 ? (double)tris / validTileCnt : 0;
                            avgSkirtPerTile[l] = validTileCnt > 0 ? (double)skirtTrisSum / validTileCnt : 0;

                            // Same-level exact crack check
                            var exactCrack = CrackChecker.CheckSameLevelExact(
                                $"{spec.Name}-{sched.name}-{rule}-L{l}", g, res.TilesX, res.TilesY,
                                (tx, ty) => res.Tiles[tx, ty, l].Mesh, res.TileBounds);
                            if (!exactCrack.Passed) { sameLevelFails++; if (firstSameErr.Length == 0) firstSameErr = exactCrack.Detail; }

                            // Float32 UTM crack check (a) with per-tile bounds.Center (GLTFWriter default)
                            var f32Center = CrackChecker.CheckSameLevelFloat32Utm(
                                $"{spec.Name}-{sched.name}-{rule}-L{l}-center", g, res.TilesX, res.TilesY,
                                (tx, ty) => res.Tiles[tx, ty, l].Mesh,
                                (tx, ty) => CrackChecker.MeshBoundsCenter(res.Tiles[tx, ty, l].Mesh),
                                res.TileBounds);
                            maxF32CenterGap = Math.Max(maxF32CenterGap, f32Center.MaxFloat32Gap);

                            // Float32 UTM crack check (b) with shared datum Z + tile-corner integer XY origin
                            var f32Datum = CrackChecker.CheckSameLevelFloat32Utm(
                                $"{spec.Name}-{sched.name}-{rule}-L{l}-datum", g, res.TilesX, res.TilesY,
                                (tx, ty) => res.Tiles[tx, ty, l].Mesh,
                                (tx, ty) =>
                                {
                                    var bb = res.TileBounds(tx, ty);
                                    return new Vector3d(
                                        g.X0 + (bb.ci0 + (bb.ci1 - bb.ci0) / 2) * g.CellSize,
                                        g.Y0 + (bb.cj0 + (bb.cj1 - bb.cj0) / 2) * g.CellSize,
                                        globalMidZ);
                                },
                                res.TileBounds);
                            maxF32DatumGap = Math.Max(maxF32DatumGap, f32Datum.MaxFloat32Gap);

                            var wb = wholeCache[(spec.Name, sched.eps[l])];
                            var pb = plainCache[(spec.Name, sched.eps[l])];
                            Console.WriteLine($"  {sched.name,-7} {rule} L{l} eps={sched.eps[l],4:F2}: tris={tris,6} (+sk={skirtTrisSum,5}) " +
                                $"node={maxNode:F4} surf={maxSurf:F4} viol={violTiles,2} | whole={wb.tris,6} ({(wb.tris > 0 ? (double)tris / wb.tris : 0):F2}x) | " +
                                $"plain={pb.Triangles,6} (s={pb.Stride,2}, {(pb.Triangles > 0 ? (double)tris / pb.Triangles : 0):F2}x) | t={res.BuildSeconds:F2}s");

                            allRows.Add(new
                            {
                                terrain = spec.Name,
                                schedule = sched.name,
                                rule = rule.ToString(),
                                level = l,
                                eps = sched.eps[l],
                                tilesX = res.TilesX,
                                tilesY = res.TilesY,
                                validTiles = validTileCnt,
                                baseTris = tris,
                                baseVerts = verts,
                                skirtOrWallTris = skirtTrisSum,
                                maxNodeError = maxNode,
                                maxSurfaceError = maxSurf,
                                violatingTiles = violTiles,
                                wholeTris = wb.tris,
                                wholeSec = wb.sec,
                                wholeSurfError = wb.surf,
                                plainStride = pb.Stride,
                                plainTris = pb.Triangles,
                                plainSurfError = pb.plainErr(),
                                buildSeconds = res.BuildSeconds,
                                seamSeconds = res.SeamSeconds,
                                tileSeconds = res.TileSeconds,
                                peakWorkingSetMB = res.PeakWorkingSetBytes / (1024.0 * 1024.0),
                                retainedHeapDeltaMB = res.RetainedHeapDeltaBytes / (1024.0 * 1024.0),
                                nonIntegerSeamPoints = res.NonIntegerSeamPoints,
                                sameLevelCrackPassed = exactCrack.Passed,
                                f32CenterGapM = f32Center.MaxFloat32Gap,
                                f32DatumGapM = f32Datum.MaxFloat32Gap
                            });
                        }

                        // Cross-level pairs check (all lf, lc) for (a) joining strips, (b) skirts, (c) common-bottom wall
                        var stripTriSums = new double[L];
                        var stripCounts = new int[L];
                        for (int ty = 0; ty < res.TilesY; ++ty)
                        {
                            for (int tx = 0; tx < res.TilesX; ++tx)
                            {
                                var bA = res.TileBounds(tx, ty);
                                if (tx + 1 < res.TilesX)
                                    CheckCrossSeam(res, bA, true, tx, ty, tx + 1, ty, sched.eps.Length, ref crossLevelPairsChecked, ref worstCrossLevelGap, ref stripFails, ref firstStripErr, stripTriSums, stripCounts);
                                if (ty + 1 < res.TilesY)
                                    CheckCrossSeam(res, bA, false, tx, ty, tx, ty + 1, sched.eps.Length, ref crossLevelPairsChecked, ref worstCrossLevelGap, ref stripFails, ref firstStripErr, stripTriSums, stripCounts);
                            }
                        }
                        for (int l = 0; l < L; ++l)
                            avgStripPerSeam[l] = stripCounts[l] > 0 ? stripTriSums[l] / stripCounts[l] : 0;

                        Console.WriteLine($"    -> cracks: sameLevelFails={sameLevelFails} ({firstSameErr}) | crossPairs={crossLevelPairsChecked} stripFails={stripFails} ({firstStripErr}) " +
                            $"maxCrossGap={worstCrossLevelGap:F4}m zBot={res.GlobalBottomZ:F2}m | f32Center={maxF32CenterGap:E3}m f32Datum={maxF32DatumGap:E3}m | nonIntSeam={res.NonIntegerSeamPoints}");

                        crackRows.Add(new
                        {
                            terrain = spec.Name,
                            schedule = sched.name,
                            rule = rule.ToString(),
                            sameLevelFails,
                            firstSameErr,
                            crossLevelPairsChecked,
                            stripFails,
                            firstStripErr,
                            maxCrossLevelGapM = worstCrossLevelGap,
                            globalMinZ = res.GlobalMinZ,
                            globalBottomZ = res.GlobalBottomZ,
                            skirtDepthNeededM = worstCrossLevelGap,
                            skirtDepth2xMaxEpsM = 2.0 * sched.eps[^1],
                            maxF32CenterGapM = maxF32CenterGap,
                            maxF32DatumGapM = maxF32DatumGap
                        });

                        // View SSE evaluation (fixed perspective horizon view at 1.0 px and 2.0 px)
                        if (rule == EdgeRule.E2)
                        {
                            foreach (double pxErr in new[] { 1.0, 2.0 })
                            {
                                var v = ViewLodEval.EvaluateHorizonView(
                                    sched.name, 32, 32, tileSize * g.CellSize,
                                    sched.eps, avgBasePerTile, avgSkirtPerTile, avgStripPerSeam,
                                    pixelErrorTarget: pxErr);
                                Console.WriteLine($"    -> horizonView(32x32 tiles, {pxErr:F1}px): levels=[{string.Join(",", v.LevelCounts)}] " +
                                    $"base={v.BaseTriangles} +(a)={v.StripTriangles} +(b/c)={v.SkirtTriangles} maxSSE={v.MaxObservedSsePx:F2}px");
                                viewRows.Add(new
                                {
                                    terrain = spec.Name,
                                    schedule = sched.name,
                                    rule = rule.ToString(),
                                    pixelError = pxErr,
                                    levelCounts = v.LevelCounts,
                                    baseTriangles = v.BaseTriangles,
                                    stripTriangles = v.StripTriangles,
                                    skirtOrWallTriangles = v.SkirtTriangles,
                                    totalWithA = v.BaseTriangles + v.StripTriangles,
                                    totalWithBC = v.BaseTriangles + v.SkirtTriangles,
                                    maxSsePx = v.MaxObservedSsePx
                                });
                            }
                        }
                    }
                }
            }

            // 4. Uneven division check (crop steep & coast to 450 x 410, not divisible by 128!)
            Console.WriteLine("\n=== Uneven Division Check (450 x 410) ===");
            var unevenSummaries = new List<CheckSummary>();
            foreach (string name in new[] { "steep", "coast" })
            {
                var crop = TiledTinPrototype.CopySubGrid(grids[name], 0, 0, 449, 409);
                var res = TiledTinPrototype.Build(crop, 128, sched2, EdgeRule.E2, maxThreads: 4);
                bool ok = true;
                string err = "";
                for (int l = 0; l < sched2.Length; ++l)
                {
                    var cr = CrackChecker.CheckSameLevelExact($"uneven-{name}-L{l}", crop, res.TilesX, res.TilesY, (tx, ty) => res.Tiles[tx, ty, l].Mesh, res.TileBounds);
                    if (!cr.Passed) { ok = false; err = cr.Detail; }
                    for (int ty = 0; ty < res.TilesY; ++ty)
                        for (int tx = 0; tx < res.TilesX; ++tx)
                            if (res.Tiles[tx, ty, l].HasData && res.Tiles[tx, ty, l].CheckedSurfaceError > sched2[l] + 1e-12)
                            {
                                ok = false;
                                err = $"tile({tx},{ty}) L{l} surf={res.Tiles[tx, ty, l].CheckedSurfaceError:F4}";
                            }
                }
                var sum = new CheckSummary($"Uneven({name},450x410)", ok, $"tiles={res.TilesX}x{res.TilesY} {err}");
                unevenSummaries.Add(sum);
                Console.WriteLine($"  [{(sum.Passed ? "PASS" : "FAIL")}] {sum.Name}: {sum.Detail}");
            }

            // 5. Synthetic NaN hole crossing a shared seam (on flat terrain)
            Console.WriteLine("\n=== Synthetic Seam-Crossing NoData Check ===");
            {
                var g = TiledTinPrototype.CopySubGrid(grids["flat"], 0, 0, 256, 256);
                for (int j = 110; j <= 145; ++j)
                    for (int i = 115; i <= 140; ++i)
                        g[i, j] = double.NaN;
                g[128, 40] = double.NaN; // single NaN node on the seam!
                var res = TiledTinPrototype.Build(g, 128, sched2, EdgeRule.E2, maxThreads: 4);
                bool ok = true; string err = "";
                for (int l = 0; l < sched2.Length; ++l)
                {
                    var cr = CrackChecker.CheckSameLevelExact($"nan-seam-L{l}", g, res.TilesX, res.TilesY, (tx, ty) => res.Tiles[tx, ty, l].Mesh, res.TileBounds);
                    if (!cr.Passed) { ok = false; err = cr.Detail; }
                    for (int ty = 0; ty < res.TilesY; ++ty)
                        for (int tx = 0; tx < res.TilesX; ++tx)
                            if (res.Tiles[tx, ty, l].HasData && res.Tiles[tx, ty, l].CheckedSurfaceError > sched2[l] + 1e-12)
                            { ok = false; err = $"tile({tx},{ty}) L{l} surf={res.Tiles[tx, ty, l].CheckedSurfaceError:F4}"; }
                }
                var sum = new CheckSummary("SeamCrossingNoData", ok, err.Length == 0 ? "all 4 levels clean & within eps" : err);
                unevenSummaries.Add(sum);
                Console.WriteLine($"  [{(sum.Passed ? "PASS" : "FAIL")}] {sum.Name}: {sum.Detail}");
            }

            // 6. UTM vs Local coordinates check (steep & city)
            Console.WriteLine("\n=== UTM vs Local Check ===");
            foreach (string name in new[] { "steep", "city" })
            {
                var utm = grids[name];
                var loc = new HeightGrid((double[])utm.Z.Clone(), utm.NX, utm.NY, 0.0, 0.0, utm.CellSize);
                var rU = TiledTinPrototype.Build(utm, 128, sched2, EdgeRule.E2, maxThreads: 4);
                var rL = TiledTinPrototype.Build(loc, 128, sched2, EdgeRule.E2, maxThreads: 4);
                int triDiff = 0;
                double maxLocalUtmZDiff = 0;
                for (int l = 0; l < sched2.Length; ++l)
                    for (int ty = 0; ty < rU.TilesY; ++ty)
                        for (int tx = 0; tx < rU.TilesX; ++tx)
                        {
                            triDiff += Math.Abs(rU.Tiles[tx, ty, l].Mesh.TriangleCount - rL.Tiles[tx, ty, l].Mesh.TriangleCount);
                            maxLocalUtmZDiff = Math.Max(maxLocalUtmZDiff, Math.Abs(rU.Tiles[tx, ty, l].CheckedSurfaceError - rL.Tiles[tx, ty, l].CheckedSurfaceError));
                        }
                Console.WriteLine($"  {name}: totalTriDiff={triDiff}, maxSurfErrDiff={maxLocalUtmZDiff:E3}");
            }

            // 7. Thread-count (1, 2, 4) & build-order determinism check + parallel speedup
            Console.WriteLine("\n=== Thread & Build-Order Determinism + Scaling (hilly, steep; E2 2^level) ===");
            var detRows = new List<object>();
            foreach (string name in new[] { "hilly", "steep" })
            {
                var g = grids[name];
                var r1 = TiledTinPrototype.Build(g, 128, sched2, EdgeRule.E2, maxThreads: 1, buildOrder: "forward", verifyEveryTile: false);
                var r2 = TiledTinPrototype.Build(g, 128, sched2, EdgeRule.E2, maxThreads: 2, buildOrder: "forward", verifyEveryTile: false);
                var r4 = TiledTinPrototype.Build(g, 128, sched2, EdgeRule.E2, maxThreads: 4, buildOrder: "forward", verifyEveryTile: false);
                var rRev = TiledTinPrototype.Build(g, 128, sched2, EdgeRule.E2, maxThreads: 4, buildOrder: "reverse", verifyEveryTile: false);
                var rShuf = TiledTinPrototype.Build(g, 128, sched2, EdgeRule.E2, maxThreads: 4, buildOrder: "shuffled:42", verifyEveryTile: false);

                ulong h1 = r1.TotalHash(), h2 = r2.TotalHash(), h4 = r4.TotalHash(), hr = rRev.TotalHash(), hs = rShuf.TotalHash();
                bool allEq = h1 == h2 && h1 == h4 && h1 == hr && h1 == hs;
                Console.WriteLine($"  {name,-6}: hash={h1:x16} eq={allEq} | 1t={r1.BuildSeconds:F2}s 2t={r2.BuildSeconds:F2}s ({r1.BuildSeconds / r2.BuildSeconds:F2}x) " +
                    $"4t={r4.BuildSeconds:F2}s ({r1.BuildSeconds / r4.BuildSeconds:F2}x) rev={rRev.BuildSeconds:F2}s shuf={rShuf.BuildSeconds:F2}s");
                detRows.Add(new
                {
                    terrain = name,
                    hash = h1.ToString("x16"),
                    allBitIdentical = allEq,
                    sec1t = r1.BuildSeconds,
                    sec2t = r2.BuildSeconds,
                    sec4t = r4.BuildSeconds,
                    speedup2t = r1.BuildSeconds / r2.BuildSeconds,
                    speedup4t = r1.BuildSeconds / r4.BuildSeconds
                });
            }

            // Write raw JSON results
            var payload = new
            {
                sha,
                timestampUtc = DateTime.UtcNow.ToString("o"),
                tileSize,
                syntheticChecks = checks,
                unevenAndNoDataChecks = unevenSummaries,
                rows = allRows,
                crackRows,
                viewRows,
                determinismRows = detRows
            };
            string jsonPath = Path.Combine(resultsDir, "stage1.json");
            File.WriteAllText(jsonPath, JsonSerializer.Serialize(payload, new JsonSerializerOptions { WriteIndented = true }));
            Console.WriteLine($"\nWrote {jsonPath}");
            return 0;
        }

        static double plainErr(this PlainGridResult r) => r.SurfaceError;

        static void CheckCrossSeam(
            TiledBuildResult res,
            (int ci0, int cj0, int ci1, int cj1) bA,
            bool isVert,
            int txA, int tyA, int txB, int tyB,
            int levelCount,
            ref int pairsChecked,
            ref double worstVertGap,
            ref int stripFails,
            ref string firstStripErr,
            double[] stripTriSums,
            int[] stripCounts)
        {
            double seamCoord = isVert ? res.Grid.X0 + bA.ci1 * res.Grid.CellSize : res.Grid.Y0 + bA.cj1 * res.Grid.CellSize;
            double sMin = isVert ? res.Grid.Y0 + bA.cj0 * res.Grid.CellSize : res.Grid.X0 + bA.ci0 * res.Grid.CellSize;
            double sMax = isVert ? res.Grid.Y0 + bA.cj1 * res.Grid.CellSize : res.Grid.X0 + bA.ci1 * res.Grid.CellSize;
            int fixedIdx = isVert ? bA.ci1 : bA.cj1;
            int s0 = isVert ? bA.cj0 : bA.ci0;

            for (int lA = 0; lA < levelCount; ++lA)
            {
                var tA = res.Tiles[txA, tyA, lA];
                var segA = CrackChecker.ExtractSeamBoundarySegments(tA.Mesh, isVert, seamCoord, sMin, sMax);
                var polyA = TiledTinPrototype.ExtractSeamPolyline(res.Grid, isVert, fixedIdx, s0, isVert ? res.VSeams[lA][txA + 1, tyA] : res.HSeams[lA][txA, tyA + 1]);
                for (int lB = 0; lB < levelCount; ++lB)
                {
                    var tB = res.Tiles[txB, tyB, lB];
                    var segB = CrackChecker.ExtractSeamBoundarySegments(tB.Mesh, isVert, seamCoord, sMin, sMax);
                    var polyB = TiledTinPrototype.ExtractSeamPolyline(res.Grid, isVert, fixedIdx, s0, isVert ? res.VSeams[lB][txB, tyB] : res.HSeams[lB][txB, tyB]);
                    pairsChecked++;
                    double vGap = CrackChecker.MeasureVerticalSeamGap(polyA, polyB, isVert);
                    if (!double.IsInfinity(vGap) && vGap > worstVertGap) worstVertGap = vGap;

                    if (lA == lB) continue;
                    // For joining strip (a), finer level is the smaller index! Also ignore coastline-only edges backed by NaN on the neighbor tile.
                    bool BothHaveData(SeamSegment s)
                    {
                        double sa = isVert ? Math.Min(s.A.y, s.B.y) : Math.Min(s.A.x, s.B.x);
                        double sb = isVert ? Math.Max(s.A.y, s.B.y) : Math.Max(s.A.x, s.B.x);
                        double org = isVert ? res.Grid.Y0 : res.Grid.X0;
                        int lo = (int)Math.Round((sa - org) / res.Grid.CellSize);
                        int hi = (int)Math.Round((sb - org) / res.Grid.CellSize);
                        bool Ok(int ci, int cj) =>
                            ci >= 0 && cj >= 0 && ci < res.Grid.NX - 1 && cj < res.Grid.NY - 1 &&
                            HeightGrid.IsData(res.Grid[ci, cj]) && HeightGrid.IsData(res.Grid[ci + 1, cj]) &&
                            HeightGrid.IsData(res.Grid[ci, cj + 1]) && HeightGrid.IsData(res.Grid[ci + 1, cj + 1]);
                        for (int k = lo; k < hi; ++k)
                            if ((isVert ? Ok(fixedIdx - 1, k) : Ok(k, fixedIdx - 1)) && (isVert ? Ok(fixedIdx, k) : Ok(k, fixedIdx)))
                                return true;
                        return false;
                    }
                    var fineSegs = (lA < lB ? segA : segB).Where(BothHaveData).ToList();
                    var coarseSegs = (lA < lB ? segB : segA).Where(BothHaveData).ToList();
                    if (fineSegs.Count == 0 && coarseSegs.Count == 0) continue;
                    DMesh3 strip = CrackClosure.BuildJoiningStrip(fineSegs, coarseSegs, isVert);
                    if (!CrackChecker.CheckJoiningStripClosed(strip, fineSegs, coarseSegs, out string err))
                    {
                        stripFails++;
                        if (firstStripErr.Length == 0)
                            firstStripErr = $"{(isVert ? "V" : "H")}({txA},{tyA})L{lA}-({txB},{tyB})L{lB}: {err}";
                    }
                    if (Math.Abs(lA - lB) == 1)
                    {
                        int lf = Math.Min(lA, lB);
                        stripTriSums[lf] += strip.TriangleCount;
                        stripCounts[lf]++;
                    }
                }
            }
        }

        static string GetGitSha()
        {
            try
            {
                var p = Process.Start(new ProcessStartInfo("git", "rev-parse HEAD")
                {
                    RedirectStandardOutput = true,
                    UseShellExecute = false
                });
                string s = p.StandardOutput.ReadToEnd().Trim();
                p.WaitForExit();
                return s;
            }
            catch { return "unknown"; }
        }
    }
}
