using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;
using PcHarness;

namespace WnncProto
{
    static class Program
    {
        static DMesh3 LoadMesh(string meshDir, string id)
        {
            foreach (string f in Directory.GetFiles(meshDir)) {
                string name = Path.GetFileName(f);
                if (name.StartsWith(id + ".", StringComparison.Ordinal)) {
                    DMesh3 m = StandardMeshReader.ReadMesh(f);
                    if (m == null || m.TriangleCount == 0)
                        throw new InvalidOperationException("Failed to read mesh " + f);
                    return m;
                }
            }
            throw new FileNotFoundException("Mesh not found for id " + id + " in " + meshDir);
        }

        static double Percentile(List<double> sorted, double p)
        {
            if (sorted.Count == 0) return 0;
            double idx = (sorted.Count - 1) * p;
            int lo = (int)idx, hi = Math.Min(lo + 1, sorted.Count - 1);
            return sorted[lo] + (sorted[hi] - sorted[lo]) * (idx - lo);
        }

        static int RunStep1(string csvPath, string meshDir, string outJson)
        {
            var lines = File.ReadAllLines(csvPath);
            var results = new List<Dictionary<string, object>>();
            var catCounts = new Dictionary<string, int>();
            var thinBands = new Dictionary<string, int>();
            var meshCache = new Dictionary<string, (DMesh3 dm, RawMesh rm, bool hasNested, int comps, int openEdges)>();

            for (int li = 1; li < lines.Length; li++) {
                if (string.IsNullOrWhiteSpace(lines[li])) continue;
                string[] cols = lines[li].Split(',');
                string id = cols[0], variant = cols[1], pattern = cols[2];
                int density = int.Parse(cols[3], CultureInfo.InvariantCulture);
                double noise = double.Parse(cols[4], CultureInfo.InvariantCulture);
                bool useSc = cols[5] == "1";
                bool cleanPeerOk = cols[10] == "1";
                bool evenPeerOk = cols[11] == "1";

                if (!meshCache.TryGetValue(id, out var mc)) {
                    DMesh3 dm = LoadMesh(meshDir, id);
                    RawMesh rm = RawMesh.FromDMesh(dm);
                    int openEdges = 0;
                    foreach (int e in dm.EdgeIndices()) if (dm.IsBoundaryEdge(e)) openEdges++;
                    var comps = new MeshConnectedComponents(dm);
                    comps.FindConnectedT();
                    bool hasNested = false;
                    if (comps.Count > 1) {
                        var compMeshes = new List<DMeshAABBTree3>();
                        var compCent = new List<Vector3d>();
                        for (int ci = 0; ci < comps.Count; ci++) {
                            var sub = new DMesh3(dm.Components);
                            var vmap = new Dictionary<int, int>();
                            Vector3d csum = Vector3d.Zero; int ccnt = 0;
                            foreach (int t in comps.Components[ci].Indices) {
                                Index3i tri = dm.GetTriangle(t);
                                int a = vmap.TryGetValue(tri.a, out int va) ? va : (vmap[tri.a] = sub.AppendVertex(dm.GetVertex(tri.a)));
                                int b = vmap.TryGetValue(tri.b, out int vb) ? vb : (vmap[tri.b] = sub.AppendVertex(dm.GetVertex(tri.b)));
                                int c = vmap.TryGetValue(tri.c, out int vc) ? vc : (vmap[tri.c] = sub.AppendVertex(dm.GetVertex(tri.c)));
                                sub.AppendTriangle(a, b, c);
                                csum += dm.GetVertex(tri.a); ccnt++;
                            }
                            compMeshes.Add(new DMeshAABBTree3(sub, true));
                            compCent.Add(ccnt > 0 ? csum / ccnt : Vector3d.Zero);
                        }
                        for (int a = 0; a < comps.Count && !hasNested; a++) {
                            for (int b = 0; b < comps.Count && !hasNested; b++) {
                                if (a == b) continue;
                                if (compMeshes[b].IsInside(compCent[a])) hasNested = true;
                            }
                        }
                    }
                    mc = (dm, rm, hasNested, comps.Count, openEdges);
                    meshCache[id] = mc;
                }

                var cloud = Samplers.Sample(mc.rm, density, pattern, noise, 101);
                var pcn = new PointCloudNormals(cloud.Points) {
                    ScannerPositions = useSc ? cloud.ScannerPositions : null,
                    Parallel = true
                };
                pcn.Compute();

                double probeDist = pcn.ProbeFactor * (pcn.UsedAlpha + pcn.UsedOffset);
                double bothOut = 0, bothIn = 0, farWrap = 0, wallBelow2P = 0, wallBelow15S = 0;
                var wallsOverS = new List<double>(cloud.Points.Length);
                if (pcn.Wrap != null && pcn.Spacing > 0) {
                    var wrapTree = new DMeshAABBTree3(pcn.Wrap, true);
                    int n = cloud.Points.Length;
                    for (int i = 0; i < n; i++) {
                        Vector3d p = cloud.Points[i];
                        Vector3d ax = pcn.Normals[i];
                        double ws = cloud.WallThickness[i] / pcn.Spacing;
                        wallsOverS.Add(ws);
                        if (cloud.WallThickness[i] < 2.0 * probeDist) wallBelow2P++;
                        if (ws < 1.5) wallBelow15S++;
                        int tid = wrapTree.FindNearestTriangle(p, out double sqr);
                        if (tid == DMesh3.InvalidID || Math.Sqrt(sqr) > 0.9 * pcn.UsedAlpha) farWrap++;
                        if (!pcn.Confident[i] && ax.LengthSquared > 1e-20) {
                            Vector3d u = ax.Normalized;
                            bool in1 = wrapTree.IsInside(p + probeDist * u);
                            bool in2 = wrapTree.IsInside(p - probeDist * u);
                            if (!in1 && !in2) bothOut++;
                            else if (in1 && in2) bothIn++;
                        }
                    }
                    bothOut /= n; bothIn /= n; farWrap /= n; wallBelow2P /= n; wallBelow15S /= n;
                }
                wallsOverS.Sort();
                double p05WallS = Percentile(wallsOverS, 0.05);
                double minWallS = wallsOverS.Count > 0 ? wallsOverS[0] : 0;

                // Area-weighted confident share + d6 spread using PointCloudNormals' d6 neighbor (6th NN)
                var uniq = ProtoPipeline.UniquePoints(cloud.Points, out int[] map);
                var psU = new DMesh3(true, false, false, false);
                foreach (var p in uniq) psU.AppendVertex(p);
                var ptTree = new PointAABBTree3(psU, true);
                var d6u = new double[uniq.Length];
                for (int i = 0; i < cloud.Points.Length; i++) d6u[map[i]] = Math.Sqrt(Math.Max(0, pcn.PointArea[i]));
                var d6List = d6u.ToList();
                d6List.Sort();
                double d6Med = Math.Max(1e-30, Percentile(d6List, 0.50));
                double d6P95 = Percentile(d6List, 0.95);
                double cap = 16.0 * d6Med * d6Med;
                double totalA = 0, confA = 0;
                for (int i = 0; i < cloud.Points.Length; i++) {
                    double d = d6u[map[i]];
                    double w = Math.Min(d * d, cap);
                    totalA += w;
                    if (pcn.Confident[i]) confA += w;
                }
                double confAreaFrac = totalA > 0 ? confA / totalA : 0;

                // Mesh uncovered area fraction (triangles whose centroid is > 3 * spacing from cloud)
                double uncovArea = 0, totMeshArea = 0;
                if (pcn.Spacing > 0) {
                    double lim2 = (3.0 * pcn.Spacing) * (3.0 * pcn.Spacing);
                    for (int t = 0; t < mc.rm.TriData.Length; t++) {
                        var td = mc.rm.TriData[t];
                        totMeshArea += td.Area;
                        int np = ptTree.FindNearestPoint(td.Cent);
                        double sqr = np >= 0 ? psU.GetVertex(np).DistanceSquared(td.Cent) : double.PositiveInfinity;
                        if (sqr > lim2) uncovArea += td.Area;
                    }
                }
                double uncovMeshFrac = totMeshArea > 0 ? uncovArea / totMeshArea : 0;

                // Deterministic primary classification into the 6 requested categories
                bool isClosed = mc.openEdges == 0;
                string primary;
                if (!isClosed) primary = "really open surface";
                else if (noise > 0 && cleanPeerOk) primary = "noise";
                else if (pattern == "scan-line" && (uncovMeshFrac > 0.05 || evenPeerOk)) primary = "gap";
                else if (mc.hasNested || (bothIn >= 0.15 && bothIn > bothOut) || (farWrap >= 0.15 && bothIn > 0.10)) primary = "inner surfaces";
                else if ((pcn.ConfidentFraction >= 0.90 && confAreaFrac < 0.75) || (pattern == "random" && evenPeerOk)) primary = "uneven density";
                else primary = "thin wall";

                string thinBand = "";
                if (primary == "thin wall") {
                    if (p05WallS < 1.5) thinBand = "very thin (p05<1.5s)";
                    else if (p05WallS < 4.0) thinBand = "moderate thin (1.5..4s)";
                    else thinBand = "probe-only thin (>=4s)";
                    thinBands[thinBand] = thinBands.GetValueOrDefault(thinBand) + 1;
                }
                catCounts[primary] = catCounts.GetValueOrDefault(primary) + 1;

                var flags = new List<string>();
                if (!isClosed) flags.Add("open");
                if (noise > 0 && pcn.NoiseFactor * pcn.NoiseSigma > pcn.SpacingFactor * pcn.Spacing) flags.Add("noise-drives-alpha");
                if (uncovMeshFrac > 0.05) flags.Add("gap");
                if (mc.hasNested) flags.Add("nested-shell");
                if (bothIn >= 0.10) flags.Add("both-inside");
                if (farWrap >= 0.15) flags.Add("far-from-wrap");
                if (d6P95 / d6Med > 2.5) flags.Add("high-density-spread");
                if (p05WallS < 1.5) flags.Add("very-thin");
                else if (p05WallS < 4.0) flags.Add("mod-thin");

                results.Add(new Dictionary<string, object> {
                    ["id"] = id, ["variant"] = variant, ["pattern"] = pattern, ["density"] = density,
                    ["noise"] = noise, ["use_scanners"] = useSc, ["norm_status"] = pcn.Status.ToString(),
                    ["primary"] = primary, ["thin_band"] = thinBand, ["flags"] = flags,
                    ["is_closed"] = isClosed, ["open_edges"] = mc.openEdges, ["comp_count"] = mc.comps, ["has_nested_shell"] = mc.hasNested,
                    ["spacing"] = Math.Round(pcn.Spacing, 6), ["noise_sigma"] = Math.Round(pcn.NoiseSigma, 6),
                    ["used_alpha"] = Math.Round(pcn.UsedAlpha, 6), ["probe_dist"] = Math.Round(probeDist, 6),
                    ["escalations"] = pcn.Escalations, ["confident_frac"] = Math.Round(pcn.ConfidentFraction, 4),
                    ["confident_area_frac"] = Math.Round(confAreaFrac, 4), ["both_outside_frac"] = Math.Round(bothOut, 4),
                    ["both_inside_frac"] = Math.Round(bothIn, 4), ["far_from_wrap_frac"] = Math.Round(farWrap, 4),
                    ["p05_wall_s"] = Math.Round(p05WallS, 3), ["min_wall_s"] = Math.Round(minWallS, 3),
                    ["wall_below_2probe_frac"] = Math.Round(wallBelow2P, 4), ["wall_below_15s_frac"] = Math.Round(wallBelow15S, 4),
                    ["d6_p95_over_p50"] = Math.Round(d6P95 / d6Med, 3), ["uncovered_mesh_frac"] = Math.Round(uncovMeshFrac, 4),
                    ["clean_peer_ok"] = cleanPeerOk, ["even_peer_ok"] = evenPeerOk
                });
                Console.WriteLine($"[{li,2}/60] {id,7} {variant,-24} -> {primary,-20} {thinBand,-23} (p05={p05WallS:F2}s conf={pcn.ConfidentFraction:F2} confA={confAreaFrac:F2} bo={bothOut:F2} bi={bothIn:F2} far={farWrap:F2} uncov={uncovMeshFrac:F2})");
            }

            var output = new Dictionary<string, object> {
                ["sample_count"] = results.Count,
                ["categories"] = catCounts.OrderByDescending(kv => kv.Value).ToDictionary(kv => kv.Key, kv => kv.Value),
                ["thin_wall_bands"] = thinBands,
                ["rows"] = results
            };
            File.WriteAllText(outJson, JsonSerializer.Serialize(output, new JsonSerializerOptions { WriteIndented = true }));
            Console.WriteLine("\n=== STEP 1 SUMMARY ===");
            foreach (var kv in catCounts.OrderByDescending(kv => kv.Value))
                Console.WriteLine($"  {kv.Key,-22}: {kv.Value,2}/60 ({100.0 * kv.Value / 60.0:F1}%)");
            Console.WriteLine("Thin-wall sub-bands:");
            foreach (var kv in thinBands.OrderByDescending(kv => kv.Value))
                Console.WriteLine($"  {kv.Key,-24}: {kv.Value,2}");
            return 0;
        }

        static (Vector3d[] pts, Vector3d[] nrms) MakeOpenTerrain(int n, double noiseFactor, int seed)
        {
            var rng = new Random(seed);
            int side = (int)Math.Round(Math.Sqrt(n));
            var pts = new Vector3d[side * side];
            var nrms = new Vector3d[side * side];
            double s = 1.0 / side;
            double sigma = noiseFactor * s;
            int k = 0;
            for (int y = 0; y < side; y++) {
                for (int x = 0; x < side; x++) {
                    double u = (x + 0.5) / side, v = (y + 0.5) / side;
                    double z = 0.08 * Math.Sin(2 * Math.PI * u) * Math.Cos(2 * Math.PI * v) + 0.04 * Math.Cos(4 * Math.PI * (u + v));
                    double dzdu = 0.08 * 2 * Math.PI * Math.Cos(2 * Math.PI * u) * Math.Cos(2 * Math.PI * v) - 0.04 * 4 * Math.PI * Math.Sin(4 * Math.PI * (u + v));
                    double dzdv = -0.08 * 2 * Math.PI * Math.Sin(2 * Math.PI * u) * Math.Sin(2 * Math.PI * v) - 0.04 * 4 * Math.PI * Math.Sin(4 * Math.PI * (u + v));
                    var nm = new Vector3d(-dzdu, -dzdv, 1.0).Normalized;
                    double g = sigma > 0 ? Math.Sqrt(-2 * Math.Log(Math.Max(1e-12, rng.NextDouble()))) * Math.Cos(2 * Math.PI * rng.NextDouble()) * sigma : 0;
                    pts[k] = new Vector3d(u, v, z) + nm * g;
                    nrms[k] = nm;
                    k++;
                }
            }
            return (pts, nrms);
        }

        static (Vector3d[] pts, Vector3d[] nrms) MakeFlatSheet(int n, double noiseFactor, int seed)
        {
            var rng = new Random(seed);
            int side = (int)Math.Round(Math.Sqrt(n));
            var pts = new Vector3d[side * side];
            var nrms = new Vector3d[side * side];
            double s = 1.0 / side;
            double sigma = noiseFactor * s;
            int k = 0;
            for (int y = 0; y < side; y++) {
                for (int x = 0; x < side; x++) {
                    double u = (x + 0.5) / side, v = (y + 0.5) / side;
                    double g = sigma > 0 ? Math.Sqrt(-2 * Math.Log(Math.Max(1e-12, rng.NextDouble()))) * Math.Cos(2 * Math.PI * rng.NextDouble()) * sigma : 0;
                    pts[k] = new Vector3d(u, v, g);
                    nrms[k] = new Vector3d(0, 0, 1);
                    k++;
                }
            }
            return (pts, nrms);
        }

        static (Vector3d[] pts, Vector3d[] nrms) MakeTwoPlates(int n, double gapInSpacings, bool closedSlab, double noiseFactor, int seed)
        {
            var rng = new Random(seed);
            int half = n / 2;
            double s = Math.Sqrt(2.0 / n);
            double h = gapInSpacings * s;
            double sigma = noiseFactor * s;
            if (closedSlab) {
                var gen = new GridBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0), new Vector3d(0.5, 0.5, 0.5 * h)) };
                gen.Generate();
                var rm = RawMesh.FromDMesh(gen.MakeDMesh());
                var c = Samplers.Sample(rm, n, "even", noiseFactor, seed);
                return (c.Points, c.TrueNormals);
            }
            int side = (int)Math.Round(Math.Sqrt(half));
            var pts = new List<Vector3d>(2 * side * side);
            var nrms = new List<Vector3d>(2 * side * side);
            for (int plate = 0; plate < 2; plate++) {
                double z = plate == 0 ? 0.0 : h;
                var nm = new Vector3d(0, 0, plate == 0 ? -1 : 1);
                for (int y = 0; y < side; y++) {
                    for (int x = 0; x < side; x++) {
                        double u = (x + 0.5) / side, v = (y + 0.5) / side;
                        double g = sigma > 0 ? Math.Sqrt(-2 * Math.Log(Math.Max(1e-12, rng.NextDouble()))) * Math.Cos(2 * Math.PI * rng.NextDouble()) * sigma : 0;
                        pts.Add(new Vector3d(u, v, z) + nm * g);
                        nrms.Add(nm);
                    }
                }
            }
            return (pts.ToArray(), nrms.ToArray());
        }

        static int RunTraps(string outJson)
        {
            var traps = new List<(string name, Vector3d[] pts)> {
                ("open_terrain_n0", MakeOpenTerrain(10000, 0.0, 101).pts),
                ("open_terrain_n025", MakeOpenTerrain(10000, 0.25, 101).pts),
                ("single_sheet_n0", MakeFlatSheet(10000, 0.0, 101).pts),
                ("single_sheet_n025", MakeFlatSheet(10000, 0.25, 101).pts),
                ("two_plates_0.5s_n0", MakeTwoPlates(10000, 0.5, false, 0.0, 101).pts),
                ("two_plates_0.5s_n025", MakeTwoPlates(10000, 0.5, false, 0.25, 101).pts),
                ("two_plates_2.0s_n0", MakeTwoPlates(10000, 2.0, false, 0.0, 101).pts),
                ("two_plates_2.0s_n025", MakeTwoPlates(10000, 2.0, false, 0.25, 101).pts),
                ("closed_slab_0.5s_n0", MakeTwoPlates(10000, 0.5, true, 0.0, 101).pts),
                ("closed_slab_0.5s_n025", MakeTwoPlates(10000, 0.5, true, 0.25, 101).pts),
            };

            var rows = new List<Dictionary<string, object>>();
            bool anySuccess = false;
            foreach (var (name, pts) in traps) {
                var pr = ProtoPipeline.Run(pts);
                bool ok = pr.FinalStatus != "Success";
                if (!ok) anySuccess = true;
                rows.Add(new Dictionary<string, object> {
                    ["trap"] = name, ["pts"] = pts.Length, ["path"] = pr.PathUsed, ["legacy_status"] = pr.LegacyNormalsStatus,
                    ["final_status"] = pr.FinalStatus, ["refused_ok"] = ok,
                    ["pca_med"] = Math.Round(pr.PcaAlignMedian, 4), ["pca_gt05"] = Math.Round(pr.PcaAlignGt05Frac, 4),
                    ["wnnc_agree"] = Math.Round(pr.WnncAgreeFrac, 4), ["res_rms"] = Math.Round(pr.ResidualRms, 4),
                    ["res_mean"] = Math.Round(pr.ResidualMean, 4), ["far_area"] = Math.Round(pr.FarAreaFrac, 4),
                    ["uncov"] = Math.Round(pr.UncoveredFrac, 4), ["total_ms"] = pr.TotalMs
                });
                Console.WriteLine($"TRAP {name,-24}: {(ok ? "REFUSED" : "LEAKED!")} [{pr.PathUsed} / {pr.FinalStatus}] pca={pr.PcaAlignMedian:F3} agree={pr.WnncAgreeFrac:F3} resRms={pr.ResidualRms:F3} resMean={pr.ResidualMean:F3} far={pr.FarAreaFrac:F3} ({pr.TotalMs}ms)");
            }
            if (!string.IsNullOrEmpty(outJson))
                File.WriteAllText(outJson, JsonSerializer.Serialize(rows, new JsonSerializerOptions { WriteIndented = true }));
            return anySuccess ? 2 : 0;
        }

        static int RunStep2(string specCsv, string meshDir, string outJson)
        {
            // specCsv lines: id,group (group = "refused" or "success")
            var specs = File.ReadAllLines(specCsv).Skip(1).Where(l => !string.IsNullOrWhiteSpace(l))
                .Select(l => { var c = l.Split(','); return (id: c[0].Trim(), group: c[1].Trim(), note: c.Length > 2 ? c[2].Trim() : ""); }).ToList();
            string[] patterns = { "random", "even", "voxel-filtered", "scan-line" };
            double[] noises = { 0.0, 0.25 };
            var rows = new List<Dictionary<string, object>>();
            int totalCases = specs.Count * patterns.Length * noises.Length;
            int done = 0;

            foreach (var sp in specs) {
                DMesh3 dm = LoadMesh(meshDir, sp.id);
                RawMesh rm = RawMesh.FromDMesh(dm);
                foreach (var pat in patterns) {
                    foreach (var nz in noises) {
                        done++;
                        var cloud = Samplers.Sample(rm, 10000, pat, nz, 101);
                        var pr = ProtoPipeline.Run(cloud.Points, checkLegacyBitIdentity: true);
                        var nv = IndependentJudge.JudgeNormals(pr.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing);
                        // Also compute AE_pcd and P_co (paper metrics)
                        double aeSum = 0; int pco = 0;
                        for (int i = 0; i < cloud.TrueNormals.Length; i++) {
                            Vector3d e = pr.Normals[i];
                            double dot = e.LengthSquared > 1e-20 ? e.Normalized.Dot(cloud.TrueNormals[i]) : -1.0;
                            if (dot > 0) pco++;
                            aeSum += 0.5 * (1.0 - Math.Max(-1.0, Math.Min(1.0, dot)));
                        }
                        double aePcd = aeSum / cloud.TrueNormals.Length;
                        double pCo = (double)pco / cloud.TrueNormals.Length;

                        SurfaceVerdict sv = null;
                        string verdict;
                        if (pr.FinalStatus != "Success") {
                            verdict = "refused";
                        } else {
                            sv = IndependentJudge.JudgeSurface(pr.Result, rm, pr.Spacing, pr.UsedCubeSize, pr.NoiseSigma);
                            if (nv.Pass && sv.Pass) verdict = "ok";
                            else if (!nv.Pass && !sv.Pass) verdict = "silent-wrong-both";
                            else if (!nv.Pass) verdict = "silent-wrong-normals";
                            else verdict = "silent-wrong-surface";
                        }

                        var row = new Dictionary<string, object> {
                            ["id"] = sp.id, ["group"] = sp.group, ["note"] = sp.note,
                            ["pattern"] = pat, ["noise"] = nz, ["pts"] = cloud.Points.Length,
                            ["path"] = pr.PathUsed, ["legacy_norm"] = pr.LegacyNormalsStatus,
                            ["legacy_surf"] = pr.LegacySurfaceStatus, ["final_status"] = pr.FinalStatus,
                            ["bit_identical"] = pr.PathUsed == "legacy-success" ? (object)pr.BitIdenticalToLegacy : null,
                            ["verdict"] = verdict,
                            ["norm_pass"] = nv.Pass, ["wrong_frac"] = Math.Round(nv.WrongSignFrac, 5),
                            ["thick_wrong_frac"] = Math.Round(nv.ThickWrongSignFrac, 5),
                            ["mean_abs_dot"] = Math.Round(nv.MeanAbsDot, 4),
                            ["p_co"] = Math.Round(pCo, 5), ["ae_pcd"] = Math.Round(aePcd, 5),
                            ["p05_wall_s"] = Math.Round(nv.P05WallOverSpacing, 3),
                            ["min_wall_s"] = Math.Round(nv.MinWallOverSpacing, 3),
                            ["surf_pass"] = sv?.Pass ?? false, ["surf_reason"] = sv?.Reason ?? "",
                            ["vol_rel_err"] = sv != null ? Math.Round(sv.VolRelErr, 5) : 0,
                            ["p95_out_s"] = sv != null ? Math.Round(sv.P95DistOutToInOverSpacing, 3) : 0,
                            ["p95_in_s"] = sv != null ? Math.Round(sv.P95DistInToOutOverSpacing, 3) : 0,
                            ["crossings"] = sv?.CrossingPairs ?? 0, ["open_edges"] = sv?.OpenEdges ?? 0,
                            ["pca_med"] = double.IsNaN(pr.PcaAlignMedian) ? (object)null : Math.Round(pr.PcaAlignMedian, 4),
                            ["wnnc_agree"] = double.IsNaN(pr.WnncAgreeFrac) ? (object)null : Math.Round(pr.WnncAgreeFrac, 4),
                            ["res_rms"] = double.IsNaN(pr.ResidualRms) ? (object)null : Math.Round(pr.ResidualRms, 4),
                            ["res_mean"] = double.IsNaN(pr.ResidualMean) ? (object)null : Math.Round(pr.ResidualMean, 4),
                            ["far_area"] = double.IsNaN(pr.FarAreaFrac) ? (object)null : Math.Round(pr.FarAreaFrac, 4),
                            ["uncov"] = double.IsNaN(pr.UncoveredFrac) ? (object)null : Math.Round(pr.UncoveredFrac, 4),
                            ["legacy_ms"] = pr.LegacyMs, ["octree_ms"] = pr.OctreeMs, ["wnnc_ms"] = pr.WnncMs,
                            ["surf_ms"] = pr.SurfaceMs, ["total_ms"] = pr.TotalMs
                        };
                        rows.Add(row);
                        Console.WriteLine($"[{done,3}/{totalCases}] {sp.id,7} ({sp.group[0]}) {pat,-14} n={nz:0.00} | {pr.PathUsed,-20} -> {verdict,-20} wrong={nv.WrongSignFrac:P2} vErr={sv?.VolRelErr ?? 0:+0.00;-0.00;0.00} bi={row["bit_identical"]} ({pr.TotalMs}ms) {pr.FinalStatus} {sv?.Reason}");
                    }
                }
            }
            File.WriteAllText(outJson, JsonSerializer.Serialize(rows, new JsonSerializerOptions { WriteIndented = true }));
            return 0;
        }

        static int RunBench(string meshDir, string id, string outJson)
        {
            DMesh3 dm = LoadMesh(meshDir, id);
            RawMesh rm = RawMesh.FromDMesh(dm);
            int[] sizes = { 10000, 25000, 100000 };
            var rows = new List<Dictionary<string, object>>();
            foreach (int n in sizes) {
                var cloud = Samplers.Sample(rm, n, "even", 0.0, 101);
                var uniq = ProtoPipeline.UniquePoints(cloud.Points, out _);
                var pcn = new PointCloudNormals(cloud.Points) { Orient = false, Parallel = true };
                pcn.Compute();
                var sw = Stopwatch.StartNew();
                var wnnc = WnncOrient.Orient(uniq, pcn.NoiseSigma, new WnncOptions { Parallel = true });
                long orientTotal = sw.ElapsedMilliseconds;
                // Also run full pipeline if <= 25000, or direct surface eval at 100k
                long surfMs = 0;
                string status = "orient-only";
                if (n <= 25000) {
                    var pr = ProtoPipeline.Run(cloud.Points);
                    surfMs = pr.SurfaceMs;
                    status = pr.FinalStatus;
                }
                int wrong = 0;
                for (int i = 0; i < cloud.TrueNormals.Length; i++) {
                    if (wnnc.UnitNormals[i].Dot(cloud.TrueNormals[i]) < 0) wrong++;
                }
                var row = new Dictionary<string, object> {
                    ["id"] = id, ["n"] = uniq.Length, ["octree_ms"] = wnnc.OctreeMs,
                    ["wnnc_ms"] = wnnc.SolveMs, ["orient_total_ms"] = orientTotal,
                    ["surf_ms"] = surfMs, ["status"] = status,
                    ["wrong_frac"] = Math.Round((double)wrong / cloud.TrueNormals.Length, 5),
                    ["wnnc_agree"] = Math.Round(wnnc.WnncAgreeFrac, 4),
                    ["res_rms"] = Math.Round(wnnc.ResidualRms, 4)
                };
                rows.Add(row);
                Console.WriteLine($"BENCH {id} N={uniq.Length,6}: octree={wnnc.OctreeMs}ms wnnc={wnnc.SolveMs}ms orient_total={orientTotal}ms surf={surfMs}ms wrong={(double)wrong / cloud.TrueNormals.Length:P2} status={status}");
            }
            if (!string.IsNullOrEmpty(outJson))
                File.WriteAllText(outJson, JsonSerializer.Serialize(rows, new JsonSerializerOptions { WriteIndented = true }));
            return 0;
        }

        static int Main(string[] args)
        {
            if (args.Length == 0) {
                Console.WriteLine("Usage: selftest | step1 <csv> <meshDir> <out.json> | traps [out.json] | step2 <spec.csv> <meshDir> <out.json> | bench <meshDir> <id> [out.json]");
                return 1;
            }
            return args[0] switch {
                "selftest" => WnncOrient.RunSelfTest() ? 0 : 1,
                "step1" => RunStep1(args[1], args[2], args[3]),
                "traps" => RunTraps(args.Length > 1 ? args[1] : ""),
                "step2" => RunStep2(args[1], args[2], args[3]),
                "bench" => RunBench(args[1], args[2], args.Length > 3 ? args[3] : ""),
                _ => 1
            };
        }
    }
}
