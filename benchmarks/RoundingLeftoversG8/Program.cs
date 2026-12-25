using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;
using geometry3Sharp.Tests;
using Ops = g3.ExactMeshBoolean.Operations;

namespace RoundingLeftoversG8
{
    static class Program
    {
        static readonly CultureInfo CI = CultureInfo.InvariantCulture;

        static int Main(string[] args)
        {
            if (args.Length == 0) {
                Console.WriteLine("Usage: RoundingLeftoversG8 <probe-gen|collect|verify-moves> [options]");
                return 1;
            }
            switch (args[0]) {
                case "probe-gen": return ProbeGenerators(args.Skip(1).ToArray());
                case "probe-gen2": return ProbeGenerators2(args.Skip(1).ToArray());
                case "probe-real": return ProbeReal(args.Skip(1).ToArray());
                case "extract": return ExtractCorpus(args.Skip(1).ToArray());
                case "verify-moves": return VerifyMovesCli(args.Skip(1).ToArray());
                default:
                    Console.WriteLine("Unknown command: " + args[0]);
                    return 2;
            }
        }

        static int ProbeGenerators2(string[] args)
        {
            var sw = Stopwatch.StartNew();
            Console.WriteLine("=== Secondary probe: extra clusters, UTM strict, terrain blocks, crossed chains, mitered offsets ===");

            // A. Extra dense clusters (seeds 6..25, count 8)
            Console.WriteLine("\n--- A. Extra Dense/Folded Clusters (seeds 6..25) ---");
            int cFound = 0;
            foreach (var fam in new[] { DegenerateFamilies.Family.Cluster, DegenerateFamilies.Family.FoldedCluster })
                foreach (int k in new[] { 0, 30, 36, 40, 44, 52 }) {
                    if (fam == DegenerateFamilies.Family.FoldedCluster && k == 0) continue;
                    for (int seed = 6; seed < 20 && cFound < 14; ++seed) {
                        string prm = $"{fam}:{k}:8:{seed}";
                        var o = Generators.Execute(new CaseSpec { Id = "dc", Source = "generator", Family = "dense_cluster", Params = prm });
                        if (!o.IsClean && o.HasGeometricDefect) {
                            cFound++;
                            Console.WriteLine($"  FOUND cluster #{cFound}: {prm} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} lim={o.EvalLimitReached} drift={o.MaxDrift:G3}/{o.MaxLength:G3} T={o.FullTriangles}");
                        }
                    }
                }

            // B. UTM strict relative bound (ulp=0, StrictRounding=true, ConflictSearch=true)
            Console.WriteLine("\n--- B. UTM strict relative bound (ulp=0) ---");
            int uFound = 0;
            foreach (var fam in new[] { DegenerateFamilies.Family.Cluster, DegenerateFamilies.Family.FoldedCluster, DegenerateFamilies.Family.Collinear, DegenerateFamilies.Family.Sliver })
                foreach (int k in new[] { 0, 30, 36, 44, 52 }) {
                    if (k == 0 && fam == DegenerateFamilies.Family.Sliver) continue;
                    foreach (int count in new[] { 2, 4 })
                        for (int seed = 0; seed < 3; ++seed) {
                            string prm = $"{fam}:{k}:{count}:{seed}:0";
                            var o = Generators.Execute(new CaseSpec { Id = "utm0", Source = "generator", Family = "utm_cluster", Params = prm });
                            if (!o.IsClean && o.HasGeometricDefect) {
                                uFound++;
                                Console.WriteLine($"  FOUND utm0 #{uFound}: {prm} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} drift={o.MaxDrift:G3}/{o.MaxLength:G3} T={o.FullTriangles}");
                            }
                        }
                }

            // C. More terrain blocks (seeds 4000..12000, cap at 8 found or 90s)
            Console.WriteLine("\n--- C. More terrain blocks (seeds 4000..12000) ---");
            int tFound = 0;
            var tSw = Stopwatch.StartNew();
            for (int seed = 4000; seed < 12000 && tFound < 8 && tSw.Elapsed.TotalSeconds < 90; ++seed) {
                var o = Generators.Execute(new CaseSpec { Id = "tb_" + seed, Source = "generator", Family = "terrain_block", Params = seed.ToString(CI) });
                if (!o.IsClean && o.HasGeometricDefect) {
                    tFound++;
                    Console.WriteLine($"  FOUND terrain #{tFound}: seed={seed} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} RR={o.RemovedResolvable} lim={o.EvalLimitReached} drift={o.MaxDrift:G3}/{o.MaxLength:G3} T={o.FullTriangles}");
                }
            }

            // D. Check chain 1003 step 9 & 144916 with exact RunChain stepping (no ConflictSearch on steps 1..k-1)
            Console.WriteLine("\n--- D. More crossed-contact chains (#3379) ---");
            foreach (int seed in new[] { 1003, 144916 }) {
                for (int step = 1; step <= 10; ++step) {
                    var built = Generators.BuildChainStep(seed, step, 10);
                    if (built == null) break;
                    var o = Generators.Execute(new CaseSpec { Id = $"cc_{seed}_{step}", Source = "generator", Family = "crossed_contact", Params = $"{seed}:{step}" });
                    if (!o.IsClean && o.HasGeometricDefect) {
                        Console.WriteLine($"  FOUND crossed: chain {seed} step {step} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} drift={o.MaxDrift:G3}/{o.MaxLength:G3} T={o.FullTriangles}");
                        break;
                    }
                }
            }

            // E. Quick scan of MeshMiteredOffset on waved blocks (seeds 0..100, Inward/Outward 0.005)
            Console.WriteLine("\n--- E. Mitered offsets on waved blocks (seeds 0..100) ---");
            int mFound = 0;
            var mSw = Stopwatch.StartNew();
            for (int seed = 0; seed < 100 && mFound < 6 && mSw.Elapsed.TotalSeconds < 60; ++seed) {
                foreach (string mode in new[] { "Inward", "Outward" }) {
                    var o = Generators.Execute(new CaseSpec { Id = $"mo_{seed}_{mode}", Source = "generator", Family = "mitered_offset", Params = $"{seed}:{mode}:0.005" });
                    if (!o.IsClean) {
                        mFound++;
                        Console.WriteLine($"  FOUND offset #{mFound}: {seed}:{mode}:0.005 => geom={o.HasGeometricDefect} I={o.Intersections} D={o.Degenerate} note={o.Note}");
                    }
                }
            }

            Console.WriteLine($"\nProbe2 done in {sw.Elapsed.TotalSeconds:F1}s: clusters={cFound}, utm0={uFound}, terrain={tFound}, offset={mFound}");
            return 0;
        }

        static int ProbeGenerators(string[] args)
        {
            var sw = Stopwatch.StartNew();
            Console.WriteLine("=== Probing library generators with ALL existing repair stages enabled ===");

            // 1. Handle neck known cases (section 9.1.2)
            Console.WriteLine("\n--- 1. Handle Neck / Wave Plates (section 9.1.2) ---");
            string[] neckSpecs = {
                "wave,2,2,0.2,1.8692150461303523E-09,0.3,0,D",
                "wave,2,2,0.02,8.780489247846238E-09,0.3,10000,D",
                "wave,2,2,0.2,2.8027567423689835E-09,0.3,100,D",
            };
            foreach (string s in neckSpecs) {
                var o = Generators.Execute(new CaseSpec { Id = "neck", Source = "generator", Family = "handle_neck", Params = s });
                Console.WriteLine($"  {s} => clean={o.IsClean} I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} lim={o.EvalLimitReached} drift={o.MaxDrift:G3}/{o.MaxLength:G3} tris={o.FullTriangles}");
            }

            // Also scan additional wave/dome plate cases (like BooleanInputOrder search)
            Console.WriteLine("\n--- 1b. Scanning extra wave/dome plates ---");
            int foundPlates = 0;
            var rng = new Random(3);
            for (int i = 0; i < 400 && foundPlates < 8; ++i) {
                string surf = rng.Next(2) == 0 ? "wave" : "dome";
                int n = rng.Next(2, 4), dn = rng.Next(1, 3);
                double t = new[] { 0.02, 0.2 }[rng.Next(2)];
                double e = Math.Pow(10, -9.5 + rng.NextDouble() * 2.0);
                double ratio = new[] { 0.3, -1.1, 0.7 }[rng.Next(3)];
                double shift = new[] { 0.0, 100.0, 10000.0 }[rng.Next(3)];
                string dir = rng.Next(2) == 0 ? "D" : "R";
                string spec = string.Format(CI, "{0},{1},{2},{3:G},{4:R},{5:G},{6:G},{7}", surf, n, dn, t, e, ratio, shift, dir);
                var o = Generators.Execute(new CaseSpec { Id = "plate_" + i, Source = "generator", Family = "wave_plate", Params = spec });
                if (!o.IsClean && o.HasGeometricDefect) {
                    foundPlates++;
                    Console.WriteLine($"  FOUND plate #{foundPlates}: {spec} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} drift={o.MaxDrift:G3}/{o.MaxLength:G3} tris={o.FullTriangles}");
                }
            }

            // 2. Terrain blocks (section 9.5)
            Console.WriteLine("\n--- 2. Terrain blocks (section 9.5 canaries + leftovers) ---");
            foreach (int cseed in new[] { 2453, 9907, 10063, 8907 }) {
                var off = Generators.Execute(new CaseSpec { Id = "canary_" + cseed, Source = "generator", Family = "terrain_block", Params = cseed.ToString(CI) }, disableJointSample: true);
                var on = Generators.Execute(new CaseSpec { Id = "canary_" + cseed, Source = "generator", Family = "terrain_block", Params = cseed.ToString(CI) }, disableJointSample: false);
                Console.WriteLine($"  CANARY {cseed}: off(clean={off.IsClean}, I={off.Intersections}, D={off.Degenerate}) -> on(clean={on.IsClean}, I={on.Intersections}, D={on.Degenerate})");
            }
            int foundTerrain = 0;
            // Start with known failing seed 905, then scan 0..4000
            foreach (int seed in new[] { 905 }.Concat(Enumerable.Range(0, 4000).Where(x => x != 905))) {
                if (foundTerrain >= 12) break;
                var o = Generators.Execute(new CaseSpec { Id = "tb_" + seed, Source = "generator", Family = "terrain_block", Params = seed.ToString(CI) });
                if (!o.IsClean && o.HasGeometricDefect) {
                    foundTerrain++;
                    Console.WriteLine($"  FOUND terrain #{foundTerrain}: seed={seed} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} RR={o.RemovedResolvable} lim={o.EvalLimitReached} drift={o.MaxDrift:G3}/{o.MaxLength:G3} tris={o.FullTriangles}");
                }
            }

            // 3. Dense clusters & FoldedClusters (DegenerateFamilies) with ConflictSearch=true + StrictRounding=true
            Console.WriteLine("\n--- 3. Dense clusters / FoldedClusters (with ConflictSearch + StrictRounding) ---");
            int foundClusters = 0;
            foreach (var fam in new[] { DegenerateFamilies.Family.Cluster, DegenerateFamilies.Family.FoldedCluster })
                foreach (int k in new[] { 0, 30, 36, 40, 44, 52 }) {
                    if (fam == DegenerateFamilies.Family.FoldedCluster && k == 0) continue;
                    foreach (int count in new[] { 4, 8 })
                        for (int seed = 0; seed < 6; ++seed) {
                            string prm = $"{fam}:{k}:{count}:{seed}";
                            var o = Generators.Execute(new CaseSpec { Id = "dc", Source = "generator", Family = "dense_cluster", Params = prm });
                            if (!o.IsClean && o.HasGeometricDefect) {
                                foundClusters++;
                                Console.WriteLine($"  FOUND cluster #{foundClusters}: {prm} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} lim={o.EvalLimitReached} drift={o.MaxDrift:G3}/{o.MaxLength:G3} tris={o.FullTriangles}");
                            }
                        }
                }

            // 4. UTM cases (SafeRoundingBoundTests.UtmCases) with ConflictSearch=true
            Console.WriteLine("\n--- 4. UTM coarse-coordinate cases (with ConflictSearch, UlpFactor=256 and 0) ---");
            int foundUtm = 0;
            foreach (var fam in new[] { DegenerateFamilies.Family.Cluster, DegenerateFamilies.Family.FoldedCluster, DegenerateFamilies.Family.Collinear, DegenerateFamilies.Family.Sliver })
                foreach (int k in new[] { 0, 30, 36, 44, 52 }) {
                    if (k == 0 && fam == DegenerateFamilies.Family.Sliver) continue;
                    foreach (int count in new[] { 2, 4 })
                        for (int seed = 0; seed < 3; ++seed) {
                            string prm = $"{fam}:{k}:{count}:{seed}:256";
                            var o = Generators.Execute(new CaseSpec { Id = "utm", Source = "generator", Family = "utm_cluster", Params = prm });
                            if (!o.IsClean && o.HasGeometricDefect) {
                                foundUtm++;
                                Console.WriteLine($"  FOUND utm256 #{foundUtm}: {prm} => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} drift={o.MaxDrift:G3}/{o.MaxLength:G3} tris={o.FullTriangles}");
                            }
                        }
                }

            // 5. Crossed contacts (#3379) known chain seeds
            Console.WriteLine("\n--- 5. Crossed contacts (#3379 chains) ---");
            int[] knownCrossedSeeds = { 1003, 20612, 190814, 198564, 144916, 131152, 144644, 190679, 101451 };
            int foundCrossed = 0;
            foreach (int seed in knownCrossedSeeds) {
                var hit = Generators.FindChainUncleanStep(seed, 10);
                if (hit != null) {
                    string prm = $"{seed}:{hit.Value.Step}";
                    var o = Generators.Execute(new CaseSpec { Id = "cc", Source = "generator", Family = "crossed_contact", Params = prm });
                    if (!o.IsClean && o.HasGeometricDefect) {
                        foundCrossed++;
                        Console.WriteLine($"  FOUND crossed #{foundCrossed}: chain {seed} step {hit.Value.Step} ({hit.Value.Op}) => I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} drift={o.MaxDrift:G3}/{o.MaxLength:G3} tris={o.FullTriangles}");
                    }
                } else {
                    Console.WriteLine($"  chain {seed}: no unclean step found");
                }
            }

            Console.WriteLine($"\nProbe done in {sw.Elapsed.TotalSeconds:F1}s: plates={foundPlates}, terrain={foundTerrain}, clusters={foundClusters}, utm={foundUtm}, crossed={foundCrossed}");
            return 0;
        }

        static int ProbeReal(string[] args)
        {
            string dir = args.Length > 0 ? args[0] : "/tmp/g8_real_models";
            var onlyIds = args.Length > 1 ? new HashSet<string>(args.Skip(1)) : null;
            if (!Directory.Exists(dir)) { Console.WriteLine("Missing dir: " + dir); return 1; }
            Console.WriteLine($"=== Probing real models in {dir} ===");
            foreach (string file in Directory.GetFiles(dir).OrderBy(f => new FileInfo(f).Length)) {
                string id = Path.GetFileNameWithoutExtension(file);
                if (onlyIds != null && !onlyIds.Contains(id)) continue;
                DMesh3 m = Generators.LoadMesh(file);
                if (m == null) { Console.WriteLine($"  {id}: load failed"); continue; }
                bool closed = m.IsClosed();
                Console.WriteLine($"Model {id}: V={m.VertexCount} T={m.TriangleCount} closed={closed}");
                Console.Out.Flush();
                var specs = new List<CaseSpec> {
                    new CaseSpec { Id = $"real_self_{id}", Source = "real", Family = "thingi_self", Params = $"{id}:Union" },
                    new CaseSpec { Id = $"real_rot_{id}_D", Source = "real", Family = "thingi_rot", Params = $"{id}:Difference" },
                    new CaseSpec { Id = $"real_rot_{id}_I", Source = "real", Family = "thingi_rot", Params = $"{id}:Intersection" },
                    new CaseSpec { Id = $"real_rot_{id}_U", Source = "real", Family = "thingi_rot", Params = $"{id}:Union" },
                };
                foreach (var sp in specs) {
                    var sw = Stopwatch.StartNew();
                    var o = Generators.Execute(sp, thingiDir: dir);
                    bool resClosed = o.Repair != null && o.Repair.Mesh.IsClosed();
                    Console.WriteLine($"  {sp.Id}: clean={o.IsClean} geom={o.HasGeometricDefect} resClosed={resClosed} I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} RR={o.RemovedResolvable} lim={o.EvalLimitReached} drift={o.MaxDrift:G3}/{o.MaxLength:G3} T={o.FullTriangles} ({sw.Elapsed.TotalSeconds:F1}s) [{o.Note}]");
                    Console.Out.Flush();
                }
            }
            return 0;
        }

        static int ExtractCorpus(string[] args)
        {
            string specFile = null, outDir = null, thingiDir = null, splitFilter = null;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specFile = args[++i];
                else if (args[i] == "--out") outDir = args[++i];
                else if (args[i] == "--thingi-dir") thingiDir = args[++i];
                else if (args[i] == "--split") splitFilter = args[++i];
            }
            if (specFile == null || outDir == null) { Console.WriteLine("--specs and --out required"); return 2; }
            Directory.CreateDirectory(outDir);
            var doc = JsonDocument.Parse(File.ReadAllText(specFile));
            var summary = new List<string>();
            int ok = 0, stillFails = 0;
            foreach (var el in doc.RootElement.EnumerateArray()) {
                string split = el.TryGetProperty("split", out var sp) ? sp.GetString() : "";
                if (splitFilter != null && split != splitFilter) continue;
                var spec = new CaseSpec {
                    Id = el.GetProperty("id").GetString(),
                    Source = el.GetProperty("source").GetString(),
                    Family = el.GetProperty("family").GetString(),
                    Params = el.GetProperty("params").GetString(),
                    IsCanary = el.TryGetProperty("is_canary", out var ic) && ic.GetBoolean(),
                    CanaryRole = el.TryGetProperty("canary_role", out var cr) ? cr.GetString() : ""
                };
                bool noJs = spec.CanaryRole == "section95";
                var o = Generators.Execute(spec, thingiDir: thingiDir, disableJointSample: noJs);
                if (o.Repair == null || !o.HasGeometricDefect) {
                    Console.WriteLine($"SKIP {spec.Id}: clean={o.IsClean} geom={o.HasGeometricDefect} note={o.Note}");
                    Console.Out.Flush();
                    continue;
                }
                var patch = PatchExtractor.ExtractSmallestFailingPatch(o);
                if (patch == null) {
                    Console.WriteLine($"SKIP {spec.Id}: no patch extracted");
                    Console.Out.Flush();
                    continue;
                }
                string outPath = Path.Combine(outDir, spec.Id + ".json");
                File.WriteAllText(outPath, PatchExtractor.ToJson(patch));
                ok++;
                if (patch.PatchStillFailsRepair) stillFails++;
                string line = $"{spec.Id}\t{split}\t{spec.Source}\t{spec.Family}\tfullT={patch.FullTriangles}\tpatchV={patch.Vertices.Count}\tpatchT={patch.Triangles.Count}\tfreeV={patch.Vertices.Count(v => v.IsFree)}\tcoreV={patch.Vertices.Count(v => v.IsCore)}\tI={patch.RemIntersections}\tD={patch.RemDegenerate}\tFC={patch.RemFalseContacts}\tCC={patch.RemCrossedContacts}\tstillFails={patch.PatchStillFailsRepair}\t({patch.PatchFailReason})";
                Console.WriteLine(line);
                Console.Out.Flush();
                summary.Add(line);
            }
            File.WriteAllLines(Path.Combine(outDir, "manifest.tsv"), summary);
            Console.WriteLine($"Extracted {ok} patches ({stillFails} verified still-failing on standalone patch).");
            return 0;
        }

        static int VerifyMovesCli(string[] args)
        {
            string specFile = null, caseId = null, movesFile = null, thingiDir = null;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specFile = args[++i];
                else if (args[i] == "--id") caseId = args[++i];
                else if (args[i] == "--moves") movesFile = args[++i];
                else if (args[i] == "--thingi-dir") thingiDir = args[++i];
            }
            var doc = JsonDocument.Parse(File.ReadAllText(specFile));
            CaseSpec spec = null;
            foreach (var el in doc.RootElement.EnumerateArray()) {
                if (el.GetProperty("id").GetString() == caseId) {
                    spec = new CaseSpec {
                        Id = el.GetProperty("id").GetString(),
                        Source = el.GetProperty("source").GetString(),
                        Family = el.GetProperty("family").GetString(),
                        Params = el.GetProperty("params").GetString(),
                        IsCanary = el.TryGetProperty("is_canary", out var ic) && ic.GetBoolean(),
                        CanaryRole = el.TryGetProperty("canary_role", out var cr) ? cr.GetString() : ""
                    };
                    break;
                }
            }
            if (spec == null) { Console.WriteLine("Case not found: " + caseId); return 2; }
            bool noJs = spec.CanaryRole == "section95";
            var o = Generators.Execute(spec, thingiDir: thingiDir, disableJointSample: noJs);
            var moves = new Dictionary<int, Vector3d>();
            using (var mdoc = JsonDocument.Parse(File.ReadAllText(movesFile))) {
                foreach (var item in mdoc.RootElement.GetProperty("moves").EnumerateArray()) {
                    int oid = item.GetProperty("oid").GetInt32();
                    var hex = item.GetProperty("p").EnumerateArray().Select(x => PatchExtractor.FromHex(x.GetString())).ToArray();
                    moves[oid] = new Vector3d(hex[0], hex[1], hex[2]);
                }
            }
            var res = ExactVerifier.VerifyVertexMovesOnFullMesh(o, moves);
            Console.WriteLine($"VERIFY {caseId}: CLEAN={res.Clean} | I={res.Intersections} D={res.Degenerate} FC={res.FalseContacts} CC={res.CrossedContacts} | driftOk={res.DriftOk} ({res.MaxTriangleBound:G4}/{res.MaxLengthLimit:G4}) ghostsOk={res.GhostsOk} ({res.MaxGhostBound:G4}) sweptOk={res.SweptOk} | reason={res.FailureReason}");
            return res.Clean ? 0 : 1;
        }
    }
}
