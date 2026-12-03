using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests;

namespace PartitionCoupledEscalationBenchmark
{
    static class Program
    {
        sealed class Scene
        {
            public string Corpus;
            public string Name;
            public DMesh3[] Inputs;
            public PartitionMaterialRule Rule;
        }

        sealed class RunResult
        {
            public bool Clean;
            public bool StrictNotCleanOk;
            public bool PinchSafeOk;
            public long TotalMs;
            public long EscPhaseMs;
            public bool Escalated;
            public long Collapses, Moves1V, Moves2V, AntiTunnel, NestViol;
            public ulong ComplexHash;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            m.AppendVertex(new Vector3d(min.x, max.y, max.z));
            m.AppendTriangle(0, 3, 2); m.AppendTriangle(0, 2, 1);
            m.AppendTriangle(4, 5, 6); m.AppendTriangle(4, 6, 7);
            m.AppendTriangle(0, 1, 5); m.AppendTriangle(0, 5, 4);
            m.AppendTriangle(3, 7, 6); m.AppendTriangle(3, 6, 2);
            m.AppendTriangle(0, 4, 7); m.AppendTriangle(0, 7, 3);
            m.AppendTriangle(1, 2, 6); m.AppendTriangle(1, 6, 5);
            return m;
        }

        static bool IsValidClosedInput(DMesh3 m)
        {
            if (m == null || m.TriangleCount < 4 || !m.IsClosed()) return false;
            foreach (int v in m.VertexIndices()) {
                var p = m.GetVertex(v);
                if (double.IsNaN(p.x) || double.IsInfinity(p.x) ||
                    double.IsNaN(p.y) || double.IsInfinity(p.y) ||
                    double.IsNaN(p.z) || double.IsInfinity(p.z)) return false;
            }
            return MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: false) == "";
        }

        static DMesh3 Transform(DMesh3 src, Quaterniond q, Vector3d shift)
        {
            var m = new DMesh3(src);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, q * m.GetVertex(v) + shift);
            return m;
        }

        static ulong HashComplex(NTMesh3 c)
        {
            if (c == null) return 0UL;
            ulong h = 14695981039346656037UL;
            void Mix(long v) { h ^= (ulong)v; h *= 1099511628211UL; }
            Mix(c.VertexCount);
            Mix(c.TriangleCount);
            for (int vid = 0; vid < c.MaxVertexID; ++vid) {
                if (!c.IsVertex(vid)) continue;
                var p = c.GetVertex(vid);
                Mix(BitConverter.DoubleToInt64Bits(p.x));
                Mix(BitConverter.DoubleToInt64Bits(p.y));
                Mix(BitConverter.DoubleToInt64Bits(p.z));
            }
            for (int tid = 0; tid < c.MaxTriangleID; ++tid) {
                if (!c.IsTriangle(tid)) continue;
                var t = c.GetTriangle(tid);
                Mix(t.a); Mix(t.b); Mix(t.c);
            }
            return h;
        }

        static List<Scene> BuildCadScenes(string corpus, int seedBase, int count, Vector3d utmShift)
        {
            var scenes = new List<Scene>();
            var rng = new Random(seedBase);
            for (int i = 0; i < count; ++i) {
                bool utm = (i % 2 == 1);
                var ax = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (ax.Length < 1e-6) ax = Vector3d.AxisX;
                ax.Normalize();
                var q = Quaterniond.AxisAngleD(ax, rng.NextDouble() * 180.0);
                var sh = utm ? utmShift : new Vector3d((rng.NextDouble() - 0.5) * 0.5, (rng.NextDouble() - 0.5) * 0.5, (rng.NextDouble() - 0.5) * 0.5);

                var parts = new List<DMesh3>();
                int kind = i % 4;
                if (kind == 0) {
                    double thick = Math.Pow(10.0, -7.0 + rng.NextDouble() * 3.0);
                    var core = MakeBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
                    var coat = MakeBox(new Vector3d(-1 - thick, -1 - thick, -1 - thick), new Vector3d(1 + thick, 1 + thick, 1 + thick));
                    var cyl = new CappedCylinderGenerator { BaseRadius = 0.6f, TopRadius = 0.6f, Height = 2.6f, Slices = 16 }.Generate().MakeDMesh();
                    MeshTransforms.Translate(cyl, new Vector3d(0.25, -1.3, 0.15));
                    parts.Add(core); parts.Add(coat); parts.Add(cyl);
                } else if (kind == 1) {
                    double eps = Math.Pow(10.0, -10.0 + rng.NextDouble() * 4.0);
                    var b1 = MakeBox(new Vector3d(-1, -1, -1), new Vector3d(0, 1, 1));
                    var b2 = MakeBox(new Vector3d(-eps, -1, -1), new Vector3d(1, 1, 1));
                    var sph = new Sphere3Generator_NormalizedCube { Radius = 0.75, EdgeVertices = 5 }.Generate().MakeDMesh();
                    MeshTransforms.Translate(sph, new Vector3d(eps * 0.5, 0.1, -0.1));
                    parts.Add(b1); parts.Add(b2); parts.Add(sph);
                } else if (kind == 2) {
                    double tilt = Math.Pow(10.0, -6.0 + rng.NextDouble() * 4.0);
                    var p1 = MakeBox(new Vector3d(-1.5, -1.5, -0.5), new Vector3d(1.5, 1.5, 0.0));
                    var p2 = MakeBox(new Vector3d(-1.0, -1.0, 0.0), new Vector3d(1.0, 1.0, 0.5));
                    MeshTransforms.Rotate(p2, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisX, tilt));
                    var p3 = MakeBox(new Vector3d(-0.6, -0.6, -0.8), new Vector3d(0.6, 0.6, 0.8));
                    MeshTransforms.Rotate(p3, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisY, 15.0 + tilt));
                    var p4 = MakeBox(new Vector3d(-0.2, -1.2, -0.3), new Vector3d(1.2, 0.2, 0.3));
                    parts.Add(p1); parts.Add(p2); parts.Add(p3); parts.Add(p4);
                } else {
                    var outer = new Sphere3Generator_NormalizedCube { Radius = 1.2, EdgeVertices = 5 }.Generate().MakeDMesh();
                    var inner = new Sphere3Generator_NormalizedCube { Radius = 0.85, EdgeVertices = 5 }.Generate().MakeDMesh();
                    var cut = MakeBox(new Vector3d(-0.3, -1.5, -0.3), new Vector3d(0.3, 1.5, 0.3));
                    MeshTransforms.Rotate(cut, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 12.3));
                    parts.Add(outer); parts.Add(inner); parts.Add(cut);
                }
                var xformed = parts.Select(m => Transform(m, q, sh)).ToArray();
                if (!xformed.All(IsValidClosedInput)) continue;
                scenes.Add(new Scene {
                    Corpus = corpus,
                    Name = string.Format(CultureInfo.InvariantCulture, "cad_{0}_k{1}_{2}", seedBase + i, kind, utm ? "UTM" : "Unit"),
                    Inputs = xformed,
                    Rule = (i % 2 == 0) ? PartitionMaterialRule.ExactOccupancyMask : PartitionMaterialRule.LowestIndexWins
                });
            }
            return scenes;
        }

        static List<Scene> BuildFuzzScenes(string corpusPrefix, int seedBase, int perFamily)
        {
            var scenes = new List<Scene>();
            foreach (string fam in BooleanFuzzCases.ClosedFamilies) {
                int added = 0;
                for (int seed = seedBase; seed < seedBase + 80 && added < perFamily; ++seed) {
                    var fc1 = BooleanFuzzCases.Make(fam, seed);
                    var fc2 = BooleanFuzzCases.Make(fam, seed + 1000);
                    var inputs = new[] { new DMesh3(fc1.A), new DMesh3(fc1.B), new DMesh3(fc2.B) };
                    if (!inputs.All(IsValidClosedInput)) continue;
                    var rule = (added % 3 == 0) ? PartitionMaterialRule.ExactOccupancyMask
                             : (added % 3 == 1) ? PartitionMaterialRule.LowestIndexWins
                             : PartitionMaterialRule.HighestIndexWins;
                    scenes.Add(new Scene { Corpus = corpusPrefix + fam, Name = $"{fam}_s{seed}", Inputs = inputs, Rule = rule });
                    added++;
                }
            }
            return scenes;
        }

        static List<Scene> BuildDevSet276()
        {
            var scenes = new List<Scene>();
            var utmShift = new Vector3d(5712043.5, 5712043.5, 412.25);
            var rotQ = Quaterniond.AxisAngleD(new Vector3d(0.31, -0.74, 0.59).Normalized, 33.7);

            foreach (var asm in ContactAssemblyFixtures.All()) {
                var raw = asm.Parts.Select(p => new DMesh3(p.Mesh)).ToArray();
                if (raw.All(IsValidClosedInput)) {
                    scenes.Add(new Scene { Corpus = "C1_ContactAssemblies", Name = asm.Name + "_Unit", Inputs = raw, Rule = PartitionMaterialRule.ExactOccupancyMask });
                    var rotUtm = raw.Select(m => Transform(m, rotQ, utmShift)).ToArray();
                    if (rotUtm.All(IsValidClosedInput))
                        scenes.Add(new Scene { Corpus = "C1_ContactAssemblies", Name = asm.Name + "_RotUTM", Inputs = rotUtm, Rule = PartitionMaterialRule.ExactOccupancyMask });
                }
            }

            int c2Idx = 0;
            foreach (var kv in CurvedSolids.Pairs) {
                var a = new DMesh3(kv.Value.A);
                var b = new DMesh3(kv.Value.B);
                var bounds = a.CachedBounds; bounds.Contain(b.CachedBounds);
                var c = MakeBox(bounds.Center - bounds.Extents * 0.45, bounds.Center + bounds.Extents * 0.65);
                var arr = new[] { a, b, c };
                if (arr.All(IsValidClosedInput)) {
                    scenes.Add(new Scene { Corpus = "C2_CurvedSolids3Mat", Name = kv.Key + "_Unit", Inputs = arr, Rule = (c2Idx % 2 == 0) ? PartitionMaterialRule.ExactOccupancyMask : PartitionMaterialRule.LowestIndexWins });
                    var rotUtm = arr.Select(m => Transform(m, rotQ, utmShift)).ToArray();
                    if (rotUtm.All(IsValidClosedInput))
                        scenes.Add(new Scene { Corpus = "C2_CurvedSolids3Mat", Name = kv.Key + "_RotUTM", Inputs = rotUtm, Rule = PartitionMaterialRule.ExactOccupancyMask });
                }
                c2Idx++;
            }

            scenes.AddRange(BuildFuzzScenes("C3_Fuzz3Mat_", 5000, 20));
            scenes.AddRange(BuildCadScenes("C4_CAD", 9000, 60, utmShift));
            return scenes;
        }

        static List<Scene> BuildBlindSet200()
        {
            var scenes = new List<Scene>();
            var utmShift = new Vector3d(5712043.5, 5712043.5, 412.25);
            scenes.AddRange(BuildFuzzScenes("C3_Fresh_", 6000, 20));
            scenes.AddRange(BuildCadScenes("C4_FreshCAD", 9100, 60, utmShift));
            return scenes;
        }

        static RunResult RunOne(Scene s, bool enableEscalation, bool absorb)
        {
            var inputs = s.Inputs.Select(m => new DMesh3(m)).ToArray();
            var sw = Stopwatch.StartNew();
            var p = new ExactMeshPartition(inputs) {
                Rule = s.Rule,
                SafeRounding = true,
                StrictRounding = true,
                AbsorbThinCells = absorb,
                EnableCoupledEscalation = enableEscalation
            };
            bool ok = p.Compute();
            sw.Stop();

            var r = new RunResult {
                Clean = ok && p.RoundingClean,
                TotalMs = sw.ElapsedMilliseconds,
                EscPhaseMs = p.PhaseMilliseconds != null && p.PhaseMilliseconds.TryGetValue("coupled_escalation", out long em) ? em : 0,
                Escalated = p.Counts != null && p.Counts.TryGetValue("partition_coupled_escalations", out long ce) && ce > 0,
                Collapses = p.Counts != null && p.Counts.TryGetValue("partition_coupled_collapses", out long c) ? c : 0,
                Moves1V = p.Counts != null && p.Counts.TryGetValue("partition_coupled_1v_moves", out long m1) ? m1 : 0,
                Moves2V = p.Counts != null && p.Counts.TryGetValue("partition_coupled_2v_moves", out long m2) ? m2 : 0,
                AntiTunnel = p.Counts != null && p.Counts.TryGetValue("partition_coupled_antitunnel_rejects", out long at) ? at : 0,
                NestViol = p.Counts != null && p.Counts.TryGetValue("partition_coupled_nesting_violations", out long nv) ? nv : 0,
                ComplexHash = ok && p.Complex != null ? HashComplex(p.Complex) : 0UL
            };

            if (r.Clean) {
                bool strictAll = true;
                bool pinchSafeAll = true;
                foreach (int mid in p.MaterialIds) {
                    var mat = p.ExtractMaterial(mid);
                    string strictReason = MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: true);
                    if (strictReason != "") {
                        strictAll = false;
                        string noSiReason = MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: false);
                        if (noSiReason != "") {
                            pinchSafeAll = false;
                        } else {
                            var comps = MeshConnectedComponents.Separate(mat);
                            foreach (var comp in comps) {
                                if (MeshRobustRepair.NotCleanReason(comp, checkSelfIntersections: true) != "") {
                                    pinchSafeAll = false;
                                    break;
                                }
                            }
                        }
                    }
                }
                r.StrictNotCleanOk = strictAll;
                r.PinchSafeOk = strictAll || pinchSafeAll;
            }
            return r;
        }

        static double Pct(List<long> vals, double p)
        {
            if (vals.Count == 0) return 0;
            var s = vals.OrderBy(x => x).ToList();
            double idx = (s.Count - 1) * p;
            int lo = (int)Math.Floor(idx), hi = (int)Math.Ceiling(idx);
            return s[lo] + (s[hi] - s[lo]) * (idx - lo);
        }

        static void RunSuite(string label, List<Scene> scenes, bool absorb)
        {
            Console.WriteLine($"=== {label} (N={scenes.Count}, AbsorbThinCells={absorb}) ===");
            var b0List = new List<RunResult>(scenes.Count);
            var escList = new List<RunResult>(scenes.Count);

            int bitMismatch = 0;
            int strictFix = 0, strictRegr = 0;
            int cleanFix = 0, cleanRegr = 0;

            for (int i = 0; i < scenes.Count; ++i) {
                var r0 = RunOne(scenes[i], enableEscalation: false, absorb: absorb);
                var r1 = RunOne(scenes[i], enableEscalation: true, absorb: absorb);
                b0List.Add(r0);
                escList.Add(r1);

                if (r0.Clean) {
                    if (!r1.Clean || r1.Escalated || r0.ComplexHash != r1.ComplexHash) bitMismatch++;
                }
                if (!r0.StrictNotCleanOk && r1.StrictNotCleanOk) strictFix++;
                if (r0.StrictNotCleanOk && !r1.StrictNotCleanOk) strictRegr++;
                if (!r0.Clean && r1.Clean) cleanFix++;
                if (r0.Clean && !r1.Clean) cleanRegr++;
            }

            void PrintRow(string name, List<RunResult> list)
            {
                int strict = list.Count(x => x.StrictNotCleanOk);
                int pinch = list.Count(x => x.PinchSafeOk);
                int rclean = list.Count(x => x.Clean);
                var ms = list.Select(x => x.TotalMs).ToList();
                long totMs = ms.Sum();
                long escMs = list.Sum(x => x.EscPhaseMs);
                long coll = list.Sum(x => x.Collapses);
                long m1 = list.Sum(x => x.Moves1V);
                long m2 = list.Sum(x => x.Moves2V);
                long nv = list.Sum(x => x.NestViol);
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "  {0,-20} | StrictNC={1,3}/{2} ({3,5:F1}%) | PinchNC={4,3}/{2} ({5,5:F1}%) | RClean={6,3}/{2} ({7,5:F1}%) | med={8,5:F1}ms p95={9,6:F1}ms max={10,5}ms tot={11,6}ms (esc={12,5}ms) | coll={13} 1v={14} 2v={15} nv={16}",
                    name,
                    strict, list.Count, 100.0 * strict / list.Count,
                    pinch, 100.0 * pinch / list.Count,
                    rclean, 100.0 * rclean / list.Count,
                    Pct(ms, 0.5), Pct(ms, 0.95), ms.Max(), totMs, escMs,
                    coll, m1, m2, nv));
            }

            PrintRow("Before (B0)", b0List);
            PrintRow("After (InProc Esc)", escList);
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "  Delta: StrictNC +{0}/-{1} | RClean +{2}/-{3} | B0-clean bit-mismatches={4}",
                strictFix, strictRegr, cleanFix, cleanRegr, bitMismatch));
            Console.WriteLine();
        }

        static void Main(string[] args)
        {
            // Warmup JIT on a small box partition
            var warm = new[] { MakeBox(Vector3d.Zero, Vector3d.One), MakeBox(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1)) };
            new ExactMeshPartition(warm).Compute();

            bool explicitSuite = args.Contains("--dev") || args.Contains("--blind");
            bool runDev = !explicitSuite || args.Contains("--dev");
            bool runBlind = !explicitSuite || args.Contains("--blind");
            bool runNoAbs = !args.Contains("--absorb-only");

            if (runDev) {
                var dev = BuildDevSet276();
                RunSuite("DevSet276 (C1+C2+C3[5000+]+C4[9000+])", dev, absorb: true);
                if (runNoAbs) RunSuite("DevSet276 (C1+C2+C3[5000+]+C4[9000+])", dev, absorb: false);
            }
            if (runBlind) {
                var blind = BuildBlindSet200();
                RunSuite("BlindSet200 (Unseen C3[6000+]+C4[9100+])", blind, absorb: true);
                if (runNoAbs) RunSuite("BlindSet200 (Unseen C3[6000+]+C4[9100+])", blind, absorb: false);
            }
        }
    }
}
