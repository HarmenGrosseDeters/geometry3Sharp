using System;
using System.Diagnostics;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary> TetMeshFidelity.CompareSolid measured (#2964, registration 8078836532): verdict, time, the judge's verdict, the reported distance, and the counts of a much finer alpha wrap </summary>
    static class CrossingCheck
    {
        /// <summary> what the checks cost, in one process: without them, with the shape alone, with both. The first run warms up; the three are run twice in turn and the faster of each counts </summary>
        public static void Cost(string id, DMesh3 mesh)
        {
            double size = mesh.GetBounds().DiagonalLength;
            foreach (string arm in new[] { "default", "tolerance" }) {
                MeshTetrahedralization make(int checks) => new MeshTetrahedralization(mesh) { SurfaceTolerance = arm == "default" ? 0 : 0.001, CheckCrossingInput = checks > 0, MeasureDistance = checks > 1 };
                var t = make(0); if (!t.Compute()) { Console.WriteLine($"{id} | cost | {arm} | refused {t.Status}"); continue; }
                var best = new[] { 1e9, 1e9, 1e9 }; string h = Program.Hash(t.Result); bool same = true;
                for (int k = 0; k < 6; ++k) { var sw = Stopwatch.StartNew(); t = make(k % 3); t.Compute(); best[k % 3] = Math.Min(best[k % 3], sw.Elapsed.TotalSeconds); same &= Program.Hash(t.Result) == h; }
                TetMeshFidelity f = t.Fidelity;
                Console.WriteLine($"{id} | cost | {arm} | {best[0]:F3} s | shape {best[1]:F3} s | both {best[2]:F3} s | {f.SolidTopology} | {f.ShapeNote} | input {f.InputShape} | tets {f.ResultShape} | whole {100 * f.WholeSurfaceDistance / size:F3} % | same tets {same}");
            }
        }
        /// <summary> the cheaper distance and what refusing costs (#2964): off, the shape check, both checks, shape refused, shape and distance refused; twice in turn after a warm-up, the faster counts. SurfaceTolerance: off, both and all refused, once </summary>
        public static void Refuse(string id, DMesh3 mesh)
        {
            double size = mesh.GetBounds().DiagonalLength;
            foreach (string arm in Environment.GetEnvironmentVariable("REFUSE_DEFAULT_ONLY") == null ? new[] { "default", "tolerance" } : new[] { "default" }) {
                MeshTetrahedralization make(int k) => new MeshTetrahedralization(mesh) { SurfaceTolerance = arm == "default" ? 0 : 0.001, CheckCrossingInput = k > 0, MeasureDistance = k > 1, RequireSameSolid = k > 2, MaxWholeDistance = k > 3 ? 0.02 : 0 };
                var t = make(0); if (!t.Compute()) { Console.WriteLine($"{id} | refuse | {arm} | refused {t.Status}"); continue; }
                string h = Program.Hash(t.Result); var best = new[] { 1e9, 1e9, 1e9, 1e9, 1e9 }; var last = new MeshTetrahedralization[5]; bool same = true;
                for (int round = 0; round < (arm == "default" ? 2 : 1); ++round) foreach (int k in arm == "default" ? new[] { 0, 1, 2, 3, 4 } : new[] { 0, 2, 4 }) {
                    var sw = Stopwatch.StartNew(); t = make(k); t.Compute(); best[k] = Math.Min(best[k], sw.Elapsed.TotalSeconds); last[k] = t; if (k < 3) same &= Program.Hash(t.Result) == h;
                }
                TetMeshFidelity f = last[2].Fidelity; string time(int k) => best[k] < 1e9 ? $"{best[k]:F3}" : "-";
                Console.WriteLine($"{id} | refuse | {arm} | {time(0)} | {time(1)} | {time(2)} | {time(3)} | {time(4)} | {f.SolidTopology} | {f.ShapeNote} | whole {100 * f.WholeSurfaceDistance / size:F3} % | same tets {same}");
                var full = new TetMeshFidelity(); full = TetMeshFidelity.Measure(last[0].Result, mesh); full.Judge(last[0].Result, mesh); full.MeasureWholeDistance(last[0].Result, mesh); Console.WriteLine($"{id} | without limit | {arm} | whole {100 * full.WholeSurfaceDistance / size:F3} %");
                Console.WriteLine($"{id} | shapes | {arm} | input {f.InputShape} | tets {f.ResultShape}");
                Console.WriteLine($"{id} | judged | {arm} | {Judge.Line(last[2].Result, mesh, out _)}");
                if (f.SolidTopology != TetMeshFidelity.TopologyResult.Different && !(f.WholeSurfaceDistance > 0.02 * size)) continue;
                foreach (int k in new[] { 3, 4 }) if (last[k] != null) Console.WriteLine($"{id} | {(k == 3 ? "shape refused" : "all refused")} | {arm} | {last[k].Status} | {(last[k].Status == MeshTetrahedralization.TetStatus.Success ? Judge.Line(last[k].Result, mesh, out _) : last[k].Error)}");
            }
        }
        /// <summary> what refusing costs, every status and every result judged (#2964): without checks, marked, shape refused, shape and distance refused, once each after a warm-up. The same tets as the marked ones are not judged twice </summary>
        public static void RefuseAll(string id, DMesh3 mesh)
        {
            double size = mesh.GetBounds().DiagonalLength; var names = new[] { "off", "marked", "shape refused", "all refused" };       // (the last one sets nothing: what the library does by default)
            foreach (string arm in new[] { "default", "tolerance" }) {
                MeshTetrahedralization make(int k) => k == 3 ? new MeshTetrahedralization(mesh) { SurfaceTolerance = arm == "default" ? 0 : 0.001 } : new MeshTetrahedralization(mesh) { SurfaceTolerance = arm == "default" ? 0 : 0.001, CheckCrossingInput = k > 0, MeasureDistance = k > 0, RequireSameSolid = k > 1, MaxWholeDistance = 0 };
                make(0).Compute(); string marked = null, line = null;
                for (int k = 0; k < 4; ++k) {
                    var sw = Stopwatch.StartNew(); MeshTetrahedralization t = make(k); t.Compute(); double s = sw.Elapsed.TotalSeconds; bool passed = t.Status == MeshTetrahedralization.TetStatus.Success; TetMeshFidelity f = t.Fidelity;
                    string h = passed ? Program.Hash(t.Result) : null, judged = !passed ? t.Error : k == 0 ? "-" : h == marked ? line : Judge.Line(t.Result, mesh, out _); if (k == 1) { marked = h; line = judged; }
                    long tries = 0; t.Counts?.TryGetValue("fidelity_retries", out tries);
                    Console.WriteLine($"{id} | again | {arm} | {names[k]} | {s:F3} | {t.Status} | {f?.SolidTopology} | {f?.ShapeNote} | whole {(f == null ? double.NaN : 100 * f.WholeSurfaceDistance / size):F3} % | tries {tries} | {h} | {judged}");
                }
            }
        }
        public static void Run(string id, DMesh3 mesh)
        {
            double size = mesh.GetBounds().DiagonalLength;
            foreach (string arm in new[] { "default", "tolerance" }) {
                MeshTetrahedralization make(bool check) => new MeshTetrahedralization(mesh) { SurfaceTolerance = arm == "default" ? 0 : 0.001, CheckCrossingInput = check, MeasureDistance = check };
                var sw = Stopwatch.StartNew(); MeshTetrahedralization t = make(false); bool ok = t.Compute(); double s = sw.Elapsed.TotalSeconds;
                if (!ok) { Console.WriteLine($"{id} | {arm} | {s:F2} s | refused {t.Status}"); continue; }
                TetMeshFidelity f = t.Fidelity; var shared = new TetInputStructures(); sw.Restart(); f.CompareSolid(t.Result, mesh, false, shared, null); double c = sw.Elapsed.TotalSeconds; sw.Restart(); f.MeasureWholeDistance(t.Result, mesh, false, shared, null); double w = sw.Elapsed.TotalSeconds;
                Console.WriteLine($"{id} | {arm} | {s:F2} s | check {c:F2} s | {f.Topology} | {f.SolidTopology} | {f.ShapeNote} | input {f.InputShape} | tets {f.ResultShape} | reported distance {100 * f.SurfaceDistance / size:F2} % | whole {100 * f.WholeSurfaceDistance / size:F3} % in {w:F2} s | {Judge.Line(t.Result, mesh, out _)}");
                { string h = Program.Hash(t.Result); sw.Restart(); MeshTetrahedralization on = make(true); on.Compute(); Console.WriteLine($"{id} | same tets with the check: {Program.Hash(on.Result) == h && on.Status == t.Status} | {sw.Elapsed.TotalSeconds:F2} s | {arm} | {on.Fidelity.SolidTopology == f.SolidTopology && on.Fidelity.WholeSurfaceDistance == f.WholeSurfaceDistance}"); }
                // the first run of a process is slower: without, with the checks once more, and only this pair counts
                sw.Restart(); make(false).Compute(); double off = sw.Elapsed.TotalSeconds; sw.Restart(); make(true).Compute(); Console.WriteLine($"{id} | second pair | {arm} | without {off:F3} s | with {sw.Elapsed.TotalSeconds:F3} s");
                if (f.SolidTopology == TetMeshFidelity.TopologyResult.Different) {
                    // what refusing such a result would give: finer wraps are tried, then InputNotFollowed
                    sw.Restart(); MeshTetrahedralization strict = make(true); strict.RequireSameSolid = true; bool passed = strict.Compute(); double r = sw.Elapsed.TotalSeconds;
                    Console.WriteLine($"{id} | with RequireSameSolid | {arm} | {r:F2} s | {strict.Status} | {strict.Fidelity?.SolidTopology} | {(passed ? Judge.Line(strict.Result, mesh, out _) : strict.Error)}");
                }
                if (f.InputShape == null || arm != "default") continue;
                // another algorithm for what is there at a given size: the counts of finer wraps (shells inside are not wrapped)
                if (Environment.GetEnvironmentVariable("CROSSING_WRAPS") == null) continue;
                foreach (double alpha in new[] { 200.0, 400, 800 }) {
                    sw.Restart(); var wrap = new MeshAlphaWrap(mesh) { RelativeAlpha = alpha, RelativeOffset = 25 * alpha }; bool done = wrap.Compute();
                    Console.WriteLine(done ? $"{id} | wrap {alpha} | {sw.Elapsed.TotalSeconds:F1} s | {TetMeshFidelity.count_shells(wrap.Result, size).Counted()}, {wrap.Result.TriangleCount} triangles" : $"{id} | wrap {alpha} | {sw.Elapsed.TotalSeconds:F1} s | {wrap.Status}");
                    if (!done || sw.Elapsed.TotalSeconds > 60) break;
                }
            }
        }
    }
}
