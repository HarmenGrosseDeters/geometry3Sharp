using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary>
    /// #2964. insertion &lt;files or shape names&gt;: gate 1, the mesh after insertion and labels, checked by IndependentChecker. mesh &lt;...&gt;: the whole method. judge &lt;arm&gt; &lt;...&gt;: an arm with the common judge. With -i also IndependentChecker. judge-faults: planted faults for the judge.
    /// Shapes: cube, plate, hollow, antenna, inward, one-inward, turned, open, fin. Option -v: the log of the steps, with -bits a hash of the mesh after each; -t=0.0005: the envelope, of the diagonal.
    /// </summary>
    public static class Program
    {
        public static int Main(string[] args)
        {
            bool verbose = args.Contains("-v"); var names = args.Where(a => a[0] != '-').Skip(1).ToList();
            string tol = args.FirstOrDefault(a => a.StartsWith("-t=")); double tolerance = tol == null ? 1e-3 : double.Parse(tol.Substring(3), System.Globalization.CultureInfo.InvariantCulture);
            if (args.Length == 0) { Console.WriteLine("insertion | mesh <stl files or cube, plate, hollow, antenna, inward, one-inward, turned, open, fin> [-v] | judge <arm> <...> | sides <arm> <...> | judge-faults"); return 2; }
            if (args[0] == "crossing") { foreach (string name in names) CrossingCheck.Run(Path.GetFileNameWithoutExtension(name), StandardMeshReader.ReadMesh(name)); return 0; }
            if (args[0] == "facts") { InputFacts.Run(names[0], names[1], names[2]); return 0; }
            if (args[0] == "verdict" || args[0] == "verdict-class") {       // verdict <file>: only what the class and the default say themselves, with the time of a repeated comparison of the shape (#4374: a refusal for a lost body or a filled hollow space says so)
                DMesh3 mesh = StandardMeshReader.ReadMesh(names[0]); string id = Path.GetFileNameWithoutExtension(names[0]); TetMesh3 r; TetMeshFidelity f;
                foreach (string arm in args[0] == "verdict" ? new[] { "library", "default" } : new[] { "library", "library-moved" }) {
                    var sw = Stopwatch.StartNew(); string say;
                    if (arm != "default") { var t = new MeshEnvelopeTetrahedralization(mesh) { FromSolid = arm == "library" }; t.Compute(); r = t.Result; f = t.Fidelity; t.Counts.TryGetValue("tries", out long tries); t.Counts.TryGetValue("from_solid", out long bare); say = t.Status + " " + t.Error + " | tries " + tries + ", from solid " + bare; }
                    else { var t = new MeshTetrahedralization(mesh) { FillEnclosedCavities = false }; t.Compute(); r = t.Result; f = t.Fidelity; say = t.Status + " " + t.Error; }
                    double s = sw.Elapsed.TotalSeconds; if (r != null && r.Tets.Count > 0 && mesh.IsClosed()) { f = TetMeshFidelity.Measure(r, mesh); f.Judge(r, mesh); sw.Restart(); f.CompareSolid(r, mesh); Console.WriteLine($"{id} | {arm} | shape in {sw.Elapsed.TotalSeconds:F2} s | {f.SolidTopology} | {f.ShapeNote} | input {f.InputShape} | tets {f.ResultShape}"); }
                    Console.WriteLine($"{id} | {arm} | {s:F1} s | tets {(r == null ? 0 : r.Tets.Count)}, bits {(r == null ? "none" : Hash(r))} | {say}");
                }
                return 0;
            }
            if (args[0] == "cylinder") {       // the cylinder of TetSurfaceToleranceTests with this system's sine and cosine, and with its digits changed by chance (which tets it gets hangs on them)
                for (int k = 0; k < 6; ++k) {
                    DMesh3 m = new CappedCylinderGenerator { Slices = 64 }.Generate().MakeDMesh(); var r = new Random(k); double near(double x) => r.Next(3) switch { 0 => Math.BitIncrement(x), 1 => Math.BitDecrement(x), _ => x };
                    if (k > 0) foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(near(p.x), p.y, near(p.z))); }
                    long bits = 17; foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); bits = 31 * (31 * bits + BitConverter.DoubleToInt64Bits(p.x)) + BitConverter.DoubleToInt64Bits(p.z); }
                    string say = $"cylinder {k}, input {bits:X16}";
                    foreach (bool finish in new[] { false, true }) { var t = new MeshTetrahedralization(m) { SurfaceTolerance = 0.002, FinishSurfaceTolerance = finish, RelativeAlpha = 5, RelativeOffset = 100 }; t.Compute(); TetQualityStatistics q = TetMeshQuality.Measure(t.Result); say += $" | {(finish ? "finished" : "first")} {t.Status}, tets {t.Result.Tets.Count}, bits {Hash(t.Result)}, worst {q.MinDihedral.Worst:F3}, below 5 degrees {q.MinDihedralBelow5}"; }
                    Console.WriteLine(say);
                }
                return 0;
            }
            if (args[0] == "judge-faults") return JudgeFaults.Run() == 0 ? 0 : 1;
            if (args[0] == "judge") {       // judge <arm> <files or shapes>
                foreach (string name in names.Skip(1)) {
                    Surf surf = Shapes.Get(name) ?? (name.EndsWith(".stl") ? IndependentChecker.ReadStl(name) : null); DMesh3 mesh = Shapes.Get(name) != null ? ToDMesh(surf) : StandardMeshReader.ReadMesh(name);
                    Console.WriteLine($"{Path.GetFileNameWithoutExtension(name)} | {names[0]} | starts, {(Judge.IsClosed(mesh) ? "closed" : "open")}, {mesh.TriangleCount} triangles");       // (kept if the method is cut off)
                    var sw = Stopwatch.StartNew(); TetMesh3 r = Judge.Run(names[0], mesh, out string note); double s = sw.Elapsed.TotalSeconds;
                    string arm = File.Exists(names[0]) ? "program" : names[0], id = Path.GetFileNameWithoutExtension(name);
                    Console.WriteLine($"{id} | {arm} | {s:F1} s | computed, {(r == null ? 0 : r.Tets.Count)} tets");       // (kept if the judge is cut off)
                    Console.WriteLine($"{id} | {arm} | {s:F1} s | {Judge.Line(r, mesh, out _)} | {note}");
                    if (r != null && r.Tets.Count > 0 && args.Contains("-i")) Console.WriteLine($"{id} | {arm} | independent: {IndependentChecker.Check(surf, ToTets(r)).Line()}");
                    if (r != null && r.Tets.Count > 0 && args.Contains("-sides")) { var sc = Stopwatch.StartNew(); Console.WriteLine($"{id} | {arm} | sides | {SideCheck.Run(r, EnvelopeMesher.Oriented(mesh)).Line()} | {sc.Elapsed.TotalSeconds:F0} s | bits {Hash(r)}"); }
                }
                return 0;
            }
            DMesh3 reference(DMesh3 given) { string r = args.FirstOrDefault(x => x.StartsWith("-ref=")); return r == null ? given : StandardMeshReader.ReadMesh(r.Substring(5)); }       // (the check against another file: the input with its turned triangles turned back)
            if (args[0] == "sides") {       // sides <arm> <files or shapes>: a result against the input by SideCheck, and by the check of the library for inputs that cross themselves
                foreach (string name in names.Skip(1)) {
                    string id = Path.GetFileNameWithoutExtension(name); DMesh3 mesh = Shapes.Get(name) != null ? ToDMesh(Shapes.Get(name)) : StandardMeshReader.ReadMesh(name);
                    TetMesh3 r = Judge.Run(names[0], mesh, out string note); if (r == null || r.Tets.Count == 0) { Console.WriteLine($"{id} | {names[0]} | no tets | {note.Substring(0, Math.Min(150, note.Length))}"); continue; }
                    Console.WriteLine($"{id} | {names[0]} | judge | bits {Hash(r)} | {Judge.Line(r, mesh, out _)}"); Console.WriteLine($"{id} | {names[0]} | counts | {SideCheck.Counts(r, mesh)}");
                    if (mesh.IsClosed()) { var fid = TetMeshFidelity.Measure(r, mesh, new TetInputStructures()); fid.CompareSolid(r, mesh, false, new TetInputStructures(), null); Console.WriteLine($"{id} | {names[0]} | solid | {fid.SolidTopology} | {fid.ShapeNote} | input {fid.InputShape} | tets {fid.ResultShape}"); }
                    var sw = Stopwatch.StartNew(); Console.WriteLine($"{id} | {names[0]} | sides | {SideCheck.Run(r, reference(mesh)).Line()} | {sw.Elapsed.TotalSeconds:F0} s");
                }
                return 0;
            }
            foreach (string name in names) {
                Surf surf = Shapes.Get(name) ?? IndependentChecker.ReadStl(name);
                DMesh3 mesh = Shapes.Get(name) != null ? ToDMesh(surf) : StandardMeshReader.ReadMesh(name);
                var m = new EnvelopeMesher { Improve = args[0] != "insertion", Tolerance = tolerance, KeepThin = !args.Contains("-nothin") }; if (verbose) m.Log = Console.WriteLine; m.Diagnose = args.Contains("-d"); m.NearOnly = args.Contains("-near"); m.GrowAtOnce = args.Contains("-grow"); m.CountFlat = args.Contains("-flat"); m.Bits = args.Contains("-bits");
                var sw = Stopwatch.StartNew(); TetMesh3 r = m.Compute(mesh); double s = sw.Elapsed.TotalSeconds;
                if (verbose) Console.WriteLine("  mesh check: " + (m.CheckMesh() ?? "ok"));
                CheckReport rep = IndependentChecker.Check(surf, ToTets(r)); string hash = Hash(r);
                Console.WriteLine($"{Path.GetFileNameWithoutExtension(name)} | {args[0]} | {s:F1} s | rounds {m.Rounds} | bits {hash} | never inserted {m.NeverInserted} | {(m.Refused == null ? "accepted" : "refused: " + m.Refused)} | {rep.Line()}");
            }
            return 0;
        }
        // in the frame where the largest coordinate is in [1, 2): equal for inputs that differ by a power of 2
        internal static string Hash(TetMesh3 tm)
        {
            int e = tm.Vertices.Count == 0 ? 0 : Math.ILogB(tm.Vertices.Max(p => p.MaxAbs));
            var b = new MemoryStream(); var w = new BinaryWriter(b);
            foreach (Vector3d p in tm.Vertices) { w.Write(Math.ScaleB(p.x, -e)); w.Write(Math.ScaleB(p.y, -e)); w.Write(Math.ScaleB(p.z, -e)); }
            foreach (Index4i t in tm.Tets) { w.Write(t.a); w.Write(t.b); w.Write(t.c); w.Write(t.d); }
            return Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(b.ToArray())).Substring(0, 12);
        }
        internal static DMesh3 ToDMesh(Surf s)
        {
            var m = new DMesh3();
            for (int i = 0; i < s.NV; ++i) m.AppendVertex(new Vector3d(s.V[3 * i], s.V[3 * i + 1], s.V[3 * i + 2]));
            for (int t = 0; t < s.NF; ++t) m.AppendTriangle(s.F[3 * t], s.F[3 * t + 1], s.F[3 * t + 2]);
            return m;
        }
        internal static Tets ToTets(TetMesh3 tm) => new Tets { V = tm.Vertices.SelectMany(p => new[] { p.x, p.y, p.z }).ToArray(), T = tm.Tets.SelectMany(t => new[] { t.a, t.b, t.c, t.d }).ToArray() };
    }

    static class Shapes
    {
        public static Surf Get(string name)
        {
            var s = new List<double>();
            switch (name) {
                case "cube": Box(s, 0, 0, 0, 1, 1, 1, false); break;
                case "plate": Box(s, 0, 0, 0, 1, 1, 0.003, false); break;
                case "hollow": Box(s, 0, 0, 0, 1, 1, 1, false); Box(s, 0.25, 0.25, 0.25, 0.75, 0.75, 0.75, true); break;
                case "antenna": Antenna(s); break;
                // from the review of PR 4016: everything inside out, one of two boxes inside out, an open box, a fin of 0.16 % of the diagonal (it lost 10 %)
                case "inward": Box(s, 0, 0, 0, 1, 1, 1, true); Box(s, 0.25, 0.25, 0.25, 0.75, 0.75, 0.75, false); break;
                case "one-inward": Box(s, 0, 0, 0, 1, 1, 1, false); Box(s, 1.5, 0, 0, 2.5, 1, 1, true); break;
                // one side of the cube turned round: one shell without one orientation (81262, 75275)
                case "turned": Box(s, 0, 0, 0, 1, 1, 1, false); for (int t = 0; t < 2; ++t) for (int k = 3; k < 6; ++k) (s[9 * t + k], s[9 * t + k + 3]) = (s[9 * t + k + 3], s[9 * t + k]); break;
                case "open": Box(s, 0, 0, 0, 1, 1, 1, false); s.RemoveRange(27, 9); break;
                case "fin": Fin(s, 0.0033); break;
                default: return null;
            }
            return IndependentChecker.Weld(s.ToArray());
        }
        static void Box(List<double> soup, double x0, double y0, double z0, double x1, double y1, double z1, bool inward)
        {
            int[] f = { 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6 };
            for (int t = 0; t < 12; ++t) {
                int a = f[3 * t], b = f[3 * t + 1], c = f[3 * t + 2]; if (inward) (b, c) = (c, b);
                foreach (int i in new[] { a, b, c }) { soup.Add((i & 1) != 0 ? x1 : x0); soup.Add((i & 2) != 0 ? y1 : y0); soup.Add((i & 4) != 0 ? z1 : z0); }
            }
        }
        // the unit cube with a fin of 0.6 x 0.5 on top
        static void Fin(List<double> soup, double thick)
        {
            double[] xs = { 0, 0.5 - thick / 2, 0.5 + thick / 2, 1 }, ys = { 0, 0.2, 0.8, 1 }, zs = { 0, 1, 1.5 };
            Blocks(soup, 3, 3, 2, (i, j, k) => k == 0 || i == 1 && j == 1, (i, j, k) => (xs[i], ys[j], zs[k]));
        }
        static readonly int[][] dirs = { new[] { -1, 0, 0 }, new[] { 1, 0, 0 }, new[] { 0, -1, 0 }, new[] { 0, 1, 0 }, new[] { 0, 0, -1 }, new[] { 0, 0, 1 } };
        static readonly int[][] corners = { new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 } };
        static void Blocks(List<double> soup, int nx, int ny, int nz, Func<int, int, int, bool> full, Func<int, int, int, (double, double, double)> at)
        {
            bool occ(int i, int j, int k) => i >= 0 && i < nx && j >= 0 && j < ny && k >= 0 && k < nz && full(i, j, k);
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) for (int k = 0; k < nz; ++k) {
                if (!occ(i, j, k)) continue;
                for (int f = 0; f < 6; ++f) {
                    if (occ(i + dirs[f][0], j + dirs[f][1], k + dirs[f][2])) continue;
                    int[] q = corners[f];
                    foreach (int c in new[] { q[0], q[1], q[2], q[0], q[2], q[3] }) { var (x, y, z) = at(i + (c & 1), j + ((c >> 1) & 1), k + ((c >> 2) & 1)); soup.Add(x); soup.Add(y); soup.Add(z); }
                }
            }
        }
        // one shell: the unit cube with an antenna 0.1 x 0.1 x 0.5 on top, faces of a grid of cells of size 0.05
        static void Antenna(List<double> soup)
        {
            const double h = 0.05;
            Blocks(soup, 20, 20, 30, (i, j, k) => k < 20 || i >= 9 && i <= 10 && j >= 9 && j <= 10, (i, j, k) => (i * h, j * h, k * h));
        }
    }
}
