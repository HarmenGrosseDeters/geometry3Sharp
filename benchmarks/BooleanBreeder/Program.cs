using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using g3;
using geometry3Sharp.Tests;

namespace BooleanBreeder
{
    static class Program
    {
        // run <breed|random|today> <seed> <cpu seconds> <log>   |   replay <log or recipe>...
        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            if (args.Length >= 5 && args[0] == "run") { Run(args[1], int.Parse(args[2]), double.Parse(args[3], CultureInfo.InvariantCulture), args[4]); return 0; }
            if (args.Length == 4 && args[0] == "nightly") return Nightly(int.Parse(args[1]), double.Parse(args[2], CultureInfo.InvariantCulture), args[3]);
            if (args.Length == 2 && args[0] == "valid") {
                foreach (string r in File.ReadAllLines(args[1])) {
                    if (r.StartsWith("today ")) { Console.WriteLine("valid"); continue; }
                    Console.WriteLine(Recipe.Parse(r).Build().All(m => Judge.Check(m, CancellationToken.None) == null) ? "valid" : "INVALID");
                }
                return 0;
            }
            if (args.Length == 3 && args[0] == "shrink") { Shrink(args[1], Recipe.Parse(args[2])); return 0; }
            if (args.Length == 2 && args[0] == "explain") { Explain(Recipe.Parse(args[1])); return 0; }
            if (args.Length >= 2 && args[0] == "replay") { foreach (string a in args.Skip(1)) Replay(a); return 0; }
            Console.Error.WriteLine("run <breed|random|today> <seed> <seconds> <log> | replay <log>... | nightly <seed> <seconds> <log>");
            return 2;
        }

        sealed class Elite { public Recipe Recipe; public double Fitness; }

        static double Fitness(Outcome o) =>
            Math.Log2(1 + o.Defects) + 0.5 * Math.Log2(1 + o.Edits) + System.Numerics.BitOperations.PopCount((uint)o.Kinds) + 0.5 * Math.Log2(1 + o.Contacts)
            + (o.NotClean ? 4 : 0) + 4 * o.Drift + Math.Max(0, Math.Log2(o.Milliseconds / Math.Max(1, o.Triangles)));

        static (int, int, bool, bool, int, int) Cell(Recipe x, Outcome o)
        {
            int ratio = x.Parts.Max(p => p.Scale + p.Thin) - x.Parts.Min(p => p.Scale + p.Thin);
            return (o.Kinds, Math.Min(4, (int)Math.Log2(1 + o.Defects)), o.Contacts > 0, o.NotClean, x.Parts.Count, ratio == 0 ? 0 : ratio < 12 ? 1 : 2);
        }

        // a scene that was wrong before #3618 (the wall of a hollow space stayed when the thin outer wall went, #3609)
        const string Canary = "0,0,0,0,2,311315317,0,0,3,0,0,85072300,6,0,631932051,5,37084157,15,17,0,0,1,200512259,7,0,586445931";

        /// <summary> the random arm as a report: exit code 2 only if a canary fails; a find does not change it </summary>
        static int Nightly(int seed, double seconds, string log)
        {
            // the library gets the known scene right, and the judge still sees a wrong solid and a lost one
            Recipe x = Recipe.Parse(Canary);
            Outcome o = Judge.Run(x.Build(), x.Op, x.Chain == 1);
            DMesh3 box = new Recipe { Parts = { Part.Of(new int[Part.Genes], 0) } }.Build()[0], inside = new DMesh3(box);
            inside.ReverseOrientation();
            if (!o.Ran || o.NotClean || o.Wrong != null || Judge.Check(box, CancellationToken.None) != null
                || Judge.Check(inside, CancellationToken.None) == null || Judge.WrongWithoutSlivers(inside, CancellationToken.None) == null
                || Judge.CheckVolume(new DMesh3(), box, null, 0) == null) {
                Console.WriteLine($"CANARY FAILED: ran {o.Ran}, not clean {o.NotClean}, verdict {o.Wrong ?? "ok"}");
                return 2;
            }
            Run("random", seed, seconds, log);
            string[] lines = File.ReadAllLines(log);
            string[] finds = lines.Where(l => l.StartsWith("find") || l.StartsWith("slow")).ToArray();
            Console.WriteLine($"canary ok, seed {seed}, {lines.Last(l => l.StartsWith("end")).Split('\t')[2]}");
            foreach (string find in finds.Take(20)) Console.WriteLine(find);
            if (finds.Length > 0)
                Console.WriteLine($"::warning::BooleanBreeder: {finds.Length} finds or slow cases with seed {seed}; replay them with the log of this run");
            return 0;
        }

        static void Run(string arm, int seed, double seconds, string log)
        {
            var random = new Random(seed * 1000003 + 17);
            var archive = new Dictionary<(int, int, bool, bool, int, int), Elite>();
            var cells = new List<(int, int, bool, bool, int, int)>();
            Process me = Process.GetCurrentProcess();
            long cases = 0, ran = 0, booleans = 0, notClean = 0, finds = 0, slow = 0;
            using var writer = new StreamWriter(log) { AutoFlush = true };
            double start = me.TotalProcessorTime.TotalSeconds, cpu = 0, told = 0;
            while (cpu < seconds) {
                string recipe;
                Outcome o;
                bool invalid = false;
                if (arm == "today") {
                    long n = (long)seed * 10_000_000 + cases;
                    o = Today(n);
                    recipe = "today " + n;
                } else {
                    Recipe x;
                    if (arm == "random" || cells.Count < 100 || random.NextDouble() < 0.2) x = Recipe.Fresh(random);
                    else {
                        x = archive[cells[random.Next(cells.Count)]].Recipe;
                        if (random.NextDouble() < 0.3) x = x.Cross(archive[cells[random.Next(cells.Count)]].Recipe, random);
                        x = x.Mutate(random);
                    }
                    recipe = x.ToString();
                    DMesh3[] solids = x.Build();
                    o = solids == null ? new Outcome() : Judge.Run(solids, x.Op, x.Chain == 1);
                    // (an operand that is no solid makes any result meaningless)
                    invalid = o.Wrong != null && solids.Any(m => Judge.Check(m, CancellationToken.None) != null);
                    if (arm == "breed" && o.Ran && o.Wrong == null) {
                        var cell = Cell(x, o);
                        double f = Fitness(o);
                        if (!archive.TryGetValue(cell, out Elite e)) { archive[cell] = new Elite { Recipe = x, Fitness = f }; cells.Add(cell); }
                        else if (f > e.Fitness) { e.Recipe = x; e.Fitness = f; }
                    }
                }
                ++cases;
                if (o.Ran) ++ran;
                booleans += o.Booleans;
                if (o.NotClean) ++notClean;
                if ((cases & 31) == 0 || o.Wrong != null || o.Slowest > 20000) { me.Refresh(); cpu = me.TotalProcessorTime.TotalSeconds - start; }
                if (invalid) writer.WriteLine($"invalid\t{cpu:F1}\t{cases}\t{o.Wrong}\t{recipe}");
                else if (o.KnownSliver) writer.WriteLine($"sliver\t{cpu:F1}\t{cases}\t{o.Wrong}\t{recipe}");
                else if (o.Wrong != null) { ++finds; writer.WriteLine($"find\t{cpu:F1}\t{cases}\t{o.Wrong}\t{recipe}"); }
                if (o.Slowest > 20000) { ++slow; writer.WriteLine($"slow\t{cpu:F1}\t{cases}\t{o.Slowest:F0} ms\t{recipe}"); }
                if (cpu - told >= 60) { told = cpu; writer.WriteLine($"at\t{cpu:F0}\tcases {cases} ran {ran} booleans {booleans} notclean {notClean} finds {finds} slow {slow} cells {cells.Count}"); }
            }
            writer.WriteLine($"end\t{cpu:F0}\tcases {cases} ran {ran} booleans {booleans} notclean {notClean} finds {finds} slow {slow} cells {cells.Count}");
        }

        // the generators the tests use today: the five families of many solids under three operations, and the thin parts
        static Outcome Today(long n)
        {
            int seed = unchecked((int)(n / 4));
            DMesh3[] solids;
            int op;
            if (n % 4 == 3) { solids = ThinPartCases.Make(seed); op = seed & 1; }
            else {
                long k = n / 4 * 3 + n % 4;
                solids = BooleanManySolidsCases.Make(BooleanManySolidsCases.Families[k % 5], unchecked((int)(k / 15)), out _);
                op = (int)(k / 5 % 3);
            }
            return Judge.Run(solids, op, false);
        }

        // a hash of the operands: a replay on another library must have judged the same scene
        static ulong Hash(DMesh3[] solids)
        {
            ulong h = 1469598103934665603UL;
            void Add(long x) { h = (h ^ (ulong)x) * 1099511628211UL; }
            foreach (DMesh3 m in solids) {
                foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); for (int k = 0; k < 3; ++k) Add(BitConverter.DoubleToInt64Bits(p[k])); }
                foreach (int t in m.TriangleIndices()) { Index3i f = m.GetTriangle(t); Add(f.a); Add(f.b); Add(f.c); }
            }
            return h;
        }

        static void Parts(DMesh3 m, string label)
        {
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT();
            int neg = 0; var lines = new List<string>();
            foreach (MeshConnectedComponents.Component c in parts.Components) {
                Rat six = Rat.Zero; var box = AxisAlignedBox3d.Empty; double area = 0;
                foreach (int t in c.Indices) {
                    Index3i f = m.GetTriangle(t);
                    Rat[] a = SurfaceFingerprint.Exact(m.GetVertex(f.a)), b = SurfaceFingerprint.Exact(m.GetVertex(f.b)), d = SurfaceFingerprint.Exact(m.GetVertex(f.c));
                    six += a[0] * (b[1] * d[2] - b[2] * d[1]) - a[1] * (b[0] * d[2] - b[2] * d[0]) + a[2] * (b[0] * d[1] - b[1] * d[0]);
                    box.Contain(m.GetVertex(f.a)); box.Contain(m.GetVertex(f.b)); box.Contain(m.GetVertex(f.c));
                    area += m.GetTriArea(t);
                }
                double v = six.ToDouble() / 6;
                if (v <= 0) ++neg;
                if (v <= 0 || box.DiagonalLength < 0.01 || Math.Abs(2 * v / area) < 1e-6)
                    lines.Add(FormattableString.Invariant($"    {c.Indices.Length} tris, volume {v:G3}, thickness {2 * v / area:G3}, box {box.Width:G3} x {box.Height:G3} x {box.Depth:G3} at {box.Min.x:G6} {box.Min.y:G6} {box.Min.z:G6}"));
            }
            Console.WriteLine($"  {label}: {parts.Count} parts, {neg} not positive");
            if (parts.Count > 1 && label.Contains("SafeRounding")) {
                foreach (MeshConnectedComponents.Component c in parts.Components.Take(12)) {
                    var rest = new DMesh3(m); foreach (int t in c.Indices) rest.RemoveTriangle(t);
                    var tree = new DMeshAABBTree3(rest, true);
                    double w = 0; int k = Math.Min(c.Indices.Length, 8); for (int i = 0; i < k; ++i) w += tree.WindingNumber(m.GetTriCentroid(c.Indices[i])) / k;
                    double v = 0; Vector3d o = m.GetTriCentroid(c.Indices[0]);
                    foreach (int t in c.Indices) { var f = m.GetTriangle(t); v += (m.GetVertex(f.a) - o).Dot((m.GetVertex(f.b) - o).Cross(m.GetVertex(f.c) - o)) / 6; }
                    if ((v > 0 && Math.Abs(w) > 0.3) || (v < 0 && Math.Abs(w - 1) > 0.3))
                        Console.WriteLine(FormattableString.Invariant($"    MISPLACED {c.Indices.Length} tris volume {v:G3} in winding {w:F2} box {m.GetTriBounds(c.Indices[0]).Min}"));
                }
            }
            foreach (string l in lines.Take(8)) Console.WriteLine(l);
        }

        static void Explain(Recipe x)
        {
            DMesh3[] solids = x.Build();
            Console.WriteLine($"op {x.Op} chain {x.Chain}");
            for (int i = 0; i < solids.Length; ++i) Parts(solids[i], "input " + i);
            var ops = new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference, ExactMeshBoolean.Operations.Intersection };
            DMesh3 current = null;
            int steps = x.Chain == 1 && solids.Length > 2 ? solids.Length - 1 : 1;
            for (int k = 0; k < steps; ++k) {
                var list = (steps == 1 ? solids : new[] { current ?? solids[0], solids[k + 1] }).Select(m => new DMesh3(m)).ToList();
                var op = ops[steps > 1 && k % 2 == 1 ? (x.Op + 1) % 3 : x.Op];
                foreach (bool safe in new[] { false, true }) {
                    var b = list.Count == 2 ? new ExactMeshBoolean(list[0], list[1], op) : new ExactMeshBoolean(list, op);
                    b.SafeRounding = safe;
                    b.Compute();
                    if (b.Result == null) { Console.WriteLine($"  step {k} {op}: status {b.Status}"); return; }
                    Parts(b.Result, $"step {k} {op} SafeRounding {safe} status {b.Status} clean {b.RoundingClean} removed {b.Rounding?.RemovedComponents} moves {b.Rounding?.Moves + b.Rounding?.Collapses + b.Rounding?.Flips + b.Rounding?.Zips}");
                    if (safe && b.Rounding?.RemovedComponentInfos != null)
                        foreach (var r in b.Rounding.RemovedComponentInfos.Take(5))
                            Console.WriteLine(FormattableString.Invariant($"    removed: {r.Triangles} tris volume {r.Volume:G3} thickness {r.Thickness:G3} reason {r.Reason}"));
                    if (safe) current = b.Result;
                }
            }
        }

        static void Shrink(string mark, Recipe x)
        {
            bool Holds(Recipe y)
            {
                DMesh3[] solids = y.Build();
                if (solids == null) return false;
                Outcome o = Judge.Run(solids, y.Op, y.Chain == 1);
                if (o.Wrong == null || !o.Wrong.Contains(mark)) return false;
                return solids.All(m => Judge.Check(m, CancellationToken.None) == null);
            }
            if (!Holds(x)) { Console.WriteLine("does not hold"); return; }
            for (bool again = true; again; ) {
                again = false;
                var tries = new List<Recipe>();
                for (int i = 0; x.Parts.Count > 1 && i < x.Parts.Count; ++i) { Recipe y = x.Clone(); y.Parts.RemoveAt(i); tries.Add(y); }
                if (x.Chain != 0) { Recipe y = x.Clone(); y.Chain = 0; tries.Add(y); }
                if (x.Turn != 0) { Recipe y = x.Clone(); y.Turn = 0; tries.Add(y); }
                if (x.Far != 0) { Recipe y = x.Clone(); y.Far = 0; tries.Add(y); }
                for (int i = 0; i < x.Parts.Count; ++i)
                    foreach (int g in new[] { 2, 3, 4, 5, 6, 8, 9 }) {
                        int[] a = x.Parts[i].ToArray();
                        if (a[g] == 0) continue;
                        a[g] = 0;
                        Recipe y = x.Clone(); y.Parts[i] = Part.Of(a, 0); tries.Add(y);
                    }
                foreach (Recipe y in tries)
                    if (Holds(y)) { x = y; again = true; break; }
            }
            Console.WriteLine(x.ToString());
            foreach (DMesh3 m in x.Build()) {
                Console.WriteLine("solid:");
                foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); Console.Write(FormattableString.Invariant($"({p.x:R},{p.y:R},{p.z:R}) ")); }
                Console.WriteLine();
                foreach (int t in m.TriangleIndices()) { Index3i f = m.GetTriangle(t); Console.Write($"{f.a},{f.b},{f.c} "); }
                Console.WriteLine();
            }
        }

        static void Replay(string source)
        {
            IEnumerable<string> lines = File.Exists(source) ? File.ReadAllLines(source).Where(l => l.StartsWith("find") || l.StartsWith("slow")).Select(l => l.Split('\t')[^1]) : new[] { source };
            foreach (string recipe in lines) {
                Outcome o;
                ulong hash = 0;
                if (recipe.StartsWith("today ")) o = Today(long.Parse(recipe.Substring(6)));
                else {
                    Recipe x = Recipe.Parse(recipe);
                    DMesh3[] solids = x.Build();
                    hash = Hash(solids);
                    o = Judge.Run(solids, x.Op, x.Chain == 1);
                    // an operand that is no solid would make any result meaningless
                    if (o.Wrong != null)
                        for (int i = 0; i < solids.Length; ++i) {
                            string bad = Judge.Check(solids[i], CancellationToken.None);
                            if (bad != null) o.Wrong = $"INVALID INPUT {i} ({bad}); {o.Wrong}";
                        }
                }
                Console.WriteLine($"{(o.Wrong ?? "ok")}\tjumps {o.PartJumpsRefused}\torder {o.ContactOrderMoves}\tcrossedleft {o.CrossedLeft}\tnotclean {o.NotClean}\tcontacts {o.Contacts}\t{o.Slowest:F0} ms\tremoved {o.Removed}\tulps {o.InvertedUlps:G3}\tinputs {hash:x}\t{recipe}");
            }
        }
    }
}
