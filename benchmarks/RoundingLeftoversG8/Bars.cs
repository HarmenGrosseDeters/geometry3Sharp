using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests;
using Ops = g3.ExactMeshBoolean.Operations;

namespace RoundingLeftoversG8
{
    // #4491: the option off against on. bars family from to mode [scales]
    static class Bars
    {
        static Vector3d Turn(Vector3d p, Vector3d axis, double t) { Vector3d k = t * axis, c = k.Cross(p); return p + 2 / (1 + k.Dot(k)) * (c + k.Cross(c)); }
        static Vector3d Axis(Random r) { return new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5); }
        static DMesh3 Moved(DMesh3 m, double far, Func<Vector3d, Vector3d> f)
        {
            var shift = new Vector3d(far, 1.3 * far, .7 * far); var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) { Vector3d p = f(r.GetVertex(v)); r.SetVertex(v, far > 0 ? p + shift - shift : new Vector3d((float)p.x, (float)p.y, (float)p.z)); }
            return r;
        }
        // RoundingLeftoverCureTests.Sheets
        public static DMesh3[] Sheets(int seed, int copies, double smallMost, double far)
        {
            var r = new Random(seed); int n = 4 + r.Next(8); var m = new DMesh3();
            double fx = 3 * r.NextDouble(), fy = 3 * r.NextDouble();
            for (int y = 0; y <= n; ++y) for (int x = 0; x <= n; ++x) { double w = (fx * x + fy * y) % 2 - 1; m.AppendVertex(new Vector3d(x / (double)n - .5, y / (double)n - .5, 0.2 * w * (1 - Math.Abs(w)))); }
            for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) { if (r.Next(10) == 0) continue; int a = y * (n + 1) + x; m.AppendTriangle(a, a + 1, a + n + 2); m.AppendTriangle(a, a + n + 2, a + n + 1); }
            Vector3d frame = Axis(r); double turn = 4 * r.NextDouble(); m = Moved(m, far, p => Turn(p, frame, turn)); var turned = new DMesh3();
            for (int k = 0; k < copies; ++k) { Vector3d axis = Axis(r); double small = smallMost / (1 << r.Next(10)); MeshEditor.Append(turned, Moved(m, far, p => Turn(p, axis, small))); }
            foreach (DMesh3 x in new[] { m, turned }) foreach (int v in x.VertexIndices()) x.SetVertex(v, x.GetVertex(v) + new Vector3d(far, 1.3 * far, .7 * far));
            return new[] { m, turned };
        }

        static IEnumerable<(string, Func<double, ExactMeshBoolean>)> Cases(string family, int seed)
        {
            Func<DMesh3, double, DMesh3> sc = (m, s) => { var c = new DMesh3(m); if (s != 1) foreach (int v in c.VertexIndices()) c.SetVertex(v, s * c.GetVertex(v)); return c; };
            if (family == "chain") {
                for (int step = 1; step <= 10; ++step) {
                    var b = Generators.BuildChainStep(seed, step); if (b == null) yield break;
                    var q = b.Value; int from = seed % 2 == 0 ? 64 : 1;
                    yield return (seed + ":" + step, s => { var op = new ExactMeshBoolean(new[] { sc(q.A, s), sc(q.B, s) }, q.Op); op.CellGraphMinPatches = from; return op; });
                }
            } else if (family == "sheets") {
                int copies = new[] { 1, 4, 7 }[seed % 3]; double small = seed % 2 == 0 ? 2e-4 : 1e-6, far = seed % 5 == 0 ? 1e3 : 0;
                DMesh3[] ab = Sheets(seed, copies, small, far); Ops o = seed % 4 == 3 ? Ops.Intersection : Ops.Union;
                yield return (seed.ToString(), s => new ExactMeshBoolean(sc(ab[0], s), sc(ab[1], s), o) { AllowOpenMeshes = true });
            } else if (family == "terrain") {
                DMesh3[] ab = Generators.BuildTerrainBlock(seed);
                yield return (seed.ToString(), s => new ExactMeshBoolean(sc(ab[0], s), sc(ab[1], s), Ops.Difference));
            } else if (family == "plate") {
                var r = new Random(seed); string spec = FormattableString.Invariant($"{(r.Next(2) == 0 ? "wave" : "dome")},{r.Next(2, 4)},{r.Next(1, 3)},{new[] { 0.02, 0.2 }[r.Next(2)]},{Math.Pow(2, -32 + r.NextDouble() * 7):R},{new[] { 0.3, -1.1, 0.7 }[r.Next(3)]},{new[] { 0.0, 100.0, 10000.0 }[r.Next(3)]},{(r.Next(2) == 0 ? "D" : "R")}");
                DMesh3[] ab = Generators.BuildWavePlate(spec);
                yield return (seed + ":" + spec, s => new ExactMeshBoolean(sc(ab[0], s), sc(ab[1], s), Ops.Difference));
            } else if (family == "cluster") {
                var fam = new[] { DegenerateFamilies.Family.Cluster, DegenerateFamilies.Family.FoldedCluster, DegenerateFamilies.Family.Cluster }[seed % 3];
                int k = new[] { 30, 36, 40, 44, 52 }[seed % 5]; DMesh3 m = DegenerateFamilies.Make(fam, k, seed, 2 + 2 * (seed % 4));
                yield return ($"{fam}:{k}:{2 + 2 * (seed % 4)}:{seed}", s => new ExactMeshBoolean(sc(m, s), new DMesh3(), Ops.Union));
            } else {
                DMesh3[] solids = BooleanManySolidsCases.Make(family, seed, out _);
                for (int rule = 0; rule < 3; ++rule) {
                    int q = rule; Func<int[], bool> inside = w => q == 0 ? w.Count(x => x > 0) % 2 == 1 : q == 1 ? w.Any(x => x > 0) : w.All(x => x > 0);
                    yield return (seed + ":" + new[] { "odd", "any", "all" }[q], s => new ExactMeshBoolean(solids.Select(m => sc(m, s)).ToList(), inside));
                }
            }
        }

        static void Mode(ExactMeshBoolean op, string mode)
        {
            if (mode == "strict") op.StrictRounding = true;
            if (mode == "search") op.RoundingConflictSearch = true;
            if (mode == "retry3") op.RoundingRetryOrders = 3;
        }

        public static string State(ExactMeshBoolean op, bool ok)
        {
            MeshRoundingRepair r = op.Rounding; if (r == null) return "none:" + op.Status;
            return $"{(ok ? "" : op.Status + " ")}{(r.IsClean ? "clean" : "unclean")} I={r.RemainingIntersections} D={r.RemainingDegenerate} FC={r.RemainingFalseContacts} CC={r.RemainingCrossedContacts} RR={r.RemovedResolvable} SD={r.ScaleDisparity}";
        }
        static int Defects(ExactMeshBoolean op) { MeshRoundingRepair r = op.Rounding; return r == null ? int.MaxValue : r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts + r.RemainingCrossedContacts; }

        static string Bits(ExactMeshBoolean a, ExactMeshBoolean b, double s)
        {
            if ((a.Result == null) != (b.Result == null)) return "one without a result";
            if (a.Result == null) return "";
            DMesh3 x = a.Result, y = b.Result;
            if (x.MaxVertexID != y.MaxVertexID || x.MaxTriangleID != y.MaxTriangleID || x.VertexCount != y.VertexCount || x.TriangleCount != y.TriangleCount) return "other counts";
            for (int v = 0; v < x.MaxVertexID; ++v) if (x.IsVertex(v) != y.IsVertex(v) || (x.IsVertex(v) && s * x.GetVertex(v) != y.GetVertex(v))) return "vertex " + v;
            for (int t = 0; t < x.MaxTriangleID; ++t) if (x.IsTriangle(t) != y.IsTriangle(t) || (x.IsTriangle(t) && x.GetTriangle(t) != y.GetTriangle(t))) return "triangle " + t;
            return "";
        }

        // what the option leaves of one real model: stays dir id_kind
        public static int Stays(string[] a)
        {
            foreach (string name in a.Skip(1)) {
                string[] q = name.Split('_'); string id = q[0], kind = q[1];
                var spec = new CaseSpec { Id = name, Source = "real", Family = kind == "self" ? "thingi_self" : "thingi_rot", Params = id + ":" + (kind.EndsWith("D") ? "Difference" : kind.EndsWith("I") ? "Intersection" : "Union") };
                Generators.RealTimeoutSeconds = 100; Generators.BeforeCompute = b => b.RoundingLeftoverCure = true;
                RunOutcome o = Generators.Execute(spec, thingiDir: a[0]); if (o.Repair == null) { Console.WriteLine(name + " none " + o.Note); continue; }
                DMesh3 m = o.Repair.Mesh; double eps = o.Repair.DegenerateArea * Math.Pow(m.CachedBounds.DiagonalLength, 2); int point = 0, place = 0, thin = 0, holds = 0, boundary = 0, two = 0, deg = 0;
                foreach (int t in m.TriangleIndices()) {
                    Index3i v = m.GetTriangle(t); if (ExactPredicates_small(m, t, eps) == false) continue; ++deg;
                    bool p = false, s = false;
                    for (int k = 0; k < 3; ++k) { int x = v[k], y = v[(k + 1) % 3]; if (m.GetVertex(x) == m.GetVertex(y)) { s = true; if (o.Repair.PointIdF(x) >= 0 && o.Repair.PointIdF(x) == o.Repair.PointIdF(y)) p = true; } }
                    if (p) { ++point; Index3i e = m.GetTriEdges(t); int open = Enumerable.Range(0, 3).Count(k => m.IsBoundaryEdge(e[k])); if (open > 0) ++boundary; if (open > 1) ++two; } else if (s) ++place; else ++thin;
                }
                Look(m, o.Repair.PointIdF);
                Console.WriteLine($"{name} {(m.IsClosed() ? "closed" : "open")} {State(o.BoolOp, true)} | small {deg}: one point {point} (open edges {boundary}, two of them {two}), one place {place}, thin {thin}");
            }
            return 0;
        }
        // take out the triangles with two corners at one point, and glue the two open edges that each leaves
        static void Look(DMesh3 m0, Func<int, int> id)
        {
            var m = new DMesh3(m0); Func<int, int, bool> same = (x, y) => m.GetVertex(x) == m.GetVertex(y) && id(x) >= 0 && id(x) == id(y);
            Func<int, int, (int, int)> key = (x, y) => (Math.Min(id(x), id(y)), Math.Max(id(x), id(y)));
            Func<Dictionary<(int, int), int>> glued = () => { var g = new Dictionary<(int, int), int>(); foreach (int t in m.TriangleIndices()) { Index3i v = m.GetTriangle(t); for (int k = 0; k < 3; ++k) { var e = key(v[k], v[(k + 1) % 3]); g[e] = (g.TryGetValue(e, out int q) ? q : 0) + 1; } } return g; };
            var before = glued(); var todo = new List<(int A, int B, int C, int t)>();
            foreach (int t in m.TriangleIndices()) { Index3i v = m.GetTriangle(t); for (int k = 0; k < 3; ++k) if (same(v[k], v[(k + 1) % 3])) { todo.Add((v[k], v[(k + 1) % 3], v[(k + 2) % 3], t)); break; } }
            foreach (var q in todo) {
                int ab = m.FindEdge(q.A, q.B), ac = m.FindEdge(q.A, q.C), bc = m.FindEdge(q.B, q.C);
                Console.Write($"   t{q.t} A{(m.IsBoundaryVertex(q.A) ? "open" : "in")} B{(m.IsBoundaryVertex(q.B) ? "open" : "in")} C{(m.IsBoundaryVertex(q.C) ? "open" : "in")} open edges AB{(m.IsBoundaryEdge(ab) ? 1 : 0)} AC{(m.IsBoundaryEdge(ac) ? 1 : 0)} BC{(m.IsBoundaryEdge(bc) ? 1 : 0)} glued AC {before[key(q.A, q.C)]} (with 2 of its own) pair on AB {todo.Count(z => z.t != q.t && (m.GetEdgeT(ab).a == z.t || m.GetEdgeT(ab).b == z.t))} common neighbours {m.VtxVerticesItr(q.A).Intersect(m.VtxVerticesItr(q.B)).Count()} |");
                Console.WriteLine();
            }
            foreach (var q in todo) m.RemoveTriangle(q.t);
            foreach (var q in todo) {
                if (!m.IsVertex(q.A) || !m.IsVertex(q.B) || !m.IsVertex(q.C)) { Console.WriteLine("   t" + q.t + " a corner is gone"); continue; }
                int ac = m.FindEdge(q.A, q.C), bc = m.FindEdge(q.B, q.C); if (ac < 0 || bc < 0) { Console.WriteLine("   t" + q.t + " one side only"); continue; }
                Console.WriteLine("   t" + q.t + " merge " + m.MergeEdges(ac, bc, out _));
            }
            var after = glued(); int odd = after.Count(e => e.Value != (before.TryGetValue(e.Key, out int w) ? w : 0) && e.Value != before[e.Key] - 2);
            Console.WriteLine($"   valid {m.CheckValidity(eFailMode: FailMode.ReturnOnly)}, bowties allowed {m.CheckValidity(true, FailMode.ReturnOnly)}, edges open before {m0.BoundaryEdgeIndices().Count()} after {m.BoundaryEdgeIndices().Count()}, other glued counts {odd}");
        }
        static bool ExactPredicates_small(DMesh3 m, int t, double eps) { return m.GetTriArea(t) < eps; }

        // points from to: the sheets of RoundingLeftoverCureTests whose cure takes out point triangles, or leaves some
        public static int Points(string[] a)
        {
            var w = Stopwatch.StartNew();
            for (int seed = int.Parse(a[0]); seed < int.Parse(a[1]) && w.Elapsed.TotalSeconds < 50; ++seed)
                foreach (int copies in new[] { 1, 4, 7 }) foreach (double small in new[] { 2e-4, 1e-6 }) foreach (double far in new[] { 0, 1e3 }) {
                    DMesh3[] ab = Sheets(seed, copies, small, far); var on = new ExactMeshBoolean(ab[0], ab[1], Ops.Union) { AllowOpenMeshes = true, RoundingConflictSearch = true, RoundingLeftoverCure = true };
                    long t = w.ElapsedMilliseconds; if (on.Compute() == false) continue; DMesh3 m = on.Result; int left = m.TriangleIndices().Count(q => { Index3i v = m.GetTriangle(q); return Enumerable.Range(0, 3).Any(k => m.GetVertex(v[k]) == m.GetVertex(v[(k + 1) % 3])); });
                    if (on.Rounding.PointTrianglesRemoved > 0 || left > 0) Console.WriteLine($"{seed} {copies} {small} {far}: {State(on, true)} out {on.Rounding.PointTrianglesRemoved} left {left} T {m.TriangleCount} valid {m.CheckValidity(eFailMode: FailMode.ReturnOnly)} {w.ElapsedMilliseconds - t} ms");
                }
            return 0;
        }

        // limits file: lines "family seed name mode"; each limit of G3LIMS (millions), alone
        public static int Limits(string[] a)
        {
            foreach (string line in System.IO.File.ReadLines(a[0])) {
                string[] q = line.Split('\t'); string family = q[0]; int seed = int.Parse(q[1]);
                foreach (var (name, make) in Cases(family, seed)) {
                    if (name != q[2]) continue;
                    var off = make(1); Mode(off, q[3]); var w0 = Stopwatch.StartNew(); off.Compute(); double t0 = w0.Elapsed.TotalMilliseconds;
                    foreach (string l in Environment.GetEnvironmentVariable("G3LIMS").Split(',')) {
                        var on = make(1); Mode(on, q[3]); on.RoundingLeftoverCure = true; on.RoundingLeftoverCureMaxPairTests = (long)(1e6 * double.Parse(l, System.Globalization.CultureInfo.InvariantCulture));
                        var w = Stopwatch.StartNew(); bool ok = on.Compute(); Console.WriteLine($"{family}\t{name}\t{q[3]}\t{l}\t{(ok && on.Rounding.IsClean ? 1 : 0)}\t{Defects(on)}\t{w.Elapsed.TotalMilliseconds - t0:F0}\t{t0:F0}");
                    }
                }
            }
            return 0;
        }

        public static int Run(string[] a)
        {
            string family = a[0], mode = a[3]; int from = int.Parse(a[1]), to = int.Parse(a[2]); bool scales = a.Length > 4 && a[4] == "scales";
            double seconds = a.Length > 5 ? double.Parse(a[5]) : 50; var all = Stopwatch.StartNew();
            int n = 0, clean = 0, changed = 0, left = 0, cured = 0, worse = 0, failed = 0, scaled = 0, scaleBad = 0, seed = from; double tOff = 0, tCure = 0, tFail = 0, most = 0;
            for (; seed < to && all.Elapsed.TotalSeconds < seconds; ++seed)
                foreach (var (name, make) in Cases(family, seed)) {
                    ExactMeshBoolean off = make(1), on = make(1); Mode(off, mode); Mode(on, mode); on.RoundingLeftoverCure = true;
                    var w = Stopwatch.StartNew(); bool okOff = off.Compute(); double t0 = w.Elapsed.TotalMilliseconds; w.Restart(); bool okOn = on.Compute(); double t1 = w.Elapsed.TotalMilliseconds;
                    ++n; tOff += t0; string text = $"{name}: {State(off, okOff)} -> {State(on, okOn)} {t0:F0}/{t1:F0} ms P={(on.Rounding?.OpenEdgePairTests ?? 0)}";
                    bool c = okOff && off.Rounding != null && off.Rounding.IsClean, d = okOn && on.Rounding != null && on.Rounding.IsClean;
                    if (c) {
                        ++clean; string bits = Bits(off, on, 1);
                        if (d == false) { ++failed; Console.WriteLine("LOST " + text); } else if (bits != "") { ++changed; Console.WriteLine("CHANGED " + text + " " + bits); }
                    } else {
                        ++left; most = Math.Max(most, t1 - t0);
                        if (d) { ++cured; tCure += t1 - t0; Console.WriteLine("CURED " + text); } else { tFail += t1 - t0; if (Defects(on) > Defects(off) || (okOff && okOn == false)) { ++worse; Console.WriteLine("WORSE " + text); } else Console.WriteLine("LEFT " + text); }
                    }
                    if (scales && (c == false || n % 7 == 0))
                        foreach (int e in new[] { -20, -3, 10, 20 }) {
                            double s = Math.Pow(2, e); ExactMeshBoolean z = make(s); Mode(z, mode); z.RoundingLeftoverCure = true; bool okZ = z.Compute(); ++scaled; string bits = Bits(on, z, s);
                            if (bits != "" || State(z, okZ) != State(on, okOn)) { ++scaleBad; Console.WriteLine($"SCALE 2^{e} {text} other: {State(z, okZ)} {bits}"); }
                        }
                }
            Console.WriteLine($"SUM {family} {mode} seeds {from}..{seed - 1}: {n} booleans, {clean} clean (changed {changed}, lost {failed}), {left} left (cured {cured}, worse {worse}); scaled {scaled} (other {scaleBad}); off {tOff / 1000:F1} s, cures {tCure / 1000:F1} s, failed tries {tFail / 1000:F1} s, longest {most / 1000:F1} s");
            return 0;
        }
    }
}
