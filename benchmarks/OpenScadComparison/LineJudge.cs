// Diagnosis only: an exact check of one boolean step along lines, without any code of the boolean itself.
// For a line, all crossings with the inputs are sorted exactly (rational numbers), the operation is applied to the winding numbers between them,
// and the changes of inside / outside are compared with those of the result. No coordinates are printed.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;

namespace OpenScadComparison
{
    public static class LineJudge
    {
        public static long TestsPerStep = 40_000_000; public static double Seconds = 130;
        static int steps, skipped, stepsThin, stepsWrong; static long lines, degenerate, thinInput, thinSame, thinDiffer, wrong; static double widestGap; static bool hooked;
        static readonly System.Diagnostics.Stopwatch clock = new System.Diagnostics.Stopwatch();

        struct Tri { public Vector3d A, B, C; public int Mesh; }
        struct Hit { public double T; public BigInteger Num, Den; public int Mesh, Sign; }

        static BigInteger Whole(double x, int e)
        {
            if (x == 0) return BigInteger.Zero;
            long bits = BitConverter.DoubleToInt64Bits(x); int ex = (int)((bits >> 52) & 0x7FF); long m = bits & 0xFFFFFFFFFFFFFL;
            if (ex == 0) ex = 1; else m |= 1L << 52;
            var b = new BigInteger(bits < 0 ? -m : m) << (ex - 1075 - e);
            return b;
        }
        static int Low(double x) { if (x == 0) return int.MaxValue; int ex = (int)((BitConverter.DoubleToInt64Bits(x) >> 52) & 0x7FF); return Math.Max(ex, 1) - 1075; }
        static int Low(Vector3d v) => Math.Min(Low(v.x), Math.Min(Low(v.y), Low(v.z)));

        // det(b - a, c - a, d - a) as an integer (times 2^(3 e))
        static BigInteger Det(Vector3d a, Vector3d b, Vector3d c, Vector3d d, int e)
        {
            BigInteger ax = Whole(a.x, e), ay = Whole(a.y, e), az = Whole(a.z, e);
            BigInteger bx = Whole(b.x, e) - ax, by = Whole(b.y, e) - ay, bz = Whole(b.z, e) - az, cx = Whole(c.x, e) - ax, cy = Whole(c.y, e) - ay, cz = Whole(c.z, e) - az,
                dx = Whole(d.x, e) - ax, dy = Whole(d.y, e) - ay, dz = Whole(d.z, e) - az;
            return bx * (cy * dz - cz * dy) - by * (cx * dz - cz * dx) + bz * (cx * dy - cy * dx);
        }
        static int Low4(Vector3d a, Vector3d b, Vector3d c, Vector3d d) { int e = Math.Min(Math.Min(Low(a), Low(b)), Math.Min(Low(c), Low(d))); return e == int.MaxValue ? 0 : e; }
        static int Side(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            double bx = b.x - a.x, by = b.y - a.y, bz = b.z - a.z, cx = c.x - a.x, cy = c.y - a.y, cz = c.z - a.z, dx = d.x - a.x, dy = d.y - a.y, dz = d.z - a.z;
            double det = bx * (cy * dz - cz * dy) - by * (cx * dz - cz * dx) + bz * (cx * dy - cy * dx);
            double size = Math.Abs(bx) * (Math.Abs(cy * dz) + Math.Abs(cz * dy)) + Math.Abs(by) * (Math.Abs(cx * dz) + Math.Abs(cz * dx)) + Math.Abs(bz) * (Math.Abs(cx * dy) + Math.Abs(cy * dx));
            if (Math.Abs(det) > 1e-14 * size) return Math.Sign(det);
            return Det(a, b, c, d, Low4(a, b, c, d)).Sign;
        }

        // false: the line meets an edge or lies in a triangle
        static bool Hits(List<Tri> tris, Vector3d o, Vector3d q, List<Hit> hits)
        {
            hits.Clear();
            foreach (Tri t in tris) {
                int s0 = Side(o, q, t.A, t.B), s1 = Side(o, q, t.B, t.C);
                if (s0 * s1 < 0) continue;
                int s2 = Side(o, q, t.C, t.A);
                if (s0 * s2 < 0 || s1 * s2 < 0) continue;
                if (s0 == 0 || s1 == 0 || s2 == 0) { if (t.A == t.B || t.B == t.C || t.C == t.A) continue; return false; }
                int e = Math.Min(Low4(t.A, t.B, t.C, o), Low(q));
                BigInteger from = Det(t.A, t.B, t.C, o, e), to = Det(t.A, t.B, t.C, q, e), den = from - to;
                if (den.IsZero) return false;
                int sign = den.Sign; if (sign < 0) { from = -from; den = -den; }
                hits.Add(new Hit { T = Ratio(from, den), Num = from, Den = den, Mesh = t.Mesh, Sign = sign });
            }
            hits.Sort((x, y) => Math.Abs(x.T - y.T) > 1e-9 ? x.T.CompareTo(y.T) : (x.Num * y.Den).CompareTo(y.Num * x.Den));
            return true;
        }
        static double Ratio(BigInteger n, BigInteger d) { int s = (int)Math.Max(0, Math.Max(d.GetBitLength(), BigInteger.Abs(n).GetBitLength()) - 1000); return s == 0 ? (double)n / (double)d : (double)(n >> s) / (double)(d >> s); }
        static double Width(Hit a, Hit b) { return Ratio(b.Num * a.Den - a.Num * b.Den, a.Den * b.Den); }

        // the changes of inside / outside along the line
        static List<Hit> Changes(List<Hit> hits, int meshes, Func<int[], bool> inside, out bool closed)
        {
            var w = new int[meshes]; var found = new List<Hit>(); bool now = false;
            for (int i = 0; i < hits.Count; ) {
                int j = i;
                for (; j < hits.Count && (j == i || hits[i].Num * hits[j].Den == hits[j].Num * hits[i].Den); ++j) w[hits[j].Mesh] += hits[j].Sign;
                bool then = inside(w); if (then != now) { Hit h = hits[i]; h.Sign = then ? 1 : -1; found.Add(h); now = then; }
                i = j;
            }
            closed = w.All(x => x == 0); return found;
        }

        static List<Tri> Triangles(DMesh3 m, int id, List<Tri> into)
        {
            foreach (int t in m.TriangleIndices()) { Vector3d a = Vector3d.Zero, b = a, c = a; m.GetTriVertices(t, ref a, ref b, ref c); into.Add(new Tri { A = a, B = b, C = c, Mesh = id }); }
            return into;
        }

        static List<Hit> WithoutThin(List<Hit> c, double tol)
        {
            var r = new List<Hit>();
            foreach (Hit h in c) if (r.Count > 0 && Width(r[r.Count - 1], h) < tol) r.RemoveAt(r.Count - 1); else r.Add(h);
            return r;
        }
        static bool Same(List<Hit> a, List<Hit> b, double tol) { if (a.Count != b.Count) return false; for (int i = 0; i < a.Count; ++i) if (a[i].Sign != b[i].Sign || !(Math.Abs(Width(a[i], b[i])) < tol)) return false; return true; }

        /// <summary> returns the number of lines where the result is wrong by more than the tolerance </summary>
        public static long Check(int step, IReadOnlyList<DMesh3> meshes, ExactMeshBoolean.Operations op, DMesh3 result)
        {
            if (!hooked) { hooked = true; clock.Start(); AppDomain.CurrentDomain.ProcessExit += (s, e) => Console.Error.WriteLine(Summary()); }
            if (clock.Elapsed.TotalSeconds > Seconds) { skipped++; return 0; }
            var input = new List<Tri>(); for (int i = 0; i < meshes.Count; ++i) if (meshes[i] != null) Triangles(meshes[i], i, input);
            var output = Triangles(result ?? new DMesh3(), 0, new List<Tri>());
            if (input.Count == 0) return 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty; foreach (Tri t in input) { box.Contain(t.A); box.Contain(t.B); box.Contain(t.C); }
            double diag = box.DiagonalLength, tol = 5e-6;       // of the line, which is 4 diagonals long: twice what the rounding repair may move (1e-5 of the diagonal)
            Func<int[], bool> inside = op == ExactMeshBoolean.Operations.Union ? w => w.Any(x => x > 0) : op == ExactMeshBoolean.Operations.Intersection ? w => w.All(x => x > 0) :
                (Func<int[], bool>)(w => w[0] > 0 && !w.Skip(1).Any(x => x > 0));
            Func<int[], bool> solid = w => w[0] > 0;
            // aimed at triangles of the result and of the inputs: every second by area, the others by index
            var targets = output.Concat(input).ToList(); var sums = new double[targets.Count]; double total = 0;
            for (int i = 0; i < targets.Count; ++i) sums[i] = total += (targets[i].B - targets[i].A).Cross(targets[i].C - targets[i].A).Length;
            int n = (int)Math.Min(3000, Math.Max(100, TestsPerStep / targets.Count));
            long l = 0, dg = 0, ti = 0, ts = 0, td = 0, wr = 0, open = 0; double widest = 0, worst = 0; object gate = new object();
            Parallel.For(0, n, k => {
                var r = new Random(step * 100003 + k); var hits = new List<Hit>();
                for (int tries = 0; tries < 5; ++tries) {
                    int at = k % 2 == 0 ? r.Next(targets.Count) : Math.Min(targets.Count - 1, Math.Max(0, ~Array.BinarySearch(sums, r.NextDouble() * total) is int z && z >= 0 ? z : 0));
                    Tri t = targets[at]; double u = 0.1 + 0.8 * r.NextDouble(), v = 0.1 + 0.8 * r.NextDouble(); if (u + v > 1) { u = 1 - u; v = 1 - v; }
                    Vector3d p = t.A + u * (t.B - t.A) + v * (t.C - t.A), d = (t.B - t.A).Cross(t.C - t.A).Normalized;
                    d += new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5) * 0.3; d.Normalize();
                    Vector3d o = p - 2 * diag * d, q = p + 2 * diag * d;
                    if (!Hits(input, o, q, hits)) { lock (gate) dg++; continue; }
                    List<Hit> want = Changes(hits, meshes.Count, inside, out bool c1);
                    if (!Hits(output, o, q, hits)) { lock (gate) dg++; continue; }
                    List<Hit> have = Changes(hits, 1, solid, out bool c2);
                    int thin = 0; double wide = 0; for (int i = 1; i < want.Count; ++i) { double x = Width(want[i - 1], want[i]); if (x < tol) { thin++; wide = Math.Max(wide, x * 4 * diag); } }
                    bool same = Same(want, have, tol), rough = same || Same(WithoutThin(want, tol), WithoutThin(have, tol), tol);
                    lock (gate) { l++; if (!c1 || !c2) open++; if (thin > 0) { ti++; widest = Math.Max(widest, wide); if (same) ts++; } if (!same) { if (rough) td++; else {
                        if (wr++ < 3) Console.Error.WriteLine("JUDGELINE step " + step + " diagonal " + diag.ToString("g3") + " exact [" + string.Join(" ", want.Select(h => (h.Sign > 0 ? "+" : "-") + (Width(want[0], h) * 4 * diag).ToString("g9"))) + "] result [" +
                            string.Join(" ", have.Select(h => (h.Sign > 0 ? "+" : "-") + (want.Count == 0 ? double.NaN : Width(want[0], h) * 4 * diag).ToString("g9"))) + "];"); } } }
                    break;
                }
            });
            lines += l; degenerate += dg; thinInput += ti; thinSame += ts; thinDiffer += td; wrong += wr; steps++; widestGap = Math.Max(widestGap, widest); if (ti > 0) stepsThin++; if (wr > 0) stepsWrong++;
            if (ti > 0 || td > 0 || wr > 0 || open > 0)
                Console.Error.WriteLine($"JUDGE step {step} {op} inputs={meshes.Count} tris={input.Count}->{output.Count} lines={l} WRONG={wr} thin_in_exact_answer={ti} of_these_same_in_result={ts} thin_differs={td} widest={widest:e2} not_closed={open};");
            return wr;
        }
        public static int Look(int step, IReadOnlyList<DMesh3> meshes, DMesh3 result)
        {
            var all = meshes.Concat(new[] { result }).ToList();
            for (int m = 0; m < all.Count; ++m) {
                var pts = all[m].VertexIndices().Select(v => all[m].GetVertex(v)).ToList(); double near = double.MaxValue; int close = 0;
                for (int i = 0; i < pts.Count; ++i) for (int j = 0; j < i; ++j) { double d = pts[i].Distance(pts[j]); near = Math.Min(near, d); if (d < 1e-6) { close++; Console.WriteLine($"  mesh {m}: two vertices {d:e3} apart"); } }
                Console.WriteLine($"step {step} mesh {m} verts {pts.Count} nearest pair {near:e2}");
            }
            return 0;
        }
        /// <summary> two finished meshes: the same solid, apart from gaps and walls thinner than the tolerance? </summary>
        public static int Compare(DMesh3 a, DMesh3 b)
        {
            TestsPerStep = 600_000_000; Check(0, new[] { a }, ExactMeshBoolean.Operations.Union, b); return 0;
        }
        public static string Summary() => $"JUDGESUM steps={steps} skipped={skipped} lines={lines} degenerate_retries={degenerate} WRONG_lines={wrong} WRONG_steps={stepsWrong} steps_with_thin={stepsThin} thin_in_exact_answer={thinInput} same_in_result={thinSame} thin_differs={thinDiffer} widest_thin={widestGap:e2};";

        // boxes on a grid, moved and turned with rounded coordinates, in chains of steps; then planted faults
        public static int SelfTest()
        {
            var r = new Random(4); long bad = 0; int step = 0; DMesh3 last = null; List<DMesh3> lastIn = null;
            DMesh3 Turned(DMesh3 m, double[,] a) { var c = new DMesh3(m); foreach (int v in c.VertexIndices()) { Vector3d p = c.GetVertex(v); c.SetVertex(v, new Vector3d(a[0, 0] * p.x + a[0, 1] * p.y + a[0, 2] * p.z + 3.1, a[1, 0] * p.x + a[1, 1] * p.y + a[1, 2] * p.z - 7.7, a[2, 0] * p.x + a[2, 1] * p.y + a[2, 2] * p.z + 0.3)); } return c; }
            for (int k = 0; k < 60; ++k) {
                double g = Math.Round(r.NextDouble() * 6, 5), h = Math.Round(r.NextDouble() * 6, 5); Func<double, double> six = x => Math.Round(x, 6);
                double cg = six(Math.Cos(g)), sg = six(Math.Sin(g)), ch = six(Math.Cos(h)), sh = six(Math.Sin(h)); var a = new double[,] { { cg, -sg * ch, sg * sh }, { sg, cg * ch, -cg * sh }, { 0, sh, ch } };
                DMesh3 acc = null;
                for (int i = 0; i < 5; ++i) {
                    var lo = new Vector3d(r.Next(3), r.Next(3), r.Next(3)) * 0.7; DMesh3 b = Turned(CsgEvaluator.MakeBox(lo, lo + new Vector3d(1 + r.Next(2), 1 + r.Next(2), 1 + r.Next(2)) * 0.7), a);
                    if (acc == null) { acc = b; continue; }
                    var op = i == 3 ? ExactMeshBoolean.Operations.Difference : ExactMeshBoolean.Operations.Union; var x = new ExactMeshBoolean(new[] { acc, b }, op) { SafeRounding = true };
                    if (!x.Compute()) { Console.Error.WriteLine("boolean failed " + x.Status); return 1; }
                    if (x.Result.TriangleCount == 0) break;
                    bad += Check(++step, new[] { acc, b }, op, x.Result); if (op == ExactMeshBoolean.Operations.Union) { last = x.Result; lastIn = new List<DMesh3> { acc, b }; }
                    acc = x.Result;
                }
            }
            Console.WriteLine("right results: wrong lines " + bad + " in " + step + " steps");
            lastIn = new List<DMesh3> { CsgEvaluator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)), CsgEvaluator.MakeBox(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.7, 0.75, 0.75)) };
            var ub = new ExactMeshBoolean(lastIn, ExactMeshBoolean.Operations.Union) { SafeRounding = true }; ub.Compute(); last = ub.Result;
            var moved = new DMesh3(last); int vm = moved.VertexIndices().First(); moved.SetVertex(vm, moved.GetVertex(vm) + new Vector3d(1e-3, 1e-3, 1e-3));
            var half = new DMesh3(last); half.ReverseOrientation();
            var more = new DMesh3(last); MeshEditor.Append(more, CsgEvaluator.MakeBox(new Vector3d(3, 3, 3), new Vector3d(3.2, 3.2, 3.2)));
            Console.WriteLine("right one: " + Check(9000, lastIn, ExactMeshBoolean.Operations.Union, last));
            long p1 = Check(9001, lastIn, ExactMeshBoolean.Operations.Union, moved), p2 = Check(9002, lastIn, ExactMeshBoolean.Operations.Union, lastIn[0]), p3 = Check(9003, lastIn, ExactMeshBoolean.Operations.Union, half), p4 = Check(9004, lastIn, ExactMeshBoolean.Operations.Union, more);
            Console.WriteLine($"planted: moved vertex {p1}, second body missing {p2}, inside out {p3}, extra box {p4}");
            return bad == 0 && p1 > 0 && p2 > 0 && p3 > 0 && p4 > 0 ? 0 : 1;
        }
    }
}
