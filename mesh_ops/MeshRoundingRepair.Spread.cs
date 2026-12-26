using System;
using System.Collections.Generic;

namespace g3
{
    // prototype (#3913, comment 8085977709): the triangles around a group of defects pushed apart together, by projection on the gap of every close pair
    public partial class MeshRoundingRepair
    {
        public static bool SpreadOnThisProcess = false;
        internal static bool SpreadLog = false;
        public int SpreadRepairs, SpreadPartial;
        public long SpreadTests;
        bool walkSpread;
        long spreadTestsEnd;
        const int SpreadPairCost = 2;
        internal static double SpreadAreaFactor = 1.001; internal static int SpreadSweeps = int.Parse(Environment.GetEnvironmentVariable("SWEEPS") ?? "400"), SpreadPatience = int.Parse(Environment.GetEnvironmentVariable("PATIENCE") ?? "60"); internal static int SpreadLogRows = 0;

        struct SpreadRow { public int[] Up, Down, Hinge; public Vector3d Axis; public double Gap, Have; public double[] Weights; }

        readonly Dictionary<int, Vector3d> spreadAt = new Dictionary<int, Vector3d>();
        readonly Dictionary<int, int> spreadUnit = new Dictionary<int, int>();

        int spread_unit(int v)
        {
            int u;
            if (spreadUnit.TryGetValue(v, out u))
                return u;
            sample_copies(v, sampleCopies);
            u = sampleCopies[0];
            foreach (int c in sampleCopies) spreadUnit[c] = u;
            return u;
        }
        Vector3d spread_pos(int v) { Vector3d p; return spreadAt.TryGetValue(spread_unit(v), out p) ? p : Mesh.GetVertex(v); }

        static bool spread_axis(Vector3d a, double size, out Vector3d n)
        {
            double len = a.Length;
            n = a;
            if (!(len > size * 1e-14))
                return false;
            n = a / len;
            return true;
        }

        // the exact point of each id: the double and the rest
        static Dictionary<int, (Vector3d P, Vector3d R)> spreadExact;
        static ExactPoint3[] spreadExactOf; static Dictionary<int, int> spreadVertexOf;
        public static Action SpreadExactSource;
        public static void SpreadExact(ExactPoint3[] at, int[] id)
        {
            spreadExact = new Dictionary<int, (Vector3d, Vector3d)>(); spreadExactOf = at; spreadVertexOf = new Dictionary<int, int>();
            for (int v = 0; v < at.Length; ++v) spreadVertexOf[id[v]] = v;
        }
        static bool spread_exact_of(int id, out (Vector3d P, Vector3d R) e)
        {
            e = default;
            if (spreadExact == null) return false;
            if (spreadExact.TryGetValue(id, out e)) return true;
            int u;
            if (spreadVertexOf.TryGetValue(id, out u) == false) return false;
            ExactPoint3 a = spreadExactOf[u];
            Vector3d p = new Vector3d(near(a.X, a.W), near(a.Y, a.W), near(a.Z, a.W));
            spreadExact[id] = e = (p, new Vector3d(rest(a.X, a.W, p.x), rest(a.Y, a.W, p.y), rest(a.Z, a.W, p.z)));
            return true;
            double near(System.Numerics.BigInteger n, System.Numerics.BigInteger w) { if (n.IsZero) return 0; int k = (int)Math.Max(0, 64 - (bitsOf(n) - bitsOf(w))); return ExactPoint3.ScaleB((double)((n << k) / w), -k); }
            double rest(System.Numerics.BigInteger n, System.Numerics.BigInteger w, double d)
            {
                // n / w - d, with d = m 2^e
                if (d == 0) return (double)n / (double)w;
                long bits = BitConverter.DoubleToInt64Bits(d);
                int e = (int)((bits >> 52) & 0x7ff);
                System.Numerics.BigInteger m = (bits & 0xfffffffffffffL) | (e > 0 ? 1L << 52 : 0);
                if (bits < 0) m = -m;
                e = Math.Max(e, 1) - 1075;
                System.Numerics.BigInteger num = e >= 0 ? n - (m << e) * w : (n << -e) - m * w, den = e >= 0 ? w : w << -e;
                if (num.IsZero) return 0;
                // (60 bits of the quotient)
                int shift = (int)Math.Max(0, 64 - (bitsOf(num) - bitsOf(den)));
                return ExactPoint3.ScaleB((double)((num << shift) / den), -shift);
            }
            long bitsOf(System.Numerics.BigInteger x) { return (long)Math.Ceiling(System.Numerics.BigInteger.Log(System.Numerics.BigInteger.Abs(x), 2)); }
        }
        // where the exact point of v lies from the exact point of o
        bool spread_exact(int v, int o, out Vector3d d)
        {
            d = Vector3d.Zero;
            (Vector3d P, Vector3d R) a, b;
            if (PointIdF == null || spread_exact_of(PointIdF(v), out a) == false | spread_exact_of(PointIdF(o), out b) == false) return false;
            d = (a.P - b.P) + (a.R - b.R);
            return true;
        }
        internal long SpreadPairsByExact, SpreadPairsByMesh;

        static double spread_score(Vector3d m, List<Vector3d> up, List<Vector3d> down, List<Vector3d> hinge)
        {
            double lo = double.MaxValue, hi = double.MinValue;
            foreach (Vector3d v in up) lo = Math.Min(lo, m.Dot(v));
            foreach (Vector3d v in down) hi = Math.Max(hi, m.Dot(v));
            if (hinge.Count == 0) return lo - hi;
            double hl = double.MaxValue, hh = double.MinValue;
            foreach (Vector3d v in hinge) { double d = m.Dot(v); hl = Math.Min(hl, d); hh = Math.Max(hh, d); }
            double p = lo - hh, q = hl - hi, tol = 0, wide = hh - hl;
            foreach (Vector3d v in up) tol = Math.Max(tol, v.Length);
            foreach (Vector3d v in down) tol = Math.Max(tol, v.Length);
            foreach (Vector3d v in hinge) tol = Math.Max(tol, v.Length);
            tol /= 1L << 50;
            if (wide < tol) wide = 0;
            if (Math.Abs(p) < tol) p = 0;
            if (Math.Abs(q) < tol) q = 0;
            double score = Math.Min(p, 0) + Math.Min(q, 0) - wide;
            return score >= 0 ? p + q : score;
        }

        double spreadGap;
        // whether one of the plain axes shows that the triangles are more than most apart (the quick way out)
        bool spread_apart(int[] A, int[] B, double most)
        {
            Vector3d o = spread_pos(A[0]), a1 = spread_pos(A[1]) - o, a2 = spread_pos(A[2]) - o, b0 = spread_pos(B[0]) - o, b1 = spread_pos(B[1]) - o, b2 = spread_pos(B[2]) - o;
            Vector3d a0 = Vector3d.Zero, na = a1.Cross(a2), nb = (b1 - b0).Cross(b2 - b0);
            return apart(na) || apart(nb) || apart(na.Cross(a1)) || apart(na.Cross(a2)) || apart(na.Cross(a2 - a1)) || apart(nb.Cross(b1 - b0)) || apart(nb.Cross(b2 - b1)) || apart(nb.Cross(b0 - b2));
            bool apart(Vector3d n)
            {
                double x0 = n.Dot(a0), x1 = n.Dot(a1), x2 = n.Dot(a2), y0 = n.Dot(b0), y1 = n.Dot(b1), y2 = n.Dot(b2);
                double d = Math.Max(Math.Min(x0, Math.Min(x1, x2)) - Math.Max(y0, Math.Max(y1, y2)), Math.Min(y0, Math.Min(y1, y2)) - Math.Max(x0, Math.Max(x1, x2)));
                return d > most * 1.001 * n.Length;
            }
        }

        // the axis along which the two triangles are most apart (or least in each other): Up above Down
        bool spread_pair(int s, int t, out SpreadRow row, out double have)
        {
            row = new SpreadRow(); have = double.MinValue;
            Index3i a = Mesh.GetTriangle(s), b = Mesh.GetTriangle(t);
            var A = new[] { spread_unit(a.a), spread_unit(a.b), spread_unit(a.c) };
            var B = new[] { spread_unit(b.a), spread_unit(b.b), spread_unit(b.c) };
            if (Array.IndexOf(B, A[0]) < 0 && Array.IndexOf(B, A[1]) < 0 && Array.IndexOf(B, A[2]) < 0 && spread_apart(A, B, 4 * spreadGap))
                return false;
            var up = new List<int>(); var down = new List<int>(); var hinge = new List<int>();
            foreach (int x in A) if (Array.IndexOf(B, x) >= 0) hinge.Add(x); else up.Add(x);
            foreach (int x in B) if (Array.IndexOf(A, x) < 0) down.Add(x);
            if (up.Count == 0 || down.Count == 0)
                return false;
            Vector3d o = spread_pos(hinge.Count > 0 ? hinge[0] : A[0]);
            var P = new Vector3d[3]; var Q = new Vector3d[3];
            for (int k = 0; k < 3; ++k) { P[k] = spread_pos(A[k]) - o; Q[k] = spread_pos(B[k]) - o; }
            var U = new List<Vector3d>(); var D = new List<Vector3d>(); var H = new List<Vector3d>();
            var xU = new List<Vector3d>(); var xD = new List<Vector3d>(); var xH = new List<Vector3d>();
            int origin = hinge.Count > 0 ? hinge[0] : A[0];
            bool exact = true;
            void put(List<int> from, List<Vector3d> to, List<Vector3d> xto)
            {
                foreach (int v in from) { to.Add(spread_pos(v) - o); Vector3d d; exact &= spread_exact(v, origin, out d); xto.Add(d); }
            }
            put(up, U, xU); put(down, D, xD); put(hinge, H, xH);
            var axes = new List<Vector3d>();
            void add_axes(Vector3d[] X, Vector3d[] Y)
            {
                var e1 = new Vector3d[3]; var f1 = new Vector3d[3];
                for (int k = 0; k < 3; ++k) { e1[k] = X[(k + 1) % 3] - X[k]; f1[k] = Y[(k + 1) % 3] - Y[k]; }
                Vector3d n, na, nb;
                bool ha = spread_axis(e1[0].Cross(e1[1]), 0, out na), hb = spread_axis(f1[0].Cross(f1[1]), 0, out nb);
                if (ha) axes.Add(na);
                if (hb) axes.Add(nb);
                for (int i = 0; i < 3; ++i) {
                    for (int l = 0; l < 3; ++l)
                        if (spread_axis(e1[i].Cross(f1[l]), Math.Sqrt(e1[i].LengthSquared * f1[l].LengthSquared) * 1e2, out n)) axes.Add(n);
                    if (ha && spread_axis(na.Cross(e1[i]), 0, out n)) axes.Add(n);
                    if (hb && spread_axis(nb.Cross(f1[i]), 0, out n)) axes.Add(n);
                }
            }
            add_axes(P, Q);
            int own = axes.Count;
            if (exact) {
                var X = new Vector3d[3]; var Y = new Vector3d[3];
                for (int k = 0; k < 3; ++k) { spread_exact(A[k], origin, out X[k]); spread_exact(B[k], origin, out Y[k]); }
                add_axes(X, Y);
            }
            bool found = false;
            Vector3d byMesh = Vector3d.Zero, byBoth = Vector3d.Zero, byExact = Vector3d.Zero;
            double sMesh = double.MinValue, sBoth = double.MinValue, sExact = double.MinValue, sExactMesh = 0;
            for (int i = 0; i < axes.Count; ++i)
                for (int side = -1; side <= 1; side += 2) {
                    Vector3d m = side * axes[i];
                    double score = spread_score(m, U, D, H);
                    if (score > sMesh) { sMesh = score; byMesh = m; found = true; }
                    if (exact) {
                        double x = spread_score(m, xU, xD, xH);
                        if (x > 0 && score > sBoth) { sBoth = score; byBoth = m; }
                        if (x > sExact) { sExact = x; byExact = m; sExactMesh = score; }
                    }
                }
            if (sMesh > 0) { row.Axis = byMesh; have = sMesh; }
            else if (sBoth > double.MinValue) { row.Axis = byBoth; have = sBoth; SpreadPairsByExact++; }
            else {
                row.Axis = byMesh; have = sMesh; SpreadPairsByMesh++;
                if (SpreadLogRows > 0) {
                    SpreadLogRows--;
                    double far = 0;
                    foreach (int v in A) { (Vector3d P, Vector3d R) e; far = Math.Max(far, spreadExact != null && spreadExact.TryGetValue(PointIdF(v), out e) ? e.P.Distance(Mesh.GetVertex(v)) : 1e9); }
                    foreach (int v in B) { (Vector3d P, Vector3d R) e; far = Math.Max(far, spreadExact != null && spreadExact.TryGetValue(PointIdF(v), out e) ? e.P.Distance(Mesh.GetVertex(v)) : 1e9); }
                    double lim = maxLength_of(A[0]); string idsOf(int[] c) { string x = ""; foreach (int v in c) x += $" {v}:{PointIdF(v)}{(spreadExact.ContainsKey(PointIdF(v)) ? "" : "!")}"; return x; }
                    Console.WriteLine($"    pair {s},{t} hinge {hinge.Count} exact {exact} exactScore {sExact / lim:g3} meshScore {sMesh / lim:g3} axes {own}/{axes.Count} known {spreadExact.Count} vertices {Mesh.VertexCount} ids {idsOf(A)} |{idsOf(B)} exact point to mesh {far / lim:g3} P {P[1] / lim} {P[2] / lim} Q {Q[0] / lim} {Q[1] / lim} {Q[2] / lim}");
                }
            }
            row.Up = up.ToArray(); row.Down = down.ToArray(); row.Hinge = hinge.ToArray();
            return found;
        }

        // the points of the rows by a running number, while they are projected
        readonly Dictionary<int, int> spreadLocal = new Dictionary<int, int>();
        readonly List<int> spreadIds = new List<int>();
        Vector3d[] spreadPos = new Vector3d[64];
        List<SampleBall>[] spreadBalls = new List<SampleBall>[64];
        bool[] spreadMoved = new bool[64];
        void spread_local(int[] ids)
        {
            for (int i = 0; i < ids.Length; ++i) {
                int k, v = ids[i];
                if (spreadLocal.TryGetValue(v, out k) == false) {
                    spreadLocal[v] = k = spreadIds.Count;
                    spreadIds.Add(v);
                    if (k == spreadPos.Length) { Array.Resize(ref spreadPos, 2 * k); Array.Resize(ref spreadBalls, 2 * k); Array.Resize(ref spreadMoved, 2 * k); }
                    spreadPos[k] = spread_pos(v); spreadBalls[k] = walk_balls(v); spreadMoved[k] = false;
                }
                ids[i] = k;
            }
        }

        double spread_mobile(int v) { return spreadBalls[v] != null ? 1 : 0; }

        // one projection of a row; the violation before it
        double spread_project(ref SpreadRow r, Vector3d o)
        {
            double lo = double.MaxValue, hi = double.MinValue;
            foreach (int v in r.Up) lo = Math.Min(lo, r.Axis.Dot(spreadPos[v] - o));
            foreach (int v in r.Down) hi = Math.Max(hi, r.Axis.Dot(spreadPos[v] - o));
            double worst = 0;
            if (r.Weights != null) {
                // the height of a flat triangle: Up = apex, Down = the two ends of the long edge
                double h = r.Axis.Dot(spreadPos[r.Up[0]] - o) - r.Weights[0] * r.Axis.Dot(spreadPos[r.Down[0]] - o) - r.Weights[1] * r.Axis.Dot(spreadPos[r.Down[1]] - o);
                double lack = r.Gap - h;
                if (lack <= 0) return 0;
                double w0 = spread_mobile(r.Up[0]), w1 = spread_mobile(r.Down[0]) * r.Weights[0], w2 = spread_mobile(r.Down[1]) * r.Weights[1];
                double sum = w0 + w1 * r.Weights[0] + w2 * r.Weights[1];
                if (!(sum > 0)) return lack;
                spread_move(r.Up[0], w0 * lack / sum * r.Axis); spread_move(r.Down[0], -w1 * lack / sum * r.Axis); spread_move(r.Down[1], -w2 * lack / sum * r.Axis);
                return lack;
            }
            double cu, cd;
            if (r.Hinge.Length == 0) {
                double lack = r.Gap - (lo - hi);
                if (lack <= 0) return 0;
                worst = lack;
                double mu = 0, md = 0;
                foreach (int v in r.Up) if (r.Axis.Dot(spreadPos[v] - o) < lo + lack) mu = Math.Max(mu, spread_mobile(v));
                foreach (int v in r.Down) if (r.Axis.Dot(spreadPos[v] - o) > hi - lack) md = Math.Max(md, spread_mobile(v));
                if (mu + md == 0) return worst;
                // (a side with a point that cannot move leaves the other the whole way)
                foreach (int v in r.Up) if (r.Axis.Dot(spreadPos[v] - o) < lo + lack * .5 && spread_mobile(v) == 0) mu = 0;
                foreach (int v in r.Down) if (r.Axis.Dot(spreadPos[v] - o) > hi - lack * .5 && spread_mobile(v) == 0) md = 0;
                if (mu + md == 0) mu = md = 1;
                cu = lo + lack * mu / (mu + md); cd = hi - lack * md / (mu + md);
            } else {
                double c = 0;
                foreach (int v in r.Hinge) c += r.Axis.Dot(spreadPos[v] - o);
                c /= r.Hinge.Length;
                double p = lo - c, q = c - hi;
                cu = c; cd = c;
                double lack = Math.Max(Math.Max(-p, -q), r.Gap - Math.Max(p, 0) - Math.Max(q, 0));
                if (lack <= 0) return 0;
                worst = lack;
                double rest = r.Gap - Math.Max(p, 0) - Math.Max(q, 0);
                if (rest > 0) { cu = c + Math.Max(p, 0) + rest / 2; cd = c - Math.Max(q, 0) - rest / 2; }
            }
            foreach (int v in r.Up) { double d = r.Axis.Dot(spreadPos[v] - o); if (d < cu) spread_move(v, (cu - d) * r.Axis); }
            foreach (int v in r.Down) { double d = r.Axis.Dot(spreadPos[v] - o); if (d > cd) spread_move(v, (cd - d) * r.Axis); }
            return worst;
        }

        void spread_move(int v, Vector3d by)
        {
            if (spreadBalls[v] == null) return;
            spreadPos[v] = sample_pull(spreadPos[v] + by, spreadBalls[v]);
            spreadMoved[v] = true;
        }

        bool spread_group(List<Index2i> pairs, List<int> bad, List<ContactEdge> edges)
        {
            int start = pairs.Count + bad.Count + edges.Count;
            if (pairs.Count == 0 || bad.Count > 0) return false;   // (a triangle that is too small is another kind of defect: the search takes it)
            walkBalls = new Dictionary<int, List<SampleBall>>();
            spreadUnit.Clear();
            SpreadExactSource?.Invoke();
            long before = pairTests;
            var tris = new HashSet<int>();
            foreach (Index2i p in pairs) { tris.Add(p.a); tris.Add(p.b); }
            foreach (int t in bad) tris.Add(t);
            double coord = 0, room = 0;
            foreach (int t in tris) {
                Index3i c = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = Mesh.GetVertex(c[k]);
                    coord = Math.Max(coord, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
                    room = Math.Max(room, maxLength_of(c[k]));
                }
            }
            double ulp = coord / (1L << 52);
            int best = start; Dictionary<int, Vector3d> bestPos = null;
            bool result = false;
            for (double gap = 8 * ulp; gap < room / 16 && best > 0 && pairTests < spreadTestsEnd; gap *= 64) {
                spreadAt.Clear();
                var active = new HashSet<int>();
                foreach (int t in tris) { Index3i c = Mesh.GetTriangle(t); for (int k = 0; k < 3; ++k) active.Add(spread_unit(c[k])); }
                for (int outer = 0; outer < 12 && best > 0 && pairTests < spreadTestsEnd; ++outer) {
                    var rows = new List<SpreadRow>();
                    spread_rows(active, gap, rows);
                    Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(System.Linq.Enumerable.Min(tris)).a);
                    double worst = 0, wa = 0, wh = 0, wn = 0;
                    spreadLocal.Clear(); spreadIds.Clear();
                    for (int i = 0; i < rows.Count; ++i) { SpreadRow r = rows[i]; spread_local(r.Up); spread_local(r.Down); spread_local(r.Hinge); }
                    double least = double.MaxValue; int since = 0;
                    for (int sweep = 0; sweep < SpreadSweeps; ++sweep) {
                        worst = wa = wh = wn = 0;
                        for (int i = 0; i < rows.Count; ++i) { SpreadRow r = rows[i]; double d = spread_project(ref r, o); worst = Math.Max(worst, d); if (r.Weights != null) wa = Math.Max(wa, d); else if (r.Hinge.Length > 0) wh = Math.Max(wh, d); else wn = Math.Max(wn, d); }
                        ExactPairTests += (rows.Count + 3) / 4;
                        if (worst <= gap / 4) break;
                        if (worst < .9 * least) { least = worst; since = 0; }
                        else if (++since >= SpreadPatience) break;
                    }
                    for (int k = 0; k < spreadIds.Count; ++k) if (spreadMoved[k]) spreadAt[spreadIds[k]] = spreadPos[k];
                    // the state, judged as the walk judges its own
                    walk_reset(pairs, bad, edges);
                    walk_clear_step();
                    foreach (KeyValuePair<int, Vector3d> a in spreadAt)
                        if (a.Value != Mesh.GetVertex(a.Key)) { stepPoints.Add(a.Key); stepFrom.Add(Mesh.GetVertex(a.Key)); stepTo.Add(a.Value); }
                    bool made = stepPoints.Count > 0 && walk_step(int.MaxValue / 2);
                    if (SpreadLog) Console.WriteLine($"   spread gap {gap / ulp:g3}ulp outer {outer} active {active.Count} rows {rows.Count} worst area {wa / gap:g3} hinge {wh / gap:g3} free {wn / gap:g3} moved {stepPoints.Count} made {made} left {walk_count} (X{walkCross.Count} D{walkBad.Count} E{walkEdges.Count}) of {start} tests {pairTests - before} exact {SpreadPairsByExact} mesh {SpreadPairsByMesh}"); SpreadPairsByExact = SpreadPairsByMesh = 0;
                    if (made && walk_count < best && walkCross.Count <= pairs.Count && walkBad.Count <= bad.Count && walkEdges.Count <= edges.Count) {
                        bool ok = sample_valid(int.MaxValue) && moves_to_wrong_side(sampleAt, sampleTris) == false;
                        if (SpreadLog && !ok) Console.WriteLine("   refused by the last checks");
                        if (ok) { best = walk_count; bestPos = new Dictionary<int, Vector3d>(spreadAt); }
                    }
                    if (made && walk_count == 0) break;
                    // what is still in the way may move too
                    int had = active.Count;
                    if (made)
                        foreach (long k in walkCross)
                            foreach (int t in new[] { (int)(k >> 32), (int)(k & 0xffffffff) }) { Index3i c = Mesh.GetTriangle(t); for (int j = 0; j < 3; ++j) active.Add(spread_unit(c[j])); }
                    if (active.Count > 400) break;
                    if (outer >= 5 && active.Count == had && worst <= gap / 4 && made == false) break;
                }
            }
            if (bestPos != null) {
                walk_reset(pairs, bad, edges);
                walk_clear_step();
                foreach (KeyValuePair<int, Vector3d> a in bestPos)
                    if (a.Value != Mesh.GetVertex(a.Key)) { stepPoints.Add(a.Key); stepFrom.Add(Mesh.GetVertex(a.Key)); stepTo.Add(a.Value); }
                long save = samplePairTestsEnd;
                samplePairTestsEnd = long.MaxValue;
                result = walk_step(int.MaxValue / 2) && walk_commit();
                samplePairTestsEnd = save;
                if (result) { PointWalkRepairs--; if (best == 0) SpreadRepairs++; else SpreadPartial++; }
            }
            spreadAt.Clear();
            sample_clear();
            SpreadTests += pairTests - before;
            return result;
        }

        // the rows of the close pairs at the triangles of the active points, and of their flat triangles
        void spread_rows(HashSet<int> active, double gap, List<SpreadRow> rows)
        {
            spreadGap = gap;
            var moving = new HashSet<int>();
            foreach (int v in active) {
                if (walk_balls(v) == null) continue;
                sample_copies(v, sampleCopies);
                foreach (int u in sampleCopies)
                    foreach (int t in Mesh.VtxTrianglesItr(u)) moving.Add(t);
            }
            var list = new List<int>(moving);
            list.Sort();
            AxisAlignedBox3d boxOf(int t)
            {
                Index3i c = Mesh.GetTriangle(t);
                var x = new AxisAlignedBox3d(spread_pos(c.a)); x.Contain(spread_pos(c.b)); x.Contain(spread_pos(c.c));
                x.Expand(2 * gap);
                return x;
            }
            var boxes = new Dictionary<int, AxisAlignedBox3d>();
            foreach (int t in list) boxes[t] = boxOf(t);
            foreach (int s in list) {
                near(boxes[s], sampleNear);
                sampleNear.RemoveAll(moving.Contains);
                foreach (int x in list) if (x > s && boxes[x].Intersects(boxes[s])) sampleNear.Add(x);
                sampleNear.Sort();
                foreach (int t in sampleNear) {
                    enumeratedNeighbours++; ExactPairTests += SpreadPairCost;
                    SpreadRow r; double have;
                    if (spread_pair(s, t, out r, out have) == false || have > 4 * gap) continue;
                    r.Gap = gap; r.Have = have;
                    rows.Add(r);
                }
                Index3i c = Mesh.GetTriangle(s);
                double area = areaEps_of(c.a);
                int k0 = 0; double most = 0;
                for (int k = 0; k < 3; ++k) { double d = spread_pos(c[k]).Distance(spread_pos(c[(k + 1) % 3])); if (d > most) { most = d; k0 = k; } }
                if (!(most > 0)) continue;
                double need = 2 * area / most * SpreadAreaFactor;
                Vector3d a = spread_pos(c[k0]), b = spread_pos(c[(k0 + 1) % 3]), q = spread_pos(c[(k0 + 2) % 3]), e = (b - a) / most;
                double w = (q - a).Dot(e) / most;
                Vector3d off = (q - a) - w * (b - a);
                Vector3d n;
                if (off.Length < need + 4 * gap && spread_axis(off, 0, out n))
                    rows.Add(new SpreadRow { Up = new[] { spread_unit(c[(k0 + 2) % 3]) }, Down = new[] { spread_unit(c[k0]), spread_unit(c[(k0 + 1) % 3]) }, Hinge = new int[0], Axis = n, Gap = need, Weights = new[] { 1 - w, w } });
            }
        }
    }
}
