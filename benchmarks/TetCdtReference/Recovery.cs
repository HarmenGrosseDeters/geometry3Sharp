using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace TetCdtReference
{
    public enum Mutant { None, SkipSplit, WrongParam, AcceptNonDelaunay, MoveInput, SplitPresent, NoShell }

    public sealed class InvalidPlc : Exception { public InvalidPlc(string m) : base(m) { } }
    /// <summary>The time budget of the run (a deadline set by `mesh` mode) was used up.</summary>
    public sealed class DeadlineExceeded : Exception { public DeadlineExceeded(string m) : base(m) { } }
    /// <summary>The split loop did not finish within the cap (midpoint splitting without shells, or a defect). The cap on splits is the deterministic work bound of segment recovery; the wall-clock deadline is a second, machine-dependent bound.</summary>
    public sealed class NotTerminated : Exception { public NotTerminated(string m) : base(m) { } }

    public sealed class RecoveryResult
    {
        public List<Pt> Points;            // the input points first, then the Steiner points
        public List<List<int>> Chains;     // per input segment the vertex chain from u to v
        public int Steiner { get { return Points.Count - InputCount; } }
        public int InputCount;
    }

    /// <summary>Segment recovery of the reference CDT (milestone 1): every input segment is cut at the input points that lie strictly inside it,
    /// then every sub-segment that is not accepted (Gabriel edge, or an edge of the tetrahedralization in two insertion orders) is split, until all are
    /// accepted. Split position: the exact midpoint, except for a sub-segment with exactly one end at an input vertex that carries two or more segments
    /// (a possible acute apex): there it is placed on a concentric shell, at distance 2^j from that vertex, 2^j the power of two nearest to half the
    /// length, as in Shewchuk 2002 (Terminator; read in full; papers only). Two segments meeting at the same apex then put their points at the same
    /// radii, and points on the same shell never encroach on each other's diametral balls (cos theta &gt; 1 would be needed). The distance 2^j is
    /// realised up to a relative error below 2^-60 for segment lengths of at least 2^-40 (an exact square root is irrational; the split point itself is exactly
    /// rational and exactly on the segment). "Apex" here means any input vertex with two or more segments, not only an acute one; the shell rule is the
    /// 2D Terminator rule carried over to segments in 3D. **What is and is not argued:** points on the same shell never encroach on each other (the
    /// necessary part); termination is NOT proven here: points on different shells, segments with both ends at such vertices (those use the midpoint),
    /// and 3D effects beyond the segment pair are not covered. Termination is tested (200 seeded cases, the unequal-length acute pairs under the
    /// Gabriel-only rule) and bounded by `Cap` (NotTerminated). Reference only: no claim on the number of Steiner points.</summary>
    public static class Recovery
    {
        public static Mutant Mutation = Mutant.None;
        /// <summary>A sub-segment is accepted when it is a Gabriel edge (no other point in or on its closed diametral ball: an edge of every Delaunay
        /// tetrahedralization, whatever the tie rule) or, for ties on the ball, when it is an edge of the tetrahedralization built in two insertion orders
        /// (a necessary, not a sufficient condition for strong Delaunay; the checks say so).</summary>
        public static bool Accepted(IList<Pt> pts, Dt3 dt, Dt3 dtRev, int u, int v)
        {
            return IsGabriel(pts, u, v) || (!GabrielOnly && dt.IsEdge(u, v) && dtRev.IsEdge(u, v));
        }

        /// <summary>Exact: no other point p with (p-u).(p-v) &lt;= 0, which is the closed diametral ball of u, v.</summary>
        public static bool IsGabriel(IList<Pt> pts, int u, int v) { return IsGabriel(pts, u, v, 0); }

        /// <summary>The Gabriel test over the points with index at least `from` (the points before it are known not to encroach).</summary>
        public static bool IsGabriel(IList<Pt> pts, int u, int v, int from)
        {
            for (int p = from; p < pts.Count; p++)
            {
                if (p == u || p == v) continue;
                {   // far from the diametral sphere in doubles: outside for certain
                    Pt q = pts[p], s = pts[u], t = pts[v];
                    double ax = s.Fx - q.Fx, ay = s.Fy - q.Fy, az = s.Fz - q.Fz, bx = t.Fx - q.Fx, by = t.Fy - q.Fy, bz = t.Fz - q.Fz;
                    double dm = Math.Max(Math.Abs(ax) + Math.Abs(ay) + Math.Abs(az), Math.Abs(bx) + Math.Abs(by) + Math.Abs(bz));
                    double mm = Math.Abs(q.Fx) + Math.Abs(q.Fy) + Math.Abs(q.Fz) + dm;
                    if (ax * bx + ay * by + az * bz > 1e-10 * mm * dm) continue;
                }
                var a = Vec(pts[p], pts[u]); var b = Vec(pts[p], pts[v]);   // each scaled by the positive factor w_p * w_other: signs are unaffected
                var dot = a.x * b.x + a.y * b.y + a.z * b.z;
                if (dot.Sign <= 0) return false;
            }
            return true;
        }

        public static bool Trace;
        /// <summary>Accept only Gabriel edges (the classical encroachment rule): the tetrahedralization route is switched off. Used to test the split rule on the dynamics where midpoint splitting runs forever.</summary>
        public static bool GabrielOnly;
        /// <summary>true: every pass re-tests every sub-segment against all points (the first version, the oracle of the cache test). false: the result of the Gabriel test is kept per sub-segment: a sub-segment that is not Gabriel stays so (points are only added), and one that is Gabriel is tested against the points added since.</summary>
        public static bool NoGabrielCache;
        /// <summary>Variant v1 of the Steiner-count study: a sub-segment is accepted when it is an edge of the forward tetrahedralization (no second insertion order).</summary>
        public static bool SingleOrder;
        public static bool StaleGabrielCache;   // mutant: a cached "Gabriel" is not re-tested against new points
        public static volatile string Stage = "read"; public static volatile int StageCounter;   // for the watchdog row of a run that never reaches a deadline check
        public static long Deadline = long.MaxValue;   // Stopwatch timestamp after which Fix and the cavity stage throw DeadlineExceeded
        public static long DtTicks, GabrielTicks, SplitTicks, BeginTicks; public static int Passes, DtBuilds, LastSplits;   // profile counters of Fix
        public static int Cap = 200;   // splits allowed before NotTerminated; the reference cases need a handful, the midpoint rule on an acute pair never finishes

        /// <summary>The working state of a recovery: the points (input first, then Steiner points), the vertex chain of every input segment, and the split counter.</summary>
        public sealed class State
        {
            public List<Pt> Pts; public List<List<int>> Chains; public IList<(int u, int v)> Segs; public int[] Apex; public int InputCount; public int Splits;
        }

        public static RecoveryResult Run(IList<Pt> input, IList<(int u, int v)> segments)
        {
            long tb = System.Diagnostics.Stopwatch.GetTimestamp(); var st = Begin(input, segments); BeginTicks += System.Diagnostics.Stopwatch.GetTimestamp() - tb;
            Fix(st);
            return Finish(st);
        }

        public static State Begin(IList<Pt> input, IList<(int u, int v)> segments)
        {
            var pts = input.ToList(); Stage = "segment-begin";
            // the input must be a PLC as far as segments go: crossing, touching and overlapping segments have no recovery (exact test, integer points)
            if (pts.All(p => p.W.IsOne))
                for (int i = 0; i < segments.Count; i++, StageCounter = i)
                    for (int j = i + 1; j < segments.Count; j++)
                        if (SegmentsConflict(pts, segments[i], segments[j])) throw new InvalidPlc("segments " + i + " and " + j + " cross, touch or overlap");
            var chains = new List<List<int>>();
            var apex = new int[input.Count];
            foreach (var (u, v) in segments) { apex[u]++; apex[v]++; }
            foreach (var (u, v) in segments)
            {
                var inside = Enumerable.Range(0, input.Count).Where(i => Pt.StrictlyInsideSegment(pts[u], pts[v], pts[i])).ToList();
                inside.Sort((i, j) => Cmp(Pt.Param(pts[u], pts[v], pts[i]), Pt.Param(pts[u], pts[v], pts[j])));
                var chain = new List<int> { u }; chain.AddRange(inside); chain.Add(v);
                chains.Add(chain);
            }
            if (Mutation == Mutant.SplitPresent)
                for (int s = 0; s < chains.Count; s++) Split(pts, chains, segments, s, 0, 1, 2);
            Stage = "segment-fix"; StageCounter = 0;
            return new State { Pts = pts, Chains = chains, Segs = segments, Apex = apex, InputCount = input.Count };
        }

        /// <summary>Split sub-segments until every one is accepted (the milestone 1 loop). The split counter is shared with the facet stage.</summary>
        public static void Fix(State st)
        {
            var pts = st.Pts; var chains = st.Chains;
            // the two tetrahedralizations are built when a sub-segment first fails the Gabriel test and then kept: a split only appends a point (on a segment, so inside the
            // bounding box of the input: the far points do not change), and the point is inserted last into both. The second order is therefore the input points reversed, then the
            // Steiner points in the order of creation (the first version reversed all points, so a Steiner point came first; both are "another insertion order" for the tie-break).
            Dt3 dt = null, dtRev = null;
            long scanned = 0;
            var gcache = new Dictionary<(int, int), int>();   // sub-segment -> points tested so far (Gabriel up to there), or -1: not Gabriel
            for (;;)
            {
                Passes++;
                if (System.Diagnostics.Stopwatch.GetTimestamp() > Deadline) throw new DeadlineExceeded("segment recovery");
                bool split = false;
                for (int s = 0; s < chains.Count && !split; s++)
                    for (int k = 0; k + 1 < chains[s].Count && !split; k++)
                    {
                        if (Mutation == Mutant.SkipSplit) continue;
                        if ((++scanned & 255) == 0 && System.Diagnostics.Stopwatch.GetTimestamp() > Deadline) throw new DeadlineExceeded("segment recovery");
                        int u = chains[s][k], v = chains[s][k + 1];
                        long tg = System.Diagnostics.Stopwatch.GetTimestamp(); bool gab;
                        if (NoGabrielCache) gab = IsGabriel(pts, u, v);
                        else
                        {
                            var key = (u, v); gcache.TryGetValue(key, out int seen);   // 0 when absent
                            if (seen < 0) gab = false;
                            else { gab = StaleGabrielCache && seen > 0 ? true : IsGabriel(pts, u, v, seen); gcache[key] = gab ? pts.Count : -1; }
                        } GabrielTicks += System.Diagnostics.Stopwatch.GetTimestamp() - tg;
                        if (gab) continue;
                        if (!GabrielOnly)
                        {
                            Sync(ref dt, ref dtRev, pts, st.InputCount, false);
                            if (dt.IsEdge(u, v) && SingleOrder) continue;
                            if (dt.IsEdge(u, v))
                            {
                                // the second insertion order only matters when the first one has the edge (the test is "edge in both orders"), so it is built lazily
                                Sync(ref dt, ref dtRev, pts, st.InputCount, true);
                                if (dtRev.IsEdge(u, v)) continue;
                            }
                        }
                        if (Mutation == Mutant.AcceptNonDelaunay)
                        {
                            Sync(ref dt, ref dtRev, pts, st.InputCount, true);
                            if (Enumerable.Range(0, pts.Count).Any(w => dt.IsEdge(u, w) && dt.IsEdge(w, v))) continue;   // mutant: a path of two edges will do
                        }
                        { long t1 = System.Diagnostics.Stopwatch.GetTimestamp(); SplitSub(st, s, k); SplitTicks += System.Diagnostics.Stopwatch.GetTimestamp() - t1; }
                        split = true;
                    }
                if (!split) break;
            }
        }

        /// <summary>Bring the kept tetrahedralizations up to date with the points (a Steiner point is inserted last); built on first use.</summary>
        static void Sync(ref Dt3 dt, ref Dt3 dtRev, List<Pt> pts, int inputCount, bool needRev)
        {
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            if (dt == null) { dt = new Dt3(pts.Take(inputCount).ToList()); DtBuilds++; }
            while (dt.Points.Count - dt.FarCount < pts.Count) dt.Add(pts[dt.Points.Count - dt.FarCount]);
            if (needRev)
            {
                if (dtRev == null) { dtRev = new Dt3(pts.Take(inputCount).ToList(), Enumerable.Range(0, inputCount).Reverse().ToList()); DtBuilds++; }
                while (dtRev.Points.Count - dtRev.FarCount < pts.Count) dtRev.Add(pts[dtRev.Points.Count - dtRev.FarCount]);
            }
            DtTicks += System.Diagnostics.Stopwatch.GetTimestamp() - t0;
        }

        /// <summary>Split the sub-segment k of segment s (exact position by the shell rule), counting the split against the cap.</summary>
        public static void SplitSub(State st, int s, int k)
        {
            if (st.Splits >= Cap) throw new NotTerminated("recovery cap reached after " + Cap + " splits");
            var (sn, sd) = SiGaertner ? ChooseSplitSG(st, s, k) : ChooseSplit(st.Pts, st.Chains, s, k, st.Apex);
            Split(st.Pts, st.Chains, st.Segs, s, k, sn, sd);
            st.Splits++; LastSplits = st.Splits;
        }

        public static RecoveryResult Finish(State st)
        {
            if (Mutation == Mutant.MoveInput) st.Pts[0] = Pt.Lerp(st.Pts[0], Pt.Int(100, 100, 100), 1, 1000);
            return new RecoveryResult { Points = st.Pts, Chains = st.Chains, InputCount = st.InputCount };
        }

        /// <summary>Split positions by Si and Gartner, "3D boundary recovery by constrained Delaunay tetrahedralization" (WIAS preprint 1530, 2010),
        /// section 5.1, rules 1 to 3, without the local-feature-size condition; off: midpoint / shells.</summary>
        public static bool SiGaertner = Environment.GetEnvironmentVariable("G3_SPLIT") == "sg";
        static bool Acute(State st, int v)
        {
            if (v >= st.InputCount) return false;
            var others = new List<int>();
            foreach (var (a, b) in st.Segs) { if (a == v) others.Add(b); else if (b == v) others.Add(a); }
            for (int i = 0; i < others.Count; i++)
                for (int j = i + 1; j < others.Count; j++)
                {
                    var x = Vec(st.Pts[v], st.Pts[others[i]]); var y = Vec(st.Pts[v], st.Pts[others[j]]);
                    var dot = x.x * y.x + x.y * y.y + x.z * y.z;
                    var nx = x.x * x.x + x.y * x.y + x.z * x.z; var ny = y.x * y.x + y.y * y.y + y.z * y.z;
                    if (dot.Sign > 0 && 4 * dot * dot > nx * ny) return true;   // below 60 degrees
                }
            return false;
        }
        static double Dist(Pt a, Pt b) { double x = a.Fx - b.Fx, y = a.Fy - b.Fy, z = a.Fz - b.Fz; return Math.Sqrt(x * x + y * y + z * z); }
        static (BigInteger, BigInteger) ChooseSplitSG(State st, int s, int k)
        {
            int a = st.Chains[s][k], b = st.Chains[s][k + 1];
            Pt pa = st.Pts[a], pb = st.Pts[b];
            double len = Dist(pa, pb);
            // the reference point: of the points inside the diametric ball, the one with the largest circle through a and b
            int best = -1; double bestR = -1;
            double mx = 0.5 * (pa.Fx + pb.Fx), my = 0.5 * (pa.Fy + pb.Fy), mz = 0.5 * (pa.Fz + pb.Fz);
            for (int p = 0; p < st.Pts.Count; p++)
            {
                if (p == a || p == b) continue;
                Pt q = st.Pts[p];
                double dx = q.Fx - mx, dy = q.Fy - my, dz = q.Fz - mz;
                if (dx * dx + dy * dy + dz * dz > 0.25 * len * len) continue;
                double ux = pa.Fx - q.Fx, uy = pa.Fy - q.Fy, uz = pa.Fz - q.Fz, vx = pb.Fx - q.Fx, vy = pb.Fy - q.Fy, vz = pb.Fz - q.Fz;
                double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
                double cross = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                double R = cross > 0 ? Math.Sqrt(ux * ux + uy * uy + uz * uz) * Math.Sqrt(vx * vx + vy * vy + vz * vz) * len / (2 * cross) : double.MaxValue;
                if (R > bestR) { bestR = R; best = p; }
            }
            if (best < 0) return (1, 2);
            Pt r0 = st.Pts[best];
            double da = Dist(pa, r0), db = Dist(pb, r0);
            bool aa = Acute(st, a), ab = Acute(st, b);
            double t;                                     // from a
            if (aa == ab) t = da < 0.5 * len ? da / len : db < 0.5 * len ? 1 - db / len : 0.5;
            else
            {
                Pt i = aa ? pa : pb, j = aa ? pb : pa;
                double r = Dist(i, r0), u = r / len;      // rule 2: at distance r from the acute end
                var v = (x: i.Fx + u * (j.Fx - i.Fx), y: i.Fy + u * (j.Fy - i.Fy), z: i.Fz + u * (j.Fz - i.Fz));
                double vj = Math.Sqrt((v.x - j.Fx) * (v.x - j.Fx) + (v.y - j.Fy) * (v.y - j.Fy) + (v.z - j.Fz) * (v.z - j.Fz));
                double vp = Math.Sqrt((v.x - r0.Fx) * (v.x - r0.Fx) + (v.y - r0.Fy) * (v.y - r0.Fy) + (v.z - r0.Fz) * (v.z - r0.Fz));
                if (vj < vp) u = (vp < 0.5 * r ? r - vp : 0.5 * r) / len;   // rule 3 (|e_i v'| = r)
                t = aa ? u : 1 - u;
            }
            long n = double.IsFinite(t) ? (long)Math.Round(t * (1 << 20)) : 0;
            return n > 0 && n < (1 << 20) ? (n, 1 << 20) : (1, 2);
        }

        static readonly BigInteger Scale = BigInteger.Pow(2, 100);

        /// <summary>The split parameter t = num/den in (0, 1) along chain[s][k] to chain[s][k+1].</summary>
        static (BigInteger, BigInteger) ChooseSplit(List<Pt> pts, List<List<int>> chains, int s, int k, int[] apexCount)
        {
            int a = chains[s][k], b = chains[s][k + 1];
            bool aApex = a < apexCount.Length && apexCount[a] >= 2, bApex = b < apexCount.Length && apexCount[b] >= 2;
            if (Mutation == Mutant.NoShell || aApex == bApex) return (1, 2);
            int apex = aApex ? a : b, far = aApex ? b : a;
            // squared length as a rational, its square root to 2^-100 absolute, then t = 2^j / length measured from the apex
            var (dx, dy, dz) = Diff(pts[apex], pts[far], out BigInteger den);   // components over den (positive)
            BigInteger num2 = dx * dx + dy * dy + dz * dz, den2 = den * den;
            double len = Math.Sqrt((double)num2 / (double)den2);
            if (double.IsNaN(len) || double.IsInfinity(len) || len <= 0) return (1, 2);
            int j = (int)Math.Round(Math.Log2(len / 2));
            double r = Math.Pow(2, j);
            if (r <= 0.3 * len || r >= 0.75 * len) return (1, 2);
            BigInteger sqrtScaled = ISqrt(num2 * Scale * Scale / den2);   // length * 2^100
            // t = r / length = (2^j * 2^100) / sqrtScaled
            BigInteger tn = j >= 0 ? (BigInteger.One << j) * Scale : Scale / (BigInteger.One << -j);
            if (j < 0 && !(Scale % (BigInteger.One << -j)).IsZero) return (1, 2);
            BigInteger tNum = tn, tDen = sqrtScaled;
            if (tNum.Sign <= 0 || tNum >= tDen) return (1, 2);
            // the parameter is measured from the apex; the chain runs a to b
            return aApex ? (tNum, tDen) : (tDen - tNum, tDen);
        }
        static (BigInteger, BigInteger, BigInteger) Diff(Pt a, Pt b, out BigInteger den)
        {
            den = a.W * b.W;
            return (b.X * a.W - a.X * b.W, b.Y * a.W - a.Y * b.W, b.Z * a.W - a.Z * b.W);
        }
        static BigInteger ISqrt(BigInteger n)
        {
            if (n.Sign <= 0) return 0;
            BigInteger x = (BigInteger)Math.Sqrt((double)n), y;
            while (true) { y = (x + n / x) >> 1; if (BigInteger.Abs(y - x) <= 1) break; x = y; }
            while (x * x > n) x--;
            while ((x + 1) * (x + 1) <= n) x++;
            return x;
        }

        static int Cmp((BigInteger num, BigInteger den) a, (BigInteger num, BigInteger den) b)
        {
            return (a.num * b.den).CompareTo(b.num * a.den);
        }

        static void Split(List<Pt> pts, List<List<int>> chains, IList<(int u, int v)> segs, int s, int k, BigInteger num, BigInteger den)
        {
            Pt a = pts[chains[s][k]], b = pts[chains[s][k + 1]];
            Pt m = Pt.Lerp(a, b, num, den);
            if (Mutation == Mutant.WrongParam) m = new Pt(m.X * 1000 + m.W, m.Y * 1000, m.Z * 1000, m.W * 1000);   // off the segment by 1/1000 in x
            if (pts.Contains(m)) throw new InvalidPlc("split point coincides with an existing point");
            for (int t = 0; t < segs.Count; t++)
                if (t != s && Pt.StrictlyInsideSegment(pts[segs[t].u], pts[segs[t].v], m)) throw new InvalidPlc("split point lies on another segment");
            pts.Add(m);
            chains[s].Insert(k + 1, pts.Count - 1);
            if (Trace) Console.WriteLine("split seg " + s + " sub " + k + " (" + chains[s][k] + "," + chains[s][k + 2] + ") at t=" + num + "/" + den + " -> p" + (pts.Count - 1) + " " + m);
        }

        /// <summary>Exact test, integer input points (W = 1): do the two segments share any point other than a common endpoint? (crossing, touching an
        /// interior, or collinear overlap). Such a set is not a valid PLC and has no segment recovery.</summary>
        public static bool SegmentsConflict(IList<Pt> pts, (int u, int v) s1, (int u, int v) s2)
        {
            Pt a = pts[s1.u], b = pts[s1.v], c = pts[s2.u], d = pts[s2.v];
            if (!a.W.IsOne || !b.W.IsOne || !c.W.IsOne || !d.W.IsOne) throw new ArgumentException("integer points only");
            BigInteger[] u = { b.X - a.X, b.Y - a.Y, b.Z - a.Z }, v = { d.X - c.X, d.Y - c.Y, d.Z - c.Z }, w = { c.X - a.X, c.Y - a.Y, c.Z - a.Z };
            BigInteger[] n = Cross(u, v);
            BigInteger nn = Dot(n, n);
            int shared = (s1.u == s2.u || s1.u == s2.v ? 1 : 0) + (s1.v == s2.u || s1.v == s2.v ? 1 : 0);
            if (nn.IsZero)
            {
                // parallel: conflict only if collinear and overlapping beyond a shared endpoint
                if (!Cross(w, u).All(x => x.IsZero)) return false;
                BigInteger uu = Dot(u, u), t0 = Dot(w, u), t1 = t0 + Dot(v, u);   // c and d along a->b scaled by |u|^2
                BigInteger lo = BigInteger.Min(t0, t1), hi = BigInteger.Max(t0, t1);
                if (hi < 0 || lo > uu) return false;
                if (hi == 0 || lo == uu) return shared < 1 ? true : false;   // touching at one end: a conflict unless that end is a shared vertex
                return true;
            }
            if (!Dot(w, n).IsZero) return false;                // skew
            // a + t u = c + s v  =>  t = ((c-a) x v).n / n.n, s = ((c-a) x u).n / n.n
            BigInteger tN = Dot(Cross(w, v), n), sN = Dot(Cross(w, u), n);
            if (tN.Sign < 0 || tN > nn || sN.Sign < 0 || sN > nn) return false;   // the lines meet outside a segment
            bool tEnd = tN.IsZero || tN == nn, sEnd = sN.IsZero || sN == nn;
            return !(tEnd && sEnd && shared >= 1);              // meeting at endpoints of both is fine only when they are the same vertex
        }
        static BigInteger[] Cross(BigInteger[] a, BigInteger[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }
        static BigInteger Dot(BigInteger[] a, BigInteger[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

        /// <summary>True if two segments share an input vertex and meet there at an angle below 60 degrees (exact: cos^2 &gt; 1/4 with a positive dot product).
        /// Shewchuk 2002: small input angles are what makes midpoint splitting run forever; protecting spheres or shells are the cure (step 2).</summary>
        public static bool HasAcutePair(IList<Pt> pts, IList<(int u, int v)> segs)
        {
            for (int i = 0; i < segs.Count; i++)
                for (int j = i + 1; j < segs.Count; j++)
                {
                    var (a, b) = segs[i]; var (c, d) = segs[j];
                    int apex = -1, p = -1, q = -1;
                    if (a == c) { apex = a; p = b; q = d; } else if (a == d) { apex = a; p = b; q = c; }
                    else if (b == c) { apex = b; p = a; q = d; } else if (b == d) { apex = b; p = a; q = c; }
                    if (apex < 0) continue;
                    var dir1 = Vec(pts[apex], pts[p]); var dir2 = Vec(pts[apex], pts[q]);
                    var dot = dir1.x * dir2.x + dir1.y * dir2.y + dir1.z * dir2.z;
                    var n1 = dir1.x * dir1.x + dir1.y * dir1.y + dir1.z * dir1.z; var n2 = dir2.x * dir2.x + dir2.y * dir2.y + dir2.z * dir2.z;
                    if (dot.Sign > 0 && 4 * dot * dot > n1 * n2) return true;
                }
            return false;
        }
        static (BigInteger x, BigInteger y, BigInteger z) Vec(Pt a, Pt b)
        {
            return (b.X * a.W - a.X * b.W, b.Y * a.W - a.Y * b.W, b.Z * a.W - a.Z * b.W);   // common positive factor a.W * b.W cancels in the sign tests above
        }

        /// <summary>The checks of milestone 1; returns the failures (empty = all hold).</summary>
        public static List<string> Verify(IList<Pt> input, IList<(int u, int v)> segs, RecoveryResult r)
        {
            var bad = new List<string>();
            for (int i = 0; i < input.Count; i++) if (!r.Points[i].Equals(input[i])) bad.Add("input vertex " + i + " moved");
            for (int s = 0; s < segs.Count; s++)
            {
                var c = r.Chains[s];
                var a = r.Points[segs[s].u]; var b = r.Points[segs[s].v];
                if (c[0] != segs[s].u || c[c.Count - 1] != segs[s].v) bad.Add("segment " + s + ": chain does not run from u to v");
                (BigInteger num, BigInteger den) last = (-1, 1);
                for (int k = 1; k + 1 < c.Count; k++)
                {
                    var p = r.Points[c[k]];
                    if (!Pt.StrictlyInsideSegment(a, b, p)) { bad.Add("segment " + s + ": chain point " + k + " is not exactly on the segment"); continue; }
                    var t = Pt.Param(a, b, p);
                    if (Cmp(t, last) <= 0) bad.Add("segment " + s + ": chain not strictly increasing");
                    last = t;
                }
            }
            // every sub-segment is an edge of the tetrahedralization of the final points, built in two insertion orders (ties resolved differently)
            {
                var d1 = new Dt3(r.Points);
                // the second order is the one of `Fix`: the input points reversed, then the Steiner points in the order of creation
                var d2 = SingleOrder ? d1 : new Dt3(r.Points, Enumerable.Range(0, r.InputCount).Reverse().Concat(Enumerable.Range(r.InputCount, r.Points.Count - r.InputCount)).ToList());
                for (int s = 0; s < segs.Count; s++)
                    for (int k = 0; k + 1 < r.Chains[s].Count; k++)
                    {
                        int u = r.Chains[s][k], v = r.Chains[s][k + 1];
                        bool both = d1.IsEdge(u, v) && d2.IsEdge(u, v);
                        if (!both) bad.Add("segment " + s + ": sub-segment " + k + " is not an edge of the tetrahedralization in both insertion orders" + (IsGabriel(r.Points, u, v) ? " although it is a Gabriel edge (the theorem says it must be: a Dt3 defect)" : ""));
                    }
            }
            return bad;
        }
    }
}
