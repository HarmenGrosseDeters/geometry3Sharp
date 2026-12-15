using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace TetCdtReference
{
    public enum Mutant { None, SkipSplit, WrongParam, AcceptNonDelaunay, MoveInput, SplitPresent }

    public sealed class InvalidPlc : Exception { public InvalidPlc(string m) : base(m) { } }
    /// <summary>The split loop did not finish within the cap: the known failure of midpoint splitting when two segments meet at an acute angle at an input vertex.</summary>
    public sealed class NotTerminated : Exception { public NotTerminated(string m) : base(m) { } }

    public sealed class RecoveryResult
    {
        public List<Pt> Points;            // the input points first, then the Steiner points
        public List<List<int>> Chains;     // per input segment the vertex chain from u to v
        public int Steiner { get { return Points.Count - InputCount; } }
        public int InputCount;
    }

    /// <summary>Segment recovery of the reference CDT (milestone 1): every input segment is cut at the input points that lie strictly inside it,
    /// then every sub-segment that is not an edge of the Delaunay tetrahedralization of the current points is split at its exact midpoint,
    /// until all are edges (or a cap is reached). Reference only: it makes no claim about the number of Steiner points or about termination
    /// on arbitrary input (the cap reports failure). The paper's rules for the split position (Si and Gärtner) are step 2 and not read yet.</summary>
    public static class Recovery
    {
        public static Mutant Mutation = Mutant.None;
        /// <summary>A sub-segment is accepted when it is a Gabriel edge (no other point in or on its closed diametral ball: an edge of every Delaunay
        /// tetrahedralization, whatever the tie rule) or, for ties on the ball, when it is an edge of the tetrahedralization built in two insertion orders
        /// (a necessary, not a sufficient condition for strong Delaunay; the checks say so).</summary>
        public static bool Accepted(IList<Pt> pts, Dt3 dt, Dt3 dtRev, int u, int v)
        {
            return IsGabriel(pts, u, v) || (dt.IsEdge(u, v) && dtRev.IsEdge(u, v));
        }

        /// <summary>Exact: no other point p with (p-u).(p-v) &lt;= 0, which is the closed diametral ball of u, v.</summary>
        public static bool IsGabriel(IList<Pt> pts, int u, int v)
        {
            for (int p = 0; p < pts.Count; p++)
            {
                if (p == u || p == v) continue;
                var a = Vec(pts[p], pts[u]); var b = Vec(pts[p], pts[v]);   // each scaled by the positive factor w_p * w_other: signs are unaffected
                var dot = a.x * b.x + a.y * b.y + a.z * b.z;
                if (dot.Sign <= 0) return false;
            }
            return true;
        }

        public static int Cap = 40;   // split rounds; reference cases need a handful, an acute pair never finishes

        public static RecoveryResult Run(IList<Pt> input, IList<(int u, int v)> segments)
        {
            var pts = input.ToList();
            var chains = new List<List<int>>();
            foreach (var (u, v) in segments)
            {
                var inside = Enumerable.Range(0, input.Count).Where(i => Pt.StrictlyInsideSegment(pts[u], pts[v], pts[i])).ToList();
                inside.Sort((i, j) => Cmp(Pt.Param(pts[u], pts[v], pts[i]), Pt.Param(pts[u], pts[v], pts[j])));
                var chain = new List<int> { u }; chain.AddRange(inside); chain.Add(v);
                chains.Add(chain);
            }
            if (Mutation == Mutant.SplitPresent)
                for (int s = 0; s < chains.Count; s++) Split(pts, chains, segments, s, 0, 1, 2);
            for (int iter = 0; iter < Cap; iter++)
            {
                var dt = new Dt3(pts);
                var dtRev = new Dt3(pts, Enumerable.Range(0, pts.Count).Reverse().ToList());
                bool split = false;
                for (int s = 0; s < chains.Count && !split; s++)
                    for (int k = 0; k + 1 < chains[s].Count && !split; k++)
                    {
                        if (Mutation == Mutant.SkipSplit) continue;
                        if (Accepted(pts, dt, dtRev, chains[s][k], chains[s][k + 1])) continue;
                        if (Mutation == Mutant.AcceptNonDelaunay && Enumerable.Range(0, pts.Count).Any(w => dt.IsEdge(chains[s][k], w) && dt.IsEdge(w, chains[s][k + 1]))) continue;   // mutant: a path of two edges will do
                        Split(pts, chains, segments, s, k, 1, 2);
                        split = true;
                    }
                if (!split) break;
                if (iter >= Cap - 1) throw new NotTerminated("recovery cap reached");
            }
            if (Mutation == Mutant.MoveInput) pts[0] = Pt.Lerp(pts[0], Pt.Int(100, 100, 100), 1, 1000);
            return new RecoveryResult { Points = pts, Chains = chains, InputCount = input.Count };
        }

        static int Cmp((BigInteger num, BigInteger den) a, (BigInteger num, BigInteger den) b)
        {
            return (a.num * b.den).CompareTo(b.num * a.den);
        }

        static void Split(List<Pt> pts, List<List<int>> chains, IList<(int u, int v)> segs, int s, int k, int num, int den)
        {
            Pt a = pts[chains[s][k]], b = pts[chains[s][k + 1]];
            Pt m = Pt.Lerp(a, b, num, den);
            if (Mutation == Mutant.WrongParam) m = new Pt(m.X * 1000 + m.W, m.Y * 1000, m.Z * 1000, m.W * 1000);   // off the segment by 1/1000 in x
            if (pts.Contains(m)) throw new InvalidPlc("split point coincides with an existing point");
            for (int t = 0; t < segs.Count; t++)
                if (t != s && Pt.StrictlyInsideSegment(pts[segs[t].u], pts[segs[t].v], m)) throw new InvalidPlc("split point lies on another segment");
            pts.Add(m);
            chains[s].Insert(k + 1, pts.Count - 1);
        }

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
                var d2 = new Dt3(r.Points, Enumerable.Range(0, r.Points.Count).Reverse().ToList());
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
