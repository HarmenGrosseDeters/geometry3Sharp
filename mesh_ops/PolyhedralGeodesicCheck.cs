// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> The part of a mesh a second attempt works on (the components of the sources), in the unit scale of <see cref="PolyhedralGeodesicDistance"/>. </summary>
    internal sealed class PolyhedralGeodesicFrame
    {
        internal DMesh3 Mesh;
        internal double[] X, Y, Z;          // per vertex: exact (a translation and a power of two)
        internal bool[] Turns;              // per vertex: a shortest path may bend here (or it is not known that it can not)
        internal bool[] Touching;           // per vertex: several fans of triangles meet there (null: nowhere)
        internal bool[] InPart;             // per vertex: in a component of a source
        internal int[] EdgeA, EdgeB;        // per edge, -1 outside the part
        internal int[] Opposite, Triangle;  // per edge side (2 e + k): the third vertex and the triangle, -1 on a boundary
        internal int[] Side;                // per edge side and end (4 e + 2 k + end): the other edge of that triangle at that end

        internal PolyhedralGeodesicFrame(DMesh3 mesh, double[] x, double[] y, double[] z, bool[] turns, int[] sources, bool[] touching = null)
        {
            Mesh = mesh; X = x; Y = y; Z = z; Turns = turns; Touching = touching;
            InPart = new bool[mesh.MaxVertexID];
            var stack = new Stack<int>();
            foreach (int s in sources) if (!InPart[s]) { InPart[s] = true; stack.Push(s); }
            while (stack.Count > 0) { int v = stack.Pop(); foreach (int n in mesh.VtxVerticesItr(v)) if (!InPart[n]) { InPart[n] = true; stack.Push(n); } }
            int ne = mesh.MaxEdgeID;
            EdgeA = new int[ne]; EdgeB = new int[ne]; Opposite = new int[2 * ne]; Triangle = new int[2 * ne]; Side = new int[4 * ne];
            for (int i = 0; i < ne; ++i) EdgeA[i] = EdgeB[i] = -1;
            for (int i = 0; i < 2 * ne; ++i) Opposite[i] = Triangle[i] = -1;
            for (int i = 0; i < 4 * ne; ++i) Side[i] = -1;
            foreach (int e in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e), et = mesh.GetEdgeT(e);
                if (!InPart[ev.a]) continue;
                EdgeA[e] = ev.a; EdgeB[e] = ev.b;
                for (int k = 0; k < 2; ++k) {
                    int t = k == 0 ? et.a : et.b;
                    if (t < 0) continue;
                    Index3i tv = mesh.GetTriangle(t), te = mesh.GetTriEdges(t);
                    Triangle[2 * e + k] = t;
                    for (int j = 0; j < 3; ++j) {
                        if (tv[j] != ev.a && tv[j] != ev.b) Opposite[2 * e + k] = tv[j];
                        if (te[j] == e) continue;
                        Index2i o = mesh.GetEdgeV(te[j]);
                        Side[4 * e + 2 * k + (o.a == ev.a || o.b == ev.a ? 0 : 1)] = te[j];
                    }
                }
            }
        }
    }

    /// <summary>
    /// Proves geodesic distances on a triangle mesh, whoever computed them (#3387; docs/internal/design/GEODESICS_PROOFS.md A.13). The candidate is a function f on the edges: intervals, each
    /// with f(x) = D + |(x, 0) - (S, -H)|, x the arc length along the edge. It may be wrong in any way; the two bounds hold all the same:
    /// <para>Lower bound. Some shortest path meets each triangle in at most one segment. If f(x) - f(y) &lt;= |x - y| + w_T for all points x, y on different edges
    /// of each triangle T, then the distance of v is at least f(v) - slack, with slack = the sum of w_T, of the spread of the values f has at a vertex
    /// on its different edges, and the largest value at a source. (Jumps between neighbouring intervals of an edge need no term: both values count in w_T.)</para>
    /// <para>Upper bound. The length of a path on the surface to a source, given by points on edges.</para>
    /// Every number that enters a bound is an interval with outward rounding (<see cref="ExactInterval"/>): plain double arithmetic only chooses where to look.
    /// </summary>
    internal sealed class PolyhedralGeodesicCheck
    {
        readonly PolyhedralGeodesicFrame frame;
        readonly double extent;
        // the candidate: the intervals of the edge e are Offset[e] .. Offset[e + 1] - 1; interval i covers [A[i], B[i]] in [0, L[e]] (the first from 0, the last to L[e])
        internal int[] Offset; internal double[] A, B, S, H, D; internal sbyte[] From;
        internal double[] L;                        // per edge: its length, rounded: a point x of the candidate is the point x / L[e] of the way along the edge
        ExactInterval[] ratio;                      // per edge: true length / L

        /// <summary> per vertex: a number the distance is not below, and one it is not above (+infinity: no path found) </summary>
        internal double[] Lower, Upper;
        internal int[] Source;                      // per vertex: the source at the end of its path
        internal double Slack { get; private set; }
        internal double LargestTriangleSlack { get; private set; }
        internal long Work { get; private set; }
        internal bool Bounded { get; private set; }  // the last Run set Lower and Upper for every vertex

        internal const double JunkWidth = 1e-9;     // of the edge: narrower intervals of a candidate are left out, their neighbours take their place

        internal PolyhedralGeodesicCheck(PolyhedralGeodesicFrame frame, double extent) { this.frame = frame; this.extent = extent; }

        static ExactInterval Of(double x) => ExactInterval.Of(x);
        static ExactInterval Hyp(ExactInterval a, ExactInterval b) => ExactInterval.Sqrt(ExactInterval.Square(a) + ExactInterval.Square(b));
        static bool Finite(double x) => Math.Abs(x) < 1e100;

        /// <summary> takes the intervals of a finished run; false if an edge has none </summary>
        internal bool Take(PolyhedralGeodesicMmp mmp)
        {
            int ne = frame.EdgeA.Length;
            Offset = new int[ne + 1]; L = new double[ne];
            var a = new List<double>(); var b = new List<double>(); var s = new List<double>(); var h = new List<double>(); var d = new List<double>(); var from = new List<sbyte>();
            for (int e = 0; e < ne; ++e) {
                Offset[e] = a.Count;
                if (frame.EdgeA[e] < 0) continue;
                L[e] = mmp.Length[e].Hi;
                for (int i = mmp.First[e]; i >= 0; i = mmp.Items[i].Next) {
                    ref PolyhedralGeodesicMmp.Interval w = ref mmp.Items[i];
                    double end = w.Next >= 0 ? mmp.Items[w.Next].Start.Hi : L[e];
                    if (w.Empty || !(end - w.Start.Hi > JunkWidth * L[e])) continue;
                    a.Add(w.Start.Hi); b.Add(end); s.Add(w.X.Hi); h.Add(Math.Abs(w.Y.Hi)); d.Add(w.D.Hi); from.Add(w.From);
                }
                if (a.Count == Offset[e]) return false;
            }
            Offset[ne] = a.Count;
            A = a.ToArray(); B = b.ToArray(); S = s.ToArray(); H = h.ToArray(); D = d.ToArray(); From = from.ToArray();
            for (int e = 0; e < ne; ++e) {
                int lo = Offset[e], hi = Offset[e + 1];
                if (lo == hi) continue;
                A[lo] = 0; B[hi - 1] = L[e];
                for (int i = lo; i + 1 < hi; ++i)
                    if (B[i] != A[i + 1]) { double x = Value(i, A[i + 1]) <= Value(i + 1, A[i + 1]) ? A[i + 1] : B[i]; B[i] = A[i + 1] = x; }
            }
            return true;
        }

        double Value(int i, double x) { double dx = x - S[i]; return D[i] + Math.Sqrt(dx * dx + H[i] * H[i]); }
        ExactInterval ValueAt(int e, int i, double x) => Of(D[i]) + Hyp(Of(x) * ratio[e] - Of(S[i]), Of(H[i]));

        /// <summary> computes Lower and Upper; false: the candidate does not cover the edges with finite numbers, the work limit is passed, or cancelled </summary>
        internal bool Run(int[] sources, long maxWork, Func<bool> cancel)
        {
            int ne = frame.EdgeA.Length, nv = frame.X.Length;
            Bounded = false; Work = 0; Slack = double.PositiveInfinity; LargestTriangleSlack = 0;
            Lower = new double[nv]; Upper = new double[nv]; Source = new int[nv];
            for (int v = 0; v < nv; ++v) { Lower[v] = double.PositiveInfinity; Upper[v] = double.PositiveInfinity; Source[v] = -1; }
            ratio = new ExactInterval[ne];
            var highest = new double[nv];
            for (int v = 0; v < nv; ++v) highest[v] = double.NegativeInfinity;
            double slack = 0;
            for (int e = 0; e < ne; ++e) {
                if (frame.EdgeA[e] < 0) continue;
                int lo = Offset[e], hi = Offset[e + 1];
                if (hi <= lo || !(L[e] > 0) || !Finite(L[e]) || A[lo] != 0 || B[hi - 1] != L[e]) return false;
                for (int i = lo; i < hi; ++i)
                    if (!Finite(S[i]) || !Finite(D[i]) || !(H[i] >= 0) || !Finite(H[i]) || !(A[i] <= B[i]) || (i + 1 < hi && B[i] != A[i + 1])) return false;
                int va = frame.EdgeA[e], vb = frame.EdgeB[e];
                ratio[e] = EdgeLength(va, vb) / Of(L[e]);
                ExactInterval fa = ValueAt(e, lo, 0), fb = ValueAt(e, hi - 1, L[e]);
                Lower[va] = Math.Min(Lower[va], fa.Lo); highest[va] = Math.Max(highest[va], fa.Hi);
                Lower[vb] = Math.Min(Lower[vb], fb.Lo); highest[vb] = Math.Max(highest[vb], fb.Hi);
            }
            double atSource = 0;
            foreach (int s in sources) {
                if (highest[s] > atSource) atSource = highest[s];
                if (double.IsPositiveInfinity(Lower[s])) Lower[s] = 0;          // (a source without edges)
            }
            slack = ExactInterval.Up(slack + atSource);
            for (int v = 0; v < nv; ++v) if (highest[v] > Lower[v]) slack = ExactInterval.Up(slack + ExactInterval.Up(highest[v] - Lower[v]));

            int count = 0;
            foreach (int t in frame.Mesh.TriangleIndices()) {
                Index3i tv = frame.Mesh.GetTriangle(t);
                if (!frame.InPart[tv.a]) continue;
                if ((++count & 255) == 0 && cancel != null && cancel()) return false;
                double w = TriangleSlack(t, tv, frame.Mesh.GetTriEdges(t));
                if (!(w <= 1e-3 * extent)) return false;                // (the bounds would be useless; also NaN)
                if (w > LargestTriangleSlack) LargestTriangleSlack = w;
                slack = ExactInterval.Up(slack + w);
                if (Work > maxWork) return false;
            }
            Slack = slack;
            if (!(slack <= 1e-3 * extent)) return false;
            // the paths, near vertices first: most later ones end at a vertex that has one
            var order = new List<int>();
            for (int v = 0; v < nv; ++v) if (frame.InPart[v] && Lower[v] < double.PositiveInfinity) order.Add(v);
            value = new double[nv]; rank = new int[nv]; full = new bool[nv];
            for (int v = 0; v < nv; ++v) { value[v] = Lower[v]; rank[v] = int.MaxValue; }
            order.Sort((p, q) => { int c = value[p].CompareTo(value[q]); return c != 0 ? c : p.CompareTo(q); });
            foreach (int s in sources) { Upper[s] = 0; Source[s] = s; value[s] = 0; rank[s] = 0; }
            tracer = new int[frame.Mesh.MaxTriangleID];
            count = 0; long work = Work;
            foreach (int v in order) {
                if ((++count & 255) == 0 && cancel != null && cancel()) return false;
                if (Upper[v] < double.PositiveInfinity) continue;
                Trace(v, ref work);
                if (Upper[v] < double.PositiveInfinity) rank[v] = count;
                Work = work;
                if (Work > maxWork) return false;
            }
            for (int v = 0; v < nv; ++v) if (Lower[v] < double.PositiveInfinity) Lower[v] = Math.Max(0, ExactInterval.Down(Lower[v] - slack));
            return Bounded = true;
        }

        void Difference(int a, int b, out ExactInterval x, out ExactInterval y, out ExactInterval z)
        {
            x = Of(frame.X[b]) - Of(frame.X[a]); y = Of(frame.Y[b]) - Of(frame.Y[a]); z = Of(frame.Z[b]) - Of(frame.Z[a]);
        }
        ExactInterval EdgeLength(int a, int b)
        {
            Difference(a, b, out ExactInterval x, out ExactInterval y, out ExactInterval z);
            return ExactInterval.Sqrt(ExactInterval.Square(x) + ExactInterval.Square(y) + ExactInterval.Square(z));
        }

        // ------------------------------------------------------------------ the lower bound: one triangle

        // an interval of one edge of the triangle, seen from the corner it is measured from: u = the distance from that corner
        struct Piece
        {
            public ExactInterval U0, U1, S, F0, F1;     // U0 <= U1; F0, F1: the values there
            public double H, D, Top;                    // Top: not below any value on the piece
            // seen along the other edge at the corner (Py, E0y, E1y >= 0: distances from its line): the origin's image behind this edge, and both ends
            public ExactInterval Px, Py, E0x, E0y, E1x, E1y;
            public ExactInterval K0, C0, K1, C1;        // u K0 - C0 < 0: from u the shortest way over this edge's line crosses it before this piece; u K1 - C1 > 0: behind it
        }
        Piece[] first = new Piece[16], second = new Piece[16];

        int Load(int e, int corner, ref Piece[] p, ExactInterval cos, ExactInterval sin)
        {
            int lo = Offset[e], n = Offset[e + 1] - lo; bool flip = frame.EdgeA[e] != corner;
            if (p.Length < n) p = new Piece[2 * n];
            ExactInterval len = Of(L[e]) * ratio[e];
            for (int k = 0; k < n; ++k) {
                int i = flip ? lo + n - 1 - k : lo + k;
                ref Piece q = ref p[k];
                ExactInterval a = Of(A[i]) * ratio[e], b = Of(B[i]) * ratio[e], fa = Of(D[i]) + Hyp(a - Of(S[i]), Of(H[i])), fb = Of(D[i]) + Hyp(b - Of(S[i]), Of(H[i]));
                if (flip) { q.U0 = B[i] == L[e] ? Of(0) : len - b; q.U1 = len - a; q.S = len - Of(S[i]); q.F0 = fb; q.F1 = fa; } else { q.U0 = A[i] == 0 ? Of(0) : a; q.U1 = b; q.S = Of(S[i]); q.F0 = fa; q.F1 = fb; }
                q.H = H[i]; q.D = D[i]; q.Top = Math.Max(fa.Hi, fb.Hi);       // (the function is convex)
                q.Px = q.S * cos - Of(q.H) * sin; ExactInterval py = q.S * sin + Of(q.H) * cos;
                q.Py = py.Lo >= 0 ? py : py.Hi <= 0 ? -py : new ExactInterval(0, Math.Max(-py.Lo, py.Hi));
                ExactInterval h = Of(q.H), hc = h * cos;
                q.E0x = q.U0 * cos; q.E0y = NotNegative(q.U0 * sin); q.E1x = q.U1 * cos; q.E1y = NotNegative(q.U1 * sin);
                q.K0 = (q.S - q.U0) * sin + hc; q.C0 = q.U0 * h; q.K1 = (q.S - q.U1) * sin + hc; q.C1 = q.U1 * h;
            }
            return n;
        }

        static ExactInterval NotNegative(ExactInterval a) => a.Lo >= 0 ? a : new ExactInterval(0, a.Hi);

        // not below the largest f(x) - f(y) - |x - y| for x, y on different edges of the triangle (0 if that is negative)
        double TriangleSlack(int t, Index3i tv, Index3i te)
        {
            double w = 4e-15 * extent;                      // (from the start: no pair is worth a look for less, and a path crosses each triangle once)
            for (int k = 0; k < 3; ++k) {
                int c = tv[k], p = tv[(k + 1) % 3], q = tv[(k + 2) % 3], ep = -1, eq = -1;
                for (int j = 0; j < 3; ++j) { int a = frame.EdgeA[te[j]], b = frame.EdgeB[te[j]]; if (a != c && b != c) continue; if (a == p || b == p) ep = te[j]; else eq = te[j]; }
                if (ep < 0 || eq < 0) return double.PositiveInfinity;
                Difference(c, p, out ExactInterval ux, out ExactInterval uy, out ExactInterval uz);
                Difference(c, q, out ExactInterval wx, out ExactInterval wy, out ExactInterval wz);
                ExactInterval len = Of(L[ep]) * ratio[ep] * (Of(L[eq]) * ratio[eq]);
                ExactInterval cos = (ux * wx + uy * wy + uz * wz) / len;
                ExactInterval sin = Hyp(ExactInterval.Sqrt(ExactInterval.Square(uy * wz - uz * wy) + ExactInterval.Square(uz * wx - ux * wz)), ux * wy - uy * wx) / len;
                int n = Load(ep, c, ref first, cos, sin), m = Load(eq, c, ref second, cos, sin);
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < m; ++j) { PairSlack(first[i], second[j], ref w); PairSlack(second[j], first[i], ref w); }
                Work += (long)n * m;
            }
            return w;
        }

        // m <= |(x, y)| for sure, for x, y >= 0. By squares: one rounding on the left, four on the right, each of at most 2^-53 of its result, are below the factor 1 - 2^-50
        static bool Within(double m, double x, double y) => m <= 0 || (m > 1e-100 && m * m <= (x * x + y * y) * (1 - 8.9e-16));
        static double Apart(in ExactInterval a, in ExactInterval b) => Math.Max(0, Math.Max(ExactInterval.Down(a.Lo - b.Hi), ExactInterval.Down(b.Lo - a.Hi)));

        // Raises w to a number not below the largest f_i(x) - min over y in j of (f_j(y) + |x - y|), x in i. The minimum over the whole line of j is at y0 and has the value
        // D_j + |x - P|, P the image of j's origin on the far side of its line. The expression in y is convex: where y0 is before (behind) the piece, the minimum over the piece is at its end.
        static void PairSlack(in Piece i, in Piece j, ref double w)
        {
            // far apart: no value of i is above the lowest that comes from the origin of j by more than w: top - D_j - w <= |(gap, py)|, squared
            double more = ExactInterval.Up(ExactInterval.Up(i.Top - j.D) - w);
            if (more <= 0) return;
            double gap = Math.Max(0, Math.Max(ExactInterval.Down(j.Px.Lo - i.U1.Hi), ExactInterval.Down(i.U0.Lo - j.Px.Hi))), py = Math.Max(0, j.Py.Lo);
            if (Within(more, gap, py)) return;
            // the bound from the whole line of j: right in every case (the minimum over the line is never above that over the piece), and enough for most pairs, eg of one origin
            if (Settled(i, j.Px, j.Py, j.D, w)) return;
            // y0 (H + u sin) = u (S sin + H cos), so y0 < a is u ((S - a) sin + H cos) - a H < 0, linear in u
            ExactInterval lo = i.U0, hi = i.U1;                             // the part of i not yet covered
            for (int end = 0; end < 2; ++end) {
                ExactInterval k = end == 0 ? j.K0 : -j.K1, k0 = end == 0 ? j.C0 : -j.C1;     // before the first end: u k - k0 < 0; behind the last: u k - k0 > 0, both signs turned
                // k < 0 alone decides it for the whole of i before the first end (u, a, H >= 0), and behind the last one where H = 0. At the corner u = 0 with H = 0 every y between
                // 0 and S gives the minimum over the line: all of them are before the first end, or the last end is one of them or is before them, so the end is right there too
                bool all = k.Hi < 0 && (end == 0 || j.H == 0), at0 = all || (lo * k - k0).Hi < 0, at1 = all || (hi * k - k0).Hi < 0;
                if (!at0 && !at1) continue;
                ExactInterval f = end == 0 ? j.F0 : j.F1, x = end == 0 ? j.E0x : j.E1x, y = end == 0 ? j.E0y : j.E1y;
                if (at0 && at1) {
                    if (!Settled(i, x, y, f.Lo, w)) Largest(lo, hi, i, x, y, Of(i.D) - f, ref w);
                    return;
                }
                ExactInterval root = k0 / k;
                double back = 1e-15 * hi.Hi + (root.Hi - root.Lo), inside = 4e-16 * hi.Hi;
                double cut = at0 ? Math.Min(root.Lo, hi.Lo) - back - inside : Math.Max(root.Hi, lo.Hi) + back + inside;     // (only a guess: the sign at the cut is checked)
                if (!(cut > lo.Hi && cut < hi.Lo) || !((Of(cut) * k - k0).Hi < 0)) continue;
                if (at0) { Largest(lo, Of(cut), i, x, y, Of(i.D) - f, ref w); lo = Of(cut); } else { Largest(Of(cut), hi, i, x, y, Of(i.D) - f, ref w); hi = Of(cut); }
            }
            Largest(lo, hi, i, j.Px, j.Py, Of(i.D) - Of(j.D), ref w);
        }

        // whether f_i(u) - d - |(u, 0) - (x, y)| <= w on the whole piece i, by the rule of Largest with squares instead of roots; false: not decided
        static bool Settled(in Piece i, in ExactInterval x, in ExactInterval y, double d, double w)
        {
            if (!Within(ExactInterval.Up(ExactInterval.Up(i.F0.Hi - d) - w), Apart(i.U0, x), y.Lo) || !Within(ExactInterval.Up(ExactInterval.Up(i.F1.Hi - d) - w), Apart(i.U1, x), y.Lo)) return false;
            if (!(i.H > y.Lo)) return true;
            double room = ExactInterval.Down(w - ExactInterval.Up(i.D - d)), sx = Math.Max(ExactInterval.Up(i.S.Hi - x.Lo), ExactInterval.Up(x.Hi - i.S.Lo)), sy = Math.Max(ExactInterval.Up(i.H - y.Lo), ExactInterval.Up(y.Hi - i.H));
            if (room > 1e-100 && (sx * sx + sy * sy) * (1 + 8.9e-16) <= room * room) return true;
            ExactInterval h = Of(i.H);
            return (h * (x - i.U0) - y * (i.S - i.U0)).Hi < 0 || (h * (x - i.U1) - y * (i.S - i.U1)).Lo > 0;
        }

        // Raises w to a number not below the largest c + |(u, 0) - (S, H)| - |(u, 0) - (x, y)|, u in [l, r]. The difference of the two distances has at most one inner maximum: where
        // the line through both points meets the axis, and only if (x, y) is the nearer one; its value there is the distance of the two points, which it never exceeds.
        static void Largest(ExactInterval l, ExactInterval r, in Piece i, ExactInterval x, ExactInterval y, ExactInterval c, ref double w)
        {
            ExactInterval h = Of(i.H);
            ExactInterval atL = c + Hyp(l - i.S, h) - Hyp(l - x, y), atR = c + Hyp(r - i.S, h) - Hyp(r - x, y);
            if (atL.Hi > w) w = atL.Hi;
            if (atR.Hi > w) w = atR.Hi;
            if (!(i.H > y.Lo)) return;
            if ((h * (x - l) - y * (i.S - l)).Hi < 0 || (h * (x - r) - y * (i.S - r)).Lo > 0) return;
            ExactInterval most = c + Hyp(i.S - x, h - y);
            // (both points close to the axis: the condition above is lost in rounding. Moving them onto it changes the distances by at most H and y, and there the difference is monotone)
            double flat = (Of(Math.Max(atL.Hi, atR.Hi)) + h + y).Hi;
            // (a short piece: each distance changes by at most the length moved)
            double near = (Of(Math.Min(atL.Hi, atR.Hi)) + Of(2) * (r - l)).Hi;
            double top = Math.Min(most.Hi, Math.Min(flat, near));
            if (!(top <= w)) w = double.IsNaN(top) ? double.PositiveInfinity : top;
        }

        // ------------------------------------------------------------------ the upper bound: a path

        int[] tracer; int round;

        // a point of a path: a vertex, or the point at / L of an edge
        void Position(int vertex, int e, double at, out ExactInterval x, out ExactInterval y, out ExactInterval z)
        {
            if (vertex >= 0) { x = Of(frame.X[vertex]); y = Of(frame.Y[vertex]); z = Of(frame.Z[vertex]); return; }
            int a = frame.EdgeA[e];
            ExactInterval t = Of(at) / Of(L[e]);
            Difference(a, frame.EdgeB[e], out ExactInterval dx, out ExactInterval dy, out ExactInterval dz);
            x = Of(frame.X[a]) + t * dx; y = Of(frame.Y[a]) + t * dy; z = Of(frame.Z[a]) + t * dz;
        }

        /// <summary> a point of a path: Vertex, or the point At of Edge; Triangle: the one the way to it lies in, -1 for a way along the edge of the point before </summary>
        internal struct Step { public double Value, At, F; public int Edge, Vertex, Triangle, Index; }

        const double Close = 1e-13;     // of the extent: values this close together are equal for Walk
        // f at the vertices, and the order in which they got their paths: each ends at a vertex that had one before
        double[] value; int[] rank;
        bool[] full;                    // per vertex: its path was found by the walk that looks at every interval (Walk, all)

        // the triangles a path has crossed: marks in an array for the many paths of Run, a set for a single one
        struct Crossed
        {
            public int[] Marks; public int Mark; public HashSet<int> Set;
            public bool Has(int t) => Marks != null ? Marks[t] == Mark : Set.Contains(t);
            public void Add(int t) { if (Marks != null) Marks[t] = Mark; else Set.Add(t); }
        }

        // a path from v to a vertex that has one: sets Upper[v] if it is lower
        void Trace(int v, ref long work)
        {
            Position(v, -1, 0, out ExactInterval px, out ExactInterval py, out ExactInterval pz);
            for (int all = 0; all < 2 && !(Upper[v] <= value[v] + Close * extent); ++all) {
                int end = Walk(FromVertex(v), px, py, pz, Upper[v], new Crossed { Marks = tracer, Mark = ++round }, all == 1, null, ref work, out double sum);
                if (end < 0) continue;
                sum = ExactInterval.Up(sum + Upper[end]);
                if (sum < Upper[v]) { Upper[v] = sum; Source[v] = Source[end]; full[v] = all == 1; }
            }
        }
        Step FromVertex(int v) => new Step { Vertex = v, Edge = -1, Triangle = -1, Index = -1, F = value[v] };

        /// <summary> after Run: adds the points after v of the path that gave Upper[v], to its source; false if v has none. Only reads, so calls may run at the same time </summary>
        internal bool PathFrom(int v, List<Step> steps)
        {
            while (rank[v] > 0) {
                if (rank[v] == int.MaxValue) return false;
                Position(v, -1, 0, out ExactInterval px, out ExactInterval py, out ExactInterval pz); long work = 0;
                v = Walk(FromVertex(v), px, py, pz, double.PositiveInfinity, new Crossed { Set = new HashSet<int>() }, full[v], steps, ref work, out _);
                if (v < 0) return false;
            }
            return true;
        }

        /// <summary> the same from the point (x, y, z) of the triangle t. length: of the whole path, not below it; least: the smallest value the candidate gives
        /// the point over the edges of t, rounded: the distance is not below least - Slack (A.20), so a length close to it is right, whichever way the walk went </summary>
        internal bool PathFrom(int t, double x, double y, double z, List<Step> steps, out double length, out double least)
        {
            ExactInterval px = Of(x), py = Of(y), pz = Of(z); long work = 0; int start = steps.Count;
            length = least = double.PositiveInfinity; Index3i tv = frame.Mesh.GetTriangle(t);
            if (!frame.InPart[tv.a]) return false;
            var inside = new Step { Vertex = -1, Edge = -1, Triangle = t, Index = -1, F = double.PositiveInfinity };
            var lowest = new Step { Value = double.PositiveInfinity, F = double.PositiveInfinity, Vertex = -1, Edge = -1 }; Index3i te = frame.Mesh.GetTriEdges(t);
            for (int k = 0; k < 3; ++k) Scan(te[k], t, x, y, z, double.NaN, true, ref lowest, ref work);
            least = lowest.Value; int end = -1;
            // Between needles several edges of t give the least value within rounding, and the way over some of them leads nowhere: then each is tried as the first one
            for (int k = 0; k < 8 && !(length <= least + Close * extent); ++k) {
                var way = new List<Step>();
                int to = Walk(inside, px, py, pz, double.PositiveInfinity, new Crossed { Set = new HashSet<int>() }, k % 2 == 1, way, ref work, out double sum, k < 2 ? -1 : te[k / 2 - 1]);
                double whole = to < 0 ? double.PositiveInfinity : ExactInterval.Up(sum + Upper[to]);
                if (!(whole < length)) continue;
                length = whole; end = to; steps.RemoveRange(start, steps.Count - start); steps.AddRange(way);
            }
            for (int k = 0; k < 3; ++k) {               // straight to a corner, also along an edge of t, where that is shorter
                Position(tv[k], -1, 0, out ExactInterval qx, out ExactInterval qy, out ExactInterval qz);
                double way = ExactInterval.Up(Upper[tv[k]] + Apart(px, py, pz, qx, qy, qz));
                if (!(way < length)) continue;
                length = way; end = tv[k]; steps.RemoveRange(start, steps.Count - start);
                steps.Add(new Step { Vertex = end, Edge = -1, Triangle = t, Index = -1 });
            }
            return end >= 0 && PathFrom(end, steps);
        }

        static double Apart(in ExactInterval px, in ExactInterval py, in ExactInterval pz, in ExactInterval qx, in ExactInterval qy, in ExactInterval qz) =>
            ExactInterval.Sqrt(ExactInterval.Square(qx - px) + ExactInterval.Square(qy - py) + ExactInterval.Square(qz - pz)).Hi;

        // The way from a point (a vertex v, or a point in a triangle) to another vertex that got its path before v, by the smallest f(y) + |p - y| over the edges around the current point p
        // (within the tolerance, the smallest f(y)). Returns that vertex, -1 if there is none or the way is not shorter than most; sum is not below its length.
        // all: also over intervals whose paths come out of the triangle (Scan). Without them the walk doesn't turn back next to an edge; but From can be wrong between needles, where an
        // interval and its mirror image differ by less than rounding, and then the only way on is left out. start: the edge a way from inside a triangle has to begin with, -1 for any
        int Walk(Step p, ExactInterval px, ExactInterval py, ExactInterval pz, double most, Crossed crossed, bool all, List<Step> steps, ref long work, out double sum, int start = -1)
        {
            double tolerance = Close * extent; sum = 0; int v = p.Vertex, before = v >= 0 ? rank[v] : int.MaxValue;
            for (int left = 2 * frame.Mesh.TriangleCount + 16; left > 0; --left) {
                if (p.Vertex >= 0 && p.Vertex != v && rank[p.Vertex] < before) return p.Vertex;
                Step best = new Step { Value = double.PositiveInfinity, F = double.PositiveInfinity, Vertex = -1, Edge = -1, Triangle = -1 };
                double cx = Mid(px), cy = Mid(py), cz = Mid(pz);
                // first along the interval's own ray, then everything
                bool found = p.Edge >= 0 && p.Index >= 0 && H[p.Index] > 0 && From[p.Index] < 2 && Follow(p.Edge, p.Index, p.At, cx, cy, cz, p.F + tolerance, in crossed, ref best, ref work);
                for (int pass = 0; pass < 2 && !found; ++pass) {
                    double limit = pass == 0 ? double.NaN : best.Value + tolerance;
                    if (p.Vertex >= 0) {
                        foreach (int t in frame.Mesh.VtxTrianglesItr(p.Vertex)) {
                            if (crossed.Has(t)) continue;
                            Index3i te = frame.Mesh.GetTriEdges(t);
                            for (int k = 0; k < 3; ++k) if (frame.EdgeA[te[k]] != p.Vertex && frame.EdgeB[te[k]] != p.Vertex) Scan(te[k], t, cx, cy, cz, limit, all, ref best, ref work);
                        }
                    } else if (p.Edge >= 0) {
                        for (int k = 0; k < 2; ++k) {
                            int t = frame.Triangle[2 * p.Edge + k];
                            if (t < 0 || crossed.Has(t)) continue;
                            for (int end = 0; end < 2; ++end) Scan(frame.Side[4 * p.Edge + 2 * k + end], t, cx, cy, cz, limit, all, ref best, ref work);
                        }
                        for (int end = 0; end < 2; ++end) {
                            int u = end == 0 ? frame.EdgeA[p.Edge] : frame.EdgeB[p.Edge];
                            Offer(new Step { Value = value[u] + (end == 0 ? p.At : L[p.Edge] - p.At), F = value[u], Vertex = u, Edge = -1, Triangle = -1 }, limit, ref best);
                        }
                    } else {
                        Index3i te = frame.Mesh.GetTriEdges(p.Triangle);
                        for (int k = 0; k < 3; ++k) if (start < 0 || te[k] == start) Scan(te[k], p.Triangle, cx, cy, cz, limit, all, ref best, ref work);
                    }
                }
                if (best.Vertex < 0 && best.Edge < 0) return -1;
                if (best.Triangle >= 0) crossed.Add(best.Triangle);
                Position(best.Vertex, best.Edge, best.At, out ExactInterval qx, out ExactInterval qy, out ExactInterval qz);
                sum = ExactInterval.Up(sum + Apart(px, py, pz, qx, qy, qz));
                px = qx; py = qy; pz = qz; p = best;
                steps?.Add(p);
                if ((v >= 0 && p.Vertex == v) || !(sum < most)) return -1;
            }
            return -1;
        }
        static double Mid(ExactInterval x) => 0.5 * (x.Lo + x.Hi);

        // limit NaN: the smallest value; else among those within the limit the one with the smallest f
        static void Offer(in Step s, double limit, ref Step best)
        {
            if (double.IsNaN(limit)) { if (s.Value < best.Value) { double f = best.F; best = s; best.F = f; best.Vertex = best.Edge = -1; } }
            else if (s.Value <= limit && s.F < best.F) { double v = best.Value; best = s; best.Value = v; }
        }

        void Place(int e, double cx, double cy, double cz, out double ax, out double hx)
        {
            int a = frame.EdgeA[e], b = frame.EdgeB[e];
            double ux = (frame.X[b] - frame.X[a]) / L[e], uy = (frame.Y[b] - frame.Y[a]) / L[e], uz = (frame.Z[b] - frame.Z[a]) / L[e], wx = cx - frame.X[a], wy = cy - frame.Y[a], wz = cz - frame.Z[a];
            ax = ux * wx + uy * wy + uz * wz;
            if (ax > 0.5 * L[e]) { wx = cx - frame.X[b]; wy = cy - frame.Y[b]; wz = cz - frame.Z[b]; }
            double kx = uy * wz - uz * wy, ky = uz * wx - ux * wz, kz = ux * wy - uy * wx;
            hx = Math.Sqrt(kx * kx + ky * ky + kz * kz);
        }

        void Scan(int e, int t, double cx, double cy, double cz, double limit, bool all, ref Step best, ref long work)
        {
            Place(e, cx, cy, cz, out double ax, out double hx);
            work += Offset[e + 1] - Offset[e];
            for (int i = Offset[e]; i < Offset[e + 1]; ++i) {
                Step next = StepTo(e, i, t, ax, hx);
                // paths that come out of t lead back to p, and close to e they look as short as the way on; at a vertex it does not matter where they came from
                if (!all && next.Vertex < 0 && From[i] < 2 && frame.Triangle[2 * e + From[i]] == t) continue;
                Offer(next, limit, ref best);
            }
        }
        Step StepTo(int e, int i, int t, double ax, double hx)
        {
            double y = H[i] + hx > 0 ? (S[i] * hx + ax * H[i]) / (H[i] + hx) : ax;
            y = Math.Min(Math.Max(y, A[i]), B[i]);
            double f = Value(i, y);
            var s = new Step { F = f, Value = f + Math.Sqrt((y - ax) * (y - ax) + hx * hx), At = y, Edge = e, Vertex = -1, Triangle = t, Index = i };
            if (y <= 1e-15 * L[e]) { s.Vertex = frame.EdgeA[e]; s.Edge = -1; } else if (y >= L[e] * (1 - 1e-15)) { s.Vertex = frame.EdgeB[e]; s.Edge = -1; }
            return s;
        }

        // the next crossing on the straight line to the origin of interval i, on the side it came from: true if a step with a value within the limit was found there
        bool Follow(int e, int i, double at, double cx, double cy, double cz, double limit, in Crossed crossed, ref Step best, ref long work)
        {
            int k = From[i], t = frame.Triangle[2 * e + k];
            if (t < 0 || crossed.Has(t)) return false;
            for (int end = 0; end < 2; ++end) {
                int n = frame.Side[4 * e + 2 * k + end];
                Place(n, cx, cy, cz, out double ax, out double hx);
                // the direction to the origin, in the frame of the edge n: from the angle at the shared end
                Place(n, frame.X[end == 0 ? frame.EdgeB[e] : frame.EdgeA[e]], frame.Y[end == 0 ? frame.EdgeB[e] : frame.EdgeA[e]], frame.Z[end == 0 ? frame.EdgeB[e] : frame.EdgeA[e]], out double bx, out double bh);
                bool atA = frame.EdgeA[n] == (end == 0 ? frame.EdgeA[e] : frame.EdgeB[e]);
                double cos = (atA ? bx : L[n] - bx) / L[e], sin = bh / L[e];
                double u = end == 0 ? at : L[e] - at, su = end == 0 ? S[i] : L[e] - S[i];
                // the shared end at 0, n along x, e at the angle: the point u (cos, sin); the origin at su along e and H beyond it, away from the triangle's outside: towards n
                double ox = su * cos + H[i] * sin, oy = su * sin - H[i] * cos, qx = u * cos, qy = u * sin;
                if (!(oy < qy) || oy > 0) continue;
                double y = qx + (ox - qx) * (qy / (qy - oy));
                if (!atA) y = L[n] - y;
                if (!(y >= -1e-12 * L[n] && y <= L[n] * (1 + 1e-12))) continue;
                int lo = Offset[n], hi = Offset[n + 1] - 1;
                while (lo < hi) { int m = (lo + hi + 1) / 2; if (A[m] <= y) lo = m; else hi = m - 1; }
                for (int j = Math.Max(lo - 1, Offset[n]); j <= Math.Min(lo + 1, Offset[n + 1] - 1); ++j) { ++work; Offer(StepTo(n, j, t, ax, hx), limit, ref best); }
            }
            return best.Vertex >= 0 || best.Edge >= 0;
        }
    }
}
