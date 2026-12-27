// The window propagation in this file is ported from "exact geodesic for triangular meshes" (geodesic_algorithm_exact.h and
// geodesic_algorithm_exact_elements.h of the pygeodesic 0.1.11 distribution), which carries this notice:
//
// Copyright (C) 2008 Danil Kirsanov, MIT License
//
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation
// files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy,
// modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
// WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
// COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
// ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// A number as the sum of two doubles, about 106 bits, without an error bound (<see cref="DoubleWord"/> carries one): for computations whose
    /// result is checked afterwards. No FMA. Values far outside [2^-480, 2^480] lose the second word.
    /// </summary>
    internal readonly struct TwoDouble
    {
        public readonly double Hi, Lo;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public TwoDouble(double hi, double lo) { Hi = hi + lo; Lo = lo - (Hi - hi); }
        TwoDouble(double hi) { Hi = hi; Lo = 0; }
        public static implicit operator TwoDouble(double x) => new TwoDouble(x);
        public static TwoDouble operator -(TwoDouble a) => new TwoDouble(-a.Hi, -a.Lo);
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static TwoDouble operator +(TwoDouble a, TwoDouble b)
        {
            double s = a.Hi + b.Hi, v = s - a.Hi, e = (a.Hi - (s - v)) + (b.Hi - v);
            double t = a.Lo + b.Lo, w = t - a.Lo, f = (a.Lo - (t - w)) + (b.Lo - w);
            var r = new TwoDouble(s, e + t);
            return new TwoDouble(r.Hi, r.Lo + f);
        }
        public static TwoDouble operator -(TwoDouble a, TwoDouble b) => a + (-b);
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static TwoDouble operator *(TwoDouble a, TwoDouble b)
        {
            Expansion.TwoProduct(a.Hi, b.Hi, out double p, out double e);
            return new TwoDouble(p, e + (a.Hi * b.Lo + a.Lo * b.Hi));
        }
        public static TwoDouble operator /(TwoDouble a, TwoDouble b)
        {
            double q1 = a.Hi / b.Hi;
            TwoDouble r = a - b * q1;
            double q2 = r.Hi / b.Hi;
            r = r - b * q2;
            return new TwoDouble(q1, q2) + r.Hi / b.Hi;
        }
        public static bool operator <(TwoDouble a, TwoDouble b) => a.Hi < b.Hi || (a.Hi == b.Hi && a.Lo < b.Lo);
        public static bool operator >(TwoDouble a, TwoDouble b) => b < a;
        public static bool operator <=(TwoDouble a, TwoDouble b) => a.Hi < b.Hi || (a.Hi == b.Hi && a.Lo <= b.Lo);
        public static bool operator >=(TwoDouble a, TwoDouble b) => b <= a;
        public static TwoDouble Abs(TwoDouble a) => a.Hi < 0 || (a.Hi == 0 && a.Lo < 0) ? -a : a;
        public static TwoDouble Min(TwoDouble a, TwoDouble b) => a < b ? a : b;
        public static TwoDouble Max(TwoDouble a, TwoDouble b) => a > b ? a : b;
        public static TwoDouble Sqrt(TwoDouble a)
        {
            if (!(a.Hi > 0)) return 0.0;
            double y = Math.Sqrt(a.Hi);
            Expansion.TwoProduct(y, y, out double p, out double e);
            return new TwoDouble(y, (a - new TwoDouble(p, e)).Hi / (2 * y));
        }
    }

    /// <summary>
    /// Exact geodesic distances by the interval lists of Mitchell, Mount and Papadimitriou (1987), as implemented by D. Kirsanov (notice above),
    /// in about 106 bits: every edge is divided into intervals, each with the distance function of one unfolded origin; an interval that arrives takes the parts
    /// where it is lower. The result is a candidate only: nothing here shows when it is wrong, <see cref="PolyhedralGeodesicCheck"/> decides that.
    /// Differences from the original: arrays instead of pointers, the corner angles as sine and cosine from the coordinates, vertex sources only,
    /// paths through a vertex where parts of the surface touch.
    /// </summary>
    internal sealed class PolyhedralGeodesicMmp
    {
        internal struct Interval
        {
            public TwoDouble Start, D, X, Y, Min;       // from Start on along the edge (to the next interval's Start): D + |(x, 0) - (X, Y)|, Y <= 0
            public int Next, Edge, Stamp;
            public sbyte From;                          // the side of the edge it came from (0, 1), 2: from a source on the edge
            public bool Queued, Empty;
        }
        struct Candidate { public TwoDouble Start, Stop, D, X, Y; public sbyte From; }

        internal const double SmallestRatio = 1e-20;    // of the edge: intervals below are dropped (1e-6 in the original's double arithmetic)
        const double SmallRatio = 1e-22, Tiny = 1e-60;

        readonly PolyhedralGeodesicFrame frame;
        internal Interval[] Items;
        internal int[] First;
        internal TwoDouble[] Length;
        TwoDouble[] cos, sin;                           // per edge side and end (4 e + 2 side + end): the angle of the triangle at that end
        int count, free = -1;
        double[] heapKey, heapKeyLo; int[] heapItem, heapStamp; int heapCount;
        /// <summary> steps of the last run: interval comparisons and heap pops </summary>
        internal long Work { get; private set; }

        internal PolyhedralGeodesicMmp(PolyhedralGeodesicFrame frame) { this.frame = frame; }

        /// <summary> false: stopped after maxWork steps or cancelled </summary>
        internal bool Run(int[] sources, long maxWork, Func<bool> cancel)
        {
            int ne = frame.EdgeA.Length;
            First = new int[ne]; Length = new TwoDouble[ne]; cos = new TwoDouble[4 * ne]; sin = new TwoDouble[4 * ne];
            for (int e = 0; e < ne; ++e) First[e] = -1;
            for (int e = 0; e < ne; ++e) {
                if (frame.EdgeA[e] < 0) continue;
                int a = frame.EdgeA[e], b = frame.EdgeB[e];
                Diff(a, b, out TwoDouble ux, out TwoDouble uy, out TwoDouble uz);
                Length[e] = TwoDouble.Sqrt(ux * ux + uy * uy + uz * uz);
            }
            for (int e = 0; e < ne; ++e) {
                if (frame.EdgeA[e] < 0) continue;
                for (int k = 0; k < 2; ++k) {
                    int c = frame.Opposite[2 * e + k];
                    if (c < 0) continue;
                    for (int end = 0; end < 2; ++end) {
                        int p = end == 0 ? frame.EdgeA[e] : frame.EdgeB[e], q = end == 0 ? frame.EdgeB[e] : frame.EdgeA[e];
                        Diff(p, q, out TwoDouble ux, out TwoDouble uy, out TwoDouble uz);
                        Diff(p, c, out TwoDouble wx, out TwoDouble wy, out TwoDouble wz);
                        TwoDouble cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx, len = Length[e] * Length[frame.Side[4 * e + 2 * k + end]];
                        cos[4 * e + 2 * k + end] = (ux * wx + uy * wy + uz * wz) / len;
                        sin[4 * e + 2 * k + end] = TwoDouble.Sqrt(cx * cx + cy * cy + cz * cz) / len;
                    }
                }
            }
            int cap = Math.Max(64, 4 * ne);
            Items = new Interval[cap]; heapKey = new double[cap]; heapKeyLo = new double[cap]; heapItem = new int[cap]; heapStamp = new int[cap];
            count = 0; free = -1; heapCount = 0; Work = 0;
            passed = null;
            if (frame.Touching != null) { passed = new TwoDouble[frame.Touching.Length]; for (int v = 0; v < passed.Length; ++v) passed[v] = double.PositiveInfinity; }
            foreach (int s in sources) { if (passed != null) passed[s] = 0.0; FromVertex(s, 0.0); }
            long steps = 0;
            while (heapCount > 0) {
                if (Work > maxWork) return false;
                if ((++steps & 1023) == 0 && cancel != null && cancel()) return false;
                int id = Pop();
                if (id < 0) break;
                Propagate(id);
            }
            return true;
        }

        // the paths from v along its edges, v at the distance d
        void FromVertex(int v, TwoDouble d)
        {
            foreach (int e in frame.Mesh.VtxEdgesItr(v)) {
                c0 = new Candidate { Start = 0.0, Stop = Length[e], D = d, X = frame.EdgeA[e] == v ? 0.0 : Length[e], Y = 0.0, From = 2 };
                Insert(e, 1);
            }
        }

        // An interval is handed on from triangle to triangle, so it never leaves the fan it came in. Where several fans meet at a vertex, its value there goes to the edges of all of them
        // (not in the original, which takes manifold meshes). Only a lower value than the last one: every value is that of a path, so there are finitely many
        TwoDouble[] passed;
        void PassThrough(int v, TwoDouble d)
        {
            if (!frame.Touching[v] || !(d < passed[v])) return;
            passed[v] = d; FromVertex(v, d);
        }

        void Diff(int a, int b, out TwoDouble x, out TwoDouble y, out TwoDouble z)
        {
            x = (TwoDouble)frame.X[b] - frame.X[a]; y = (TwoDouble)frame.Y[b] - frame.Y[a]; z = (TwoDouble)frame.Z[b] - frame.Z[a];
        }

        TwoDouble Stop(int i) => Items[i].Next >= 0 ? Items[Items[i].Next].Start : Length[Items[i].Edge];

        static TwoDouble Value(TwoDouble d, TwoDouble px, TwoDouble py, TwoDouble x)
        {
            TwoDouble dx = x - px;
            return py.Hi == 0 ? d + TwoDouble.Abs(dx) : d + TwoDouble.Sqrt(dx * dx + py * py);
        }

        void SetMin(int i, TwoDouble stop)
        {
            ref Interval p = ref Items[i];
            if (p.Empty) return;
            p.Min = p.Start > p.X ? Value(p.D, p.X, p.Y, p.Start) : stop < p.X ? Value(p.D, p.X, p.Y, stop) : p.D - p.Y;
        }

        int Allocate()
        {
            if (free >= 0) { int r = free; free = Items[r].Next; return r; }
            if (count == Items.Length) Array.Resize(ref Items, 2 * count);
            return count++;
        }
        void Release(int i) { ++Items[i].Stamp; Items[i].Queued = false; Items[i].Next = free; free = i; }

        // ---- the queue: a heap whose entries go stale when their interval changes

        bool Before(int a, int b)
        {
            if (heapKey[a] != heapKey[b]) return heapKey[a] < heapKey[b];
            if (heapKeyLo[a] != heapKeyLo[b]) return heapKeyLo[a] < heapKeyLo[b];
            return heapItem[a] < heapItem[b];
        }
        void SwapHeap(int a, int b)
        {
            double k = heapKey[a]; heapKey[a] = heapKey[b]; heapKey[b] = k;
            k = heapKeyLo[a]; heapKeyLo[a] = heapKeyLo[b]; heapKeyLo[b] = k;
            int t = heapItem[a]; heapItem[a] = heapItem[b]; heapItem[b] = t;
            t = heapStamp[a]; heapStamp[a] = heapStamp[b]; heapStamp[b] = t;
        }
        void Enqueue(int i)
        {
            if (heapCount == heapKey.Length) {
                int n = 2 * heapCount;
                Array.Resize(ref heapKey, n); Array.Resize(ref heapKeyLo, n); Array.Resize(ref heapItem, n); Array.Resize(ref heapStamp, n);
            }
            Items[i].Queued = true; int k = heapCount++;
            heapKey[k] = Items[i].Min.Hi; heapKeyLo[k] = Items[i].Min.Lo; heapItem[k] = i; heapStamp[k] = ++Items[i].Stamp;
            while (k > 0) { int up = (k - 1) / 2; if (!Before(k, up)) break; SwapHeap(k, up); k = up; }
        }
        bool Dequeue(int i) { bool was = Items[i].Queued; Items[i].Queued = false; ++Items[i].Stamp; return was; }
        int Pop()
        {
            while (heapCount > 0) {
                ++Work;
                int id = heapItem[0], stamp = heapStamp[0];
                SwapHeap(0, --heapCount);
                for (int k = 0; ;) {
                    int c = 2 * k + 1;
                    if (c >= heapCount) break;
                    if (c + 1 < heapCount && Before(c + 1, c)) ++c;
                    if (!Before(c, k)) break;
                    SwapHeap(c, k); k = c;
                }
                if (Items[id].Queued && Items[id].Stamp == stamp) { Items[id].Queued = false; return id; }
            }
            return -1;
        }

        // ---- propagation of one interval across the triangle on the other side

        Candidate c0, c1;

        void Propagate(int id)
        {
            Interval w = Items[id];                     // (a copy: the lists change below)
            int e = w.Edge;
            TwoDouble len = Length[e], stop = Stop(id);
            bool first = w.Start.Hi == 0, last = w.Next < 0;
            bool turnA = frame.Turns[frame.EdgeA[e]], turnB = frame.Turns[frame.EdgeB[e]], boundary = frame.Opposite[2 * e] < 0 || frame.Opposite[2 * e + 1] < 0;
            for (int k = 0; k < 2; ++k) {
                if (frame.Opposite[2 * e + k] < 0 || (!boundary && w.From == k)) continue;
                int next = frame.Side[4 * e + 2 * k];
                int n = Place(w.X, w.Y, w.D, w.Start, stop, cos[4 * e + 2 * k], sin[4 * e + 2 * k], Length[next], first, last, turnA, turnB);
                bool right = true;
                if (n > 0) {
                    if ((n == 1 ? c0 : c1).Stop < Length[next]) right = false;
                    Send(e, k, 0, next, n);
                }
                if (!right) continue;
                next = frame.Side[4 * e + 2 * k + 1];
                n = Place(len - w.X, w.Y, w.D, len - stop, len - w.Start, cos[4 * e + 2 * k + 1], sin[4 * e + 2 * k + 1], Length[next], last, first, turnB, turnA);
                if (n > 0) Send(e, k, 1, next, n);
            }
            if (frame.Touching == null) return;
            if (first) PassThrough(frame.EdgeA[e], Value(w.D, w.X, w.Y, 0.0));
            if (last) PassThrough(frame.EdgeB[e], Value(w.D, w.X, w.Y, len));
        }

        // the point where the ray from the origin (px, py) through (start, 0) meets the line at the angle: -1 behind it
        static TwoDouble Cross(TwoDouble start, TwoDouble px, TwoDouble py, TwoDouble sin, TwoDouble cos)
        {
            TwoDouble den = sin * (px - start) - cos * py;
            if (den.Hi < 0) return -1.0;
            TwoDouble num = -(py * start);
            if (num.Hi < Tiny) return 0.0;
            if (den.Hi < Tiny) return -1.0;
            return num / den;
        }

        // up to two candidates c0, c1 on the edge of length L that leaves the start of this one at the given angle, in its own direction
        int Place(TwoDouble px, TwoDouble py, TwoDouble d, TwoDouble begin, TwoDouble end, TwoDouble cos, TwoDouble sin, TwoDouble L, bool first, bool last, bool turnLeft, bool turnRight)
        {
            c0.Start = 0.0; c0.Stop = L;
            if (Math.Abs(py.Hi) <= Tiny) {              // the origin is on the edge
                if (first && px.Hi <= 0) { c0.D = d - px; c0.X = 0.0; c0.Y = 0.0; return 1; }
                if (last && px >= end) { c0.D = d + px - end; c0.X = end * cos; c0.Y = -(end * sin); return 1; }
                if (px >= begin && px <= end) { c0.D = d; c0.X = px * cos; c0.Y = -(px * sin); return 1; }
                return 0;
            }
            TwoDouble l1 = Cross(begin, px, py, sin, cos);
            if (l1.Hi < 0 || l1 >= L) {
                if (!(first && turnLeft)) return 0;
                c0.D = d + TwoDouble.Sqrt(px * px + py * py); c0.X = 0.0; c0.Y = 0.0;
                return 1;
            }
            TwoDouble l2 = Cross(end, px, py, sin, cos);
            c0.Start = l1; c0.D = d; c0.X = cos * px + sin * py; c0.Y = cos * py - sin * px;
            if (c0.Y.Hi > 0) c0.Y = 0.0;
            if (l2.Hi < 0 || l2 >= L) return 1;
            c0.Stop = l2;
            if (!(last && turnRight)) return 1;
            TwoDouble dx = px - end;
            c1.Start = l2; c1.Stop = L; c1.D = d + TwoDouble.Sqrt(dx * dx + py * py); c1.X = end * cos; c1.Y = -(end * sin);
            return 2;
        }

        void Send(int e, int side, int end, int next, int n)
        {
            TwoDouble L = Length[next], eps = L * SmallestRatio;
            if (n == 2) {                               // no very small intervals
                if (c0.Stop - c0.Start < eps) { c1.Start = c0.Start; c0 = c1; n = 1; }
                else if (c1.Stop - c1.Start < eps) { c0.Stop = c1.Stop; n = 1; }
            }
            if (c0.Start < eps) c0.Start = 0.0;
            if (n == 1) { if (L - c0.Stop < eps) c0.Stop = L; } else if (L - c1.Stop < eps) c1.Stop = L;
            if (!(c0.Start < c0.Stop)) return;
            sbyte from = (sbyte)(frame.Triangle[2 * next] == frame.Triangle[2 * e + side] ? 0 : 1);
            c0.From = c1.From = from;
            int corner = end == 0 ? frame.EdgeA[e] : frame.EdgeB[e];
            if (frame.EdgeA[next] != corner) { Flip(ref c0, L); if (n == 2) { Flip(ref c1, L); Candidate t = c0; c0 = c1; c1 = t; } }
            Insert(next, n);
        }
        static void Flip(ref Candidate c, TwoDouble L) { TwoDouble s = L - c.Stop; c.Stop = L - c.Start; c.Start = s; c.X = L - c.X; if (c.Start.Hi < 0) c.Start = 0.0; }

        void Set(int i, in Candidate q, TwoDouble start, int next, int edge)
        {
            ref Interval p = ref Items[i];
            p.Start = start; p.D = q.D; p.X = q.X; p.Y = q.Y; p.From = q.From; p.Empty = false; p.Next = next; p.Edge = edge;
        }
        void SetOld(int i, in Interval old, TwoDouble start, int next)
        {
            int stamp = Items[i].Stamp;
            Items[i] = old; Items[i].Stamp = stamp; Items[i].Queued = false; Items[i].Start = start; Items[i].Next = next;
        }
        int NewEmpty(int edge, TwoDouble start) { int i = Allocate(); ref Interval p = ref Items[i]; p.Start = start; p.Next = -1; p.Edge = edge; p.Empty = true; p.Queued = false; p.Min = double.MaxValue; return i; }

        // ---- the list of an edge

        readonly TwoDouble[] start = new TwoDouble[6], good = new TwoDouble[4]; readonly bool[] isNew = new bool[6], midNew = new bool[3]; readonly int[] made = new int[6];

        void Insert(int edge, int n)
        {
            TwoDouble L = Length[edge], eps = L * SmallestRatio;
            if (First[edge] < 0) {
                int prev = -1;
                if (c0.Start.Hi > 0) prev = First[edge] = NewEmpty(edge, 0.0);
                for (int i = 0; i < n; ++i) {
                    ref Candidate q = ref c0; if (i == 1) q = ref c1;
                    int a = Allocate(); Set(a, q, q.Start, -1, edge);
                    if (prev < 0) First[edge] = a; else Items[prev].Next = a;
                    SetMin(a, q.Stop); Enqueue(a); prev = a;
                }
                TwoDouble end = n == 1 ? c0.Stop : c1.Stop;
                if (end < L) { int a = NewEmpty(edge, end); Items[prev].Next = a; }
                return;
            }
            for (int i = 0; i < n; ++i) {
                Candidate q = i == 0 ? c0 : c1;
                int previous = -1, p = First[edge];
                while (p >= 0 && Stop(p) - eps < q.Start) { p = Items[p].Next; ++Work; }
                while (p >= 0 && Items[p].Start < q.Stop - eps) {
                    ++Work;
                    int N = Intersect(p, q, L);
                    if (N == 1) {
                        if (!isNew[0]) {                // the old one is better everywhere
                            if (previous >= 0) { Items[previous].Next = p; SetMin(previous, Items[p].Start); Enqueue(previous); previous = -1; }
                            p = Items[p].Next;
                        } else if (previous >= 0) {     // the new one extends over p
                            Items[previous].Next = Items[p].Next; Release(p); p = Items[previous].Next;
                        } else {
                            previous = p; int nx = Items[p].Next; Dequeue(p); Set(p, q, start[0], nx, edge); p = nx;
                        }
                        continue;
                    }
                    Interval old = Items[p]; bool queued = Dequeue(p); int after = old.Next;
                    for (int j = 1; j < N; ++j) made[j] = Allocate();
                    if (!isNew[0]) {
                        if (previous >= 0) { Items[previous].Next = p; SetMin(previous, Stop(previous)); Enqueue(previous); previous = -1; }
                        made[0] = p; Items[p].Next = made[1]; Items[p].Start = start[0];
                    } else if (previous >= 0) { made[0] = previous; Items[previous].Next = made[1]; Release(p); previous = -1; }
                    else { made[0] = p; Set(p, q, start[0], made[1], edge); }
                    for (int j = 1; j < N; ++j) {
                        int nx = j == N - 1 ? after : made[j + 1];
                        if (isNew[j]) { Items[made[j]].Queued = false; Set(made[j], q, start[j], nx, edge); } else SetOld(made[j], old, start[j], nx);
                    }
                    for (int j = 0; j < N; ++j) {
                        if (j == N - 1 && isNew[j]) { previous = made[j]; continue; }
                        SetMin(made[j], Stop(made[j]));
                        if (!Items[made[j]].Empty && (isNew[j] || queued)) Enqueue(made[j]);
                    }
                    p = after;
                }
                if (previous >= 0) { SetMin(previous, Stop(previous)); Enqueue(previous); }
            }
        }

        // the parts of the old interval p where it or the new one q is lower: start[], isNew[], and their number
        int Intersect(int p, in Candidate q, TwoDouble L)
        {
            TwoDouble eps = L * SmallestRatio, small = L * SmallRatio, zeroStop = Stop(p); int N = 0;
            Interval z = Items[p];
            if (z.Empty) {
                start[0] = z.Start;
                if (z.Start < q.Start - eps) { isNew[0] = false; start[1] = q.Start; isNew[1] = true; N = 2; } else { isNew[0] = true; N = 1; }
                if (zeroStop > q.Stop + eps) { isNew[N] = false; start[N++] = q.Stop; }
                return N;
            }
            TwoDouble D = z.D - q.D, x0 = z.X, x1 = q.X, R0 = x0 * x0 + z.Y * z.Y, R1 = x1 * x1 + q.Y * q.Y, i0 = 0.0, i1 = 0.0; int ni = 0;
            if (TwoDouble.Abs(D) < eps) {
                TwoDouble den = x1 - x0;
                if (TwoDouble.Abs(den) > small) { i0 = (R1 - R0) / (den + den); ni = 1; }
            } else {
                TwoDouble D2 = D * D, Q = (R1 - R0 - D2) * 0.5, X = x0 - x1, A = X * X - D2, B = Q * X + D2 * x0, C = Q * Q - D2 * R0;
                if (TwoDouble.Abs(A) < small) {
                    if (TwoDouble.Abs(B) > small) { i0 = -(C / B); ni = 1; }
                } else {
                    TwoDouble det = B * B - A * C;
                    if (det > small * small) {
                        det = TwoDouble.Sqrt(det);
                        if (A.Hi > 0) { i0 = (-B - det) / A; i1 = (-B + det) / A; } else { i0 = (-B + det) / A; i1 = (-B - det) / A; }
                        ni = i1 - i0 > small ? 2 : 1;
                    } else if (det.Hi >= 0) { i0 = -(B / A); ni = 1; }
                }
            }
            TwoDouble left = TwoDouble.Max(z.Start, q.Start), right = TwoDouble.Min(zeroStop, q.Stop);
            int ng = 0; good[ng++] = left;
            if (ni > 0 && i0 > left + eps && i0 < right - eps) good[ng++] = i0;
            if (ni > 1 && i1 > left + eps && i1 < right - eps) good[ng++] = i1;
            good[ng++] = right;
            for (int i = 0; i + 1 < ng; ++i) { TwoDouble mid = (good[i] + good[i + 1]) * 0.5; midNew[i] = !(Value(z.D, z.X, z.Y, mid) <= Value(q.D, q.X, q.Y, mid)); }
            if (z.Start < left - eps) { if (!midNew[0]) good[0] = z.Start; else { isNew[N] = false; start[N++] = z.Start; } }
            for (int i = 0; i + 1 < ng; ++i) if (N == 0 || isNew[N - 1] != midNew[i]) { isNew[N] = midNew[i]; start[N++] = good[i]; }
            if (zeroStop > q.Stop + eps && (N == 0 || isNew[N - 1])) { isNew[N] = false; start[N++] = q.Stop; }
            start[0] = z.Start;
            return N;
        }
    }
}
