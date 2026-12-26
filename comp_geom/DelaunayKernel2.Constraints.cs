// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The constrained phase of the kernel: points inserted one at a time by splitting and Lawson flips that never cross a
    /// constrained edge (Lawson 1977; the constrained Delaunay property of Lee and Lin 1986, Chew 1989), segments recovered by
    /// a walk and flips (Sloan 1993). Ghost triangles take part like any other (Cheng, Dey, Shewchuk 2012), so a point outside
    /// the hull extends it.
    /// </summary>
    internal sealed partial class DelaunayKernel2
    {
        /// <summary> per half-edge: the constraint it belongs to, or -1 (both half-edges of an edge carry the same id) </summary>
        internal int[] Seg;
        /// <summary> per vertex: a half-edge leaving it, or -1 </summary>
        int[] leaving;
        /// <summary> number of vertex ids in use; ids N + 1 and above are vertices made by the constrained phase </summary>
        internal int VertexCount;
        /// <summary> per triangle slot: the caller's tag (domain and region), inherited by the triangles a split or flip makes </summary>
        internal int[] Tag;
        /// <summary> if not null, every slot that a split or flip rewrites is appended </summary>
        internal List<int> Dirty;
        /// <summary> per constraint id: its sources (indices into the caller's list, inline for 1–2 sources to avoid per-edge List allocations) </summary>
        internal readonly ConstraintSourceTable Sources = new ConstraintSourceTable();

        /// <summary> Switches to the constrained phase after <see cref="Build"/>. </summary>
        internal void BeginConstraints()
        {
            Seg = new int[V.Length];
            for (int i = 0; i < Seg.Length; ++i) Seg[i] = -1;
            Tag = new int[V.Length / 3];
            VertexCount = N + 1;
            leaving = new int[Math.Max(16, Pts.Length + 1)];
            for (int i = 0; i < leaving.Length; ++i) leaving[i] = -1;
            for (int t = 0; t < TriangleSlots; ++t) Touch(t);
        }

        void Touch(int t)
        {
            for (int k = 0; k < 3; ++k) {
                int v = V[3 * t + k];
                if (v != Infinite) leaving[v] = 3 * t + k;
            }
        }

        static int Prev(int e) => e % 3 == 0 ? e + 2 : e - 1;

        int NewVertex(double x, double y)
        {
            int id = VertexCount++;
            if (id >= Pts.Length) {
                int capacity = Math.Max(16, 2 * Pts.Length);
                Array.Resize(ref Pts, capacity);
            }
            if (id >= leaving.Length) {
                int old = leaving.Length;
                Array.Resize(ref leaving, Math.Max(id + 1, 2 * old));
                for (int i = old; i < leaving.Length; ++i) leaving[i] = -1;
            }
            Pts[id] = new Vector2d(x, y);
            return id;
        }

        int NewSlots(int count)
        {
            int s = TriangleSlots;
            while (s + count > V.Length / 3) {
                Grow();
                int old = Seg.Length;
                Array.Resize(ref Seg, V.Length);
                for (int i = old; i < Seg.Length; ++i) Seg[i] = -1;
                Array.Resize(ref Tag, V.Length / 3);
            }
            TriangleSlots = s + count;
            return s;
        }

        /// <summary> sets a half-edge's twin and constraint, both ways </summary>
        void Join(int e, int f, int seg) { H[e] = f; H[f] = e; Seg[e] = seg; Seg[f] = seg; }

        // ---------------------------------------------------------------- location

        /// <summary>
        /// Walks to the triangle that contains (x, y) (closed), or to a ghost whose hull edge sees it strictly. Sets vertex to the
        /// vertex with exactly these coordinates, if one exists.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int LocatePoint(double px, double py, out int vertex) => LocatePointFrom(px, py, hint, out vertex);

        /// <summary>
        /// Walks from <paramref name="startHint"/> (falling back to <see cref="hint"/> or the first real triangle if invalid/ghost)
        /// to the triangle containing (px, py) (closed), or to a ghost whose hull edge sees it strictly.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int LocatePointFrom(double px, double py, int startHint, out int vertex)
        {
            vertex = -1;
            int t = startHint;
            if (t < 0 || t >= TriangleSlots || IsGhost(t)) t = hint;
            if (t < 0 || t >= TriangleSlots || IsGhost(t)) {
                for (t = 0; t < TriangleSlots && IsGhost(t); ++t) { }
            }
            var p = new Vector2d(px, py);
            int entry = -1;
            long limit = 16L * TriangleSlots + 64;
            for (long step = 0; step < limit; ++step) {
                walkState ^= walkState << 13; walkState ^= walkState >> 17; walkState ^= walkState << 5;
                int start = (int)(walkState % 3);
                int moved = -1;
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + (start + j) % 3;
                    if (e == entry) continue;
                    int u = V[e], v = V[Next(e)];
                    if (ExactPredicates.Orient2d(Pts[u], Pts[v], p) < 0) { moved = e; break; }
                }
                if (moved < 0) {
                    for (int k = 0; k < 3; ++k) {
                        int u = V[3 * t + k];
                        if (Pts[u].x == px && Pts[u].y == py) { vertex = u; break; }
                    }
                    return t;
                }
                ++WalkSteps;
                entry = H[moved];
                t = entry / 3;
                if (IsGhost(t)) return t;
            }
            for (t = 0; t < TriangleSlots; ++t) {
                if (IsGhost(t)) continue;
                bool inside = true;
                for (int k = 0; k < 3 && inside; ++k) {
                    int u = V[3 * t + k], v = V[3 * t + (k + 1) % 3];
                    if (ExactPredicates.Orient2d(Pts[u], Pts[v], p) < 0) inside = false;
                }
                if (!inside) continue;
                for (int k = 0; k < 3; ++k) {
                    int u = V[3 * t + k];
                    if (Pts[u].x == px && Pts[u].y == py) { vertex = u; break; }
                }
                return t;
            }
            for (t = 0; t < TriangleSlots; ++t) {
                if (!IsGhost(t)) continue;
                int i = 3 * t, k = V[i] == Infinite ? 0 : V[i + 1] == Infinite ? 1 : 2;
                if (GhostConflict(V[i + (k + 1) % 3], V[i + (k + 2) % 3], p)) return t;
            }
            throw new InvalidOperationException("DelaunayKernel2: a point is in no triangle");
        }

        /// <summary>
        /// Walks from <paramref name="startHint"/> to locate (px, py) and, when the point lies on a shared interior edge between two
        /// real triangles, canonicalizes both <paramref name="onEdge"/> and the returned triangle to <c>min(e, H[e])</c> so subsequent
        /// near-vertex checks and <see cref="SplitEdge"/> do not depend on <see cref="hint"/> or <see cref="walkState"/>.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int LocatePointFromCanonical(double px, double py, int startHint, out int vertex, out int onEdge)
        {
            int t = LocatePointFrom(px, py, startHint, out vertex);
            onEdge = -1;
            if (vertex < 0 && !IsGhost(t)) {
                var p = new Vector2d(px, py);
                for (int k = 0; k < 3; ++k) {
                    int e = 3 * t + k, u = V[e], v = V[Next(e)];
                    if (ExactPredicates.Orient2d(Pts[u], Pts[v], p) == 0) {
                        int twin = H[e];
                        if (!IsGhost(twin / 3) && twin < e) {
                            onEdge = twin;
                            t = twin / 3;
                        } else {
                            onEdge = e;
                        }
                        break;
                    }
                }
            }
            return t;
        }

        // ---------------------------------------------------------------- point insertion

        /// <summary>
        /// Inserts (x, y) and restores the constrained Delaunay property by flips. Returns the new vertex, or the existing one
        /// with these coordinates. A point on a constrained edge splits it; both halves keep the constraint (as copies).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int InsertPoint(double x, double y)
        {
            int t = LocatePoint(x, y, out int existing);
            if (existing >= 0) return existing;
            int onEdge = -1;
            if (!IsGhost(t)) {
                var p = new Vector2d(x, y);
                for (int k = 0; k < 3; ++k) {
                    int e = 3 * t + k, u = V[e], v = V[Next(e)];
                    if (ExactPredicates.Orient2d(Pts[u], Pts[v], p) == 0) { onEdge = e; break; }
                }
            }
            return InsertPointLocated(x, y, t, onEdge);
        }

        /// <summary>
        /// Inserts (x, y) into an already-located triangle <paramref name="t"/> (with precomputed <paramref name="onEdge"/> or -1)
        /// without running a second point-location walk. Caller guarantees (x, y) is not an existing vertex.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int InsertPointLocated(double x, double y, int t, int onEdge)
        {
            int p = NewVertex(x, y);
            var stack = flipStack;
            stack.Clear();
            if (onEdge >= 0) SplitEdge(onEdge, p, stack);
            else SplitTriangle(t, p, stack);
            Legalize(p, stack);
            return p;
        }

        readonly List<int> flipStack = new List<int>();

        void SplitTriangle(int t, int p, List<int> stack)
        {
            int i = 3 * t;
            int a = V[i], b = V[i + 1], c = V[i + 2];
            int hab = H[i], hbc = H[i + 1], hca = H[i + 2];
            int sab = Seg[i], sbc = Seg[i + 1], sca = Seg[i + 2];
            int t1 = NewSlots(2), t2 = t1 + 1;
            SetTriangle(t, a, b, p);
            SetTriangle(t1, b, c, p);
            SetTriangle(t2, c, a, p);
            Join(3 * t, hab, sab);
            Join(3 * t1, hbc, sbc);
            Join(3 * t2, hca, sca);
            Join(3 * t + 1, 3 * t1 + 2, -1);
            Join(3 * t1 + 1, 3 * t2 + 2, -1);
            Join(3 * t2 + 1, 3 * t + 2, -1);
            Tag[t1] = Tag[t2] = Tag[t];
            Touch(t); Touch(t1); Touch(t2);
            if (Dirty != null) { Dirty.Add(t); Dirty.Add(t1); Dirty.Add(t2); }
            stack.Add(3 * t); stack.Add(3 * t1); stack.Add(3 * t2);
            hint = IsGhost(t) ? (IsGhost(t1) ? t2 : t1) : t;
        }

        /// <summary>
        /// (x, y) may split the edge of half-edge e although it is not exactly on it: the four triangles of the split are all
        /// counter-clockwise, ie the point lies strictly inside the two triangles at the edge (no ghost) and sees their four outer
        /// edges from inside
        /// </summary>
        internal bool CanSplitEdgeAt(int e, double x, double y)
        {
            int f = H[e];
            if (IsGhost(e / 3) || IsGhost(f / 3)) return false;
            var a = Pts[V[e]]; var b = Pts[V[Next(e)]]; var c = Pts[V[Next(Next(e))]]; var d = Pts[V[Next(Next(f))]];
            var p = new Vector2d(x, y);
            return ExactPredicates.Orient2d(a, p, c) > 0 && ExactPredicates.Orient2d(p, b, c) > 0
                && ExactPredicates.Orient2d(b, p, d) > 0 && ExactPredicates.Orient2d(p, a, d) > 0;
        }

        /// <summary> splits half-edge e (in triangle a, b, c, from a to b) and its twin at p </summary>
        void SplitEdge(int e, int p, List<int> stack)
        {
            int t = e / 3, f = H[e], t2 = f / 3;
            int a = V[e], b = V[Next(e)], c = V[Next(Next(e))];
            int d = V[Next(Next(f))];
            int hbc = H[Next(e)], hca = H[Next(Next(e))], had = H[Next(f)], hdb = H[Next(Next(f))];
            int sbc = Seg[Next(e)], sca = Seg[Next(Next(e))], sad = Seg[Next(f)], sdb = Seg[Next(Next(f))];
            int seg = Seg[e];
            int seg2 = seg < 0 ? -1 : CopyConstraint(seg);
            int t1 = NewSlots(2), t3 = t1 + 1;
            // t = (a, p, c), t1 = (p, b, c), t2 = (b, p, d), t3 = (p, a, d)
            SetTriangle(t, a, p, c);
            SetTriangle(t1, p, b, c);
            SetTriangle(t2, b, p, d);
            SetTriangle(t3, p, a, d);
            Join(3 * t, 3 * t3, seg);          // a-p
            Join(3 * t1, 3 * t2, seg2);        // p-b
            Join(3 * t + 1, 3 * t1 + 2, -1);   // p-c
            Join(3 * t2 + 1, 3 * t3 + 2, -1);  // p-d
            Join(3 * t + 2, hca, sca);         // c-a
            Join(3 * t1 + 1, hbc, sbc);        // b-c
            Join(3 * t2 + 2, hdb, sdb);        // d-b
            Join(3 * t3 + 1, had, sad);        // a-d
            Tag[t1] = Tag[t]; Tag[t3] = Tag[t2];
            Touch(t); Touch(t1); Touch(t2); Touch(t3);
            if (Dirty != null) { Dirty.Add(t); Dirty.Add(t1); Dirty.Add(t2); Dirty.Add(t3); }
            stack.Add(3 * t + 2); stack.Add(3 * t1 + 1); stack.Add(3 * t2 + 2); stack.Add(3 * t3 + 1);
            hint = !IsGhost(t) ? t : t2;
        }

        int CopyConstraint(int seg) => Sources.Copy(seg);

        /// <summary>
        /// Lawson's flips around the new vertex p: stack holds the half-edges opposite p. An edge is flipped if it is not
        /// constrained and p lies in the circumcircle of the triangle across it (for a ghost: beyond its hull edge).
        /// </summary>
        void Legalize(int p, List<int> stack)
        {
            while (stack.Count > 0) {
                int e = stack[stack.Count - 1];
                stack.RemoveAt(stack.Count - 1);
                if (Seg[e] >= 0) continue;
                int f = H[e];
                if (!Conflict(f / 3, p)) continue;
                // the triangle of e is (u, w, p) with e = u -> w; after the flip p sees the two outer edges of the other triangle
                Flip(e, out int n1, out int n2);
                stack.Add(n1); stack.Add(n2);
            }
        }

        /// <summary>
        /// Flips the edge of half-edge e: triangles (a, b, c) and (b, a, d), e = a -> b, become (c, a, d) and (d, b, c). n1 and n2
        /// are the half-edges a -> d and d -> b, the former outer edges of the second triangle (opposite c).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void Flip(int e, out int n1, out int n2)
        {
            var V = this.V; var H = this.H; var Seg = this.Seg; var leaving = this.leaving;
            Debug.Assert(e >= 0);
            int t = (int)((uint)e / 3u), tb = 3 * t, r = e - tb;
            int e1 = r == 2 ? tb : e + 1;
            int e2 = r == 0 ? tb + 2 : e - 1;
            int f = H[e];
            Debug.Assert(f >= 0);
            int t2 = (int)((uint)f / 3u), tb2 = 3 * t2, r2 = f - tb2;
            int f1 = r2 == 2 ? tb2 : f + 1;
            int f2 = r2 == 0 ? tb2 + 2 : f - 1;

            int a = V[e], b = V[e1], c = V[e2], d = V[f2];
            int hbc = H[e1], hca = H[e2], had = H[f1], hdb = H[f2];
            int sbc = Seg[e1], sca = Seg[e2], sad = Seg[f1], sdb = Seg[f2];

            V[tb] = c; V[tb + 1] = a; V[tb + 2] = d;
            V[tb2] = d; V[tb2 + 1] = b; V[tb2 + 2] = c;

            // Join(tb, hca, sca);        // c-a
            H[tb] = hca; H[hca] = tb; Seg[tb] = sca; Seg[hca] = sca;
            // Join(tb + 1, had, sad);    // a-d
            H[tb + 1] = had; H[had] = tb + 1; Seg[tb + 1] = sad; Seg[had] = sad;
            // Join(tb + 2, tb2 + 2, -1); // d-c with c-d
            H[tb + 2] = tb2 + 2; H[tb2 + 2] = tb + 2; Seg[tb + 2] = -1; Seg[tb2 + 2] = -1;
            // Join(tb2, hdb, sdb);       // d-b
            H[tb2] = hdb; H[hdb] = tb2; Seg[tb2] = sdb; Seg[hdb] = sdb;
            // Join(tb2 + 1, hbc, sbc);   // b-c
            H[tb2 + 1] = hbc; H[hbc] = tb2 + 1; Seg[tb2 + 1] = sbc; Seg[hbc] = sbc;

            // Exact final leaving[] writes of Touch(t); Touch(t2) (a, b, c, d are 4 distinct quad vertices;
            // Touch(t2) overwrites leaving[c] -> tb2 + 2 and leaving[d] -> tb2).
            // the flipped edge is unconstrained, so the tags of the two triangles stay as they were; while a split has lifted a
            // constraint, a flip may cross the boundary and leave a wrong tag, which the refiner's Collect assigns anew
            int inf = Infinite;
            if (a != inf) leaving[a] = tb + 1;
            if (b != inf) leaving[b] = tb2 + 1;
            if (c != inf) leaving[c] = tb2 + 2;
            if (d != inf) leaving[d] = tb2;

            var dirty = Dirty;
            if (dirty != null) { dirty.Add(t); dirty.Add(t2); }
            n1 = tb + 1; n2 = tb2;
        }

        // ---------------------------------------------------------------- edges and segments

        /// <summary> the half-edge from u to w, or -1 </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int FindEdge(int u, int w)
        {
            int start = leaving[u];
            if (start < 0) return -1;
            var V = this.V; var H = this.H;
            int limit = TriangleSlots * 3;
            int e = start;
            int guard = 0;
            do {
                int t = (int)((uint)e / 3u), tb = 3 * t, r = e - tb;
                if (V[r == 2 ? tb : e + 1] == w) return e;
                e = H[r == 0 ? tb + 2 : e - 1];
                if (++guard > limit) throw new InvalidOperationException("DelaunayKernel2: the star of a vertex is not closed");
            } while (e != start);
            return -1;
        }

        /// <summary> the number of edges at a vertex above which a segment is better walked from its other end </summary>
        internal const int HubEdges = 64;

        /// <summary> more than <see cref="HubEdges"/> edges leave u (looks at no more than that many) </summary>
        internal bool IsHub(int u)
        {
            int start = leaving[u];
            if (start < 0) return false;
            var H = this.H;
            int e = start, edges = 0;
            do {
                if (++edges > HubEdges) return true;
                e = H[e % 3 == 0 ? e + 2 : e - 1];
            } while (e != start);
            return false;
        }

        /// <summary> the canonical first half-edge leaving u (matches the start of <see cref="Star(int)"/>), or -1 </summary>
        internal int LeavingEdge(int u) => leaving[u];

        /// <summary> the half-edges leaving u, counter-clockwise (struct enumerator: zero allocation in foreach) </summary>
        internal StarEnumerable Star(int u) => new StarEnumerable(H, leaving[u]);

        internal readonly struct StarEnumerable : IEnumerable<int>
        {
            readonly int[] h;
            readonly int start;
            internal StarEnumerable(int[] h, int start) { this.h = h; this.start = start; }
            public StarEnumerator GetEnumerator() => new StarEnumerator(h, start);
            IEnumerator<int> IEnumerable<int>.GetEnumerator() => GetEnumerator();
            System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => GetEnumerator();
        }

        internal struct StarEnumerator : IEnumerator<int>
        {
            readonly int[] h;
            readonly int start;
            int current;
            int state;   // 0 = before first, 1 = active, 2 = done

            internal StarEnumerator(int[] h, int start)
            {
                this.h = h;
                this.start = start;
                current = -1;
                state = start < 0 ? 2 : 0;
            }

            public int Current => current;
            object System.Collections.IEnumerator.Current => current;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool MoveNext()
            {
                if (state == 0) {
                    current = start;
                    state = 1;
                    return true;
                }
                if (state == 1) {
                    int next = h[Prev(current)];
                    if (next == start) {
                        state = 2;
                        return false;
                    }
                    current = next;
                    return true;
                }
                return false;
            }

            public void Reset() { current = -1; state = start < 0 ? 2 : 0; }
            public void Dispose() { }
        }

        internal Vector2d Point(int v) => Pts[v];
        internal int OrientV(int a, int b, int c) => Orient(a, b, c);

        // reusable scratch buffers for RecoverEdge and RestoreDelaunay (no per-call heap churn)
        readonly List<int> cavSlots = new List<int>();
        readonly List<int> cavRightEdges = new List<int>();
        readonly List<int> cavLeftEdges = new List<int>();
        int[] restoreHeBuf = new int[64];
        int[] restoreUBuf = new int[64];
        int[] restoreVBuf = new int[64];
        int restoreCount;
        int[] earPrev = new int[32], earNext = new int[32], earQueue = new int[32];
        bool[] earQueued = new bool[32];

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        void PushRestore(int he, int u, int v)
        {
            int n = restoreCount;
            if (n == restoreHeBuf.Length) GrowRestore(n + 1);
            restoreHeBuf[n] = he;
            restoreUBuf[n] = u;
            restoreVBuf[n] = v;
            restoreCount = n + 1;
        }

        void GrowRestore(int needed)
        {
            int cap = restoreHeBuf.Length;
            while (cap < needed) cap <<= 1;
            Array.Resize(ref restoreHeBuf, cap);
            Array.Resize(ref restoreUBuf, cap);
            Array.Resize(ref restoreVBuf, cap);
        }

        void EnsureEarCapacity(int m)
        {
            if (earPrev.Length >= m) return;
            int cap = Math.Max(m, 2 * earPrev.Length);
            earPrev = new int[cap];
            earNext = new int[cap];
            earQueue = new int[cap];
            earQueued = new bool[cap];
        }

        // For small cavities (k <= threshold), half-edge-tracked Sloan flips do O(1) work with zero array allocation and preserve
        // exact legacy slot order; above the threshold (or in tests), deterministic linear-time simplified earcut takes over.
        [ThreadStatic] internal static int CavityEarcutThresholdForTests;
        [ThreadStatic] internal static bool SkipEarcutRestoreForTests;
        const int DefaultCavityEarcutThreshold = 64;

        int[] sloanHeBuf = new int[64];
        int[] sloanABuf = new int[64];
        int[] sloanBBuf = new int[64];

        void EnsureSloanCapacity(int needed)
        {
            if (sloanHeBuf.Length >= needed) return;
            int cap = sloanHeBuf.Length;
            while (cap < needed) cap <<= 1;
            sloanHeBuf = new int[cap];
            sloanABuf = new int[cap];
            sloanBBuf = new int[cap];
        }

        /// <summary>
        /// Makes u-w an edge, given that every edge it crosses is unconstrained, then restores the constrained Delaunay property
        /// of the new edges by Lawson's flips (Lawson 1977). Small cavities use half-edge-tracked Sloan flips (Sloan 1993);
        /// larger cavities remove the crossed triangles and retriangulate both half-cavities in deterministic linear time by
        /// simplified earcut (Livesu, Cherchi, Scateni, Attene 2022, IEEE TVCG 28(12):5172-5177).
        /// <paramref name="crossed"/> holds the crossed unconstrained half-edges in order from u to w (oriented right -> left).
        /// Returns the half-edge u -> w.
        /// </summary>
        internal int RecoverEdge(int u, int w, List<int> crossed)
        {
            int k = crossed.Count;
            if (k == 0) throw new InvalidOperationException("DelaunayKernel2: segment recovery received no crossed edges");
            int threshold = CavityEarcutThresholdForTests > 0 ? CavityEarcutThresholdForTests : (CavityEarcutThresholdForTests < 0 ? 0 : DefaultCavityEarcutThreshold);
            if (k <= threshold) return RecoverEdgeSloan(u, w, crossed);
            return RecoverEdgeCavity(u, w, crossed);
        }

        [MethodImpl(JitHints.Optimize)]
        int RecoverEdgeSloan(int u, int w, List<int> crossed)
        {
            int k = crossed.Count;
            var V = this.V; var H = this.H; var Pts = this.Pts;
            int maxHe = 3 * TriangleSlots;

            // Fast path for a single crossed edge (k == 1): one convex flip yields u -> w with empty restore queue.
            if (k == 1) {
                int e = crossed[0];
                if ((uint)e < (uint)maxHe) {
                    int t = (int)((uint)e / 3u), tb = 3 * t, r = e - tb;
                    int e1 = r == 2 ? tb : e + 1;
                    int e2 = r == 0 ? tb + 2 : e - 1;
                    int f = H[e];
                    int t2 = (int)((uint)f / 3u), tb2 = 3 * t2, r2 = f - tb2;
                    int f2 = r2 == 0 ? tb2 + 2 : f - 1;
                    int c = V[e2], d = V[f2];
                    if ((c == u && d == w) || (c == w && d == u)) {
                        int a = V[e], b = V[e1];
                        var pc = Pts[c]; var pd = Pts[d];
                        if (ExactPredicates.Orient2d(pc, pd, Pts[a]) < 0
                            && ExactPredicates.Orient2d(pc, pd, Pts[b]) > 0) {
                            Flip(e, out _, out _);
                            int newHe = tb2 + 2;
                            return c == u ? newHe : H[newHe];
                        }
                    }
                }
            }

            // Every loop iteration dequeues 1 entry and enqueues at most 1, so the ring occupancy never exceeds k.
            EnsureSloanCapacity(k);
            var qHe = sloanHeBuf; var qA = sloanABuf; var qB = sloanBBuf;
            int mask = qHe.Length - 1;
            restoreCount = 0;
            for (int i = 0; i < k; ++i) {
                int h = crossed[i];
                int ht = (int)((uint)h / 3u), htb = 3 * ht;
                int h1 = h - htb == 2 ? htb : h + 1;
                qHe[i] = h;
                qA[i] = V[h];
                qB[i] = V[h1];
            }
            int qHead = 0, qTail = k & mask, qCount = k;
            var pu = Pts[u]; var pw = Pts[w];
            long guard = 0, limit = 64L * (k + 4) * (k + 4);
            int uwHe = -1;
            while (qCount > 0) {
                if (++guard > limit) throw new InvalidOperationException("DelaunayKernel2: segment recovery does not terminate");
                int e = qHe[qHead], a0 = qA[qHead], b0 = qB[qHead];
                qHead = (qHead + 1) & mask;
                --qCount;

                int t, tb, r, e1;
                if ((uint)e < (uint)maxHe) {
                    t = (int)((uint)e / 3u); tb = 3 * t; r = e - tb;
                    e1 = r == 2 ? tb : e + 1;
                    if (V[e] != a0 || V[e1] != b0) {
                        e = FindEdge(a0, b0);
                        if (e < 0) continue;   // flipped away meanwhile
                        t = (int)((uint)e / 3u); tb = 3 * t; r = e - tb;
                        e1 = r == 2 ? tb : e + 1;
                    }
                } else {
                    e = FindEdge(a0, b0);
                    if (e < 0) continue;       // flipped away meanwhile
                    t = (int)((uint)e / 3u); tb = 3 * t; r = e - tb;
                    e1 = r == 2 ? tb : e + 1;
                }
                int e2 = r == 0 ? tb + 2 : e - 1;
                int f = H[e];
                int t2 = (int)((uint)f / 3u), tb2 = 3 * t2, r2 = f - tb2;
                int f2 = r2 == 0 ? tb2 + 2 : f - 1;
                int a = V[e], b = V[e1], c = V[e2], d = V[f2];
                // the quadrilateral a, d, b, c is strictly convex iff c and d lie on opposite sides of a-b (given) and a, b on
                // opposite sides of c-d
                var pc = Pts[c]; var pd = Pts[d];
                if (ExactPredicates.Orient2d(pc, pd, Pts[a]) >= 0 || ExactPredicates.Orient2d(pc, pd, Pts[b]) <= 0) {
                    qHe[qTail] = e; qA[qTail] = a0; qB[qTail] = b0;
                    qTail = (qTail + 1) & mask;
                    ++qCount;
                    continue;
                }
                Flip(e, out _, out _);
                // after Flip(e): 3*t2 + 2 is c -> d (twin 3*t + 2 is d -> c)
                int newHe = tb2 + 2;
                if (c == u && d == w) { uwHe = newHe; continue; }
                if (c == w && d == u) { uwHe = H[newHe]; continue; }
                if (c != u && c != w && d != u && d != w) {
                    int oc = ExactPredicates.Orient2d(pu, pw, pc);
                    if (oc != 0 && oc * ExactPredicates.Orient2d(pu, pw, pd) < 0) {
                        qHe[qTail] = newHe; qA[qTail] = c; qB[qTail] = d;
                        qTail = (qTail + 1) & mask;
                        ++qCount;
                        continue;
                    }
                }
                PushRestore(newHe, c, d);
            }
            if (uwHe < 0 || V[uwHe] != u || V[Next(uwHe)] != w) {
                uwHe = FindEdge(u, w);
                if (uwHe < 0) throw new InvalidOperationException("DelaunayKernel2: segment recovery failed");
            }
            RestoreDelaunayPending(u, w);
            if (V[uwHe] == u && V[Next(uwHe)] == w) return uwHe;
            return FindEdge(u, w);
        }

        int RecoverEdgeCavity(int u, int w, List<int> crossed)
        {
            int k = crossed.Count;
            cavSlots.Clear();
            cavRightEdges.Clear();
            cavLeftEdges.Clear();

            int h0 = crossed[0];
            int t0 = h0 / 3;
            if (IsGhost(t0)) throw new InvalidOperationException("DelaunayKernel2: segment recovery crossed a ghost triangle");
            int tag = Tag[t0];
            cavSlots.Add(t0);
            // T_0 = (u, r_0, l_0) with h0 = r_0 -> l_0: Prev(h0) is u -> r_0 (right boundary), Next(h0) is l_0 -> u (left boundary)
            cavRightEdges.Add(Prev(h0));
            cavLeftEdges.Add(Next(h0));

            for (int i = 0; i < k; ++i) {
                int g = H[crossed[i]];
                int ti = g / 3;
                if (IsGhost(ti)) throw new InvalidOperationException("DelaunayKernel2: segment recovery crossed a ghost triangle");
                cavSlots.Add(ti);
                if (i + 1 < k) {
                    int hNext = crossed[i + 1];
                    if (hNext == Next(g)) {
                        // next crossed edge is right -> v, so Prev(g) = v -> left is on the left boundary
                        cavLeftEdges.Add(Prev(g));
                    } else if (hNext == Prev(g)) {
                        // next crossed edge is v -> left, so Next(g) = right -> v is on the right boundary
                        cavRightEdges.Add(Next(g));
                    } else {
                        throw new InvalidOperationException("DelaunayKernel2: crossed half-edges are not contiguous");
                    }
                } else {
                    // T_k = (left_{k-1}, right_{k-1}, w): Next(g) = right_{k-1} -> w (right), Prev(g) = w -> left_{k-1} (left)
                    cavRightEdges.Add(Next(g));
                    cavLeftEdges.Add(Prev(g));
                }
            }

            // mark the cavity triangle slots so uncrossed edges shared between two cavity triangles (hanging edges) are detected
            EnsureMark();
            if (stamp == int.MaxValue) { Array.Clear(mark, 0, mark.Length); stamp = 0; }
            int cavStamp = ++stamp;
            for (int i = 0; i < cavSlots.Count; ++i) mark[cavSlots[i]] = cavStamp;

            // cavLeftEdges was collected from u towards w with each edge oriented towards u; reverse it for CCW order w -> ... -> u
            cavLeftEdges.Reverse();

            // snapshot boundary metadata before any cavity slot is overwritten
            int rCount = cavRightEdges.Count, lCount = cavLeftEdges.Count;
            int[] rVerts = new int[rCount + 1], rState = new int[rCount], rTwin = new int[rCount], rSeg = new int[rCount];
            SnapshotChain(cavRightEdges, cavStamp, rVerts, rState, rTwin, rSeg);
            int[] lVerts = new int[lCount + 1], lState = new int[lCount], lTwin = new int[lCount], lSeg = new int[lCount];
            SnapshotChain(cavLeftEdges, cavStamp, lVerts, lState, lTwin, lSeg);

            restoreCount = 0;
            Dictionary<int, int> internalMates = null;
            int slotCursor = 0;
            int baseRight = TriangulateHalfCavity(rVerts, rState, rTwin, rSeg, tag, ref slotCursor, ref internalMates);
            int baseLeft = TriangulateHalfCavity(lVerts, lState, lTwin, lSeg, tag, ref slotCursor, ref internalMates);
            if (slotCursor != cavSlots.Count)
                throw new InvalidOperationException("DelaunayKernel2: cavity retriangulation slot count mismatch");
            if (internalMates != null && internalMates.Count != 0)
                throw new InvalidOperationException("DelaunayKernel2: unmatched internal cavity mate");

            // join the recovered segment u -> w (baseLeft) with w -> u (baseRight)
            Join(baseLeft, baseRight, -1);

            if (!SkipEarcutRestoreForTests) RestoreDelaunayPending(u, w);
            if (V[baseLeft] == u && V[Next(baseLeft)] == w) return baseLeft;
            int result = FindEdge(u, w);
            if (result < 0) throw new InvalidOperationException("DelaunayKernel2: segment recovery failed");
            return result;
        }

        void SnapshotChain(List<int> edges, int cavStamp, int[] verts, int[] state, int[] twin, int[] seg)
        {
            verts[0] = V[edges[0]];
            for (int i = 0; i < edges.Count; ++i) {
                int e = edges[i];
                int f = H[e];
                verts[i + 1] = V[Next(e)];
                twin[i] = f;
                seg[i] = Seg[e];
                // negative state encodes an original cavity half-edge whose twin also lies inside the cavity (a hanging edge)
                state[i] = mark[f / 3] == cavStamp ? ~e : f;
            }
        }

        /// <summary>
        /// Triangulates a weakly-visible half-cavity polygon (CCW, base edge verts[m-1] -> verts[0]) in deterministic O(m) time
        /// by cutting strictly convex internal vertices (Livesu, Cherchi, Scateni, Attene 2022). Returns the half-edge along the
        /// base edge verts[m-1] -> verts[0].
        /// </summary>
        int TriangulateHalfCavity(int[] verts, int[] state, int[] twin, int[] seg, int tag, ref int slotCursor, ref Dictionary<int, int> internalMates)
        {
            int m = verts.Length;
            EnsureEarCapacity(m);
            for (int i = 0; i < m; ++i) {
                earPrev[i] = i == 0 ? m - 1 : i - 1;
                earNext[i] = i == m - 1 ? 0 : i + 1;
                earQueued[i] = false;
            }

            int qHead = 0, qTail = 0;
            for (int i = 1; i < m - 1; ++i) {
                if (Orient(verts[i - 1], verts[i], verts[i + 1]) > 0) {
                    earQueue[qTail++] = i;
                    if (qTail == m) qTail = 0;
                    earQueued[i] = true;
                }
            }

            int remaining = m;
            while (remaining > 3) {
                if (qHead == qTail)
                    throw new InvalidOperationException("DelaunayKernel2: cavity half-polygon has no internal ear");
                int ib = earQueue[qHead++];
                if (qHead == m) qHead = 0;
                earQueued[ib] = false;
                int ia = earPrev[ib], ic = earNext[ib];
                // By Livesu et al. 2022 (Lemma 1), every strictly convex internal vertex of a weakly-visible half-cavity
                // is an empty ear, so cutting an adjacent ear strictly decreases interior angles (0 < theta' < theta < pi)
                // and never turns an already-queued vertex reflex or collinear.

                int t = cavSlots[slotCursor++];
                int a = verts[ia], b = verts[ib], c = verts[ic];
                SetTriangle(t, a, b, c);
                Tag[t] = tag;
                AttachCavityEdge(3 * t, ia, state, twin, seg, ref internalMates);
                AttachCavityEdge(3 * t + 1, ib, state, twin, seg, ref internalMates);
                // the new diagonal c -> a (half-edge 3*t + 2) borders the remaining polygon's edge ia -> ic
                state[ia] = 3 * t + 2;
                seg[ia] = -1;
                earNext[ia] = ic;
                earPrev[ic] = ia;
                PushRestore(3 * t + 2, c, a);
                Touch(t);
                if (Dirty != null) Dirty.Add(t);
                --remaining;

                if (ia != 0 && ia != m - 1 && !earQueued[ia] && Orient(verts[earPrev[ia]], verts[ia], verts[earNext[ia]]) > 0) {
                    earQueue[qTail++] = ia;
                    if (qTail == m) qTail = 0;
                    earQueued[ia] = true;
                }
                if (ic != 0 && ic != m - 1 && !earQueued[ic] && Orient(verts[earPrev[ic]], verts[ic], verts[earNext[ic]]) > 0) {
                    earQueue[qTail++] = ic;
                    if (qTail == m) qTail = 0;
                    earQueued[ic] = true;
                }
            }

            int mid = earNext[0];
            int aLast = verts[0], bLast = verts[mid], cLast = verts[m - 1];
            if (Orient(aLast, bLast, cLast) <= 0)
                throw new InvalidOperationException("DelaunayKernel2: last cavity triangle is degenerate");
            int tLast = cavSlots[slotCursor++];
            SetTriangle(tLast, aLast, bLast, cLast);
            Tag[tLast] = tag;
            AttachCavityEdge(3 * tLast, 0, state, twin, seg, ref internalMates);
            AttachCavityEdge(3 * tLast + 1, mid, state, twin, seg, ref internalMates);
            Touch(tLast);
            if (Dirty != null) Dirty.Add(tLast);
            return 3 * tLast + 2;
        }

        void AttachCavityEdge(int newHe, int edgeIdx, int[] state, int[] twin, int[] seg, ref Dictionary<int, int> internalMates)
        {
            int st = state[edgeIdx];
            if (st >= 0) {
                Join(newHe, st, seg[edgeIdx]);
                return;
            }
            int origE = ~st;
            int origTwin = twin[edgeIdx];
            int s = seg[edgeIdx];
            if (internalMates == null) internalMates = new Dictionary<int, int>();
            if (internalMates.TryGetValue(origTwin, out int mateNew)) {
                internalMates.Remove(origTwin);
                Join(newHe, mateNew, s);
                if (s < 0) {
                    PushRestore(newHe, V[newHe], V[Next(newHe)]);
                }
            } else {
                internalMates[origE] = newHe;
            }
        }

        /// <summary>
        /// Lawson's flips starting from a single known half-edge e (used right after unconstraining it).
        /// </summary>
        internal void RestoreDelaunayEdge(int e)
        {
            restoreCount = 0;
            PushRestore(e, V[e], V[Next(e)]);
            RestoreDelaunayPending(-1, -1);
        }

        /// <summary>
        /// Lawson's flips over the given edges and whatever they touch, until every unconstrained real edge among them is locally
        /// Delaunay; the edge skipU-skipW (about to become constrained) is never flipped. Terminates (Lawson 1977).
        /// </summary>
        internal void RestoreDelaunay(IEnumerable<long> edges, int skipU = -1, int skipW = -1)
        {
            restoreCount = 0;
            foreach (long key in edges) {
                PushRestore(-1, (int)(key >> 32), (int)(key & 0xffffffff));
            }
            RestoreDelaunayPending(skipU, skipW);
        }

        [MethodImpl(JitHints.Optimize)]
        void RestoreDelaunayPending(int skipU, int skipW)
        {
            int sp = restoreCount;
            if (sp == 0) return;
            restoreCount = 0;
            var V = this.V; var H = this.H; var Seg = this.Seg; var Pts = this.Pts;
            int inf = Infinite;
            int maxHe = 3 * TriangleSlots;
            var rHe = restoreHeBuf; var rU = restoreUBuf; var rV = restoreVBuf;
            long flips = 0, flipLimit = 64L * (TriangleSlots + 16);
            while (sp > 0) {
                --sp;
                int e = rHe[sp], a0 = rU[sp], b0 = rV[sp];
                if ((a0 == skipU && b0 == skipW) || (a0 == skipW && b0 == skipU)) continue;
                int t, tb, r;
                if ((uint)e < (uint)maxHe) {
                    t = (int)((uint)e / 3u); tb = 3 * t; r = e - tb;
                    int e1 = r == 2 ? tb : e + 1;
                    if (V[e] != a0 || V[e1] != b0) {
                        e = FindEdge(a0, b0);
                        if (e < 0) continue;
                        t = (int)((uint)e / 3u); tb = 3 * t; r = e - tb;
                    }
                } else {
                    e = FindEdge(a0, b0);
                    if (e < 0) continue;
                    t = (int)((uint)e / 3u); tb = 3 * t; r = e - tb;
                }
                if (Seg[e] >= 0) continue;
                int f = H[e];
                int t2 = (int)((uint)f / 3u), tb2 = 3 * t2, r2 = f - tb2;
                int e2 = r == 0 ? tb + 2 : e - 1;
                int f2 = r2 == 0 ? tb2 + 2 : f - 1;
                int c = V[e2], d = V[f2];
                // t = (a0, b0, c) and t2 = (b0, a0, d), so IsGhost(t) || IsGhost(t2) iff any of {a0, b0, c, d} is Infinite.
                if ((a0 == inf) | (b0 == inf) | (c == inf) | (d == inf)) continue;
                if (ExactPredicates.InCircle(Pts[a0], Pts[b0], Pts[c], Pts[d]) <= 0) continue;
                if (++flips > flipLimit) throw new InvalidOperationException("DelaunayKernel2: flips do not terminate");
                Flip(e, out _, out _);
                // after Flip(e): t = (c, a0, d), t2 = (d, b0, c)
                if (sp + 4 > rHe.Length) {
                    GrowRestore(sp + 4);
                    rHe = restoreHeBuf; rU = restoreUBuf; rV = restoreVBuf;
                }
                int e0 = tb, e1n = tb + 1, e2n = tb2, e3 = tb2 + 1;
                if (Seg[e0] < 0) { rHe[sp] = e0; rU[sp] = c; rV[sp] = a0; ++sp; }
                if (Seg[e1n] < 0) { rHe[sp] = e1n; rU[sp] = a0; rV[sp] = d; ++sp; }
                if (Seg[e2n] < 0) { rHe[sp] = e2n; rU[sp] = d; rV[sp] = b0; ++sp; }
                if (Seg[e3] < 0) { rHe[sp] = e3; rU[sp] = b0; rV[sp] = c; ++sp; }
            }
        }

        /// <summary> for tests: whether the last constrained tie pass took the small-tie path (below SmallTieCap) </summary>
        internal bool LastConstrainedCanonicalizeUsedSmallTiePath;
        /// <summary> for tests: number of unconstrained cocircular interior edges resolved in the last constrained pass </summary>
        internal int LastConstrainedTieEdgeCount;

        /// <summary> every unconstrained real edge that is not locally Delaunay, as a key </summary>
        internal List<long> NonDelaunayEdges()
        {
            var result = new List<long>();
            for (int e = 0; e < 3 * TriangleSlots; ++e) {
                int f = H[e];
                if (f < e || Seg[e] >= 0 || IsGhost(e / 3) || IsGhost(f / 3)) continue;
                int a0 = V[e], b0 = V[Next(e)], c = V[Next(Next(e))], d = V[Next(Next(f))];
                if (ExactPredicates.InCircle(Point(a0), Point(b0), Point(c), Point(d)) > 0) result.Add(Key(a0, b0));
            }
            return result;
        }

        /// <summary>
        /// Fused verification and tie-canonicalization pass for the constrained phase: finds all non-Delaunay
        /// unconstrained real edges; when none exist, canonicalizes every connected unconstrained cocircular cell to
        /// the fan from its lexicographically smallest vertex in (x, y) (equivalent to paraboloid symbolic perturbation).
        /// Costs zero extra InCircle evaluations and zero extra tie allocations when no cocircular ties exist.
        /// </summary>
        internal List<long> VerifyAndCanonicalizeConstrainedTies()
        {
            LastConstrainedCanonicalizeUsedSmallTiePath = false;
            LastConstrainedTieEdgeCount = 0;
            var result = new List<long>();
            int slots = TriangleSlots;
            int smallCap = Math.Min(SmallTieCap, int.MaxValue / 2);
            int[] parent = null;
            int[] tieEdges = null;
            int ties = 0;
            for (int e = 0; e < 3 * slots; ++e) {
                int f = H[e];
                int t = e / 3;
                int t2 = f / 3;
                if (f < e || Seg[e] >= 0 || IsGhost(t) || IsGhost(t2)) continue;
                int a0 = V[e], b0 = V[Next(e)], c = V[Next(Next(e))], d = V[Next(Next(f))];
                int s = ExactPredicates.InCircle(Point(a0), Point(b0), Point(c), Point(d));
                if (s > 0) {
                    result.Add(Key(a0, b0));
                } else if (s == 0 && result.Count == 0) {
                    if (parent == null) {
                        if (ties < smallCap) {
                            if (tieEdges == null) tieEdges = new int[32];
                            else if (2 * ties == tieEdges.Length) Array.Resize(ref tieEdges, Math.Min(2 * smallCap, 2 * tieEdges.Length));
                            tieEdges[2 * ties] = t;
                            tieEdges[2 * ties + 1] = t2;
                        } else {
                            parent = new int[slots];
                            for (int j = 0; j < slots; ++j) parent[j] = j;
                            for (int j = 0; j < ties; ++j) Union(parent, tieEdges[2 * j], tieEdges[2 * j + 1]);
                            tieEdges = null;
                            Union(parent, t, t2);
                        }
                    } else {
                        Union(parent, t, t2);
                    }
                    ++ties;
                }
            }
            if (result.Count == 0 && ties > 0) {
                LastConstrainedTieEdgeCount = ties;
                if (parent == null) {
                    LastConstrainedCanonicalizeUsedSmallTiePath = true;
                    CanonicalizeSmallTiesConstrained(tieEdges, ties);
                } else {
                    CanonicalizeDenseTiesConstrained(parent);
                }
            }
            return result;
        }

        void CanonicalizeDenseTiesConstrained(int[] parent)
        {
            int slots = TriangleSlots;
            var V = this.V;
            int inf = Infinite;
            var count = new int[slots + 2];
            int realCount = 0;
            for (int t = 0, i = 0; t < slots; ++t, i += 3) {
                if (V[i] == inf || V[i + 1] == inf || V[i + 2] == inf) { parent[t] = -1; continue; }
                int r = Find(parent, t);
                parent[t] = r;
                count[r + 2]++;
                ++realCount;
            }
            for (int t = 0; t <= slots; ++t) count[t + 1] += count[t];
            var members = new int[realCount];
            for (int t = 0; t < slots; ++t) {
                int r = parent[t];
                if (r >= 0) members[count[r + 1]++] = t;
            }
            for (int root = 0; root < slots; ++root) {
                int from = count[root], to = count[root + 1];
                if (to - from < 2) continue;
                FanConstrained(parent, root, members, from, to, false);
            }
        }

        void CanonicalizeSmallTiesConstrained(int[] tieEdges, int ties)
        {
            EnsureMark();
            if (stamp >= int.MaxValue - 1) { Array.Clear(mark, 0, mark.Length); stamp = 0; }
            int st = ++stamp;
            var markArr = mark;
            var localTri = new int[Math.Min(TriangleSlots, 2 * ties)];
            int m = 0;
            for (int k = 0; k < ties; ++k) {
                int a = tieEdges[2 * k], b = tieEdges[2 * k + 1];
                if (markArr[a] != st) { markArr[a] = st; localTri[m++] = a; }
                if (markArr[b] != st) { markArr[b] = st; localTri[m++] = b; }
            }
            Array.Sort(localTri, 0, m);
            for (int i = 0; i < m; ++i) markArr[localTri[i]] = ~i;
            try {
                var parent = new int[m];
                for (int i = 0; i < m; ++i) parent[i] = i;
                for (int k = 0; k < ties; ++k)
                    Union(parent, ~markArr[tieEdges[2 * k]], ~markArr[tieEdges[2 * k + 1]]);
                var count = new int[m + 2];
                for (int i = 0; i < m; ++i) {
                    int r = Find(parent, i);
                    parent[i] = r;
                    count[r + 2]++;
                }
                for (int i = 0; i <= m; ++i) count[i + 1] += count[i];
                var members = new int[m];
                for (int i = 0; i < m; ++i)
                    members[count[parent[i] + 1]++] = localTri[i];
                for (int root = 0; root < m; ++root) {
                    int from = count[root], to = count[root + 1];
                    if (to - from < 2) continue;
                    FanConstrained(parent, root, members, from, to, true);
                }
            } finally {
                for (int i = 0; i < m; ++i) markArr[localTri[i]] = 0;
            }
        }

        void FanConstrained(int[] parent, int root, int[] members, int from, int to, bool small)
        {
            // Constraint crossings create vertices >= N + 1, so startAt must cover VertexCount, not just N + 1.
            EnsureStartAt(VertexCount);
            var V = this.V; var H = this.H; var Seg = this.Seg;
            var markArr = mark;
            var sAt = startAt; var tV = tmpV; var tOut = tmpOut;
            int start = -1, nb = 0;
            for (int m = from; m < to; ++m) {
                int b0 = 3 * members[m];
                for (int k = 0; k < 3; ++k) {
                    int e = b0 + k, f = H[e];
                    int t2 = f / 3;
                    // VerifyAndCanonicalizeConstrainedTies unions only across Seg[e] < 0, and every constrained chord splits D(O_C).
                    if (small ? (markArr[t2] < 0 && parent[~markArr[t2]] == root) : (parent[t2] == root)) continue;
                    int u = V[e];
                    if (nb == tV.Length) { EnsureTemp(2 * nb); tV = tmpV; tOut = tmpOut; }
                    sAt[u] = nb;
                    tV[nb] = V[k == 2 ? b0 : e + 1];
                    tOut[nb] = f;
                    // Coordinate lex order (x, y) is invariant under BRIO, Option C partition, and crossing numbering.
                    if (start < 0 || Less(u, start)) start = u;
                    ++nb;
                }
            }
            int cells = to - from;
            if (nb != cells + 2) throw new InvalidOperationException("DelaunayKernel2: a cocircular cell is not a disk");
            int prevSlot = -1;
            int startIdx = sAt[start];
            int w1 = tV[startIdx];
            int firstOutside = tOut[startIdx];
            int cur = w1;
            for (int i = 0; i < cells; ++i) {
                int s = members[from + i];
                int curIdx = sAt[cur];
                int nxt = tV[curIdx];
                int sb = 3 * s;
                V[sb] = start; V[sb + 1] = cur; V[sb + 2] = nxt;
                int o1 = tOut[curIdx];
                Join(sb + 1, o1, Seg[o1]);
                if (i == 0) { Join(sb, firstOutside, Seg[firstOutside]); }
                else { Join(sb, 3 * prevSlot + 2, -1); }
                if (i == cells - 1) { int o2 = tOut[sAt[nxt]]; Join(sb + 2, o2, Seg[o2]); }
                Touch(s);
                prevSlot = s;
                cur = nxt;
            }
        }

        static long Key(int a, int b) => ((long)a << 32) | (uint)b;

        internal void SetConstraint(int e, int seg) { Seg[e] = seg; Seg[H[e]] = seg; }

        internal int NewConstraint(List<int> sources) => Sources.AddList(sources);

        internal int NewConstraint(int singleSource) => Sources.AddSingle(singleSource);

        internal void AddConstraintSource(int seg, int source) => Sources.AddSourceIfMissing(seg, source);

        /// <summary> removes the constraint of an edge (before a crossing or refinement split), returning a detached list of its sources </summary>
        internal List<int> Unconstrain(int e)
        {
            int s = Seg[e];
            Seg[e] = -1; Seg[H[e]] = -1;
            return s < 0 ? null : Sources[s].ToList();
        }

        /// <summary> removes the constraint of an edge without allocating a list for 1- or 2-source edges </summary>
        internal ConstraintSourceSlice UnconstrainSlice(int e)
        {
            int s = Seg[e];
            Seg[e] = -1; Seg[H[e]] = -1;
            return s < 0 ? default(ConstraintSourceSlice) : Sources[s];
        }

        /// <summary> Read-only view of a constraint edge's source indices without heap allocation for 1–2 sources. </summary>
        internal readonly struct ConstraintSourceSlice : IEnumerable<int>
        {
            // Inline source ids are stored as (id + 1) so default(ConstraintSourceSlice) has s0Plus1 == 0, s1Plus1 == 0 (Count == 0).
            readonly int s0Plus1, s1Plus1;
            readonly List<int> list;

            internal ConstraintSourceSlice(int s0, int s1)
            {
                s0Plus1 = s0 >= 0 ? s0 + 1 : 0;
                s1Plus1 = s1 >= 0 ? s1 + 1 : 0;
                list = null;
            }

            internal ConstraintSourceSlice(List<int> list)
            {
                s0Plus1 = 0;
                s1Plus1 = 0;
                this.list = list;
            }

            internal int Count => list != null ? list.Count : s1Plus1 > 0 ? 2 : s0Plus1 > 0 ? 1 : 0;

            internal int this[int index]
            {
                get {
                    if (list != null) return list[index];
                    if (index == 0 && s0Plus1 > 0) return s0Plus1 - 1;
                    if (index == 1 && s1Plus1 > 0) return s1Plus1 - 1;
                    throw new ArgumentOutOfRangeException(nameof(index));
                }
            }

            internal bool Contains(int value)
            {
                if (list != null) return list.Contains(value);
                if (value < 0) return false;
                int v1 = value + 1;
                return s0Plus1 == v1 || s1Plus1 == v1;
            }

            internal bool Any(Func<int, bool> predicate)
            {
                if (list != null) {
                    for (int i = 0; i < list.Count; ++i) if (predicate(list[i])) return true;
                    return false;
                }
                if (s0Plus1 > 0 && predicate(s0Plus1 - 1)) return true;
                if (s1Plus1 > 0 && predicate(s1Plus1 - 1)) return true;
                return false;
            }

            internal List<int> ToList()
            {
                if (list != null) {
                    var copy = new List<int>(list.Count);
                    for (int i = 0; i < list.Count; ++i) copy.Add(list[i]);
                    return copy;
                }
                if (s1Plus1 > 0) return new List<int>(2) { s0Plus1 - 1, s1Plus1 - 1 };
                if (s0Plus1 > 0) return new List<int>(1) { s0Plus1 - 1 };
                return new List<int>(0);
            }

            public Enumerator GetEnumerator() => new Enumerator(this);

            IEnumerator<int> IEnumerable<int>.GetEnumerator()
            {
                int n = Count;
                for (int i = 0; i < n; ++i) yield return this[i];
            }

            IEnumerator IEnumerable.GetEnumerator() => ((IEnumerable<int>)this).GetEnumerator();

            internal struct Enumerator
            {
                readonly ConstraintSourceSlice slice;
                readonly int count;
                int index;

                internal Enumerator(ConstraintSourceSlice slice)
                {
                    this.slice = slice;
                    count = slice.Count;
                    index = -1;
                }

                public int Current => slice[index];

                public bool MoveNext() => ++index < count;
            }
        }

        /// <summary>
        /// Compact storage for per-constraint source id lists: 1- and 2-source constraints (over 99% of edges on coastlines,
        /// parcel grids and crossings) are stored inline in two flat int arrays with zero per-edge heap objects; constraints
        /// with 3 or more sources spill to a lazily created overflow list while preserving exact insertion order.
        /// </summary>
        internal sealed class ConstraintSourceTable
        {
            int[] first = new int[0];
            int[] second = new int[0];
            int count;
            List<List<int>> multi;

            internal int Count => count;

            internal ConstraintSourceSlice this[int seg]
            {
                get {
                    if ((uint)seg >= (uint)count) throw new ArgumentOutOfRangeException(nameof(seg));
                    int s1 = second[seg];
                    if (s1 < -1) return new ConstraintSourceSlice(multi[-s1 - 2]);
                    return new ConstraintSourceSlice(first[seg], s1);
                }
            }

            int AllocSlot()
            {
                int id = count++;
                if (id >= first.Length) {
                    int cap = first.Length == 0 ? 16 : first.Length * 2;
                    Array.Resize(ref first, cap);
                    Array.Resize(ref second, cap);
                }
                return id;
            }

            internal int AddSingle(int singleSource)
            {
                if (singleSource < 0) throw new ArgumentOutOfRangeException(nameof(singleSource));
                int id = AllocSlot();
                first[id] = singleSource;
                second[id] = -1;
                return id;
            }

            internal int AddList(List<int> list)
            {
                int c = list != null ? list.Count : 0;
                for (int i = 0; i < c; ++i) if (list[i] < 0) throw new ArgumentOutOfRangeException(nameof(list));
                int id = AllocSlot();
                if (c == 0) {
                    first[id] = -1;
                    second[id] = -1;
                } else if (c == 1) {
                    first[id] = list[0];
                    second[id] = -1;
                } else if (c == 2) {
                    first[id] = list[0];
                    second[id] = list[1];
                } else {
                    if (multi == null) multi = new List<List<int>>();
                    int mi = multi.Count;
                    multi.Add(list);
                    first[id] = -1;
                    second[id] = -(mi + 2);
                }
                return id;
            }

            internal void AddSourceIfMissing(int seg, int src)
            {
                if ((uint)seg >= (uint)count) throw new ArgumentOutOfRangeException(nameof(seg));
                if (src < 0) throw new ArgumentOutOfRangeException(nameof(src));
                int s1 = second[seg];
                if (s1 == -1) {
                    int s0 = first[seg];
                    if (s0 < 0) { first[seg] = src; return; }
                    if (s0 == src) return;
                    second[seg] = src;
                    return;
                }
                if (s1 >= 0) {
                    int s0 = first[seg];
                    if (s0 == src || s1 == src) return;
                    var list = new List<int>(4) { s0, s1, src };
                    if (multi == null) multi = new List<List<int>>();
                    int mi = multi.Count;
                    multi.Add(list);
                    first[seg] = -1;
                    second[seg] = -(mi + 2);
                    return;
                }
                var existing = multi[-s1 - 2];
                if (!existing.Contains(src)) existing.Add(src);
            }

            internal int Copy(int seg)
            {
                if ((uint)seg >= (uint)count) throw new ArgumentOutOfRangeException(nameof(seg));
                int s1 = second[seg];
                int id = AllocSlot();
                if (s1 >= -1) {
                    first[id] = first[seg];
                    second[id] = s1;
                    return id;
                }
                var src = multi[-s1 - 2];
                var copy = new List<int>(src.Count);
                for (int i = 0; i < src.Count; ++i) copy.Add(src[i]);
                int mi = multi.Count;
                multi.Add(copy);
                first[id] = -1;
                second[id] = -(mi + 2);
                return id;
            }
        }
    }
}
