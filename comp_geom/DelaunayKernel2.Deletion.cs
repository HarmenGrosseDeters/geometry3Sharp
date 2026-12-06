// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Vertex deletion in the constrained phase. Removing a vertex p leaves the star-shaped polygon of its link; the triangles outside
    /// it keep their empty circumcircles (they were empty with p, so they are without it), so only the polygon is triangulated anew
    /// (Devillers 1999, "On deletion in Delaunay triangulations"). Here by ear clipping with exact orientations, then
    /// Lawson's flips inside it until every new edge is locally Delaunay: the flip algorithm turns any constrained triangulation into
    /// the constrained Delaunay one (Lawson 1977; for constraints Lee and Lin 1986, Chew 1989), and the polygon's edges stay locally
    /// Delaunay throughout, so the flips never leave it. The ear search is O(k^3) in the worst case; the degree of a vertex is small
    /// in practice, and Devillers' O(k log k) priority queue would not pay for its code.
    /// </summary>
    internal sealed partial class DelaunayKernel2
    {
        /// <summary>
        /// Deletes vertex p and restores the constrained Delaunay property. Only a made vertex can be deleted: one made by the
        /// constrained phase, or an input vertex whose input index (its representative, the smallest with its coordinates) is at least
        /// <paramref name="firstMadeInput"/> (on the snap grid, a hot pixel centre that snap rounding appended to the input). It must lie
        /// inside the hull (no ghost triangle at it), have no constrained edge and one tag on all its triangles; otherwise nothing
        /// changes and the result is false.
        /// <para>Triangle slots are renumbered: the star's k triangles become k - 2, and the last two slots move into the two freed
        /// ones. A caller that holds triangle ids must not call this; <see cref="Dirty"/>, if set, receives every slot written.</para>
        /// </summary>
        internal bool DeleteVertex(int p, int firstMadeInput = int.MaxValue)
        {
            if (leaving == null || p == N || p < 0 || p >= VertexCount || leaving[p] < 0) return false;
            if (p < N && Representative[p] < firstMadeInput) return false;
            // the star counter-clockwise: triangle i is (p, ring[i], ring[i + 1]); outer[i] is the half-edge outside it across
            // ring[i] -> ring[i + 1], with that edge's constraint
            var tris = new List<int>(); var ring = new List<int>(); var outer = new List<int>(); var outerSeg = new List<int>();
            int tag = Tag[leaving[p] / 3];
            foreach (int e in Star(p)) {
                int t = e / 3;
                if (Seg[e] >= 0 || IsGhost(t) || Tag[t] != tag) return false;
                tris.Add(t);
                ring.Add(V[Next(e)]);
                outer.Add(H[Next(e)]);
                outerSeg.Add(Seg[Next(e)]);
            }
            int k = ring.Count;
            if (k < 3) throw new InvalidOperationException("DelaunayKernel2: the star of a vertex has fewer than three triangles");
            // ear clipping of the polygon ring[0..k-1]: an ear (a, b, c) turns left strictly and holds no other polygon vertex in its
            // closed triangle (a vertex on the diagonal c-a blocks it, so no triangle is degenerate); a simple polygon always has one
            // (Meisters 1975). The first ear from the start of the ring (leaving[p]) is taken: deterministic, and with cocircular ties the
            // result depends on that start too, which the history of the triangulation fixes.
            var next = new int[k]; var prev = new int[k];
            // per polygon vertex i: the half-edge outside the polygon edge from i to next[i], and its constraint
            var edgeOut = new int[k]; var edgeSeg = new int[k];
            for (int i = 0; i < k; ++i) { next[i] = (i + 1) % k; prev[i] = (i + k - 1) % k; edgeOut[i] = outer[i]; edgeSeg[i] = outerSeg[i]; }
            var made = new List<int>(k - 2);
            var diagonals = new List<long>(k - 3);
            int left = k, at = 0, sinceEar = 0;
            while (left > 3) {
                int ia = prev[at], ib = at, ic = next[at];
                if (IsEar(ring, next, ia, ib, ic)) {
                    int t = tris[made.Count];
                    MakeTriangle(t, ring[ia], ring[ib], ring[ic], tag);
                    Join(3 * t, edgeOut[ia], edgeSeg[ia]);       // a -> b
                    Join(3 * t + 1, edgeOut[ib], edgeSeg[ib]);   // b -> c
                    // the remaining polygon's edge a -> c lies across c -> a of the ear
                    edgeOut[ia] = 3 * t + 2; edgeSeg[ia] = -1;
                    next[ia] = ic; prev[ic] = ia;
                    diagonals.Add(Key(ring[ia], ring[ic]));
                    made.Add(t);
                    --left; at = ic; sinceEar = 0;
                    continue;
                }
                at = next[at];
                if (++sinceEar > left) throw new InvalidOperationException("DelaunayKernel2: the link of a deleted vertex has no ear");
            }
            {
                int ia = prev[at], ib = at, ic = next[at];
                if (Orient(ring[ia], ring[ib], ring[ic]) <= 0) throw new InvalidOperationException("DelaunayKernel2: the last ear of a deleted vertex is degenerate");
                int t = tris[made.Count];
                MakeTriangle(t, ring[ia], ring[ib], ring[ic], tag);
                Join(3 * t, edgeOut[ia], edgeSeg[ia]);
                Join(3 * t + 1, edgeOut[ib], edgeSeg[ib]);
                Join(3 * t + 2, edgeOut[ic], edgeSeg[ic]);
                made.Add(t);
            }
            leaving[p] = -1;
            foreach (int t in made) { Touch(t); if (Dirty != null) Dirty.Add(t); }
            hint = made[0];
            // the two freed slots: the last slots move into them, the larger first (so a freed last slot is simply dropped)
            int f1 = tris[k - 2], f2 = tris[k - 1];
            ReleaseSlot(Math.Max(f1, f2));
            ReleaseSlot(Math.Min(f1, f2));
            RestoreDelaunay(diagonals);
            return true;
        }

        /// <summary>
        /// The buffers of <see cref="PrepareDeletion"/> and <see cref="CommitDeletion"/> (one per thread: the preparation writes only
        /// these). After a preparation: <see cref="M"/> replacement triangles in <see cref="TV"/> / <see cref="TH"/> (3 * M entries
        /// each), <see cref="Degree"/> = M + 2 boundary edges in <see cref="Outer"/> / <see cref="OuterSeg"/> / <see cref="Ring"/>
        /// </summary>
        internal sealed class DeletionScratch
        {
            internal readonly List<int> Tris = new List<int>(16), Ring = new List<int>(16);
            internal int[] Outer = new int[16], OuterSeg = new int[16], TV = new int[48], TH = new int[48];
            internal int[] Next = new int[16], Prev = new int[16], EdgeRef = new int[16];
            /// <summary> the replacement triangles </summary>
            internal int M;
            /// <summary> the star's triangle count (the polygon's boundary edges) </summary>
            internal int Degree => M + 2;
            /// <summary> the tag of the star's triangles </summary>
            internal int Tag;

            /// <summary> room for n boundary edges (keeps the entries) </summary>
            internal void Edges(int n)
            {
                if (Outer.Length >= n) return;
                int c = Math.Max(n, 2 * Outer.Length);
                Array.Resize(ref Outer, c); Array.Resize(ref OuterSeg, c); Array.Resize(ref Next, c); Array.Resize(ref Prev, c); Array.Resize(ref EdgeRef, c);
            }

            /// <summary> room for the replacement triangles of a star of deg triangles </summary>
            internal void Triangles(int deg)
            {
                if (TV.Length >= 3 * (deg - 2)) return;
                int c = Math.Max(3 * (deg - 2), 2 * TV.Length);
                TV = new int[c]; TH = new int[c];
            }
        }

        readonly DeletionScratch ownDeletionScratch = new DeletionScratch();

        /// <summary>
        /// Computes the exact Delaunay retriangulation of the star polygon of made vertex <paramref name="p"/> without
        /// modifying the triangulation or any field of this kernel (so threads with their own <paramref name="s"/> may prepare at the
        /// same time on an unchanged triangulation); false when the vertex cannot be deleted (a constraint at it, a ghost
        /// triangle, mixed tags, degree below 3 or above <paramref name="maxDegree"/>, or no ear).
        /// </summary>
        internal bool PrepareDeletion(int p, int maxDegree, DeletionScratch s)
        {
            if (leaving == null || p == N || p < 0 || p >= VertexCount || leaving[p] < 0) return false;
            if (p < N) return false;
            var tris = s.Tris; tris.Clear();
            var ring = s.Ring; ring.Clear();
            int tag = Tag[leaving[p] / 3];
            s.Tag = tag;
            int deg = 0;
            foreach (int e in Star(p)) {
                int t = e / 3;
                if (Seg[e] >= 0 || Seg[Prev(e)] >= 0 || IsGhost(t) || Tag[t] != tag) return false;
                if (deg + 1 > maxDegree) return false;
                s.Edges(deg + 1);
                tris.Add(t);
                ring.Add(V[Next(e)]);
                s.Outer[deg] = H[Next(e)];
                s.OuterSeg[deg] = Seg[Next(e)];
                ++deg;
            }
            if (deg < 3) return false;

            int m = deg - 2;
            s.M = m;
            s.Triangles(deg);
            var tV = s.TV; var tH = s.TH;
            var next = s.Next; var prev = s.Prev; var edgeRef = s.EdgeRef;

            // Ear-clip ring[0..deg-1] into m local triangles (exact orientations, deterministic from start of Star(p))
            for (int i = 0; i < deg; ++i) {
                next[i] = (i + 1) % deg;
                prev[i] = (i + deg - 1) % deg;
                edgeRef[i] = -(i + 1);
            }
            int left = deg, at = 0, sinceEar = 0, ti = 0;
            while (left > 3) {
                int ia = prev[at], ib = at, ic = next[at];
                if (IsEar(ring, next, ia, ib, ic)) {
                    int b3 = 3 * ti;
                    tV[b3] = ring[ia]; tV[b3 + 1] = ring[ib]; tV[b3 + 2] = ring[ic];
                    int r0 = edgeRef[ia], r1 = edgeRef[ib];
                    tH[b3] = r0; if (r0 >= 0) tH[r0] = b3;
                    tH[b3 + 1] = r1; if (r1 >= 0) tH[r1] = b3 + 1;
                    edgeRef[ia] = b3 + 2;
                    next[ia] = ic; prev[ic] = ia;
                    ++ti; --left; at = ic; sinceEar = 0;
                    continue;
                }
                at = next[at];
                if (++sinceEar > left) return false;
            }
            {
                int ia = prev[at], ib = at, ic = next[at];
                if (Orient(ring[ia], ring[ib], ring[ic]) <= 0) return false;
                int b3 = 3 * ti;
                tV[b3] = ring[ia]; tV[b3 + 1] = ring[ib]; tV[b3 + 2] = ring[ic];
                int r0 = edgeRef[ia], r1 = edgeRef[ib], r2 = edgeRef[ic];
                tH[b3] = r0; if (r0 >= 0) tH[r0] = b3;
                tH[b3 + 1] = r1; if (r1 >= 0) tH[r1] = b3 + 1;
                tH[b3 + 2] = r2; if (r2 >= 0) tH[r2] = b3 + 2;
            }

            // Local Lawson flips inside the pocket until every internal diagonal is locally Delaunay (exact)
            long maxFlips = (long)deg * deg;
            long flips = 0;
            bool flipped;
            do {
                flipped = false;
                for (int e = 0; e < 3 * m; ++e) {
                    int f = tH[e];
                    if (f < 0 || f < e) continue;
                    int e1 = Next(e), e2 = Prev(e);
                    int f1 = Next(f), f2 = Prev(f);
                    int a = tV[e], b = tV[e1], c = tV[e2], d = tV[f2];
                    if (ExactPredicates.InCircle(Point(a), Point(b), Point(c), Point(d)) <= 0) continue;
                    if (Orient(c, d, b) <= 0 || Orient(d, c, a) <= 0) continue;
                    if (++flips > maxFlips) return false;
                    int he1 = tH[e1], he2 = tH[e2], hf1 = tH[f1], hf2 = tH[f2];
                    int t1 = e / 3, t2 = f / 3;
                    int b1 = 3 * t1, b2 = 3 * t2;
                    tV[b1] = c; tV[b1 + 1] = d; tV[b1 + 2] = b;
                    tH[b1] = b2;
                    tH[b1 + 1] = hf2; if (hf2 >= 0) tH[hf2] = b1 + 1;
                    tH[b1 + 2] = he1; if (he1 >= 0) tH[he1] = b1 + 2;
                    tV[b2] = d; tV[b2 + 1] = c; tV[b2 + 2] = a;
                    tH[b2] = b1;
                    tH[b2 + 1] = he2; if (he2 >= 0) tH[he2] = b2 + 1;
                    tH[b2 + 2] = hf1; if (hf1 >= 0) tH[hf1] = b2 + 2;
                    flipped = true;
                }
            } while (flipped);
            return true;
        }

        /// <summary>
        /// Writes the pocket <see cref="PrepareDeletion"/> computed for <paramref name="p"/> into the star's triangle slots and
        /// releases the two that are left over (the triangulation must be unchanged since the preparation)
        /// </summary>
        internal void CommitDeletion(int p, DeletionScratch s)
        {
            var tris = s.Tris; var tV = s.TV; var tH = s.TH; var outer = s.Outer; var outerSeg = s.OuterSeg;
            int m = s.M, deg = m + 2, tag = s.Tag;
            // Commit the verified pocket directly into tris[0..m-1] and release tris[m..m+1]
            for (int i = 0; i < m; ++i)
                MakeTriangle(tris[i], tV[3 * i], tV[3 * i + 1], tV[3 * i + 2], tag);
            for (int i = 0; i < m; ++i) {
                for (int j = 0; j < 3; ++j) {
                    int le = 3 * i + j;
                    int lh = tH[le];
                    int ge = 3 * tris[i] + j;
                    if (lh < 0) {
                        int b = -lh - 1;
                        Join(ge, outer[b], outerSeg[b]);
                    } else {
                        int twin = 3 * tris[lh / 3] + (lh % 3);
                        H[ge] = twin;
                        Seg[ge] = -1;
                    }
                }
            }
            leaving[p] = -1;
            for (int i = 0; i < m; ++i) {
                Touch(tris[i]);
                if (Dirty != null) Dirty.Add(tris[i]);
            }
            hint = tris[0];
            int f1s = tris[deg - 2], f2s = tris[deg - 1];
            ReleaseSlot(Math.Max(f1s, f2s));
            ReleaseSlot(Math.Min(f1s, f2s));
        }

        /// <summary>
        /// Computes the exact Delaunay retriangulation of the star polygon of made vertex <paramref name="p"/> without
        /// modifying the triangulation, passes the replacement triangles to <paramref name="accept"/>,
        /// and commits the deletion only if <paramref name="accept"/> returns <c>true</c>.
        /// <para>Arguments passed to <paramref name="accept"/>:
        /// <c>tV</c> (<c>3*m</c> CCW vertex ids), <c>tH</c> (<c>3*m</c> local twin half-edges; <c>&lt; 0</c> encodes
        /// polygon boundary edge <c>b = -tH[e] - 1</c>), <c>outer</c> (outside half-edge per boundary edge, <c>m + 2</c> entries
        /// of an array that may be longer), <c>outerSeg</c> (constraint id per boundary edge), <c>m</c> (triangle count), <c>tag</c>
        /// (star tag). The arrays are buffers of the kernel: valid only during the call.</para>
        /// </summary>
        internal bool DeleteVertexIf(int p, Func<int[], int[], int[], int[], int, int, bool> accept, int maxDegree = int.MaxValue)
        {
            var s = ownDeletionScratch;
            if (!PrepareDeletion(p, maxDegree, s)) return false;
            if (!accept(s.TV, s.TH, s.Outer, s.OuterSeg, s.M, s.Tag)) return false;
            CommitDeletion(p, s);
            return true;
        }

        bool IsEar(List<int> ring, int[] next, int ia, int ib, int ic)
        {
            int a = ring[ia], b = ring[ib], c = ring[ic];
            if (Orient(a, b, c) <= 0) return false;
            for (int j = next[ic]; j != ia; j = next[j]) {
                int w = ring[j];
                if (Orient(a, b, w) >= 0 && Orient(b, c, w) >= 0 && Orient(c, a, w) >= 0) return false;
            }
            return true;
        }

        void MakeTriangle(int t, int a, int b, int c, int tag)
        {
            SetTriangle(t, a, b, c);
            Tag[t] = tag;
        }

        /// <summary> frees slot s, which nothing links to any more, by moving the last slot into it </summary>
        void ReleaseSlot(int s)
        {
            int last = TriangleSlots - 1;
            if (s != last) {
                for (int j = 0; j < 3; ++j) {
                    V[3 * s + j] = V[3 * last + j];
                    Seg[3 * s + j] = Seg[3 * last + j];
                    int twin = H[3 * last + j];
                    H[3 * s + j] = twin;
                    H[twin] = 3 * s + j;
                }
                Tag[s] = Tag[last];
                Touch(s);
                if (hint == last) hint = s;
                if (Dirty != null) Dirty.Add(s);
            }
            for (int j = 0; j < 3; ++j) { V[3 * last + j] = 0; H[3 * last + j] = -1; Seg[3 * last + j] = -1; }
            Tag[last] = 0;
            TriangleSlots = last;
        }
    }
}
