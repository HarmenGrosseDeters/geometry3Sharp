using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace gs
{
    /// <summary>
    /// Constrained Delaunay tetrahedralization of a triangle surface, exact (#3297, docs/internal/design/TET_KEEP_SURFACE.md): every input triangle is a union
    /// of faces of the result. Steps: check that the triangles meet only in shared vertices and edges; Delaunay tetrahedralization of the vertices; split
    /// every input edge until each piece is an edge of it (H. Si, K. Gaertner 2005; split points on shells around shared vertices, J. R. Shewchuk 2002);
    /// recover each missing triangle by removing the cells it crosses and filling both sides from the triangle and the border of the hole
    /// (L. Diazzi, D. Panozzo, A. Vaxman, M. Attene 2023, papers only; no point is added there); check the whole result; find the inside cells by
    /// the winding number. Serial; the work is counted, never timed. The reference with the measurements: benchmarks/TetCdtReference.
    /// </summary>
    internal sealed class ExactMeshTetCdt
    {
        const int Far = TetCdtDelaunay.Far;
        readonly List<(int a, int b, int c)> tris;
        readonly List<TetCdtPoint> pts;            // the far points, the input vertices, the split points
        readonly int inputCount;                   // the far points included
        readonly Func<bool> cancelF;
        readonly int maxSplits;
        readonly TetCdtPoint[] offPlane;           // per triangle
        List<List<int>> chains;                    // per input edge its vertices in order
        TetCdtDelaunay delaunay;
        List<int[]> cells;
        readonly Dictionary<(int, int, int), int> faces = new Dictionary<(int, int, int), int>();     // of cells, with their number of cells

        public int Splits { get; private set; }
        public int FacetsRecovered { get; private set; }
        /// <summary> the points without the far ones: the input vertices, then the split points, in the scaled integer frame of the input </summary>
        public IEnumerable<ExactPoint3> Points { get { return pts.Skip(Far).Select(p => p.P); } }
        /// <summary> the cells with a winding number other than 0, positively oriented, indices into Points </summary>
        public List<Index4i> Inside { get; private set; }

        /// <summary> vertices: integer coordinates, no two equal; triangles: indices into them </summary>
        public ExactMeshTetCdt(IReadOnlyList<ExactPoint3> vertices, IEnumerable<Index3i> triangles, int maxSplits, Func<bool> cancelF)
        {
            pts = new List<TetCdtPoint>(vertices.Count + Far);
            for (int i = 0; i < Far; ++i) pts.Add(default(TetCdtPoint));
            foreach (ExactPoint3 v in vertices) pts.Add(new TetCdtPoint(v));
            inputCount = pts.Count;
            tris = triangles.Select(t => (t.a + Far, t.b + Far, t.c + Far)).ToList();
            offPlane = new TetCdtPoint[tris.Count];
            this.maxSplits = maxSplits; this.cancelF = cancelF;
        }

        /// <summary> throws <see cref="TetCdtException"/> if there is no result </summary>
        public void Compute()
        {
            List<(int u, int v)> segs = CheckInput();
            recover_segments(segs);
            recover_facets();
            string bad = Verify();
            if (bad != null) throw new TetCdtException(TetCdtFailure.Internal, "the exact check of the tetrahedralization failed: " + bad);
            find_inside();
        }

        /// <summary> the steps so far, weighted by about what they cost (1: 10 to 90 ns), and the most of them: above it, WorkLimit. The same on every machine </summary>
        public long Work { get; private set; }
        public long MaxWork = long.MaxValue;
        void add_work(long n) { Work += n; if (Work > MaxWork) throw new TetCdtException(TetCdtFailure.WorkLimit, "the exact mesh needs too much work"); }

        void check_cancel() { if (cancelF()) throw new TetCdtException(TetCdtFailure.Cancelled, "cancelled"); }

        // ---- the input ----

        /// <summary>
        /// Exact: closed with one orientation (every edge as often in one direction as in the other), no degenerate triangle, and no two triangles meet
        /// except in shared vertices and edges. Returns the edges.
        /// </summary>
        public List<(int u, int v)> CheckInput()
        {
            var net = new Dictionary<(int, int), int>(); var seen = new HashSet<(int, int, int)>();
            for (int t = 0; t < tris.Count; ++t) {
                var (a, b, c) = tris[t]; int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c));
                if (!seen.Add((lo, a + b + c - lo - hi, hi))) throw new TetCdtException(TetCdtFailure.Input, "two triangles are in the same place");
                if (TetCdtPoint.Collinear(pts[a], pts[b], pts[c])) throw new TetCdtException(TetCdtFailure.Input, "a triangle has no area");
                offPlane[t] = TetCdtPoint.OffPlane(pts[a], pts[b], pts[c]);
                foreach (var (u, v) in new[] { (a, b), (b, c), (c, a) }) { var k = TetCdtDelaunay.EdgeKey(u, v); net.TryGetValue(k, out int n); net[k] = n + (u < v ? 1 : -1); }
            }
            int open = net.Values.Count(n => n != 0);
            if (open > 0) throw new TetCdtException(TetCdtFailure.Input, "the surface is open or not consistently oriented (" + open + " edges)");
            List<(int u, int v)> segs = net.Keys.OrderBy(k => k).ToList();
            var segBox = segs.Select(s => box(s.u, s.v)).ToArray();
            for (int t = 0; t < tris.Count; ++t) {
                check_cancel(); add_work(segs.Count / 4);
                var (a, b, c) = tris[t]; AxisAlignedBox3d tb = box(a, b, c);
                for (int s = 0; s < segs.Count; ++s) if (boxes_meet(tb, segBox[s])) { add_work(100); if (segment_meets_triangle(segs[s].u, segs[s].v, t)) throw new TetCdtException(TetCdtFailure.Input, "faces cross or touch"); }
            }
            // two edges that cross in a common plane (a triangle that overlaps another without a vertex in it)
            for (int i = 0; i < segs.Count; ++i) {
                if ((i & 63) == 0) check_cancel();
                add_work((segs.Count - i) / 4);
                for (int j = i + 1; j < segs.Count; ++j) if (boxes_meet(segBox[i], segBox[j])) { add_work(100); if (segments_meet(segs[i], segs[j])) throw new TetCdtException(TetCdtFailure.Input, "edges cross or touch"); }
            }
            return segs;
        }

        /// <summary> a box in doubles, widened by far more than the approximation of the coordinates </summary>
        AxisAlignedBox3d box(params int[] vs)
        {
            var b = AxisAlignedBox3d.Empty;
            foreach (int v in vs) { Vector3d f = pts[v].F, e = new Vector3d(Math.Abs(f.x), Math.Abs(f.y), Math.Abs(f.z)) * 1e-12; b.Contain(f - e); b.Contain(f + e); }
            return b;
        }
        /// <summary> closed boxes (AxisAlignedBox3d.Intersects is false for flat boxes in a common plane: at the coordinate 0 the boxes have no width) </summary>
        static bool boxes_meet(in AxisAlignedBox3d a, in AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        /// <summary> does the edge meet the closed triangle t in more than a shared vertex or edge </summary>
        bool segment_meets_triangle(int u, int v, int t)
        {
            var (a, b, c) = tris[t];
            bool uIn = u == a || u == b || u == c, vIn = v == a || v == b || v == c;
            if (uIn && vIn) return false;
            int su = side(t, u), sv = side(t, v);
            if (su * sv > 0) return false;
            if (su == 0 && locate(t, u) > 0 && !uIn) return true;
            if (sv == 0 && locate(t, v) > 0 && !vIn) return true;
            // an end in the plane but off the triangle, or the shared vertex: no other point of the edge is in the plane, or the whole edge is (then segments_meet decides)
            if (su == 0 || sv == 0) return false;
            return TetCdtPoint.LocateInPlane(pts[a], pts[b], pts[c], offPlane[t], TetCdtPoint.Meet(pts[u], pts[v], pts[a], pts[b], pts[c])) > 0;
        }

        /// <summary> do two edges share a point other than a common end </summary>
        bool segments_meet((int u, int v) s, (int u, int v) r)
        {
            TetCdtPoint a = pts[s.u], b = pts[s.v], c = pts[r.u], d = pts[r.v];
            if (TetCdtPoint.Orient(a, b, c, d) != 0) return false;
            bool abc = TetCdtPoint.Collinear(a, b, c), abd = TetCdtPoint.Collinear(a, b, d);
            // on one line: apart, or end to end in a shared vertex (an end inside the other edge lies in a triangle of that edge: segment_meets_triangle found it)
            if (abc && abd) return false;
            if (s.u == r.u || s.u == r.v || s.v == r.u || s.v == r.v) return false;       // two lines through the shared vertex
            TetCdtPoint e = abc ? TetCdtPoint.OffPlane(a, b, d) : TetCdtPoint.OffPlane(a, b, c);
            return TetCdtPoint.Orient(a, b, e, c) * TetCdtPoint.Orient(a, b, e, d) <= 0 && TetCdtPoint.Orient(c, d, e, a) * TetCdtPoint.Orient(c, d, e, b) <= 0;
        }

        int side(int t, int v) { var (a, b, c) = tris[t]; return TetCdtPoint.Orient(pts[a], pts[b], pts[c], pts[v]); }
        int locate(int t, int v) { var (a, b, c) = tris[t]; return TetCdtPoint.LocateInPlane(pts[a], pts[b], pts[c], offPlane[t], pts[v]); }

        // ---- segments ----

        // a piece of an edge: its diametral ball in doubles, a little too large, and the points tested so far, none in the ball; -1: one is
        struct Piece { public Vector3d Middle; public double Radius2; public int Tested; }

        /// <summary>
        /// Splits the edges until every piece is an edge of the Delaunay tetrahedralization whatever the tie rule: no other point in its closed
        /// diametral ball, or (cospherical points) an edge for two insertion orders, which is necessary, not sufficient; Verify checks the result.
        /// </summary>
        void recover_segments(List<(int u, int v)> segs)
        {
            var uses = new int[inputCount];
            foreach (var (u, v) in segs) { uses[u]++; uses[v]++; }
            chains = segs.Select(s => new List<int> { s.u, s.v }).ToList();
            var input = pts.Skip(Far).ToList();
            delaunay = new TetCdtDelaunay(input, false, n => add_work(300 * n));
            for (int i = 0; i < Far; ++i) pts[i] = delaunay.Points[i];
            TetCdtDelaunay second = null;                                // the input in reverse, then the split points: built when first asked
            // Most points are far from a piece's ball: then doubles are enough. F is off by at most 4 * 2^-52 M per coordinate, M the largest coordinate, so the distance to
            // the middle and the radius, each computed from F, are off by less than 1e-14 M together, rounding included; the radius is taken 1e-13 M larger.
            List<Vector3d> at = pts.Select(q => q.F).ToList(); double largest = 0;
            for (int i = Far; i < at.Count; ++i) largest = Math.Max(largest, at[i].MaxAbs);
            Piece piece(int u, int v) { double radius = (at[v] - at[u]).Length / 2 + 1e-13 * largest; return new Piece { Middle = (at[u] + at[v]) / 2, Radius2 = radius * radius }; }
            var pieces = segs.Select(q => new List<Piece> { piece(q.u, q.v) }).ToList();       // of the chains
            for (bool split = true; split;) {
                check_cancel();
                split = false;
                for (int s = 0; s < chains.Count && !split; ++s)
                    for (int k = 0; k + 1 < chains[s].Count && !split; ++k) {
                        int u = chains[s][k], v = chains[s][k + 1]; add_work(2);
                        Piece ball = pieces[s][k]; int tested = ball.Tested;
                        if (tested >= 0) {
                            int p = Math.Max(tested, Far);
                            while (p < pts.Count && (p == u || p == v || (at[p] - ball.Middle).LengthSquared > ball.Radius2 || !TetCdtPoint.InDiametralBall(pts[u], pts[v], pts[p]))) ++p;
                            add_work(p - Math.Max(tested, Far)); ball.Tested = tested = p == pts.Count ? p : -1; pieces[s][k] = ball;
                            if (tested >= 0) continue;
                        }
                        if (delaunay.IsEdge(u, v)) {
                            second = second ?? new TetCdtDelaunay(input, true, n => add_work(300 * n));
                            for (int i = second.Points.Count; i < pts.Count; ++i) second.Add(pts[i]);
                            if (second.IsEdge(u, v)) continue;
                        }
                        if (Splits >= maxSplits) throw new TetCdtException(TetCdtFailure.WorkLimit, "the edges need more than " + maxSplits + " split points");
                        var (num, den) = split_position(u, v, u < inputCount && uses[u] >= 2, v < inputCount && uses[v] >= 2);
                        TetCdtPoint m = TetCdtPoint.Lerp(pts[u], pts[v], num, den);
                        pts.Add(m); at.Add(m.F); chains[s].Insert(k + 1, pts.Count - 1); pieces[s][k] = piece(u, pts.Count - 1); pieces[s].Insert(k + 1, piece(pts.Count - 1, v)); delaunay.Add(m);
                        Splits++; split = true;
                    }
            }
        }

        /// <summary>
        /// Where to split the piece u, v: the middle, or, if exactly one end is an input vertex shared by edges, at the distance 2^j from it, the power of
        /// two nearest to half the length (on the log scale): edges that meet in a vertex get their points on the same shells and do not split each other
        /// forever (Shewchuk 2002). The distance is met to 2^-60 of the length; the point is exactly on the edge.
        /// </summary>
        (BigInteger num, BigInteger den) split_position(int u, int v, bool uShared, bool vShared)
        {
            if (uShared == vShared) return (1, 2);
            TetCdtPoint.Diff(pts[u], pts[v], out BigInteger dx, out BigInteger dy, out BigInteger dz, out BigInteger d);
            BigInteger num = dx * dx + dy * dy + dz * dz, den = d * d;           // the squared length
            int j = ShellExponent(num, den);
            // t = 2^j / length, the length as an integer over 2^100
            BigInteger length = ISqrt((num << 200) / den);
            if (j < -100 || length.IsZero) return (1, 2);
            BigInteger r = BigInteger.One << (100 + j);
            return uShared ? (r, length) : (length - r, length);
        }

        /// <summary> the j for which 2^j is nearest to half the length on the log scale (the even one at a tie), from the squared length num / den </summary>
        internal static int ShellExponent(BigInteger num, BigInteger den)
        {
            // L = floor(log2(num / den)); 2^(j - 1/2) <= length / 2 < 2^(j + 1/2) is 2 j + 1 <= log2(length^2) < 2 j + 3
            int l = (int)(ExactPoint3.BitLength(num) - ExactPoint3.BitLength(den));
            if (compare_pow2(num, den, l) < 0) --l;
            int j = (l - 1) >> 1;
            return (l & 1) != 0 && (j & 1) != 0 && compare_pow2(num, den, l) == 0 ? j - 1 : j;
        }
        static int compare_pow2(BigInteger num, BigInteger den, int l) { return l >= 0 ? num.CompareTo(den << l) : (num << -l).CompareTo(den); }

        /// <summary> floor of the square root </summary>
        internal static BigInteger ISqrt(BigInteger n)
        {
            if (n.Sign <= 0) return BigInteger.Zero;
            BigInteger x = BigInteger.One << (int)((ExactPoint3.BitLength(n) + 1) / 2);      // above the root: Newton's steps go down to it
            for (;;) { BigInteger y = (x + n / x) >> 1; if (y >= x) return x; x = y; }
        }

        // ---- facets ----

        void add_faces(int[] c, int by)
        {
            for (int i = 0; i < 4; ++i) {
                var (x, y, z) = TetCdtDelaunay.Face(c, i); var k = TetCdtDelaunay.FaceKey(x, y, z);
                faces.TryGetValue(k, out int n);
                if (n + by == 0) faces.Remove(k); else faces[k] = n + by;
            }
        }

        void recover_facets()
        {
            cells = delaunay.Cells;
            foreach (int[] c in cells) add_faces(c, 1);
            for (int t = 0; t < tris.Count; ++t) {
                check_cancel();
                string why = recover_facet(t);
                if (why != null) throw new TetCdtException(TetCdtFailure.Facet, "triangle " + t + " cannot be recovered without another point (" + why + ")");
            }
        }

        /// <summary> per point: does it lie in the closed triangle t (the exact test only for points in its box: most triangles have three points and are faces already) </summary>
        bool[] points_in(int t)
        {
            var (a, b, c) = tris[t]; AxisAlignedBox3d tb = box(a, b, c); var inT = new bool[pts.Count];
            for (int i = 0; i < pts.Count; ++i) {
                Vector3d f = pts[i].F; double x = Math.Abs(f.x) * 1e-12, y = Math.Abs(f.y) * 1e-12, z = Math.Abs(f.z) * 1e-12;
                if (f.x + x < tb.Min.x || f.x - x > tb.Max.x || f.y + y < tb.Min.y || f.y - y > tb.Max.y || f.z + z < tb.Min.z || f.z - z > tb.Max.z) continue;
                inT[i] = side(t, i) == 0 && locate(t, i) > 0;
            }
            return inT;
        }
        IEnumerable<(int, int, int)> faces_in(bool[] inT) { return faces.Keys.Where(k => inT[k.Item1] && inT[k.Item2] && inT[k.Item3]); }
        bool covered(int t, IEnumerable<(int, int, int)> by)
        {
            var (a, b, c) = tris[t];
            return TetCdtPoint.Same(TetCdtPoint.Sum(by.Select(k => TetCdtPoint.AreaShare(pts[k.Item1], pts[k.Item2], pts[k.Item3], pts[a], pts[b], pts[c])).ToList()), (1, 1));
        }

        string recover_facet(int t)
        {
            bool[] inT = points_in(t); add_work(pts.Count + faces.Count);
            if (covered(t, faces_in(inT))) return null;
            List<(int, int, int)> lid = triangulate(t, Enumerable.Range(Far, pts.Count - Far).Where(i => inT[i]));
            if (lid == null) return "its points have no triangulation";
            // the cells it crosses (a face in its plane with another diagonal than the lid's would stay and make the area in Verify too large: refused; not seen on 2,000 shapes)
            int[] sides = Enumerable.Range(0, pts.Count).Select(i => side(t, i)).ToArray();
            var hole = new List<int[]>(); var keep = new List<int[]>();
            foreach (int[] c in cells) (crosses(t, c, sides) ? hole : keep).Add(c);
            if (hole.Count == 0) return "no cell crosses it";
            // the border of the hole, seen from inside, above and below the plane
            var count = new Dictionary<(int, int, int), int>();
            foreach (int[] c in hole) for (int i = 0; i < 4; ++i) { var (x, y, z) = TetCdtDelaunay.Face(c, i); var k = TetCdtDelaunay.FaceKey(x, y, z); count.TryGetValue(k, out int n); count[k] = n + 1; }
            var up = new List<(int, int, int)>(); var down = new List<(int, int, int)>(); int upper = -1, lower = -1;
            foreach (int[] c in hole)
                for (int i = 0; i < 4; ++i) {
                    var (x, y, z) = TetCdtDelaunay.Face(c, i);
                    if (count[TetCdtDelaunay.FaceKey(x, y, z)] != 1) continue;
                    int lo = Math.Min(sides[x], Math.Min(sides[y], sides[z])), hi = Math.Max(sides[x], Math.Max(sides[y], sides[z]));
                    if (lo < 0 && hi > 0) return "a face of the hole crosses the plane";
                    if (lo == 0 && hi == 0) return "a face of the hole lies in the plane";
                    if (hi > 0) { up.Add((x, y, z)); if (upper < 0) upper = sides[x] > 0 ? x : sides[y] > 0 ? y : z; }
                    else { down.Add((x, y, z)); if (lower < 0) lower = sides[x] < 0 ? x : sides[y] < 0 ? y : z; }
                }
            if (upper < 0 || lower < 0) return "the hole is on one side only";
            foreach (var (x, y, z) in lid) {
                if (faces.ContainsKey(TetCdtDelaunay.FaceKey(x, y, z))) continue;       // a face already: between two cells that stay
                bool towardUp = TetCdtPoint.Orient(pts[x], pts[y], pts[z], pts[upper]) > 0;
                up.Add(towardUp ? (x, y, z) : (x, z, y)); down.Add(towardUp ? (x, z, y) : (x, y, z));
            }
            // points whose cells all go: the filling has to use them
            var used = new HashSet<int>(keep.SelectMany(c => c));
            foreach (var (x, y, z) in up.Concat(down)) { used.Add(x); used.Add(y); used.Add(z); }
            var extraUp = new List<int>(); var extraDown = new List<int>();
            foreach (int v in hole.SelectMany(c => c)) {
                if (v < Far || !used.Add(v)) continue;
                if (sides[v] == 0) return "a point of the plane inside the hole";
                (sides[v] > 0 ? extraUp : extraDown).Add(v);
            }
            var fresh = new List<int[]>();
            string why = fill(up, extraUp, fresh) ?? fill(down, extraDown, fresh);
            if (why != null) return why;
            if (!TetCdtPoint.Same(volume(hole), volume(fresh))) return "the filling has another volume";
            foreach (int[] c in hole) add_faces(c, -1);
            foreach (int[] c in fresh) add_faces(c, 1);
            keep.AddRange(fresh); cells = keep;
            FacetsRecovered++;
            return null;
        }

        (BigInteger, BigInteger) volume(IEnumerable<int[]> of) { return TetCdtPoint.Sum(of.Select(c => TetCdtPoint.Volume6(pts[c[0]], pts[c[1]], pts[c[2]], pts[c[3]])).ToList()); }

        /// <summary> does the cell's section with the plane of t overlap t in an area (the cell has vertices strictly on both sides) </summary>
        bool crosses(int t, int[] cell, int[] sides)
        {
            bool above = false, below = false;
            foreach (int v in cell) { above |= sides[v] > 0; below |= sides[v] < 0; }
            var (a, b, c) = tris[t];
            if (!above || !below || !boxes_meet(box(cell), box(a, b, c))) return false;
            add_work(10000); var section = new List<TetCdtPoint>();
            foreach (int v in cell) if (sides[v] == 0) section.Add(pts[v]);
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j)
                if (sides[cell[i]] * sides[cell[j]] < 0) section.Add(TetCdtPoint.Meet(pts[cell[i]], pts[cell[j]], pts[a], pts[b], pts[c]));
            return overlap(section, new List<TetCdtPoint> { pts[a], pts[b], pts[c] }, offPlane[t]);
        }

        /// <summary> do two convex polygons of one plane (their corners; e off the plane) share an area: no line through two corners separates them </summary>
        static bool overlap(List<TetCdtPoint> p, List<TetCdtPoint> q, in TetCdtPoint e)
        {
            foreach (List<TetCdtPoint> set in new[] { p, q })
                for (int i = 0; i < set.Count; ++i)
                    for (int j = i + 1; j < set.Count; ++j) {
                        if (set[i].P.Equals(set[j].P)) continue;
                        int minP = 1, maxP = -1, minQ = 1, maxQ = -1;
                        foreach (TetCdtPoint x in p) { int s = TetCdtPoint.Orient(set[i], set[j], e, x); minP = Math.Min(minP, s); maxP = Math.Max(maxP, s); }
                        foreach (TetCdtPoint x in q) { int s = TetCdtPoint.Orient(set[i], set[j], e, x); minQ = Math.Min(minQ, s); maxQ = Math.Max(maxQ, s); }
                        if ((maxP <= 0 && minQ >= 0) || (minP >= 0 && maxQ <= 0)) return false;       // (also a polygon without area)
                    }
            return true;
        }

        /// <summary> the Delaunay triangulation of points of the plane of t (Bowyer-Watson in the plane), or null if it does not cover t exactly </summary>
        List<(int, int, int)> triangulate(int t, IEnumerable<int> points)
        {
            var (a, b, c) = tris[t]; TetCdtPoint pa = pts[a], pb = pts[b], pc = pts[c];
            // a triangle 10^12 times as large around the centroid; its corners are the indices -1, -2, -3
            BigInteger w = pa.P.W * pb.P.W * pc.P.W, wa = pb.P.W * pc.P.W, wb = pa.P.W * pc.P.W, wc = pa.P.W * pb.P.W;
            var centre = new TetCdtPoint(ExactPoint3.Create(pa.P.X * wa + pb.P.X * wb + pc.P.X * wc, pa.P.Y * wa + pb.P.Y * wb + pc.P.Y * wc, pa.P.Z * wa + pb.P.Z * wb + pc.P.Z * wc, 3 * w));
            var far = new[] { TetCdtPoint.Lerp(centre, pa, 1000000000000L, 1), TetCdtPoint.Lerp(centre, pb, 1000000000000L, 1), TetCdtPoint.Lerp(centre, pc, 1000000000000L, 1) };
            TetCdtPoint P(int i) { return i < 0 ? far[-1 - i] : pts[i]; }
            TetCdtPoint up = offPlane[t];
            var list = new List<(int a, int b, int c)> { (-1, -2, -3) };           // all with the turn of t, up on their positive side
            // nearly all points lie on the three sides of t: which ones (bits). Of a point on the line of two others every circle through those tells the same, and the
            // determinant of a circle that is nearly this line would have to be exact
            var sides = new Dictionary<int, int>();
            int line(int i) { return i < 0 ? 0 : sides[i]; }
            bool in_circle((int a, int b, int c) f, int p)
            {
                int l = sides[p];
                if (l != 0) foreach (var (u, v) in new[] { (f.a, f.b), (f.b, f.c), (f.c, f.a) }) if ((l & line(u) & line(v)) != 0) return TetCdtPoint.InDiametralBall(P(u), P(v), pts[p]);      // between them
                return TetCdtPoint.InSphere(P(f.a), P(f.b), P(f.c), up, pts[p]) > 0;
            }
            foreach (int p in points) {
                sides[p] = (TetCdtPoint.Orient(pa, pb, up, pts[p]) == 0 ? 1 : 0) | (TetCdtPoint.Orient(pb, pc, up, pts[p]) == 0 ? 2 : 0) | (TetCdtPoint.Orient(pc, pa, up, pts[p]) == 0 ? 4 : 0);
                add_work(20 * list.Count); var keep = new List<(int, int, int)>(); var order = new List<(int, int)>(); var count = new Dictionary<(int, int), int>();
                foreach (var f in list) {
                    if (!in_circle(f, p)) { keep.Add(f); continue; }
                    foreach (var (u, v) in new[] { (f.a, f.b), (f.b, f.c), (f.c, f.a) }) { var k = TetCdtDelaunay.EdgeKey(u, v); if (count.TryGetValue(k, out int n)) count[k] = n + 1; else { count[k] = 1; order.Add((u, v)); } }
                }
                if (order.Count == 0) return null;
                list = keep;
                foreach (var (u, v) in order) if (count[TetCdtDelaunay.EdgeKey(u, v)] == 1) list.Add((u, v, p));
            }
            List<(int, int, int)> result = list.Where(f => f.a >= 0 && f.b >= 0 && f.c >= 0).ToList();
            return covered(t, result) ? result : null;
        }

        const int MaxFillCells = 400;        // of one side of one hole

        /// <summary>
        /// Fills the region seen by the front faces with cells (gift wrapping): the smallest front face takes the first vertex, in the order of the Delaunay
        /// criterion, whose cell is valid. Conservative: it can fail where a filling exists, and the result counts only after the exact volume check here
        /// and Verify. null, or why there is no filling.
        /// </summary>
        string fill(List<(int, int, int)> start, List<int> extra, List<int[]> result)
        {
            int first = result.Count;
            var front = new SortedDictionary<(int, int, int), (int, int, int)>();
            void toggle((int, int, int) f) { var k = TetCdtDelaunay.FaceKey(f.Item1, f.Item2, f.Item3); if (!front.Remove(k)) front[k] = f; }
            foreach (var f in start) toggle(f);
            var verts = new SortedSet<int>(front.Values.SelectMany(f => new[] { f.Item1, f.Item2, f.Item3 }));
            foreach (int v in extra) verts.Add(v);
            while (front.Count > 0) {
                if (result.Count - first >= MaxFillCells) return "the filling needs more than " + MaxFillCells + " cells";
                var (x, y, z) = front.First().Value;
                List<int> cand = verts.Where(v => v != x && v != y && v != z && TetCdtPoint.Orient(pts[x], pts[y], pts[z], pts[v]) > 0).ToList();
                cand.Sort((v, w) => { if (v == w) return 0; int s = TetCdtPoint.InSphere(pts[x], pts[y], pts[z], pts[v], pts[w]); return s != 0 ? s : v.CompareTo(w); });
                int[] cell = cand.Select(v => new[] { x, y, z, v }).FirstOrDefault(c => valid_cell(c, front, verts));
                if (cell == null) return "no valid cell on a face of the hole";
                result.Add(cell);
                toggle((x, y, z));
                for (int i = 1; i < 4; ++i) { var (p, q, r) = TetCdtDelaunay.Face(cell, i); toggle((p, r, q)); }
            }
            var used = new HashSet<int>(result.Skip(first).SelectMany(c => c));
            return extra.All(used.Contains) ? null : "a point inside the hole was not used";
        }

        /// <summary> no other vertex of the front in the closed cell, and its three new faces meet the front only in shared vertices, edges and equal faces </summary>
        bool valid_cell(int[] cell, SortedDictionary<(int, int, int), (int, int, int)> front, SortedSet<int> verts)
        {
            add_work(100 * (verts.Count + front.Count));
            foreach (int w in verts) {
                if (Array.IndexOf(cell, w) >= 0) continue;
                bool inside = true;
                for (int i = 0; i < 4 && inside; ++i) { var (x, y, z) = TetCdtDelaunay.Face(cell, i); inside = TetCdtPoint.Orient(pts[x], pts[y], pts[z], pts[w]) >= 0; }
                if (inside) return false;
            }
            for (int i = 1; i < 4; ++i) {
                var (x, y, z) = TetCdtDelaunay.Face(cell, i);
                if (front.TryGetValue(TetCdtDelaunay.FaceKey(x, y, z), out var same)) {
                    if (same != (x, y, z) && same != (y, z, x) && same != (z, x, y)) return false;       // the same face from the other side
                    continue;
                }
                int[] f = { x, y, z };
                foreach (var (p, q, r) in front.Values) if (faces_conflict(f, new[] { p, q, r })) return false;
            }
            return true;
        }

        bool faces_conflict(int[] f, int[] g)
        {
            if (!boxes_meet(box(f), box(g))) return false;
            if (pierces(f, g) || pierces(g, f)) return true;
            foreach (int v in f) if (Array.IndexOf(g, v) < 0 && in_triangle(v, g)) return true;
            // (no vertex of g is in f: valid_cell has refused every vertex of the front in the closed cell)
            foreach (int v in f) if (orient(g, v) != 0) return false;
            return overlap(f.Select(v => pts[v]).ToList(), g.Select(v => pts[v]).ToList(), TetCdtPoint.OffPlane(pts[g[0]], pts[g[1]], pts[g[2]]));
        }
        int orient(int[] f, int v) { return TetCdtPoint.Orient(pts[f[0]], pts[f[1]], pts[f[2]], pts[v]); }
        bool in_triangle(int v, int[] f)
        {
            return orient(f, v) == 0 && TetCdtPoint.LocateInPlane(pts[f[0]], pts[f[1]], pts[f[2]], TetCdtPoint.OffPlane(pts[f[0]], pts[f[1]], pts[f[2]]), pts[v]) > 0;
        }
        /// <summary> does an edge of f, its ends strictly on both sides of g, pass through the closed g </summary>
        bool pierces(int[] f, int[] g)
        {
            for (int i = 0; i < 3; ++i) {
                int u = f[i], v = f[(i + 1) % 3];
                if (orient(g, u) * orient(g, v) >= 0) continue;
                TetCdtPoint a = pts[g[0]], b = pts[g[1]], c = pts[g[2]];
                if (TetCdtPoint.LocateInPlane(a, b, c, TetCdtPoint.OffPlane(a, b, c), TetCdtPoint.Meet(pts[u], pts[v], a, b, c)) > 0) return true;
            }
            return false;
        }

        // ---- the check of the result ----

        /// <summary>
        /// Exact, independent of how the cells were made: every cell positive, the volumes add up to the far tetrahedron, every face in two cells (the four
        /// far ones in one), every point used, every piece of an input edge an edge, every input triangle covered by faces. Positive cells matched along
        /// their faces with the volume of the hull cover it once. null, or what is wrong.
        /// </summary>
        internal string Verify()
        {
            foreach (int[] c in cells) if (TetCdtPoint.Orient(pts[c[0]], pts[c[1]], pts[c[2]], pts[c[3]]) <= 0) return "a cell is not positive";
            if (!TetCdtPoint.Same(volume(cells), volume(new[] { new[] { 0, 1, 2, 3 } }))) return "the volumes do not add up";
            var count = new Dictionary<(int, int, int), int>(); var edges = new HashSet<(int, int)>(); var used = new bool[pts.Count];
            foreach (int[] c in cells) {
                for (int i = 0; i < 4; ++i) {
                    var (x, y, z) = TetCdtDelaunay.Face(c, i); var k = TetCdtDelaunay.FaceKey(x, y, z); count.TryGetValue(k, out int n); count[k] = n + 1;
                    used[c[i]] = true;
                    for (int j = i + 1; j < 4; ++j) edges.Add(TetCdtDelaunay.EdgeKey(c[i], c[j]));
                }
            }
            foreach (var kv in count) if (kv.Value != (kv.Key.Item3 < Far ? 1 : 2)) return "a face is in " + kv.Value + " cells";
            if (Array.IndexOf(used, false) >= 0) return "a point is not used";
            foreach (List<int> ch in chains) for (int k = 0; k + 1 < ch.Count; ++k) if (!edges.Contains(TetCdtDelaunay.EdgeKey(ch[k], ch[k + 1]))) return "a piece of an input edge is missing";
            faceTriangle.Clear();
            for (int t = 0; t < tris.Count; ++t) {
                check_cancel();
                bool[] inT = points_in(t);
                List<(int, int, int)> on = count.Keys.Where(k => inT[k.Item1] && inT[k.Item2] && inT[k.Item3]).ToList();
                if (!covered(t, on)) return "an input triangle is not covered by faces";
                foreach (var k in on) { if (faceTriangle.ContainsKey(k)) return "a face lies in two input triangles"; faceTriangle[k] = t; }
            }
            return null;
        }
        readonly Dictionary<(int, int, int), int> faceTriangle = new Dictionary<(int, int, int), int>();      // the input triangle a face lies in (Verify)

        /// <summary> tests: a wrong result that Verify has to see </summary>
        internal List<int[]> CellsForTest { get { return cells; } }
        internal bool ValidCellForTest(int[] cell, IEnumerable<(int a, int b, int c)> frontFaces)
        {
            var front = new SortedDictionary<(int, int, int), (int, int, int)>();
            foreach (var f in frontFaces) front[TetCdtDelaunay.FaceKey(f.a, f.b, f.c)] = f;
            return valid_cell(cell, front, new SortedSet<int>(front.Values.SelectMany(f => new[] { f.Item1, f.Item2, f.Item3 })));
        }

        // ---- inside ----

        /// <summary> the winding number of every cell by a walk from outside: one more behind an input triangle, one less in front of it </summary>
        void find_inside()
        {
            var at = new Dictionary<(int, int, int), (int first, int second)>();
            for (int c = 0; c < cells.Count; ++c)
                for (int i = 0; i < 4; ++i) { var (x, y, z) = TetCdtDelaunay.Face(cells[c], i); var k = TetCdtDelaunay.FaceKey(x, y, z); at[k] = at.TryGetValue(k, out var o) ? (o.first, c) : (c, -1); }
            var winding = new int?[cells.Count]; var stack = new Stack<int>();
            int start = cells.FindIndex(c => c.Any(v => v < Far));
            winding[start] = 0; stack.Push(start);
            while (stack.Count > 0) {
                int c = stack.Pop();
                for (int i = 0; i < 4; ++i) {
                    var (x, y, z) = TetCdtDelaunay.Face(cells[c], i); var k = TetCdtDelaunay.FaceKey(x, y, z);
                    var (first, second) = at[k]; int n = first == c ? second : first;
                    if (n < 0) continue;
                    int w = winding[c].Value;
                    if (faceTriangle.TryGetValue(k, out int t)) w += side(t, cells[c].First(v => v != x && v != y && v != z)) > 0 ? 1 : -1;
                    if (winding[n] == null) { winding[n] = w; stack.Push(n); }
                    else if (winding[n] != w) throw new TetCdtException(TetCdtFailure.Internal, "the winding number is not unique");
                }
            }
            Inside = new List<Index4i>();
            for (int c = 0; c < cells.Count; ++c) if (winding[c] != 0) Inside.Add(new Index4i(cells[c][0] - Far, cells[c][1] - Far, cells[c][2] - Far, cells[c][3] - Far));
        }
    }
}
