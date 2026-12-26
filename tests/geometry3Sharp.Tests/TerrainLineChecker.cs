using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Judges a <see cref="TerrainScatteredTIN"/> result with breaklines and rings from the input alone. All decisions about sides are made
    /// in whole numbers (every coordinate is an integer times one power of two); no predicate, triangulation or query of the library is
    /// used. Works on a copy of the result (<see cref="Snapshot"/>), so that a test can plant errors in it.
    /// </summary>
    internal sealed class TerrainLineChecker
    {
        public sealed class Snapshot
        {
            public List<Vector3d> V = new List<Vector3d>();
            public List<Index3i> T = new List<Index3i>();
            public List<Index2i> Lines = new List<Index2i>();
            public List<int> Conflicts = new List<int>();
            public List<int> Steps = new List<int>();
            public int Outside;
            public double Achieved, NoData, StepDistance;
            public double[] Gap;
            public bool Met;

            public static Snapshot Of(TerrainScatteredTIN tin)
            {
                var s = new Snapshot {
                    Lines = tin.BreaklineEdges.ToList(), Conflicts = tin.Conflicts.ToList(), Outside = tin.PointsOutsideDomain, Achieved = tin.AchievedError,
                    NoData = tin.LineLengthWithoutData, Gap = tin.LineHeightGap?.ToArray(), Met = tin.MaxErrorMet, StepDistance = tin.StepDistance
                };
                var vid = new int[tin.Result.MaxVertexID];
                foreach (int v in tin.Result.VertexIndices()) { vid[v] = s.V.Count; s.V.Add(tin.Result.GetVertex(v)); }
                s.Lines = s.Lines.Select(e => new Index2i(vid[e.a], vid[e.b])).ToList();
                var tid = new int[tin.Result.MaxTriangleID];
                foreach (int t in tin.Result.TriangleIndices()) {
                    Index3i q = tin.Result.GetTriangle(t);
                    tid[t] = s.T.Count;
                    s.T.Add(new Index3i(vid[q.a], vid[q.b], vid[q.c]));
                }
                s.Steps = tin.StepTriangles.Select(t => tid[t]).ToList();
                return s;
            }
        }

        readonly IReadOnlyList<Vector3d> points;
        readonly IReadOnlyList<TerrainBreakline> lines;
        readonly IReadOnlyList<Vector2d> outline;
        readonly IReadOnlyList<IReadOnlyList<Vector2d>> holes;
        readonly double maxError, tolerance;
        int ex, ez;                             // the units: 2^ex in plan, 2^ez in height
        /// <summary> places where lines and rings cross can lie right behind the hull; the border then goes through them too, and may leave out the whole strip </summary>
        public bool CrossingsAtBorder;
        readonly double leftOut;                // the area between the hull and the given border
        readonly double strip;                  // how far the border may be off the given one; 0: it is the hull
        readonly List<Vector2d> hull;           // of points and lines, CCW (or the border given instead)
        readonly List<IReadOnlyList<Vector2d>> rings = new List<IReadOnlyList<Vector2d>>();   // the hull, the outline (or null), the holes

        /// <summary> border: that of the points where it is not their hull (see <see cref="BorderOf"/>) </summary>
        public TerrainLineChecker(IReadOnlyList<Vector3d> points, IReadOnlyList<TerrainBreakline> lines, IReadOnlyList<Vector2d> outline,
                                  IReadOnlyList<IReadOnlyList<Vector2d>> holes, double maxError, List<Vector2d> border = null)
        {
            this.points = points;
            this.lines = lines ?? new TerrainBreakline[0];
            this.outline = outline;
            this.holes = holes ?? new IReadOnlyList<Vector2d>[0];
            this.maxError = maxError;
            var plan = points.Select(p => new Vector2d(p.x, p.y)).Concat(this.lines.SelectMany(l => l.Points)).ToList();
            var all = plan.Concat(outline ?? new Vector2d[0]).Concat(this.holes.SelectMany(h => h)).ToList();
            double largest = all.Max(p => Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
            double extent = Math.Max(all.Max(p => p.x) - all.Min(p => p.x), all.Max(p => p.y) - all.Min(p => p.y));
            tolerance = Math.Pow(2, -41) * Math.Max(largest, extent);
            ex = Lowest(all.SelectMany(p => new[] { p.x, p.y })) - 60;
            ez = Lowest(points.Select(p => p.z).Concat(this.lines.SelectMany(l => l.Z)).Concat(new[] { maxError })) - 60;
            hull = Hull(plan);
            if (border != null && !new HashSet<Vector2d>(border).SetEquals(hull)) {
                // where the border goes through points behind the hull, a ring's crossings can make it another chain in the same strip
                strip = Strip(hull, points.Count);
                leftOut = Area(hull) - Area(border);
                hull = border;
            }
            rings.Add(hull);
            rings.Add(outline);
            rings.AddRange(this.holes);
        }

        /// <summary>
        /// The border of a result without outline and holes, after a check that it is right: one loop that holds every point (exactly) and leaves out less
        /// of the hull than a strip of 3 % of the spacing.
        /// </summary>
        public static List<Vector2d> BorderOf(DMesh3 mesh, IReadOnlyList<Vector3d> points)
        {
            var loops = new MeshBoundaryLoops(mesh);
            if (loops.Count != 1) throw new InvalidOperationException("the border is not one loop");
            List<Vector2d> border = loops[0].Vertices.Select(v => mesh.GetVertex(v).xy).ToList();
            double area = Area(border);
            if (area < 0) { border.Reverse(); area = -area; }
            foreach (Vector2d p in points.Select(q => q.xy)) {
                int turns = 0;
                bool on = false;
                for (int i = 0; i < border.Count && !on; ++i) {
                    Vector2d a = border[i], b = border[(i + 1) % border.Count];
                    int side = ExactPredicates.Orient2d(a, b, p);
                    on = side == 0 && (p - a).Dot(p - b) <= 0;
                    if (a.y <= p.y && b.y > p.y && side > 0) turns++;
                    if (a.y > p.y && b.y <= p.y && side < 0) turns--;
                }
                if (!on && turns != 1) throw new InvalidOperationException("a point is outside the border: " + p);
            }
            List<Vector2d> hull = Hull(points.Select(q => q.xy).Concat(border).ToList());
            double all = Area(hull);
            if (all - area > Strip(hull, points.Count) * Around(hull)) throw new InvalidOperationException("the border leaves out " + (all - area) + " of " + all);
            return border;
        }

        static double Area(List<Vector2d> ring) => Enumerable.Range(1, ring.Count - 2).Sum(i => 0.5 * (ring[i] - ring[0]).DotPerp(ring[i + 1] - ring[0]));
        static double Around(List<Vector2d> ring) => Enumerable.Range(0, ring.Count).Sum(i => ring[i].Distance(ring[(i + 1) % ring.Count]));
        static double Strip(List<Vector2d> hull, int points) => 0.03 * Math.Sqrt(Area(hull) / points);

        // ------------------------------------------------- whole numbers

        static int Lowest(IEnumerable<double> values) => values.Where(v => v != 0).Select(v => Split(v).e).DefaultIfEmpty(0).Min();

        static (BigInteger m, int e) Split(double v)
        {
            if (v == 0) return (0, 0);
            long bits = BitConverter.DoubleToInt64Bits(v);
            int e = (int)((bits >> 52) & 2047);
            long f = bits & ((1L << 52) - 1);
            if (e == 0) e = 1; else f |= 1L << 52;
            while ((f & 1) == 0) { f >>= 1; e++; }
            return (v < 0 ? -f : f, e - 1075);
        }

        static BigInteger Whole(double v, int unit)
        {
            (BigInteger m, int e) = Split(v);
            if (m.IsZero) return m;
            if (e < unit) throw new InvalidOperationException("a coordinate of the result is finer than the unit of the check");
            return m << (e - unit);
        }

        struct P2 { public BigInteger X, Y; }
        P2 W(Vector2d p) => new P2 { X = Whole(p.x, ex), Y = Whole(p.y, ex) };
        static BigInteger Cross(P2 a, P2 b, P2 c) => (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);

        static List<Vector2d> Hull(List<Vector2d> pts)
        {
            int unit = Lowest(pts.SelectMany(p => new[] { p.x, p.y }));
            P2 I(Vector2d p) => new P2 { X = Whole(p.x, unit), Y = Whole(p.y, unit) };
            List<Vector2d> sorted = pts.Select(p => new Vector2d(p.x + 0.0, p.y + 0.0)).Distinct().OrderBy(p => p.x).ThenBy(p => p.y).ToList();
            List<Vector2d> Half(IEnumerable<Vector2d> s)
            {
                var h = new List<Vector2d>();
                foreach (Vector2d p in s) {
                    while (h.Count > 1 && Cross(I(h[h.Count - 2]), I(h[h.Count - 1]), I(p)).Sign <= 0) h.RemoveAt(h.Count - 1);
                    h.Add(p);
                }
                h.RemoveAt(h.Count - 1);
                return h;
            }
            List<Vector2d> r = Half(sorted);
            r.AddRange(Half(Enumerable.Reverse(sorted)));
            return r;
        }

        /// <summary> even-odd by a ray to the right; the point is on no edge (callers test the distance first) </summary>
        bool InRing(IReadOnlyList<Vector2d> ring, Vector2d p)
        {
            bool inside = false;
            // (p is a place of the check's own choice, away from the ring: it may be rounded)
            BigInteger Round(double v) { (BigInteger m, int e) = Split(v); return e < ex ? m >> (ex - e) : m << (e - ex); }
            var q = new P2 { X = Round(p.x), Y = Round(p.y) };
            for (int i = 0; i < ring.Count; ++i) {
                P2 a = W(ring[i]), b = W(ring[(i + 1) % ring.Count]);
                if ((a.Y > q.Y) == (b.Y > q.Y)) continue;
                int side = Cross(a, b, q).Sign;
                if (b.Y > a.Y ? side > 0 : side < 0) inside = !inside;
            }
            return inside;
        }

        bool InDomain(Vector2d p) => InRing(hull, p) && (outline == null || InRing(outline, p)) && holes.All(h => !InRing(h, p));

        static double Distance(Vector2d a, Vector2d b, Vector2d p) => Distance(a, b, p, out _);
        static double Distance(Vector2d a, Vector2d b, Vector2d p, out double t)
        {
            Vector2d d = b - a, q = p - a;
            double l = d.x * d.x + d.y * d.y;
            t = l > 0 ? Math.Max(0, Math.Min(1, (q.x * d.x + q.y * d.y) / l)) : 0;
            return (q - t * d).Length;
        }

        /// <summary> closer than this to a ring, either side is right: a rounded crossing moves the ring by up to the tolerance </summary>
        bool NearRing(Vector2d p, double d, int first = 0, int count = int.MaxValue)
        {
            foreach (IReadOnlyList<Vector2d> ring in rings.Skip(first).Take(count)) {
                if (ring == null) continue;
                for (int i = 0; i < ring.Count; ++i)
                    if (Distance(ring[i], ring[(i + 1) % ring.Count], p) <= d) return true;
            }
            return false;
        }

        // ------------------------------------------------- the check

        /// <summary> All faults found, one line each; empty: the result is right. </summary>
        public List<string> Check(Snapshot s)
        {
            var faults = new List<string>();
            void Bad(string kind, string what) { if (faults.Count(f => f.StartsWith(kind)) < 3) faults.Add(kind + ": " + what); }

            // (a rounded crossing can need a finer unit than the input)
            ex = Math.Min(ex, Lowest(s.V.SelectMany(p => new[] { p.x, p.y })));
            ez = Math.Min(ez, Lowest(s.V.Select(p => p.z)));
            CheckMesh(s, Bad);
            CheckArea(s, Bad);
            CheckLines(s, Bad);
            CheckPoints(s, Bad);
            CheckSteps(s, Bad);
            double noData = OutsideLength();
            if (Math.Abs(noData - s.NoData) > 1e-9 * (noData + s.NoData) + 100 * tolerance * (1 + lines.Sum(l => l.Points.Count)))
                Bad("length without data", s.NoData + " instead of " + noData);
            return faults;
        }

        void CheckMesh(Snapshot s, Action<string, string> bad)
        {
            P2[] v = s.V.Select(p => W(new Vector2d(p.x, p.y))).ToArray();
            var edges = new HashSet<(int, int)>();
            for (int t = 0; t < s.T.Count; ++t) {
                Index3i q = s.T[t];
                if (Cross(v[q.a], v[q.b], v[q.c]).Sign <= 0) bad("flipped", "triangle " + t);
                foreach ((int a, int b) in new[] { (q.a, q.b), (q.b, q.c), (q.c, q.a) })
                    if (!edges.Add((a, b))) bad("not manifold", "edge " + a + "-" + b + " twice in one direction");
            }
            foreach (Index2i e in s.Lines)
                if (!edges.Contains((e.a, e.b)) && !edges.Contains((e.b, e.a))) bad("line piece", e.a + "-" + e.b + " is no edge of the surface");
            if (s.Lines.Select(e => (Math.Min(e.a, e.b), Math.Max(e.a, e.b))).Distinct().Count() != s.Lines.Count) bad("line piece", "listed twice");
            for (int i = 0; i < s.Lines.Count && s.Lines.Count < 400; ++i)
                for (int j = 0; j < i; ++j) {
                    P2 a = v[s.Lines[i].a], b = v[s.Lines[i].b], c = v[s.Lines[j].a], d = v[s.Lines[j].b];
                    if (Cross(a, b, c).Sign * Cross(a, b, d).Sign < 0 && Cross(c, d, a).Sign * Cross(c, d, b).Sign < 0) bad("crossing", "line pieces " + i + " and " + j);
                }
            if (s.V.GroupBy(p => (p.x, p.y)).Any(g => g.Count() > 1)) bad("not manifold", "two vertices at one place");
        }

        // The area of the domain by vertical slabs between all vertices and crossings of the rings.
        double DomainArea()
        {
            Vector2d o = hull[0];
            var e = new List<(Vector2d a, Vector2d b, int ring)>();
            for (int r = 0; r < rings.Count; ++r)
                for (int i = 0; rings[r] != null && i < rings[r].Count; ++i) {
                    Vector2d a = rings[r][i] - o, b = rings[r][(i + 1) % rings[r].Count] - o;
                    if (a.x != b.x) e.Add(a.x < b.x ? (a, b, r) : (b, a, r));
                }
            var xs = new List<double>(e.SelectMany(q => new[] { q.a.x, q.b.x }));
            for (int i = 0; i < e.Count; ++i)
                for (int j = 0; j < i; ++j) {
                    double lo = Math.Max(e[i].a.x, e[j].a.x), hi = Math.Min(e[i].b.x, e[j].b.x);
                    if (lo >= hi) continue;
                    double d0 = Y(e[i], lo) - Y(e[j], lo), d1 = Y(e[i], hi) - Y(e[j], hi);
                    if (d0 * d1 < 0) xs.Add(lo + (hi - lo) * d0 / (d0 - d1));
                }
            xs.Sort();
            double area = 0;
            for (int i = 0; i + 1 < xs.Count; ++i) {
                double mid = xs[i] + 0.5 * (xs[i + 1] - xs[i]), w = xs[i + 1] - xs[i];
                if (!(w > 0) || mid == xs[i] || mid == xs[i + 1]) continue;
                var at = e.Where(q => q.a.x < mid && mid < q.b.x).Select(q => (y: Y(q, mid), q.ring)).OrderBy(q => q.y).ToList();
                var inside = new bool[rings.Count];
                for (int k = 0; k + 1 < at.Count; ++k) {
                    inside[at[k].ring] = !inside[at[k].ring];
                    if (inside[0] && (outline == null || inside[1]) && !inside.Skip(2).Any(b => b)) area += w * (at[k + 1].y - at[k].y);
                }
            }
            return area;
        }

        static double Y((Vector2d a, Vector2d b, int ring) e, double x) => e.a.y + (x - e.a.x) / (e.b.x - e.a.x) * (e.b.y - e.a.y);

        void CheckArea(Snapshot s, Action<string, string> bad)
        {
            double area = 0, want = DomainArea(), extent = 0;
            foreach (Index3i q in s.T) {
                Vector2d a = Plan(s.V[q.a]), b = Plan(s.V[q.b]) - a, c = Plan(s.V[q.c]) - a;
                area += 0.5 * (b.x * c.y - b.y * c.x);
                extent = Math.Max(extent, b.Length);
                Vector2d m = a + (b + c) / 3;
                if (!NearRing(m, 4 * tolerance) && !(strip > 0 && NearRing(m, strip, 0, 1)) && !InDomain(m)) bad("domain", "a triangle lies outside the outline or in a hole");
            }
            double perimeter = rings.Where(r => r != null).Sum(r => Enumerable.Range(0, r.Count).Sum(i => (r[(i + 1) % r.Count] - r[i]).Length));
            if (Math.Abs(area - want) > 1e-9 * want + 4 * tolerance * perimeter + (CrossingsAtBorder ? strip * Around(hull) : 2 * leftOut)) bad("area", area + " instead of " + want);
        }

        static Vector2d Plan(Vector3d p) => new Vector2d(p.x, p.y);

        // Every surveyed vertex is a vertex, and every line segment is covered by listed pieces that lie on it, except outside the domain.
        void CheckLines(Snapshot s, Action<string, string> bad)
        {
            double tol = 2.01 * tolerance;
            var at = new Dictionary<Vector2d, int>();
            for (int i = 0; i < s.V.Count; ++i) at[Plan(s.V[i])] = i;
            var surveyed = lines.SelectMany((l, i) => l.Points.Select((p, j) => (p: new Vector2d(p.x + 0.0, p.y + 0.0), z: l.Z[j]))).ToList();
            var used = new bool[s.Lines.Count];
            foreach (var g in surveyed.GroupBy(q => q.p)) {
                if (!at.TryGetValue(g.Key, out int v)) {
                    // (merged with another vertex, or cut away)
                    if (!NearRing(g.Key, tol) && InDomain(g.Key) && !surveyed.Any(q => q.p != g.Key && (q.p - g.Key).Length <= tol)) bad("line vertex", g.Key + " is no vertex");
                    continue;
                }
                double lo = g.Min(q => q.z), hi = g.Max(q => q.z);
                if (surveyed.Any(q => q.p != g.Key && (q.p - g.Key).Length <= tol)) continue;
                if (s.V[v].z != 0.5 * lo + 0.5 * hi) bad("line height", g.Key + " has " + s.V[v].z + " instead of " + (0.5 * lo + 0.5 * hi));
            }
            foreach (TerrainBreakline l in lines)
                for (int j = 0; j + 1 < l.Points.Count; ++j) {
                    Vector2d a = l.Points[j], b = l.Points[j + 1];
                    double length = (b - a).Length;
                    if (length <= tol) continue;
                    var cover = new List<(double, double)>();
                    for (int k = 0; k < s.Lines.Count; ++k) {
                        Vector3d p = s.V[s.Lines[k].a], q = s.V[s.Lines[k].b];
                        if (Distance(a, b, Plan(p), out double tp) > tol || Distance(a, b, Plan(q), out double tq) > tol) continue;
                        used[k] = true;
                        cover.Add((Math.Min(tp, tq), Math.Max(tp, tq)));
                        double slope = Math.Abs(l.Z[j + 1] - l.Z[j]) / length;
                        foreach ((double t, double z) in new[] { (tp, p.z), (tq, q.z) })
                            if (Math.Abs(l.Z[j] + t * (l.Z[j + 1] - l.Z[j]) - z) > maxError * (1 + 1e-9) + 3 * tol * slope + 1e-13 * (Math.Abs(l.Z[j]) + Math.Abs(l.Z[j + 1])))
                                bad("line height", "a piece is " + (l.Z[j] + t * (l.Z[j + 1] - l.Z[j]) - z) + " off its line");
                    }
                    cover.Sort();
                    cover.Add((1, 1));
                    double done = 0, eps = 2 * tol / length;
                    foreach ((double t0, double t1) in cover) {
                        for (int k = 1; t0 - done > 2 * eps && k < 16; ++k) {
                            Vector2d m = a + (done + (t0 - done) * k / 16) * (b - a);
                            if (!NearRing(m, 4 * tolerance) && InDomain(m)) { bad("line missing", "from " + done + " to " + t0 + " of a segment"); break; }
                        }
                        done = Math.Max(done, t1);
                    }
                }
            for (int k = 0; k < used.Length; ++k)
                if (!used[k]) {
                    Vector2d p = Plan(s.V[s.Lines[k].a]), q = Plan(s.V[s.Lines[k].b]);
                    double off = lines.Min(l => Enumerable.Range(0, l.Points.Count - 1).Min(j => Math.Max(Distance(l.Points[j], l.Points[j + 1], p), Distance(l.Points[j], l.Points[j + 1], q))));
                    if (off > tol) bad("line piece", "on no line, " + off / tolerance + " times the tolerance off the nearest");
                }
        }

        // Every point of the domain is within MaxError of the surface or a listed conflict, exactly; and the listed ones are real.
        void CheckPoints(Snapshot s, Action<string, string> bad)
        {
            BigInteger limit = Whole(maxError, ez);
            P2[] v = s.V.Select(p => W(Plan(p))).ToArray();
            BigInteger[] z = s.V.Select(p => Whole(p.z, ez)).ToArray();
            Vector2d lo = new Vector2d(s.V.Min(p => p.x), s.V.Min(p => p.y)), size = new Vector2d(s.V.Max(p => p.x), s.V.Max(p => p.y)) - lo;
            int g = Math.Max(1, (int)Math.Sqrt(s.T.Count));
            var cells = new List<int>[g * g];
            int Cell(double c, double low, double w) => w > 0 ? Math.Max(0, Math.Min(g - 1, (int)((c - low) / w * g))) : 0;
            for (int t = 0; t < s.T.Count; ++t) {
                Vector3d a = s.V[s.T[t].a], b = s.V[s.T[t].b], c = s.V[s.T[t].c];
                for (int x = Cell(Math.Min(a.x, Math.Min(b.x, c.x)), lo.x, size.x); x <= Cell(Math.Max(a.x, Math.Max(b.x, c.x)), lo.x, size.x); ++x)
                    for (int y = Cell(Math.Min(a.y, Math.Min(b.y, c.y)), lo.y, size.y); y <= Cell(Math.Max(a.y, Math.Max(b.y, c.y)), lo.y, size.y); ++y)
                        (cells[y * g + x] ??= new List<int>()).Add(t);
            }
            var listed = new HashSet<int>(s.Conflicts);
            var pieces = new HashSet<(int, int)>(s.Lines.SelectMany(e => new[] { (e.a, e.b), (e.b, e.a) }));
            var lineVertices = new HashSet<int>(s.Lines.SelectMany(e => new[] { e.a, e.b }));
            var groups = points.Select((p, i) => (p, i)).GroupBy(q => (q.p.x, q.p.y));
            int outside = 0, unsure = 0;
            double worst = 0;
            foreach (var group in groups) {
                Vector3d p = group.First().p;
                int first = group.First().i, count = group.Count();
                P2 w = W(Plan(p));
                BigInteger pz = Whole(p.z, ez);
                bool found = false, over = false, onLine = false;
                foreach (int t in cells[Cell(p.y, lo.y, size.y) * g + Cell(p.x, lo.x, size.x)] ?? new List<int>()) {
                    Index3i q = s.T[t];
                    BigInteger a = Cross(v[q.b], v[q.c], w), b = Cross(v[q.c], v[q.a], w), c = Cross(v[q.a], v[q.b], w);
                    if (a.Sign < 0 || b.Sign < 0 || c.Sign < 0) continue;
                    found = true;
                    BigInteger det = a + b + c, e = BigInteger.Abs(a * z[q.a] + b * z[q.b] + c * z[q.c] - det * pz);
                    if (e > limit * det) over = true;
                    if (det.Sign > 0 && !e.IsZero && count == 1) worst = Math.Max(worst, Math.Exp(BigInteger.Log(e) - BigInteger.Log(det) + ez * Math.Log(2)));
                    if ((a.IsZero && pieces.Contains((q.b, q.c))) || (b.IsZero && pieces.Contains((q.c, q.a))) || (c.IsZero && pieces.Contains((q.a, q.b)))) onLine = true;
                    for (int k = 0; k < 3; ++k)
                        if (v[q[k]].X == w.X && v[q[k]].Y == w.Y && (lineVertices.Contains(q[k]) || OnInputLine(Plan(p)))) onLine = true;
                }
                if (!found && rings.Skip(1).Any(r => r != null) && OnInputLine(Plan(p), 2.5) && NearRing(Plan(p), 4 * tolerance, 0, 1)) {
                    // a line along the border can run up to the tolerance inside of a point, which then counts as one on the line (and the plan moves a line that much)
                    unsure += count;
                    if (listed.Contains(first) && !OffInputLine(p)) bad("conflict", "point " + first + " is listed but within MaxError of its line");
                    continue;
                }
                bool near = NearRing(Plan(p), 4 * tolerance);
                if (!found && !near && InDomain(Plan(p))) bad("lost point", first + " in the domain is on no triangle");
                if (found && !near && !InDomain(Plan(p))) bad("domain", "point " + first + " outside is on a triangle");
                if (!found) outside += count;
                if (near && !(hull.Contains(Plan(p)) && !NearRing(Plan(p), 4 * tolerance, 1))) unsure += count;   // (a corner of the hull is sure)
                if (count > 1) continue;   // (which height represents them depends on the mode)
                if (over && !(listed.Contains(first) && onLine)) bad("over the bound", "point " + first);
                if (listed.Contains(first) && !over) bad("conflict", "point " + first + " is listed but within MaxError");
            }
            if (Math.Abs(outside - s.Outside) > unsure * (rings[1] == null && holes.Count == 0 ? 0 : 1)) bad("points outside", s.Outside + " instead of " + outside);
            if (worst > s.Achieved * (1 + 1e-9) + 1e-300) bad("achieved error", s.Achieved + " but a point is " + worst + " off");
            if (s.Met != (s.Conflicts.Count == 0)) bad("conflict", "the bound is reported as " + (s.Met ? "met" : "not met"));
        }

        bool OffInputLine(Vector3d p) => lines.Any(l => Enumerable.Range(0, l.Points.Count - 1).Any(j => {
            Vector2d a = l.Points[j], d = l.Points[j + 1] - a;
            double t = Math.Max(0, Math.Min(1, (Plan(p) - a).Dot(d) / d.LengthSquared));
            return Distance(a, l.Points[j + 1], Plan(p)) <= 2.5 * tolerance && Math.Abs(l.Z[j] + t * (l.Z[j + 1] - l.Z[j]) - p.z) > maxError * (1 - 1e-9);
        }));

        // (finds also a vertex whose line pieces all lie in holes)
        bool OnInputLine(Vector2d p, double times = 1) => lines.Any(l => Enumerable.Range(0, l.Points.Count - 1).Any(j => Distance(l.Points[j], l.Points[j + 1], p) <= times * tolerance));

        void CheckSteps(Snapshot s, Action<string, string> bad)
        {
            if (lines.Count == 0) { if (s.Steps.Count > 0) bad("steps", "without lines"); return; }
            List<Vector2d> scan = Hull(points.Select(Plan).ToList());
            double area = 0;
            for (int i = 1; i + 1 < scan.Count; ++i) { Vector2d u = scan[i] - scan[0], w = scan[i + 1] - scan[0]; area += 0.5 * (u.x * w.y - u.y * w.x); }
            double d = Math.Sqrt(area / points.Select(Plan).Distinct().Count()) / 50;
            if (Math.Abs(d - s.StepDistance) > 1e-9 * d) bad("steps", "distance " + s.StepDistance + " instead of " + d);
            var onLine = new HashSet<int>(s.Lines.SelectMany(e => new[] { e.a, e.b }));
            // (within the tolerance of a line but on no listed piece: a line vertex whose pieces lie in holes, or a point beside a line: either is right)
            var perhaps = new HashSet<int>(Enumerable.Range(0, s.V.Count).Where(i => OnInputLine(Plan(s.V[i]))));
            var steps = new HashSet<int>(s.Steps);
            for (int t = 0; t < s.T.Count; ++t) {
                Vector3d a = s.V[s.T[t].a], b = s.V[s.T[t].b], c = s.V[s.T[t].c];
                double rise = Math.Max(a.z, Math.Max(b.z, c.z)) - Math.Min(a.z, Math.Min(b.z, c.z));
                // the highest rise per length in plan: along the normal's plan direction
                Vector3d n = (b - a).Cross(c - a);
                double slope = n.z > 0 ? Math.Sqrt(n.x * n.x + n.y * n.y) / n.z : double.PositiveInfinity;
                bool any = onLine.Contains(s.T[t].a) || onLine.Contains(s.T[t].b) || onLine.Contains(s.T[t].c);
                bool step = any && rise > maxError && slope * d > maxError;
                if (!any && (perhaps.Contains(s.T[t].a) || perhaps.Contains(s.T[t].b) || perhaps.Contains(s.T[t].c))) continue;
                if (step != steps.Contains(t) && Math.Abs(slope * d - maxError) > 1e-6 * maxError + 1e-6 * slope * d) bad("steps", "triangle " + t + (step ? " is missing" : " is no step"));
            }
        }

        double OutsideLength()
        {
            List<Vector2d> scan = Hull(points.Select(Plan).ToList());
            // each place counts once, however many lines run there: by the pieces between all vertices and crossings
            var segs = lines.SelectMany(l => Enumerable.Range(0, l.Points.Count - 1).Select(j => (a: l.Points[j], b: l.Points[j + 1]))).Where(q => (q.b - q.a).Length > 0).ToList();
            double sum = 0;
            for (int i = 0; i < segs.Count; ++i) {
                (Vector2d a, Vector2d b) = segs[i];
                double t0 = 0, t1 = 1, len = (b - a).Length;
                for (int k = 0; k < scan.Count; ++k) {
                    Vector2d p = scan[k], q = scan[(k + 1) % scan.Count], d = q - p;
                    double u = (d.x * (a.y - p.y) - d.y * (a.x - p.x)) / d.Length, w = (d.x * (b.y - p.y) - d.y * (b.x - p.x)) / d.Length;
                    if (u >= -2 * tolerance && w >= -2 * tolerance) continue;
                    if (u < 0 && w < 0) { t0 = 1; t1 = 0; break; }
                    if (u < 0) t0 = Math.Max(t0, u / (u - w)); else t1 = Math.Min(t1, u / (u - w));
                }
                // the part outside, minus what an earlier segment covers
                var outside = t0 >= t1 ? new List<(double, double)> { (0, 1) } : new List<(double, double)> { (0, t0), (t1, 1) };
                for (int j = 0; j < i; ++j) {
                    if (Distance(segs[j].a, segs[j].b, a) > 2 * tolerance && Distance(segs[j].a, segs[j].b, b) > 2 * tolerance
                        && Distance(a, b, segs[j].a) > 2 * tolerance && Distance(a, b, segs[j].b) > 2 * tolerance) continue;
                    Vector2d d = b - a;
                    if (Math.Abs(d.x * (segs[j].a.y - a.y) - d.y * (segs[j].a.x - a.x)) / len > 2 * tolerance
                        || Math.Abs(d.x * (segs[j].b.y - a.y) - d.y * (segs[j].b.x - a.x)) / len > 2 * tolerance) continue;
                    double u = ((segs[j].a.x - a.x) * d.x + (segs[j].a.y - a.y) * d.y) / (len * len), w = ((segs[j].b.x - a.x) * d.x + (segs[j].b.y - a.y) * d.y) / (len * len);
                    if (u > w) (u, w) = (w, u);
                    outside = outside.SelectMany(o => new[] { (o.Item1, Math.Min(o.Item2, u)), (Math.Max(o.Item1, w), o.Item2) }).Where(o => o.Item2 > o.Item1).ToList();
                }
                sum += len * outside.Where(o => o.Item2 > o.Item1).Sum(o => o.Item2 - o.Item1);
            }
            return sum;
        }

        /// <summary>
        /// The largest height difference between two line segments at a place where both run (found by trying all pairs), and how much the
        /// tolerance of the plan can change it. Above MaxError the lines contradict each other.
        /// </summary>
        public double LargestContradiction(out double unsure)
        {
            var segs = lines.SelectMany(l => Enumerable.Range(0, l.Points.Count - 1).Select(j => (a: l.Points[j], b: l.Points[j + 1], za: l.Z[j], zb: l.Z[j + 1]))).ToList();
            double worst = lines.SelectMany(l => l.Points.Select((p, j) => (p, z: l.Z[j]))).GroupBy(q => q.p).Max(g => g.Max(q => q.z) - g.Min(q => q.z));
            unsure = 0;
            for (int i = 0; i < segs.Count; ++i)
                for (int j = 0; j < i; ++j) {
                    (Vector2d a, Vector2d b, double za, double zb) = segs[i];
                    (Vector2d c, Vector2d d, double zc, double zd) = segs[j];
                    double slope = Math.Abs(zb - za) / Math.Max((b - a).Length, 1e-300) + Math.Abs(zd - zc) / Math.Max((d - c).Length, 1e-300);
                    void At(Vector2d p)
                    {
                        if (Distance(a, b, p, out double t) > 1.01 * tolerance || Distance(c, d, p, out double u) > 1.01 * tolerance) return;
                        double dz = Math.Abs(za + t * (zb - za) - (zc + u * (zd - zc)));
                        if (dz > worst) worst = dz;
                    }
                    At(a); At(b); At(c); At(d);
                    Vector2d e = b - a, f = d - c, g = c - a;
                    double det = e.x * f.y - e.y * f.x;
                    if (det != 0) { double t = (g.x * f.y - g.y * f.x) / det; if (t >= 0 && t <= 1) At(a + t * e); }
                    unsure = Math.Max(unsure, 8 * tolerance * slope);
                }
            unsure += 1e-9 * (worst + maxError);
            return worst;
        }

        /// <summary>
        /// The faults of <see cref="Snapshot.Gap"/> against the surface that the points give without lines: compared with that surface at every
        /// place where a line crosses one of its edges, and at the line's own vertices, by trying all triangles.
        /// </summary>
        public List<string> CheckGaps(Snapshot s, DMesh3 bare, double crossingSlack)
        {
            var faults = new List<string>();
            List<Index3i> tris = bare.TriangleIndices().Select(t => bare.GetTriangle(t)).ToList();
            for (int i = 0; i < lines.Count; ++i) {
                double gap = double.NaN, touching = double.NaN;
                TerrainBreakline l = lines[i];
                for (int j = 0; j + 1 < l.Points.Count; ++j)
                    foreach ((double t, double z, bool inside) in Under(l.Points[j], l.Points[j + 1], bare, tris)) {
                        double d = Math.Abs(l.Z[j] + t * (l.Z[j + 1] - l.Z[j]) - z);
                        if (!(d <= touching)) touching = d;
                        if (inside && !(d <= gap)) gap = d;
                    }
                // (crossingSlack: where lines with different heights meet, the line itself moves by up to MaxError)
                // (a line that only touches the hull at a corner meets the surface there or, after the plan's rounding, not at all)
                double slack = crossingSlack + 1e-9 * maxError + 1e-6 * Math.Abs(double.IsNaN(touching) ? 0 : touching);
                bool Same(double want) => double.IsNaN(want) ? double.IsNaN(s.Gap[i]) : Math.Abs(want - s.Gap[i]) <= slack;
                if (!Same(gap) && !Same(touching)) faults.Add("gap of line " + i + ": " + s.Gap[i] + " instead of " + gap);
            }
            return faults;
        }

        // Height of the surface under a-b (z at a + t (b - a)) at both ends of the part in each triangle; inside: the part has a length.
        static IEnumerable<(double t, double z, bool inside)> Under(Vector2d a, Vector2d b, DMesh3 surface, List<Index3i> tris)
        {
            foreach (Index3i t in tris) {
                Vector3d p = surface.GetVertex(t.a), q = surface.GetVertex(t.b), r = surface.GetVertex(t.c);
                if (Math.Max(a.x, b.x) < Math.Min(p.x, Math.Min(q.x, r.x)) || Math.Min(a.x, b.x) > Math.Max(p.x, Math.Max(q.x, r.x))
                    || Math.Max(a.y, b.y) < Math.Min(p.y, Math.Min(q.y, r.y)) || Math.Min(a.y, b.y) > Math.Max(p.y, Math.Max(q.y, r.y))) continue;
                // clip a-b to the triangle; the difference is linear on the part inside
                double t0 = 0, t1 = 1;
                foreach ((Vector3d u, Vector3d w) in new[] { (p, q), (q, r), (r, p) }) {
                    double len = (Plan(w) - Plan(u)).Length;
                    double da = ((w.x - u.x) * (a.y - u.y) - (w.y - u.y) * (a.x - u.x)) / len, db = ((w.x - u.x) * (b.y - u.y) - (w.y - u.y) * (b.x - u.x)) / len;
                    if (da < 0 && db < 0) { t0 = 1; t1 = 0; }
                    else if (da < 0) t0 = Math.Max(t0, da / (da - db));
                    else if (db < 0) t1 = Math.Min(t1, da / (da - db));
                }
                if (t0 > t1 + 1e-12) continue;
                Vector3d n = (q - p).Cross(r - p);
                foreach (double at in new[] { t0, t1 }) {
                    Vector2d m = a - Plan(p) + at * (b - a);
                    yield return (at, p.z - (n.x * m.x + n.y * m.y) / n.z, t1 - t0 > 1e-9);
                }
            }
        }

        /// <summary>
        /// The largest height difference between the border of the result and the surface without rings, at all places where the border crosses
        /// an edge of that surface. With lines, that surface needs line vertices
        /// where the rings cut them, or it is another one.
        /// </summary>
        public static double BorderHeight(Snapshot s, DMesh3 bare)
        {
            List<Index3i> tris = bare.TriangleIndices().Select(t => bare.GetTriangle(t)).ToList();
            var edges = new HashSet<(int a, int b)>(s.T.SelectMany(t => new[] { (t.a, t.b), (t.b, t.c), (t.c, t.a) }));
            double worst = 0;
            foreach ((int a, int b) in edges.Where(e => !edges.Contains((e.b, e.a))))
                foreach ((double t, double z, bool inside) in Under(Plan(s.V[a]), Plan(s.V[b]), bare, tris))
                    if (inside) worst = Math.Max(worst, Math.Abs(s.V[a].z + t * (s.V[b].z - s.V[a].z) - z));
            return worst;
        }
    }
}
