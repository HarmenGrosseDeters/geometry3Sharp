// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    public partial class TerrainScatteredTIN
    {
        /// <summary>
        /// How far behind the border no height may be over the bound, as a part of the distance from the point there to its 8th nearest neighbour.
        /// That is twice the spacing on the outer row of a grid, so 1/100 is 2 % of the spacing around that very point.
        /// </summary>
        const double BorderDepth = 1.0 / 100;

        /// <summary> The hull as sides (kernel vertices, the surface to the left) and per side the cloud points that the border goes through instead of straight, or null. </summary>
        sealed class HullBorder
        {
            public List<Index2i> Sides;
            public List<int>[] Chains;
            /// <summary> that of the plan of the rings, 0 without rings </summary>
            public double Tolerance;
            /// <summary> per side the points behind it by at most twice the tolerance </summary>
            public List<int>[] OnSide;
            /// <summary> the scan points on or right behind the hull that are within the given tolerance of a breakline piece (kernel vertices A-B) </summary>
            public readonly Dictionary<int, LinePoint> NearLines = new Dictionary<int, LinePoint>();
        }

        /// <summary>
        /// The border of the points: the hull, except where a side runs straight past points right behind it with other heights. The outer row of a
        /// grid that is not parallel to the axes is straight only up to the rounding of its coordinates, so the hull passes most of its points by, and
        /// between hull and row stands a wall as thin as that rounding. Such a side is replaced by a chain through these points: afterwards no edge
        /// of the border is more than maxError off a point that is less than <see cref="BorderDepth"/> behind it. Null if no side is like this.
        /// With a <paramref name="tolerance"/> (that of the plan of the rings) a breakline with a vertex that close to a side or an end that close to a corner
        /// also changes the border: the plan bends it there.
        /// </summary>
        static HullBorder FindHullBorder(Refinement run, double maxError, double width, double tolerance)
        {
            var border = new HullBorder { Sides = run.HullSides(), Tolerance = tolerance };
            border.Chains = new List<int>[border.Sides.Count];
            border.OnSide = new List<int>[border.Sides.Count];
            bool changed = false;
            double most = Math.Min(width / 50, run.BuildPointBoxes());
            for (int i = 0; i < border.Chains.Length; ++i) {
                border.Chains[i] = run.HullChain(border, i, maxError, most);
                changed |= border.Chains[i] != null;
            }
            if (tolerance > 0) run.ListCornersAtLines(border);
            foreach (Index2i side in border.Sides)
                changed |= border.NearLines.ContainsKey(run.State.KToU[side.a]);
            return changed ? border : null;
        }

        /// <summary> Fixes this border in the refined surface and refines again. The strip between hull and chain belongs to no triangle, and holds no point. </summary>
        static bool FixHullBorder(Refinement run, HullBorder border)
        {
            for (int i = 0; i < border.Sides.Count; ++i) {
                int from = border.Sides[i].a;
                if (border.Chains[i] != null)
                    foreach (int u in border.Chains[i]) {
                        int v = run.InsertFixedVertex(u);
                        run.FixSegment(from, v, Refinement.RingEdge);
                        from = v;
                    }
                run.FixSegment(from, border.Sides[i].b, Refinement.RingEdge);
            }
            if (!run.TagDomain()) return run.Fail(TerrainScatteredTINStatus.TriangulationFailed, "the border of the points is not closed");
            var outside = new List<int>();
            if (!run.Reassign(outside) || !run.Refine()) return false;
            if (outside.Count > 0) return run.Fail(TerrainScatteredTINStatus.TriangulationFailed, "a point is outside the border of the points");
            if (run.TotalVertices > run.MaxVertices) run.HitLimit = true;
            return true;
        }

        sealed partial class Refinement
        {
            public int MaxVertices => maxVertices;

            /// <summary> how many of the <see cref="HullSides"/> go to the right (or straight up); the others go back to the left </summary>
            int sidesToTheRight;

            /// <summary> the sides of the hull as kernel vertices in order, the surface to the left, from the leftmost (then lowest) corner </summary>
            public List<Index2i> HullSides()
            {
                var next = new Dictionary<int, int>();
                int first = -1;
                for (int e = 0; e < 3 * Kernel.TriangleSlots; ++e) {
                    if (Kernel.IsGhost(e / 3) || !Kernel.IsGhost(Kernel.H[e] / 3)) continue;
                    int v = Kernel.V[e];
                    next.Add(v, Kernel.V[NextEdge(e)]);
                    if (first < 0 || ComparePlan(Kernel.Pts[v], Kernel.Pts[first]) < 0) first = v;
                }
                var sides = new List<Index2i>(next.Count);
                sidesToTheRight = 0;
                for (int v = first, n = 0; n < next.Count; ++n) {
                    int w = next[v];
                    sides.Add(new Index2i(v, w));
                    if (Kernel.Pts[w].x >= Kernel.Pts[v].x && sidesToTheRight == n) sidesToTheRight++;
                    v = w;
                }
                return sides;
            }

            /// <summary> Lists in nearSides the sides (not i) at most reach away from side i. </summary>
            void FindNearSides(List<Index2i> sides, int i, double reach)
            {
                nearSides.Clear();
                Vector2d a = Kernel.Pts[sides[i].a], b = Kernel.Pts[sides[i].b];
                double left = Math.Min(a.x, b.x) - reach, right = Math.Max(a.x, b.x) + reach;
                // one half of the sides goes to the right, the other to the left: in each of them those between left and right are in one row
                int First(int lo, int hi, Func<int, bool> reached)
                {
                    while (lo < hi) { int mid = (lo + hi) / 2; if (reached(mid)) hi = mid; else lo = mid + 1; }
                    return lo;
                }
                double End(int j) => Kernel.Pts[sides[j].b].x;
                double Start(int j) => Kernel.Pts[sides[j].a].x;
                void Test(int j)
                {
                    if (j == i) return;
                    Vector2d c = Kernel.Pts[sides[j].a], d = Kernel.Pts[sides[j].b];
                    double apart = Math.Min(Math.Min(ToSegment(a, b, c), ToSegment(a, b, d)), Math.Min(ToSegment(c, d, a), ToSegment(c, d, b)));
                    if (apart <= reach) nearSides.Add(sides[j]);
                }
                for (int j = First(0, sidesToTheRight, k => End(k) >= left); j < sidesToTheRight && Start(j) <= right; ++j) Test(j);
                for (int j = First(sidesToTheRight, sides.Count, k => End(k) <= right); j < sides.Count && Start(j) >= left; ++j) Test(j);
            }

            /// <summary>
            /// The pieces of this border in order, with their heights, for the plan of the rings. Its mesher knows no two things closer than its tolerance,
            /// so a point that close to a breakline is left out: the line is the border there. A line that ends at a corner takes its place (that end is one of the points in front then).
            /// </summary>
            public List<LinePlan.Segment> SidesOf(HullBorder border)
            {
                List<Index2i> sides = border.Sides;
                var line = new List<(int U, int Side)>();
                var changed = new bool[sides.Count];
                for (int i = 0; i < sides.Count; ++i) {
                    int u = State.KToU[sides[i].a];
                    changed[i] = border.NearLines.ContainsKey(u);
                    if (!changed[i]) line.Add((u, i));
                    if (border.Chains[i] == null) continue;
                    foreach (int v in border.Chains[i])
                        if (!border.NearLines.ContainsKey(v)) line.Add((v, i));
                }
                var pieces = new List<LinePlan.Segment>();
                for (int i = 0; i < line.Count; ++i) {
                    (int U, int Side) next = line[i + 1 < line.Count ? i + 1 : 0];
                    var piece = new List<int> { line[i].U, next.U };
                    // the sides from here to there, if a corner between them was left out
                    bool other = changed[line[i].Side];
                    var onSides = new List<int>(border.OnSide[line[i].Side]);
                    for (int side = line[i].Side; side != next.Side;) {
                        side = side + 1 < sides.Count ? side + 1 : 0;
                        other |= changed[side];
                        onSides.AddRange(border.OnSide[side]);
                    }
                    if (other) AddPointsInFront(piece, onSides, border.NearLines);
                    for (int k = 0; k + 1 < piece.Count; ++k) {
                        int u = piece[k], w = piece[k + 1];
                        pieces.Add(new LinePlan.Segment { P = new Vector2d(ux[u], uy[u]), Q = new Vector2d(ux[w], uy[w]), ZP = uz[u], ZQ = uz[w] });
                    }
                }
                return pieces;
            }

            /// <summary> Lists the corners of the hull that are within the tolerance of a vertex of a line, which is a neighbour of them then. </summary>
            public void ListCornersAtLines(HullBorder border)
            {
                foreach (Index2i side in border.Sides) {
                    int u = State.KToU[side.a];
                    if (u >= Cloud.Count) continue;
                    double nearest = border.Tolerance;
                    int first = Kernel.FindEdge(side.a, side.b), e = first;
                    do {
                        int v = Kernel.V[NextEdge(e)];
                        if (v != Kernel.Infinite && State.KToU[v] >= Cloud.Count && Kernel.Pts[v].Distance(Kernel.Pts[side.a]) is double d && d <= nearest) {
                            nearest = d;
                            border.NearLines[u] = new LinePoint { U = u, A = v, B = v, Beside = true };
                        }
                        e = Kernel.H[NextEdge(NextEdge(e))];
                    } while (e != first);
                }
            }

            // Without a corner that is beside a line the border can be behind the end of the line and the points on the side: the one farthest in front of
            // it goes between, until none is.
            void AddPointsInFront(List<int> piece, List<int> onSide, Dictionary<int, LinePoint> nearLines)
            {
                for (int i = 0; i + 1 < piece.Count;) {
                    var p = new Vector2d(ux[piece[i]], uy[piece[i]]);
                    var q = new Vector2d(ux[piece[i + 1]], uy[piece[i + 1]]);
                    double most = double.PositiveInfinity;
                    int first = -1;
                    foreach (int u in onSide) {
                        var c = new Vector2d(ux[u], uy[u]);
                        double along = (c - p).Dot(q - p);
                        if (nearLines.ContainsKey(u) || along <= 0 || along >= (q - p).LengthSquared || ExactPredicates.Orient2d(p, q, c) >= 0) continue;
                        double inside = Area(p, q, c);
                        if (first < 0 || inside < most) { first = u; most = inside; }
                    }
                    if (first < 0) ++i;
                    else piece.Insert(i + 1, first);
                }
            }

            /// <summary> a point behind a hull side a-b: at T (0 to 1) along it and Off inside of it </summary>
            struct Behind { public int U; public bool Vertex; public Vector2d P; public double Z, T, Off, Depth; }
            readonly List<Behind> behind = new List<Behind>();
            readonly List<Index2i> linesBehind = new List<Index2i>();
            int[] listed = Array.Empty<int>();

            /// <summary>
            /// The points (cloud indices) that the border at hull side i goes through between its ends, or null if it can stay straight.
            /// No depth is more than <paramref name="most"/> (a very narrow cloud would be eaten from both sides).
            /// </summary>
            public List<int> HullChain(HullBorder border, int i, double maxError, double most)
            {
                List<Index2i> sides = border.Sides;
                double tolerance = border.Tolerance;
                Index2i side = sides[i];
                int e = Kernel.FindEdge(side.a, side.b);
                border.OnSide[i] = new List<int>();
                if (IsFixed(e, LineEdge)) return null;   // a breakline is the border there
                Vector2d a = Kernel.Pts[side.a], b = Kernel.Pts[side.b];
                double za = uz[State.KToU[side.a]], zb = uz[State.KToU[side.b]], unit = Unit(a, b);
                most = Math.Max(most, 8 * unit);
                double Depth(int u) => u < Cloud.Count ? Math.Max(8 * unit, Math.Min(most, BorderDepth * NeighbourDistance(u))) : -1;

                // Which points matter depends on their own depth, so first look as far as a point can matter at all. The strips searched after that are as
                // deep as the points there need it.
                for (double reach = Math.Max(2 * most, 2 * tolerance); ; ) {
                    PointsBehind(e, reach, unit, Depth);
                    double depth = behind.Count == 0 ? 0 : behind.Max(q => q.Depth), strip = Math.Min(reach, Math.Max(2 * tolerance, 4 * depth));
                    behind.RemoveAll(q => q.Off > strip);
                    if (tolerance > 0) {
                        ListNearLines(State.KToU[side.a], a, tolerance, border.NearLines);
                        ListNearLines(State.KToU[side.b], b, tolerance, border.NearLines);
                        foreach (Behind q in behind) ListNearLines(q.U, q.P, tolerance, border.NearLines);
                        border.OnSide[i] = behind.Where(q => q.Off <= 2 * tolerance).Select(q => q.U).ToList();
                    }
                    bool wall = false;
                    foreach (Behind q in behind) {
                        wall |= q.Off <= q.Depth && Exceeds(q.Z - (za + q.T * (zb - za)), maxError, za, zb, q.Z);
                        // a line vertex that close to the side bends it in the plan of the rings, so the points beside that vertex have to hold the border in place
                        wall |= q.U >= Cloud.Count && q.Off <= tolerance;
                    }
                    if (!wall) return null;

                    // the chain can go deeper step by step; the strip that is searched must reach a depth behind it
                    double deepest;
                    for (; ; strip = Math.Min(reach, 4 * strip)) {
                        PointsBehind(e, strip, unit, Depth);
                        FindNearSides(sides, i, 2 * strip + 16 * unit);
                        deepest = 0;
                        List<int> chain = Chain(a, b, za, zb, maxError, unit, ref deepest);
                        if (deepest + most > reach) break;
                        if (chain == null || deepest + depth <= strip) return chain;
                    }
                    reach = 2 * (deepest + most);
                }
            }

            // The points inside the triangles as a tree of boxes over the Hilbert order, for the strips behind the sides: a big triangle holds many points
            // and lies behind many sides. Node i has the children 2i and 2i+1, leaf i the points from BoxPoints * (i - boxLeaves) on.
            const int BoxPoints = 16;
            AxisAlignedBox2d[] boxes;
            bool[] inside;
            double[] neighbourDistance;   // 0: not yet needed
            int boxLeaves;

            /// <summary> Builds the tree for the current triangles. Returns the largest depth (<see cref="BorderDepth"/>) that any point can have. </summary>
            public double BuildPointBoxes()
            {
                int n = Cloud.Count;
                inside = new bool[n];
                neighbourDistance = new double[n];
                for (int t = 0; t < Kernel.TriangleSlots; ++t)
                    for (int p = State.Slots[t].Head; p >= 0; p = State.Next[p]) if (p < n) inside[p] = true;
                boxLeaves = 1;
                while (boxLeaves * (long)BoxPoints < n) boxLeaves *= 2;
                boxes = new AxisAlignedBox2d[2 * boxLeaves];
                for (int i = 0; i < boxes.Length; ++i) boxes[i] = AxisAlignedBox2d.Empty;
                for (int u = 0; u < n; ++u) boxes[boxLeaves + u / BoxPoints].Contain(new Vector2d(ux[u], uy[u]));
                for (int i = boxLeaves - 1; i > 0; --i) { boxes[i] = boxes[2 * i]; boxes[i].Contain(boxes[2 * i + 1]); }

                // The 8 nearest neighbours of a point are no farther away than others in its own box. A box that is much longer than the distances found
                // so far, because the order jumps there, says little: look at its points.
                double widest = 0, farthest = 0;
                for (int from = 0; from < n; from += BoxPoints) {
                    int to = Math.Min(n, from + BoxPoints);
                    double most = to - from > nearest.Length ? boxes[boxLeaves + from / BoxPoints].DiagonalLength : double.PositiveInfinity;
                    if (most > 4 * farthest) {
                        most = 0;
                        for (int u = from; u < to; ++u) most = Math.Max(most, NeighbourDistance(u));
                        farthest = Math.Max(farthest, most);
                    }
                    widest = Math.Max(widest, most);
                }
                return BorderDepth * widest;
            }

            readonly double[] nearest = new double[8];
            readonly Stack<int> boxStack = new Stack<int>();

            /// <summary> the distance of scan point u to its 8th nearest neighbour </summary>
            double NeighbourDistance(int u)
            {
                if (neighbourDistance[u] > 0) return neighbourDistance[u];
                for (int k = 0; k < nearest.Length; ++k) nearest[k] = double.PositiveInfinity;
                double x = ux[u], y = uy[u];
                void Look(int leaf)
                {
                    int from = BoxPoints * (leaf - boxLeaves), to = Math.Min(Cloud.Count, from + BoxPoints);
                    for (int i = from; i < to; ++i) {
                        if (i == u) continue;
                        double dx = ux[i] - x, dy = uy[i] - y, d = dx * dx + dy * dy;
                        int k = nearest.Length - 1;
                        if (!(d < nearest[k])) continue;
                        for (; k > 0 && nearest[k - 1] > d; --k) nearest[k] = nearest[k - 1];
                        nearest[k] = d;
                    }
                }
                // its own box first, so that few others are near enough
                int own = boxLeaves + u / BoxPoints;
                Look(own);
                for (int node = own; node > 1; node /= 2) {
                    boxStack.Push(node ^ 1);
                    while (boxStack.Count > 0) {
                        int i = boxStack.Pop();
                        AxisAlignedBox2d box = boxes[i];
                        double dx = Math.Max(0, Math.Max(box.Min.x - x, x - box.Max.x)), dy = Math.Max(0, Math.Max(box.Min.y - y, y - box.Max.y));
                        if (!(dx * dx + dy * dy < nearest[nearest.Length - 1])) continue;
                        if (i >= boxLeaves) Look(i);
                        else { boxStack.Push(2 * i); boxStack.Push(2 * i + 1); }
                    }
                }
                return neighbourDistance[u] = Math.Sqrt(nearest[nearest.Length - 1]);
            }

            // over maxError, and by more than the rounding of the heights
            static bool Exceeds(double d, double maxError, double z0, double z1, double z2)
            {
                return Math.Abs(d) > maxError + Math.Max(Math.Abs(z0), Math.Max(Math.Abs(z1), Math.Abs(z2))) / (1L << 48);
            }

            // Quickhull and Douglas-Peucker in one: while a point is outside a chain edge the one farthest outside, else while a point less than
            // its depth behind the edge is more than maxError off it the worst one becomes a corner of the chain. Vertices that near go on it as well: they
            // would leave triangles as thin as the wall.
            List<int> Chain(Vector2d a, Vector2d b, double za, double zb, double maxError, double unit, ref double deepest)
            {
                // A sharp corner or a very narrow hull has points behind two sides. Each takes only those nearer to it than to any other: in a convex hull
                // these fill a convex part per side, which holds the whole chain, so chains of two sides can't cross.
                bool alongX = Math.Abs(b.x - a.x) >= Math.Abs(b.y - a.y);
                double Along(Vector2d p) => alongX ? (b.x > a.x ? p.x : -p.x) : (b.y > a.y ? p.y : -p.y);
                double from = Along(a), to = Along(b);
                var line = new List<Behind> { new Behind { U = -1, P = a, Z = za }, new Behind { U = -1, P = b, Z = zb, T = 1 } };
                foreach (Behind q in behind)
                    if (Along(q.P) > from && Along(q.P) < to && !Hidden(q.P, Along) && OwnPart(q, unit)) line.Add(q);
                line.Sort((p, q) => {
                    int c = Along(p.P).CompareTo(Along(q.P));
                    if (c == 0) c = p.Off.CompareTo(q.Off);
                    return c != 0 ? c : p.U.CompareTo(q.U);
                });

                var keep = new List<int>();
                var ranges = new Stack<Index2i>();
                ranges.Push(new Index2i(0, line.Count - 1));
                while (ranges.Count > 0) {
                    Index2i r = ranges.Pop();
                    Behind p = line[r.a], q = line[r.b];
                    double x0 = Along(p.P), dx = Along(q.P) - x0, length = p.P.Distance(q.P), most = 0;
                    int worst = -1, vertex = -1;
                    bool outer = false;
                    for (int k = r.a + 1; k < r.b; ++k) {
                        Behind c = line[k];
                        double x = Along(c.P);
                        if (x <= x0 || x >= x0 + dx) continue;   // (above or below a corner of the chain)
                        double inside = Area(p.P, q.P, c.P) / length;
                        if (inside <= 16 * unit && ExactPredicates.Orient2d(p.P, q.P, c.P) < 0) {
                            if (!outer || -inside > most) { outer = true; most = -inside; worst = k; }
                            continue;
                        }
                        if (outer || inside > c.Depth) continue;
                        if (c.Vertex) vertex = k;
                        double t = Math.Max(0, Math.Min(1, (c.P - p.P).Dot(q.P - p.P) / (length * length))), d = p.Z + t * (q.Z - p.Z) - c.Z;
                        if (Math.Abs(d) > most && Exceeds(d, maxError, p.Z, q.Z, c.Z)) { most = Math.Abs(d); worst = k; }
                    }
                    if (worst < 0) worst = vertex;
                    if (worst < 0) { if (r.a > 0) keep.Add(r.a); continue; }
                    // (of points at the same place along the side, as in rounded files, the outermost: the chain has all of them behind it)
                    while (worst - 1 > r.a && Along(line[worst - 1].P) == Along(line[worst].P)) --worst;
                    deepest = Math.Max(deepest, line[worst].Off);
                    ranges.Push(new Index2i(worst, r.b));
                    ranges.Push(new Index2i(r.a, worst));
                }
                if (keep.Count == 0) return null;

                // Every point behind the side has to be inside the chain, also those left out above. Several points at the same place along the side as a
                // corner of the hull belong to the next side, and can be in front of this chain by a rounding: there it gives up the deeper of its corners.
                for (var drop = new HashSet<int>(); ; drop.Clear()) {
                    foreach (Behind q in behind) {
                        double x = Along(q.P);
                        if (x < from || x > to) continue;
                        int lo = 0, hi = keep.Count;
                        while (lo < hi) { int mid = (lo + hi) / 2; if (Along(line[keep[mid]].P) <= x) lo = mid + 1; else hi = mid; }
                        int before = lo == 0 ? 0 : keep[lo - 1], after = lo == keep.Count ? line.Count - 1 : keep[lo];
                        if (ExactPredicates.Orient2d(line[before].P, line[after].P, q.P) < 0) drop.Add(after == line.Count - 1 || before > 0 && line[before].Off > line[after].Off ? before : after);
                    }
                    if (drop.Count == 0) break;
                    if (keep.RemoveAll(drop.Contains) == 0 || keep.Count == 0) return null;
                }
                return keep.ConvertAll(k => line[k].U);
            }

            // a breakline runs between the side and p
            bool Hidden(Vector2d p, Func<Vector2d, double> along)
            {
                foreach (Index2i l in linesBehind) {
                    Vector2d u = Kernel.Pts[l.a], w = Kernel.Pts[l.b];
                    if (along(u) > along(w)) (u, w) = (w, u);
                    if (along(u) < along(p) && along(p) < along(w) && ExactPredicates.Orient2d(u, w, p) > 0) return true;
                }
                return false;
            }

            // lists scan point u at p with the nearest breakline piece of linesBehind, if that is within the tolerance
            void ListNearLines(int u, Vector2d p, double tolerance, Dictionary<int, LinePoint> nearLines)
            {
                if (u >= Cloud.Count) return;
                foreach (Index2i l in linesBehind) {
                    double d = ToSegment(Kernel.Pts[l.a], Kernel.Pts[l.b], p);
                    if (d > tolerance) continue;
                    tolerance = d;
                    nearLines[u] = new LinePoint { U = u, A = l.a, B = l.b, Beside = true };
                }
            }

            readonly List<Index2i> nearSides = new List<Index2i>();

            bool OwnPart(in Behind q, double unit)
            {
                foreach (Index2i s in nearSides)
                    if (ToSegment(Kernel.Pts[s.a], Kernel.Pts[s.b], q.P) < q.Off + 16 * unit) return false;
                return true;
            }

            static double ToSegment(Vector2d c, Vector2d d, Vector2d p)
            {
                Vector2d cd = d - c, cp = p - c;
                return (cp - Math.Max(0, Math.Min(1, cp.Dot(cd) / cd.LengthSquared)) * cd).Length;
            }

            // All vertices and points at most limit behind the hull side (half-edge) and beside it, and the breakline pieces there: from the side through
            // all triangles that reach into that strip.
            void PointsBehind(int side, double limit, double unit, Func<int, double> depth)
            {
                behind.Clear();
                linesBehind.Clear();
                Vector2d a = Kernel.Pts[Kernel.V[side]], b = Kernel.Pts[Kernel.V[NextEdge(side)]], along = b - a;
                double length = along.Length, length2 = along.LengthSquared;
                if (seen.Length < Kernel.TriangleSlots) seen = new int[Kernel.TriangleSlots];
                if (listed.Length < State.KToU.Length) listed = new int[State.KToU.Length];
                seenStamp++;
                void Add(int u, Vector2d p, bool vertex)
                {
                    double off = Area(a, b, p) / length, t = (p - a).Dot(along) / length2;
                    if (off <= limit && t > 0 && t < 1) behind.Add(new Behind { U = u, Vertex = vertex, P = p, Z = uz[u], T = t, Off = off, Depth = depth(u) });
                }
                listed[Kernel.V[side]] = listed[Kernel.V[NextEdge(side)]] = seenStamp;
                sweep.Push(side / 3);
                while (sweep.Count > 0) {
                    int t = sweep.Pop();
                    if (seen[t] == seenStamp) continue;
                    seen[t] = seenStamp;
                    for (int e = 3 * t; e < 3 * t + 3; ++e) {
                        int v = Kernel.V[e], w = Kernel.V[NextEdge(e)];
                        if (listed[v] != seenStamp) { listed[v] = seenStamp; Add(State.KToU[v], Kernel.Pts[v], true); }
                        Vector2d pv = Kernel.Pts[v], pw = Kernel.Pts[w];
                        // the part of the edge beside the side, and its nearest end
                        double tv = (pv - a).Dot(along) / length2, tw = (pw - a).Dot(along) / length2, ov = Area(a, b, pv) / length, ow = Area(a, b, pw) / length;
                        if (tv <= 0 && tw <= 0 || tv >= 1 && tw >= 1) continue;
                        double At(double x) => ov + (x - tv) / (tw - tv) * (ow - ov);
                        double near = Math.Min(tv < 0 ? At(0) : tv > 1 ? At(1) : ov, tw < 0 ? At(0) : tw > 1 ? At(1) : ow);
                        if (near > limit) continue;
                        if (IsFixed(e, LineEdge)) linesBehind.Add(new Index2i(v, w));
                        int next = Kernel.H[e] / 3;
                        if (!Kernel.IsGhost(next)) sweep.Push(next);
                    }
                }
                // the points inside the triangles: of all boxes that reach into the strip
                Vector2d direction = along / length;
                sweep.Push(1);
                while (sweep.Count > 0) {
                    int i = sweep.Pop();
                    AxisAlignedBox2d box = boxes[i];
                    if (box.Max.x < box.Min.x) continue;
                    Vector2d c = box.Center - a, h = box.Diagonal * 0.5;
                    double s = c.Dot(direction), hs = h.x * Math.Abs(direction.x) + h.y * Math.Abs(direction.y) + 16 * unit, ho = h.x * Math.Abs(direction.y) + h.y * Math.Abs(direction.x) + 16 * unit;
                    if (s + hs < 0 || s - hs > length || c.y * direction.x - c.x * direction.y - ho > limit) continue;
                    if (i < boxLeaves) { sweep.Push(2 * i); sweep.Push(2 * i + 1); continue; }
                    int from = BoxPoints * (i - boxLeaves), to = Math.Min(Cloud.Count, from + BoxPoints);
                    for (int p = from; p < to; ++p) if (inside[p]) Add(p, new Vector2d(ux[p], uy[p]), false);
                }
                // a vertex of a breakline has no neighbours in the scan's order: it takes the depth of the scan point beside it
                if (behind.All(q => q.Depth >= 0)) return;
                behind.Sort((p, q) => p.T != q.T ? p.T.CompareTo(q.T) : p.Off != q.Off ? p.Off.CompareTo(q.Off) : p.U.CompareTo(q.U));
                int[] scan = Enumerable.Range(0, behind.Count).Where(i => behind[i].Depth >= 0).ToArray();
                for (int i = 0, k = 0; i < behind.Count; ++i) {
                    Behind q = behind[i];
                    if (q.Depth >= 0) continue;
                    while (k < scan.Length && scan[k] < i) ++k;
                    double before = k > 0 ? q.T - behind[scan[k - 1]].T : double.PositiveInfinity, after = k < scan.Length ? behind[scan[k]].T - q.T : double.PositiveInfinity;
                    q.Depth = scan.Length == 0 ? 8 * unit : behind[before <= after ? scan[k - 1] : scan[k]].Depth;
                    behind[i] = q;
                }
            }
        }
    }
}
