// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// The rings of TerrainPolygonStatistics: exact checks and orientation.
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    public sealed partial class TerrainPolygonStatistics
    {
        static PlanPolygon Refuse(PolygonHeightStatistics result, PolygonHeightStatisticsStatus status, string message)
        {
            result.Status = status;
            result.Message = message;
            return null;
        }

        /// <summary> the checked and oriented outline of one polygon, or null with the status set </summary>
        static PlanPolygon Prepare(Vector2d[][] rings, Frame frame, PolygonHeightStatistics result)
        {
            for (int r = 0; r < rings.Length; ++r)
                foreach (var v in rings[r]) {
                    if (double.IsNaN(v.x) || double.IsNaN(v.y) || double.IsInfinity(v.x) || double.IsInfinity(v.y))
                        return Refuse(result, PolygonHeightStatisticsStatus.NonFinite, "ring " + r + " has a coordinate that is not finite");
                    if (!Usable(v.x) || !Usable(v.y))
                        return Refuse(result, PolygonHeightStatisticsStatus.OutOfRange, "ring " + r + " has a coordinate above 2^200");
                }

            var points = new Point[rings.Length][];
            var areas = new BigInteger[rings.Length];         // twice the area, positive
            var all = new EdgeSet[rings.Length];
            for (int r = 0; r < rings.Length; ++r) {
                int n = rings[r].Length;
                if (n < 3)
                    return Refuse(result, PolygonHeightStatisticsStatus.TooFewPoints, "ring " + r + " has " + n + " points");
                var p = new Point[n];
                for (int i = 0; i < n; ++i)
                    p[i] = frame.Plan(rings[r][i].x, rings[r][i].y);

                Line first = Line.Through(p[0], p[1]);
                bool flat = true;
                for (int i = 2; i < n && flat; ++i)
                    flat = first.Side(p[i]) == 0;
                if (flat)
                    return Refuse(result, PolygonHeightStatisticsStatus.NoArea, "ring " + r + " encloses no area");

                var edges = new Edge[n];
                for (int i = 0; i < n; ++i)
                    edges[i] = new Edge(p[i], p[(i + 1) % n], Line.Through(p[i], p[(i + 1) % n]));
                var tree = new BoxTree(Array.ConvertAll(edges, e => new AxisAlignedBox2d(e.MinX, e.MinY, e.MaxX, e.MaxY)));
                for (int i = 0; i < n; ++i)
                    foreach (int j in tree.Query(edges[i].MinX, edges[i].MinY, edges[i].MaxX, edges[i].MaxY))     // neighbours share a corner, so they are among them
                        if (j > i && RingTouchesItself(edges[i], edges[j], j == i + 1, i == 0 && j == n - 1))
                            return Refuse(result, PolygonHeightStatisticsStatus.SelfCrossingRing, "ring " + r + ": edges " + i + " and " + j + " cross or touch");

                BigInteger twice = BigInteger.Zero;
                for (int i = 0; i < n; ++i)
                    twice += p[i].X * p[(i + 1) % n].Y - p[(i + 1) % n].X * p[i].Y;
                if (twice.IsZero)
                    return Refuse(result, PolygonHeightStatisticsStatus.NoArea, "ring " + r + " encloses no area");
                // outer counter-clockwise, holes clockwise: the inside of the polygon on the left of every edge
                if ((twice.Sign > 0) != (r == 0)) {
                    Array.Reverse(p);
                    for (int i = 0; i < n; ++i)
                        edges[i] = new Edge(p[i], p[(i + 1) % n], Line.Through(p[i], p[(i + 1) % n]));
                }
                points[r] = p;
                areas[r] = BigInteger.Abs(twice);
                all[r] = new EdgeSet(new List<Edge>(edges), new int[n]);
            }

            // holes: no crossing, no shared piece, inside the outer ring and not inside each other. Two holes whose boxes are apart cannot
            // do any of this to each other, so each hole is compared with the outer ring and the holes near it
            var ringBoxes = new AxisAlignedBox2d[rings.Length];
            for (int r = 0; r < rings.Length; ++r) {
                ringBoxes[r] = new AxisAlignedBox2d(rings[r][0]);
                foreach (var v in rings[r])
                    ringBoxes[r].Contain(v);
            }
            var ringTree = new BoxTree(ringBoxes);
            for (int r = 1; r < rings.Length; ++r) {
                var others = ringTree.Query(ringBoxes[r].Min.x, ringBoxes[r].Min.y, ringBoxes[r].Max.x, ringBoxes[r].Max.y);
                if (others[0] != 0)
                    others.Insert(0, 0);                        // also where it lies wholly outside
                foreach (int q in others) {
                    if (q == r) continue;
                    foreach (var e in all[r].All)
                        foreach (var f in all[q].Near(e.MinX, e.MinY, e.MaxX, e.MaxY))
                            if (!e.Misses(f) && CrossOrShare(e, f))
                                return Refuse(result, PolygonHeightStatisticsStatus.HoleOutsideOrCrossing, "ring " + r + " crosses ring " + q + " or shares an edge with it");
                    if (!OnItsSide(all[r], all[q], q == 0))
                        return Refuse(result, PolygonHeightStatisticsStatus.HoleOutsideOrCrossing,
                            q == 0 ? "ring " + r + " is outside the outer ring" : "ring " + r + " is inside ring " + q);
                }
            }

            BigInteger area = areas[0];
            for (int r = 1; r < rings.Length; ++r)
                area -= areas[r];
            if (area.Sign <= 0)
                return Refuse(result, PolygonHeightStatisticsStatus.NoArea, "the holes leave no area");

            var every = new List<Edge>();
            var ringStarts = new List<int>();
            foreach (int r in ringTree.Order) {                 // rings that lie close together follow each other
                int begin = every.Count;
                every.AddRange(all[r].All);
                while (ringStarts.Count < every.Count)
                    ringStarts.Add(begin);
            }
            var polygon = new PlanPolygon { Edges = new EdgeSet(every, ringStarts.ToArray()), TwiceArea = area };
            polygon.Box = new AxisAlignedBox2d(rings[0][0]);
            foreach (var v in rings[0])
                polygon.Box.Contain(v);
            var from = new List<Vector2d>(every.Count);
            var to = new List<Vector2d>(every.Count);
            var boxes = new List<AxisAlignedBox2d>(every.Count);
            foreach (var ring in rings)
                for (int i = 0; i < ring.Length; ++i) {
                    Vector2d a = ring[i], b = ring[(i + 1) % ring.Length];
                    from.Add(a);
                    to.Add(b);
                    var box = new AxisAlignedBox2d(a);
                    box.Contain(b);
                    boxes.Add(box);
                }
            polygon.From = from.ToArray();
            polygon.To = to.ToArray();
            polygon.EdgeBoxes = boxes.ToArray();
            polygon.EdgeTree = new BoxTree(polygon.EdgeBoxes);
            return polygon;
        }

        // e before f in the ring; next: f starts where e ends; wraps: e starts where f ends
        static bool RingTouchesItself(Edge e, Edge f, bool next, bool wraps)
        {
            if (next || wraps) {
                // neighbours share one corner; they touch elsewhere only if they run back along the same line
                Edge before = next ? e : f, after = next ? f : e;
                return before.Line.Side(after.V) == 0 && !before.Line.SameDirection(after.Line);
            }
            if (e.Misses(f))
                return false;
            int t1 = e.Line.Side(f.U), t2 = e.Line.Side(f.V), s1 = f.Line.Side(e.U), s2 = f.Line.Side(e.V);
            if (t1 * t2 < 0 && s1 * s2 < 0)
                return true;
            return On(e, f.U, t1) || On(e, f.V, t2) || On(f, e.U, s1) || On(f, e.V, s2);
        }

        // p on the closed edge e; side: of p against the line of e
        static bool On(Edge e, in Point p, int side)
        {
            return side == 0 && e.Line.Order(e.U, p) >= 0 && e.Line.Order(p, e.V) >= 0;
        }

        static bool CrossOrShare(Edge e, Edge f)
        {
            int t1 = e.Line.Side(f.U), t2 = e.Line.Side(f.V), s1 = f.Line.Side(e.U), s2 = f.Line.Side(e.V);
            if (t1 * t2 < 0 && s1 * s2 < 0)
                return true;
            if (t1 != 0 || t2 != 0)
                return false;
            // collinear: the two share more than a point if the later start is before the earlier end
            bool same = e.Line.SameDirection(f.Line);
            Point lo = same ? f.U : f.V, hi = same ? f.V : f.U;
            Point start = e.Line.Order(e.U, lo) > 0 ? lo : e.U, end = e.Line.Order(e.V, hi) < 0 ? hi : e.V;
            return e.Line.Order(start, end) > 0;
        }

        // every piece of ring between the points where it touches the other lies inside it (inside: true) or outside it
        static bool OnItsSide(EdgeSet ring, EdgeSet other, bool inside)
        {
            // the region of a hole is on the right of its edges; the winding number does not care about the direction
            var cuts = new List<Point>();
            foreach (var e in ring.All) {
                cuts.Clear();
                cuts.Add(e.U);
                var level = other.Near(e.MinX, e.MinY, e.MaxX, e.MaxY);
                foreach (var f in level)
                    if (e.Line.Side(f.U) == 0 && e.Line.Between(e.U, e.V, f.U))
                        cuts.Add(f.U);
                foreach (var f in level)
                    if (f.Line.Side(e.U) * f.Line.Side(e.V) < 0 && e.Line.Side(f.U) * e.Line.Side(f.V) <= 0 && !(e.Line.Side(f.U) == 0 && e.Line.Side(f.V) == 0))
                        cuts.Add(e.Line.Meet(f.Line));
                Line along = e.Line;
                cuts.Sort((a, b) => along.Order(b, a));
                cuts.Add(e.V);
                for (int i = 1; i < cuts.Count; ++i) {
                    Point a = cuts[i - 1], b = cuts[i];
                    if (a.SameAs(b)) continue;
                    var mid = new Point(a.X * b.W + b.X * a.W, a.Y * b.W + b.Y * a.W, 2 * a.W * b.W);
                    if ((Locate(other, mid, e.Line) == Where.Inside) != inside)
                        return false;
                }
            }
            return true;
        }
    }
}
