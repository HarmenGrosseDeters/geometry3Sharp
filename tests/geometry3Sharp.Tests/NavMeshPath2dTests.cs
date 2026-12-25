using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="NavMeshPath2d"/>. Oracles: the path starts and ends at the query points, its corners are mesh vertices, it has no collinear
    /// interior vertex, it passes every portal of the corridor in order, it is no longer than the polyline through the portal midpoints, and its
    /// length equals the shortest path through the portals in order, found by a brute force search over the portal ends (exact
    /// orientation tests; inputs have dyadic coordinates).
    /// </summary>
    public class NavMeshPath2dTests
    {
        static ConstrainedMesh2 Mesh(Polygon2d outer, params Polygon2d[] holes)
        {
            var input = new ConstrainedMesh2Input();
            void Add(Polygon2d ring, bool hole)
            {
                var ids = new int[ring.VertexCount];
                for (int i = 0; i < ids.Length; ++i) { ids[i] = input.Points.Count; input.Points.Add(ring[i]); }
                input.Rings.Add(new Mesh2Ring(ids, hole));
            }
            Add(outer, false);
            foreach (var h in holes) Add(h, true);
            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            return res.Mesh;
        }

        static Polygon2d Rect(double x0, double y0, double x1, double y1) =>
            new Polygon2d(new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) });

        static ConstrainedMesh2 Room()
        {
            return Mesh(Rect(0, 0, 40, 40), Rect(10, 10, 18, 18), Rect(24, 6, 32, 14), Rect(12, 26, 30, 34), Rect(33, 20, 37, 36));
        }

        static bool OnSegment(Vector2d a, Vector2d b, Vector2d p) =>
            ExactPredicates.Orient2d(a, b, p) == 0 && Math.Min(a.x, b.x) <= p.x && p.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= p.y && p.y <= Math.Max(a.y, b.y);

        static bool Touch(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
            if (o1 * o2 < 0 && o3 * o4 < 0) return true;
            return OnSegment(a, b, c) || OnSegment(a, b, d) || OnSegment(c, d, a) || OnSegment(c, d, b);
        }

        static bool Inside(ConstrainedMesh2 mesh, int t, Vector2d p)
        {
            Index3i tr = mesh.Triangles[t];
            for (int k = 0; k < 3; ++k)
                if (ExactPredicates.Orient2d(mesh.Vertices[tr[k]], mesh.Vertices[tr[(k + 1) % 3]], p) < 0) return false;
            return true;
        }

        /// <summary> Portals (left, right) of consecutive corridor triangles, from the mesh alone. </summary>
        static List<(Vector2d l, Vector2d r)> Portals(ConstrainedMesh2 mesh, IReadOnlyList<int> corridor)
        {
            var res = new List<(Vector2d, Vector2d)>();
            for (int i = 0; i + 1 < corridor.Count; ++i)
            {
                Index3i tr = mesh.Triangles[corridor[i]];
                for (int k = 0; k < 3; ++k)
                    if (mesh.Neighbours[corridor[i]][k] == corridor[i + 1])
                        res.Add((mesh.Vertices[tr[(k + 2) % 3]], mesh.Vertices[tr[(k + 1) % 3]]));
            }
            return res;
        }

        /// <summary>
        /// Shortest path through the corridor's portals in their order: every segment between two portal ends must cross the portals between them one
        /// after the other. Unlike a visibility graph on the union of the triangles, it cannot jump between triangles that only touch.
        /// </summary>
        static double BruteForce(ConstrainedMesh2 mesh, IReadOnlyList<int> corridor, Vector2d from, Vector2d to)
        {
            var portals = new List<(Vector2d l, Vector2d r)> { (from, from) };
            for (int i = 0; i + 1 < corridor.Count; ++i) {
                Index3i tr = mesh.Triangles[corridor[i]];
                for (int k = 0; k < 3; ++k)
                    if (mesh.Neighbours[corridor[i]][k] == corridor[i + 1]) portals.Add((mesh.Vertices[tr[(k + 2) % 3]], mesh.Vertices[tr[(k + 1) % 3]]));
            }
            portals.Add((to, to));
            var nodes = new List<(int level, Vector2d p)> { (0, from) };
            for (int i = 1; i + 1 < portals.Count; ++i) { nodes.Add((i, portals[i].l)); nodes.Add((i, portals[i].r)); }
            nodes.Add((portals.Count - 1, to));
            var dist = Enumerable.Repeat(double.PositiveInfinity, nodes.Count).ToArray();
            dist[0] = 0;
            for (int j = 1; j < nodes.Count; ++j)
                for (int i = 0; i < j; ++i) {
                    if (nodes[i].level >= nodes[j].level || double.IsPositiveInfinity(dist[i])) continue;
                    Vector2d u = nodes[i].p, v = nodes[j].p;
                    double d = dist[i] + (u - v).Length;
                    if (d >= dist[j]) continue;
                    bool ok = true;
                    double t = 0;      // how far along u-v the portals crossed so far are
                    for (int k = nodes[i].level + 1; ok && k < nodes[j].level; ++k) {
                        var (a, b) = portals[k];
                        if (u == v) ok = OnSegment(a, b, u);
                        else {
                            ok = SleeveSpan(u, v, a, b, out double lo, out double hi) && hi >= t - 1e-12;
                            t = Math.Max(t, lo);
                        }
                    }
                    if (ok) dist[j] = d;
                }
            return dist[nodes.Count - 1];
        }

        /// <summary> Parameter range on u-v (u != v) where it meets the closed segment a-b. </summary>
        static bool SleeveSpan(Vector2d u, Vector2d v, Vector2d a, Vector2d b, out double lo, out double hi)
        {
            lo = hi = 0;
            int o1 = ExactPredicates.Orient2d(u, v, a), o2 = ExactPredicates.Orient2d(u, v, b);
            Vector2d d = v - u, e = b - a, f = a - u;
            if (o1 == 0 && o2 == 0) {
                double ta = f.Dot(d) / d.LengthSquared, tb = (b - u).Dot(d) / d.LengthSquared;
                lo = Math.Max(0, Math.Min(ta, tb));
                hi = Math.Min(1, Math.Max(ta, tb));
                return lo <= hi + 1e-12;
            }
            if (o1 * o2 > 0 || ExactPredicates.Orient2d(a, b, u) * ExactPredicates.Orient2d(a, b, v) > 0) return false;
            lo = hi = (f.x * e.y - f.y * e.x) / (d.x * e.y - d.y * e.x);
            return true;
        }

        static void CheckPath(ConstrainedMesh2 mesh, NavPathResult res, Vector2d from, Vector2d to, bool brute)
        {
            Assert.True(res.Ok, res.Status.ToString());
            Assert.Equal(from, res.Path[0]);
            Assert.Equal(to, res.Path[res.Path.Count - 1]);
            var vset = new HashSet<Vector2d>(mesh.Vertices);
            for (int i = 1; i + 1 < res.Path.Count; ++i)
            {
                Assert.Contains(res.Path[i], vset);
                Assert.True(ExactPredicates.Orient2d(res.Path[i - 1], res.Path[i], res.Path[i + 1]) != 0, "collinear interior vertex");
            }
            var portals = Portals(mesh, res.Corridor);
            int seg = 0;
            foreach (var (l, r) in portals)
            {
                while (seg < res.Path.Count - 1 && !Touch(res.Path[seg], res.Path[seg + 1], l, r)) ++seg;
                Assert.True(seg < res.Path.Count - 1, "the path misses a portal, or passes them out of order");
            }
            double mids = 0; Vector2d cur = from;
            foreach (var (l, r) in portals) { Vector2d m = (l + r) * 0.5; mids += (m - cur).Length; cur = m; }
            mids += (to - cur).Length;
            Assert.True(res.Length <= mids + 1e-9, $"{res.Length} > midpoint polyline {mids}");
            Assert.True(res.Length >= (to - from).Length - 1e-9);
            if (brute) Assert.Equal(BruteForce(mesh, res.Corridor, from, to), res.Length, 9);
        }

        [Fact]
        public void Canary_LRoom_OneBendAtTheReflexCorner()
        {
            var mesh = Mesh(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 4), new Vector2d(4, 4), new Vector2d(4, 8), new Vector2d(0, 8) }));
            var nav = new NavMeshPath2d(mesh);
            var res = nav.Find(new Vector2d(7, 2), new Vector2d(2, 7));
            Assert.True(res.Ok);
            Assert.Equal(3, res.Path.Count);
            Assert.Equal(new Vector2d(4, 4), res.Path[1]);
            Assert.Equal(2 * Math.Sqrt(13), res.Length, 12);
            CheckPath(mesh, res, new Vector2d(7, 2), new Vector2d(2, 7), true);
        }

        [Fact]
        public void QueryPointOnAPortalEdge_AndStraightThroughACorner()
        {
            var mesh = Mesh(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 4), new Vector2d(4, 4), new Vector2d(4, 8), new Vector2d(0, 8) }));
            var nav = new NavMeshPath2d(mesh);
            // (7,1) lies on the diagonal from (8,0) to (4,4) and the straight line to (1,7) grazes the reflex corner (4,4): a path of two points
            var res = nav.Find(new Vector2d(7, 1), new Vector2d(1, 7));
            CheckPath(mesh, res, new Vector2d(7, 1), new Vector2d(1, 7), true);
            Assert.Equal(2, res.Path.Count);
            Assert.Equal(6 * Math.Sqrt(2), res.Length, 12);
            Assert.Equal(2, nav.Find(new Vector2d(1, 7), new Vector2d(7, 1)).Path.Count);   // the same with the end point on the diagonal
            // (6,2) to (2,6) also grazes the corner (4,4) without starting on an edge: the corner is a collinear point and is not in the path
            var graze = nav.Find(new Vector2d(6, 2), new Vector2d(2, 6));
            CheckPath(mesh, graze, new Vector2d(6, 2), new Vector2d(2, 6), true);
            Assert.Equal(2, graze.Path.Count);
            // the end point on a mesh vertex and a start on an edge
            CheckPath(mesh, nav.Find(new Vector2d(4, 4), new Vector2d(1, 7)), new Vector2d(4, 4), new Vector2d(1, 7), true);
        }

        [Fact]
        public void SameTriangle_StraightLine()
        {
            var mesh = Mesh(Rect(0, 0, 8, 8));
            var res = new NavMeshPath2d(mesh).Find(new Vector2d(1, 1), new Vector2d(2, 1.5));
            Assert.True(res.Ok);
            Assert.Equal(2, res.Path.Count);
        }

        [Fact]
        public void Room_RandomPairs_Oracles()
        {
            var mesh = Room();
            var nav = new NavMeshPath2d(mesh);
            var rnd = new Random(5);
            int ok = 0, bends = 0;
            while (ok < 40)
            {
                var a = new Vector2d(rnd.Next(1, 39) + 0.25, rnd.Next(1, 39) + 0.25);
                var b = new Vector2d(rnd.Next(1, 39) + 0.25, rnd.Next(1, 39) + 0.25);
                if (!mesh.TryLocate(a, out _) || !mesh.TryLocate(b, out _)) continue;
                var res = nav.Find(a, b);
                CheckPath(mesh, res, a, b, true);
                if (res.Path.Count > 2) ++bends;
                ++ok;
            }
            Assert.True(bends >= 10, "the pairs should need corners (" + bends + ")");
        }

        [Fact]
        public void Statuses_OutsideNoPathInvalidCorridor()
        {
            var mesh = Room();
            var nav = new NavMeshPath2d(mesh);
            Assert.Equal(NavPathStatus.StartOutside, nav.Find(new Vector2d(14, 14), new Vector2d(2, 2)).Status);   // inside a hole
            Assert.Equal(NavPathStatus.EndOutside, nav.Find(new Vector2d(2, 2), new Vector2d(50, 2)).Status);
            Assert.Equal(NavPathStatus.InvalidCorridor, nav.StringPull(new[] { 0, mesh.Triangles.Count - 1 }, new Vector2d(0, 0), new Vector2d(1, 1)).Status);
            Assert.Equal(NavPathStatus.InvalidCorridor, nav.StringPull(new[] { 0 }, mesh.Vertices[mesh.Triangles[0].a], new Vector2d(50, 50)).Status);
            Assert.Equal(NavPathStatus.InvalidCorridor, nav.StringPull(new int[0], new Vector2d(0, 0), new Vector2d(1, 1)).Status);

            // a wall from side to side: no way across
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 4), new Vector2d(8, 8), new Vector2d(0, 8), new Vector2d(0, 4) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5 }));
            input.Segments.Add(new Mesh2Segment(5, 2));
            var walled = new ConstrainedDelaunayMesh2().Compute(input).Mesh;
            Assert.Equal(NavPathStatus.NoPath, new NavMeshPath2d(walled).Find(new Vector2d(2, 1), new Vector2d(2, 7)).Status);
            Assert.True(new NavMeshPath2d(walled).Find(new Vector2d(2, 1), new Vector2d(6, 3)).Ok);
        }

        [Fact]
        public void GrazingTwoCorners_NoCollinearCornerInThePath()
        {
            // a hall whose floor bump touches y = 1 at x = 3 and whose ceiling bump touches y = 1 at x = 6: the straight line grazes both
            var hall = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(3, 1), new Vector2d(4, 0), new Vector2d(9, 0), new Vector2d(9, 2),
                new Vector2d(7, 2), new Vector2d(6, 1), new Vector2d(5, 2), new Vector2d(0, 2) });
            var mesh = Mesh(hall);
            var a = new Vector2d(0.5, 1); var b = new Vector2d(8.5, 1);
            var res = new NavMeshPath2d(mesh).Find(a, b);
            CheckPath(mesh, res, a, b, true);
            Assert.Equal(2, res.Path.Count);
            Assert.Equal(8.0, res.Length, 12);
        }

        [Fact]
        public void CorridorAroundAHole_StaysInTheSleeve()
        {
            // the eight triangles around a square hole, all the way round: the first and the last one share an edge, but the path must not use it
            var mesh = Mesh(Rect(0, 0, 12, 12), Rect(4, 4, 8, 8));
            var corridor = new List<int> { 0 };
            for (int prev = -1, t = 0; corridor.Count < mesh.Triangles.Count;)
                for (int k = 0; k < 3; ++k) {
                    int n = mesh.Neighbours[t][k];
                    if (n >= 0 && n != prev && !corridor.Contains(n)) { corridor.Add(n); prev = t; t = n; break; }
                }
            Vector2d Centroid(int t) => (mesh.Vertices[mesh.Triangles[t].a] + mesh.Vertices[mesh.Triangles[t].b] + mesh.Vertices[mesh.Triangles[t].c]) / 3.0;
            Vector2d from = Centroid(corridor[0]), to = Centroid(corridor[corridor.Count - 1]);
            var res = new NavMeshPath2d(mesh).StringPull(corridor, from, to);
            CheckPath(mesh, res, from, to, true);
            Assert.True(res.Length > 3 * (to - from).Length, "the path goes round the hole");
        }

        [Fact]
        public void StringPull_RefusesACorridorThatTurnsBack()
        {
            var mesh = Mesh(Rect(0, 0, 8, 8));
            var res = new NavMeshPath2d(mesh).StringPull(new[] { 0, 1, 0 },
                (mesh.Vertices[mesh.Triangles[0].a] + mesh.Vertices[mesh.Triangles[0].b] + mesh.Vertices[mesh.Triangles[0].c]) / 3.0,
                (mesh.Vertices[mesh.Triangles[0].a] + mesh.Vertices[mesh.Triangles[0].b] + mesh.Vertices[mesh.Triangles[0].c]) / 3.0);
            Assert.Equal(NavPathStatus.InvalidCorridor, res.Status);
        }

        [Fact]
        public void PointOnAWall_StartsToEitherSide()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10), new Vector2d(5, 1), new Vector2d(5, 9) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Segments.Add(new Mesh2Segment(4, 5));
            var nav = new NavMeshPath2d(new ConstrainedDelaunayMesh2().Compute(input).Mesh);
            var wall = new Vector2d(5, 5);
            foreach (var other in new[] { new Vector2d(4, 5), new Vector2d(6, 5) })
            {
                Assert.Equal(1.0, nav.Find(wall, other).Length, 12);
                Assert.Equal(1.0, nav.Find(other, wall).Length, 12);
            }
            var along = nav.Find(new Vector2d(5, 2), new Vector2d(5, 7));
            Assert.Equal(2, along.Path.Count);
        }

        [Fact]
        public void PinchVertex_ReachesBothAreas()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4),
                new Vector2d(8, 4), new Vector2d(8, 8), new Vector2d(4, 8) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Rings.Add(new Mesh2Ring(new[] { 2, 4, 5, 6 }));
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, tri.Status);
            var nav = new NavMeshPath2d(tri.Mesh);
            var pinch = new Vector2d(4, 4);
            foreach (var p in new[] { new Vector2d(1, 2), new Vector2d(7, 6) })
            {
                Assert.True(nav.Find(pinch, p).Ok);
                Assert.True(nav.Find(p, pinch).Ok);
            }
        }

        [Fact]
        public void TinyScale_NoCollinearCorner()
        {
            double s = Math.Pow(2, -600);
            var hall = new[] { (0.0, 0.0), (2, 0), (3, 1), (4, 0), (9, 0), (9, 2), (7, 2), (6, 1), (5, 2), (0, 2) };
            var mesh = Mesh(new Polygon2d(hall.Select(p => new Vector2d(p.Item1 * s, p.Item2 * s))));
            var res = new NavMeshPath2d(mesh).Find(new Vector2d(0.5 * s, s), new Vector2d(8.5 * s, s));
            Assert.Equal(2, res.Path.Count);
        }

        [Fact]
        public void Reuse_And_Determinism()
        {
            var mesh = Room();
            var nav = new NavMeshPath2d(mesh);
            var a = new Vector2d(2.25, 2.25); var b = new Vector2d(37.25, 38.25);
            var r1 = nav.Find(a, b); var r2 = nav.Find(a, b); var r3 = new NavMeshPath2d(mesh).Find(a, b);
            Assert.Equal(r1.Path, r2.Path); Assert.Equal(r1.Path, r3.Path); Assert.Equal(r1.Corridor, r3.Corridor);
        }

        [Fact]
        public void Invariance_Similarities()
        {
            var a = new Vector2d(2.25, 2.25); var b = new Vector2d(37.25, 38.25);
            var baseRes = new NavMeshPath2d(Room()).Find(a, b);
            Assert.True(baseRes.Ok);
            foreach (var s in Similarity.All2D())
            {
                Polygon2d T(Polygon2d p) => new Polygon2d(p.Vertices.Select(s.Apply2d));
                var mesh = Mesh(T(Rect(0, 0, 40, 40)), T(Rect(10, 10, 18, 18)), T(Rect(24, 6, 32, 14)), T(Rect(12, 26, 30, 34)), T(Rect(33, 20, 37, 36)));
                var res = new NavMeshPath2d(mesh).Find(s.Apply2d(a), s.Apply2d(b));
                Assert.True(res.Ok, s.Name);
                if (s.IsExact)
                {
                    Assert.Equal(baseRes.Path.Count, res.Path.Count);
                    for (int i = 0; i < res.Path.Count; ++i) Assert.Equal(s.Apply2d(baseRes.Path[i]), res.Path[i]);
                }
                else
                {
                    Assert.True(res.Length >= (s.Apply2d(b) - s.Apply2d(a)).Length - 1e-9 * s.Scale);
                    for (int i = 1; i + 1 < res.Path.Count; ++i)
                        Assert.True(ExactPredicates.Orient2d(res.Path[i - 1], res.Path[i], res.Path[i + 1]) != 0, s.Name);
                }
            }
        }

        [Fact]
        public void PathFromAPointToItself_HasAStartAndAnEnd()
        {
            // inside of a triangle, on an edge or side and on a corner of the mesh; it had one point only (#3898, M1-08)
            foreach (var s in Similarity.All2D())
            {
                var mesh = Mesh(new Polygon2d(Rect(0, 0, 8, 8).Vertices.Select(s.Apply2d)));
                var nav = new NavMeshPath2d(mesh);
                foreach (Vector2d q in new[] { s.Apply2d(new Vector2d(1, 2)), mesh.Vertices[0], mesh.Vertices[2] })
                {
                    var found = nav.Find(q, q);
                    Assert.True(found.Ok, s.Name);
                    Assert.Equal(new[] { q, q }, found.Path);
                    Assert.Equal(0.0, found.Length);
                }
            }
            // a corridor of both triangles of the square, start and end on their common corner
            var square = Mesh(Rect(0, 0, 8, 8));
            Assert.Equal(2, square.Triangles.Count);
            Vector2d corner = square.Vertices.First(v => Inside(square, 0, v) && Inside(square, 1, v));
            var pulled = new NavMeshPath2d(square).StringPull(new[] { 0, 1 }, corner, corner);
            Assert.True(pulled.Ok);
            Assert.Equal(new[] { corner, corner }, pulled.Path);
            Assert.Equal(new[] { 0, 1 }, pulled.Corridor);
        }
    }
}
