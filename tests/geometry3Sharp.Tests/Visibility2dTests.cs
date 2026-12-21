using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="Visibility2d"/> (triangular expansion). Oracles: a sampled point of the domain is in the result iff the segment from the eye to it
    /// crosses no wall (exact orientation tests; samples near the result boundary are left out and counted), the result is counter-clockwise and
    /// star-shaped around the eye, and closed form areas.
    /// </summary>
    public class Visibility2dTests
    {
        static Polygon2d Rect(double x0, double y0, double x1, double y1) =>
            new Polygon2d(new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) });

        static ConstrainedMesh2 Mesh(Polygon2d outer, Polygon2d[] holes, params (Vector2d, Vector2d)[] walls)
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
            foreach (var (a, b) in walls)
            {
                input.Points.Add(a); input.Points.Add(b);
                input.Segments.Add(new Mesh2Segment(input.Points.Count - 2, input.Points.Count - 1));
            }
            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            return res.Mesh;
        }

        static readonly Polygon2d[] NoHoles = new Polygon2d[0];

        static ConstrainedMesh2 Room() => Mesh(Rect(0, 0, 40, 40),
            new[] { Rect(10, 10, 18, 18), Rect(24, 6, 32, 14), Rect(12, 26, 30, 34), Rect(33, 20, 37, 36) },
            (new Vector2d(4, 22), new Vector2d(9, 30)), (new Vector2d(20, 20), new Vector2d(28, 22)));

        /// <summary> Wall segments of the mesh: the domain boundary and the constraints. </summary>
        static List<(Vector2d, Vector2d)> Walls(ConstrainedMesh2 mesh)
        {
            var res = new List<(Vector2d, Vector2d)>();
            foreach (var s in mesh.Subsegments) res.Add((mesh.Vertices[s.A], mesh.Vertices[s.B]));
            return res;
        }

        static bool Blocked(List<(Vector2d, Vector2d)> walls, Vector2d eye, Vector2d q)
        {
            foreach (var (a, b) in walls)
                if (ExactPredicates.Orient2d(eye, q, a) * ExactPredicates.Orient2d(eye, q, b) <= 0 &&
                    ExactPredicates.Orient2d(a, b, eye) * ExactPredicates.Orient2d(a, b, q) <= 0 &&
                    !(ExactPredicates.Orient2d(eye, q, a) == 0 && ExactPredicates.Orient2d(eye, q, b) == 0))
                    return true;
            return false;
        }

        static double Distance(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d d = b - a;
            double t = d.LengthSquared == 0 ? 0 : Math.Max(0, Math.Min(1, (p - a).Dot(d) / d.LengthSquared));
            return (a + t * d - p).Length;
        }

        static void CheckAgainstSamples(ConstrainedMesh2 mesh, Vector2d eye, Visibility2dResult res, int seed, int samples, double size, Vector2d origin, double scale)
        {
            Assert.True(res.Ok, res.Status.ToString());
            Polygon2d p = res.Polygon;
            Assert.False(p.IsClockwise);
            for (int i = 0; i < p.VertexCount; ++i)
            {
                Vector2d a = p[i], b = p[(i + 1) % p.VertexCount];
                // star shaped: the eye is not on the outer side of any edge (up to the rounding of the computed points)
                double cross = (b.x - a.x) * (eye.y - a.y) - (b.y - a.y) * (eye.x - a.x);
                Assert.True(cross >= -1e-9 * size * size * scale * scale, "not star shaped");
            }
            for (int i = 0; i < p.VertexCount; ++i)
            {
                Vector2d u = p[(i + p.VertexCount - 1) % p.VertexCount], v = p[i], w = p[(i + 1) % p.VertexCount];
                Assert.False(ExactPredicates.Orient2d(u, v, w) == 0 && (v - u).Dot(w - v) <= 0, "a spike or a repeated vertex");
                Assert.False(ExactPredicates.Orient2d(u, v, w) == 0, "a vertex inside a straight run");
            }
            var walls = Walls(mesh);
            var rnd = new Random(seed);
            int tested = 0, skipped = 0, visible = 0;
            while (tested < samples)
            {
                var q = origin + scale * new Vector2d(rnd.NextDouble() * size, rnd.NextDouble() * size);
                if (!mesh.TryLocate(q, out _)) continue;
                bool nearBoundary = false;
                for (int i = 0; i < p.VertexCount && !nearBoundary; ++i)
                    nearBoundary = Distance(q, p[i], p[(i + 1) % p.VertexCount]) < 1e-7 * size * scale;
                if (nearBoundary) { if (++skipped > samples) break; continue; }
                ++tested;
                bool see = !Blocked(walls, eye, q);
                if (see) ++visible;
                Assert.True(see == p.Contains(q), $"sample {q}: visible {see}, inside {p.Contains(q)}, eye {eye}");
            }
            Assert.Equal(samples, tested);
        }

        [Fact]
        public void Canary_PillarShadow_AreaIsExact()
        {
            var mesh = Mesh(Rect(0, 0, 10, 10), new[] { Rect(4, 4, 6, 6) });
            var res = new Visibility2d(mesh).Compute(new Vector2d(2, 5));
            Assert.True(res.Ok);
            // behind the pillar the rays through its near corners hit x = 10 at y = 1 and y = 9: the hidden trapezoid (30) minus the pillar (4) is 26
            Assert.Equal(100 - 4 - 26, res.Polygon.Area, 9);
            CheckAgainstSamples(mesh, new Vector2d(2, 5), res, 1, 2000, 10, Vector2d.Zero, 1);
        }

        [Fact]
        public void Canary_ConvexRoom_SeesEverything()
        {
            var mesh = Mesh(Rect(0, 0, 16, 8), NoHoles);
            var res = new Visibility2d(mesh).Compute(new Vector2d(3, 2));
            Assert.True(res.Ok);
            Assert.Equal(128, res.Polygon.Area, 9);
            Assert.Equal(4, res.Polygon.VertexCount);
        }

        [Fact]
        public void Room_RandomEyes_MatchSampledVisibility()
        {
            var mesh = Room();
            var vis = new Visibility2d(mesh);
            var rnd = new Random(7);
            int done = 0;
            while (done < 25)
            {
                var eye = new Vector2d(rnd.Next(1, 39) + 0.25, rnd.Next(1, 39) + 0.375);
                if (!mesh.TryLocate(eye, out _)) continue;
                var res = vis.Compute(eye);
                if (res.Status == Visibility2dStatus.EyeOnWall) continue;
                CheckAgainstSamples(mesh, eye, res, done, 400, 40, Vector2d.Zero, 1);
                ++done;
            }
        }

        [Fact]
        public void EyeOnVertexAndOnInteriorEdge_Work()
        {
            var mesh = Room();
            var vis = new Visibility2d(mesh);
            // midpoint of an interior (not constrained) edge of the triangulation, and an interior point of a segment diagonal
            int found = 0;
            var walls = new HashSet<(int, int)>();
            foreach (var s in mesh.Subsegments) { walls.Add((s.A, s.B)); walls.Add((s.B, s.A)); }
            foreach (var t in mesh.Triangles)
            {
                for (int k = 0; k < 3 && found < 6; ++k)
                {
                    if (walls.Contains((t[k], t[(k + 1) % 3]))) continue;
                    var m = (mesh.Vertices[t[k]] + mesh.Vertices[t[(k + 1) % 3]]) * 0.5;
                    var res = vis.Compute(m);
                    if (!res.Ok) continue;
                    CheckAgainstSamples(mesh, m, res, found, 300, 40, Vector2d.Zero, 1);
                    ++found;
                }
            }
            Assert.Equal(6, found);
        }

        [Fact]
        public void EyeOnAnInteriorVertex_SeesTheWholeRoom()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(16, 0), new Vector2d(16, 8), new Vector2d(0, 8), new Vector2d(5, 3) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            var res = new Visibility2d(new ConstrainedDelaunayMesh2().Compute(input).Mesh).Compute(new Vector2d(5, 3));
            Assert.True(res.Ok);
            Assert.Equal(128, res.Polygon.Area, 9);
            Assert.Equal(4, res.Polygon.VertexCount);
        }

        [Theory]
        [InlineData(-540)]
        [InlineData(-600)]
        [InlineData(200)]
        public void ExtremeScales_SameShape(int k)
        {
            Polygon2d See(double s)
            {
                var mesh = Mesh(Rect(0, 0, 10 * s, 10 * s), new[] { Rect(4 * s, 4 * s, 6 * s, 6 * s) });
                return new Visibility2d(mesh).Compute(new Vector2d(2 * s, 5 * s)).Polygon;
            }
            double scale = Math.Pow(2, k);
            var unit = See(1);
            var scaled = See(scale);
            Assert.Equal(unit.VertexCount, scaled.VertexCount);
            for (int i = 0; i < unit.VertexCount; ++i) Assert.Equal(unit[i] * scale, scaled[i]);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(-600)]
        public void CollinearWallVertices_AreDroppedAtTinyScale(int k)
        {
            double s = Math.Pow(2, k);
            var ring = new[] { (0, 0), (3, 0), (8, 0), (8, 5), (8, 8), (2, 8), (0, 8), (0, 3) };
            var mesh = Mesh(new Polygon2d(ring.Select(p => new Vector2d(p.Item1 * s, p.Item2 * s))), NoHoles);
            Assert.Equal(4, new Visibility2d(mesh).Compute(new Vector2d(3 * s, 2 * s)).Polygon.VertexCount);
        }

        [Fact]
        public void Statuses_OutsideAndOnWall()
        {
            var mesh = Room();
            var vis = new Visibility2d(mesh);
            Assert.Equal(Visibility2dStatus.EyeOutside, vis.Compute(new Vector2d(14, 14)).Status);
            Assert.Equal(Visibility2dStatus.EyeOutside, vis.Compute(new Vector2d(50, 1)).Status);
            Assert.Equal(Visibility2dStatus.EyeOnWall, vis.Compute(new Vector2d(0, 5)).Status);
            Assert.Equal(Visibility2dStatus.EyeOnWall, vis.Compute(new Vector2d(24, 21)).Status);   // on the free wall
            Assert.Equal(Visibility2dStatus.EyeOnWall, vis.Compute(new Vector2d(10, 10)).Status);
        }

        [Fact]
        public void Degenerate_EyeInLineWithCorners()
        {
            // the rays from the eye run through pillar corners, along pillar sides and through several corners in a row
            var mesh = Mesh(Rect(0, 0, 24, 24), new[] { Rect(4, 4, 6, 6), Rect(8, 8, 10, 10), Rect(14, 2, 16, 4), Rect(4, 14, 6, 16), Rect(14, 14, 18, 18) });
            var vis = new Visibility2d(mesh);
            // walls that run straight through several vertices must come out as one edge
            var split = Mesh(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(16, 0), new Vector2d(16, 8), new Vector2d(16, 16), new Vector2d(0, 16) }), NoHoles);
            var all = new Visibility2d(split).Compute(new Vector2d(3, 5));
            Assert.Equal(4, all.Polygon.VertexCount);
            CheckAgainstSamples(split, new Vector2d(3, 5), all, 99, 200, 16, Vector2d.Zero, 1);
            int n = 0;
            foreach (var eye in new[] { new Vector2d(2, 2), new Vector2d(12, 12), new Vector2d(2, 4), new Vector2d(4, 2), new Vector2d(12, 4), new Vector2d(2, 12), new Vector2d(20, 20), new Vector2d(12, 16) })
            {
                var res = vis.Compute(eye);
                Assert.True(res.Ok, eye.ToString());
                CheckAgainstSamples(mesh, eye, res, n++, 600, 24, Vector2d.Zero, 1);
            }
        }

        [Fact]
        public void Reuse_And_Determinism()
        {
            var mesh = Room();
            var vis = new Visibility2d(mesh);
            var eye = new Vector2d(5.25, 5.375);
            var a = vis.Compute(eye).Polygon; var b = vis.Compute(eye).Polygon; var c = new Visibility2d(mesh).Compute(eye).Polygon;
            Assert.Equal(a.Vertices, b.Vertices);
            Assert.Equal(a.Vertices, c.Vertices);
        }

        [Fact]
        public void Invariance_Similarities()
        {
            var eye = new Vector2d(5.25, 5.375);
            var baseRes = new Visibility2d(Room()).Compute(eye);
            Assert.True(baseRes.Ok);
            foreach (var s in Similarity.All2D())
            {
                Polygon2d T(Polygon2d p) => new Polygon2d(p.Vertices.Select(s.Apply2d));
                var mesh = Mesh(T(Rect(0, 0, 40, 40)), new[] { T(Rect(10, 10, 18, 18)), T(Rect(24, 6, 32, 14)), T(Rect(12, 26, 30, 34)), T(Rect(33, 20, 37, 36)) },
                    (s.Apply2d(new Vector2d(4, 22)), s.Apply2d(new Vector2d(9, 30))), (s.Apply2d(new Vector2d(20, 20)), s.Apply2d(new Vector2d(28, 22))));
                var res = new Visibility2d(mesh).Compute(s.Apply2d(eye));
                Assert.True(res.Ok, s.Name);
                if (s.IsExact)
                {
                    Assert.Equal(baseRes.Polygon.VertexCount, res.Polygon.VertexCount);
                    for (int i = 0; i < res.Polygon.VertexCount; ++i) Assert.Equal(s.Apply2d(baseRes.Polygon[i]), res.Polygon[i]);
                }
                else
                    // the rounding of the transformed coordinates, mapped back, times the perimeter of the 40 x 40 room
                    Assert.True(Math.Abs(res.Polygon.Area / (s.Scale * s.Scale) - baseRes.Polygon.Area) <= 1e-9 + 1000 * s.Resolution(40) * 40, s.Name);
            }
        }
    }
}
