using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="PolyhedralGeodesicDistance"/> where parts of the surface touch at a vertex (#3930): a path may run through it. The parts are sheets folded along parallel lines, so the
    /// distances are those of the flat rectangles, added up over the touching points.
    /// </summary>
    public class PolyhedralGeodesicTouchingTests
    {
        // a mesh of folded sheets: per vertex its position on the flat rectangle of each sheet it is on
        sealed class Sheets
        {
            public readonly DMesh3 Mesh = new DMesh3(false);
            public readonly List<Dictionary<int, Vector2d>> Flat = new List<Dictionary<int, Vector2d>>();

            // nx x ny vertices, folded at each column by a random angle, turned at random; the vertex `at` of the sheet is the vertex `on` of the mesh (-1: a separate sheet)
            public void Add(Random r, int nx, int ny, int at, int on)
            {
                var flat = new Dictionary<int, Vector2d>(); var p = new Vector3d[nx * ny]; var q = new Vector2d[nx * ny]; var id = new int[nx * ny];
                double[] w = Enumerable.Range(0, ny).Select(j => j + 0.4 * r.NextDouble()).ToArray();
                double x = 0, z = 0, u = 0, angle = 0; var turn = new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() + 0.1).Normalized, 360 * r.NextDouble());
                for (int i = 0; i < nx; ++i) {
                    for (int j = 0; j < ny; ++j) { p[i * ny + j] = turn * new Vector3d(x, w[j], z); q[i * ny + j] = new Vector2d(u, w[j]); }
                    double step = 0.5 + r.NextDouble(); angle += 2 * (r.NextDouble() - 0.5);
                    u += step; x += step * Math.Cos(angle); z += step * Math.Sin(angle);
                }
                Vector3d shift = on >= 0 ? Mesh.GetVertex(on) - p[at] : Vector3d.Zero;
                for (int k = 0; k < p.Length; ++k) { id[k] = k == at && on >= 0 ? on : Mesh.AppendVertex(p[k] + shift); flat[id[k]] = q[k]; }
                for (int i = 0; i + 1 < nx; ++i)
                    for (int j = 0; j + 1 < ny; ++j) {
                        int a = id[i * ny + j], b = id[(i + 1) * ny + j], c = id[(i + 1) * ny + j + 1], d = id[i * ny + j + 1];
                        if (r.Next(2) == 0) { Mesh.AppendTriangle(a, b, c); Mesh.AppendTriangle(a, c, d); } else { Mesh.AppendTriangle(a, b, d); Mesh.AppendTriangle(b, c, d); }
                    }
                Flat.Add(flat);
            }

            public int[] Touching() => Mesh.VertexIndices().Where(v => Flat.Count(f => f.ContainsKey(v)) > 1).ToArray();

            // the distance from one vertex: straight lines on the sheets, from touching point to touching point (Bellman and Ford)
            public double[] From(int source)
            {
                var d = Enumerable.Repeat(double.PositiveInfinity, Mesh.MaxVertexID).ToArray(); d[source] = 0; int[] ways = Touching().Append(source).Distinct().ToArray();
                for (int round = 0; round <= ways.Length; ++round)
                    foreach (var f in Flat) foreach (int w in ways) if (f.ContainsKey(w)) foreach (int v in round < ways.Length ? ways : f.Keys.ToArray()) if (f.ContainsKey(v)) d[v] = Math.Min(d[v], d[w] + (f[v] - f[w]).Length);
                return d;
            }

            public double[] From(int[] sources) { double[][] all = sources.Select(From).ToArray(); return Enumerable.Range(0, Mesh.MaxVertexID).Select(v => all.Min(d => d[v])).ToArray(); }
        }

        // sheets in a chain, each touching the one before at one vertex: a corner, a vertex of the border or one inside, by the seed
        static Sheets Chain(int seed, int count = 3)
        {
            var r = new Random(seed); var s = new Sheets(); int nx = 6, ny = 5;
            for (int k = 0; k < count; ++k) {
                int Pick() { switch (r.Next(3)) { case 0: return 0; case 1: return 2 * ny; default: return (1 + r.Next(nx - 2)) * ny + 1 + r.Next(ny - 2); } }
                int on = -1;
                if (k > 0) { int before = Pick(); on = s.Flat[k - 1].Keys.ElementAt(before); if (s.Touching().Contains(on)) on = s.Flat[k - 1].Keys.ElementAt(before + 1); }
                s.Add(r, nx, ny, Pick(), on);
            }
            return s;
        }

        // A strip bent into a U and a small plate that touches the strip's two ends in one vertex each: from one end to the other the way over the plate is shorter than along the strip
        static Sheets Shortcut()
        {
            var s = new Sheets(); int n = 9; var flat = new Dictionary<int, Vector2d>(); double u = 0;
            for (int i = 0; i < 2 * n; ++i) {
                double x = i < n ? i : 2 * n - 1 - i, z = i < n ? 0 : 1.25;
                for (int j = 0; j < 4; ++j) flat[s.Mesh.AppendVertex(new Vector3d(x, j, z))] = new Vector2d(u, j);
                u += i == n - 1 ? 1.25 : 1;
            }
            for (int i = 0; i + 1 < 2 * n; ++i) for (int j = 0; j < 3; ++j) { int a = 4 * i + j; s.Mesh.AppendTriangle(a, a + 4, a + 5); s.Mesh.AppendTriangle(a, a + 5, a + 1); }
            s.Flat.Add(flat);
            int low = 0, high = 4 * (2 * n - 1), c = s.Mesh.AppendVertex(new Vector3d(-1, 0, 0)), d = s.Mesh.AppendVertex(new Vector3d(-1, 0, 1.25));
            s.Mesh.AppendTriangle(low, high, d); s.Mesh.AppendTriangle(low, d, c);
            s.Flat.Add(new Dictionary<int, Vector2d> { [low] = new Vector2d(0, 0), [high] = new Vector2d(0, 1.25), [c] = new Vector2d(1, 0), [d] = new Vector2d(1, 1.25) });
            return s;
        }

        static void AssertRight(Sheets s, int[] sources, PolyhedralGeodesicDistance g)
        {
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Status); Assert.Equal(0, g.UnreachedVertices);
            double[] d = s.From(sources); double extent = s.Mesh.CachedBounds.MaxDim, room = g.MaxErrorBound + 1e-14 * extent;
            Assert.True(g.MaxErrorBound < 1e-6 * extent, $"stated {g.MaxErrorBound}");
            foreach (int v in s.Mesh.VertexIndices()) {
                Assert.True(Math.Abs(g.Distance[v] - d[v]) <= room, $"vertex {v}: {g.Distance[v]:R}, right {d[v]:R}, stated {g.MaxErrorBound:E1}");
                Assert.Contains(g.NearestSource[v], sources); Assert.True(s.From(g.NearestSource[v])[v] <= d[v] + 2 * room, $"vertex {v}: a farther source");
            }
        }

        [Fact]
        public void DistancesLeadThroughTheTouchingPoints()
        {
            for (int seed = 0; seed < 60; ++seed) {
                Sheets s = Chain(seed); var r = new Random(seed);
                Assert.Equal(2, s.Touching().Length); Assert.All(s.Touching(), v => Assert.True(s.Mesh.IsBowtieVertex(v)));
                int far = s.Flat[2].Keys.First(v => !s.Touching().Contains(v)), near = s.Flat[0].Keys.First(v => !s.Touching().Contains(v));
                foreach (int[] sources in new[] { new[] { near }, new[] { far }, new[] { r.Next(s.Mesh.VertexCount) }, new[] { near, far } }) {
                    var g = new PolyhedralGeodesicDistance(s.Mesh); g.Compute(sources);
                    AssertRight(s, sources, g);
                }
            }
        }

        [Fact]
        public void ASourceOnATouchingPointReachesAllParts()
        {
            for (int seed = 0; seed < 30; ++seed) {
                Sheets s = Chain(seed);
                foreach (int v in s.Touching()) { var g = new PolyhedralGeodesicDistance(s.Mesh); g.Compute(new[] { v }); AssertRight(s, new[] { v }, g); }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheShortestWayCanLeaveAPartAndComeBack(bool second)
        {
            Sheets s = Shortcut(); int[] end = { 2 };
            var g = Second(s.Mesh, second); g.Compute(end);
            AssertRight(s, end, g); Assert.Equal(second, g.Proven);
            int other = 4 * 17 + 1;
            Assert.True(g.Distance[other] < 5 && (s.Flat[0][other] - s.Flat[0][2]).Length > 17, $"{g.Distance[other]}");
        }

        static int Inside(Sheets s, int sheet) => s.Flat[sheet].Keys.First(v => !s.Mesh.IsBoundaryVertex(v) && !s.Touching().Contains(v));

        // with second: the run stops at its first windows, so the distances come from the second attempt
        static PolyhedralGeodesicDistance Second(DMesh3 m, bool second) => second ? new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false } : new PolyhedralGeodesicDistance(m);

        [Fact]
        public void TheSecondAttemptLeadsThroughTheTouchingPointsToo()
        {
            int all = 0, proven = 0;
            for (int seed = 0; seed < 40; ++seed) {
                Sheets s = Chain(seed); int far = Inside(s, 2), near = Inside(s, 0);
                foreach (int[] sources in new[] { new[] { near }, new[] { far }, s.Touching().Take(1).ToArray(), new[] { near, far } }) {
                    var g = Second(s.Mesh, true); g.Compute(sources); ++all;
                    if (!g.Proven) continue;        // (now and then a ray along the border of a sheet is lost, on a single sheet too, and there is no proof)
                    ++proven; AssertRight(s, sources, g);
                }
            }
            Assert.True(proven >= 0.9 * all, $"{proven} of {all} proven");
        }

        [Fact]
        public void PathsRunThroughTheTouchingPoints()
        {
            for (int seed = 0; seed < 20; ++seed) {
                Sheets s = Chain(seed); int[] touching = s.Touching(); int near = s.Flat[0].Keys.First(v => !touching.Contains(v));
                var g = new PolyhedralGeodesicDistance(s.Mesh); g.Compute(new[] { near });
                foreach (int v in s.Flat[2].Keys) {
                    PolyhedralGeodesicPath path = g.TracePath(v);
                    Assert.Equal(PolyhedralGeodesicPathStatus.Ok, path.Status); Assert.Equal(near, path.Source);
                    Assert.True(Math.Abs(path.Length - g.Distance[v]) <= 1e-12 * path.Length + 1e-14, $"length {path.Length:R}, distance {g.Distance[v]:R}");
                    foreach (int t in touching) Assert.Contains(path.Points, p => p.Vertex == t);
                }
            }
        }

        // Closed cones tip to tip. The angles at the tip add up to less than a full turn over both, to exactly one (three sides of equal length: two regular tetrahedra) or to more, so nothing but
        // the touching itself makes a path turn there. The tip is the first or the last vertex: each edge at it starts or ends there
        [Theory]
        [InlineData(3, 4.0)]
        [InlineData(3, 1.4142135623730951)]
        [InlineData(5, 0.1)]
        public void ConesTipToTip(int sides, double height)
        {
            foreach (bool tipFirst in new[] { true, false })
                foreach (bool second in new[] { false, true }) {
                    DMesh3 both = Cones(sides, height, 2, tipFirst, out int tip), one = Cones(sides, height, 1, tipFirst, out int tipOfOne);
                    Assert.True(both.IsBowtieVertex(tip));
                    int n = sides + 1, source = tipFirst ? 1 : 0;       // (ids of the rings: the n vertices without the tip of the first cone, then those of the second)
                    var g = Second(both, second); Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { source })); Assert.Equal(second, g.Proven);
                    var first = new PolyhedralGeodesicDistance(one); first.Compute(new[] { source }); var beyond = new PolyhedralGeodesicDistance(one); beyond.Compute(new[] { tipOfOne });
                    double room = g.MaxErrorBound + first.MaxErrorBound + beyond.MaxErrorBound + 1e-14; Assert.True(room < 1e-6);
                    for (int k = 0; k < n; ++k) {
                        int v = k + (tipFirst ? 1 : 0); double there = first.Distance[tipOfOne] + beyond.Distance[v];
                        Assert.InRange(g.Distance[v], first.Distance[v] - room, first.Distance[v] + room); Assert.InRange(g.Distance[v + n], there - room, there + room);
                    }
                }
        }

        static DMesh3 Cones(int sides, double height, int count, bool tipFirst, out int tip)
        {
            var m = new DMesh3(false); int n = sides + 1; tip = tipFirst ? m.AppendVertex(Vector3d.Zero) : count * n; int start = m.VertexCount;
            for (int c = 0; c < count; ++c) {
                double z = c == 0 ? -height : height;
                for (int k = 0; k < sides; ++k) m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * k / sides), Math.Sin(2 * Math.PI * k / sides), z));
                m.AppendVertex(new Vector3d(0, 0, 1.1 * z));
            }
            if (!tipFirst) m.AppendVertex(Vector3d.Zero);
            for (int c = 0; c < count; ++c)
                for (int k = 0; k < sides; ++k) {
                    int a = start + c * n + k, b = start + c * n + (k + 1) % sides;
                    m.AppendTriangle(tip, a, b); m.AppendTriangle(start + c * n + sides, b, a);
                }
            return m;
        }

        // the heat method joins the parts too: approximate, so only a few per cent
        [Fact]
        public void TheHeatMethodFollowsTheSameRule()
        {
            for (int seed = 0; seed < 10; ++seed) {
                Sheets s = Chain(seed, 2); int touching = s.Touching()[0];
                foreach (int source in new[] { touching, s.Flat[0].Keys.First(v => v != touching) }) {
                    var exact = new PolyhedralGeodesicDistance(s.Mesh); exact.Compute(new[] { source });
                    var heat = new MeshGeodesicDistance(s.Mesh); Assert.True(heat.Compute(new[] { source }));
                    double most = exact.Distance.Max();
                    foreach (int v in s.Mesh.VertexIndices()) Assert.True(Math.Abs(heat.Distance[v] - exact.Distance[v]) < 0.15 * most, $"seed {seed}, vertex {v}: {heat.Distance[v]}, exact {exact.Distance[v]}");
                }
            }
        }

        // without a way through the point nothing may arrive: equal positions with different ids don't touch
        [Fact]
        public void SeparateVerticesAtOnePlaceStaySeparate()
        {
            var r = new Random(5); var s = new Sheets(); s.Add(r, 5, 4, 0, -1); int first = s.Mesh.VertexCount; s.Add(r, 5, 4, 0, -1);
            Vector3d shift = s.Mesh.GetVertex(7) - s.Mesh.GetVertex(first); for (int v = first; v < s.Mesh.MaxVertexID; ++v) s.Mesh.SetVertex(v, s.Mesh.GetVertex(v) + shift);
            var g = new PolyhedralGeodesicDistance(s.Mesh);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 0 }));
            Assert.All(Enumerable.Range(0, first), v => Assert.False(double.IsNaN(g.Distance[v]))); Assert.All(Enumerable.Range(first, first), v => Assert.True(double.IsNaN(g.Distance[v])));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DistancesInEveryFrame(string name)
        {
            Similarity frame = Similarity.ByName(name);
            double shift = 1e-14 * new[] { frame.Translation.x, frame.Translation.y, frame.Translation.z }.Max(Math.Abs);       // (the rounding of the moved corners)
            for (int seed = 0; seed < 8; ++seed)
                foreach (bool second in new[] { false, true }) {
                    Sheets s = Chain(seed); int[] sources = { Inside(s, 0), s.Touching()[1] };
                    var a = Second(s.Mesh, second); var b = Second(Invariance.Transformed(s.Mesh, frame), second);
                    Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(sources)); Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(sources)); Assert.Equal(second, b.Proven);
                    double room = (a.MaxErrorBound + 1e-12 * s.Mesh.CachedBounds.MaxDim) * frame.Scale + b.MaxErrorBound + shift;
                    foreach (int v in s.Mesh.VertexIndices())
                        if (frame.IsExact) Assert.Equal(a.Distance[v] * frame.Scale, b.Distance[v]); else Assert.InRange(b.Distance[v], a.Distance[v] * frame.Scale - room, a.Distance[v] * frame.Scale + room);
                }
        }

        // the mesh may grow between two runs of one instance: the touching points of the run before must not be kept (their list is as long as the mesh was then)
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ASecondComputeSeesAPartAddedInBetween(bool touches)
        {
            var s = Chain(3); int[] sources = { s.Flat[0].Keys.ElementAt(7) };
            var g = new PolyhedralGeodesicDistance(s.Mesh); g.Compute(sources); AssertRight(s, sources, g);
            int before = s.Mesh.MaxVertexID, on = touches ? s.Flat[1].Keys.First(v => !s.Touching().Contains(v)) : -1;
            s.Add(new Random(5), 6, 5, 0, on);
            Assert.True(s.Mesh.MaxVertexID > before);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(sources));
            if (touches) AssertRight(s, sources, g);
            else Assert.All(Enumerable.Range(0, s.Mesh.MaxVertexID), v => Assert.Equal(v >= before, double.IsNaN(g.Distance[v])));
            var fresh = new PolyhedralGeodesicDistance(s.Mesh); fresh.Compute(sources);
            Assert.Equal(fresh.Distance, g.Distance); Assert.Equal(fresh.MaxErrorBound, g.MaxErrorBound); Assert.Equal(fresh.UnreachedVertices, g.UnreachedVertices);
        }

        [Fact]
        public void ASecondComputeGivesTheSame()
        {
            Sheets s = Chain(3); var g = new PolyhedralGeodesicDistance(s.Mesh); var fresh = new PolyhedralGeodesicDistance(s.Mesh);
            g.Compute(new[] { s.Touching()[0] }); g.Compute(new[] { 1 }); fresh.Compute(new[] { 1 });
            Assert.Equal(fresh.Distance, g.Distance); Assert.Equal(fresh.MaxErrorBound, g.MaxErrorBound); Assert.Equal(fresh.NearestSource, g.NearestSource);
        }
    }
}
