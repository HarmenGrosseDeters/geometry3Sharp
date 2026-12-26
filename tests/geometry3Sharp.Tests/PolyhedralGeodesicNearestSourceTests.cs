using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="PolyhedralGeodesicDistance.NearestSource"/> where parts of the surface nearly touch (#3930): the value of a vertex came from a window with a large error of its own, the stated
    /// error was lowered with the path from another source, and the vertex kept the name of the first one, which can be the whole model away on the surface.
    /// </summary>
    public class PolyhedralGeodesicNearestSourceTests
    {
        // A regular tetrahedron (0 to 3) with points on its edges and four more points at the corner 2, on the edge to 0 and up to 1e-5 long. These belong to two parts that meet only far away:
        // 2 and 7 on one side, 4, 5 and 12 on the other
        static readonly int[] Triangles = {
            7, 1, 9, 3, 6, 0, 0, 4, 3, 1, 6, 2, 4, 5, 3, 4, 0, 1, 3, 5, 10, 1, 12, 4, 6, 3, 8, 6, 1, 0, 1, 7, 10, 3, 7, 11, 3, 2, 8, 2, 6, 8, 1, 2, 9, 2, 7, 9, 5, 12, 10, 7, 3, 10, 7, 2, 11, 2, 3, 11, 12, 5, 4, 12, 1, 10 };
        static readonly int[] AtTheCorner = { 2, 4, 5, 7, 12 };

        static (DMesh3 mesh, int[] sources) NearlyTouching(int seed)
        {
            var r = new Random(seed);
            var p = new Vector3d[13];
            p[0] = new Vector3d(1, 1, 1); p[1] = new Vector3d(1, -1, -1); p[2] = new Vector3d(-1, 1, -1); p[3] = new Vector3d(-1, -1, 1);
            for (int i = 0; i < 4; ++i) p[i] *= 0.35;
            p[6] = Vector3d.Lerp(p[1], p[3], 0.14); p[8] = Vector3d.Lerp(p[1], p[3], 0.39); p[9] = Vector3d.Lerp(p[1], p[2], 0.41); p[10] = Vector3d.Lerp(p[2], p[3], 0.78); p[11] = Vector3d.Lerp(p[2], p[3], 0.24);
            foreach (int v in new[] { 6, 8, 9, 10, 11 }) p[v] += 1e-10 * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);      // (exactly on the edges the needles have no area)
            Vector3d along = (p[0] - p[2]).Normalized; double length = Math.Pow(10, -9 + 4 * r.NextDouble()), noise = length * Math.Pow(10, -7 * r.NextDouble());
            foreach (int v in new[] { 4, 5, 7, 12 })
                p[v] = p[2] + (v == 4 ? 1 : r.NextDouble()) * length * along + noise * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);
            var m = new DMesh3(false);
            foreach (Vector3d q in p) m.AppendVertex(q);
            for (int i = 0; i < Triangles.Length; i += 3) Assert.True(m.AppendTriangle(Triangles[i], Triangles[i + 1], Triangles[i + 2]) >= 0);
            return (m, AtTheCorner.OrderBy(_ => r.Next()).Take(2 + r.Next(2)).ToArray());
        }

        // the vertices whose named source is farther than the distance and both stated errors allow; the distance from one source alone is the judge
        static List<int> TooFar(DMesh3 m, int[] sources, PolyhedralGeodesicDistance g)
        {
            var alone = new Dictionary<int, PolyhedralGeodesicDistance>();
            foreach (int s in sources) {
                alone[s] = new PolyhedralGeodesicDistance(m);
                Assert.Equal(PolyhedralGeodesicStatus.Ok, alone[s].Compute(new[] { s }));
            }
            return m.VertexIndices().Where(v => {
                PolyhedralGeodesicDistance one = alone[g.NearestSource[v]];
                return one.Distance[v] - one.MaxErrorBound > g.Distance[v] + g.MaxErrorBound + 1e-15;
            }).ToList();
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheNamedSourceIsAsNearAsTheDistanceSays(bool secondAttempt)
        {
            int answered = 0; var wrong = new List<string>();
            foreach (int seed in Enumerable.Range(0, 400).Concat(new[] { 466, 745, 932, 9023, 20627 })) {      // (the last ones: only the smallest bound of all windows names the right source)
                (DMesh3 m, int[] sources) = NearlyTouching(seed);
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = secondAttempt };
                if (g.Compute(sources) != PolyhedralGeodesicStatus.Ok) continue;
                ++answered;
                List<int> bad = TooFar(m, sources, g);
                if (bad.Count > 0) wrong.Add($"{seed}: {string.Join(", ", bad)}");
            }
            Assert.True(answered >= 380, $"answered {answered}");
            Assert.True(wrong.Count == 0, $"{wrong.Count} of {answered} meshes: {string.Join("; ", wrong.Take(5))}");
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheNamedSourceIsRightInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            int answered = 0;
            for (int seed = 0; seed < 60; ++seed) {
                (DMesh3 m, int[] sources) = NearlyTouching(seed);
                DMesh3 moved = Invariance.Transformed(m, s);
                var a = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; var b = new PolyhedralGeodesicDistance(moved) { SecondAttempt = false };
                PolyhedralGeodesicStatus first = a.Compute(sources), second = b.Compute(sources);
                if (s.IsExact) { Assert.Equal(first, second); Assert.Equal(a.NearestSource, b.NearestSource); }
                if (second != PolyhedralGeodesicStatus.Ok) continue;       // (in map coordinates the points at the corner can fall together)
                ++answered;
                foreach (int v in m.VertexIndices()) Assert.Contains(b.NearestSource[v], sources);
                if (s.IsExact) Assert.Empty(TooFar(moved, sources, b));
            }
            if (s.IsExact) Assert.True(answered >= 50, $"answered {answered}");
        }

        [Fact]
        public void ASecondRunNamesTheSameSources()
        {
            (DMesh3 m, int[] sources) = NearlyTouching(16); (DMesh3 _, int[] others) = NearlyTouching(47);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(sources)); int[] first = g.NearestSource.ToArray();
            g.Compute(others); g.Compute(sources);
            Assert.Equal(first, g.NearestSource);
        }
    }
}
