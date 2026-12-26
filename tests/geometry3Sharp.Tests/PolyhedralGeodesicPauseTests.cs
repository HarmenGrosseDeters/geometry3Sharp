using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using g3.CoreMathPort;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="PolyhedralGeodesicDistance"/> on thin tongues (#3930): one more lap around the tongue is longer by less than the first run can tell, so its windows pile up on the edges. The run
    /// pauses for the second attempt, which also gives the paths. The tongue is a prism; unrolled, a path with k laps is a straight line, so the distances are known.
    /// </summary>
    public class PolyhedralGeodesicPauseTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok; const PolyhedralGeodesicPathStatus Found = PolyhedralGeodesicPathStatus.Ok;

        // a prism of length 1 around the z axis with pointed ends, its cross-section a polygon on an ellipse with the radii w and h
        sealed class Tongue
        {
            public readonly DMesh3 Mesh = new DMesh3(); public readonly int Rings, Corners; public readonly double Around; readonly double[] along;

            public Tongue(int rings, int corners, double w, double h)
            {
                Rings = rings; Corners = corners; along = new double[corners + 1]; var p = new Vector2d[corners];
                for (int j = 0; j < corners; ++j) { double a = 2 * Math.PI * (j + 0.17) / corners; p[j] = new Vector2d(w * CoreMath.Cos(a), h * CoreMath.Sin(a)); }
                for (int j = 0; j < corners; ++j) along[j + 1] = along[j] + (p[(j + 1) % corners] - p[j]).Length;
                Around = along[corners];
                for (int i = 0; i <= rings; ++i) foreach (Vector2d q in p) Mesh.AppendVertex(new Vector3d(q.x, q.y, Height(i)));
                for (int i = 0; i < rings; ++i) for (int j = 0; j < corners; ++j) { int a = i * corners + j, b = i * corners + (j + 1) % corners, c = a + corners, d = b + corners; Mesh.AppendTriangle(a, b, d); Mesh.AppendTriangle(a, d, c); }
                int low = Mesh.AppendVertex(new Vector3d(0, 0, -0.2)), high = Mesh.AppendVertex(new Vector3d(0, 0, 1 + w)), top = rings * corners;
                for (int j = 0; j < corners; ++j) { Mesh.AppendTriangle(low, (j + 1) % corners, j); Mesh.AppendTriangle(high, top + j, top + (j + 1) % corners); }
            }
            double Height(int i) => (i + (i > 0 && i < Rings ? 0.3 * CoreMath.Sin(5.0 * i) : 0)) / Rings;

            // on the unrolled prism
            public bool OnPrism(int v) => v < (Rings + 1) * Corners;
            public Vector2d Flat(int v) => new Vector2d(along[v % Corners], Height(v / Corners));
            // the point of a triangle between two rings
            public Vector2d Flat(int t, Vector3d bary)
            {
                Index3i tv = Mesh.GetTriangle(t); var p = new[] { Flat(tv.a), Flat(tv.b), Flat(tv.c) };
                if (p.Max(q => q.x) - p.Min(q => q.x) > 0.5 * Around && p.Any(q => q.x == 0)) for (int k = 0; k < 3; ++k) if (p[k].x == 0 && (t / 2) % Corners == Corners - 1) p[k].x = Around;
                return bary.x * p[0] + bary.y * p[1] + bary.z * p[2];
            }
            public double Distance(Vector2d a, Vector2d b)
            {
                double x = Math.Abs(a.x - b.x) % Around, y = a.y - b.y; x = Math.Min(x, Around - x);
                return new Vector2d(x, y).Length;
            }
        }

        static void AssertRight(Tongue t, PolyhedralGeodesicDistance g, int source, double[] distance)
        {
            double extent = t.Mesh.CachedBounds.MaxDim;
            for (int v = 0; t.OnPrism(v); ++v) {
                double d = t.Distance(t.Flat(source), t.Flat(v));
                Assert.True(distance[v] >= d - 4e-15 * extent && distance[v] - g.MaxErrorBound <= d + 4e-15 * extent, $"vertex {v}: {distance[v]:R}, right {d:R}, bound {g.MaxErrorBound:E1}");
            }
        }

        public static IEnumerable<object[]> Tongues() => new[] { new object[] { 60, 3, 1e-6, 1e-6 }, new object[] { 60, 4, 1e-6, 1e-7 }, new object[] { 40, 6, 1e-5, 1e-5 } };

        // without the pause the run makes 5 to 20 times as many comparisons, in a larger mesh hundreds of times as many
        [Theory]
        [MemberData(nameof(Tongues))]
        public void ThinTongue_IsAnsweredEarly_WithRightDistances(int rings, int corners, double w, double h)
        {
            var t = new Tongue(rings, corners, w, h); int source = corners * (rings / 2) + 1;
            var g = new PolyhedralGeodesicDistance(t.Mesh); Assert.Equal(Ok, g.Compute(new[] { source }));
            Assert.Equal(1, g.Pauses); Assert.True(g.Proven); AssertRight(t, g, source, g.Distance);
            var without = new PolyhedralGeodesicDistance(t.Mesh) { PauseVisits = long.MaxValue }; without.Compute(new[] { source });
            Assert.Equal(0, without.Pauses); Assert.True(without.WindowVisits > 2 * g.WindowVisits, $"{without.WindowVisits} against {g.WindowVisits}");
            var never = new PolyhedralGeodesicDistance(t.Mesh) { SecondAttempt = false }; never.Compute(new[] { source }); Assert.Equal(0, never.Pauses); Assert.False(never.Proven);
        }

        [Theory]
        [MemberData(nameof(Tongues))]
        public void ThinTongue_HasPathsToVerticesAndToPointsInTriangles(int rings, int corners, double w, double h)
        {
            var t = new Tongue(rings, corners, w, h); int source = corners * (rings / 3); int[] sources = { source }; double extent = t.Mesh.CachedBounds.MaxDim; var r = new Random(5);
            var g = new PolyhedralGeodesicDistance(t.Mesh); Assert.Equal(Ok, g.Compute(sources)); Assert.True(g.Proven);
            foreach (int v in t.Mesh.VertexIndices()) {
                PolyhedralGeodesicPath p = g.TracePath(v); PolyhedralGeodesicPathTests.AssertValidPath(t.Mesh, g, p, sources, extent, 2e-14 * extent);
                Assert.Equal(g.Distance[v], p.Distance); Assert.Equal(v, p.Points[p.Points.Count - 1].Vertex);
            }
            for (int i = 0; i < 2 * rings * corners; ++i) {
                double a = r.NextDouble(), b = (1 - a) * r.NextDouble(); var bary = new Vector3d(a, b, 1 - a - b);
                PolyhedralGeodesicPath p = g.TracePath(i, bary); PolyhedralGeodesicPathTests.AssertValidPath(t.Mesh, g, p, sources, extent, 2e-14 * extent);
                double d = t.Distance(t.Flat(source), t.Flat(i, bary));
                Assert.InRange(p.Distance, d - 4e-15 * extent, d + 1e-12 * extent); Assert.Equal(i, p.Points[p.Points.Count - 1].Face);
            }
        }

        static PolyhedralGeodesicDistance Always(DMesh3 m) => new PolyhedralGeodesicDistance(m) { PauseVisits = 0, PauseVisitsPerWindow = 0, PauseWorkPerVisit = 1000000 };

        // a pause at the first window of every run, on sheets with narrow gaps, flat and bent: distances and paths are the straight lines of the unrolled sheet
        [Fact]
        public void PauseInEveryRun_GivesRightDistancesAndPaths()
        {
            int proven = 0, points = 0; object sync = new object();
            Parallel.For(0, 400, seed => {
                DMesh3 m = PolyhedralGeodesicSecondAttemptTests.RandomSheet(seed, out Vector2d[] flat); int s = seed % m.VertexCount; double extent = m.CachedBounds.MaxDim; var r = new Random(seed); int n = 0;
                PolyhedralGeodesicDistance g = Always(m); Assert.Equal(Ok, g.Compute(new[] { s })); Assert.True(g.Pauses > 0);
                if (!g.Proven) return;
                foreach (int v in m.VertexIndices()) {
                    double d = (flat[v] - flat[s]).Length; PolyhedralGeodesicPath p = g.TracePath(v); Assert.Equal(Found, p.Status); Assert.Equal(s, p.Source);
                    Assert.InRange(g.Distance[v], d - 2e-15 * extent, d + g.MaxErrorBound + 2e-15 * extent); Assert.InRange(p.Length, d - 2e-15 * extent, d + g.MaxErrorBound + 2e-15 * extent);
                }
                foreach (int t in m.TriangleIndices()) {
                    double a = r.NextDouble(), b = r.Next(3) == 0 ? 1 - a : (1 - a) * r.NextDouble(), c = b == 1 - a ? 0 : 1 - a - b; Index3i tv = m.GetTriangle(t);     // (a third of the points lie on an edge)
                    PolyhedralGeodesicPath p = g.TracePath(t, new Vector3d(a, b, c)); double d = (a * flat[tv.a] + b * flat[tv.b] + c * flat[tv.c] - flat[s]).Length;
                    Assert.Equal(Found, p.Status); Assert.True(p.Length >= d - 4e-15 * extent && p.Length <= d + 1.1e-9 * extent && p.Distance >= d - 4e-15 * extent, $"seed {seed}, triangle {t}: {p.Length:R}, right {d:R}"); ++n;
                }
                lock (sync) { ++proven; points += n; }
            });
            Assert.True(proven >= 390, $"{proven}"); Assert.True(points > 10000, $"{points}");
        }

        // Sheets of the same kind on which a detail decides. 266: there is a proof only if a vertex can be reached over windows of either side of its edge. The others: a path has to end at the first vertex
        // that got its path earlier; beyond it, it runs along needles and gets lost
        [Theory]
        [InlineData(266)]
        [InlineData(887)]
        [InlineData(1000)]
        [InlineData(1736)]
        [InlineData(2159)]
        public void PauseInEveryRun_FindsEveryPathOfTheProof(int seed)
        {
            DMesh3 m = PolyhedralGeodesicSecondAttemptTests.RandomSheet(seed, out _); int s = seed % m.VertexCount; double extent = m.CachedBounds.MaxDim;
            PolyhedralGeodesicDistance g = Always(m); Assert.Equal(Ok, g.Compute(new[] { s })); Assert.True(g.Proven);
            foreach (int v in m.VertexIndices()) { PolyhedralGeodesicPath p = g.TracePath(v); Assert.Equal(Found, p.Status); Assert.InRange(p.Length - p.Distance, -1e-13 * extent, 1e-13 * extent); }
        }

        // Windows that leave a triangle through an edge look as short, from a point close to that edge, as those that come in there: a path took one of them and came back, 1.2e-7 of the extent too long
        // to a point in a triangle, 2e-7 to a vertex (the stated bound said so)
        [Fact]
        public void NextToAnEdge_NoPathComesBackThroughItsTriangle()
        {
            const double w = 2.356, l = 0.870, thin = 2.83e-7; int found = 0;
            for (int k = 0; k < 60; ++k) {
                var m = new DMesh3(); var r = new Random(k);
                for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d((i & 1) * w, (i >> 1 & 1) * l, (i >> 2) * thin * (0.5 + r.NextDouble())));
                foreach (var q in new[] { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } })
                    if (r.Next(2) == 0) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); } else { m.AppendTriangle(q[0], q[1], q[3]); m.AppendTriangle(q[1], q[2], q[3]); }
                int s = r.Next(8); PolyhedralGeodesicDistance g = Always(m); if (g.Compute(new[] { s }) != Ok || !g.Proven) continue;
                var fine = new DMesh3();        // the same solid; the point is a vertex there
                foreach (int t in m.TriangleIndices()) {
                    double a = 1e-7 * r.NextDouble(), b = (1 - a) * r.NextDouble(), c = 1 - a - b; Index3i tv = m.GetTriangle(t); PolyhedralGeodesicPath p = g.TracePath(t, new Vector3d(a, b, c)); Assert.Equal(Found, p.Status);
                    fine.Copy(m); Vector3d at = a * m.GetVertex(tv.a) + b * m.GetVertex(tv.b) + c * m.GetVertex(tv.c); fine.RemoveTriangle(t, false);
                    int v = fine.AppendVertex(at); for (int i = 0; i < 3; ++i) fine.AppendTriangle(tv[i], tv[(i + 1) % 3], v);
                    PolyhedralGeodesicDistance h = Always(fine); if (h.Compute(new[] { s }) != Ok || !h.Proven) continue;
                    ++found; Assert.True(h.MaxErrorBound <= 1e-9 * w, $"box {k}, triangle {t}: bound {h.MaxErrorBound:E1}"); Assert.True(Math.Abs(p.Distance - h.Distance[v]) <= 1e-9 * w, $"box {k}, triangle {t}: {p.Distance:R}, as a vertex {h.Distance[v]:R}");
                }
            }
            Assert.True(found > 300, $"{found}");
        }

        static void SameBits(PolyhedralGeodesicDistance a, PolyhedralGeodesicDistance b)
        {
            Assert.Equal(a.Status, b.Status); Assert.Equal(a.NearestSource, b.NearestSource); Assert.Equal(BitConverter.DoubleToInt64Bits(a.MaxErrorBound), BitConverter.DoubleToInt64Bits(b.MaxErrorBound));
            Assert.Equal(a.Distance.Select(BitConverter.DoubleToInt64Bits), b.Distance.Select(BitConverter.DoubleToInt64Bits));
        }

        // a pause without a proof changes nothing: the run goes on where it was
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PauseWithoutAProof_KeepsTheBits(bool broken)
        {
            var t = new Tongue(12, 4, 1e-3, 1e-4); int[] source = { 9 };
            var a = new PolyhedralGeodesicDistance(t.Mesh) { SecondAttempt = false }; Assert.Equal(Ok, a.Compute(source));
            PolyhedralGeodesicDistance g = Always(t.Mesh); if (broken) g.BeforeCheck = c => { for (int i = 0; i < c.D.Length; ++i) c.D[i] += 1e-4 * i; }; else g.SecondWorkMost = 50;
            Assert.Equal(Ok, g.Compute(source)); Assert.True(g.Pauses > 1, $"{g.Pauses}"); Assert.False(g.Proven); SameBits(a, g);
            int far = t.Mesh.MaxVertexID - 1; Assert.Equal(a.TracePath(far).Points, g.TracePath(far).Points);
        }

        // the work allowed in a pause follows the comparisons so far: too little for a proof at the first pause, enough at a later one
        [Fact]
        public void LaterPausesMayDoMoreWork()
        {
            var t = new Tongue(60, 4, 1e-6, 1e-7); int source = 121;
            var g = new PolyhedralGeodesicDistance(t.Mesh) { PauseVisits = 1000, PauseVisitsPerWindow = 1 }; Assert.Equal(Ok, g.Compute(new[] { source }));
            Assert.InRange(g.Pauses, 2, 6); Assert.True(g.Proven); AssertRight(t, g, source, g.Distance);
        }

        [Fact]
        public void MaxDistance_HoldsForAProvenRun()
        {
            var t = new Tongue(60, 3, 1e-6, 1e-6); int source = 0; double max = 0.4; int inside = 0, beyond = 0;
            PolyhedralGeodesicDistance g = Always(t.Mesh); g.MaxDistance = max; Assert.Equal(Ok, g.Compute(new[] { source })); Assert.True(g.Proven);
            for (int v = 0; t.OnPrism(v); ++v) {
                double d = t.Distance(t.Flat(source), t.Flat(v)); PolyhedralGeodesicPath p = g.TracePath(v);
                if (d > max) { ++beyond; Assert.True(double.IsNaN(g.Distance[v])); Assert.Equal(PolyhedralGeodesicPathStatus.Unreached, p.Status); } else { ++inside; Assert.Equal(Found, p.Status); }
            }
            Assert.True(inside > 50 && beyond > 50);
            foreach (int i in Enumerable.Range(0, 2 * 60 * 3)) {
                var bary = new Vector3d(0.2, 0.3, 0.5); double d = t.Distance(t.Flat(source), t.Flat(i, bary)); PolyhedralGeodesicPath p = g.TracePath(i, bary);
                Assert.Equal(d > max ? PolyhedralGeodesicPathStatus.Unreached : Found, p.Status);
            }
        }

        [Fact]
        public void Cancel_DuringThePause_GivesNoResult()
        {
            var t = new Tongue(60, 3, 1e-6, 1e-6); bool now = false; PolyhedralGeodesicDistance g = Always(t.Mesh); g.BeforeCheck = c => { now = true; c.D[0] = double.NaN; }; g.CancelRequested = () => now;
            Assert.Equal(PolyhedralGeodesicStatus.Cancelled, g.Compute(new[] { 5 })); Assert.True(g.Pauses > 0); Assert.All(g.Distance, d => Assert.True(double.IsNaN(d)));
            Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(7).Status);
        }

        [Fact]
        public void Cancel_ThatIsTrueOnlyOnce_EndsTheRunInThePause()
        {
            var t = new Tongue(60, 3, 1e-6, 1e-6); bool now = false, before = false; PolyhedralGeodesicDistance g = Always(t.Mesh); g.BeforeCheck = _ => { now = !before; before = true; };
            g.CancelRequested = () => { bool said = now; now = false; return said; };
            Assert.Equal(PolyhedralGeodesicStatus.Cancelled, g.Compute(new[] { 5 })); Assert.All(g.Distance, d => Assert.True(double.IsNaN(d)));
        }

        // many comparisons in all, few per window: an ordinary run that is only large does not pause
        [Fact]
        public void RunWithFewComparisonsPerWindow_DoesNotPause()
        {
            DMesh3 m = new Tongue(30, 12, 0.3, 0.2).Mesh; var g = new PolyhedralGeodesicDistance(m) { PauseVisits = 100 }; Assert.Equal(Ok, g.Compute(new[] { 100 }));
            Assert.True(g.WindowVisits > 1000, $"{g.WindowVisits}"); Assert.Equal(0, g.Pauses);
        }

        // a path to a point in a triangle that is longer than the candidate's value there by more than the tolerance is not returned as one
        [Fact]
        public void PathFarFromTheValueOfItsPoint_IsNotReturned()
        {
            var t = new Tongue(60, 3, 1e-6, 1e-6); PolyhedralGeodesicDistance g = Always(t.Mesh); Assert.Equal(Ok, g.Compute(new[] { 5 })); var bary = new Vector3d(0.2, 0.3, 0.5);
            Assert.Equal(Found, g.TracePath(200, bary).Status);
            double[] d = g.LastCheck.D; for (int i = 0; i < d.Length; ++i) d[i] -= 0.01;
            PolyhedralGeodesicPath p = g.TracePath(200, bary); Assert.Equal(PolyhedralGeodesicPathStatus.TraceFailed, p.Status); Assert.Equal(5, p.Source);
        }

        // one instance: a proven run, one that is not, and the first again. Each gives the bits and the paths of a new instance
        [Fact]
        public void OneInstance_TwiceAndWithOtherSources_EqualsNewOnes()
        {
            var t = new Tongue(60, 4, 1e-6, 1e-7); DMesh3 m = t.Mesh; var one = new PolyhedralGeodesicDistance(m); var plain = new Tongue(12, 4, 1e-3, 1e-4).Mesh;
            foreach ((int s, bool second) in new[] { (100, true), (30, true), (100, true) }) {
                one.Compute(new[] { s }); var g = new PolyhedralGeodesicDistance(m); g.Compute(new[] { s }); Assert.True(one.Proven); SameBits(g, one); Assert.Equal(g.Pauses, one.Pauses);
                foreach (int v in new[] { 0, 77, m.MaxVertexID - 1 }) Assert.Equal(g.TracePath(v).Points, one.TracePath(v).Points);
            }
            PolyhedralGeodesicDistance h = Always(plain); Assert.Equal(Ok, h.Compute(new[] { 9 })); Assert.True(h.Proven); h.PauseVisits = long.MaxValue; h.Compute(new[] { 9 }); Assert.False(h.Proven); Assert.Equal(0, h.Pauses);
            var fresh = new PolyhedralGeodesicDistance(plain); fresh.Compute(new[] { 9 }); SameBits(fresh, h); Assert.Equal(fresh.TracePath(40).Points, h.TracePath(40).Points);
        }

        [Fact]
        public void PathsAtTheSameTime_EqualThoseOneAfterTheOther()
        {
            var t = new Tongue(60, 6, 1e-6, 1e-7); int n = t.Mesh.MaxVertexID, k = t.Mesh.MaxTriangleID; var g = new PolyhedralGeodesicDistance(t.Mesh); g.Compute(new[] { 200 }); Assert.True(g.Proven);
            PolyhedralGeodesicPath Path(int i) => i < n ? g.TracePath(i) : g.TracePath(i - n, new Vector3d(0.25, 0.25, 0.5));
            PolyhedralGeodesicPath[] serial = Enumerable.Range(0, n + k).Select(Path).ToArray(), parallel = new PolyhedralGeodesicPath[n + k];
            Parallel.For(0, n + k, i => parallel[i] = Path(i));
            for (int i = 0; i < n + k; ++i) { Assert.Equal(serial[i].Points, parallel[i].Points); Assert.Equal(serial[i].Faces, parallel[i].Faces); Assert.Equal(serial[i].Distance, parallel[i].Distance); }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DistancesAndPaths_DoNotDependOnTheFrame(string name)
        {
            Similarity sim = Similarity.ByName(name); var t = new Tongue(12, 4, 1e-1, 1e-2); DMesh3 m = t.Mesh, c = new DMesh3(m); int source = 9; double room = 30 * sim.Resolution(1);
            foreach (int v in c.VertexIndices()) c.SetVertex(v, sim.Apply(m.GetVertex(v)));
            PolyhedralGeodesicDistance a = Always(m), b = Always(c); Assert.Equal(Ok, a.Compute(new[] { source })); Assert.Equal(Ok, b.Compute(new[] { source })); Assert.True(a.Proven && b.Proven);
            for (int i = 0; i < m.MaxVertexID + m.MaxTriangleID; ++i) {
                PolyhedralGeodesicPath p, q; if (i < m.MaxVertexID) { p = a.TracePath(i); q = b.TracePath(i); } else { var bary = new Vector3d(0.25, 0.25, 0.5); p = a.TracePath(i - m.MaxVertexID, bary); q = b.TracePath(i - m.MaxVertexID, bary); }
                Assert.Equal(Found, p.Status); Assert.Equal(Found, q.Status);
                if (sim.IsExact) { Assert.Equal(sim.Scale * p.Distance, q.Distance); Assert.Equal(p.Points.Select(x => sim.Scale * x.Position), q.Points.Select(x => x.Position)); Assert.Equal(p.Faces, q.Faces); }
                else Assert.True(Math.Abs(p.Distance - q.Distance / sim.Scale) <= room && Math.Abs(p.Length - q.Length / sim.Scale) <= room, $"{i}: {p.Distance:R}, {q.Distance / sim.Scale:R}");
            }
        }
    }
}
