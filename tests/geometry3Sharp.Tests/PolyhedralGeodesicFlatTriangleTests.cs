using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using g3.CoreMathPort;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// <see cref="PolyhedralGeodesicDistance"/> on meshes with triangles without area, whose third corner lies exactly on their longest edge (#3930). The meshes are sheets folded along parallel columns; on
    /// the column edges lie more vertices, each on the triangles of one side only, and triangles without area close the gap. Unrolled the sheet is a rectangle, so every distance is a straight line.
    /// </summary>
    public class PolyhedralGeodesicFlatTriangleTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok, Refused = PolyhedralGeodesicStatus.DegenerateTriangles; const PolyhedralGeodesicPathStatus Found = PolyhedralGeodesicPathStatus.Ok;

        internal sealed class Sheet { public DMesh3 Mesh = new DMesh3(); public List<Vector2d> Flat = new List<Vector2d>(); public int WithoutArea; }

        static bool WithoutArea(DMesh3 m, int t) { Index3i v = m.GetTriangle(t); return (m.GetVertex(v.b) - m.GetVertex(v.a)).Cross(m.GetVertex(v.c) - m.GetVertex(v.a)).Length == 0; }

        internal static Sheet Make(int seed, int most = 3)
        {
            var r = new Random(seed); var s = new Sheet(); int nx = 3 + r.Next(4), ny = 3 + r.Next(3); double x = 0, z = 0, u = 0, angle = 0;
            int Add(double px, double py, double pz, double pu) { s.Flat.Add(new Vector2d(pu, py)); return s.Mesh.AppendVertex(new Vector3d(px, py, pz)); }
            var column = new List<(double x, double z, double u)>();
            for (int i = 0; i < nx; ++i) {
                column.Add((x, z, u)); for (int j = 0; j < ny; ++j) Add(x, j, z, u);
                double step = 0.5 + r.NextDouble(); angle += 1.5 * (r.NextDouble() - 0.5); u += step; x += step * CoreMath.Cos(angle); z += step * CoreMath.Sin(angle);
            }
            // extra vertices of the column edge above (i, j): for the cells to the left and to the right
            var left = new Dictionary<int, int[]>(); var right = new Dictionary<int, int[]>(); var between = new List<Index3i>();
            for (int i = 0; i < nx; ++i) for (int j = 0; j + 1 < ny; ++j) {
                int a = i * ny + j, b = a + 1, n = r.Next(2) * (1 + r.Next(most)); double[] y = Enumerable.Range(0, n).Select(_ => j + (1 + r.Next(1023)) / 1024.0).Distinct().OrderBy(q => q).ToArray();
                var l = new List<int> { a }; var k = new List<int> { a }; int side = r.Next(3);
                foreach (double q in y) (side == 0 || side == 2 && r.Next(2) == 0 ? l : k).Add(Add(column[i].x, q, column[i].z, column[i].u));
                l.Add(b); k.Add(b); left[a] = l.ToArray(); right[a] = k.ToArray();
                // between the two chains, from the lower end up
                for (int p = 0, q = 0; ;) {
                    bool endL = p == l.Count - 2, endR = q == k.Count - 2;
                    if (endL && endR) { if (p > 0 && q > 0) between.Add(new Index3i(l[p], b, k[q])); break; }
                    if (p == 0 && q == 0 && !endL && !endR) { between.Add(new Index3i(a, l[1], k[1])); p = q = 1; continue; }
                    if (endR && q == 0) { between.Add(new Index3i(l[p], l[p + 1], b)); ++p; continue; }       // (one chain is only the edge)
                    if (endL && p == 0) { between.Add(new Index3i(k[q], b, k[q + 1])); ++q; continue; }
                    if (endR || (!endL && r.Next(2) == 0)) { between.Add(new Index3i(l[p], l[p + 1], k[q])); ++p; } else { between.Add(new Index3i(l[p], k[q + 1], k[q])); ++q; }
                }
            }
            for (int i = 0; i + 1 < nx; ++i) for (int j = 0; j + 1 < ny; ++j) {
                int a = i * ny + j, b = a + ny, c = b + 1, d = a + 1; int[] low = right[a], high = left[b];        // (the chains on its two sides)
                if (r.Next(2) == 0) { for (int k = 0; k + 1 < high.Length; ++k) s.Mesh.AppendTriangle(a, high[k], high[k + 1]); for (int k = 0; k + 1 < low.Length; ++k) s.Mesh.AppendTriangle(c, low[k + 1], low[k]); }
                else { for (int k = 0; k + 1 < low.Length; ++k) s.Mesh.AppendTriangle(b, low[k + 1], low[k]); for (int k = 0; k + 1 < high.Length; ++k) s.Mesh.AppendTriangle(d, high[k], high[k + 1]); }
            }
            foreach (Index3i t in between) Assert.True(s.Mesh.AppendTriangle(t) >= 0);
            s.WithoutArea = between.Count; Assert.Equal(between.Count, s.Mesh.TriangleIndices().Count(t => WithoutArea(s.Mesh, t)));
            return s;
        }

        static PolyhedralGeodesicDistance Always(DMesh3 m) => new PolyhedralGeodesicDistance(m) { PauseVisits = 0, PauseVisitsPerWindow = 0, PauseWorkPerVisit = 1000000 };

        static void AssertPath(DMesh3 m, PolyhedralGeodesicPath p, int source, Vector3d end, double right, double room, double extent, string what)
        {
            Assert.True(p.Status == Found, $"{what}: {p.Status}"); Assert.Equal(source, p.Source); Assert.Equal(source, p.Points[0].Vertex); Assert.Equal(p.Points.Count - 1, p.Faces.Count); double sum = 0;
            Assert.True(p.Points[p.Points.Count - 1].Position.Distance(end) <= 1e-15 * extent, what);
            for (int i = 0; i < p.Points.Count; ++i) {
                SurfacePathPoint q = p.Points[i];
                if (q.Vertex >= 0) Assert.Equal(m.GetVertex(q.Vertex), q.Position);
                if (q.Edge >= 0) { Index2i e = m.GetEdgeV(q.Edge); Assert.InRange(q.T, 0, 1); Assert.True(q.Position.Distance(m.GetVertex(e.a) + q.T * (m.GetVertex(e.b) - m.GetVertex(e.a))) <= 1e-15 * extent, what); }
                if (i == 0) continue;
                sum += q.Position.Distance(p.Points[i - 1].Position); Index3i f = m.GetTriangle(p.Faces[i - 1]); var tri = new Triangle3d(m.GetVertex(f.a), m.GetVertex(f.b), m.GetVertex(f.c));
                Assert.False(WithoutArea(m, p.Faces[i - 1]));
                foreach (int k in new[] { i - 1, i }) Assert.True(new DistPoint3Triangle3(p.Points[k].Position, tri).Get() <= 1e-12 * extent, $"{what}: segment {i - 1} of {p.Faces.Count} is not in its triangle: point {k}, vertex {p.Points[k].Vertex}, edge {p.Points[k].Edge}, off {new DistPoint3Triangle3(p.Points[k].Position, tri).Get() / extent:E1}, corners {f}, area {tri.Area:E1}");
            }
            Assert.InRange(p.Length - sum, -1e-14 * extent, 1e-14 * extent);
            Assert.True(Math.Abs(p.Length - right) <= room && Math.Abs(p.Distance - right) <= room, $"{what}: length {p.Length:R}, distance {p.Distance:R}, right {right:R}");
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void DistancesAndPaths_AreTheStraightLinesOfTheSheet(bool always)
        {
            int flat = 0, without = 0; object sync = new object();
            Parallel.For(0, 300, seed => {
                Sheet s = Make(seed, 1 + seed % 6); DMesh3 m = s.Mesh; int source = seed % m.VertexCount; double extent = m.CachedBounds.MaxDim; var r = new Random(seed); int inFlat = 0;
                PolyhedralGeodesicDistance g = always ? Always(m) : new PolyhedralGeodesicDistance(m); Assert.True(g.Compute(new[] { source }) == Ok, $"seed {seed}: {g.Status}");
                if (always) Assert.True(g.Proven); double room = g.MaxErrorBound + 1e-13 * extent; Assert.True(g.MaxErrorBound < 1e-7 * extent);
                foreach (int v in m.VertexIndices()) {
                    double d = (s.Flat[v] - s.Flat[source]).Length; Assert.True(Math.Abs(g.Distance[v] - d) <= room, $"seed {seed}, vertex {v}: {g.Distance[v]:R}, right {d:R}"); Assert.Equal(source, g.NearestSource[v]);
                    AssertPath(m, g.TracePath(v), source, m.GetVertex(v), d, room, extent, $"seed {seed}, vertex {v}");
                }
                foreach (int t in m.TriangleIndices()) {
                    double a = r.NextDouble(), b = (1 - a) * r.NextDouble(), c = 1 - a - b; Index3i v = m.GetTriangle(t); if (WithoutArea(m, t)) ++inFlat;
                    AssertPath(m, g.TracePath(t, new Vector3d(a, b, c)), source, a * m.GetVertex(v.a) + b * m.GetVertex(v.b) + c * m.GetVertex(v.c), (a * s.Flat[v.a] + b * s.Flat[v.b] + c * s.Flat[v.c] - s.Flat[source]).Length,
                        room + 3e-9 * extent, extent, $"seed {seed}, triangle {t}");
                }
                lock (sync) { flat += inFlat; without += s.WithoutArea == 0 ? 1 : 0; }
            });
            Assert.True(flat > 3000, $"{flat}"); Assert.True(without < 30, $"{without}");
        }

        // the library may not change the mesh, and a corner given as a point is the vertex
        [Fact]
        public void TheMeshStaysAsItIs_AndACornerIsItsVertex()
        {
            Sheet s = Make(5, 4); DMesh3 m = s.Mesh; var before = new DMesh3(m); var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, g.Compute(new[] { 1 })); Assert.True(m.IsSameMesh(before, true)); Assert.Same(m, g.Mesh);
            int t = m.TriangleIndices().First(q => WithoutArea(m, q)); Index3i v = m.GetTriangle(t);
            Assert.Equal(g.TracePath(v.b).Points, g.TracePath(t, new Vector3d(0, 1, 0)).Points);
            Assert.Equal(PolyhedralGeodesicPathStatus.InvalidTarget, g.TracePath(m.MaxTriangleID, new Vector3d(1, 0, 0)).Status); Assert.Equal(PolyhedralGeodesicPathStatus.InvalidTarget, g.TracePath(t, new Vector3d(1, 1, 0)).Status);
            Assert.Equal(PolyhedralGeodesicPathStatus.InvalidTarget, g.TracePath(m.MaxVertexID).Status);
        }

        static DMesh3 Of(Vector3d[] p, params int[] tri) { var m = new DMesh3(); foreach (Vector3d q in p) m.AppendVertex(q); for (int i = 0; i < tri.Length; i += 3) Assert.True(m.AppendTriangle(tri[i], tri[i + 1], tri[i + 2]) >= 0); return m; }
        static void AssertRefused(DMesh3 m)
        {
            var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Refused, g.Compute(new[] { 0 })); Assert.All(g.Distance, d => Assert.True(double.IsNaN(d))); Assert.True(double.IsNaN(g.MaxErrorBound));
            Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(1).Status); Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(0, new Vector3d(0.5, 0.25, 0.25)).Status);
        }

        [Fact]
        public void WhereNoFlipHelps_TheMeshIsRefusedAsBefore()
        {
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(1, 0, 0), m = new Vector3d(0.5, 0, 0), c = new Vector3d(0.3, 1, 0), d = new Vector3d(0.4, -1, 0);
            AssertRefused(Of(new[] { a, b, c, b }, 0, 1, 2, 1, 3, 2));                                             // two corners at one place
            AssertRefused(Of(new[] { a, b, m, c }, 0, 1, 2));                                                      // nothing but a line
            AssertRefused(Of(new[] { a, b, m, c }, 0, 1, 2, 1, 0, 2));                                             // two on the same corners
            AssertRefused(Of(new[] { a, b, new Vector3d(0.5, 1e-170, 0), c, d }, 0, 1, 3, 0, 2, 1, 0, 4, 2, 2, 4, 1));     // not exactly on the line
            // the edge from the middle corner to the corner across is there already, as the edge of two more triangles
            Vector3d e = new Vector3d(0.3, 0.5, 1), f = new Vector3d(0.3, 0.5, -1);
            AssertRefused(Of(new[] { a, b, m, c, d, e, f }, 0, 1, 3, 0, 2, 1, 0, 4, 2, 2, 4, 1, 2, 3, 5, 3, 2, 6));
        }

        // two triangles on the same three corners, one of them without area next to one with an area: the flat one is flipped into it, on the border nothing is lost
        [Fact]
        public void AtABorder_TheTriangleIsLeftOut_AndAFlatOneOnlyBesideATriangleSplitsIt()
        {
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(1, 0, 0), m = new Vector3d(0.5, 0, 0), c = new Vector3d(0.3, 1, 0), d = new Vector3d(0.4, -1, 0);
            DMesh3 beside = Of(new[] { a, b, m, c }, 0, 1, 3, 1, 0, 2), border = Of(new[] { a, b, m, c, d }, 0, 1, 2, 2, 3, 0, 1, 4, 2);
            foreach ((DMesh3 mesh, int v, double right) in new[] { (beside, 2, (m - c).Length), (beside, 1, (b - c).Length), (border, 4, (c - m).Length + (d - m).Length), (border, 0, c.Length) }) {
                var g = new PolyhedralGeodesicDistance(mesh); Assert.Equal(Ok, g.Compute(new[] { 3 })); Assert.InRange(g.Distance[v], right - 1e-14, right + 1e-14); AssertPath(mesh, g.TracePath(v), 3, mesh.GetVertex(v), right, 1e-14, 2, "border");
                int t = mesh.TriangleIndices().First(q => WithoutArea(mesh, q)); PolyhedralGeodesicPath p = g.TracePath(t, new Vector3d(0.5, 0.25, 0.25)); Vector3d end = 0.5 * mesh.GetVertex(mesh.GetTriangle(t).a) + 0.25 * mesh.GetVertex(mesh.GetTriangle(t).b) + 0.25 * m;
                AssertPath(mesh, p, 3, end, (end - c).Length, 1e-14, 2, "point of the triangle without area");
            }
        }

        // a flat sheet in each of the planes through two axes: every triangle looks like a line along one axis
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void InAPlaneThroughTwoAxes_OnlyTheTriangleWithoutAreaIsTakenOut(int turn)
        {
            Vector3d At(double x, double y) => turn == 0 ? new Vector3d(x, y, 0) : turn == 1 ? new Vector3d(0, x, y) : new Vector3d(y, 0, x);
            DMesh3 m = Of(new[] { At(0, 0), At(1, 0), At(0.5, 0), At(0.3, 1), At(0.4, -1) }, 0, 1, 3, 0, 2, 1, 0, 4, 2, 2, 4, 1); FlatTriangleSplit s = FlatTriangleSplit.Of(m);
            Assert.Equal(new[] { 2, 3 }, new[] { 2, 3 }.Where(t => s.Mesh.GetTriangle(t) == m.GetTriangle(t))); Assert.Equal(4, s.Mesh.TriangleCount);
            var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, g.Compute(new[] { 3 })); Assert.Equal(Math.Sqrt(4.01), g.Distance[4], 14);
        }

        [Fact]
        public void MaxDistance_AndUnreachedParts()
        {
            Sheet s = Make(8, 4); DMesh3 m = s.Mesh; var g = new PolyhedralGeodesicDistance(m) { MaxDistance = 1.5 }; int source = 0; Assert.Equal(Ok, g.Compute(new[] { source })); int beyond = 0;
            foreach (int v in m.VertexIndices()) { bool far = (s.Flat[v] - s.Flat[source]).Length > 1.5; if (far) ++beyond; Assert.Equal(far, double.IsNaN(g.Distance[v])); Assert.Equal(far ? PolyhedralGeodesicPathStatus.Unreached : Found, g.TracePath(v).Status); }
            Assert.InRange(beyond, 3, m.VertexCount - 3);
        }

        // the settings and the reports of the instance hold for the run without the triangles too
        [Fact]
        public void SettingsAndReports_HoldForTheRunWithoutTheTriangles()
        {
            DMesh3 m = Make(8, 4).Mesh; int[] source = { 0 };
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false, SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(source)); Assert.False(g.Proven);
            var o = new PolyhedralGeodesicDistance(Without(m)) { MaxWindows = 1, SecondAttempt = false }; o.Compute(source); Assert.Equal(o.Distance, g.Distance); Assert.Equal(o.NearestSource, g.NearestSource); Assert.Equal(o.Windows, g.Windows);
            g = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, g.Compute(source)); Assert.True(g.Proven);
            g = Always(m); g.CancelRequested = () => true; Assert.Equal(PolyhedralGeodesicStatus.Cancelled, g.Compute(source));
            Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(1).Status);
            // a second part of the surface is not reached
            var two = new DMesh3(m); int a = two.AppendVertex(new Vector3d(50, 0, 0)), b = two.AppendVertex(new Vector3d(51, 0, 0)), c = two.AppendVertex(new Vector3d(50, 1, 0)); two.AppendTriangle(a, b, c);
            g = new PolyhedralGeodesicDistance(two); g.Compute(source); var h = new PolyhedralGeodesicDistance(Without(two)); h.Compute(source);
            Assert.Equal(h.Status, g.Status); Assert.Equal(h.UnreachedVertices, g.UnreachedVertices); Assert.True(double.IsNaN(g.Distance[a])); Assert.Equal(-1, g.NearestSource[a]); Assert.Equal(PolyhedralGeodesicPathStatus.Unreached, g.TracePath(a).Status); Assert.Equal(h.Distance, g.Distance);
        }
        // a distance the path cannot have: the failed path names no edges, they would be those of the copy
        [Fact]
        public void AFailedPath_NamesNoEdgesOfTheCopy()
        {
            DMesh3 m = Make(8, 4).Mesh; var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, g.Compute(new[] { 0 })); int crossing = 0;
            foreach (int v in m.VertexIndices()) {
                if (v == 0 || g.TracePath(v).Points.All(q => q.Edge < 0)) continue;
                ++crossing; g.Distance[v] *= 0.75; PolyhedralGeodesicPath p = g.TracePath(v); Assert.NotEqual(Found, p.Status); Assert.All(p.Points, q => Assert.True(q.Edge < 0 && q.Vertex >= 0)); Assert.Empty(p.Faces); g.Distance[v] /= 0.75;
            }
            Assert.True(crossing > 5);
        }
        static DMesh3 Without(DMesh3 m) => FlatTriangleSplit.Of(m).Mesh;

        // one instance on a mesh that gets such a triangle and loses it again
        [Fact]
        public void OneInstance_FollowsTheMesh()
        {
            Vector3d[] p = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.3, 1, 0), new Vector3d(0.4, -1, 0.5), new Vector3d(0.5, 0, 0) };
            DMesh3 m = Of(p, 0, 1, 2, 1, 0, 3); int t = 1; var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, g.Compute(new[] { 2 })); double before = g.Distance[3]; PolyhedralGeodesicPath path = g.TracePath(3);
            m.RemoveTriangle(t, false); int f = m.AppendTriangle(1, 0, 4); m.AppendTriangle(4, 0, 3); m.AppendTriangle(1, 4, 3); Assert.True(WithoutArea(m, f));
            for (int k = 0; k < 2; ++k) { Assert.Equal(Ok, g.Compute(new[] { 2 })); Assert.InRange(g.Distance[3], before - 1e-14, before + 1e-14); Assert.Equal(3, g.TracePath(3).Points.Count); Assert.Equal((p[4] - p[2]).Length, g.Distance[4], 14); }
            foreach (int q in m.TriangleIndices().ToArray()) if (q != 0) m.RemoveTriangle(q, false);
            t = m.AppendTriangle(1, 0, 3); Assert.True(t >= 0); Assert.Equal(Ok, g.Compute(new[] { 2 })); Assert.Equal(before, g.Distance[3]); Assert.Equal(path.Points, g.TracePath(3).Points); Assert.True(double.IsNaN(g.Distance[4]));
        }

        [Fact]
        public void PathsAtTheSameTime_AndRepeatedRuns_AreTheSame()
        {
            DMesh3 m = Make(12, 6).Mesh; var g = new PolyhedralGeodesicDistance(m); g.Compute(new[] { 4 }); var h = new PolyhedralGeodesicDistance(new DMesh3(m)); h.Compute(new[] { 4 }); Assert.Equal(g.Distance, h.Distance);
            int n = m.MaxVertexID, k = m.MaxTriangleID; PolyhedralGeodesicPath Path(PolyhedralGeodesicDistance q, int i) => i < n ? q.TracePath(i) : q.TracePath(i - n, new Vector3d(0.25, 0.25, 0.5)); var parallel = new PolyhedralGeodesicPath[n + k];
            Parallel.For(0, n + k, i => parallel[i] = Path(g, i));
            for (int i = 0; i < n + k; ++i) { PolyhedralGeodesicPath p = Path(h, i); Assert.Equal(p.Points, parallel[i].Points); Assert.Equal(p.Faces, parallel[i].Faces); }
        }

        // Scaling by a power of two keeps corners exactly on one line, and the bits of the result. Where another frame rounds them off the line, the mesh is refused or the distances are right
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OtherFrames_SameResultOrRefused(string name)
        {
            Similarity sim = Similarity.ByName(name); Sheet s = Make(3, 3); DMesh3 m = s.Mesh, c = new DMesh3(m); Assert.True(s.WithoutArea > 3); foreach (int v in c.VertexIndices()) c.SetVertex(v, sim.Apply(m.GetVertex(v)));
            var a = new PolyhedralGeodesicDistance(m); var b = new PolyhedralGeodesicDistance(c); Assert.Equal(Ok, a.Compute(new[] { 2 })); PolyhedralGeodesicStatus st = b.Compute(new[] { 2 });
            if (sim.IsExact) {
                Assert.Equal(Ok, st); Assert.Equal(a.Distance.Select(d => sim.Scale * d), b.Distance);
                foreach (int t in m.TriangleIndices()) { PolyhedralGeodesicPath p = a.TracePath(t, new Vector3d(0.25, 0.25, 0.5)), q = b.TracePath(t, new Vector3d(0.25, 0.25, 0.5)); Assert.Equal(p.Points.Select(x => sim.Scale * x.Position), q.Points.Select(x => x.Position)); Assert.Equal(p.Faces, q.Faces); }
            } else if (st != Refused) {
                Assert.Equal(Ok, st); foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(b.Distance[v] / sim.Scale - a.Distance[v]) <= b.MaxErrorBound / sim.Scale + a.MaxErrorBound + 100 * sim.Resolution(8), $"{v}");
            }
        }
    }
}
