using System;
using System.Collections.Generic;
using g3;
using g3.CoreMathPort;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Paths of <see cref="PolyhedralGeodesicDistance.TracePath(int)"/> across needle triangles (#3930): Faces named a triangle that the segment is not in, and a path ran round a
    /// vertex that the shortest path goes through, so it was longer than the distance.
    /// </summary>
    public class PolyhedralGeodesicMissedVertexTests
    {
        static DMesh3 Mesh(IEnumerable<Vector3d> points, params int[] triangles)
        {
            var m = new DMesh3(false);
            foreach (Vector3d p in points) m.AppendVertex(p);
            for (int i = 0; i < triangles.Length; i += 3) Assert.True(m.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]) >= 0);
            return m;
        }

        static DMesh3 SheetWithNeedle() => Mesh(new[] {
                new Vector3d(0.2, 1, -0.06228308585691215), new Vector3d(0.2, 0.4, 0.011729774434906472), new Vector3d(0, 0.6000000000000001, 0.07028795067132754),
                new Vector3d(0, 0.2, -0.20573691805413227), new Vector3d(0, 1, 0.10156224299123463), new Vector3d(0.2, 0, -0.173785798725923),
                new Vector3d(0.02167918044437293, 0.02173930782136193, 0.17245637656781365), new Vector3d(0.2, 0.6000000000000001, -0.01686739790986796), new Vector3d(0.2, 0.2, -0.1560208584186331),
                new Vector3d(0.2, 0.8, -0.1123165126727621), new Vector3d(0.0007818673774680576, 0.20078186737746806, -0.204886767491417), new Vector3d(0, 0.4, -0.05988791233475857),
                new Vector3d(0, 0, 0.21253171192431128), new Vector3d(0, 0.8, -0.15112091689511145), new Vector3d(0.10907225842942597, 0.20000000082815322, -0.17862370283623655) },
                10, 1, 11, 4, 9, 0, 8, 6, 12, 7, 11, 1, 14, 1, 3, 7, 2, 11, 2, 9, 4, 10, 3, 1, 12, 5, 8, 2, 4, 13, 2, 7, 9, 11, 3, 10, 3, 8, 14, 12, 6, 3, 6, 8, 3);

        static DMesh3 NarrowTriangles() => Mesh(new[] {
                new Vector3d(-0.6376566150141619, -0.7688232059953806, 0.9547614802867576), new Vector3d(1.0658805764341843, -0.01819916683433331, 0.6972148342173254),
                new Vector3d(-8.998408602536944E-05, 0.0002538629740416262, 0.0001443343359505871), new Vector3d(2.0412241772143247, -0.815356964731326, 2.7064343904447865),
                new Vector3d(0.4282505918619076, -0.7870975025940499, 1.6519335993161497), new Vector3d(0, 0, 0),
                new Vector3d(-0.6377752488951008, -0.7684885162611452, 0.9549517688498013), new Vector3d(1.065983218455049, -0.018488740355933737, 0.6970501965733096),
                new Vector3d(0.4283266034408869, -0.7873119463513143, 1.6518116768600672), new Vector3d(1.6765921535718142, -0.376171751660368, 1.707340266758207),
                new Vector3d(2.678880792228487, -0.046533758735945424, 1.7516729101580288), new Vector3d(2.0411316916132427, -0.8150960444866056, 2.706582737207051),
                new Vector3d(0.4282256249098244, -0.7870270658647509, 1.651973646268992), new Vector3d(2.6788079228702415, -0.04632817980729464, 1.7517897924968744) },
                13, 9, 11, 12, 4, 11, 7, 8, 0, 8, 12, 0, 6, 12, 1, 3, 10, 13, 4, 8, 11, 6, 5, 0, 12, 8, 4, 12, 9, 1, 13, 1, 9, 1, 10, 7, 7, 5, 2, 11, 8, 3, 12, 11, 9, 10, 1, 13, 7, 10, 8, 12, 6, 0, 6, 7, 2, 6, 1, 7, 10, 3, 8, 11, 3, 13, 6, 2, 5, 5, 7, 0);

        // whether the point is a corner of the triangle, on one of its edges, or in it
        static bool IsOf(DMesh3 m, SurfacePathPoint p, int t)
        {
            Index3i tri = m.GetTriangle(t);
            bool Has(int v) => tri.a == v || tri.b == v || tri.c == v;
            if (p.Vertex >= 0) return Has(p.Vertex);
            if (p.Edge >= 0) { Index2i e = m.GetEdgeV(p.Edge); return Has(e.a) && Has(e.b); }
            return p.Face == t;
        }

        // an open sheet of 15 vertices, all edges longer than 1e-3; vertex 10 lies within rounding of the edge between 1 and 3 (as at the T-junctions of real files), so the triangle
        // 10, 3, 1 is a needle. Its height was rounded to 0 and the crossing of its first edge left out: 8 of 15 paths named a triangle that the segment is not in
        [Fact]
        public void EverySegmentLiesInTheTriangleThatFacesNames()
        {
            DMesh3 m = SheetWithNeedle();
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 6 }));
            int paths = 0; var wrong = new List<string>();
            foreach (int v in m.VertexIndices()) {
                PolyhedralGeodesicPath path = g.TracePath(v);
                if (path.Status != PolyhedralGeodesicPathStatus.Ok) continue;
                ++paths;
                for (int i = 0; i < path.Faces.Count; ++i)
                    if (!IsOf(m, path.Points[i], path.Faces[i]) || !IsOf(m, path.Points[i + 1], path.Faces[i])) { wrong.Add($"to {v}: segment {i} is not in triangle {path.Faces[i]}"); break; }
            }
            Assert.True(paths > 0);
            Assert.True(wrong.Count == 0, $"{wrong.Count} of {paths} paths name a triangle that the segment is not in; {string.Join(", ", wrong)}");
        }

        // a closed mesh of narrow triangles, all edges at least 2.6e-5 of the extent: the path between two neighbours was longer than the edge between them by 6e-5 of its length
        [Fact]
        public void ThePathToANeighbourIsNotLongerThanTheEdge()
        {
            DMesh3 m = NarrowTriangles();
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 12 }));
            PolyhedralGeodesicPath path = g.TracePath(8);
            Assert.Equal(PolyhedralGeodesicPathStatus.Ok, path.Status);
            double edge = (m.GetVertex(8) - m.GetVertex(12)).Length;
            Assert.True(m.FindEdge(8, 12) >= 0);
            Assert.True(path.Length <= edge + g.MaxErrorBound + 1e-12, $"the path is {path.Length:R} long, the edge {edge:R}, the distance {g.Distance[8]:R}, MaxErrorBound {g.MaxErrorBound:E2}");
        }

        // a target within rounding of an edge and of a corner: at the corner the walk went on along the corner's record and failed; its own way is the edge to the source
        [Fact]
        public void ATargetAlmostAtACorner_KeepsItsOwnWay()
        {
            DMesh3 m = Mesh(new[] {
                    new Vector3d(515895.4427219336, 359175.78239809937, 1196.0371074929828), new Vector3d(515876.08918021363, 359175.93234257173, 1171.4955400792571),
                    new Vector3d(515898.0363491597, 359175.76007961005, 1174.0892625991723), new Vector3d(515873.4955529875, 359175.95466106106, 1193.4433849730676),
                    new Vector3d(515885.88876974076, 359191.48435218015, 1183.7649466673915), new Vector3d(515885.64313240646, 359160.23038849095, 1183.7677009048484),
                    new Vector3d(515897.2048650182, 359175.76723463595, 1181.1254645581307), new Vector3d(515885.75064996956, 359191.31127706764, 1183.8728108087867),
                    new Vector3d(515875.2425954245, 359175.9396275406, 1178.6595270445457), new Vector3d(515885.6543083507, 359160.24812478403, 1183.7816935525545),
                    new Vector3d(515895.44112935197, 359175.77987066243, 1196.0351135287353), new Vector3d(515881.2556024334, 359167.44130945584, 1178.1318684902017),
                    new Vector3d(515895.43938061094, 359175.7770953995, 1196.0329240477238) },
                0, 2, 4, 2, 1, 4, 1, 8, 4, 4, 7, 0, 2, 6, 5, 1, 2, 5, 1, 11, 3, 5, 9, 3, 0, 10, 6, 2, 0, 6, 7, 3, 0, 4, 3, 7, 8, 3, 4, 1, 3, 8, 9, 0, 3, 0, 12, 5, 10, 5, 6, 0, 5, 10, 11, 5, 3, 1, 5, 11, 12, 9, 5, 0, 9, 12);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 5 }));
            PolyhedralGeodesicPath path = g.TracePath(15, new Vector3d(1.0406528974021068E-10, 0.9999999997775865, 1.183482728455433E-10));
            Assert.Equal(PolyhedralGeodesicPathStatus.Ok, path.Status);
            for (int i = 0; i < path.Faces.Count; ++i) Assert.True(IsOf(m, path.Points[i], path.Faces[i]) && IsOf(m, path.Points[i + 1], path.Faces[i]), $"segment {i}");
            Assert.True(Math.Abs(path.Length - path.Distance) <= 1e-9 * m.CachedBounds.MaxDim);
        }

        // a plate of cells x cells rectangles on both sides, wavy, turned, its two sides thin to 2 thin apart: every path over the rim crosses narrow triangles
        static DMesh3 Plate(Random r, int cells, double thin, double wave)
        {
            int n = cells + 1, layer = n * n; double a = r.NextDouble() * 6, b = r.NextDouble() * 6, ca = CoreMath.Cos(a), sa = CoreMath.Sin(a), cb = CoreMath.Cos(b), sb = CoreMath.Sin(b);      // (the same plates on every platform)
            var pts = new List<Vector3d>(); var tris = new List<int>();
            var xs = new double[n]; var ys = new double[n]; var z = new double[layer];
            for (int i = 1; i < n; ++i) { xs[i] = xs[i - 1] + 0.2 + r.NextDouble(); ys[i] = ys[i - 1] + 0.2 + r.NextDouble(); }
            for (int i = 0; i < layer; ++i) z[i] = wave * (2 * r.NextDouble() - 1);
            double size = Math.Max(xs[cells], ys[cells]);
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i < layer; ++i) {
                    double x = xs[i % n] / size, y = ys[i / n] / size, h = z[i] + side * thin * (1 + r.NextDouble()), u = x * ca - y * sa, v = x * sa + y * ca;
                    pts.Add(new Vector3d(u, v * cb - h * sb, v * sb + h * cb));
                }
            void Quad(int p, int q, int s, int t) { if (r.Next(2) == 0) tris.AddRange(new[] { p, q, s, p, s, t }); else tris.AddRange(new[] { p, q, t, q, s, t }); }
            for (int j = 0; j < cells; ++j)
                for (int i = 0; i < cells; ++i) { int p = j * n + i; Quad(p, p + n, p + n + 1, p + 1); p += layer; Quad(p, p + 1, p + n + 1, p + n); }
            for (int i = 0; i < cells; ++i) {
                int p = i, q = i + 1; Quad(p, q, q + layer, p + layer);
                p = cells * n + i; q = p + 1; Quad(q, p, p + layer, q + layer);
                p = i * n; q = p + n; Quad(q, p, p + layer, q + layer);
                p = i * n + cells; q = p + n; Quad(p, q, q + layer, p + layer);
            }
            return Mesh(pts, tris.ToArray());
        }

        // what every path with status Ok must hold: each segment lies in the triangle that Faces names, no segment goes from a vertex to itself, Length is that of the points
        static void CheckPath(DMesh3 m, PolyhedralGeodesicDistance g, PolyhedralGeodesicPath path, int target, string where)
        {
            double sum = 0;
            Assert.True(path.Points.Count == path.Faces.Count + 1 && path.Points[0].Vertex == path.Source && path.Points[path.Points.Count - 1].Vertex == target, where + ": ends");
            for (int i = 0; i < path.Faces.Count; ++i) {
                SurfacePathPoint p = path.Points[i], q = path.Points[i + 1];
                Assert.True(IsOf(m, p, path.Faces[i]) && IsOf(m, q, path.Faces[i]), $"{where}: segment {i} is not in triangle {path.Faces[i]}");
                Assert.False(p.Vertex >= 0 && p.Vertex == q.Vertex, $"{where}: segment {i} stays at vertex {p.Vertex}");
                sum += (q.Position - p.Position).Length;
            }
            Assert.True(Math.Abs(sum - path.Length) <= 1e-13, where + ": Length");
            Assert.True(path.Length - g.Distance[target] <= 1e-6 * m.CachedBounds.MaxDim, where + ": longer than the documented limit");
        }

        // before, 57, 106 and 10 of about 10,000 paths each were longer than the distance by more than the stated error, by up to 1e-6. The few that are left are a rest of the same cause
        // (the path passes beside a vertex and no single vertex makes it shorter); 1e-6 of the extent stays the documented limit
        [Theory]
        [InlineData(1, 0, -11, 3)]
        [InlineData(2, 0.4, -11, 3)]
        [InlineData(3, 0.4, -9, 3)]
        public void PathsOverTheRimOfThinPlates_AreOnTheSurfaceAndAsLongAsTheDistance(int seed, double wave, int thinnest, int most)
        {
            var r = new Random(seed); int paths = 0, longer = 0;
            for (int k = 0; k < 600; ++k) {
                DMesh3 m = Plate(r, 1 + k % 3, CoreMath.Exp((thinnest + 2 * r.NextDouble()) * 2.302585092994046), wave);
                var g = new PolyhedralGeodesicDistance(m);
                if (g.Compute(new[] { r.Next(m.VertexCount) }) != PolyhedralGeodesicStatus.Ok) continue;
                foreach (int v in m.VertexIndices()) {
                    PolyhedralGeodesicPath path = g.TracePath(v);
                    if (path.Status != PolyhedralGeodesicPathStatus.Ok) continue;
                    ++paths; CheckPath(m, g, path, v, $"plate {k}, to {v}");
                    if (path.Length - g.Distance[v] > g.MaxErrorBound + 1e-9) ++longer;
                }
            }
            Assert.True(paths > 5000 && longer <= most, $"{longer} of {paths} paths are longer than the distance");
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void Paths_HoldInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (var (m, source) in new[] { (SheetWithNeedle(), 6), (NarrowTriangles(), 12) }) {
                DMesh3 moved = Invariance.Transformed(m, s);
                var a = new PolyhedralGeodesicDistance(m); var b = new PolyhedralGeodesicDistance(moved);
                Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { source }));
                PolyhedralGeodesicStatus status = b.Compute(new[] { source });
                if (s.IsExact) Assert.Equal(PolyhedralGeodesicStatus.Ok, status);
                if (status != PolyhedralGeodesicStatus.Ok || b.Proven) continue;       // (a turned needle can be refused)
                foreach (int v in m.VertexIndices()) {
                    PolyhedralGeodesicPath p = a.TracePath(v), q = b.TracePath(v);
                    if (q.Status == PolyhedralGeodesicPathStatus.Ok)
                        for (int i = 0; i < q.Faces.Count; ++i) Assert.True(IsOf(moved, q.Points[i], q.Faces[i]) && IsOf(moved, q.Points[i + 1], q.Faces[i]), $"{name}, to {v}: segment {i}");
                    if (!s.IsExact) continue;
                    Assert.Equal(p.Status, q.Status); Assert.Equal(p.Length * s.Scale, q.Length); Assert.Equal(p.Faces, q.Faces);
                }
            }
        }

        // Six triangles round the vertex centre, and points on the edges from it at the fraction far of their length, between the ring vertices 0 and 3 (or the centre instead of either end)
        static (List<SurfacePathPoint> points, List<int> faces) RoundTheCentre(DMesh3 m, int[] ring, int centre, double far, bool fromCentre, bool toCentre)
        {
            SurfacePathPoint At(int v) => new SurfacePathPoint { Position = m.GetVertex(v), Vertex = v, Edge = -1, Face = -1 };
            SurfacePathPoint On(int v)
            {
                int e = m.FindEdge(centre, v); bool first = m.GetEdgeV(e).a == centre;
                return new SurfacePathPoint { Position = m.GetVertex(centre) + far * (m.GetVertex(v) - m.GetVertex(centre)), Vertex = -1, Edge = e, T = first ? far : 1 - far, Face = -1 };
            }
            return (new List<SurfacePathPoint> { At(fromCentre ? centre : ring[0]), On(ring[1]), On(ring[2]), At(toCentre ? centre : ring[3]) }, new List<int> { 0, 1, 2 });
        }

        [Theory]
        [InlineData(0)]
        [InlineData(6)]
        public void PointsRoundAVertex_BecomeThatVertex_WhereThePathGetsShorter(int centre)
        {
            var pts = new List<Vector3d>(); var ring = new int[6];
            for (int v = 0, k = 0; v < 7; ++v) {
                if (v == centre) { pts.Add(Vector3d.Zero); continue; }
                ring[k] = v; pts.Add(new Vector3d(CoreMath.Cos(k * Math.PI / 3), CoreMath.Sin(k * Math.PI / 3), 0)); ++k;
            }
            var tris = new List<int>(); for (int k = 0; k < 6; ++k) tris.AddRange(new[] { centre, ring[k], ring[(k + 1) % 6] });
            DMesh3 m = Mesh(pts, tris.ToArray()); var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { ring[0] }));

            var (points, faces) = RoundTheCentre(m, ring, centre, 0.01, false, false);
            Assert.True(g.EndAtMissedVertices(points, faces));
            Assert.Equal(new[] { ring[0], centre, ring[3] }, points.ConvertAll(p => p.Vertex)); Assert.Equal(new[] { 0, 2 }, faces);

            // the path starts or ends at the vertex already: no second point there, and the triangles that are left hold their segments
            (points, faces) = RoundTheCentre(m, ring, centre, 0.01, true, false);
            Assert.True(g.EndAtMissedVertices(points, faces));
            Assert.Equal(new[] { centre, ring[3] }, points.ConvertAll(p => p.Vertex)); Assert.Equal(new[] { 2 }, faces);
            (points, faces) = RoundTheCentre(m, ring, centre, 0.01, false, true);
            Assert.True(g.EndAtMissedVertices(points, faces));
            Assert.Equal(new[] { ring[0], centre }, points.ConvertAll(p => p.Vertex)); Assert.Equal(new[] { 0 }, faces);

            // a path that would get longer stays: from ring vertex 0 to 2 across the edge to 1
            (points, faces) = RoundTheCentre(m, ring, centre, 0.5, false, false);
            points.RemoveAt(2); faces.RemoveAt(2); points[2] = new SurfacePathPoint { Position = m.GetVertex(ring[2]), Vertex = ring[2], Edge = -1, Face = -1 };
            Assert.False(g.EndAtMissedVertices(points, faces)); Assert.Equal(3, points.Count);
        }
    }
}
