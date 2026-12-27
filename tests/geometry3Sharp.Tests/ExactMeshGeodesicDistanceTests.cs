using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshGeodesicDistance, the certified test oracle of the polyhedral geodesic distance
    /// (docs/algorithms/GEODESICS.md): [Lower, Upper] must contain the exact polyhedral distance. Checked against
    /// closed forms (planes, developable surfaces, a convex sphere bracket), against properties every distance has,
    /// under similarities, and for reuse and determinism.
    /// </summary>
    public class ExactMeshGeodesicDistanceTests
    {
        // ------------------------------------------------------------------ meshes

        static DMesh3 Grid(double x0, double y0, double x1, double y1, int nx, int ny, Func<double, double, double> h, bool alternate = true)
        {
            var m = new DMesh3();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = x0 + (x1 - x0) * i / (nx - 1), y = y0 + (y1 - y0) * j / (ny - 1);
                    m.AppendVertex(new Vector3d(x, y, h(x, y)));
                }
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                    if (!alternate || ((i + j) & 1) == 0) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                    else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                }
            return m;
        }

        static DMesh3 Grid(double half, int n, Func<double, double, double> h) => Grid(-half, -half, half, half, n, n, h);

        static double Terrain(double x, double y) => 3 * Math.Sin(x / 7 + 1) * Math.Sin(y / 5) + 0.8 * Math.Sin(x * 1.3) * Math.Cos(y * 1.1);

        // ridge with 75 degree faces along y: developable, its unfolding along x is the profile's arc length
        const double RidgeHalf = 2.5;
        static readonly double RidgeSlope = Math.Tan(75 * Math.PI / 180);
        static double Ridge(double x) => RidgeSlope * Math.Max(0, RidgeHalf - Math.Abs(x));
        static double RidgeArc(double x)
        {
            // arc length of the profile from 0 to x (odd in x): flat beyond RidgeHalf, slope RidgeSlope inside
            double s = Math.Sqrt(1 + RidgeSlope * RidgeSlope), a = Math.Abs(x);
            double u = a <= RidgeHalf ? a * s : RidgeHalf * s + (a - RidgeHalf);
            return Math.Sign(x) * u;
        }

        static ExactMeshGeodesicDistance Run(DMesh3 m, params int[] sources)
        {
            var g = new ExactMeshGeodesicDistance(m);
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(sources));
            return g;
        }

        // Lower <= exact <= Upper against an enclosure of the exact value (no slack), and the enclosure narrow
        static void AssertEncloses(DMesh3 m, ExactMeshGeodesicDistance g, Func<int, ExactInterval> exact, double maxRelWidth)
        {
            foreach (int v in m.VertexIndices()) {
                ExactInterval d = exact(v);
                Assert.True(g.Lower[v] <= d.Hi, $"vertex {v}: Lower {g.Lower[v]:R} above exact [{d.Lo:R}, {d.Hi:R}]");
                Assert.True(g.Upper[v] >= d.Lo, $"vertex {v}: Upper {g.Upper[v]:R} below exact [{d.Lo:R}, {d.Hi:R}]");
                Assert.True(g.Upper[v] - g.Lower[v] <= maxRelWidth * (1 + d.Hi), $"vertex {v}: width {g.Upper[v] - g.Lower[v]:E2}");
            }
        }

        // a closed form evaluated in double for a surface built with sin, cos or tan: the built mesh is that surface only
        // up to the rounding of its coordinates (a relative 1e-15 of the size), so the closed form gets a slack of 1e-12 of
        // the distance plus 1e-12 of the mesh size (1000 times that rounding) on both sides
        static void AssertEncloses(DMesh3 m, ExactMeshGeodesicDistance g, Func<int, double> closedForm, double size, double maxRelWidth)
            => AssertEncloses(m, g, v => { double d = closedForm(v), slack = 1e-12 * (d + size); return new ExactInterval(d - slack, d + slack); }, maxRelWidth);

        static ExactInterval I(double x) => ExactInterval.Of(x);

        // the exact Euclidean distance of two stored points, enclosed
        static ExactInterval Dist(Vector3d a, Vector3d b)
            => ExactInterval.Sqrt(ExactInterval.Square(I(a.x) - I(b.x)) + ExactInterval.Square(I(a.y) - I(b.y)) + ExactInterval.Square(I(a.z) - I(b.z)));

        static double[] EdgeDijkstra(DMesh3 m, int s)
        {
            var d = new double[m.MaxVertexID]; for (int i = 0; i < d.Length; ++i) d[i] = double.PositiveInfinity;
            d[s] = 0; var q = new SortedSet<(double, int)> { (0, s) };
            while (q.Count > 0) {
                var (k, v) = q.Min; q.Remove(q.Min);
                if (k > d[v]) continue;
                foreach (int u in m.VtxVerticesItr(v)) { double nd = d[v] + m.GetVertex(v).Distance(m.GetVertex(u)); if (nd < d[u]) { d[u] = nd; q.Add((nd, u)); } }
            }
            return d;
        }

        // ------------------------------------------------------------------ closed forms

        [Fact]
        public void IsFlatVertex_InteriorFlatTrue_ConvexSaddleBoundaryAndIsolatedFalse_AndCountsTheFlatVertices()
        {
            int n = 7;
            var plane = Grid(1, n, (x, y) => 0); var o = new ExactMeshGeodesicDistance(plane);
            int flat = 0; foreach (int v in plane.VertexIndices()) {
                bool inner = !plane.IsBoundaryVertex(v);
                Assert.Equal(inner, o.IsFlatVertex(v));                        // every interior vertex of a plane, no boundary vertex
                if (o.IsFlatVertex(v)) ++flat;
            }
            Assert.Equal((n - 2) * (n - 2), flat);
            var slanted = Grid(0, 0, 6, 6, 7, 7, (x, y) => 2 * x + 3 * y); Assert.True(new ExactMeshGeodesicDistance(slanted).IsFlatVertex(3 * 7 + 3));   // not axis aligned
            var dome = Grid(1, n, (x, y) => -(x * x + y * y)); Assert.False(new ExactMeshGeodesicDistance(dome).IsFlatVertex(3 * 7 + 3));
            var saddle = Grid(1, n, (x, y) => 0.3 * (x * x - y * y)); Assert.False(new ExactMeshGeodesicDistance(saddle).IsFlatVertex(3 * 7 + 3));
            var lifted = Grid(1, n, (x, y) => (x == 0 && y == 0) ? 1e-7 : 0); Assert.False(new ExactMeshGeodesicDistance(lifted).IsFlatVertex(3 * 7 + 3));   // a deficit of about 1e-14 is not flat
            // a bowtie vertex: two flat discs that share only the centre; no edge of the centre is a boundary edge in the usual sense of one fan,
            // and the fan walk covers one disc only: the count guard makes it not flat
            var bow = new DMesh3(); int bc = bow.AppendVertex(new Vector3d(0, 0, 0));
            for (int disc = 0; disc < 2; ++disc) {
                var ring = new int[4]; for (int i = 0; i < 4; ++i) { double a = i * Math.PI / 2; ring[i] = bow.AppendVertex(i % 2 == 0 ? new Vector3d((disc == 0 ? 1 : -1) * (i == 0 ? 1 : -1), 0, 0) : new Vector3d(0, (disc == 0 ? 1 : -1) * (i == 1 ? 1 : -1), 0)); }
                for (int i = 0; i < 4; ++i) bow.AppendTriangle(bc, ring[i], ring[(i + 1) % 4]);
            }
            Assert.False(new ExactMeshGeodesicDistance(bow).IsFlatVertex(bc));
            var iso = new DMesh3(plane); int iv = iso.AppendVertex(new Vector3d(9, 9, 9)); Assert.False(new ExactMeshGeodesicDistance(iso).IsFlatVertex(iv));
        }

        [Fact]
        public void Plane_EnclosesTheEuclideanDistance()
        {
            DMesh3 m = Grid(10, 21, (x, y) => 0);
            int src = 10 * 21 + 10;
            var g = Run(m, src);
            // Upper is tight too (#1058: it was up to 8% above the distance, an edge path, while A6 merging dropped the inner
            // interval of the second half of a fan)
            AssertEncloses(m, g, v => Dist(m.GetVertex(v), m.GetVertex(src)), 1e-7);
            // the lower bound is tight: the interior vertices of a plane are exactly flat and do not emit (A7'), so no re-emission
            // margin of A5 (1e-9 relative each) enters from the source at the centre
            foreach (int v in m.VertexIndices()) { double d = m.GetVertex(v).Distance(m.GetVertex(src)); Assert.True(d - g.Lower[v] <= 1e-10 * (1 + d)); }
        }

        [Fact]
        public void ObtusePlane_EnclosesTheEuclideanDistance()
        {
            // rows 0.25 apart, shifted by half a column: every triangle has an angle of about 127 degrees
            var m = new DMesh3(); int nx = 12, ny = 12;
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) m.AppendVertex(new Vector3d(i + 0.5 * (j & 1), 0.25 * j, 0));
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                    if ((j & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                }
            int src = 6 * nx + 5;
            var g = Run(m, src);
            AssertEncloses(m, g, v => Dist(m.GetVertex(v), m.GetVertex(src)), 0.1);
        }

        [Fact]
        public void SplitSquare_EveryVertexBounded()
        {
            // review M1: the opposite edges of both faces are boundary edges
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(1, 1, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            var g = Run(m, 0);
            AssertEncloses(m, g, v => Dist(m.GetVertex(v), Vector3d.Zero), 1e-12);
        }

        [Fact]
        public void Prism_EnclosesTheUnrolledDistance()
        {
            // an open 16-gon prism: developable; the distance is the straight line in the unrolled strip, over the wraps
            int n = 16, rows = 13; double R = 3, H = 12, chord = 2 * R * Math.Sin(Math.PI / n);
            var m = new DMesh3();
            for (int j = 0; j < rows; ++j) for (int i = 0; i < n; ++i) { double a = 2 * Math.PI * i / n; m.AppendVertex(new Vector3d(R * Math.Cos(a), R * Math.Sin(a), H * j / (rows - 1))); }
            for (int j = 0; j < rows - 1; ++j)
                for (int i = 0; i < n; ++i) { int a = j * n + i, b = j * n + (i + 1) % n, c = a + n, d = b + n; m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
            int src = 6 * n;
            var g = Run(m, src);
            AssertEncloses(m, g, v => {
                int i = v % n, j = v / n; double dz = H * (j - 6) / (rows - 1), best = double.MaxValue;
                for (int k = -1; k <= 1; ++k) { double ux = (i + k * n) * chord; best = Math.Min(best, Math.Sqrt(ux * ux + dz * dz)); }
                return best;
            }, 2 * H, 0.08);
        }

        [Fact]
        public void AlignedRidge_EnclosesTheUnfoldedDistance()
        {
            // the exactly aligned ridge of gate 3: rays run through rows of flat fold vertices (exactly flat: no emission, A7')
            int n = 21; double h = 0.25, half = (n - 1) * h / 2;
            DMesh3 m = Grid(half, n, (x, y) => Ridge(x));
            int src = (n / 2) * n + 3;
            var g = Run(m, src);
            Vector3d s = m.GetVertex(src);
            // #1058: the width was up to 17% (Upper on edge paths after A6 merging dropped an inner interval), now as narrow as
            // Lower's re-emission margins
            AssertEncloses(m, g, v => { Vector3d p = m.GetVertex(v); double du = RidgeArc(p.x) - RidgeArc(s.x), dy = p.y - s.y; return Math.Sqrt(du * du + dy * dy); }, 2 * half, 1e-7);
            // A7': every vertex of this cylinder (z depends on x only) is an exactly flat straight fold (A.5 ii), so none emits: measured
            // 3126 windows, 32110 on the 41 x 41 mesh
            Assert.True(g.FlatVertices > 300 && g.Windows <= 3500, $"flat {g.FlatVertices}, windows {g.Windows}");
            // the window budget of the A6 rule (merge when at most one inner interval is nonempty), on the S1 path where the flat
            // vertices emit and the windows pile up: measured 10588; merging only windows without inner intervals costs 12821, the
            // former merging (one inner interval dropped) 19594. A pruning change elsewhere may move the count: retune the bound
            // between the measured count and 12821
            var s1 = RunS1(m, src);
            Assert.True(s1.Windows <= 11500, $"S1 windows {s1.Windows}");
            for (int v = 0; v < m.MaxVertexID; ++v) { Assert.True(g.Lower[v] <= s1.Upper[v]); Assert.True(s1.Lower[v] <= g.Upper[v]); }
        }

        [Fact]
        public void LShapedDomain_BendsAtTheReflexCorner()
        {
            // the unit grid on [0,8]^2 without (4,8]x(4,8]: from (7,1) to (1,7) the path bends at the reflex corner (4,4)
            var full = Grid(0, 0, 8, 8, 9, 9, (x, y) => 0);
            var m = new DMesh3(full);
            foreach (int t in full.TriangleIndices()) { Vector3d c = full.GetTriCentroid(t); if (c.x > 4 && c.y > 4) m.RemoveTriangle(t); }
            int src = 1 * 9 + 7;
            var g = Run(m, src);
            Vector3d s = m.GetVertex(src), corner = new Vector3d(4, 4, 0);
            AssertEncloses(m, g, v => {
                Vector3d p = m.GetVertex(v);
                // s = (7, 1) lies below y = 4: the segment to p enters the removed quadrant x > 4, y > 4 iff it crosses y = 4 at x > 4
                bool behind = p.y > 4 && s.x + (p.x - s.x) * (4 - s.y) / (p.y - s.y) > 4;
                return behind ? Dist(s, corner) + Dist(corner, p) : Dist(s, p);
            }, 0.1);
        }

        // the measured width of the sphere's enclosures, with a margin (a regression bound)
        const double SphereWidth = 1e-11;      // measured 3.5e-13

        [Fact]
        public void ConvexSphere_LiesBetweenChordAndArc()
        {
            // a latitude-longitude sphere: its quads are planar, so it is a convex polyhedron with vertices on the sphere;
            // the nearest-point projection argument (1-Lipschitz projection onto a convex polyhedron) gives chord <= d <= great-circle arc
            int rings = 9, seg = 14; var m = new DMesh3();
            int north = m.AppendVertex(new Vector3d(0, 0, 1));
            for (int r = 1; r < rings; ++r) for (int k = 0; k < seg; ++k) {
                double th = Math.PI * r / rings, ph = 2 * Math.PI * k / seg;
                m.AppendVertex(new Vector3d(Math.Sin(th) * Math.Cos(ph), Math.Sin(th) * Math.Sin(ph), Math.Cos(th)));
            }
            int south = m.AppendVertex(new Vector3d(0, 0, -1));
            int V(int r, int k) => 1 + (r - 1) * seg + (k % seg);
            for (int k = 0; k < seg; ++k) { m.AppendTriangle(north, V(1, k), V(1, k + 1)); m.AppendTriangle(south, V(rings - 1, k + 1), V(rings - 1, k)); }
            for (int r = 1; r < rings - 1; ++r) for (int k = 0; k < seg; ++k) { m.AppendTriangle(V(r, k), V(r + 1, k), V(r + 1, k + 1)); m.AppendTriangle(V(r, k), V(r + 1, k + 1), V(r, k + 1)); }
            var g = Run(m, north);
            Vector3d s = m.GetVertex(north);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                double chord = s.Distance(p), arc = Math.Acos(Math.Max(-1, Math.Min(1, s.Dot(p))));
                Assert.True(g.Lower[v] <= arc + 1e-12, $"vertex {v}: Lower above the arc");
                Assert.True(g.Upper[v] >= chord - 1e-12, $"vertex {v}: Upper below the chord");
                Assert.True(g.Upper[v] - g.Lower[v] <= SphereWidth * (1 + arc), $"vertex {v}: width {g.Upper[v] - g.Lower[v]:E2}");
            }
        }

        // ------------------------------------------------------------------ properties

        [Fact]
        public void Terrain_Properties_ThreeDDistance_EdgePaths_FlipOut_TriangleInequality_Symmetry()
        {
            DMesh3 m = Grid(8, 17, Terrain);
            int a = 8 * 17 + 8, b = 2 * 17 + 3, c = 14 * 17 + 12;
            var ga = Run(m, a); var gb = Run(m, b); var gc = Run(m, c);
            double[] dij = EdgeDijkstra(m, a);
            foreach (int v in m.VertexIndices()) {
                Assert.True(ga.Lower[v] <= ga.Upper[v]);
                Assert.True(ga.Lower[v] >= m.GetVertex(a).Distance(m.GetVertex(v)) - 1e-12 * (1 + dij[v]), "Lower below the 3D distance is allowed only by rounding");
                Assert.True(ga.Upper[v] <= dij[v] + 1e-12 * (1 + dij[v]), "Upper above an edge path");
                Assert.True(ga.Upper[v] - ga.Lower[v] <= 1e-6 * (1 + dij[v]), $"terrain enclosure narrow at {v}");
            }
            // Upper is a fixpoint of the edge paths: Upper(v) <= Upper(u) + |uv| on every edge (an edge path is a real path)
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e); double l = m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
                Assert.True(ga.Upper[ev.a] <= ga.Upper[ev.b] + l * (1 + 1e-12) + 1e-12, $"edge {e}");
                Assert.True(ga.Upper[ev.b] <= ga.Upper[ev.a] + l * (1 + 1e-12) + 1e-12, $"edge {e}");
            }
            // symmetry and the triangle inequality, within the enclosures
            Assert.True(ga.Lower[b] <= gb.Upper[a] && gb.Lower[a] <= ga.Upper[b]);
            Assert.True(ga.Lower[c] <= ga.Upper[b] + gb.Upper[c]);
            // a FlipOut geodesic is a real path
            var path = new MeshGeodesicPath(m);
            Assert.Equal(GeodesicPathStatus.Success, path.Compute(a, c));
            Assert.True(ga.Lower[c] <= path.Length * (1 + 1e-9));
        }

        [Fact]
        public void MultipleSources_TheMinimumOfSingleSources()
        {
            DMesh3 m = Grid(6, 13, Terrain);
            int a = 6 * 13 + 2, b = 3 * 13 + 10;
            var ga = Run(m, a); var gb = Run(m, b); var gab = Run(m, a, b);
            foreach (int v in m.VertexIndices()) {
                Assert.True(gab.Lower[v] <= Math.Min(ga.Upper[v], gb.Upper[v]) + 1e-12);
                Assert.True(gab.Upper[v] >= Math.Min(ga.Lower[v], gb.Lower[v]) - 1e-12);
            }
        }

        // ------------------------------------------------------------------ vertex classification (A5, review S1)

        static int Kind(DMesh3 m, int v) => new ExactMeshGeodesicDistance(m).VertexKind(v);

        static DMesh3 Fan(Vector3d[] ring)
        {
            var m = new DMesh3(); int p = m.AppendVertex(Vector3d.Zero);
            foreach (var r in ring) m.AppendVertex(r);
            for (int i = 0; i < ring.Length; ++i) m.AppendTriangle(p, 1 + i, 1 + (i + 1) % ring.Length);
            return m;
        }

        static Vector3d[] Ring(int k, Func<int, double> z) => Enumerable.Range(0, k).Select(i => new Vector3d(Math.Cos(2 * Math.PI * i / k), Math.Sin(2 * Math.PI * i / k), z(i))).ToArray();

        [Fact]
        public void Classification_ConvexAndExactlyFlatNeedNoEmission_SaddlesNearlyFlatAndBoundaryArePseudoSources()
        {
            Assert.Equal(0, Kind(Fan(Ring(6, i => -0.5)), 0));                          // a convex cone: no shortest path passes
            Assert.Equal(0, Kind(Fan(Ring(7, i => -1e-6)), 0));                         // nearly flat, but certainly convex
            Assert.Equal(0, Kind(Fan(Ring(7, i => 0)), 0));                             // exactly flat (A7'): no emission
            Assert.Equal(1, Kind(Fan(Ring(6, i => (i & 1) == 0 ? 0.7 : -0.7)), 0));      // a saddle
            // saddles whose excess over 2 pi is about 2e-3 and 1e-6 (10.4 h^2): not flat, no tolerance
            Assert.Equal(1, Kind(Fan(Ring(6, i => (i & 1) == 0 ? 0.015 : -0.015)), 0));
            Assert.Equal(1, Kind(Fan(Ring(6, i => (i & 1) == 0 ? 3e-4 : -3e-4)), 0));
            // a coplanar fan of eight 90-degree sectors wraps twice (4 pi): a saddle, not flat
            Assert.Equal(1, Kind(Fan(Enumerable.Range(0, 8).Select(i => (1 + 0.1 * i) * new Vector3d(Math.Cos(i * Math.PI / 2), Math.Sin(i * Math.PI / 2), 0)).ToArray()), 0));
            DMesh3 g = Grid(2, 5, (x, y) => 0);
            Assert.Equal(1, Kind(g, 0));                                                  // a boundary vertex, flat or not
            Assert.Equal(0, Kind(g, 2 * 5 + 2));                                          // an interior vertex of the plane
        }

        [Fact]
        public void Classification_ExactFlatnessTest_IsIndependentOfTheCoordinateAxes()
        {
            // the same fans with the coordinates permuted: flat fans in planes x = c, y = c and tilted, folds along x, y and z,
            // and the double winding with the reference neighbour on each axis (every projection and SameWay branch)
            var perms = new Func<Vector3d, Vector3d>[] { q => q, q => new Vector3d(q.y, q.z, q.x), q => new Vector3d(q.z, q.x, q.y),
                q => new Vector3d(q.y, q.x, q.z), q => new Vector3d(q.x, q.z, q.y), q => new Vector3d(q.z, q.y, q.x) };
            Func<double, Vector3d[]> fold = kink => new[] { new Vector3d(0, 1, 0), new Vector3d(-1, 1, 1), new Vector3d(-1, 0, 1), new Vector3d(-1, -1, 1),
                new Vector3d(0, -1, 0), new Vector3d(1, -1, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1 + kink) };
            Vector3d[] twice = Enumerable.Range(0, 8).Select(i => (1 + 0.5 * i) * new Vector3d(Math.Cos(i * Math.PI / 2), Math.Sin(i * Math.PI / 2), 0)).Select(q => new Vector3d(Math.Round(q.x), Math.Round(q.y), 0)).ToArray();
            foreach (var f in perms) {
                Assert.Equal(0, Kind(Fan(Lattice8.Select(f).ToArray()), 0));
                Assert.Equal(0, Kind(Fan(fold(0).Select(f).ToArray()), 0));
                Assert.Equal(1, Kind(Fan(fold(Math.Pow(2, -40)).Select(f).ToArray()), 0));
                Assert.Equal(1, Kind(Fan(twice.Select(f).ToArray()), 0));
            }
        }

        [Fact]
        public void Classification_AFlatPinchedVertex_IsAPseudoSource()
        {
            // two coplanar closed fans sharing one vertex: the vertex is not manifold, its walk does not see every triangle
            var m = new DMesh3(); int p = m.AppendVertex(Vector3d.Zero);
            for (int f = 0; f < 2; ++f) {
                int[] r = new int[4]; double sx = f == 0 ? 1 : -1;
                for (int i = 0; i < 4; ++i) r[i] = m.AppendVertex(new Vector3d(sx * Math.Cos(i * Math.PI / 2 + 0.3 * f + 0.1), Math.Sin(i * Math.PI / 2 + 0.3 * f + 0.1) + 3 * f, 0));
                for (int i = 0; i < 4; ++i) m.AppendTriangle(p, r[i], r[(i + 1) % 4]);
            }
            Assert.Equal(1, Kind(m, p));
        }

        static Vector3d V(double x, double y) => new Vector3d(x, y, 0);
        static Vector3d[] Pts(params double[] xy) { var r = new Vector3d[xy.Length / 2]; for (int i = 0; i < r.Length; ++i) r[i] = V(xy[2 * i], xy[2 * i + 1]); return r; }
        static Vector3d[] Polar(params double[] deg) => deg.Select(a => V(Math.Round(100 * Math.Cos(a * Math.PI / 180)), Math.Round(100 * Math.Sin(a * Math.PI / 180)))).ToArray();

        [Fact]
        public void FlatnessPredicates_EveryRejectionReason_AndTheAcceptedCases()
        {
            Vector3d P = Vector3d.Zero;
            // CoplanarFan: accepted: a lattice fan whose last sector ends exactly on the reference ray; a fan starting at any neighbour
            Assert.True(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(1, 0, 1, 1, 0, 1, -1, 1, -1, 0, -1, -1, 0, -1, 1, -1)));
            Assert.True(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(0, 1, -1, 0, 0, -1, 1, 0)));
            Assert.True(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(0, 1, 1, 0, 0, -1, -1, 0)));              // clockwise order: the same
            // rejected: the first two neighbours collinear with P (a degenerate triangle: no regular projection)
            Assert.False(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(1, 0, 2, 0, 0, 1, -1, 0, 0, -1)));
            // a degenerate sector later on (two neighbours in the same direction), the total turn still 2 pi
            Assert.False(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(1, 0, 0, 1, -1, 0, 0, -1, 0, -2)));
            // a sector that turns the other way
            Assert.False(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(1, 0, 0, 1, 1, 1, -1, 0, 0, -1)));
            // winding twice (eight 90 degree sectors), and a fan that does not close a turn (three sectors of 90 degrees)
            Assert.False(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(1, 0, 0, 1, -1, 0, 0, -1, 2, 0, 0, 2, -2, 0, 0, -2)));
            Assert.False(ExactMeshGeodesicDistance.CoplanarFan(P, Pts(1, 0, 0, 1, -1, 0)));                    // sectors 90, 90, then 180 back: degenerate
            // not coplanar
            Assert.False(ExactMeshGeodesicDistance.CoplanarFan(P, new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0.5), new Vector3d(0, -1, 0) }));

            // FoldHalf (the half from index 0 to the last): the fold line is the y axis, a = (0, 1), b = (0, -1), the half on x < 0
            Vector3d b = V(0, -1), a = V(0, 1);
            Assert.True(ExactMeshGeodesicDistance.FoldHalf(P, new[] { a, V(-1, 1), V(-1, -1), b }, 0, 3));
            Assert.False(ExactMeshGeodesicDistance.FoldHalf(P, new[] { a, b }, 0, 1));                           // no intermediate: the sector is pi
            Assert.False(ExactMeshGeodesicDistance.FoldHalf(P, new[] { a, V(-1, 0.5), V(-1, 1), b }, 0, 3));     // turns back
            Assert.False(ExactMeshGeodesicDistance.FoldHalf(P, new[] { a, V(-1, 1), V(1, -1), b }, 0, 3));       // crosses the fold line, turns back
            Assert.False(ExactMeshGeodesicDistance.FoldHalf(P, new[] { a, V(-1, 1), V(-1, -1), V(-1, -1), b }, 0, 4));   // a zero sector
            Assert.False(ExactMeshGeodesicDistance.FoldHalf(P, new[] { a, new Vector3d(-1, 1, 0), new Vector3d(-1, -1, 1), b }, 0, 3));   // not coplanar
            // a half that winds 3 pi: every sector turns the same way by less than pi, b is reached, but the half crosses the line
            Assert.False(ExactMeshGeodesicDistance.FoldHalf(P, new[] { V(0, 100) }.Concat(Polar(190, 280, 370, 460, 550)).Concat(new[] { V(0, -100) }).ToArray(), 0, 6));
            // the b side of a fold along a coordinate axis other than y, in the planes x = c and z = c (the axis choice)
            Assert.True(ExactMeshGeodesicDistance.FoldHalf(P, new[] { new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 0, -1), new Vector3d(0, 0, -1) }, 0, 3));
            Assert.True(ExactMeshGeodesicDistance.FoldHalf(P, new[] { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(-1, 1, 0), new Vector3d(-1, 0, 0) }, 0, 3));

            // StraightFold: accepted: the valley of the classification test; rejected: collinear neighbours on the same side only
            Assert.True(ExactMeshGeodesicDistance.StraightFold(P, new[] { V(0, 1), V(-1, 1), V(-1, -1), V(0, -1), V(1, -1), V(1, 1) }));
            Assert.False(ExactMeshGeodesicDistance.StraightFold(P, new[] { V(1, 0), V(0, 1), V(2, 0), V(0, 2) }));
            Assert.False(ExactMeshGeodesicDistance.StraightFold(P, new[] { V(1, 0), V(-1, 1), V(-1, -1), V(2, 0), V(3, 1) }));
            // two opposite neighbours that are adjacent in the fan: each side would be a sector of pi or a half with no intermediate
            Assert.False(ExactMeshGeodesicDistance.StraightFold(P, new[] { V(1, 0), V(-1, 0), V(0, 1) }));
        }

        static readonly Vector3d[] Lattice8 = { new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 1, 0),
            new Vector3d(-1, 0, 0), new Vector3d(-1, -1, 0), new Vector3d(0, -1, 0), new Vector3d(1, -1, 0) };

        [Fact]
        public void Classification_ExactFlatnessTest_TiltedPlaneStraightFoldAndTheirBreaks()
        {
            Func<Vector3d, double, Vector3d> z = (q, dz) => new Vector3d(q.x, q.y, q.x / 2 + q.y / 4 + dz);
            // a tilted dyadic plane: coplanar exactly, 8 sectors of 45 and 90 degrees in the projection, winding once
            Assert.Equal(0, Kind(Fan(Lattice8.Select(q => z(q, 0)).ToArray()), 0));
            // one neighbour 2^-40 off the plane: not coplanar, so not exactly flat (no tolerance)
            Assert.Equal(1, Kind(Fan(Lattice8.Select((q, i) => z(q, i == 3 ? Math.Pow(2, -40) : 0)).ToArray()), 0));
            // a straight fold along y (z = |x|, a valley): the neighbours (0, 1, 0) and (0, -1, 0) are opposite, each half is planar
            Func<double, Vector3d[]> fold = (kink) => new[] { new Vector3d(0, 1, 0), new Vector3d(-1, 1, 1), new Vector3d(-1, 0, 1), new Vector3d(-1, -1, 1),
                new Vector3d(0, -1, 0), new Vector3d(1, -1, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1 + kink) };
            Assert.Equal(0, Kind(Fan(fold(0)), 0));
            Assert.Equal(1, Kind(Fan(fold(Math.Pow(2, -40))), 0));                          // the right half is not planar any more
            // a ridge instead of a valley is the same fan mirrored: straight, but certainly convex or flat, never a pseudo-source
            Assert.Equal(0, Kind(Fan(fold(0).Select(q => new Vector3d(q.x, q.y, -q.z)).ToArray()), 0));
            // a bent fold: the two neighbours on the fold line are not opposite
            Assert.Equal(1, Kind(Fan(new[] { new Vector3d(0, 1, 0), new Vector3d(-1, 1, 1), new Vector3d(-1, 0, 1), new Vector3d(-1, -1, 1),
                new Vector3d(0.5, -1, 0), new Vector3d(1, -1, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1) }), 0));
        }

        // ------------------------------------------------------------------ A7': exactly flat vertices emit nothing (GEODESICS_PROOFS.md A.6)

        // an integer or dyadic lattice grid whose interior vertices are shifted in the plane by dyadic jitter (the boundary stays
        // straight, so the domain is a convex square and the geodesic distance is the straight one); z = h(x, y) exactly
        static DMesh3 DyadicGrid(int n, double step, Func<double, double, double> h, bool jitter)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    bool edge = i == 0 || j == 0 || i == n - 1 || j == n - 1;
                    double dx = jitter && !edge ? ((i * 7 + j * 13) % 5 - 2) / 32.0 * step : 0, dy = jitter && !edge ? ((i * 11 + j * 3) % 5 - 2) / 32.0 * step : 0;
                    double x = (i - (n - 1) / 2) * step + dx, y = (j - (n - 1) / 2) * step + dy;
                    m.AppendVertex(new Vector3d(x, y, h(x, y)));
                }
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    int a = j * n + i, b = a + 1, c = a + n, d = c + 1;
                    if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                    else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                }
            return m;
        }

        // the run with the flat vertices emitting (S1, the behaviour before A7') on the same mesh
        static ExactMeshGeodesicDistance RunS1(DMesh3 m, params int[] sources)
        {
            var g = new ExactMeshGeodesicDistance(m) { FlatVerticesEmit = true };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(sources));
            return g;
        }

        // the new path ran: the flat interior vertices are of kind 0 and none emitted (only sources and boundary vertices did),
        // and the S1 run on the same mesh agrees (the two enclosures overlap at every vertex, no slack) with fewer windows here
        static void AssertFlatPathAndOverlap(DMesh3 m, ExactMeshGeodesicDistance g, int interiorFlat, params int[] sources)
        {
            Assert.Equal(interiorFlat, g.FlatVertices);
            foreach (int v in m.VertexIndices())
                if (g.Emitted(v)) Assert.True(sources.Contains(v) || m.IsBoundaryVertex(v), $"vertex {v} emitted although it is flat and interior");
            var old = RunS1(m, sources);
            Assert.Equal(0, old.FlatVertices);
            foreach (int v in m.VertexIndices()) {
                Assert.True(g.Lower[v] <= old.Upper[v], $"vertex {v}: Lower {g.Lower[v]:R} above the S1 Upper {old.Upper[v]:R}");
                Assert.True(old.Lower[v] <= g.Upper[v], $"vertex {v}: S1 Lower {old.Lower[v]:R} above Upper {g.Upper[v]:R}");
            }
            Assert.True(g.Windows < old.Windows, $"windows {g.Windows} against S1 {old.Windows}");
        }

        [Theory]
        [InlineData("centre")]
        [InlineData("corner")]
        [InlineData("flat vertex")]
        public void IntegerLatticePlane_ExactClosedForm_NoFlatVertexEmits(string at)
        {
            int n = 17;
            DMesh3 m = DyadicGrid(n, 1, (x, y) => 0, false);
            int src = at == "centre" ? (n / 2) * n + n / 2 : at == "corner" ? 0 : 5 * n + 11;
            var g = Run(m, src);
            AssertEncloses(m, g, v => Dist(m.GetVertex(v), m.GetVertex(src)), 1e-7);
            AssertFlatPathAndOverlap(m, g, (n - 2) * (n - 2), src);
        }

        [Fact]
        public void TiltedDyadicPlane_WithDyadicJitter_ExactClosedForm()
        {
            // z = x / 2 + y / 4 on interior vertices shifted by multiples of 1/32: every fan is coplanar exactly
            int n = 15;
            DMesh3 m = DyadicGrid(n, 1, (x, y) => x / 2 + y / 4, true);
            int src = (n / 2) * n + 4;
            var g = Run(m, src);
            AssertEncloses(m, g, v => Dist(m.GetVertex(v), m.GetVertex(src)), 1e-7);
            AssertFlatPathAndOverlap(m, g, (n - 2) * (n - 2), src);
        }

        [Fact]
        public void PythagoreanValley_ExactClosedForm_TheFoldVerticesAreFlat()
        {
            // z = 3/4 |x|: the unfolding factor is exactly 5/4; the vertices on the fold line x = 0 are straight folds (A.5 ii)
            int n = 15; double step = 0.25;
            DMesh3 m = DyadicGrid(n, step, (x, y) => 0.75 * Math.Abs(x), false);
            int src = (n / 2) * n + 2;
            var g = Run(m, src);
            Vector3d s = m.GetVertex(src);
            AssertEncloses(m, g, v => { Vector3d p = m.GetVertex(v); double du = 1.25 * (Math.Abs(p.x) * Math.Sign(p.x) - s.x), dy = p.y - s.y; return ExactInterval.Sqrt(ExactInterval.Square(I(1.25 * Math.Sign(p.x) * Math.Abs(p.x) - 1.25 * s.x)) + ExactInterval.Square(I(dy))); }, 1e-7);
            AssertFlatPathAndOverlap(m, g, (n - 2) * (n - 2), src);
        }

        [Fact]
        public void LShapedLattice_ChainsPassFlatVerticesAfterTheReflexPseudoSource()
        {
            // the unit lattice on [0,8]^2 without (4,8]x(4,8]: from (7,1) the shadow behind the reflex corner (4,4) is reached only through it
            var full = DyadicGrid(9, 1, (x, y) => 0, false);
            var m = new DMesh3(full);
            foreach (int t in full.TriangleIndices()) { Vector3d c = full.GetTriCentroid(t); if (c.x > 0 && c.y > 0) m.RemoveTriangle(t); }
            // DyadicGrid is centred on 0: the reflex corner is the origin and the removed quadrant is x > 0, y > 0
            int src = 1 * 9 + 8;      // (4, -3)
            var g = Run(m, src);
            Vector3d s = m.GetVertex(src), corner = Vector3d.Zero;
            AssertEncloses(m, g, v => {
                Vector3d p = m.GetVertex(v);
                bool behind = p.y > 0 && s.x + (p.x - s.x) * (0 - s.y) / (p.y - s.y) > 0;
                return behind ? Dist(s, corner) + Dist(corner, p) : Dist(s, p);
            }, 1e-7);
            int flat = 0; foreach (int v in m.VertexIndices()) if (g.Kind(v) == 0 && !m.IsBoundaryVertex(v)) ++flat;
            Assert.True(g.FlatVertices > 20 && flat >= g.FlatVertices - 1, $"flat {g.FlatVertices}");
            foreach (int v in m.VertexIndices()) if (g.Emitted(v)) Assert.True(v == src || m.IsBoundaryVertex(v));
            Assert.True(m.IsBoundaryVertex(4 * 9 + 4) && g.Emitted(4 * 9 + 4), "the reflex corner is a boundary vertex and emitted");
            var old = RunS1(m, src);
            foreach (int v in m.VertexIndices()) { Assert.True(g.Lower[v] <= old.Upper[v]); Assert.True(old.Lower[v] <= g.Upper[v]); }
            Assert.True(g.Windows < old.Windows);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FlatPlane_UnderSimilarities_ExactScalesGiveTheSameBits(string name)
        {
            // rotated and UTM-like copies lose exact flatness (their fans are coplanar only up to rounding) and fall back to S1
            Similarity sim = Similarity.ByName(name);
            DMesh3 m0 = DyadicGrid(9, 1, (x, y) => 0, false);
            int src = 4 * 9 + 4;
            var g0 = Run(m0, src);
            Assert.Equal(49, g0.FlatVertices);
            var g = Run(Invariance.Transformed(m0, sim), src);
            foreach (int v in m0.VertexIndices()) {
                if (sim.IsExact) {
                    Assert.Equal(g0.Lower[v] * sim.Scale, g.Lower[v]);
                    Assert.Equal(g0.Upper[v] * sim.Scale, g.Upper[v]);
                } else {
                    double res = sim.Resolution(8) * 1e3;
                    Assert.True(g.Lower[v] / sim.Scale <= g0.Upper[v] + res && g0.Lower[v] <= g.Upper[v] / sim.Scale + res, $"{name}: vertex {v}");
                }
            }
            if (sim.IsExact) { Assert.Equal(g0.Windows, g.Windows); Assert.Equal(49, g.FlatVertices); }
        }

        [Fact]
        public void FlatPlane_ReuseOneInstance_SameBitsAndCounts()
        {
            DMesh3 m = DyadicGrid(9, 1, (x, y) => 0, false);
            var g = new ExactMeshGeodesicDistance(m);
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { 40 }));
            double[] lo = (double[])g.Lower.Clone(), up = (double[])g.Upper.Clone(); long w = g.Windows; int flat = g.FlatVertices;
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { 40 }));
            Assert.Equal(w, g.Windows); Assert.Equal(flat, g.FlatVertices); Assert.Equal(49, flat);
            for (int v = 0; v < lo.Length; ++v) { Assert.Equal(lo[v], g.Lower[v]); Assert.Equal(up[v], g.Upper[v]); }
            // a different source on the same instance: a flat source emits (it is forced to kind 1), the others still do not
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { 4 * 9 + 5 }));
            Assert.True(g.Emitted(4 * 9 + 5));
        }

        // ------------------------------------------------------------------ invariance, reuse, determinism, status

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Terrain_UnderSimilarities(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 m0 = Grid(5, 11, Terrain);
            int src = 5 * 11 + 5;
            var g0 = Run(m0, src);
            var g = Run(Invariance.Transformed(m0, sim), src);
            foreach (int v in m0.VertexIndices()) {
                if (sim.IsExact) {
                    Assert.Equal(g0.Lower[v] * sim.Scale, g.Lower[v]);
                    Assert.Equal(g0.Upper[v] * sim.Scale, g.Upper[v]);
                } else {
                    // the transformed mesh is a slightly different surface: the enclosures overlap up to its rounding
                    double res = sim.Resolution(20) * 1e3;
                    Assert.True(g.Lower[v] / sim.Scale <= g0.Upper[v] + res && g0.Lower[v] <= g.Upper[v] / sim.Scale + res, $"{name}: vertex {v}");
                }
            }
            if (sim.IsExact) Assert.Equal(g0.Windows, g.Windows);
        }

        [Fact]
        public void RotatedObtusePlane_EnclosuresOverlap()
        {
            DMesh3 m0 = Grid(0, 0, 8, 2, 17, 9, (x, y) => 0, alternate: false);
            var rot = new Similarity("rotated", 1, Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37), new Vector3d(0.3, -0.2, 0.1));
            var g0 = Run(m0, 4 * 17 + 3); var g = Run(Invariance.Transformed(m0, rot), 4 * 17 + 3);
            foreach (int v in m0.VertexIndices()) Assert.True(g.Lower[v] <= g0.Upper[v] + 1e-12 && g0.Lower[v] <= g.Upper[v] + 1e-12);
        }

        [Fact]
        public void Reuse_SameBits()
        {
            DMesh3 m = Grid(5, 11, Terrain);
            var g = new ExactMeshGeodesicDistance(m);
            g.Compute(new[] { 60 }); double[] lo1 = (double[])g.Lower.Clone(), up1 = (double[])g.Upper.Clone();
            g.Compute(new[] { 5 });
            g.Compute(new[] { 60 });
            Assert.Equal(lo1, g.Lower); Assert.Equal(up1, g.Upper);
            var fresh = Run(m, 60);
            Assert.Equal(fresh.Lower, g.Lower); Assert.Equal(fresh.Upper, g.Upper); Assert.Equal(fresh.Windows, g.Windows);
        }

        // reviewed (2026-11-15): a source within about its disk radius of an edge line, behind a sliver next to an obtuse
        // face. The child clip t1 = xc.Hi lies past the ray parallel to the next edge, so the end values of Mu are no
        // bound of the crossings (Mu is not monotone over the clip): Lower[x] came out above the straight distance.
        // The mirror covers the right child. In the plane the chord is a lower bound of the geodesic distance.
        [Theory]
        [InlineData(1e-7, false)] [InlineData(1e-8, false)] [InlineData(1e-10, false)] [InlineData(1e-12, false)] [InlineData(1e-14, false)]
        [InlineData(1e-7, true)] [InlineData(1e-8, true)] [InlineData(1e-10, true)] [InlineData(1e-12, true)] [InlineData(1e-14, true)]
        public void SourceNearAnEdgeLine_LowerStaysBelowTheChord(double h, bool mirror)
        {
            Func<double, double> X = x => mirror ? 1 - x : x;
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(X(0), 0, 0)), b = m.AppendVertex(new Vector3d(X(1), 0, 0));
            int c = m.AppendVertex(new Vector3d(X(-0.43), 0.0094, 0)), v = m.AppendVertex(new Vector3d(X(0.0716), -h, 0));
            int x = m.AppendVertex(new Vector3d(X(-0.4), 0.00766, 0));
            foreach (var t in new[] { new Index3i(a, v, b), new Index3i(a, b, c), new Index3i(a, c, x) })
                Assert.True(m.AppendTriangle(mirror ? new Index3i(t.a, t.c, t.b) : t) >= 0);
            var g = Run(m, v);
            foreach (int u in m.VertexIndices()) {
                ExactInterval d = Dist(m.GetVertex(v), m.GetVertex(u));
                Assert.True(g.Lower[u] <= d.Hi, $"vertex {u}: Lower {g.Lower[u]:R} above the chord {d.Hi:R}");
                Assert.True(g.Upper[u] >= d.Lo, $"vertex {u}: Upper {g.Upper[u]:R} below the chord {d.Lo:R}");
            }
        }

        // reviewed: an adversarial family around the finding above. Slivers of height 1e-6 to 1e-15 (or a few ulps) between
        // an edge and an obtuse face, with the source on the far side of the sliver; x lies beyond the edge ac (no fold)
        // and the straight segment from the source to x crosses ab and then ac inside both, so the planar chord is the
        // geodesic distance of x (cases near the ends are skipped) and an enclosure of it bounds Lower and Upper. The old
        // clip fails a share of the cases.
        [Fact]
        public void Slivers_NextToObtuseFaces_EncloseTheStraightDistance()
        {
            var rnd = new Random(7);
            int asserted = 0;
            for (int it = 0; it < 400; ++it) {
                bool mirror = (it & 1) == 1;
                Func<double, double> X = x => mirror ? 1 - x : x;
                double h = (it % 3) == 0 ? (1 + rnd.Next(16)) * Math.Pow(2, -52 - rnd.Next(4)) : Math.Pow(10, -6 - 9 * rnd.NextDouble());
                double cy = 0.002 + 0.02 * rnd.NextDouble(), cx = -0.1 - 0.6 * rnd.NextDouble();
                double xx = cx * (0.3 + 0.7 * rnd.NextDouble()), xy = cy * xx / cx * (0.3 + 0.65 * rnd.NextDouble());
                double vx = 0.02 + 0.9 * rnd.NextDouble();
                // the segment v -> x crosses the line through a and c at the parameter k of a -> c
                double dx = xx - vx, dy = xy + h, den = cx * dy - cy * dx;
                double k = (vx * dy - (-h) * dx) / den;
                if (!(k > 1e-6 && k < 1 - 1e-6)) continue;
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(X(0), 0, 0)), b = m.AppendVertex(new Vector3d(X(1), 0, 0));
                int c = m.AppendVertex(new Vector3d(X(cx), cy, 0)), v = m.AppendVertex(new Vector3d(X(vx), -h, 0));
                int x = m.AppendVertex(new Vector3d(X(xx), xy, 0));
                foreach (var t in new[] { new Index3i(a, v, b), new Index3i(a, b, c), new Index3i(a, c, x) })
                    Assert.True(m.AppendTriangle(mirror ? new Index3i(t.a, t.c, t.b) : t) >= 0);
                var g = new ExactMeshGeodesicDistance(m);
                if (g.Compute(new[] { v }) != ExactMeshGeodesicDistance.Result.Ok) continue;
                ++asserted;
                ExactInterval d = Dist(m.GetVertex(v), m.GetVertex(x));
                Assert.True(g.Lower[x] <= d.Hi, $"case {it} (h {h:R}): Lower {g.Lower[x]:R} above the straight distance {d.Hi:R}");
                Assert.True(g.Upper[x] >= d.Lo, $"case {it} (h {h:R}): Upper {g.Upper[x]:R} below the straight distance {d.Lo:R}");
                foreach (int u in m.VertexIndices())
                    Assert.True(g.Upper[u] >= Dist(m.GetVertex(v), m.GetVertex(u)).Lo, $"case {it}: vertex {u} Upper below the chord");
            }
            Assert.True(asserted > 150, $"only {asserted} of 400 cases asserted");
        }

        [Fact]
        public void Status_IsReset_WhenComputeThrows()
        {
            DMesh3 m = Grid(2, 5, (x, y) => 0);
            var g = Run(m, 12);
            Assert.Throws<InvalidOperationException>(() => g.Compute(Throwing()));
            Assert.Equal(ExactMeshGeodesicDistance.Result.NotComputed, g.Status);
            Assert.True(double.IsNaN(g.Lower[12]) && double.IsNaN(g.Upper[12]));
        }

        static IEnumerable<int> Throwing()
        {
            yield return 12;
            throw new InvalidOperationException("source enumeration fails");
        }

        [Fact]
        public void ForcedCompaction_OfDeadWindows_ChangesNothing()
        {
            // the compaction of dead windows is speed only; the test meshes never reach its threshold of 8 (terrain
            // 41^2: at most 7 on one side), so force it on every Add and compare bits, windows and merges
            foreach (var (m, s) in new[] { (Grid(10, 21, Terrain), 0), (Grid(5, 11, Terrain), 60) }) {
                var plain = Run(m, s);
                Assert.Equal(0, plain.Compactions);
                var forced = new ExactMeshGeodesicDistance(m) { ForceCompaction = true };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, forced.Compute(new[] { s }));
                Assert.True(forced.Compactions > 0);
                Assert.Equal(plain.Lower, forced.Lower); Assert.Equal(plain.Upper, forced.Upper);
                Assert.Equal(plain.Windows, forced.Windows); Assert.Equal(plain.Merges, forced.Merges);
                forced.Compute(new[] { s });
                Assert.True(forced.Compactions > 0); Assert.Equal(plain.Lower, forced.Lower);
            }
        }

        [Fact]
        public void AlignedRidge41_ReachesTheWindowLimit_WithNaNArrays()
        {
            // a limit must end with WindowLimit and NaN arrays, never with values that look valid. The exactly aligned 41 x 41
            // ridge needs about 98000 windows with the flat vertices emitting (S1; 286000 before #1058; A7' needs
            // about 32000 here, every vertex of this cylinder being an exactly flat straight fold), so the S1 path with a limit of 20000 ends it
            int n = 41; double h = 0.25, half = (n - 1) * h / 2;
            DMesh3 m = Grid(half, n, (x, y) => Ridge(x));
            var g = new ExactMeshGeodesicDistance(m) { MaxWindows = 20000, FlatVerticesEmit = true };
            Assert.Equal(ExactMeshGeodesicDistance.Result.WindowLimit, g.Compute(new[] { (n / 2) * n + 3 }));
            Assert.True(g.Lower.All(double.IsNaN) && g.Upper.All(double.IsNaN));
        }

        [Fact]
        public void Deterministic_RepeatedRuns_SameBits()
        {
            DMesh3 m = Grid(5, 11, (x, y) => Ridge(x * 0.5));
            var a = Run(m, 3); var b = Run(m, 3);
            Assert.Equal(a.Lower, b.Lower); Assert.Equal(a.Upper, b.Upper); Assert.Equal(a.Windows, b.Windows);
        }

        [Fact]
        public void Status_NoSource_NonManifold_Degenerate_WindowLimit_ArraysAreNaN()
        {
            DMesh3 m = Grid(3, 7, Terrain);
            var g = new ExactMeshGeodesicDistance(m);
            Assert.Equal(ExactMeshGeodesicDistance.Result.NoSource, g.Compute(new int[0]));
            Assert.True(g.Lower.All(double.IsNaN) && g.Upper.All(double.IsNaN));
            g.MaxWindows = 5;
            Assert.Equal(ExactMeshGeodesicDistance.Result.WindowLimit, g.Compute(new[] { 24 }));
            Assert.True(g.Lower.All(double.IsNaN) && g.Upper.All(double.IsNaN), "a window limit must not leave values that look valid");
            // a zero-area triangle
            var d = new DMesh3(); d.AppendVertex(Vector3d.Zero); d.AppendVertex(new Vector3d(1, 0, 0)); d.AppendVertex(new Vector3d(2, 0, 0)); d.AppendTriangle(0, 1, 2);
            var gd = new ExactMeshGeodesicDistance(d);
            Assert.Equal(ExactMeshGeodesicDistance.Result.DegenerateTriangles, gd.Compute(new[] { 0 }));
            Assert.True(gd.Lower.All(double.IsNaN));
            // a bowtie vertex
            var bt = new DMesh3();
            bt.AppendVertex(Vector3d.Zero); bt.AppendVertex(new Vector3d(1, 0, 0)); bt.AppendVertex(new Vector3d(0, 1, 0)); bt.AppendVertex(new Vector3d(-1, 0, 0)); bt.AppendVertex(new Vector3d(0, -1, 0));
            bt.AppendTriangle(0, 1, 2); bt.AppendTriangle(0, 3, 4);
            Assert.Equal(ExactMeshGeodesicDistance.Result.NonManifoldInput, new ExactMeshGeodesicDistance(bt).Compute(new[] { 1 }));
        }

        [Fact]
        public void UnreferencedVertex_IsUnreachable_AndTheRestIsComputed()
        {
            // review: a vertex without triangles made the classification throw
            DMesh3 m = Grid(2, 5, (x, y) => 0);
            int lone = m.AppendVertex(new Vector3d(7, 7, 0));
            var g = new ExactMeshGeodesicDistance(m);
            Assert.Equal(ExactMeshGeodesicDistance.Result.NotComputed, g.Status);
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { 12 }));
            Assert.True(double.IsNaN(g.Lower[lone]) && double.IsNaN(g.Upper[lone]));
            foreach (int v in m.VertexIndices()) {
                if (v == lone) continue;
                ExactInterval d = Dist(m.GetVertex(v), m.GetVertex(12));
                Assert.True(g.Lower[v] <= d.Hi && g.Upper[v] >= d.Lo && g.Upper[v] - g.Lower[v] <= 0.08 * (1 + d.Hi), $"vertex {v}");
            }
            Assert.Equal(0, g.Lower[12]);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Plane_UnderSimilarities_Merges_AndExactScalesGiveTheSameBits(string name)
        {
            // review: the merge thresholds once had absolute terms (1 + |c|), so a 2^k scaling changed which windows merged
            Similarity sim = Similarity.ByName(name);
            DMesh3 m0 = Grid(4, 9, (x, y) => 0);
            int src = 4 * 9 + 4;
            var g0 = Run(m0, src);
            var g = Run(Invariance.Transformed(m0, sim), src);
            Assert.True(g0.Merges > 0 && g.Merges > 0, "the plane exercises the merging (A6)");
            foreach (int v in m0.VertexIndices()) {
                if (sim.IsExact) {
                    Assert.Equal(g0.Lower[v] * sim.Scale, g.Lower[v]);
                    Assert.Equal(g0.Upper[v] * sim.Scale, g.Upper[v]);
                } else {
                    double res = sim.Resolution(8) * 1e3;
                    Assert.True(g.Lower[v] / sim.Scale <= g0.Upper[v] + res && g0.Lower[v] <= g.Upper[v] / sim.Scale + res, $"{name}: vertex {v}");
                }
            }
            if (sim.IsExact) { Assert.Equal(g0.Windows, g.Windows); Assert.Equal(g0.Merges, g.Merges); }
        }

        [Theory]
        [InlineData(-40)]
        [InlineData(40)]
        public void Plane_FarPowerOfTwoScales_GiveTheSameBits(int k)
        {
            // the scales of Similarity.All stay within 2^10; absolute terms in a threshold (review: 1 + |c| in A6) show far
            // from 1. The scaled mesh is exact (powers of two), so every decision and every bit must scale with it
            DMesh3 m0 = Grid(4, 9, (x, y) => 0);
            double f = k > 0 ? (double)(1L << 40) : 1.0 / (1L << 40);
            var m = new DMesh3(m0); foreach (int v in m.VertexIndices()) m.SetVertex(v, m0.GetVertex(v) * f);
            var g0 = Run(m0, 40); var g = Run(m, 40);
            Assert.True(g0.Merges > 0);
            Assert.Equal(g0.Merges, g.Merges); Assert.Equal(g0.Windows, g.Windows);
            foreach (int v in m0.VertexIndices()) { Assert.Equal(g0.Lower[v] * f, g.Lower[v]); Assert.Equal(g0.Upper[v] * f, g.Upper[v]); }
        }

        // ------------------------------------------------------------------ the bounds of the steps, against exact references

        static ExactDyadic D(double x) => ExactDyadic.Of(x);

        // |(px, py) - (cx, cy)|^2 <= r^2, exactly
        static bool InDisk(double px, double py, double cx, double cy, double r)
        {
            ExactDyadic dx = D(px) - D(cx), dy = D(py) - D(cy);
            return ExactDyadic.Compare(dx * dx + dy * dy, D(r) * D(r)) <= 0;
        }

        static IEnumerable<ExactMeshGeodesicDistance.P2> AdversarialBoxes(Random rnd, double scale)
        {
            // narrow, wide, very unequal in x and y, a point, and the half widths far below the coordinates
            double[] widths = { 0, 1e-16, 1e-9, 1e-4, 3e-3 };
            for (int k = 0; k < 40; ++k) {
                double x = (rnd.NextDouble() * 2 - 1) * scale, y = (rnd.NextDouble() * 2 - 1) * scale;
                double hx = widths[rnd.Next(widths.Length)] * scale, hy = widths[rnd.Next(widths.Length)] * scale;
                yield return new ExactMeshGeodesicDistance.P2(new ExactInterval(x - hx, x + hx), new ExactInterval(y - hy, y + hy));
            }
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-150)]      // squares of the half widths underflow (review: hx*hx + hy*hy lost them)
        [InlineData(1e-300)]      // the half widths are subnormal
        [InlineData(1e150)]
        public void DiskOfBox_ContainsEveryCorner(double scale)
        {
            var rnd = new Random(11);
            foreach (var box in AdversarialBoxes(rnd, scale)) {
                double r = ExactMeshGeodesicDistance.DiskOfBox(box, out double cx, out double cy);
                foreach (double x in new[] { box.X.Lo, box.X.Hi })
                    foreach (double y in new[] { box.Y.Lo, box.Y.Hi })
                        Assert.True(InDisk(x, y, cx, cy, r), $"corner ({x:R}, {y:R}) outside the disk ({cx:R}, {cy:R}, {r:R})");
            }
        }

        // the image of c under the rigid map that takes P to the origin and Q onto the +x axis, compared with the disk
        // (cx, cy, r) exactly: with u = c - P, d = Q - P, A = u . d, B = d x u, N = |d|^2, the image is (A, B) / sqrt(N),
        // and |image - C|^2 <= r^2 is A^2 + B^2 + N (|C|^2 - r^2) <= 2 sqrt(N) (A cx + B cy), decided without roots
        static bool ImageInDisk(double cxw, double cyw, double Px, double Py, double Qx, double Qy, double cx, double cy, double r, bool reflect)
        {
            ExactDyadic ux = D(cxw) - D(Px), uy = D(cyw) - D(Py), dx = D(Qx) - D(Px), dy = D(Qy) - D(Py);
            ExactDyadic A = ux * dx + uy * dy, B = dx * uy - dy * ux, N = dx * dx + dy * dy;
            if (reflect) B = -B;
            ExactDyadic K = A * A + B * B + N * (D(cx) * D(cx) + D(cy) * D(cy) - D(r) * D(r));
            ExactDyadic M = A * D(cx) + B * D(cy);
            ExactDyadic four = D(4);
            if (M.Sign >= 0) return K.Sign <= 0 || ExactDyadic.Compare(K * K, four * N * M * M) <= 0;
            return K.Sign <= 0 && ExactDyadic.Compare(K * K, four * N * M * M) >= 0;
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-150)]
        [InlineData(1e-154)]      // the squares of the coordinates are subnormal, those of the half widths underflow
        [InlineData(1e-300)]
        [InlineData(1e150)]
        [InlineData(1e300)]       // the squares overflow
        public void TransformDisk_ContainsTheImageOfEveryPoint_ForEveryEdgeInTheBoxes(double scale)
        {
            var rnd = new Random(12);
            var boxes = AdversarialBoxes(rnd, scale).ToArray();
            int checkedCases = 0;
            for (int k = 0; k + 2 < boxes.Length; k += 3) {
                var PA = boxes[k]; var PB = boxes[k + 1]; var C = boxes[k + 2];
                double wr = rnd.Next(3) == 0 ? 0 : (rnd.NextDouble() * 1e-3 + 1e-12) * scale;
                double wcx = 0.5 * C.X.Lo + 0.5 * C.X.Hi, wcy = 0.5 * C.Y.Lo + 0.5 * C.Y.Hi;
                if (!ExactMeshGeodesicDistance.TransformDisk(wcx, wcy, wr, PA, PB, out double cx, out double cy, out double r)) continue;
                Assert.True(cy <= 0);
                // true edge ends: the corners and the centres of the boxes; points: the disk's centre and points on a smaller circle
                var ends = new List<(double, double)>();
                foreach (var b in new[] { PA, PB }) {
                    var pts = new List<(double, double)> { (0.5 * b.X.Lo + 0.5 * b.X.Hi, 0.5 * b.Y.Lo + 0.5 * b.Y.Hi) };
                    foreach (double x in new[] { b.X.Lo, b.X.Hi }) foreach (double y in new[] { b.Y.Lo, b.Y.Hi }) pts.Add((x, y));
                    ends.Add(pts[rnd.Next(pts.Count)]); ends.Add(pts[0]); ends.Add(pts[1 + rnd.Next(4)]);
                }
                for (int t = 0; t < 8; ++t) {
                    double a = rnd.NextDouble() * 2 * Math.PI, rr = wr * 0.999;
                    double px = t == 0 ? wcx : wcx + rr * Math.Cos(a), py = t == 0 ? wcy : wcy + rr * Math.Sin(a);
                    if (!InDisk(px, py, wcx, wcy, wr)) continue;
                    for (int i = 0; i < 3; ++i) {
                        var (Px, Py) = ends[i]; var (Qx, Qy) = ends[3 + i];
                        Assert.True(ImageInDisk(px, py, Px, Py, Qx, Qy, cx, cy, r, false) || ImageInDisk(px, py, Px, Py, Qx, Qy, cx, cy, r, true),
                            $"scale {scale}: the image of ({px:R}, {py:R}) leaves the disk ({cx:R}, {cy:R}, {r:R})");
                        ++checkedCases;
                    }
                }
            }
            Assert.True(checkedCases > 50, $"scale {scale}: only {checkedCases} cases");
        }

        [Fact]
        public void Hypot_IsAccurate_AtEveryScale()
        {
            var rnd = new Random(13);
            foreach (double scale in new[] { 1.0, 1e-154, 1e-300, 1e-320, 1e300, double.MaxValue / 4 })
                for (int k = 0; k < 200; ++k) {
                    double x = (rnd.NextDouble() * 2 - 1) * scale, y = (rnd.NextDouble() * 2 - 1) * scale * (k % 3 == 0 ? 1e-9 : 1);
                    double h = ExactMeshGeodesicDistance.Hypot(x, y);
                    // exactly: (h (1 - 4e-16))^2 <= x^2 + y^2 <= (h (1 + 4e-16))^2, or within half the smallest spacing
                    ExactDyadic s2 = D(x) * D(x) + D(y) * D(y), tol = D(double.Epsilon);
                    ExactDyadic lo = D(h) - D(h) * D(4e-16) - tol, hi = D(h) + D(h) * D(4e-16) + tol;
                    Assert.True((lo.Sign <= 0 || ExactDyadic.Compare(lo * lo, s2) <= 0) && ExactDyadic.Compare(hi * hi, s2) >= 0, $"hypot({x:R}, {y:R}) = {h:R}");
                }
            Assert.Equal(0, ExactMeshGeodesicDistance.Hypot(0, 0));
            Assert.Equal(5, ExactMeshGeodesicDistance.Hypot(-3, 4));
        }

        [Fact]
        public void CornerAngle_EnclosesKnownAngles_AndTheHardAtan2Cases()
        {
            Vector3d O = Vector3d.Zero, X = new Vector3d(1, 0, 0);
            void Contains(ExactInterval a, double below, double above, string what)
            {
                Assert.True(a.Lo <= below && a.Hi >= above, $"{what}: [{a.Lo:R}, {a.Hi:R}]");
                Assert.True(a.Hi - a.Lo <= 64 * (ExactInterval.Up(Math.Max(Math.Abs(a.Hi), double.Epsilon)) - Math.Abs(a.Hi)) + 1e-300, $"{what}: tight, [{a.Lo:R}, {a.Hi:R}], {(a.Hi - a.Lo) / (ExactInterval.Up(Math.Abs(a.Hi)) - Math.Abs(a.Hi))} spacings");
            }
            // Math.PI is below pi: pi/4 and pi/2 lie in (Math.PI/4, Up(Math.PI/4)) and the same for pi/2 (exact scalings)
            Contains(ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(0, 1, 0)), Math.PI / 2, ExactInterval.Up(Math.PI / 2), "pi/2");
            Contains(ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(1, 1, 0)), Math.PI / 4, ExactInterval.Up(Math.PI / 4), "pi/4");
            // 3 pi/4 lies within a spacing of the rounded 0.75 Math.PI
            double t = 0.75 * Math.PI;
            Contains(ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(-1, 1, 0)), ExactInterval.Down(t), ExactInterval.Up(t), "3pi/4");
            // skew in 3D: the angle between (1, 1, 0) and (0, 1, 1) is pi/3
            Contains(ExactMeshGeodesicDistance.CornerAngle(O, new Vector3d(1, 1, 0), new Vector3d(0, 1, 1)), ExactInterval.Down(Math.PI / 3), ExactInterval.Up(Math.PI / 3), "pi/3");
            // nearly straight: pi - 1e-17 lies above Math.PI (which is pi - 1.2e-16)
            Contains(ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(-1, 1e-17, 0)), Math.PI, ExactInterval.Up(Math.PI), "pi - 1e-17");
            // a tiny angle: atan(1e-150) lies just below 1e-150
            Contains(ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(1, 1e-150, 0)), ExactInterval.Down(1e-150), 1e-150, "1e-150");
            // smaller, the square of the cross product underflows: no certain lower end above 0, so the enclosure may be the
            // whole [0, 2 pi], but it must still contain the angle
            ExactInterval tiny = ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(1, 1e-200, 0));
            Assert.True(tiny.Lo <= ExactInterval.Down(1e-200) && tiny.Hi >= 1e-200);
            // a corner whose sides overlap (zero cross product): no angle is certain, the whole [0, 2 pi]
            ExactInterval z = ExactMeshGeodesicDistance.CornerAngle(O, X, new Vector3d(2, 0, 0));
            Assert.True(z.Lo <= 0 && z.Hi >= 2 * Math.PI);
        }

        // the fourth powers of the sides overflowed from 2^256 on and underflowed from 2^-256 on: the angle was then the whole [0, 2 pi]
        [Fact]
        public void CornerAngle_IsTheSameAtEveryScale()
        {
            var r = new Random(4);
            for (int i = 0; i < 200; ++i) {
                Vector3d Any() => new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, ExactPoint3.ScaleB(r.NextDouble() - 0.5, -r.Next(60)));
                Vector3d p = Any(), u = Any(), w = Any();
                ExactInterval one = ExactMeshGeodesicDistance.CornerAngle(p, p + u, p + w), apart = ExactMeshGeodesicDistance.CornerAngle(Vector3d.Zero, u, w);
                Assert.True(one.Lo > 0 && one.Hi - one.Lo < 1e-12);
                foreach (int k in new[] { -900, -300, -10, 10, 300, 900 }) {
                    ExactInterval at = ExactMeshGeodesicDistance.CornerAngle(Times(p, k), Times(p + u, k), Times(p + w, k));
                    Assert.Equal((one.Lo, one.Hi), (at.Lo, at.Hi));
                    // (one side long, the other one short)
                    at = ExactMeshGeodesicDistance.CornerAngle(Vector3d.Zero, Times(u, k), Times(w, -k));
                    Assert.Equal((apart.Lo, apart.Hi), (at.Lo, at.Hi));
                }
            }
            // the largest component decides, whichever it is: the others are 0 or lost beside it
            foreach (int k in new[] { -300, 0, 300 }) {
                double far = ExactPoint3.ScaleB(1, k), near = ExactPoint3.ScaleB(1, k - 400);
                foreach (double x in new[] { 0, near }) foreach (var (a, b) in new[] { (new Vector3d(x, far, 0), new Vector3d(x, 0, far)), (new Vector3d(0, x, far), new Vector3d(far, x, 0)), (new Vector3d(far, 0, x), new Vector3d(0, far, x)) }) {
                    ExactInterval right = ExactMeshGeodesicDistance.CornerAngle(Vector3d.Zero, a, b);
                    Assert.InRange(right.Lo, 1.57079632679, Math.PI / 2); Assert.InRange(right.Hi, ExactInterval.Up(Math.PI / 2), 1.5707963268);
                }
            }
            // an end that becomes subnormal is rounded outward: 1.5 and 1.25 smallest steps lie in [1, 2] of them
            ExactInterval lost = ExactMeshGeodesicDistance.Scaled(ExactInterval.Of(ExactPoint3.ScaleB(3, -1000)), -75), below = ExactMeshGeodesicDistance.Scaled(ExactInterval.Of(ExactPoint3.ScaleB(-5, -1000)), -76), above = ExactMeshGeodesicDistance.Scaled(ExactInterval.Of(ExactPoint3.ScaleB(5, -1000)), -76);
            Assert.True(lost.Lo <= double.Epsilon && lost.Hi >= 2 * double.Epsilon);
            Assert.True(below.Lo <= -2 * double.Epsilon && below.Hi >= -double.Epsilon && above.Hi >= 2 * double.Epsilon);
            // 2^-1022 less half a step is rounded up to 2^-1022, a normal number
            double under = ExactInterval.Down(1), least = ExactPoint3.ScaleB(1, -1022);
            Assert.True(ExactMeshGeodesicDistance.Scaled(ExactInterval.Of(under), -1022).Lo < least && ExactMeshGeodesicDistance.Scaled(ExactInterval.Of(-under), -1022).Hi > -least);
        }

        static Vector3d Times(Vector3d v, int k) => new Vector3d(ExactPoint3.ScaleB(v.x, k), ExactPoint3.ScaleB(v.y, k), ExactPoint3.ScaleB(v.z, k));

        // a dome so flat that its angle sums are within 1e-6 of 2 pi: the interval sum decides, not the double one. The vertices are certainly convex at every scale
        [Theory]
        [InlineData(-900)]
        [InlineData(-300)]
        [InlineData(300)]
        [InlineData(900)]
        public void FlatDome_HasTheSameVerticesAndDistancesAtEveryScale(int k)
        {
            var m = new DMesh3(); int n = 9; var r = new Random(7);
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { double x = i - 4 + 0.3 * r.NextDouble(), y = j - 4 + 0.3 * r.NextDouble(); m.AppendVertex(new Vector3d(x, y, -1e-4 * (x * x + y * y))); }
            for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) { int a = j * n + i; m.AppendTriangle(a, a + 1, a + n + 1); m.AppendTriangle(a, a + n + 1, a + n); }
            var scaled = new DMesh3(m); foreach (int v in m.VertexIndices()) scaled.SetVertex(v, Times(m.GetVertex(v), k));
            int[] kinds = m.VertexIndices().Select(v => Kind(m, v)).ToArray();
            Assert.True(kinds.Count(x => x == 0) > 40);
            Assert.Equal(kinds, m.VertexIndices().Select(v => Kind(scaled, v)).ToArray());
            var one = new PolyhedralGeodesicDistance(m); var other = new PolyhedralGeodesicDistance(scaled);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, one.Compute(new[] { 12 })); Assert.Equal(PolyhedralGeodesicStatus.Ok, other.Compute(new[] { 12 }));
            Assert.Equal(one.Windows, other.Windows);
            Assert.Equal(one.MaxErrorBound, ExactPoint3.ScaleB(other.MaxErrorBound, -k));
            Assert.Equal(one.Distance, other.Distance.Select(d => ExactPoint3.ScaleB(d, -k)).ToArray());
        }

        // ------------------------------------------------------------------ the width of the enclosure per surface class (#1058)

        // domes -k (x^2 + y^2) and saddles k (x^2 - y^2) over [-1, 1]^2, k from exactly flat to curved. On the nearly flat
        // ones (k up to about 1e-5: the interior vertices of a dome are certainly convex and never emit) A6 merged the two
        // halves of a fan split at a vertex when their rays met again and kept only one inner interval; Upper fell back to
        // edge paths, up to 8.2% above the distance (benchmarks/GeodesicOracleBenchmark). Now the enclosure is as narrow as
        // Lower's re-emission margins (1e-9 per emission, A5) on every surface of the family.
        const double FamilyWidth = 1e-7;       // measured at most 2e-8 (21 x 21 and 41 x 41)

        static DMesh3 Family(string kind, double k, int n)
            => Grid(-1, -1, 1, 1, n, n, kind == "dome" ? (x, y) => -k * (x * x + y * y) : (x, y) => k * (x * x - y * y));

        static int FamilySource(string at, int n) => at == "centre" ? (n / 2) * n + n / 2 : at == "corner" ? 0 : n / 2;

        static void AssertNarrow(DMesh3 m, ExactMeshGeodesicDistance g, int src, double width, double slack, string what)
        {
            Vector3d s = m.GetVertex(src);
            double[] dij = EdgeDijkstra(m, src);
            foreach (int v in m.VertexIndices()) {
                // a real surface path is at least the 3D distance, and an edge path is a real path
                Assert.True(g.Lower[v] >= Dist(s, m.GetVertex(v)).Lo * (1 - 1e-8) - slack, $"{what}: vertex {v}: Lower below the 3D distance");
                Assert.True(g.Upper[v] <= dij[v] * (1 + 1e-12) + slack, $"{what}: vertex {v}: Upper above an edge path");
                // and Upper is sound: never below the 3D distance (no relative tolerance; certified for every member)
                Assert.True(g.Upper[v] >= Dist(s, m.GetVertex(v)).Lo - slack, $"{what}: vertex {v}: Upper below the 3D distance");
                Assert.True(g.Upper[v] - g.Lower[v] <= width * g.Lower[v] + slack,
                    $"{what}: vertex {v}: (Upper - Lower) / Lower = {(g.Upper[v] - g.Lower[v]) / g.Lower[v]:E2}");
            }
        }

        [Theory]
        [InlineData("dome", 0.0, "centre")]
        [InlineData("dome", 1e-8, "edge")]
        [InlineData("dome", 1e-6, "centre")]       // the case of #1058: 8.2% before
        [InlineData("dome", 1e-6, "corner")]
        [InlineData("dome", 1e-6, "edge")]
        [InlineData("dome", 1e-5, "corner")]       // 1.6% before
        [InlineData("dome", 1e-2, "corner")]
        [InlineData("dome", 0.3, "edge")]
        [InlineData("saddle", 1e-6, "centre")]     // 8.0% before
        [InlineData("saddle", 1e-6, "corner")]
        [InlineData("saddle", 1e-5, "corner")]
        [InlineData("saddle", 0.3, "centre")]
        public void Family_UpperIsTight_OnFlatNearlyFlatAndCurvedSurfaces(string kind, double k, string at)
        {
            int n = 21;
            DMesh3 m = Family(kind, k, n);
            int src = FamilySource(at, n);
            var g = Run(m, src);
            AssertNarrow(m, g, src, FamilyWidth, 0, $"{kind} {k} {at}");
            // the exactly flat member: the distance is Euclidean, enclosed with no slack
            if (k == 0) AssertEncloses(m, g, v => Dist(m.GetVertex(v), m.GetVertex(src)), FamilyWidth);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void NearlyFlatDome_UnderSimilarities_TightAndExactScalesGiveTheSameBits(string name)
        {
            Similarity sim = Similarity.ByName(name);
            int n = 11;
            DMesh3 m0 = Family("dome", 1e-6, n);
            int src = FamilySource("corner", n);
            var g0 = Run(m0, src);
            DMesh3 m = Invariance.Transformed(m0, sim);
            var g = Run(m, src);
            if (sim.IsExact) {
                foreach (int v in m0.VertexIndices()) {
                    Assert.Equal(g0.Lower[v] * sim.Scale, g.Lower[v]);
                    Assert.Equal(g0.Upper[v] * sim.Scale, g.Upper[v]);
                }
                Assert.Equal(g0.Windows, g.Windows); Assert.Equal(g0.Merges, g.Merges);
            }
            // every frame, the far ones included (their rounding makes another, nearly flat surface): still tight
            AssertNarrow(m, g, src, FamilyWidth, sim.Scale * sim.Resolution(2) * 1e3, name);
            // reuse: a second Compute on the same instance gives the same bits
            double[] lo = (double[])g.Lower.Clone(), up = (double[])g.Upper.Clone(); long w = g.Windows;
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { src }));
            Assert.Equal(lo, g.Lower); Assert.Equal(up, g.Upper); Assert.Equal(w, g.Windows);
        }

        // ------------------------------------------------------------------ the edge path pass and the pruning (gate 3.0 shard geodesic-1)

        // a shallow convex dome: its interior vertices are certainly convex, so they never emit; those away from the
        // boundary get their upper bounds only from windows (the others also from their boundary neighbours' Emit), whose widening leaves some of them above an edge path through a neighbour (the shortest path
        // passes close to a convex vertex). The edge path pass after the propagation must lower them: then Upper is exactly a
        // fixpoint of the edge paths, Upper(u) <= (Upper(v) + |uv|).Hi in the library's own interval arithmetic, on every edge.
        [Theory]
        [InlineData(1e-4, 24)]      // the centre: about 16 vertices lowered by the edge path pass, chains of two included
        [InlineData(1e-6, 0)]       // a corner: about 9
        public void ShallowDome_UpperIsExactlyAFixpointOfTheEdgePaths(double eps, int src)
        {
            DMesh3 m = Grid(-1, -1, 1, 1, 7, 7, (x, y) => -eps * (x * x + y * y));
            Assert.Equal(0, Kind(m, 3 * 7 + 3));        // the pass matters only next to convex vertices, which never emit
            var g = Run(m, src);
            Vector3d s = m.GetVertex(src);
            double[] dij = EdgeDijkstra(m, src);
            foreach (int v in m.VertexIndices()) {
                // convex: the 3D distance is a lower bound of the geodesic one, an edge path an upper bound
                Assert.True(g.Lower[v] <= dij[v] * (1 + 1e-12), $"vertex {v}: Lower above an edge path");
                Assert.True(g.Upper[v] >= Dist(s, m.GetVertex(v)).Lo, $"vertex {v}: Upper below the 3D distance");
                Assert.True(g.Upper[v] <= dij[v] * (1 + 1e-12), $"vertex {v}: Upper above an edge path");
                // (a pseudo-source re-emits 1e-9 below its lower bound, Emit)
                Assert.True(g.Lower[v] >= Dist(s, m.GetVertex(v)).Lo * (1 - 1e-8), $"vertex {v}: Lower {g.Lower[v]:R} below the 3D distance");
            }
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                ExactInterval l = Dist(m.GetVertex(ev.a), m.GetVertex(ev.b));
                Assert.True(g.Upper[ev.a] <= (I(g.Upper[ev.b]) + l).Hi, $"edge {e}: Upper[{ev.a}] = {g.Upper[ev.a]:R} above the path through {ev.b}");
                Assert.True(g.Upper[ev.b] <= (I(g.Upper[ev.a]) + l).Hi, $"edge {e}: Upper[{ev.b}] = {g.Upper[ev.b]:R} above the path through {ev.a}");
            }
        }

        // Dominated (A4) through reflection (Window is private): the parts of [l, r] where window a is certainly worse than
        // window b, found by bisection to the given depth. Two point origins at height -1 below x = 0 and x = 4, sigma 0:
        // a is worse exactly on (2, 4]. A piece [l, r] is dominated iff l > 2; depth 6 halves [0, 4] six times (pieces of 1/16): the pieces from 2.0625 on.
        static List<(double l, double r)> Dominated(double ax, double bx, double l, double r, int depth)
        {
            var g = new ExactMeshGeodesicDistance(new DMesh3());
            Type wt = typeof(ExactMeshGeodesicDistance).GetNestedType("Window", System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(wt);
            object a = Activator.CreateInstance(wt, true), b = Activator.CreateInstance(wt, true);
            var point = new Func<double, ExactMeshGeodesicDistance.P2>(x => new ExactMeshGeodesicDistance.P2(I(x), I(-1)));
            var rem = new List<(double l, double r)>();
            System.Reflection.MethodInfo dom = typeof(ExactMeshGeodesicDistance).GetMethod("Dominated",
                System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            Assert.NotNull(dom);
            dom.Invoke(g, new object[] { a, point(ax), b, point(bx), l, r, depth, rem });
            return rem;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Dominated_FindsTheDominatedPieces_ByBisection(bool mirror)
        {
            // mirror: a at 4, b at 0, a worse on [0, 2)
            double ax = mirror ? 4 : 0, bx = mirror ? 0 : 4;
            var rem = Dominated(ax, bx, 0, 4, 6);
            foreach (var (l, r) in rem) {
                Assert.True(0 <= l && l < r && r <= 4, $"piece [{l}, {r}] outside [0, 4]");
                // certainly worse: the piece lies on a's far side of the bisector x = 2
                Assert.True(mirror ? r <= 2 : l >= 2, $"piece [{l}, {r}] not dominated");
            }
            // the pieces cover exactly [2.0625, 4] (or [0, 1.9375]): every half was searched, to the last level
            double covered = 0; foreach (var (l, r) in rem) covered += r - l;
            for (double x = 2.0625; x <= 4; x += 1.0 / 64) {
                double t = mirror ? 4 - x : x;
                Assert.True(rem.Exists(p => p.l <= t && t <= p.r), $"{t} not covered (pieces {string.Join(", ", rem)})");
            }
            Assert.Equal(1.9375, covered);
            // depth 0: only the whole interval, which is not dominated
            Assert.Empty(Dominated(ax, bx, 0, 4, 0));
            // the whole interval dominated: one piece at once
            Assert.Equal(new[] { (2.5, 4.0) }, Dominated(0, 4, 2.5, 4, 0).ToArray());
        }

        static List<(double l, double r)> DominatedWithCalls(
            double ax, double ay, double sigA, double bx, double by, double sigB, double l, double r, int depth, out long calls,
            double? sigAHi = null, double? sigBHi = null)
        {
            var g = new ExactMeshGeodesicDistance(new DMesh3());
            Type wt = typeof(ExactMeshGeodesicDistance).GetNestedType("Window", System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(wt);
            object a = Activator.CreateInstance(wt, true), b = Activator.CreateInstance(wt, true);
            wt.GetField("SigLo").SetValue(a, sigA); wt.GetField("SigHi").SetValue(a, sigAHi ?? sigA);
            wt.GetField("SigLo").SetValue(b, sigB); wt.GetField("SigHi").SetValue(b, sigBHi ?? sigB);
            var sa = new ExactMeshGeodesicDistance.P2(I(ax), I(ay));
            var sb = new ExactMeshGeodesicDistance.P2(I(bx), I(by));
            var rem = new List<(double l, double r)>();
            System.Reflection.MethodInfo dom = typeof(ExactMeshGeodesicDistance).GetMethod("Dominated",
                System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            Assert.NotNull(dom);
            dom.Invoke(g, new object[] { a, sa, b, sb, l, r, depth, rem });
            calls = g.DominatedCalls;
            return rem;
        }

        [Fact]
        public void Slope_EnclosesExactDerivativeAndEdgeCases()
        {
            // Kinks & axis-aligned boundaries: u == 0 (via l = double.Epsilon so Down(l - 0) == 0), v == 0, both 0
            ExactInterval sZeroPosV = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(-2)), double.Epsilon, -double.Epsilon);
            Assert.Equal(0.0, sZeroPosV.Lo); Assert.Equal(0.0, sZeroPosV.Hi);
            ExactInterval sZeroAtSame = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(1), I(-2)), 1, 1);
            Assert.True(sZeroAtSame.Lo <= 0.0 && sZeroAtSame.Hi >= 0.0 && sZeroAtSame.Hi - sZeroAtSame.Lo < 1e-300);
            ExactInterval sKink = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(0)), double.Epsilon, -double.Epsilon);
            Assert.Equal(-1.0, sKink.Lo); Assert.Equal(1.0, sKink.Hi);
            ExactInterval sPosZeroV = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(0)), 1, 2);
            Assert.Equal(1.0, sPosZeroV.Lo); Assert.Equal(1.0, sPosZeroV.Hi);
            ExactInterval sNegZeroV = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(3), I(0)), 1, 2);
            Assert.Equal(-1.0, sNegZeroV.Lo); Assert.Equal(-1.0, sNegZeroV.Hi);

            // Clamping at [-1, 1] when |u| >> v
            ExactInterval sClampHi = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(-1e-10)), 1e6, 2e6);
            Assert.True(sClampHi.Lo >= -1.0 && sClampHi.Hi <= 1.0 && sClampHi.Hi == 1.0);
            ExactInterval sClampLo = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(-1e-10)), -2e6, -1e6);
            Assert.True(sClampLo.Lo >= -1.0 && sClampLo.Hi <= 1.0 && sClampLo.Lo == -1.0);

            // Underflow, overflow, and NaN remain sound enclosures within [-1, 1]
            ExactInterval sUf = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(-1e-200)), 1e-200, 2e-200);
            Assert.Equal(-1.0, sUf.Lo); Assert.Equal(1.0, sUf.Hi);
            ExactInterval sOf = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(0), I(-1e200)), 1e200, 2e200);
            Assert.True(sOf.Lo >= -1.0 && sOf.Lo <= 1.0 / Math.Sqrt(2.0) && sOf.Hi >= 2.0 / Math.Sqrt(5.0) && sOf.Hi <= 1.0);
            ExactInterval sNan = ExactMeshGeodesicDistance.Slope(new ExactMeshGeodesicDistance.P2(I(double.NaN), I(-1)), 0, 1);
            Assert.Equal(-1.0, sNan.Lo); Assert.Equal(1.0, sNan.Hi);

            // Monotonicity in v for all 4 sign combinations (uLo > 0, uLo < 0, uHi < 0, uHi > 0) and tightness
            var boxPos = new ExactMeshGeodesicDistance.P2(new ExactInterval(0, 0), new ExactInterval(-2, -1));
            ExactInterval sp = ExactMeshGeodesicDistance.Slope(boxPos, 1, 2);
            Assert.True(sp.Lo > 0.44 && sp.Lo <= 1.0 / Math.Sqrt(5.0) && sp.Hi >= 2.0 / Math.Sqrt(5.0) && sp.Hi < 0.90);
            var boxNeg = new ExactMeshGeodesicDistance.P2(new ExactInterval(3, 3), new ExactInterval(-2, -1));
            ExactInterval sn = ExactMeshGeodesicDistance.Slope(boxNeg, 1, 2);
            Assert.True(sn.Lo > -0.90 && sn.Lo <= -2.0 / Math.Sqrt(5.0) && sn.Hi >= -1.0 / Math.Sqrt(5.0) && sn.Hi < -0.44);

            // Boundary uLo == 0 and uHi == 0 when vLo == 0 < vHi must select vLo == 0 (subdifferential reaches +-1)
            var boxTouchY0 = new ExactMeshGeodesicDistance.P2(I(0), new ExactInterval(-2, 0));
            ExactInterval sTouchLo = ExactMeshGeodesicDistance.Slope(boxTouchY0, double.Epsilon, 1);
            Assert.Equal(-1.0, sTouchLo.Lo);
            ExactInterval sTouchHi = ExactMeshGeodesicDistance.Slope(boxTouchY0, -1, -double.Epsilon);
            Assert.Equal(1.0, sTouchHi.Hi);

            // Random box & sample soundness
            var rnd = new Random(1652);
            for (int it = 0; it < 200; ++it) {
                double x0 = rnd.NextDouble() * 4 - 2, rx = rnd.NextDouble() * 0.2;
                double y0 = -rnd.NextDouble() * 2, ry = rnd.NextDouble() * 0.2;
                var box = new ExactMeshGeodesicDistance.P2(new ExactInterval(x0 - rx, x0 + rx), new ExactInterval(y0 - ry, Math.Min(0, y0 + ry)));
                double l = rnd.NextDouble() * 4 - 2, r = l + 0.01 + rnd.NextDouble() * 2;
                ExactInterval sl = ExactMeshGeodesicDistance.Slope(box, l, r);
                Assert.True(sl.Lo >= -1.0 && sl.Hi <= 1.0 && sl.Lo <= sl.Hi);
                for (int k = 0; k < 20; ++k) {
                    double x = box.X.Lo + rnd.NextDouble() * (box.X.Hi - box.X.Lo);
                    double y = box.Y.Lo + rnd.NextDouble() * (box.Y.Hi - box.Y.Lo);
                    double t = l + rnd.NextDouble() * (r - l);
                    double h = Math.Sqrt((t - x) * (t - x) + y * y);
                    if (h == 0) continue;
                    double d = (t - x) / h;
                    Assert.True(sl.Lo <= d + 1e-15 && d - 1e-15 <= sl.Hi, $"it={it}: d={d:R} outside [{sl.Lo:R}, {sl.Hi:R}]");
                }
            }
        }

        [Fact]
        public void Dominated_MonotoneAndMeanValue_SoundAndPrunesCalls()
        {
            // 1) Direct early-out (fa.Hi <= fb.Lo) with wide non-monotone dg (so MV alone would recurse): 1 call, empty result
            Assert.Empty(DominatedWithCalls(0, -0.5, 0, 0, -2.0, 0.07, -2, 2, 6, out long cEarly));
            Assert.Equal(1, cEarly);

            // 2) Monotone increasing (dg.Lo >= 0): a at (0,-0.2) has slope in [0.98, 0.998] on [1,3]; b at (0,-4) has slope in [0.24, 0.60]
            //  2a) All dominated via g(l) > 0 while direct interval check fa.Lo (4.52) <= fb.Hi (5.0) fails (1 call)
            var mIncAll = DominatedWithCalls(0, -0.2, 3.5, 0, -4.0, 0, 1, 3, 6, out long cIncAll);
            Assert.Equal(new[] { (1.0, 3.0) }, mIncAll.ToArray());
            Assert.Equal(1, cIncAll);
            //  2b) None dominated via g(r) <= 0 while direct early-out fa.Hi (4.51) > fb.Lo (4.12) fails (1 call)
            Assert.Empty(DominatedWithCalls(0, -0.2, 1.5, 0, -4.0, 0, 1, 3, 6, out long cIncNone));
            Assert.Equal(1, cIncNone);
            //  2c) Crossing bisected in 1 call (O(depth) 1D bisection instead of 127-node tree) and depth == 0 returns empty
            var mIncCross = DominatedWithCalls(-0.5, -1, 0, 4.5, -1, 0, 0, 4, 6, out long cIncCross);
            Assert.Equal(new[] { (2.0625, 4.0) }, mIncCross.ToArray());
            Assert.Equal(1, cIncCross);
            Assert.Empty(DominatedWithCalls(-0.5, -1, 0, 4.5, -1, 0, 0, 4, 0, out long cIncCrossD0));
            Assert.Equal(1, cIncCrossD0);

            // 3) Monotone decreasing (dg.Hi <= 0): mirror of (2) on [-3, -1]
            //  3a) All dominated via g(r) > 0 while direct interval check fails (1 call)
            var mDecAll = DominatedWithCalls(0, -0.2, 3.5, 0, -4.0, 0, -3, -1, 6, out long cDecAll);
            Assert.Equal(new[] { (-3.0, -1.0) }, mDecAll.ToArray());
            Assert.Equal(1, cDecAll);
            //  3b) None dominated via g(l) <= 0 while direct early-out fails (1 call)
            Assert.Empty(DominatedWithCalls(0, -0.2, 1.5, 0, -4.0, 0, -3, -1, 6, out long cDecNone));
            Assert.Equal(1, cDecNone);
            //  3c) Crossing bisected in 1 call and depth == 0 returns empty
            var mDecCross = DominatedWithCalls(4.5, -1, 0, -0.5, -1, 0, 0, 4, 6, out long cDecCross);
            Assert.Equal(new[] { (0.0, 1.9375) }, mDecCross.ToArray());
            Assert.Equal(1, cDecCross);
            Assert.Empty(DominatedWithCalls(4.5, -1, 0, -0.5, -1, 0, 0, 4, 0, out long cDecCrossD0));
            Assert.Equal(1, cDecCrossD0);

            // 4) Non-monotone (dg straddles 0):
            //  4a) Mean-Value certified all-dominated (mv.Lo > 0 while direct fa.Lo <= fb.Hi fails; 1 call)
            var mvAll = DominatedWithCalls(0, -1, 0.5, 0, -1, 0, 0.5, 2.5, 6, out long cMvAll);
            Assert.Equal(new[] { (0.5, 2.5) }, mvAll.ToArray());
            Assert.Equal(1, cMvAll);
            //  4b) Mean-Value certified non-dominated (mv.Hi <= 0 while direct fa.Hi > fb.Lo fails; 1 call)
            Assert.Empty(DominatedWithCalls(0, -1, 0, 0, -1, 0.5, 0.5, 2.5, 6, out long cMvNone));
            Assert.Equal(1, cMvNone);
            //  4c) Genuine non-monotone double crossing (g(0) = -0.4 < 0, g(+-2) > 0): recurses and only removes dominated outer pieces
            var mvSplit = DominatedWithCalls(0, -0.5, 1.1, 0, -2.0, 0, -2, 2, 6, out long cMvSplit);
            Assert.True(mvSplit.Count >= 2 && cMvSplit > 1, $"count={mvSplit.Count} calls={cMvSplit}");
            foreach (var (pl, pr) in mvSplit) {
                for (int k = 0; k <= 8; ++k) {
                    double t = pl + (pr - pl) * k / 8.0;
                    double fa = Math.Sqrt(t * t + 0.25) + 1.1;
                    double fb = Math.Sqrt(t * t + 4.0);
                    Assert.True(fa > fb, $"removed non-dominated t={t:R}: fa={fa:R} <= fb={fb:R}");
                }
            }
            //  4d) depth == 0 on non-monotone undecided interval returns empty in 1 call
            Assert.Empty(DominatedWithCalls(0, -0.5, 1.1, 0, -2.0, 0, -2, 2, 0, out long cMvD0));
            Assert.Equal(1, cMvD0);
            //  4e) Kink at y = 0 inside [l, r]: f_a(t) = |t| + 1.5 vs f_b(t) = sqrt(t^2 + 4): g(0) = -0.5, g(+-2) = 3.5 - 2.828 > 0
            var kink = DominatedWithCalls(0, 0, 1.5, 0, -2.0, 0, -2, 2, 6, out long cKink);
            Assert.True(kink.Count >= 2 && cKink > 1);
            foreach (var (pl, pr) in kink) {
                for (int k = 0; k <= 8; ++k) {
                    double t = pl + (pr - pl) * k / 8.0;
                    Assert.True(Math.Abs(t) + 1.5 > Math.Sqrt(t * t + 4.0), $"kink t={t:R} not dominated");
                }
            }
            //  4f) SigHi == +Inf on b cannot certify domination (returns empty), while SigHi == +Inf on a still certifies domination
            Assert.Empty(DominatedWithCalls(0, -1, 5, 0, -1, 0, 0.5, 2.5, 6, out _, double.PositiveInfinity, double.PositiveInfinity));
            var remAInf = DominatedWithCalls(0, -1, 5, 0, -1, 0, 0.5, 2.5, 6, out long cAInf, double.PositiveInfinity, 0);
            Assert.Equal(new[] { (0.5, 2.5) }, remAInf.ToArray());
            Assert.Equal(1, cAInf);

            // 5) End-to-end saddle 21x21: DominatedCalls pinned (28,380 with CannotDominate vs 125,108 before and ~1.5M naive 127-node tree) and scales bit-for-bit under 2^k
            DMesh3 m0 = Family("saddle", 0.3, 21);
            int src = FamilySource("centre", 21);
            var g0 = Run(m0, src);
            Assert.Equal(28380, g0.DominatedCalls);
            foreach (double sc in new[] { Math.Pow(2, -10), Math.Pow(2, 10) }) {
                DMesh3 ms = new DMesh3(m0);
                MeshTransforms.Scale(ms, sc);
                var gs = Run(ms, src);
                Assert.Equal(g0.Windows, gs.Windows);
                Assert.Equal(g0.DominatedCalls, gs.DominatedCalls);
                foreach (int v in m0.VertexIndices()) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(g0.Lower[v] * sc), BitConverter.DoubleToInt64Bits(gs.Lower[v]));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(g0.Upper[v] * sc), BitConverter.DoubleToInt64Bits(gs.Upper[v]));
                }
            }
        }

        [Fact]
        public void Dominated_RandomBoxesAndKinks_NeverRemovesNonDominated()
        {
            var g = new ExactMeshGeodesicDistance(new DMesh3());
            Type wt = typeof(ExactMeshGeodesicDistance).GetNestedType("Window", System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(wt);
            System.Reflection.MethodInfo dom = typeof(ExactMeshGeodesicDistance).GetMethod("Dominated",
                System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            Assert.NotNull(dom);
            System.Reflection.FieldInfo fSigLo = wt.GetField("SigLo"), fSigHi = wt.GetField("SigHi");

            var rnd = new Random(1654);
            double[] nearDeltas = { -1e-10, 0.0, 1e-10, 5e-10, 1e-8, 1e-5, 1e-4, 5e-4 };
            int removedPieces = 0;
            for (int it = 0; it < 3000; ++it) {
                bool nearTie = (it % 2 == 0);
                bool tightSpan = nearTie && (it % 10 == 0);
                double l = rnd.NextDouble() * 4 - 2;
                double span = tightSpan ? (1e-11 + rnd.NextDouble() * 1e-10)
                    : (nearTie && (it % 6 == 0) ? (1e-4 + rnd.NextDouble() * 0.05) : (0.05 + rnd.NextDouble() * 3.0));
                double r = l + span;
                double ax = rnd.NextDouble() * 6 - 3, bx = rnd.NextDouble() * 6 - 3;
                double ay = (it % 3 == 0) ? 0.0 : -rnd.NextDouble() * 2.5;
                double by = (it % 5 == 0) ? 0.0 : -rnd.NextDouble() * 2.5;
                bool pointBoxes = tightSpan || (nearTie && (it % 4 == 0));
                double rxa = (pointBoxes || it % 4 == 0) ? 0.0 : rnd.NextDouble() * 0.2;
                double rya = (pointBoxes || it % 4 == 0) ? 0.0 : rnd.NextDouble() * 0.2;
                double rxb = (pointBoxes || it % 4 == 1) ? 0.0 : rnd.NextDouble() * 0.2;
                double ryb = (pointBoxes || it % 4 == 1) ? 0.0 : rnd.NextDouble() * 0.2;
                var sa = new ExactMeshGeodesicDistance.P2(
                    new ExactInterval(ax - rxa, ax + rxa),
                    new ExactInterval(ay - rya, Math.Min(0.0, ay + rya)));
                var sb = new ExactMeshGeodesicDistance.P2(
                    new ExactInterval(bx - rxb, bx + rxb),
                    new ExactInterval(by - ryb, Math.Min(0.0, by + ryb)));

                double sigLoA = rnd.NextDouble() * 3.0;
                double sigHiA = (it % 19 == 0) ? double.PositiveInfinity : sigLoA + rnd.NextDouble() * 0.3;
                double sigLoB, sigHiB;
                if (nearTie) {
                    // Place a crossing or near-tie of f_a and f_b at t0 in [l, r] so tight margins (1e-9, 1e-3) are exercised
                    double t0 = l + rnd.NextDouble() * (r - l);
                    double dxA0 = t0 < sa.X.Lo ? sa.X.Lo - t0 : (t0 > sa.X.Hi ? t0 - sa.X.Hi : 0.0);
                    double dA0 = Math.Sqrt(dxA0 * dxA0 + sa.Y.Hi * sa.Y.Hi);
                    double dxB0 = Math.Max(Math.Abs(t0 - sb.X.Lo), Math.Abs(t0 - sb.X.Hi));
                    double dB0 = Math.Sqrt(dxB0 * dxB0 + sb.Y.Lo * sb.Y.Lo);
                    double delta = nearDeltas[(it / 2) % nearDeltas.Length];
                    double targetSigHiB = sigLoA + dA0 - dB0 + delta;
                    if (targetSigHiB < 0.0) {
                        double shift = -targetSigHiB + 0.5;
                        sigLoA += shift;
                        if (!double.IsPositiveInfinity(sigHiA)) sigHiA += shift;
                        targetSigHiB += shift;
                    }
                    sigHiB = targetSigHiB;
                    sigLoB = Math.Max(0.0, sigHiB - (pointBoxes ? 0.0 : rnd.NextDouble() * 0.1));
                } else {
                    sigLoB = rnd.NextDouble() * 3.0;
                    sigHiB = (it % 23 == 0) ? double.PositiveInfinity : sigLoB + rnd.NextDouble() * 0.3;
                }
                int depth = it % 7;

                object a = Activator.CreateInstance(wt, true), b = Activator.CreateInstance(wt, true);
                fSigLo.SetValue(a, sigLoA); fSigHi.SetValue(a, sigHiA);
                fSigLo.SetValue(b, sigLoB); fSigHi.SetValue(b, sigHiB);

                var rem = new List<(double l, double r)>();
                dom.Invoke(g, new object[] { a, sa, b, sb, l, r, depth, rem });
                foreach (var (pl, pr) in rem) {
                    ++removedPieces;
                    Assert.True(pl >= l && pr <= r && pr > pl, $"it={it}: invalid piece [{pl:R}, {pr:R}] in [{l:R}, {r:R}]");
                    for (int k = 0; k <= 8; ++k) {
                        double t = (k == 0) ? pl : ((k == 8) ? pr : pl + (pr - pl) * k / 8.0);
                        // Outward-rounded ExactInterval oracle (zero slack):
                        // minAHi >= exact min_{p in sa} |t - p| + sigLoA, and maxBLo <= exact max_{q in sb} |t - q| + sigHiB.
                        // Therefore minAHi < maxBLo proves an unsound removal (true minA < maxB) with zero false positives.
                        ExactInterval T = ExactInterval.Of(t);
                        ExactInterval dxA = (t < sa.X.Lo) ? (ExactInterval.Of(sa.X.Lo) - T)
                            : ((t > sa.X.Hi) ? (T - ExactInterval.Of(sa.X.Hi)) : ExactInterval.Of(0));
                        ExactInterval dyA = ExactInterval.Of(-sa.Y.Hi);
                        double minAHi = (ExactInterval.Sqrt(ExactInterval.Square(dxA) + ExactInterval.Square(dyA)) + ExactInterval.Of(sigLoA)).Hi;

                        double bxFar = (Math.Abs(t - sb.X.Lo) >= Math.Abs(t - sb.X.Hi)) ? sb.X.Lo : sb.X.Hi;
                        ExactInterval dxB = ExactInterval.Of(bxFar) - T;
                        ExactInterval dyB = ExactInterval.Of(sb.Y.Lo);
                        double maxBLo = (ExactInterval.Sqrt(ExactInterval.Square(dxB) + ExactInterval.Square(dyB)) + ExactInterval.Of(sigHiB)).Lo;

                        Assert.False(minAHi < maxBLo,
                            $"it={it} depth={depth} t={t:R}: unsound removal minAHi={minAHi:R} < maxBLo={maxBLo:R}");
                    }
                }
            }
            Assert.True(removedPieces > 500, $"removedPieces={removedPieces}");
        }

        static List<(double l, double r)> RunDominated(ExactMeshGeodesicDistance g, double sigLoA, double sigHiA, ExactMeshGeodesicDistance.P2 sa, double sigLoB, double sigHiB, ExactMeshGeodesicDistance.P2 sb, double l, double r, int depth)
        {
            Type wt = typeof(ExactMeshGeodesicDistance).GetNestedType("Window", System.Reflection.BindingFlags.NonPublic);
            var dom = typeof(ExactMeshGeodesicDistance).GetMethod("Dominated", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            object a = Activator.CreateInstance(wt, true), b = Activator.CreateInstance(wt, true);
            wt.GetField("SigLo").SetValue(a, sigLoA); wt.GetField("SigHi").SetValue(a, sigHiA);
            wt.GetField("SigLo").SetValue(b, sigLoB); wt.GetField("SigHi").SetValue(b, sigHiB);
            var rem = new List<(double l, double r)>();
            g.DominatedCalls = 0;
            dom.Invoke(g, new object[] { a, sa, b, sb, l, r, depth, rem });
            return rem;
        }

        [Fact]
        public void CannotDominate_DominatedCases_ReturnFalseAndPrune()
        {
            DMesh3 m = Grid(1, 3, (x, y) => 0);
            var gPatched = new ExactMeshGeodesicDistance(m);
            var gPlain = new ExactMeshGeodesicDistance(m) { DisableCannotDominateForTests = true };

            // 1. Interior local maximum (ya < yb < 0): endpoints negative (-0.208), midpoint t = 0 positive (+0.2) — kills M1 (dropped ya >= yb).
            var sa1 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-2));
            var sb1 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(0, sa1, 0.8, sb1, -2, 2));
            var remP1 = RunDominated(gPatched, 0, 0, sa1, 0.8, 0.8, sb1, -2, 2, 6);
            var remU1 = RunDominated(gPlain, 0, 0, sa1, 0.8, 0.8, sb1, -2, 2, 6);
            Assert.NotEmpty(remP1);
            Assert.Equal(remU1, remP1);

            // 2. Strictly dominated with y uncertainty — kills M2 (wrong-side witness ya/yb swap).
            var sa2 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), new ExactInterval(-2.0, -1.5));
            var sb2 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), new ExactInterval(-1.0, -0.5));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(0, sa2, 0.2, sb2, -0.5, 0.5));
            var remP2 = RunDominated(gPatched, 0, 0, sa2, 0.2, 0.2, sb2, -0.5, 0.5, 6);
            Assert.Single(remP2);
            Assert.Equal((-0.5, 0.5), remP2[0]);

            // 3. Edge-line cusp at xb = 0 inside (l, r) when yb == 0 — kills M5 (dropped yb == 0 cusp guard).
            var sa3 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            var sb3 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(0));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(0, sa3, 0.5, sb3, -2, 2));
            var remP3 = RunDominated(gPatched, 0, 0, sa3, 0.5, 0.5, sb3, -2, 2, 6);
            var remU3 = RunDominated(gPlain, 0, 0, sa3, 0.5, 0.5, sb3, -2, 2, 6);
            Assert.NotEmpty(remP3);
            Assert.Equal(remU3, remP3);
        }

        [Fact]
        public void CannotDominate_NotDominatedCases_ReturnTrueAndSkipRecursion()
        {
            DMesh3 m = Grid(1, 3, (x, y) => 0);
            var g = new ExactMeshGeodesicDistance(m);

            // 1. Overlapping boxes of nonzero radius with slightly separated sigmas: without CannotDominate, depth=6 executes 127 calls.
            var sa1 = new ExactMeshGeodesicDistance.P2(new ExactInterval(-1e-4, 1e-4), new ExactInterval(-1.0001, -0.9999));
            var sb1 = sa1;
            Assert.True(ExactMeshGeodesicDistance.CannotDominate(1.0, sa1, 1.0 + 1e-9, sb1, 0, 1));
            var rem1 = RunDominated(g, 1.0, 1.0001, sa1, 1.0, 1.0 + 1e-9, sb1, 0, 1, 6);
            Assert.Empty(rem1);
            Assert.Equal(1, g.DominatedCalls);

            // 2. Non-overlapping boxes on both sides of the interval with ya >= yb (yb < 0).
            var sa2 = new ExactMeshGeodesicDistance.P2(new ExactInterval(-0.2, 0.0), new ExactInterval(-1.1, -1.0));
            var sb2 = new ExactMeshGeodesicDistance.P2(new ExactInterval(1.0, 1.2), new ExactInterval(-2.1, -2.0));
            Assert.True(ExactMeshGeodesicDistance.CannotDominate(0.5, sa2, 0.5, sb2, 0, 1));
            var rem2 = RunDominated(g, 0.5, 0.6, sa2, 0.4, 0.5, sb2, 0, 1, 6);
            Assert.Empty(rem2);
            Assert.Equal(1, g.DominatedCalls);

            // 3. ya < yb < 0 with collinear ray crossing ts strictly outside (l, r): ts = 0 outside [1.5, 3.0], max on [1.5, 3.0] is at t = 1.5 (2.5 - sqrt(3.25) ~= 0.6972 < 0.75).
            var sa3 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-2));
            var sb3 = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            Assert.True(ExactMeshGeodesicDistance.CannotDominate(0, sa3, 0.75, sb3, 1.5, 3.0));
            var rem3 = RunDominated(g, 0, 0.05, sa3, 0.7, 0.75, sb3, 1.5, 3.0, 6);
            Assert.Empty(rem3);
            Assert.Equal(1, g.DominatedCalls);
        }

        [Fact]
        public void CannotDominate_ExactTieCases_ReturnTrue()
        {
            DMesh3 m = Grid(1, 3, (x, y) => 0);
            var g = new ExactMeshGeodesicDistance(m);

            // 1. Exact witness tie: identical point (pa == pb) and identical sigma (aSigLo == bSigHi) — kills M3 (<= vs <).
            var sTie = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            Assert.True(ExactMeshGeodesicDistance.CannotDominate(1.0, sTie, 1.0, sTie, 0, 1));
            var remPair = RunDominated(g, 1.0, 1.1, sTie, 0.9, 1.0, sTie, 0, 1, 6);
            Assert.Empty(remPair);
            Assert.Equal(1, g.DominatedCalls);

            // 2. Endpoint cusp tie on y = 0 (yb == 0, xb == l == 0 exact): dist(pa, 0) + 0 == 1.0 == dist(pb, 0) + 1.0 (with 1e-14 slack for interval rounding).
            var saEnd = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            var sbEnd = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(0));
            Assert.True(ExactMeshGeodesicDistance.CannotDominate(0.0, saEnd, 1.0 + 1e-14, sbEnd, 0.0, 2.0));
            var remEnd = RunDominated(g, 0.0, 0.1, saEnd, 1.0, 1.0 + 1e-14, sbEnd, 0.0, 2.0, 6);
            Assert.Empty(remEnd);
            Assert.Equal(1, g.DominatedCalls);
        }

        // Procedural thin-strip saddle mesh that generates thousands of windows and overlapping interval-box comparisons.
        static DMesh3 ThinStripSaddleMesh()
        {
            int nx = 21, ny = 7;
            return Grid(-1.0, -0.02, 1.0, 0.02, nx, ny, (x, y) => 0.3 * (x * x - 400.0 * y * y), alternate: true);
        }

        [Theory]
        [InlineData(-40)]
        [InlineData(40)]
        public void CannotDominate_Pow2ScaleInvariance_OnManyWindowProceduralMesh(int k)
        {
            DMesh3 m0 = ThinStripSaddleMesh();
            double f = k > 0 ? (double)(1L << k) : 1.0 / (1L << -k);
            var ms = new DMesh3(m0);
            foreach (int v in ms.VertexIndices()) ms.SetVertex(v, m0.GetVertex(v) * f);

            int src = (7 / 2) * 21 + 2;
            var g0 = new ExactMeshGeodesicDistance(m0) { MaxWindows = 15_000 };
            var gk = new ExactMeshGeodesicDistance(ms) { MaxWindows = 15_000 };
            Assert.Equal(g0.Compute(new[] { src }), gk.Compute(new[] { src }));
            Assert.Equal(g0.Windows, gk.Windows);
            Assert.Equal(g0.Iterations, gk.Iterations);
            Assert.Equal(g0.Emissions, gk.Emissions);
            Assert.Equal(g0.Merges, gk.Merges);
            Assert.Equal(g0.DominatedCalls, gk.DominatedCalls);
            foreach (int v in m0.VertexIndices()) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(g0.Lower[v] * f), BitConverter.DoubleToInt64Bits(gk.Lower[v]));
                Assert.Equal(BitConverter.DoubleToInt64Bits(g0.Upper[v] * f), BitConverter.DoubleToInt64Bits(gk.Upper[v]));
            }

            // Also at Ok completion on an un-capped thin-strip saddle and regular saddle
            DMesh3 ts0 = Grid(-1.0, -0.02, 1.0, 0.02, 11, 5, (x, y) => 0.3 * (x * x - 400.0 * y * y), alternate: true);
            var tsk = new DMesh3(ts0);
            foreach (int v in tsk.VertexIndices()) tsk.SetVertex(v, ts0.GetVertex(v) * f);
            var to0 = Run(ts0, 2 * 11 + 2);
            var tok = Run(tsk, 2 * 11 + 2);
            Assert.Equal(to0.Windows, tok.Windows);
            Assert.Equal(to0.DominatedCalls, tok.DominatedCalls);
            foreach (int v in ts0.VertexIndices()) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(to0.Lower[v] * f), BitConverter.DoubleToInt64Bits(tok.Lower[v]));
                Assert.Equal(BitConverter.DoubleToInt64Bits(to0.Upper[v] * f), BitConverter.DoubleToInt64Bits(tok.Upper[v]));
            }

            // Also at Ok completion on an un-capped saddle
            DMesh3 s0 = Grid(4, 15, (x, y) => 0.1 * (x * x - y * y));
            var sk = new DMesh3(s0);
            foreach (int v in sk.VertexIndices()) sk.SetVertex(v, s0.GetVertex(v) * f);
            var o0 = Run(s0, 15 * 7 + 7);
            var ok = Run(sk, 15 * 7 + 7);
            Assert.Equal(o0.Windows, ok.Windows);
            Assert.Equal(o0.DominatedCalls, ok.DominatedCalls);
            foreach (int v in s0.VertexIndices()) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(o0.Lower[v] * f), BitConverter.DoubleToInt64Bits(ok.Lower[v]));
                Assert.Equal(BitConverter.DoubleToInt64Bits(o0.Upper[v] * f), BitConverter.DoubleToInt64Bits(ok.Upper[v]));
            }
        }

        [Fact]
        public void CannotDominate_BitIdenticalToUnpatched_DeterministicAndReusable_OnManyWindows()
        {
            // Kills M4 (early exit returning true) and checks determinism + instance reuse on a procedural mesh with > 10k windows.
            foreach (var (mesh, srcA, srcB, cap) in new[] {
                (Grid(10, 21, Terrain), 0, 21 * 20 + 20, 300_000),
                (ThinStripSaddleMesh(), 3 * 21 + 2, 3 * 21 + 18, 25_000)
            }) {
                var plain = new ExactMeshGeodesicDistance(mesh) { MaxWindows = cap, DisableCannotDominateForTests = true };
                var patched = new ExactMeshGeodesicDistance(mesh) { MaxWindows = cap };
                Assert.Equal(plain.Compute(new[] { srcA }), patched.Compute(new[] { srcA }));
                Assert.Equal(plain.Windows, patched.Windows);
                Assert.Equal(plain.Iterations, patched.Iterations);
                Assert.Equal(plain.Emissions, patched.Emissions);
                Assert.Equal(plain.Merges, patched.Merges);
                Assert.Equal(plain.Compactions, patched.Compactions);
                Assert.True(patched.DominatedCalls < plain.DominatedCalls, $"expected fewer DominatedCalls ({patched.DominatedCalls} vs {plain.DominatedCalls})");
                for (int v = 0; v < mesh.MaxVertexID; ++v) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(plain.Lower[v]), BitConverter.DoubleToInt64Bits(patched.Lower[v]));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(plain.Upper[v]), BitConverter.DoubleToInt64Bits(patched.Upper[v]));
                }

                // Determinism & reuse on the same instance with srcB, matching a fresh instance
                Assert.Equal(plain.Compute(new[] { srcB }), patched.Compute(new[] { srcB }));
                var fresh = new ExactMeshGeodesicDistance(mesh) { MaxWindows = cap };
                Assert.Equal(patched.Status, fresh.Compute(new[] { srcB }));
                Assert.Equal(patched.DominatedCalls, fresh.DominatedCalls);
                for (int v = 0; v < mesh.MaxVertexID; ++v) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(plain.Lower[v]), BitConverter.DoubleToInt64Bits(patched.Lower[v]));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(patched.Lower[v]), BitConverter.DoubleToInt64Bits(fresh.Lower[v]));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(patched.Upper[v]), BitConverter.DoubleToInt64Bits(fresh.Upper[v]));
                }
            }
        }

        [Fact]
        public void CannotDominate_TriangleInequalityGuard_KillsM8()
        {
            var sa = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            var sb = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(0));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(0.0, sa, 1.0, sb, 0.0, 1.0));
        }

        [Fact]
        public void CannotDominate_UnboundedCriticalRay_KillsM9()
        {
            var sa = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-2 * double.Epsilon));
            var sb = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(1), ExactInterval.Of(-double.Epsilon));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(0.0, sa, 0.5, sb, -1.0, 0.25));
        }

        [Fact]
        public void CannotDominate_ClampedOverlapWitness_KillsM11()
        {
            DMesh3 m = Grid(1, 3, (x, y) => 0);
            var gPatched = new ExactMeshGeodesicDistance(m);
            var gPlain = new ExactMeshGeodesicDistance(m) { DisableCannotDominateForTests = true };
            var sa = new ExactMeshGeodesicDistance.P2(new ExactInterval(-1.0, 0.2), ExactInterval.Of(-0.1));
            var sb = new ExactMeshGeodesicDistance.P2(new ExactInterval(0.1, 3.0), ExactInterval.Of(-100.0));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(99.723, sa, 0.0, sb, 0.5, 1.0));
            var remP = RunDominated(gPatched, 99.723, 99.723, sa, 0.0, 0.0, sb, 0.5, 1.0, 6);
            var remU = RunDominated(gPlain, 99.723, 99.723, sa, 0.0, 0.0, sb, 0.5, 1.0, 6);
            Assert.NotEmpty(remU);
            Assert.Equal(remU, remP);
        }

        [Fact]
        public void CannotDominate_NonNegativeYGuard_KillsM13()
        {
            var sa = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(2));
            var sb = new ExactMeshGeodesicDistance.P2(ExactInterval.Of(0), ExactInterval.Of(-1));
            Assert.False(ExactMeshGeodesicDistance.CannotDominate(0.0, sa, 0.8, sb, -2.0, 2.0));
        }

        // ------------------------------------------------------------------ C2c (SideIndex BVH) & C3 (Vertex Heap + Dedup) tests

        static string HashBoundsHex(double[] lower, double[] upper)
        {
            using (var sha = System.Security.Cryptography.SHA256.Create()) {
                int n = lower.Length;
                byte[] buf = new byte[n * 16];
                for (int i = 0; i < n; ++i) {
                    Buffer.BlockCopy(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(lower[i])), 0, buf, i * 8, 8);
                    Buffer.BlockCopy(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(upper[i])), 0, buf, n * 8 + i * 8, 8);
                }
                return BitConverter.ToString(sha.ComputeHash(buf)).Replace("-", "");
            }
        }

        static DMesh3 ScalePow2(DMesh3 src, int k)
        {
            var m = new DMesh3(src);
            if (k == 0) return m;
            double f = k > 0 ? (double)(1L << k) : 1.0 / (1L << -k);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, src.GetVertex(v) * f);
            return m;
        }

        static DMesh3 MakeStackedSliverSaddle(int nx, int ny, int nSliverRows, double dySliver, double dxTiny, double zCurve)
        {
            var m = new DMesh3();
            double yCur = 0;
            for (int iy = 0; iy < ny; ++iy) {
                for (int ix = 0; ix < nx; ++ix) {
                    double x = ix * 0.5 + (iy < nSliverRows && (iy & 1) == 1 ? 0.25 + dxTiny : 0.0);
                    double y = yCur;
                    double z = zCurve * (Math.Sin(1.3 * x) + Math.Cos(0.9 * y)) + 0.02 * (x * x - y * y);
                    m.AppendVertex(new Vector3d(x, y, z));
                }
                yCur += (iy < nSliverRows) ? dySliver : 0.6;
            }
            for (int iy = 0; iy < ny - 1; ++iy) {
                for (int ix = 0; ix < nx - 1; ++ix) {
                    int a = iy * nx + ix, b = a + 1, c = a + nx, d = c + 1;
                    if (((ix + iy) & 1) == 1) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                    else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                }
            }
            return m;
        }

        static DMesh3 MakeSlottedBridge(int nx, int ny, int holeX0, int holeX1, int holeY0, int holeY1, Func<double, double, double> zFn)
        {
            var m = new DMesh3();
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix)
                    m.AppendVertex(new Vector3d(ix, iy, zFn(ix, iy)));
            for (int iy = 0; iy < ny - 1; ++iy) {
                for (int ix = 0; ix < nx - 1; ++ix) {
                    if (ix >= holeX0 && ix < holeX1 && iy >= holeY0 && iy < holeY1) continue;
                    int a = iy * nx + ix, b = a + 1, c = a + nx, d = c + 1;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(b, d, c);
                }
            }
            return new DMesh3(m, true);
        }

        static void AssertBitEqualBounds(DMesh3 mesh, ExactMeshGeodesicDistance a, ExactMeshGeodesicDistance b, double scaleFactor = 1.0)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Windows, b.Windows);
            Assert.Equal(a.Iterations, b.Iterations);
            Assert.Equal(a.Emissions, b.Emissions);
            Assert.Equal(a.Merges, b.Merges);
            Assert.Equal(a.DedupSubsumedW, b.DedupSubsumedW);
            Assert.Equal(a.DedupSupersededB, b.DedupSupersededB);
            Assert.Equal(a.DedupTrimmedB, b.DedupTrimmedB);
            Assert.Equal(a.DedupRetiredPending, b.DedupRetiredPending);
            foreach (int v in mesh.VertexIndices()) {
                double al = scaleFactor == 1.0 || double.IsNaN(a.Lower[v]) ? a.Lower[v] : a.Lower[v] * scaleFactor;
                double au = scaleFactor == 1.0 || double.IsNaN(a.Upper[v]) ? a.Upper[v] : a.Upper[v] * scaleFactor;
                Assert.Equal(BitConverter.DoubleToInt64Bits(al), BitConverter.DoubleToInt64Bits(b.Lower[v]));
                Assert.Equal(BitConverter.DoubleToInt64Bits(au), BitConverter.DoubleToInt64Bits(b.Upper[v]));
            }
        }

        static void AssertPolyhedralEnclosed(DMesh3 mesh, ExactMeshGeodesicDistance g, int src)
        {
            var poly = new PolyhedralGeodesicDistance(mesh);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, poly.Compute(new[] { src }));
            double diag = mesh.CachedBounds.DiagonalLength;
            double tol = 1e-6 * diag;
            foreach (int v in mesh.VertexIndices()) {
                if (double.IsNaN(poly.Distance[v])) {
                    Assert.True(double.IsNaN(g.Lower[v]) && double.IsNaN(g.Upper[v]), $"vertex {v}: expected NaN for unreachable vertex");
                    continue;
                }
                Assert.False(double.IsNaN(g.Lower[v]) || double.IsInfinity(g.Lower[v]), $"vertex {v}: invalid Lower {g.Lower[v]}");
                Assert.False(double.IsNaN(g.Upper[v]) || double.IsInfinity(g.Upper[v]), $"vertex {v}: invalid Upper {g.Upper[v]}");
                Assert.True(g.Lower[v] <= g.Upper[v], $"vertex {v}: Lower > Upper ({g.Lower[v]:R} > {g.Upper[v]:R})");
                Assert.True(g.Lower[v] <= poly.Distance[v] + tol, $"vertex {v}: Lower {g.Lower[v]:R} > Poly {poly.Distance[v]:R}");
                Assert.True(g.Upper[v] >= poly.Distance[v] - tol, $"vertex {v}: Upper {g.Upper[v]:R} < Poly {poly.Distance[v]:R}");
            }
        }

        [Fact]
        public void ValidateControlsA1_BitIdenticalBvhVsLinear_Pow2_AndReuse()
        {
            foreach (var (mesh, srcA, srcB) in new[] {
                (Grid(-4, -4, 4, 4, 9, 9, (x, y) => 0.0, false), 40, 12),
                (Grid(0, 0, 20, 20, 21, 21, (x, y) => 0.4 * Math.Sin(0.4 * x) * Math.Cos(0.3 * y) + 0.1 * x, false), 0, 21 * 10 + 10),
                (Grid(-10, -10, 10, 10, 21, 21, (x, y) => 0.05 * (x * x - y * y), false), 220, 40),
                (ThinStripSaddleMesh(), 3 * 21 + 10, 3 * 21 + 2),
            }) {
                var gBvh = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
                var gLin = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000, DisableBvhForTests = true };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { srcA }));
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gLin.Compute(new[] { srcA }));
                AssertBitEqualBounds(mesh, gBvh, gLin);
                AssertPolyhedralEnclosed(mesh, gBvh, srcA);

                foreach (int k in new[] { -10, 10 }) {
                    DMesh3 mk = ScalePow2(mesh, k);
                    var gk = new ExactMeshGeodesicDistance(mk) { MaxWindows = 300_000 };
                    Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gk.Compute(new[] { srcA }));
                    double f = k > 0 ? (double)(1L << k) : 1.0 / (1L << -k);
                    AssertBitEqualBounds(mesh, gBvh, gk, f);
                }

                // Instance reuse matches a fresh instance bit-for-bit
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { srcB }));
                var gFresh = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gFresh.Compute(new[] { srcB }));
                AssertBitEqualBounds(mesh, gBvh, gFresh);
            }
        }

        [Fact]
        public void ValidateControlB_StackedSliver_DeduplicatesAndMatchesPow2AndLinear()
        {
            DMesh3 m = MakeStackedSliverSaddle(9, 11, 7, 1e-6, 0.01, 0.5);
            int src = 4; // legacy placement: the dedup rules fire on this mesh only there (see MatchesMasterPinnedHash_AndLargeBvhIsExercised)
            var gBvh = new ExactMeshGeodesicDistance(m) { MaxWindows = 300_000, UsePlaceVec = false };
            var gLin = new ExactMeshGeodesicDistance(m) { MaxWindows = 300_000, DisableBvhForTests = true, UsePlaceVec = false };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { src }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gLin.Compute(new[] { src }));
            AssertBitEqualBounds(m, gBvh, gLin);
            Assert.True(gBvh.DedupSubsumedW + gBvh.DedupSupersededB + gBvh.DedupRetiredPending > 0);
            Assert.True(gBvh.DedupRetiredPending > 0);
            Assert.True(gBvh.Windows > 0 && gBvh.Windows == gLin.Windows);
            AssertPolyhedralEnclosed(m, gBvh, src);

            foreach (int k in new[] { -10, 10 }) {
                DMesh3 mk = ScalePow2(m, k);
                var gk = new ExactMeshGeodesicDistance(mk) { MaxWindows = 300_000, UsePlaceVec = false };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gk.Compute(new[] { src }));
                double f = k > 0 ? (double)(1L << k) : 1.0 / (1L << -k);
                AssertBitEqualBounds(m, gBvh, gk, f);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void StackedSliver_UnderSimilarities_IsInvariant(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 m0 = MakeStackedSliverSaddle(9, 11, 7, 1e-6, 0.01, 0.5);
            const int src = 4;
            var g0 = Run(m0, src);
            var g = Run(Invariance.Transformed(m0, sim), src);
            if (sim.IsExact) {
                AssertBitEqualBounds(m0, g0, g, sim.Scale);
            } else {
                double res = sim.Resolution(5) * 1e3;
                foreach (int v in m0.VertexIndices()) {
                    Assert.True(g.Lower[v] / sim.Scale <= g0.Upper[v] + res && g0.Lower[v] <= g.Upper[v] / sim.Scale + res, $"{name}: vertex {v}");
                }
            }
        }

        [Fact]
        public void ValidateControlC_CanarySlottedBridges_MatchLinearAndPow2()
        {
            foreach (var (mesh, src, minSub) in new[] {
                (MakeSlottedBridge(17, 13, 5, 12, 4, 9, (x, y) => 4.0 * Math.Exp(-0.18 * ((x - 8.5) * (x - 8.5) + (y - 10.5) * (y - 10.5)))), 6 * 17 + 2, 1L),
                (MakeSlottedBridge(15, 11, 4, 10, 3, 7, (x, y) => (y >= 7 ? 2.0 * Math.Sin(0.6 * (x - 4)) : 0.0) + 0.1 * x), 5 * 15 + 1, 2L),
            }) {
                var gBvh = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
                var gLin = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000, DisableBvhForTests = true };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { src }));
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gLin.Compute(new[] { src }));
                AssertBitEqualBounds(mesh, gBvh, gLin);
                Assert.True(gBvh.DedupSubsumedW >= minSub);
                AssertPolyhedralEnclosed(mesh, gBvh, src);

                foreach (int k in new[] { -10, 10 }) {
                    DMesh3 mk = ScalePow2(mesh, k);
                    var gk = new ExactMeshGeodesicDistance(mk) { MaxWindows = 300_000 };
                    Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gk.Compute(new[] { src }));
                    double f = k > 0 ? (double)(1L << k) : 1.0 / (1L << -k);
                    AssertBitEqualBounds(mesh, gBvh, gk, f);
                }
            }

            // Dyadic slotted bridge (no libm transcendental calls) for deterministic cross-platform coverage of Rule 3a
            DMesh3 dyadic = MakeSlottedBridge(17, 13, 5, 12, 4, 9, (x, y) => 0.125 * ((x - 8) * (x - 8) - (y - 6) * (y - 6)) + (y >= 9 ? 2.0 : 0.0));
            var gdBvh = new ExactMeshGeodesicDistance(dyadic) { MaxWindows = 300_000 };
            var gdLin = new ExactMeshGeodesicDistance(dyadic) { MaxWindows = 300_000, DisableBvhForTests = true };
            int gdSrc = 6 * 17 + 2;
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gdBvh.Compute(new[] { gdSrc }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gdLin.Compute(new[] { gdSrc }));
            AssertBitEqualBounds(dyadic, gdBvh, gdLin);
            AssertPolyhedralEnclosed(dyadic, gdBvh, gdSrc);
        }

        [Fact]
        public void DiskContains_IdenticalCenterAndBounds_KillsM2()
        {
            Assert.True(ExactMeshGeodesicDistance.DiskContains(1.23456789, -2.3456789, 1e-16, 1.23456789, -2.3456789, 1e-16));
            Assert.False(ExactMeshGeodesicDistance.DiskContains(1.0, 2.0, double.NaN, 1.0, 2.0, 0.0));
            Assert.False(ExactMeshGeodesicDistance.DiskContains(1.0, 2.0, 0.0, 1.0, 2.0, double.NaN));
            Assert.False(ExactMeshGeodesicDistance.DiskContains(1.0, 2.0, 0.5, 1.0, 2.0, 0.500001));
            Assert.False(ExactMeshGeodesicDistance.DiskContains(0.0, 0.0, 1.0, 1.5, 0.0, 0.1));
            Assert.False(ExactMeshGeodesicDistance.DiskContains(0.0, 0.0, 1.0, 0.0, -1.5, 0.1));
            Assert.True(ExactMeshGeodesicDistance.DiskContains(0.0, 0.0, 1.0, 0.3, 0.4, 0.4999));
            Assert.False(ExactMeshGeodesicDistance.DiskContains(0.0, 0.0, 1.0, 0.6, 0.8, 0.01));
        }

        [Fact]
        public void Rule3a_InteriorOverlap_DoesNotSplitSegment_KillsM3()
        {
            var segs = new List<(double l, double r)> { (0.0, 1.0) };
            bool changed = ExactMeshGeodesicDistance.ApplyRule3aSegmentFilter(
                segs, 0.25, 0.75, fullInnerOk: true, wI0: 1.0, wI1: 0.0, bI0: 1.0, bI1: 0.0, innerSubOk: false);
            Assert.False(changed);
            Assert.Single(segs);
            Assert.Equal((0.0, 1.0), segs[0]);

            var multi = new List<(double l, double r)> { (0.1, 0.3), (0.4, 0.6), (0.8, 1.0) };
            Assert.True(ExactMeshGeodesicDistance.ApplyRule3aSegmentFilter(
                multi, 0.35, 0.65, fullInnerOk: true, wI0: 1.0, wI1: 0.0, bI0: 1.0, bI1: 0.0, innerSubOk: false));
            Assert.Equal(2, multi.Count);
            Assert.Equal((0.1, 0.3), multi[0]);
            Assert.Equal((0.8, 1.0), multi[1]);
        }

        [Fact]
        public void Rule3a_And_Rule3b_Guards_KillM4AndM5()
        {
            // M4 / M4b guards on Rule3aCanSubsume
            Assert.False(ExactMeshGeodesicDistance.Rule3aCanSubsume(
                bSigLo: 5.1, bSigHi: 10.0, bCx: 1.0, bCy: -2.0, bR: 0.5,
                wSigLo: 5.0, wSigHi: 10.0, wCx: 1.0, wCy: -2.0, wR: 0.5,
                wHasInner: false, bHasInner: false, out _, out _)); // bSigLo > wSigLo must not subsume
            Assert.True(ExactMeshGeodesicDistance.Rule3aCanSubsume(
                bSigLo: 5.0, bSigHi: 9.0, bCx: 1.0, bCy: -2.0, bR: 0.5,
                wSigLo: 5.0, wSigHi: 10.0, wCx: 1.0, wCy: -2.0, wR: 0.5,
                wHasInner: true, bHasInner: true, out bool fullOk, out bool subOk));
            Assert.False(fullOk);   // wSigHi (10.0) > bSigHi (9.0) must not take fullInnerOk
            Assert.True(subOk);
            Assert.True(ExactMeshGeodesicDistance.Rule3aCanSubsume(
                bSigLo: 5.0, bSigHi: 9.0, bCx: 1.0, bCy: -2.0, bR: 0.6,
                wSigLo: 5.0, wSigHi: 10.0, wCx: 1.0, wCy: -2.0, wR: 0.5,
                wHasInner: true, bHasInner: true, out _, out bool subBadR));
            Assert.False(subBadR);  // bR > wR must not take innerSubOk
            Assert.True(ExactMeshGeodesicDistance.Rule3aCanSubsume(
                bSigLo: 5.0, bSigHi: 9.0, bCx: 1.0, bCy: -2.0, bR: 0.5,
                wSigLo: 5.0, wSigHi: 10.0, wCx: 1.0, wCy: -2.0, wR: 0.5,
                wHasInner: true, bHasInner: false, out _, out bool subNoInner));
            Assert.False(subNoInner); // !bHasInner must not take innerSubOk

            // M4 guard: inner-partial w is not subsumed unless fullInnerOk or innerSubOk holds
            var segs = new List<(double l, double r)> { (0.0, 1.0) };
            Assert.False(ExactMeshGeodesicDistance.ApplyRule3aSegmentFilter(
                segs, 0.0, 1.0, fullInnerOk: false, wI0: 0.1, wI1: 0.9, bI0: 0.2, bI1: 0.8, innerSubOk: false));
            Assert.Single(segs);

            Assert.True(ExactMeshGeodesicDistance.ApplyRule3aSegmentFilter(
                segs, 0.0, 1.0, fullInnerOk: false, wI0: 0.1, wI1: 0.9, bI0: 0.1, bI1: 0.9, innerSubOk: true));
            Assert.Empty(segs);

            // M5 guards on Rule3bCanSupersede
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.5, 5.1, 10.0, 0.0, 1.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 1.0, 0.0, true));     // wSigLo > bSigLo
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.5, 4.9, 10.0, 1.0, 0.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 0.2, 0.8, false));    // b has valid inner, w does not
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.5, 4.9, 10.0, 0.3, 0.8,
                1.0, -2.0, 0.5, 5.0, 10.0, 0.2, 0.8, false));    // w inner doesn't cover b inner
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.6, 4.9, 10.0, 0.0, 1.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 1.0, 0.0, false));    // !sameDisk with !bDone
            Assert.True(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.6, 4.9, 10.0, 0.0, 1.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 1.0, 0.0, true));
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.6, 4.9, 9.9, 0.0, 1.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 1.0, 0.0, true));     // !sameDisk with bSigHi > wSigHi
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                1.0, -2.0, 0.6, 4.9, 10.0, 0.0, 1.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 0.2, 0.8, true));     // !sameDisk with b having inner
            Assert.False(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                2.0, -2.0, 0.6, 4.9, 10.0, 0.0, 1.0,
                1.0, -2.0, 0.5, 5.0, 10.0, 1.0, 0.0, true));     // !sameDisk with !DiskContains(w, b)

            // M6 / M6b guards on ShouldRetirePendingEmission
            Assert.True(ExactMeshGeodesicDistance.ShouldRetirePendingEmission(false, false, 0.0, 1.0));
            Assert.False(ExactMeshGeodesicDistance.ShouldRetirePendingEmission(true, false, 0.0, 1.0));  // Done must remain on side list
            Assert.False(ExactMeshGeodesicDistance.ShouldRetirePendingEmission(false, true, 0.0, 1.0));  // Merged may carry tighter R/partner
            Assert.False(ExactMeshGeodesicDistance.ShouldRetirePendingEmission(false, false, 1.0, 1.0)); // Empty
        }

        [Fact]
        public void SideIndex_LargeSideBvhAndInfiniteSigHi_MatchesLinearAndKillsM7()
        {
            Assert.True(ExactMeshGeodesicDistance.BvhRetainsInfiniteSigHiNearCandidateForTests(1.0));

            DMesh3 m = Grid(0, 0, 4.0, 30 * 1e-4, 11, 31, (x, y) => 0.15 * Math.Sin(3.0 * x) + 0.25 * Math.Sin(2.0 * y / 1e-3), alternate: true);
            int src = 5;
            var gBvh = new ExactMeshGeodesicDistance(m) { MaxWindows = 30_000 };
            var gLin = new ExactMeshGeodesicDistance(m) { MaxWindows = 30_000, DisableBvhForTests = true };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { src }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gLin.Compute(new[] { src }));
            Assert.True(gBvh.BvhRebuilds > 0, "expected SideIndex BVH to build (> 64 windows on one side)");
            AssertBitEqualBounds(m, gBvh, gLin);
            AssertPolyhedralEnclosed(m, gBvh, src);

            foreach (int k in new[] { -10, 10 }) {
                DMesh3 mk = ScalePow2(m, k);
                var gk = new ExactMeshGeodesicDistance(mk) { MaxWindows = 30_000 };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gk.Compute(new[] { src }));
                double f = k > 0 ? (double)(1L << k) : 1.0 / (1L << -k);
                AssertBitEqualBounds(m, gBvh, gk, f);
            }

            // Reuse check on BVH-rebuilding instance
            var gFresh = new ExactMeshGeodesicDistance(m) { MaxWindows = 30_000 };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gFresh.Compute(new[] { src }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { src }));
            Assert.True(gBvh.BvhRebuilds > 0);
            AssertBitEqualBounds(m, gFresh, gBvh);
        }
    

        // Pinned master results (hashes and counts re-derived from master 903c404 with the default placement; the legacy-placement pins of base 280a90455, the linear-scan implementation, are asserted in the test below). Meshes without libm calls only, so the
        // hashes hold on every platform. The pinned Windows counts are master's too: master and this code agree on them here
        // (they may differ where C3 deduplicates windows, see ValidateControlB).
        public static IEnumerable<object[]> MasterPins()
        {
            yield return new object[] { "A1a", 224, "C61F9F247E2825170EC7095F3E336A08A0458A9286552BA031D6D8D83C430024", 0 };
            yield return new object[] { "A1c", 6996, "ADAEB6A287CC565CDF2805FFF5A5DD3D92CDFA7E0C4D9C8763EF2DA1A6BDB8AC", 0 };
            yield return new object[] { "A1d", 1518, "E252D4A240360DDD68CC1219820AD6F2C9F44624436F4FBD40FACCC92C785BD5", 0 };
            yield return new object[] { "C3", 1555, "C5AC74295EC08AB356AEE3E5FB42F5747471CA65EF3A76B8826615B99E909169", 0 };
            yield return new object[] { "L1", 57870, "C0824BA039166383A59A871BE1435925B8F5E01D987BED0E511EA04D7586BB06", 0 };
            yield return new object[] { "L2", 80563, "727C3810D458052603922F8F93841BA2387B0C25D31D740FEC5078132A9956C0", 1 };
            yield return new object[] { "L3", 11563, "2D21D9FACAA44F9FA10909D82052CF0D263AF3BC0C710D90BC843C514B7EDD83", 0 };
            yield return new object[] { "S1", 2065, "37D40D80A58042A6977057F1CF3629B1E7C217EAAF9E3988387D908A77BAECE0", 0 };
            yield return new object[] { "MG1", 151998, "15C37B0E5FBAD67A7F511EE3805F4A27A94ED5A8109A5DA7F1848250E0E4CCC5", 1 };
            yield return new object[] { "MG2", 92217, "EC4ED1BD93E5611785B93043E776CE85D05764849BA3158D2F0581CC49BB5CF6", 0 };
            yield return new object[] { "L4", 30062, "AB537ED44312ADC0BB9B372D418362D3F1D9D2CD8EB51DB2FFD549346D07A2BF", 0 };
        }

        static DMesh3 MakeStackedSliverPoly(int nx, int ny, int nSliverRows, double dySliver, double dxTiny, double zCurve)
        {
            var m = new DMesh3();
            double yCur = 0;
            for (int iy = 0; iy < ny; ++iy) {
                for (int ix = 0; ix < nx; ++ix) {
                    double x = ix * 0.5 + (iy < nSliverRows && (iy & 1) == 1 ? 0.25 + dxTiny : 0.0);
                    double y = yCur;
                    double z = zCurve * (0.5 * (x - 2) * (x - 2) - 0.4 * (y - 3) * (y - 3) + 0.1 * x * y) + 0.02 * (x * x - y * y);
                    m.AppendVertex(new Vector3d(x, y, z));
                }
                yCur += (iy < nSliverRows) ? dySliver : 0.6;
            }
            for (int iy = 0; iy < ny - 1; ++iy)
                for (int ix = 0; ix < nx - 1; ++ix) {
                    int a = iy * nx + ix, b = a + 1, c = a + nx, d = c + 1;
                    if (((ix + iy) & 1) == 1) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                    else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                }
            return m;
        }


        static (DMesh3 mesh, int src) PinMesh(string name)
        {
            switch (name) {
                case "A1a": return (Grid(-4, -4, 4, 4, 9, 9, (x, y) => 0.0, false), 40);
                case "A1c": return (Grid(-10, -10, 10, 10, 21, 21, (x, y) => 0.05 * (x * x - y * y), false), 220);
                case "A1d": return (ThinStripSaddleMesh(), 3 * 21 + 10);
                case "C3": return (MakeSlottedBridge(17, 13, 5, 12, 4, 9, (x, y) => 0.125 * ((x - 8) * (x - 8) - (y - 6) * (y - 6)) + (y >= 9 ? 2.0 : 0.0)), 6 * 17 + 2);
                case "L1": return (Grid(-10, -10, 10, 10, 41, 41, (x, y) => 0.05 * (x * x - y * y), false), 41 * 20 + 20);
                case "L2": return (Grid(-10, -10, 10, 10, 41, 41, (x, y) => 0.05 * (x * x - y * y), true), 41 * 5 + 7);
                case "L3": return (MakeSlottedBridge(33, 25, 8, 25, 7, 18, (x, y) => 0.0625 * ((x - 16) * (x - 16) - (y - 12) * (y - 12)) + (y >= 18 ? 3.0 : 0.0)), 12 * 33 + 3);
                case "L4": return (Grid(-1, -0.2, 1, 0.2, 81, 9, (x, y) => 0.3 * (x * x - 25.0 * y * y), true), 4 * 81 + 40);
                case "S1": return (MakeStackedSliverPoly(15, 11, 7, 1e-6, 0.01, 0.5), 4);
                case "MG1": return (Grid(-10, -10, 10, 10, 51, 51, (x, y) => 0.05 * x * y, true), 2583);
                case "MG2": return (Grid(-10, -10, 10, 10, 51, 51, (x, y) => 0.2 * x * y, true), 1300);
            }
            throw new ArgumentException(name);
        }

        /// <summary>
        /// End-to-end identity with master: bounds hash pinned from master (not only BVH vs linear, which shares C3), window
        /// counts equal to master's except S1 (dedup). L2 and MG1 build a large side BVH; S1 retires pending emissions and
        /// fires Rule 3a and 3b; MG1/MG2 merge windows. Kills dropping DiskContains (M1). The BVH pruning mutants are killed by the
        /// BvhQuery_ / BvhNodes_ tests, not by these hashes.
        /// </summary>
        [Theory]
        [MemberData(nameof(MasterPins))]
        public void MatchesMasterPinnedHash_AndLargeBvhIsExercised(string name, int windows, string hash, int minRebuilds)
        {
            var (mesh, src) = PinMesh(name);
            var g = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { src }));
            Assert.Equal(hash, HashBoundsHex(g.Lower, g.Upper));
            Assert.Equal(windows, g.Windows);
            Assert.True(g.BvhRebuilds >= minRebuilds, $"BvhRebuilds {g.BvhRebuilds}");
            if (name == "S1" || name == "MG2") {
                // The dedup rules fire on these meshes only with the law-of-cosines placement (UsePlaceVec = false): the vector
                // projection places the windows so that nothing is retired or subsumed there (windows and bounds equal master's).
                // The legacy run keeps pending retirement, Rule 3a and Rule 3b covered end to end.
                var gl = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000, UsePlaceVec = false };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gl.Compute(new[] { src }));
                // Bounds equal master's pre-PlaceVec pins (base 280a90455; master 903c404 with UsePlaceVec = false gives the same): the
                // evidence that retirement, Rule 3a and Rule 3b keep master's result.
                Assert.Equal(name == "S1" ? "67E5DF6E5A1A907CD939FDBE7E573F6EF0BC55060542D38A5654219D1EF1712B"
                                          : "A95B7F26E8D603AFB23B9E34AC2870FB26EA41613CE1FF5D3F56DCB81D49AC8E", HashBoundsHex(gl.Lower, gl.Upper));
                if (name == "S1") Assert.True(gl.DedupRetiredPending > 0 && gl.DedupSupersededB > 0 && gl.DedupTrimmedB > 0 && gl.DedupSubsumedW > 0);
                else Assert.True(gl.DedupSubsumedW > 0 && gl.Merges > 0);
            }
            if (name == "MG1") Assert.True(g.Merges > 0, "merges expected");
            AssertPolyhedralEnclosed(mesh, g, src);
            // pow2 scaling gives the same bits (scaled back)
            var gk = new ExactMeshGeodesicDistance(ScalePow2(mesh, 10)) { MaxWindows = 300_000 };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gk.Compute(new[] { src }));
            AssertBitEqualBounds(mesh, g, gk, 1024.0);
        }

        [Fact]
        public void LargeBvh_BvhVsLinear_BitIdentical()
        {
            var (mesh, src) = PinMesh("L2");
            var gBvh = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
            var gLin = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000, DisableBvhForTests = true };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gBvh.Compute(new[] { src }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, gLin.Compute(new[] { src }));
            Assert.True(gBvh.BvhRebuilds > 0 && gLin.BvhRebuilds == 0);
            AssertBitEqualBounds(mesh, gBvh, gLin);
        }

        static double[][] BvhRows(int n, Func<int, double[]> f) { var r = new double[n][]; for (int i = 0; i < n; ++i) r[i] = f(i); return r; }

        static int[] BvhHitsActs(long[] hits, int index) => hits.Where(h => (int)(h >> 4) == index).Select(h => (int)(h & 15)).ToArray();

        /// <summary>
        /// The BVH must hand ProcessHits every window the linear scan would act on. 70 windows of one origin side, a query of
        /// another origin: where the query is much nearer (inner intervals overlapping an end), each indexed window is a cut
        /// candidate (act 4); where it is much farther, each is a domination candidate (act 2). Kills canCutB = false and the
        /// bound mutants of the node-level pruning that no mesh-level output shows.
        /// </summary>
        [Fact]
        public void BvhQuery_ReturnsCutAndDominationCandidates_OfLargeSide()
        {
            double[][] Rows(double sig) => BvhRows(70, i => new double[] { 2, sig, sig, 0.5 + 0.001 * i, -1.0, 0.0, 0.0, 1.0, 0.2, 0.8, 0 });
            double[] Q(double sig) => new double[] { 3, sig, sig, 0.5, -1.0, 0.0, 0.0, 1.0, 0.5, 1.0, 0 };

            var near = ExactMeshGeodesicDistance.HitsForTests(Rows(50.0), Q(1.0), 0.0, 1.0, true, out int nodes);
            Assert.True(nodes > 0);
            Assert.Equal(70, near.Length);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(near, i).Any(a => (a & 4) != 0), $"window {i}: no cut candidate");

            var far = ExactMeshGeodesicDistance.HitsForTests(Rows(1.0), Q(50.0), 0.0, 1.0, true, out nodes);
            Assert.True(nodes > 0);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(far, i).Any(a => (a & 2) != 0), $"window {i}: no domination candidate");

            // equal distances: neither can be certified as dominated, so both the domination and the cut candidate stay (act 6)
            var tie = ExactMeshGeodesicDistance.HitsForTests(Rows(5.0), Q(5.0), 0.0, 1.0, true, out nodes);
            for (int i = 0; i < 65; ++i) Assert.All(BvhHitsActs(tie, i), a => Assert.Equal(6, a));
        }

        /// <summary>
        /// Same-origin candidates (Rule 3a) with a query disk of exactly the radius of the largest indexed disk must reach the
        /// leaves: the prune is "w.R > MaxR", not "&gt;=". Kills the equal-radius duplicate prune.
        /// </summary>
        [Fact]
        public void BvhQuery_EqualRadiusSameOriginDuplicate_IsACandidate()
        {
            var rows = BvhRows(70, i => new double[] { 1, 1.0, 2.0, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 });
            var q = new double[] { 1, 1.0, 2.0, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 };
            var hits = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.0, 1.0, true, out int nodes);
            Assert.True(nodes > 0);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(hits, i).Any(a => (a & 1) != 0), $"window {i}: not a Rule 3a candidate");
            // the reverse (Rule 3b) candidate: query SigLo equal to the largest indexed SigLo must not be pruned (">" not ">=")
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(hits, i).Any(a => (a & 8) != 0), $"window {i}: not a Rule 3b candidate");
            // origin numbers above 31 share no bit with their low halves: the mask is 64 bits wide
            var far = BvhRows(70, i => new double[] { 40, 1.0, 2.0, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 });
            var qf = new double[] { 40, 1.0, 2.0, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 };
            var hf = ExactMeshGeodesicDistance.HitsForTests(far, qf, 0.0, 1.0, true, out nodes);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(hf, i).Any(a => (a & 1) != 0), $"origin 40, window {i}");
            var other = ExactMeshGeodesicDistance.HitsForTests(far, new double[] { 8, 1.0, 2.0, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 }, 0.0, 1.0, true, out nodes);
            for (int i = 0; i < 65; ++i) Assert.DoesNotContain(BvhHitsActs(other, i), a => (a & 9) != 0);
        }

        /// <summary>
        /// A window ending within the tolerance below the query segment still counts (leaf filter: O1 >= segL - tol), so the node
        /// bound must use the same tolerance. Kills dropping tol from the node-level overlap prune.
        /// </summary>
        [Fact]
        public void BvhQuery_KeepsWindowsEndingWithinToleranceBelowTheSegment()
        {
            var rows = BvhRows(70, i => new double[] { 1, 1.0, 2.0, 0.0, -1.0, 0.25, 0.0, 0.5 - 5e-13, 1.0, 0.0, 0 });
            var q = new double[] { 1, 1.0, 2.0, 0.0, -1.0, 0.25, 0.5, 1.0, 1.0, 0.0, 0 };
            var hits = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.5, 1.0, true, out int nodes);
            Assert.True(nodes > 0);
            for (int i = 0; i < 65; ++i) Assert.NotEmpty(BvhHitsActs(hits, i));
        }

        /// <summary>
        /// The candidates come in window-index order, the order of the linear scan (merge and split results depend on it),
        /// although the BVH stores them permuted. Kills removing the sort.
        /// </summary>
        [Fact]
        public void BvhQuery_HitsAreInWindowIndexOrder_LikeTheLinearScan()
        {
            var rows = BvhRows(90, i => new double[] { 2, 1.0, 1.0, 0.5 + ((i * 37) % 90) * 0.001, -1.0 + ((i * 11) % 7) * 0.01, 0.0, 0.0, 1.0, 0.2, 0.8, 0 });
            var q = new double[] { 3, 1.0, 1.0, 0.5, -1.0, 0.0, 0.0, 1.0, 0.5, 1.0, 0 };
            var bvh = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.0, 1.0, true, out int nodes);
            var lin = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.0, 1.0, false, out int linNodes);
            Assert.True(nodes > 0 && linNodes == 0);
            Assert.Equal(lin.Select(h => (int)(h >> 4)).ToArray(), bvh.Select(h => (int)(h >> 4)).ToArray());
            var order = bvh.Select(h => (int)(h >> 4)).ToArray();
            Assert.Equal(order.OrderBy(x => x).ToArray(), order);
        }

        /// <summary>
        /// After every window the stored BVH nodes equal the nodes recomputed from the windows (merges and cuts refresh their
        /// leaf): a stale bound would drop a needed candidate. Runs where merges happen on a large side BVH. Kills dropping the leaf refresh.
        /// </summary>
        [Theory]
        [InlineData("L2")]
        [InlineData("MG1")]
        public void BvhNodes_StayConsistent_WhileWindowsMergeAndAreCut(string name)
        {
            var (mesh, src) = PinMesh(name);
            var g = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000, ValidateBvhForTests = true };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { src }));
            Assert.True(g.BvhRebuilds > 0);
            if (name == "MG1") Assert.True(g.Merges > 0, "the refresh after a merge must run");
        }


        /// <summary>
        /// Soundness of the node-level pruning against an item-level oracle. Oracle: the acts the same window gets from an index
        /// of 70 identical copies of itself (every node bound is then tight for it, so the query predicates are the exact
        /// per-window ones). In a mixed random index of 90 windows the BVH must return at least those act bits for each window
        /// (it may return more: bounds are conservative). Kills dropped radii (canDominateW, canCutB). It runs the same QueryBvh/ComputeLeaf code, so it cannot see a fault that all copies of a window share (infinite SigHi, R = 1e-13 guards).
        /// </summary>
        [Fact]
        public void BvhQuery_NeverDropsAnActBit_OfTheItemLevelOracle()
        {
            var rnd = new Random(20261213);
            double U(double a, double b) => a + (b - a) * rnd.NextDouble();
            double[] RandRow(int origin)
            {
                double o0 = U(0, 0.6), o1 = o0 + U(0.1, 0.4);
                bool inner = rnd.Next(3) > 0;
                double i0 = inner ? U(o0, o1 - 0.05) : 1.0, i1 = inner ? U(i0 + 0.02, o1) : 0.0;
                double sigLo = U(0.5, 3.0);
                double sigHi = rnd.Next(8) == 0 ? double.PositiveInfinity : sigLo + U(0.0, 1.0);
                if (rnd.Next(4) == 0) { sigLo = Math.Round(sigLo, 1); sigHi = double.IsInfinity(sigHi) ? sigHi : sigLo + 0.5; }
                double r = rnd.Next(3) == 0 ? 0.0 : U(0.0, 0.3);
                if (rnd.Next(5) == 0) r = 1e-13;
                return new double[] { origin, sigLo, sigHi, U(-1, 1), -U(0.5, 2.0), r, o0, o1, i0, i1, 0 };
            }
            int checkedBits = 0;
            for (int round = 0; round < 6; ++round) {
                var rows = new double[90][];
                for (int i = 0; i < rows.Length; ++i) rows[i] = RandRow(new[] { 7, 40, 45, 101, 40 }[rnd.Next(5)]);
                for (int qi = 0; qi < 12; ++qi) {
                    var q = RandRow(new[] { 7, 40, 101 }[rnd.Next(3)]);
                    if (qi % 3 == 0) { var src = rows[rnd.Next(rows.Length)]; q = (double[])src.Clone(); q[1] -= qi % 2 * 1e-13; }
                    var full = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.0, 1.0, true, out int nodes);
                    Assert.True(nodes > 0);
                    for (int i = 0; i < 65; ++i) {   // windows 0..64 are indexed in the BVH
                        var copies = BvhRows(70, _ => rows[i]);
                        var oracle = ExactMeshGeodesicDistance.HitsForTests(copies, q, 0.0, 1.0, true, out int on);
                        Assert.True(on > 0);
                        int want = 0; foreach (int a in BvhHitsActs(oracle, 0)) want |= a;
                        int got = 0; foreach (int a in BvhHitsActs(full, i)) got |= a;
                        Assert.True((want & ~got) == 0, $"round {round} q {qi} window {i}: oracle act {want}, BVH act {got}");
                        checkedBits += want;
                    }
                }
            }
            Assert.True(checkedBits > 0);
        }

        [Fact]
        public void Rule3bCanSupersede_EqualSigLo_SameDisk_Supersedes()
        {
            // same disk, equal SigLo, no inner interval on b: w covers b exactly (the "<=" in wSigLo <= bSigLo)
            Assert.True(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                0.5, -1.0, 0.25, 2.0, 3.0, 1.0, 0.0,
                0.5, -1.0, 0.25, 2.0, 3.0, 1.0, 0.0, false));
            // different disk: equal SigLo and SigHi, w contains b
            Assert.True(ExactMeshGeodesicDistance.Rule3bCanSupersede(
                0.5, -1.0, 0.5, 2.0, 3.0, 1.0, 0.0,
                0.5, -1.0, 0.25, 2.0, 3.0, 1.0, 0.0, true));
        }

        /// <summary>
        /// Same-origin candidates found through the node summaries that need the disk radius or the near-sigma band: a query centre
        /// inside the indexed disk (the centre box is grown by R), and a vertex window within 5e-13 of an indexed one in SigLo (the
        /// merge band is 1e-12 relative). Kills dropping R from the box and narrowing the band.
        /// </summary>
        [Fact]
        public void BvhQuery_DiskInteriorCentre_AndNearSigmaBand_AreCandidates()
        {
            var disks = BvhRows(70, i => new double[] { 1, 1.0, 2.0, 0.0, -1.0, 0.5, 0.0, 1.0, 1.0, 0.0, 0 });
            var inside = ExactMeshGeodesicDistance.HitsForTests(disks, new double[] { 1, 1.0, 2.0, 0.4, -1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0 }, 0.0, 1.0, true, out int nodes);
            Assert.True(nodes > 0);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(inside, i).Any(a => (a & 1) != 0), $"disk window {i}");

            var pts = BvhRows(70, i => new double[] { 1, 1.0, 2.0, 0.0, -1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0 });
            var near = ExactMeshGeodesicDistance.HitsForTests(pts, new double[] { 1, 1.0 - 5e-13, 2.0, 0.0, -1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0 }, 0.0, 1.0, true, out nodes);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(near, i).Any(a => (a & 1) != 0), $"vertex window {i}");
        }

        /// <summary>
        /// Merge candidates (act 1) that only the merge band of a node can deliver: the query's disk is larger than every indexed one, so
        /// Rule 3a cannot subsume. A query without an inner interval merges with windows that have one (the band of all near windows, not
        /// of those without inner intervals), and a disk radius up to 1e-11 of the scale is "near" (#2946, mutants R2 and R3)
        /// </summary>
        [Theory]
        [InlineData(0.2, 0.8, 0.0, 1e-13)]       // indexed windows with an inner interval, query without one
        [InlineData(1.0, 0.0, 1e-11, 1.1e-11)]   // radii between 1e-12 and 1e-11 of the scale (1 + |Cy| = 2)
        public void BvhQuery_NearWindows_AreMergeCandidates(double i0, double i1, double r, double queryR)
        {
            var rows = BvhRows(70, i => new double[] { 1, 1.0, 2.0, 0.0, -1.0, r, 0.0, 1.0, i0, i1, 0 });
            var q = new double[] { 1, 1.0, 2.0, 0.0, -1.0, queryR, 0.0, 1.0, 1.0, 0.0, 0 };
            var hits = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.0, 1.0, true, out int nodes);
            Assert.True(nodes > 0);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(hits, i).Any(a => (a & 1) != 0), $"window {i}: no merge candidate");
        }

        /// <summary> Rule 3b candidates (act 8) with an infinite SigHi, on the query or on every indexed window (#2946, mutants N1 and N3) </summary>
        [Theory]
        [InlineData(1.0, 2.0, 1.0, double.PositiveInfinity)]
        [InlineData(5.0, double.PositiveInfinity, 3.0, 4.0)]
        public void BvhQuery_InfiniteSigHi_KeepsSupersedeCandidates(double sigLo, double sigHi, double querySigLo, double querySigHi)
        {
            var rows = BvhRows(70, i => new double[] { 1, sigLo, sigHi, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 });
            var q = new double[] { 1, querySigLo, querySigHi, 0.0, -1.0, 0.25, 0.0, 1.0, 1.0, 0.0, 0 };
            var hits = ExactMeshGeodesicDistance.HitsForTests(rows, q, 0.0, 1.0, true, out int nodes);
            Assert.True(nodes > 0);
            for (int i = 0; i < 65; ++i) Assert.True(BvhHitsActs(hits, i).Any(a => (a & 8) != 0), $"window {i}: no Rule 3b candidate");
        }

        /// <summary>
        /// Random mixed windows (inner intervals, infinite SigHi, tiny radii, spread SigHi): every node, inner ones included, equals its
        /// recomputation from the raw windows. Kills a MergeNode that takes a bound from one child only (InMinSigHi, MaxSigLo, near bands).
        /// </summary>
        [Fact]
        public void BvhNodes_OfRandomMixedWindows_EqualTheirRecomputation()
        {
            var rnd = new Random(7);
            double U(double a, double b) => a + (b - a) * rnd.NextDouble();
            for (int round = 0; round < 20; ++round) {
                var rows = BvhRows(60 + rnd.Next(80), i => {
                    double o0 = U(0, 0.6), o1 = o0 + U(0.1, 0.4);
                    bool inner = rnd.Next(3) > 0;
                    double i0 = inner ? U(o0, o1 - 0.05) : 1.0, i1 = inner ? U(i0 + 0.02, o1) : 0.0;
                    double sl = U(0.5, 3.0);
                    return new double[] { new[] { 7, 40, 101 }[rnd.Next(3)], sl, rnd.Next(8) == 0 ? double.PositiveInfinity : sl + U(0.0, 1.0), U(-1, 1), -U(0.5, 2.0), rnd.Next(3) == 0 ? 0.0 : U(0.0, 0.3), o0, o1, i0, i1, 0 };
                });
                Assert.True(ExactMeshGeodesicDistance.BvhConsistentForTests(rows), $"round {round}");
            }
        }

        // ------------------------------------------------------------------ PlaceVec (vector projection) vs the law of cosines

        public static IEnumerable<object[]> PlaceVecMeshes()
        {
            yield return new object[] { "plane", 0 };
            yield return new object[] { "saddle", 1 };
            yield return new object[] { "strip", 2 };
            yield return new object[] { "bowl", 3 };
        }

        static (DMesh3 mesh, int src) PlaceVecMesh(int k)
        {
            switch (k) {
                case 0: return (Grid(-4, -4, 4, 4, 9, 9, (x, y) => 0.0, false), 40);
                case 1: return (Grid(-10, -10, 10, 10, 21, 21, (x, y) => 0.05 * (x * x - y * y), false), 220);
                case 2: return (ThinStripSaddleMesh(), 3 * 21 + 10);
                default: return (Grid(-6, -6, 6, 6, 19, 19, (x, y) => 0.1 * (x * x + y * y), true), 180);
            }
        }

        /// <summary>
        /// Both placements enclose the same exact distances: per vertex the intervals overlap, the polyhedral distance is inside,
        /// PlaceVec is never wider than the law of cosines (it only removes the cancellation), a power-of-two scaling gives the
        /// same bits, and a reused instance matches a fresh one.
        /// </summary>
        [Theory]
        [MemberData(nameof(PlaceVecMeshes))]
        public void PlaceVec_EnclosesTheSameDistances_NoWider_Pow2AndReuse(string name, int k)
        {
            var (mesh, src) = PlaceVecMesh(k);
            var old = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000, UsePlaceVec = false };
            var pv = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, old.Compute(new[] { src }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, pv.Compute(new[] { src }));
            double slack = 1e-9 * mesh.CachedBounds.DiagonalLength;
            var poly = new PolyhedralGeodesicDistance(mesh);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, poly.Compute(new[] { src }));
            foreach (int v in mesh.VertexIndices()) {
                Assert.True(pv.Lower[v] <= old.Upper[v] && old.Lower[v] <= pv.Upper[v], $"{name} vertex {v}: disjoint intervals");
                Assert.True(pv.Upper[v] - pv.Lower[v] <= old.Upper[v] - old.Lower[v] + slack, $"{name} vertex {v}: wider than the law of cosines");
                Assert.True(pv.Lower[v] <= poly.Distance[v] + 1e-6 * mesh.CachedBounds.DiagonalLength && pv.Upper[v] >= poly.Distance[v] - 1e-6 * mesh.CachedBounds.DiagonalLength, $"{name} vertex {v}: polyhedral outside");
            }
            foreach (int e in new[] { -10, 10 }) {
                double f = e > 0 ? (double)(1L << e) : 1.0 / (1L << -e);
                var m2 = new DMesh3(mesh);
                foreach (int v in m2.VertexIndices()) m2.SetVertex(v, mesh.GetVertex(v) * f);
                var g2 = new ExactMeshGeodesicDistance(m2) { MaxWindows = 300_000 };
                Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g2.Compute(new[] { src }));
                Assert.Equal(pv.Windows, g2.Windows);
                foreach (int v in mesh.VertexIndices()) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pv.Lower[v] * f), BitConverter.DoubleToInt64Bits(g2.Lower[v]));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pv.Upper[v] * f), BitConverter.DoubleToInt64Bits(g2.Upper[v]));
                }
            }
            var fresh = new ExactMeshGeodesicDistance(mesh) { MaxWindows = 300_000 };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, fresh.Compute(new[] { src }));
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, pv.Compute(new[] { src }));
            foreach (int v in mesh.VertexIndices()) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(fresh.Lower[v]), BitConverter.DoubleToInt64Bits(pv.Lower[v]));
                Assert.Equal(BitConverter.DoubleToInt64Bits(fresh.Upper[v]), BitConverter.DoubleToInt64Bits(pv.Upper[v]));
            }
        }

        /// <summary> The placement of the third vertex is the exact frame position: x = (B-A).(C-A)/L, y = |(B-A)x(C-A)|/L (a sliver with the apex far along the edge). </summary>
        [Fact]
        public void PlaceVec_Placement_OfASliver_MatchesTheClosedForm()
        {
            // triangle (0,0,0), (1,0,0), (0.5, 1e-9, 0.0): placed in the frame of edge (0,1): x = 0.5, y = 1e-9
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0.5, 1e-9, 0));
            m.AppendVertex(new Vector3d(0.5, -1.0, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 0, 3);
            var g = new ExactMeshGeodesicDistance(m) { MaxWindows = 10_000 };
            Assert.True(g.UsePlaceVec, "vector projection (met with the law of cosines) is the default");
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, g.Compute(new[] { 0 }));
            double d2 = Math.Sqrt(0.25 + 1e-18);
            Assert.True(g.Lower[2] <= d2 && g.Upper[2] >= d2);
            Assert.True(g.Upper[2] - g.Lower[2] < 1e-12, $"width {g.Upper[2] - g.Lower[2]:E2}");
            var legacy = new ExactMeshGeodesicDistance(m) { MaxWindows = 10_000, UsePlaceVec = false };
            Assert.Equal(ExactMeshGeodesicDistance.Result.Ok, legacy.Compute(new[] { 0 }));
            Assert.True(g.Upper[3] - g.Lower[3] <= legacy.Upper[3] - legacy.Lower[3] + 1e-15);
            // the improvement itself: on the sliver the default's y is far narrower than the law of cosines' (cancellation of two squares near 1)
            var def = ExactMeshGeodesicDistance.PlaceForTests(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 1e-9, 0), 0);
            var cos = ExactMeshGeodesicDistance.PlaceForTests(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 1e-9, 0), 2);
            Assert.True((def.Y.Hi - def.Y.Lo) * 1e3 <= cos.Y.Hi - cos.Y.Lo, $"y width {def.Y.Hi - def.Y.Lo:E2} against the law of cosines' {cos.Y.Hi - cos.Y.Lo:E2}");
        }

        /// <summary> The meet of two enclosures: the intersection; touching inputs give a point, disjoint ones the hull; the whole line is absorbed. </summary>
        [Fact]
        public void Meet_IsTheIntersection_TheHullWhenDisjoint_AndAbsorbsTheWholeLine()
        {
            var m = ExactMeshGeodesicDistance.Meet(new ExactInterval(1, 2), new ExactInterval(1.5, 3));
            Assert.Equal(1.5, m.Lo); Assert.Equal(2.0, m.Hi);
            m = ExactMeshGeodesicDistance.Meet(new ExactInterval(1.5, 3), new ExactInterval(1, 2));
            Assert.Equal(1.5, m.Lo); Assert.Equal(2.0, m.Hi);
            double next = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(2.0) + 1);
            m = ExactMeshGeodesicDistance.Meet(new ExactInterval(1, 2), new ExactInterval(2, 3));
            Assert.Equal(2.0, m.Lo); Assert.Equal(2.0, m.Hi);
            m = ExactMeshGeodesicDistance.Meet(new ExactInterval(1, 2), new ExactInterval(next, 3));
            Assert.Equal(1.0, m.Lo); Assert.Equal(3.0, m.Hi);
            m = ExactMeshGeodesicDistance.Meet(new ExactInterval(double.NegativeInfinity, double.PositiveInfinity), new ExactInterval(1, 2));
            Assert.Equal(1.0, m.Lo); Assert.Equal(2.0, m.Hi);
        }

        // exact check that [lo, hi] holds q = d / sqrt(s) for the exact dyadic numbers d (numerator, signed) and s (> 0): no square roots
        static bool HoldsRatioSqrt(ExactInterval iv, ExactDyadic d, ExactDyadic s, bool nonNegative)
        {
            ExactDyadic lo = ExactDyadic.Of(iv.Lo), hi = ExactDyadic.Of(iv.Hi);
            ExactDyadic d2 = d * d;
            // q = d / sqrt(s) >= lo and <= hi, by cases on the signs (squares compare |lo| sqrt(s) with |d|)
            bool geLo = lo.Sign <= 0 ? (d.Sign >= 0 || ExactDyadic.Compare(lo * lo * s, d2) >= 0)
                                     : (d.Sign > 0 && ExactDyadic.Compare(lo * lo * s, d2) <= 0);
            bool leHi = hi.Sign >= 0 ? (d.Sign <= 0 || ExactDyadic.Compare(hi * hi * s, d2) >= 0)
                                     : (d.Sign < 0 && ExactDyadic.Compare(hi * hi * s, d2) <= 0);
            if (nonNegative && iv.Lo < 0) return false;
            return geLo && leHi;
        }

        /// <summary>
        /// The placement of the third vertex is a rigorous enclosure of the exact frame position (x = (B-A).(C-A)/L, y = |(B-A)x(C-A)|/L),
        /// checked against exact dyadic arithmetic for random triangles, slivers, far-from-origin points and scales 2^-120..2^120 and (every fifth case) 2^240..2^290 and their inverses, for
        /// the default (meet), for PlaceVec alone and for the law of cosines alone; the default is never wider than the law of cosines
        /// and has y.Lo >= 0. Kills sloppy rounding, a point-valued divisor and a collapsed interval.
        /// </summary>
        [Fact]
        public void Placement_IsARigorousEnclosure_OfTheExactFramePosition_AndNeverWiderThanTheLawOfCosines()
        {
            var rnd = new Random(2773);
            double U(double lo, double hi) => lo + (hi - lo) * rnd.NextDouble();
            int checkedCases = 0;
            for (int i = 0; i < 1500; ++i) {
                double sc = Math.Pow(2, rnd.Next(-120, 121)); if (i % 5 == 4) sc = Math.Pow(2, rnd.Next(0, 2) == 0 ? rnd.Next(240, 290) : -rnd.Next(240, 290));
                double off = rnd.Next(3) == 0 ? U(-1e3, 1e3) : 0.0;
                var A = new Vector3d(U(-1, 1) + off, U(-1, 1), U(-1, 1)) * sc;
                var Bv = new Vector3d(U(-1, 1) + off, U(-1, 1), U(-1, 1)) * sc;
                Vector3d AB = Bv - A;
                // C: on the line AB at parameter t plus a (possibly tiny) perpendicular offset: slivers
                double t = U(-0.5, 1.5), eps = new[] { 1.0, 1e-3, 1e-6, 1e-9 }[rnd.Next(4)];
                Vector3d perp = AB.Cross(new Vector3d(U(-1, 1), U(-1, 1), U(-1, 1))); if (perp.LengthSquared < 1e-30 * sc * sc) continue;
                var C = A + AB * t + perp.Normalized * (eps * AB.Length);
                if (!CheckPlacement(A, Bv, C, $"case {i}")) continue;
                ++checkedCases;
            }
            Assert.True(checkedCases > 1000, $"only {checkedCases} cases");
        }

        // the placement of C in the frame of the edge A-B against exact dyadic arithmetic (default and PlaceVec alone) and against the law of cosines; false when degenerate
        static bool CheckPlacement(Vector3d A, Vector3d Bv, Vector3d C, string label)
        {
                ExactDyadic[] ab = { ExactDyadic.Of(Bv.x) - ExactDyadic.Of(A.x), ExactDyadic.Of(Bv.y) - ExactDyadic.Of(A.y), ExactDyadic.Of(Bv.z) - ExactDyadic.Of(A.z) };
                ExactDyadic[] ac = { ExactDyadic.Of(C.x) - ExactDyadic.Of(A.x), ExactDyadic.Of(C.y) - ExactDyadic.Of(A.y), ExactDyadic.Of(C.z) - ExactDyadic.Of(A.z) };
                ExactDyadic dot = ab[0] * ac[0] + ab[1] * ac[1] + ab[2] * ac[2];
                ExactDyadic s = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
                ExactDyadic n0 = ab[1] * ac[2] - ab[2] * ac[1], n1 = ab[2] * ac[0] - ab[0] * ac[2], n2 = ab[0] * ac[1] - ab[1] * ac[0];
                ExactDyadic n2sum = n0 * n0 + n1 * n1 + n2 * n2;
                if (s.Sign <= 0 || n2sum.Sign <= 0) return false;
                var cos = ExactMeshGeodesicDistance.PlaceForTests(A, Bv, C, 2);
                foreach (int which in new[] { 0, 1 }) {
                    var r = ExactMeshGeodesicDistance.PlaceForTests(A, Bv, C, which);
                    Assert.True(HoldsRatioSqrt(r.X, dot, s, false), $"{label} which {which}: x {r.X.Lo:R}..{r.X.Hi:R} does not hold the exact x");
                    // y^2 = n2sum / s: y = sqrt(n2sum) / sqrt(s) - check y.Lo^2 s <= n2sum <= y.Hi^2 s
                    ExactDyadic ylo = ExactDyadic.Of(r.Y.Lo), yhi = ExactDyadic.Of(r.Y.Hi);
                    Assert.True(r.Y.Lo <= 0 || ExactDyadic.Compare(ylo * ylo * s, n2sum) <= 0, $"{label} which {which}: y.Lo {r.Y.Lo:R} above the exact y");
                    Assert.True(r.Y.Hi >= 0 && ExactDyadic.Compare(yhi * yhi * s, n2sum) >= 0, $"{label} which {which}: y.Hi {r.Y.Hi:R} below the exact y");
                    if (which == 0) {
                        Assert.True(r.Y.Lo >= 0, $"{label}: y.Lo {r.Y.Lo:R} < 0");
                        Assert.True(r.X.Hi - r.X.Lo <= cos.X.Hi - cos.X.Lo && r.Y.Hi - r.Y.Lo <= cos.Y.Hi - cos.Y.Lo, $"{label}: wider than the law of cosines");
                    }
                }
            return true;
        }

        /// <summary> Inputs that killed hand mutants of the division (x / L.Hi, y / L.Hi): a point-valued divisor excludes the exact value when the dot product's and L's slacks are of one size. </summary>
        [Fact]
        public void Placement_PinnedInputs_ThatExcludeAPointValuedDivisor()
        {
            Assert.True(CheckPlacement(new Vector3d(0, 0, 0), new Vector3d(2.032337834142306, 0, 0), new Vector3d(0.48484632767962665, 1.585128303799145E-07, 0), "x/L.Hi killer"));
            Assert.True(CheckPlacement(new Vector3d(0, 0, 0), new Vector3d(1.9523177809791257, 0.48473508793848336, 0.011759754639589115), new Vector3d(3.9754980020110953, 0.016309284074259592, 5.363855931361532E-08), "y/L.Hi killer"));
        }

        /// <summary> At huge and tiny scales the default is accepted wherever the law of cosines is (PlaceVec alone squares the cross product, about L^4, and overflowed at 2^260). </summary>
        [Theory]
        [InlineData(255)] [InlineData(260)] [InlineData(300)] [InlineData(-260)] [InlineData(-300)]
        public void PlaceVec_DoesNotRefuseWhereTheLawOfCosinesAccepts_AtExtremeScales(int k)
        {
            var (mesh, src) = (Grid(-4, -4, 4, 4, 9, 9, (x, y) => 0.05 * (x * x - y * y), false), 40);
            double f = Math.Pow(2, k);
            var m2 = new DMesh3(mesh);
            foreach (int v in m2.VertexIndices()) m2.SetVertex(v, mesh.GetVertex(v) * f);
            var legacy = new ExactMeshGeodesicDistance(m2) { MaxWindows = 300_000, UsePlaceVec = false };
            var pv = new ExactMeshGeodesicDistance(m2) { MaxWindows = 300_000 };
            var rl = legacy.Compute(new[] { src });
            var rp = pv.Compute(new[] { src });
            Assert.Equal(rl, rp);
            if (rl == ExactMeshGeodesicDistance.Result.Ok)
                foreach (int v in m2.VertexIndices())
                    Assert.True(pv.Upper[v] - pv.Lower[v] <= legacy.Upper[v] - legacy.Lower[v] + 1e-12 * pv.Upper[v], $"vertex {v}");
        }
    }
}
