using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
#if !NET48
using System.Text.Json.Nodes;
#endif
using g3;
using g3.Clipper2;
using gs;
using Xunit;

namespace geometry3Sharp.Clipper2.Tests
{
    /// <summary>
    /// Lignite demo as a real-use stress test, step 6 (issue 2960): lease boundary, safety ring and mining fields of a pit as 2D operations in real
    /// UTM 32 coordinates (about 3.2e5 / 5.6e6 m), with Clipper2 (offset, boolean) and the constrained Delaunay mesher. The OSM data (ODbL, derived outline
    /// of the Hambach pit and the quarries around it) is read from the folder in G3_OSM_DIR and never committed; without it the synthetic star polygon
    /// (459 vertices and 5 islands like the real outline) runs the same checks.
    /// </summary>
    // Data attribution: (c) OpenStreetMap contributors, ODbL 1.0 (https://www.openstreetmap.org/copyright). Obtained from the Overpass API (the pit outline derived from
    // relation 2606647, quarries and landfills and the surroundings of Hambach as raw out-geom exports, snapshots of 2026-12-15 and 2026-12-16); the real-data
    // tests are manual measurements and are skipped unless G3_OSM_DIR points at those files.
    public class LigniteLeasePlanningTests
    {
        // ------------------------------------------------------------------ UTM 32 forward (Krueger series, error below a millimetre in the zone)

        static double Atanh(double x) => 0.5 * Math.Log((1 + x) / (1 - x));

        internal static void LonLatToUtm32(double lonDeg, double latDeg, out double e, out double n)
        {
            const double a = 6378137.0, f = 1 / 298.257222101, k0 = 0.9996, lon0 = 9.0;
            double n1 = f / (2 - f), n2 = n1 * n1, n3 = n2 * n1, n4 = n3 * n1;
            double aa = a / (1 + n1) * (1 + n2 / 4 + n4 / 64);
            double[] al = { n1 / 2 - 2 * n2 / 3 + 5 * n3 / 16 + 41 * n4 / 180, 13 * n2 / 48 - 3 * n3 / 5 + 557 * n4 / 1440, 61 * n3 / 240 - 103 * n4 / 140, 49561 * n4 / 161280 };
            double phi = latDeg * Math.PI / 180, lam = (lonDeg - lon0) * Math.PI / 180;
            double c = 2 * Math.Sqrt(n1) / (1 + n1);
            double t = Math.Sinh(Atanh(Math.Sin(phi)) - c * Atanh(c * Math.Sin(phi)));
            double xi = Math.Atan(t / Math.Cos(lam)), eta = Atanh(Math.Sin(lam) / Math.Sqrt(1 + t * t));
            double xs = xi, es = eta;
            for (int j = 1; j <= 4; ++j) { xs += al[j - 1] * Math.Sin(2 * j * xi) * Math.Cosh(2 * j * eta); es += al[j - 1] * Math.Cos(2 * j * xi) * Math.Sinh(2 * j * eta); }
            e = 500000.0 + k0 * aa * es; n = k0 * aa * xs;
        }

        // ------------------------------------------------------------------ data

        static string OsmDir => Environment.GetEnvironmentVariable("G3_OSM_DIR");

        static Polygon2d Ring(IEnumerable<(double lon, double lat)> pts, double shiftE = 0, double shiftN = 0)
        {
            var v = new List<Vector2d>();
            foreach (var (lon, lat) in pts) { LonLatToUtm32(lon, lat, out double e, out double n); v.Add(new Vector2d(e + shiftE, n + shiftN)); }
            if (v.Count > 1 && (v[0] - v[v.Count - 1]).LengthSquared < 1e-12) v.RemoveAt(v.Count - 1);
            return new Polygon2d(v);
        }

#if !NET48   // System.Text.Json is not part of the net48 test build; the real-data case runs on net10.0 only
        /// <summary> the derived outline of the pit (outer ring and island holes) as one polygon in UTM metres </summary>
        static GeneralPolygon2d RealPit(string dir)
        {
            var root = JsonNode.Parse(File.ReadAllText(Path.Combine(dir, "hambach-pit-outline-derived.json")));
            GeneralPolygon2d gp = null; var holes = new List<Polygon2d>();
            foreach (var r in root["rings"].AsArray()) {
                var pts = r["ring"].AsArray().Select(p => ((double)p[0], (double)p[1])).ToList();
                var poly = Ring(pts);
                if ((string)r["role"] == "outer") { if (poly.IsClockwise) poly.Reverse(); gp = new GeneralPolygon2d(poly); } else holes.Add(poly);
            }
            foreach (var h in holes) { if (!h.IsClockwise) h.Reverse(); gp.AddHole(h, false, false); }
            return gp;
        }

        /// <summary> the quarry and landfill ways of the Overpass export (closed ways with geometry), as UTM polygons </summary>
        static List<GeneralPolygon2d> RealQuarries(string dir)
        {
            var res = new List<GeneralPolygon2d>();
            var root = JsonNode.Parse(File.ReadAllText(Path.Combine(dir, "overpass-hambach-2026-12-15.json")));
            foreach (var el in root["elements"].AsArray()) {
                if ((string)el["type"] != "way" || el["geometry"] == null) continue;
                var pts = el["geometry"].AsArray().Select(p => ((double)p["lon"], (double)p["lat"])).ToList();
                if (pts.Count < 4) continue;
                var poly = Ring(pts); if (poly.VertexCount < 3 || poly.IsClockwise) { if (poly.VertexCount < 3) continue; poly.Reverse(); }
                res.Add(new GeneralPolygon2d(poly));
            }
            return res;
        }

#endif

        /// <summary> a star-shaped polygon with many vertices and islands, at the real UTM position, without any real geometry </summary>
        static GeneralPolygon2d SyntheticPit(double e0, double n0)
        {
            var rnd = new Random(3); var v = new List<Vector2d>(); int m = 459;
            for (int i = 0; i < m; ++i) {
                double a = 2 * Math.PI * i / m, r = 3000 + 700 * Math.Sin(3 * a) + 250 * Math.Sin(11 * a + 1) + 60 * rnd.NextDouble();
                v.Add(new Vector2d(e0 + r * Math.Cos(a), n0 + 1.4 * r * Math.Sin(a)));
            }
            var gp = new GeneralPolygon2d(new Polygon2d(v));
            if (gp.Outer.IsClockwise) gp.Outer.Reverse();
            for (int k = 0; k < 5; ++k) {
                var h = new List<Vector2d>();
                double cx = e0 - 1200 + 600 * k, cy = n0 + (k % 2 == 0 ? 500 : -600);
                for (int i = 0; i < 9; ++i) { double a = -2 * Math.PI * i / 9; h.Add(new Vector2d(cx + 150 * Math.Cos(a) * (1 + 0.2 * Math.Sin(3 * a)), cy + 150 * Math.Sin(a))); }
                gp.AddHole(new Polygon2d(h), false, false);
            }
            return gp;
        }

        // ------------------------------------------------------------------ oracles

        static double SegDist(Vector2d p, Vector2d a, Vector2d b)
        {
            var ab = b - a; double t = Math.Min(1.0, Math.Max(0.0, (p - a).Dot(ab) / Math.Max(1e-300, ab.LengthSquared)));
            return (p - (a + t * ab)).Length;
        }

        static double DistToBoundary(IReadOnlyList<GeneralPolygon2d> polys, Vector2d p)
        {
            double d = double.MaxValue;
            foreach (var gp in polys) {
                foreach (var ring in new[] { gp.Outer }.Concat(gp.Holes)) {
                    int n = ring.VertexCount;
                    for (int i = 0; i < n; ++i) d = Math.Min(d, SegDist(p, ring[i], ring[(i + 1) % n]));
                }
            }
            return d;
        }

        static bool Inside(IReadOnlyList<GeneralPolygon2d> polys, Vector2d p)
        {
            foreach (var gp in polys) {
                if (!gp.Outer.Contains(p)) continue;
                bool inHole = false; foreach (var h in gp.Holes) if (h.Contains(p)) { inHole = true; break; }
                if (!inHole) return true;
            }
            return false;
        }

        static double Area(IEnumerable<GeneralPolygon2d> polys) => polys.Sum(p => p.Area);

        static AxisAlignedBox2d Bounds(IEnumerable<GeneralPolygon2d> polys) { var b = AxisAlignedBox2d.Empty; foreach (var p in polys) b.Contain(p.Outer.GetBounds()); return b; }

        // ------------------------------------------------------------------ the plan and its checks

        /// <summary> lease = pit offset by <paramref name="leaseM"/>; safety ring = lease minus pit; mining fields = the pit cut into strips of <paramref name="stripM"/> (x) ; returns a log line of numbers </summary>
        static string RunPlan(string label, GeneralPolygon2d pit, IReadOnlyList<GeneralPolygon2d> others, double leaseM = 200.0, double stripM = 500.0, int samples = 40000, int expectRingHoles = -1)
        {
            var pitList = new List<GeneralPolygon2d> { pit };
            var sw = Stopwatch.StartNew();
            var lease = Clipper2Polygons.Offset(pitList, leaseM);
            Assert.True(lease.Ok, label + " offset: " + lease.Error);
            var ring = Clipper2Polygons.Difference(lease.Polygons, pitList);
            Assert.True(ring.Ok, label + " ring: " + ring.Error);
            double aPit = pit.Area, aLease = lease.Area, aRing = ring.Area;
            // (b) difference identity: lease = pit + ring (the pit lies inside its own offset)
            Assert.True(Math.Abs(aLease - aPit - aRing) <= 1e-6 * aLease, $"{label}: lease {aLease} != pit {aPit} + ring {aRing}");
            // (c) offset against a distance oracle: a point is in the lease iff it is in the pit or within leaseM of its boundary (arc tolerance leaseM/1000)
            var b = Bounds(pitList); var rnd = new Random(17); int bad = 0, checkedN = 0;
            while (checkedN < samples) {
                var p = new Vector2d(b.Min.x - 300 + rnd.NextDouble() * (b.Width + 600), b.Min.y - 300 + rnd.NextDouble() * (b.Height + 600));
                double d = DistToBoundary(pitList, p); bool inPit = Inside(pitList, p);
                if (Math.Abs(d - leaseM) < leaseM / 1000.0 + 0.2 && !inPit) continue;      // within the arc tolerance (leaseM / 1000) of the arc: either side is right
                bool expect = inPit || d <= leaseM;
                ++checkedN; if (Inside(lease.Polygons, p) != expect) ++bad;
            }
            Assert.True(bad == 0, $"{label}: {bad} of {checkedN} points of the lease disagree with the distance oracle");
            // (d) mining fields: strips of the pit; their areas sum to the pit and each strip lies in the pit
            double fieldSum = 0; int fields = 0;
            for (double x = Math.Floor(b.Min.x / stripM) * stripM; x < b.Max.x; x += stripM) {
                var strip = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(x, b.Min.y - 10), new Vector2d(x + stripM, b.Min.y - 10), new Vector2d(x + stripM, b.Max.y + 10), new Vector2d(x, b.Max.y + 10) }));
                var f = Clipper2Polygons.Intersection(pitList, new[] { strip });
                Assert.True(f.Ok, $"{label}: strip {x}: {f.Error}");
                if (f.Polygons.Count == 0) continue;
                ++fields; fieldSum += f.Area;
            }
            Assert.True(Math.Abs(fieldSum - aPit) <= 1e-6 * aPit, $"{label}: strips sum {fieldSum} vs pit {aPit} ({fields} fields)");
            // (e) other polygons (quarries, landfill): inclusion-exclusion with the lease
            double ovl = 0; int overlapping = 0;
            foreach (var q in others) {
                var qs = new List<GeneralPolygon2d> { q };
                var inter = Clipper2Polygons.Intersection(lease.Polygons, qs); var uni = Clipper2Polygons.Union(lease.Polygons, qs); var diff = Clipper2Polygons.Difference(qs, lease.Polygons);
                Assert.True(inter.Ok && uni.Ok && diff.Ok, label + " quarry boolean failed: " + inter.Error + uni.Error + diff.Error);
                double aq = q.Area;
                Assert.True(Math.Abs(inter.Area + diff.Area - aq) <= 1e-6 * Math.Max(aq, 1.0), $"{label}: quarry area {aq} != inter {inter.Area} + diff {diff.Area}");
                Assert.True(Math.Abs(uni.Area - (aLease + aq - inter.Area)) <= 1e-6 * uni.Area, $"{label}: union {uni.Area} vs inclusion-exclusion {aLease + aq - inter.Area}");
                if (inter.Area > 0) { ++overlapping; ovl += inter.Area; }
            }
            // (f) the ring as a constrained Delaunay triangulation: areas sum, no inverted triangle, every centroid inside the ring
            var rp = ring.Polygons;
            if (expectRingHoles >= 0) Assert.Equal(expectRingHoles, rp.Sum(g => g.Holes.Count));      // the pit boundary is one hole of the annulus; an island that survives the offset is an annulus of its own with a hole
            var input = new ConstrainedMesh2Input();
            foreach (var gp in rp) {
                foreach (var (r, hole) in new List<(Polygon2d, bool)>(new[] { (gp.Outer, false) }.Concat(gp.Holes.Select(h => (h, true))))) {
                    var ids = new int[r.VertexCount];
                    for (int i = 0; i < ids.Length; ++i) { ids[i] = input.Points.Count; input.Points.Add(r[i]); }
                    input.Rings.Add(new Mesh2Ring(ids, hole));
                }
            }
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.True(tri.Status == Triangulation2Status.Success, $"{label}: ring triangulation {tri.Status} {tri.FailureKind} {tri.FailureDetail}");
            double triArea = 0; int inverted = 0, outside = 0;
            foreach (var t in tri.Mesh.Triangles) {
                var a = tri.Mesh.Vertices[t.a]; var bb = tri.Mesh.Vertices[t.b]; var c = tri.Mesh.Vertices[t.c];
                double s = 0.5 * ((bb.x - a.x) * (c.y - a.y) - (c.x - a.x) * (bb.y - a.y));
                if (s <= 0) ++inverted; triArea += Math.Abs(s);
                if (!Inside(rp, (a + bb + c) / 3.0)) ++outside;
            }
            Assert.Equal(0, inverted); Assert.Equal(0, outside);
            Assert.True(Math.Abs(triArea - aRing) <= 1e-6 * aRing, $"{label}: triangle areas {triArea} vs ring {aRing}");
            return $"{label}: pit {aPit / 1e6:F3} km2, lease {aLease / 1e6:F3}, ring {aRing / 1e6:F3}, {fields} fields, {overlapping}/{others.Count} other polygons overlap the lease ({ovl / 1e6:F3} km2), ring mesh {tri.Mesh.TriangleCount} triangles, {sw.Elapsed.TotalSeconds:F1} s";
        }

        // ------------------------------------------------------------------ tests

        /// <summary> the demo's inverse (CopernicusDem.Utm32ToLonLat, same series), copied here as the round-trip oracle of the forward projection </summary>
        static void Utm32ToLonLat(double easting, double northing, out double lonDeg, out double latDeg)
        {
            const double A = 6378137.0, F = 1.0 / 298.257222101, K0 = 0.9996, FalseE = 500000.0, Lon0 = 9.0 * Math.PI / 180.0;
            double n = F / (2 - F);
            double A_ = A / (1 + n) * (1 + n * n / 4 + n * n * n * n / 64);
            double[] beta = { n / 2 - 2 * n * n / 3 + 37 * n * n * n / 96 - n * n * n * n / 360, n * n / 48 + n * n * n / 15 - 437 * n * n * n * n / 1440, 17 * n * n * n / 480 - 37 * n * n * n * n / 840, 4397 * n * n * n * n / 161280 };
            double[] delta = { 2 * n - 2 * n * n / 3 - 2 * n * n * n, 7 * n * n / 3 - 8 * n * n * n / 5, 56 * n * n * n / 15 };
            double xi = northing / (K0 * A_), eta = (easting - FalseE) / (K0 * A_), xiP = xi, etaP = eta;
            for (int j = 1; j <= 4; ++j) { xiP -= beta[j - 1] * Math.Sin(2 * j * xi) * Math.Cosh(2 * j * eta); etaP -= beta[j - 1] * Math.Cos(2 * j * xi) * Math.Sinh(2 * j * eta); }
            double chi = Math.Asin(Math.Sin(xiP) / Math.Cosh(etaP)), lat = chi;
            for (int j = 1; j <= 3; ++j) lat += delta[j - 1] * Math.Sin(2 * j * chi);
            lonDeg = (Lon0 + Math.Atan2(Math.Sinh(etaP), Math.Cos(xiP))) * 180.0 / Math.PI; latDeg = lat * 180.0 / Math.PI;
        }

        /// <summary> Snyder (1987) transverse Mercator series (eq. 8-9 to 8-15), independent of the Krueger series; accurate to about a centimetre within 3 degrees of the central meridian </summary>
        static void SnyderUtm32(double lonDeg, double latDeg, out double e, out double n)
        {
            const double a = 6378137.0, f = 1 / 298.257222101, k0 = 0.9996;
            double e2 = f * (2 - f), ep2 = e2 / (1 - e2), phi = latDeg * Math.PI / 180, lam = (lonDeg - 9.0) * Math.PI / 180;
            double sin = Math.Sin(phi), cos = Math.Cos(phi), tan = Math.Tan(phi);
            double N = a / Math.Sqrt(1 - e2 * sin * sin), T = tan * tan, C = ep2 * cos * cos, A = lam * cos;
            double M = a * ((1 - e2 / 4 - 3 * e2 * e2 / 64 - 5 * e2 * e2 * e2 / 256) * phi - (3 * e2 / 8 + 3 * e2 * e2 / 32 + 45 * e2 * e2 * e2 / 1024) * Math.Sin(2 * phi)
                + (15 * e2 * e2 / 256 + 45 * e2 * e2 * e2 / 1024) * Math.Sin(4 * phi) - 35 * e2 * e2 * e2 / 3072 * Math.Sin(6 * phi));
            e = 500000.0 + k0 * N * (A + (1 - T + C) * Math.Pow(A, 3) / 6 + (5 - 18 * T + T * T + 72 * C - 58 * ep2) * Math.Pow(A, 5) / 120);
            n = k0 * (M + N * tan * (A * A / 2 + (5 - T + 9 * C + 4 * C * C) * Math.Pow(A, 4) / 24 + (61 - 58 * T + T * T + 600 * C - 330 * ep2) * Math.Pow(A, 6) / 720));
        }

        [Fact]
        public void Canary_UtmForward_AgreesWithTheIndependentSnyderSeries()
        {
            foreach (var (lon, lat) in new[] { (6.5, 50.88), (6.9, 51.0), (7.2, 50.6), (8.0, 49.0), (9.0, 52.0), (10.5, 53.0) }) {
                LonLatToUtm32(lon, lat, out double e, out double n); SnyderUtm32(lon, lat, out double e2, out double n2);
                Assert.True(Math.Abs(e - e2) < 0.02 && Math.Abs(n - n2) < 0.02, $"({lon}, {lat}): Krueger ({e}, {n}) vs Snyder ({e2}, {n2})");
            }
        }

        [Fact]
        public void Canary_UtmForward_RoundTripsWithTheDemosInverse()
        {
            LonLatToUtm32(9.0, 0.0, out double e, out double n); Assert.Equal(500000.0, e, 6); Assert.Equal(0.0, n, 6);
            foreach (var (lon, lat) in new[] { (6.5, 50.88), (6.9, 51.0), (7.2, 50.6), (9.0, 52.0) }) {
                LonLatToUtm32(lon, lat, out e, out n); Utm32ToLonLat(e, n, out double lon2, out double lat2);
                Assert.True(Math.Abs(lon2 - lon) < 2e-8 && Math.Abs(lat2 - lat) < 2e-8, $"({lon}, {lat}) -> ({lon2}, {lat2})");   // 2e-8 degree is 2 mm (4-term series; measured 0.6 mm)
            }
            LonLatToUtm32(6.5, 50.88, out e, out n); Assert.InRange(e, 320000, 330000); Assert.InRange(n, 5639000, 5645000);   // the pit lies in the demo's 6 km window around (324 km, 5642 km)
        }

        [Fact]
        public void Synthetic_PitAtRealUtmPosition_LeaseRingFieldsAndMesh()
        {
            var pit = SyntheticPit(324000.0, 5642000.0);
            // a few "quarries" at the pit edge
            var quarries = new List<GeneralPolygon2d> {
                new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(327000, 5641000), new Vector2d(329000, 5641000), new Vector2d(329000, 5643500), new Vector2d(327000, 5643500) })),
                new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(300000, 5600000), new Vector2d(301000, 5600000), new Vector2d(301000, 5601000), new Vector2d(300000, 5601000) })) };
            Console.WriteLine(RunPlan("synthetic 200 m", pit, quarries, samples: 8000, expectRingHoles: 1));
            Console.WriteLine(RunPlan("synthetic 50 m (islands survive: the pit boundary plus 5 island holes)", pit, quarries, leaseM: 50.0, samples: 8000, expectRingHoles: 6));
        }

        [Fact]
        public void SetBack_OfAnAreaWithAHoleLargerThanTwiceTheSetBack_KeepsTheHoleCentreFree()
        {
            // 3000 m square settlement at the real UTM position with a 2000 m square hole (the free ring is 500 m wide), set-back 500 m: the hole shrinks to 1000 m
            double e = 324000.0, n = 5642000.0;
            var outer = new Polygon2d(new[] { new Vector2d(e, n), new Vector2d(e + 3000, n), new Vector2d(e + 3000, n + 3000), new Vector2d(e, n + 3000) });
            var gp = new GeneralPolygon2d(outer);
            var hole = new Polygon2d(new[] { new Vector2d(e + 500, n + 500), new Vector2d(e + 500, n + 2500), new Vector2d(e + 2500, n + 2500), new Vector2d(e + 2500, n + 500) });
            gp.AddHole(hole, false, false);
            var r = Clipper2Polygons.Offset(new[] { gp }, 500.0); Assert.True(r.Ok, r.Error);
            double want = 3000.0 * 3000.0 + 4 * 3000.0 * 500.0 + Math.PI * 500.0 * 500.0 - 1000.0 * 1000.0;
            Assert.True(Math.Abs(r.Area - want) <= 2e-4 * want, $"area {r.Area} vs {want}");
            Assert.False(Inside(r.Polygons, new Vector2d(e + 1500, n + 1500)), "the hole centre is free");
            Assert.False(Inside(r.Polygons, new Vector2d(e + 1500, n + 1100)), "the free square of the hole is n+1000..n+2000 and e+1000..e+2000");
            Assert.True(Inside(r.Polygons, new Vector2d(e + 1500, n + 900)), "100 m inside the hole edge it is still inside the set-back");
            Assert.True(Inside(r.Polygons, new Vector2d(e + 900, n + 1500)));
        }

        [Fact]
        public void Synthetic_FrameShift_ByPowersOfTwo_IsBitIdentical()
        {
            // translating all inputs by an exact power-of-two multiple must give the same areas bit for bit (the library works in a frame at the data)
            var a0 = SyntheticPit(324000.0, 5642000.0);
            double Q(double x) => Math.Round(x * 1024.0) / 1024.0;      // multiples of 2^-10 m: a shift by 2^k m is then exact in double
            var a = new GeneralPolygon2d(new Polygon2d(a0.Outer.Vertices.Select(v => new Vector2d(Q(v.x), Q(v.y)))));
            foreach (var h in a0.Holes) a.AddHole(new Polygon2d(h.Vertices.Select(v => new Vector2d(Q(v.x), Q(v.y)))), false, false);
            double Plan(double sh) {
                var p = new GeneralPolygon2d(new Polygon2d(a.Outer.Vertices.Select(v => new Vector2d(v.x + sh, v.y + sh))));
                foreach (var h in a.Holes) p.AddHole(new Polygon2d(h.Vertices.Select(v => new Vector2d(v.x + sh, v.y + sh))), false, false);
                var lease = Clipper2Polygons.Offset(new[] { p }, 200.0); Assert.True(lease.Ok);
                var ring = Clipper2Polygons.Difference(lease.Polygons, new[] { p }); Assert.True(ring.Ok);
                return lease.Area - ring.Area;                    // = the pit area as the operations see it
            }
            double r0 = Plan(0.0);
            foreach (double sh in new[] { 1048576.0, -2097152.0, 65536.0 }) Assert.True(r0 == Plan(sh), $"shift {sh}: {Plan(sh)} vs {r0}");
        }

#if !NET48
        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_OsmPit_LeaseRingFieldsAndMesh()
        {
            string dir = OsmDir; Assert.True(File.Exists(Path.Combine(dir, "hambach-pit-outline-derived.json")), "hambach-pit-outline-derived.json missing in G3_OSM_DIR");
            var pit = RealPit(dir); var q = RealQuarries(dir);
            Console.WriteLine($"LEASE real pit: {pit.Outer.VertexCount} outer vertices, {pit.Holes.Count} islands, {q.Count} other polygons, commit {Environment.GetEnvironmentVariable("G3_COMMIT")}");
            var pc = pit.Outer.Bounds.Center;
            foreach (var g in q) Console.WriteLine($"LEASE other polygon: area {g.Area / 1e6:F3} km2, centre {(g.Outer.Bounds.Center - pc).Length / 1000.0:F1} km from the pit centre");
            foreach (double lease in new[] { 50.0, 200.0, 1000.0 }) Console.WriteLine("LEASE " + RunPlan($"real lease {lease} m", pit, q, lease));
        }
#endif

#if !NET48
        static double PointSegDistSq(Vector2d p, Vector2d a, Vector2d b) { double d = SegDist(p, a, b); return d * d; }

        /// <summary> set-backs from the OSM surroundings: residential 500 m, motorway and primary roads 100 m, rail 50 m, rivers 30 m (assumed values) </summary>
        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_OsmSurroundings_SetBacks_AgainstTheDistanceOracle()
        {
            string dir = OsmDir; string file = Path.Combine(dir, "hambach-surroundings-overpass.json");
            Assert.True(File.Exists(file) && File.Exists(Path.Combine(dir, "hambach-pit-outline-derived.json")), "OSM files missing in G3_OSM_DIR");
            var pit0 = RealPit(dir);
            var root = JsonNode.Parse(File.ReadAllText(file));
            var areas0 = new List<(List<Vector2d> outer, List<List<Vector2d>> holes, double d)>(); var lines0 = new List<(List<Vector2d> pts, double d)>();
            List<Vector2d> Utm(JsonNode g) { var v = new List<Vector2d>(); foreach (var p in g.AsArray()) { LonLatToUtm32((double)p["lon"], (double)p["lat"], out double e, out double n); v.Add(new Vector2d(e, n)); } return v; }
            List<Vector2d> Open(List<Vector2d> v) { if (v.Count > 1 && (v[0] - v[v.Count - 1]).LengthSquared < 1e-12) v.RemoveAt(v.Count - 1); return v; }
            int holesN = 0;
            foreach (var el in root["elements"].AsArray()) {
                var tags = el["tags"]; if (tags == null) continue;
                string hw = (string)tags["highway"], rw = (string)tags["railway"], ww = (string)tags["waterway"], lu = (string)tags["landuse"];
                if (el["geometry"] != null) {
                    var v = Utm(el["geometry"]); if (v.Count < 2) continue;
                    if (lu == "residential" && v.Count >= 4) areas0.Add((Open(v), new List<List<Vector2d>>(), 500.0));
                    else if (hw == "motorway" || hw == "motorway_link" || hw == "primary" || hw == "primary_link") lines0.Add((v, 100.0));
                    else if (rw == "rail") lines0.Add((v, 50.0));
                    else if (ww == "river" || ww == "canal") lines0.Add((v, 30.0));
                }
                else if (lu == "residential" && el["members"] != null) {      // multipolygon: outer rings and inner rings (holes)
                    var outers = new List<List<Vector2d>>(); var inners = new List<List<Vector2d>>();
                    foreach (var m in el["members"].AsArray()) {
                        if (m["geometry"] == null) continue; var v = Utm(m["geometry"]); if (v.Count < 4) continue;
                        if ((string)m["role"] == "outer") outers.Add(Open(v)); else if ((string)m["role"] == "inner") inners.Add(Open(v));
                    }
                    foreach (var o in outers) { var hs = inners.Where(h => new Polygon2d(o).Contains(h[0])).ToList(); holesN += hs.Count; areas0.Add((o, hs, 500.0)); }
                }
            }
            Console.WriteLine($"SETBACK {areas0.Count} residential areas ({holesN} holes), {lines0.Count} road/rail/river ways, commit {Environment.GetEnvironmentVariable("G3_COMMIT")}");
            double Q(double x) => Math.Round(x * 1024.0) / 1024.0;
            // the whole plan for one frame shift: every feature is buffered on its own (no merging before the union: 747 inputs with many tiny overlaps)
            (double lease, double conflict, double allowed, double union, int pieces, List<GeneralPolygon2d> restrictedU, List<GeneralPolygon2d> leaseP, List<GeneralPolygon2d> allowedP, List<GeneralPolygon2d> conflictP, List<(GeneralPolygon2d gp, double d)> areas) Plan(double shift, double scale = 1.0)
            {
                Vector2d S(Vector2d v) => new Vector2d((Q(v.x) + shift) * scale, (Q(v.y) + shift) * scale);
                var pit = new GeneralPolygon2d(new Polygon2d(pit0.Outer.Vertices.Select(S))); foreach (var h in pit0.Holes) pit.AddHole(new Polygon2d(h.Vertices.Select(S)), false, false);
                var lease = Clipper2Polygons.Offset(new[] { pit }, 200.0 * scale); Assert.True(lease.Ok, lease.Error);
                var restricted = new List<GeneralPolygon2d>(); var ar = new List<(GeneralPolygon2d, double)>();
                foreach (var a in areas0) {
                    var op = new Polygon2d(a.outer.Select(S)); if (op.IsClockwise) op.Reverse(); var gp = new GeneralPolygon2d(op);
                    foreach (var h in a.holes) { var hp = new Polygon2d(h.Select(S)); if (!hp.IsClockwise) hp.Reverse(); gp.AddHole(hp, false, false); }
                    ar.Add((gp, a.d)); var offs = Clipper2Polygons.Offset(new[] { gp }, a.d * scale); Assert.True(offs.Ok, offs.Error); restricted.AddRange(offs.Polygons);
                }
                foreach (var l in lines0) { var pl = new PolyLine2d(); foreach (var q in l.pts) pl.AppendVertex(S(q)); var offs = Clipper2Polygons.OffsetPolyLines(new[] { pl }, l.d * scale); Assert.True(offs.Ok, offs.Error); restricted.AddRange(offs.Polygons); }
                var u = Clipper2Polygons.Union(restricted); Assert.True(u.Ok, u.Error);
                var conflict = Clipper2Polygons.Intersection(lease.Polygons, u.Polygons); var allowed = Clipper2Polygons.Difference(lease.Polygons, u.Polygons);
                Assert.True(conflict.Ok && allowed.Ok, conflict.Error + allowed.Error);
                return (lease.Area, conflict.Area, allowed.Area, u.Area, restricted.Count, u.Polygons, lease.Polygons, allowed.Polygons, conflict.Polygons, ar);
            }
            var sw = Stopwatch.StartNew();
            var r0 = Plan(0.0);
            Console.WriteLine($"SETBACK lease {r0.lease / 1e6:F3} km2: conflict {r0.conflict / 1e6:F3}, allowed {r0.allowed / 1e6:F3}; union of {r0.pieces} unmerged buffers = {r0.restrictedU.Count} polygons, {r0.union / 1e6:F3} km2, plan in {sw.Elapsed.TotalSeconds:F1} s");
            Assert.True(r0.pieces >= 700, "expected the unmerged per-feature buffers");
            Assert.True(Math.Abs(r0.lease - r0.conflict - r0.allowed) <= 1e-6 * r0.lease, $"lease {r0.lease} != conflict {r0.conflict} + allowed {r0.allowed}");
            // frame: scaling by 2^k is promised bit for bit (ClipperFrame); a translation only up to the rounding of the grid origin (documented), so it is held to 1e-11 relative and reported
            foreach (double k in new[] { 8.0, 0.125 }) {
                var rs = Plan(0.0, k); double a2 = k * k;
                Assert.True(rs.lease == r0.lease * a2 && rs.conflict == r0.conflict * a2 && rs.allowed == r0.allowed * a2 && rs.union == r0.union * a2, $"scale {k}: ({rs.lease}, {rs.conflict}, {rs.allowed}, {rs.union}) vs unit ({r0.lease}, {r0.conflict}, {r0.allowed}, {r0.union}) x {a2}");
            }
            foreach (double sh in new[] { 1048576.0, -2097152.0 }) {
                var rs = Plan(sh);
                bool exact = rs.lease == r0.lease && rs.conflict == r0.conflict && rs.allowed == r0.allowed && rs.union == r0.union;
                double rel = Math.Max(Math.Max(Math.Abs(rs.conflict - r0.conflict) / r0.conflict, Math.Abs(rs.allowed - r0.allowed) / r0.allowed), Math.Abs(rs.union - r0.union) / r0.union);
                Console.WriteLine($"SETBACK shift {sh}: bit identical {exact}, largest relative difference {rel:E1}");
                Assert.True(rel <= 1e-11, $"shift {sh}: relative difference {rel}");
            }
            var rUnion = r0.restrictedU; var lease0 = r0.leaseP; var allowed0 = r0.allowedP; var conflict0 = r0.conflictP;
            // oracle: inside an area (outer and not in a hole) or within the set-back of any boundary segment (rings and holes) or line
            var b = Bounds(lease0); var rnd = new Random(23); int bad = 0, n2 = 0;
            var segs = new List<(Vector2d a, Vector2d b, double d)>();
            Vector2d Sq(Vector2d v) => new Vector2d(Q(v.x), Q(v.y));
            foreach (var l in lines0) for (int i = 0; i + 1 < l.pts.Count; ++i) segs.Add((Sq(l.pts[i]), Sq(l.pts[i + 1]), l.d));
            foreach (var a in r0.areas) foreach (var ring in new[] { a.gp.Outer }.Concat(a.gp.Holes)) for (int i = 0; i < ring.VertexCount; ++i) segs.Add((ring[i], ring[(i + 1) % ring.VertexCount], a.d));
            segs = segs.Where(sg => Math.Max(Math.Min(sg.a.x, sg.b.x) - (b.Max.x + 700), (b.Min.x - 700) - Math.Max(sg.a.x, sg.b.x)) <= 0 && Math.Max(Math.Min(sg.a.y, sg.b.y) - (b.Max.y + 700), (b.Min.y - 700) - Math.Max(sg.a.y, sg.b.y)) <= 0).ToList();
            while (n2 < 20000) {
                var p = new Vector2d(b.Min.x + rnd.NextDouble() * b.Width, b.Min.y + rnd.NextDouble() * b.Height);
                bool expect = false;
                foreach (var a in r0.areas) if (a.gp.Outer.Contains(p) && !a.gp.Holes.Any(h => h.Contains(p))) { expect = true; break; }
                bool near = false;
                foreach (var sg in segs) {
                    double d = SegDist(p, sg.a, sg.b);
                    if (Math.Abs(d - sg.d) < sg.d / 1000.0 + 0.2) { near = true; break; }
                    if (d <= sg.d) expect = true;
                }
                if (near) continue;
                ++n2; if (Inside(rUnion, p) != expect) ++bad;
            }
            Assert.True(bad == 0, $"{bad} of {n2} points of the restricted zone disagree with the distance oracle");
            var allowed = new { Polygons = allowed0 }; var conflict = new { Polygons = conflict0 };
            // the allowed region as a constrained Delaunay triangulation
            foreach (var (name, region) in new[] { ("allowed", allowed.Polygons), ("conflict", conflict.Polygons) }) {
                if (region.Count == 0) continue;
                var input = new ConstrainedMesh2Input();
                foreach (var gp in region) foreach (var (r, hole) in new List<(Polygon2d, bool)>(new[] { (gp.Outer, false) }.Concat(gp.Holes.Select(h => (h, true))))) {
                    var ids = new int[r.VertexCount]; for (int i = 0; i < ids.Length; ++i) { ids[i] = input.Points.Count; input.Points.Add(r[i]); }
                    input.Rings.Add(new Mesh2Ring(ids, hole));
                }
                var tri = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.True(tri.Status == Triangulation2Status.Success, $"{name}: {tri.Status} {tri.FailureKind} {tri.FailureDetail}");
                double ta = 0; int inv = 0;
                foreach (var t in tri.Mesh.Triangles) { var a = tri.Mesh.Vertices[t.a]; var bb = tri.Mesh.Vertices[t.b]; var c = tri.Mesh.Vertices[t.c]; double sA = 0.5 * ((bb.x - a.x) * (c.y - a.y) - (c.x - a.x) * (bb.y - a.y)); if (sA <= 0) ++inv; ta += Math.Abs(sA); }
                double want = Area(region);
                Console.WriteLine($"SETBACK {name}: {region.Count} polygons, {tri.Mesh.TriangleCount} triangles, area {want / 1e6:F3} km2");
                Assert.Equal(0, inv); Assert.True(Math.Abs(ta - want) <= 1e-6 * want, $"{name}: triangles {ta} vs {want}");
            }
        }
#endif
    }
}
