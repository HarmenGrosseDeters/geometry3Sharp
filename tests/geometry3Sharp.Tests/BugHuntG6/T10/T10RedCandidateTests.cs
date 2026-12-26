using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T10
{
    /// <summary>
    /// Candidate RED reproductions for Wave T10 (StraightSkeleton2d, SnapRounding2, PlanarComplex,
    /// Arrangement2d, TriangulatedPolygonGenerator).
    /// Each test asserts the documented / mathematical invariant; a RED failure proves the silent-wrong-answer defect on origin/master.
    /// </summary>
    [Trait("Category", "BugHuntG6_T10_Candidates")]
    public class T10RedCandidateTests
    {
        readonly ITestOutputHelper _out;
        public T10RedCandidateTests(ITestOutputHelper output) { _out = output; }

        static Polygon2d MakePoly(params (double x, double y)[] pts) =>
            new Polygon2d(pts.Select(p => new Vector2d(p.x, p.y)).ToArray());

        // C01: TriangulatedPolygonGenerator.Generate() completely ignores inherited MeshGenerator.Clockwise = true
        [Fact]
        public void C01_TriangulatedPolygonGenerator_ClockwiseTrue_SilentlyIgnored()
        {
            var gp = new GeneralPolygon2d(MakePoly((0, 0), (4, 0), (4, 3), (0, 3)));
            var gen = new TriangulatedPolygonGenerator { Polygon = gp, Clockwise = true };
            var mesh = gen.Generate().MakeDMesh();
            Assert.True(mesh.TriangleCount > 0);
            Index3i tv = mesh.GetTriangle(0);
            int orient = T10IndependentChecker.ExactOrient2d(mesh.GetVertex(tv.a).xy, mesh.GetVertex(tv.b).xy, mesh.GetVertex(tv.c).xy);
            _out.WriteLine($"Clockwise=true: tri[0] exact orient2d={orient} (expected -1 CW)");
            Assert.Equal(-1, orient);
        }

        // C02: TriangulatedPolygonGenerator.ComputeResult ignores FixedNormal (= AxisZ) and writes AxisY normals
        [Fact]
        public void C02_TriangulatedPolygonGenerator_ComputeResult_IgnoresFixedNormal()
        {
            var gp = new GeneralPolygon2d(MakePoly((0, 0), (4, 0), (4, 3), (0, 3)));
            var gen = new TriangulatedPolygonGenerator { Polygon = gp, FixedNormal = Vector3f.AxisZ };
            DMesh3 mesh = gen.ComputeResult(out _);
            Vector3f n0 = mesh.GetVertexNormal(0);
            _out.WriteLine($"FixedNormal={gen.FixedNormal}, ComputeResult normal[0]={n0}");
            Assert.Equal(Vector3f.AxisZ, n0);
        }

        // C03: TriangulatedPolygonGenerator shifted-coordinate CDT + restoring original[v] flips a triangle CW & overlapping
        [Fact]
        public void C03_TriangulatedPolygonGenerator_ShiftRestore_ProducesInvertedTriangle()
        {
            // Scan slight reflex offsets around ULP of 250000 on a clean 5-vertex simple polygon
            string bad = "";
            foreach (double d in new[] { 1.0e-11, 1.5e-11, 2.0e-11, 2.5e-11, 3.0e-11, 5.0e-12 }) {
                var poly = MakePoly((0, 0), (100000, 0), (500000, 500000), (100000, 500000), (1000, 1000 - d));
                if (T10IndependentChecker.ExactOrient2d(poly[0], poly[2], poly[4]) >= 0) continue; // ensure v4 is strictly reflex w.r.t. v0-v2
                var gp = new GeneralPolygon2d(poly);
                var gen = new TriangulatedPolygonGenerator { Polygon = gp };
                var mesh = gen.Generate().MakeDMesh();
                string err = T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
                if (err != "") { bad = $"d={d:G4}: {err}"; break; }
            }
            // Also try UTM x=500000 with Subdivisions=4 and an edge very close to an interior grid point!
            if (bad == "") {
                double ox = 500000.0, oy = 500000.0;
                for (int k = 1; k <= 10 && bad == ""; ++k) {
                    var poly = MakePoly((ox, oy), (ox + 10, oy), (ox + 10, oy + 10), (ox, oy + 10));
                    var hole = MakePoly((ox + 2, oy + 2), (ox + 2, oy + 8), (ox + 5 + k * 1e-11, oy + 8), (ox + 5 + k * 1e-11, oy + 2));
                    var gp = new GeneralPolygon2d(poly);
                    gp.AddHole(hole, bCheckContainment: false);
                    var gen = new TriangulatedPolygonGenerator { Polygon = gp, Subdivisions = 4 };
                    var mesh = gen.Generate().MakeDMesh();
                    string err = T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
                    if (err != "") bad = $"UTM k={k}: {err}";
                }
            }
            _out.WriteLine($"ShiftRestore check: {(bad == "" ? "clean" : bad)}");
            Assert.Equal("", bad);
        }

        // C04: TriangulatedPolygonGenerator tolerance mismatch with Subdivisions > 1 silently loses thin spike instead of throwing
        [Fact]
        public void C04_TriangulatedPolygonGenerator_SubdivisionsSpike_SilentlyLost()
        {
            double tol = 10.0 * Math.Pow(2.0, -41); // ~4.547e-12
            double w = 1.15 * tol; // strictly above 10*2^-41, below 12.83*2^-41 (CDT padded tolerance!)
            // 10x10 square with a thin spike of width w protruding from x=10
            var poly = MakePoly((0, 0), (10, 0), (10, 5), (15, 5 + 0.5 * w), (10, 5 + w), (10, 10), (0, 10));
            var gp = new GeneralPolygon2d(poly);
            var gen = new TriangulatedPolygonGenerator { Polygon = gp, Subdivisions = 2 };
            bool threw = false;
            DMesh3 mesh = null;
            try { mesh = gen.Generate().MakeDMesh(); }
            catch (Exception ex) { threw = true; _out.WriteLine($"Threw as documented: {ex.Message}"); }
            if (!threw) {
                double maxX = mesh.VertexIndices().Max(v => mesh.GetVertex(v).x);
                _out.WriteLine($"Did NOT throw! spike tip x=15, output maxX={maxX:G10}, T={mesh.TriangleCount}");
                Assert.True(maxX > 14.9, $"TriangulatedPolygonGenerator silently lost the spike (maxX={maxX:G8} vs 15.0) instead of throwing!");
            }
        }

        // C05: Arrangement2d misses everyday T-junctions (IntervalThreshold = double.Epsilon is a no-op -> unattached hanging edge!)
        [Fact]
        public void C05_Arrangement2d_EverydayTJunction_FailsToSplitEdge()
        {
            // Clean slanted segment (0,0)->(3,7) with exact t=1/3 point (1, 7/3) starting a perpendicular branch
            var arr = new Arrangement2d(new AxisAlignedBox2d(-10, -10, 10, 10));
            Vector2d a = new Vector2d(0, 0), b = new Vector2d(3, 7);
            Vector2d mid = (1.0 / 3.0) * a + (2.0 / 3.0) * b;
            Vector2d c = new Vector2d(5, 2);
            var segs = new List<(Vector2d, Vector2d)> { (a, b), (mid, c) };
            // Also check the exact random everyday hit seed 20261931!
            var arr2 = new Arrangement2d(new AxisAlignedBox2d(-20, -20, 20, 20));
            Vector2d p0 = new Vector2d(-3.48751469123, 2.46752627456), p1 = new Vector2d(-2.77869675321, 6.23128255789);
            Vector2d m2 = (1.0 / 3.0) * p0 + (2.0 / 3.0) * p1;
            Vector2d q2 = new Vector2d(-4.13644498, 4.29235423);
            arr2.Insert(p0, p1);
            arr2.Insert(m2, q2);
            string err2 = T10IndependentChecker.CheckArrangement2d(new[] { (p0, p1), (m2, q2) }, arr2.VertexSnapTol, arr2);
            _out.WriteLine($"T-junction test: V={arr2.Graph.VertexCount}, E={arr2.Graph.EdgeCount}, err={err2}");
            Assert.Equal("", err2);
        }

        // C06: Arrangement2d unsnapped intersection search vs snapped endpoint creates properly crossing edges (3 segments!)
        [Fact]
        public void C06_Arrangement2d_UnsnappedSearchVsSnappedEndpoint_CreatesProperCrossing()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -12, 12, 2));
            var segs = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(0, -1)),
                (new Vector2d(1, 1e-6), new Vector2d(1, -10)),
                (new Vector2d(0, 5e-6), new Vector2d(10, 5e-6))
            };
            foreach (var (a, b) in segs) arr.Insert(a, b);
            string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            _out.WriteLine($"A1: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // C07: Arrangement2d split_segment_at_t endpoint snap bends segment across another edge 3+ units from every vertex
        [Fact]
        public void C07_Arrangement2d_SplitSnapDetour_CrossesUnrelatedEdge()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 12, 12));
            var segs = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(10, 0)),
                (new Vector2d(2e-6, 1), new Vector2d(2e-6, 9)),
                (new Vector2d(5e-6, -1), new Vector2d(5e-6, 10))
            };
            foreach (var (a, b) in segs) arr.Insert(a, b);
            string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            _out.WriteLine($"A2: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // C08: Arrangement2d shallow-angle crossing (< 1e-8 rad) missed completely OR corrupted into Z-detour
        [Fact]
        public void C08_Arrangement2d_ShallowCrossing_MissedAndCorruptedZDetour()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 1.1e6, 1));
            var segs = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(1e6, 0)),
                (new Vector2d(0, -0.001), new Vector2d(1.02e6, 0.003))
            };
            foreach (var (a, b) in segs) arr.Insert(a, b);
            string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            _out.WriteLine($"A3 missed: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // C09: Arrangement2d VertexSnapTol = 0 explodes even a simple unit square into duplicate vertices & zero-length edges
        [Fact]
        public void C09_Arrangement2d_VertexSnapTolZero_CorruptsSquare()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 4, 4)) { VertexSnapTol = 0 };
            var sq = MakePoly((0, 0), (2, 0), (2, 2), (0, 2));
            arr.Insert(sq);
            var segs = Enumerable.Range(0, 4).Select(k => (sq[k], sq[(k + 1) % 4])).ToList();
            string err = T10IndependentChecker.CheckArrangement2d(segs, 0, arr);
            _out.WriteLine($"A5 VertexSnapTol=0 square: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }

        // C10: Arrangement2d sub-tolerance segment injects orphan degree-0 vertex
        [Fact]
        public void C10_Arrangement2d_SubToleranceSegment_InjectsOrphanVertex()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-5, -5, 5, 5));
            arr.Insert(new Vector2d(1.0, 1.0), new Vector2d(1.0 + 1e-6, 1.0)); // len 1e-6 < VertexSnapTol (1e-5)
            _out.WriteLine($"Sub-tol segment: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}");
            Assert.Equal(0, arr.Graph.VertexCount);
        }

        // C11: PlanarComplex default SimplifyDeviationTolerance=0.1 collapses small polygons (losing >80% of area silently!)
        [Fact]
        public void C11_PlanarComplex_DefaultSimplify_CollapsesSmallPolygon()
        {
            // Clean 20-vertex circle of radius 0.04 (e.g. a 40mm bolt hole in meter units!)
            var circle = Polygon2d.MakeCircle(0.04, 20);
            double exactArea = circle.Area;
            var pc = new PlanarComplex();
            pc.Add(circle);
            var info = pc.FindSolidRegions(); // default options (SimplifyDeviationTolerance = 0.1)
            _out.WriteLine($"20-gon r=0.04: exactArea={exactArea:G8}, outputVerts={info.Polygons[0].Outer.VertexCount}, outputArea={info.Area:G8} ({100.0 * info.Area / exactArea:F2}% kept)");
            Assert.True(info.Area > 0.9 * exactArea, $"Default FindSolidRegions collapsed 20-gon (r=0.04) to {info.Polygons[0].Outer.VertexCount} verts losing {100 * (1 - info.Area / exactArea):F1}% of area!");
        }

        // C12: PlanarComplex TrustOrientations=true on touching hole with island inside silently inverts island into a hole of the touching hole!
        [Fact]
        public void C12_PlanarComplex_TouchingHoleWithIsland_InvertsIslandIntoHole()
        {
            var outer = MakePoly((0, 0), (0, 100), (100, 100), (100, 0)); // CW
            var hole = MakePoly((0, 10), (90, 10), (90, 90), (0, 90)); // CCW, touches x=0
            var island = MakePoly((20, 20), (20, 80), (80, 80), (80, 20)); // CW strictly inside hole
            var pc = new PlanarComplex(); pc.Add(outer); pc.Add(hole); pc.Add(island);
            var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false, TrustOrientations = true };
            var info = pc.FindSolidRegions(opts);
            foreach (var gp in info.Polygons)
                _out.WriteLine($"  Solid: OuterArea={gp.Outer.Area}, OuterCW={gp.Outer.IsClockwise}, Holes={gp.Holes.Count} [{string.Join(",", gp.Holes.Select(h => h.Area))}]");
            _out.WriteLine($"Total Area={info.Area}, DroppedHoles={info.DroppedHoles.Count}, HolesAsSolids={info.HolesAsSolids.Count}");
            // Island (CW, area 3600) must NEVER be silently inverted into a hole of the touching hole (area 7200)!
            bool islandInvertedIntoHole = info.Polygons.Any(gp => Math.Abs(gp.Outer.Area - 7200) < 1 && gp.Holes.Count == 1 && Math.Abs(gp.Holes[0].Area - 3600) < 1);
            Assert.False(islandInvertedIntoHole, "PlanarComplex silently inverted the CW island (area 3600) into a CCW hole inside the touching hole!");
        }

        // C13: PlanarComplex FindSolidRegions silently accepts degenerate 1- or 2-vertex polygons as holes (and 0-vertex polygons as crashing solids)
        [Fact]
        public void C13_PlanarComplex_DegeneratePolygons_AcceptedAsHolesAndSolids()
        {
            var outer = MakePoly((0, 0), (10, 0), (10, 10), (0, 10));
            var segLoop = new Polygon2d(new[] { new Vector2d(2, 5), new Vector2d(8, 5) }); // 2 vertices!
            var pc = new PlanarComplex(); pc.Add(outer); pc.Add(segLoop);
            var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
            var info = pc.FindSolidRegions(opts);
            _out.WriteLine($"Solids={info.Polygons.Count}, Holes={info.Polygons[0].Holes.Count}, Hole0Verts={(info.Polygons[0].Holes.Count > 0 ? info.Polygons[0].Holes[0].VertexCount : -1)}");
            Assert.Empty(info.Polygons[0].Holes);
        }

        // C14: PlanarComplex uses unexact MathUtil.IsLeft in Polygon2d.Contains -> misclassifies strictly inside hole near slanted UTM edge
        [Fact]
        public void C14_PlanarComplex_ContainsNonExactIsLeft_MisclassifiesNearSlantedUtmEdge()
        {
            // Right triangle at UTM x=500000: hypotenuse from A=(500000,500000) to B=(501000,500300)
            Vector2d A = new Vector2d(500000, 500000), B = new Vector2d(501000, 500300), C = new Vector2d(500000, 500300);
            var outer = new Polygon2d(new[] { A, B, C }); // CCW
            // Find a point P strictly left of A->B (ExactOrient2d > 0) where double MathUtil.IsLeft <= 0!
            double px = 500000.0 + 1000.0 / 3.0;
            double pyLine = A.y + (B.y - A.y) * ((px - A.x) / (B.x - A.x));
            Vector2d pHit = Vector2d.Zero;
            bool found = false;
            long baseBits = BitConverter.DoubleToInt64Bits(pyLine);
            for (int d = -20; d <= 20; ++d) {
                double py = BitConverter.Int64BitsToDouble(baseBits + d);
                var cand = new Vector2d(px, py);
                if (T10IndependentChecker.ExactOrient2d(A, B, cand) > 0 && MathUtil.IsLeft(A, B, cand) <= 0) {
                    pHit = cand; found = true; break;
                }
            }
            Assert.True(found, "Failed to find exact-inside / double-IsLeft-outside witness");
            // Build tiny triangle strictly inside outer having pHit as one vertex (other two well inside)
            var hole = new Polygon2d(new[] { pHit, new Vector2d(px + 1.0, pyLine + 5.0), new Vector2d(px - 1.0, pyLine + 5.0) });
            // Verify hole is strictly inside outer with exact predicates!
            Assert.All(hole.Vertices, v => Assert.Equal(1, T10IndependentChecker.ExactPointInPolygon(v, outer.Vertices)));

            var pc = new PlanarComplex(); pc.Add(outer); pc.Add(hole);
            var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
            var info = pc.FindSolidRegions(opts);
            _out.WriteLine($"Exact inside hole: Solids={info.Polygons.Count} (expected 1), Area={info.Area:G12}, Dropped={info.DroppedHoles.Count}");
            Assert.Single(info.Polygons);
            Assert.Single(info.Polygons[0].Holes);
        }

        // C15: SnapRounding2.Swept() skips collinearly-snapping segment -> fails to drop HoleSeed directly covered by snapped segment
        [Fact]
        public void C15_SnapRounding2_CollinearSweptSeed_FailsToDropCoveredSeed()
        {
            var inp = new ConstrainedMesh2Input {
                Points = new List<Vector2d> { new Vector2d(0.4, 0.0), new Vector2d(1.6, 0.0) },
                Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1, 1) },
                HoleSeeds = new List<Vector2d> { new Vector2d(0.2, 0.0) }
            };
            var sr = SnapRounding2.Apply(inp, 1.0);
            _out.WriteLine($"DroppedSeeds={sr.DroppedSeeds}, SurvivingHoleSeeds={sr.Result.HoleSeeds.Count}, OutSegs={sr.Result.Segments.Count} ({sr.Result.Points[sr.Result.Segments[0].A]}->{sr.Result.Points[sr.Result.Segments[0].B]})");
            Assert.Equal(1, sr.DroppedSeeds);
            Assert.Empty(sr.Result.HoleSeeds);
        }

        // C16: SnapRounding2 zero-length input segment (s.A == s.B) emits degenerate (v, v) segment instead of collapsing
        [Fact]
        public void C16_SnapRounding2_ZeroLengthSegment_EmitsDegenerateSegment()
        {
            var inp = new ConstrainedMesh2Input {
                Points = new List<Vector2d> { new Vector2d(0.1, 0.1), new Vector2d(3.0, 0.1) },
                Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 0, 1), new Mesh2Segment(0, 1, 2) }
            };
            var sr = SnapRounding2.Apply(inp, 1.0);
            bool hasDegen = sr.Result.Segments.Any(s => s.A == s.B);
            _out.WriteLine($"CollapsedSegments={sr.CollapsedSegments}, OutSegs={sr.Result.Segments.Count}, hasDegen={hasDegen}");
            Assert.False(hasDegen, "SnapRounding2 emitted a degenerate zero-length segment (s.A == s.B)!");
        }

        // C17: SnapRounding2 decimal mode at UTM x=500000, d=6 exceeds documented MaxDisplacement <= w/2
        [Fact]
        public void C17_SnapRounding2_DecimalModeUtm_MaxDisplacementExceedsHalfPixel()
        {
            double w = 1e-6; // decimalPlaces = 6 -> fl(1e-6) < 1e-6
            long k = 500_000_000_000L; // 5e11 < 2^40, Centre(k) = 500000.0
            double boundary = (k - 0.5) * w; // just inside pixel k on the W grid
            double x = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(boundary) + 2);
            var inp = new ConstrainedMesh2Input { Points = new List<Vector2d> { new Vector2d(x, 0.0) } };
            var sr = SnapRounding2.Apply(inp, w, default, decimalPlaces: 6);
            double actualDisp = Math.Abs(sr.Result.Points[0].x - x);
            _out.WriteLine($"x={x:R}, snapped={sr.Result.Points[0].x:R}, MaxDisp={sr.MaxDisplacement:G12}, actualDisp={actualDisp:G12}, w/2={0.5 * w:G12}, excess={sr.MaxDisplacement - 0.5 * w:G6}");
            Assert.True(sr.MaxDisplacement <= 0.5 * w, $"MaxDisplacement={sr.MaxDisplacement:G12} exceeds documented w/2={0.5 * w:G12}!");
        }

        // C18: StraightSkeleton2d near-collapse MaxTime silently produces inverted CW TruncationLoop on 0-hole triangle (Status == Success!)
        [Fact]
        public void C18_StraightSkeleton2d_NearCollapseMaxTime_InvertedTruncationLoop()
        {
            var tris = new[] {
                MakePoly((0.49, 0.0), (1.49, 0.51), (0.51, 0.49)),
                MakePoly((0, 0), (100, 51), (2, 49)),
                MakePoly((0, 0), (10, 1), (1, 1.3)),
                MakePoly((0.3, 0.1), (10.7, 0.4), (5.2, 1.1)),
                MakePoly((0, 0), (7, 2), (0.3, 1.9))
            };
            string found = "";
            foreach (var tri in tris) {
                var gp = new GeneralPolygon2d(tri);
                var full = StraightSkeleton2d.Compute(gp);
                if (!full.Ok) continue;
                double tStar = full.MaxSkeletonTime;
                long bits = BitConverter.DoubleToInt64Bits(tStar);
                for (int u = 1; u <= 20; ++u) {
                    double mt = BitConverter.Int64BitsToDouble(bits - u);
                    if (!(mt > 0)) continue;
                    var opts = new StraightSkeleton2dOptions { MaxTime = mt };
                    var res = StraightSkeleton2d.Compute(gp, opts);
                    if (!res.Ok) continue;
                    string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
                    if (err != "") { found = $"u={u}, mt={mt:R}: {err}"; break; }
                }
                if (found != "") break;
            }
            _out.WriteLine($"SS-1 probe: {(found == "" ? "clean" : found)}");
            Assert.Equal("", found);
        }

        // C19: StraightSkeleton2d near-collision MaxTime silently produces crossing/touching TruncationLoops (Status == Success!)
        [Fact]
        public void C19_StraightSkeleton2d_NearCollisionMaxTime_TouchingOrCrossingTruncLoops()
        {
            var polys = new List<GeneralPolygon2d>();
            {
                // Square [0,10]^2 (CCW) with CW diamond hole (5,7)->(7,5)->(5,3)->(3,5) -> collision t* = 3/(1+sqrt(2)) (irrational!)
                var g1 = new GeneralPolygon2d(MakePoly((0, 0), (10, 0), (10, 10), (0, 10)));
                g1.AddHole(MakePoly((5, 7), (7, 5), (5, 3), (3, 5)), bCheckContainment: false);
                polys.Add(g1);
            }
            {
                // Tilted outer (CCW, slope 1/5) + CW diamond hole
                var g2 = new GeneralPolygon2d(MakePoly((0, 0), (10, 2), (8, 12), (-2, 10)));
                g2.AddHole(MakePoly((4, 7), (5, 6), (4, 5), (3, 6)), bCheckContainment: false);
                polys.Add(g2);
            }
            {
                // Rectangle [0,20]x[0,10] (CCW) with 2 symmetric CW diamond holes
                var g3 = new GeneralPolygon2d(MakePoly((0, 0), (20, 0), (20, 10), (0, 10)));
                g3.AddHole(MakePoly((6, 6.5), (7.5, 5), (6, 3.5), (4.5, 5)), bCheckContainment: false);
                g3.AddHole(MakePoly((14, 6.5), (15.5, 5), (14, 3.5), (12.5, 5)), bCheckContainment: false);
                polys.Add(g3);
            }
            string found = "";
            for (int pi = 0; pi < polys.Count && found == ""; ++pi) {
                var gp = polys[pi];
                var full = StraightSkeleton2d.Compute(gp);
                if (!full.Ok) continue;
                var times = full.Nodes.Where(nd => !nd.IsInputVertex && nd.Time > 0).Select(nd => nd.Time).Distinct().OrderBy(t => t).ToList();
                foreach (double tEv in times) {
                    long bits = BitConverter.DoubleToInt64Bits(tEv);
                    for (int u = 0; u <= 8; ++u) {
                        double mt = BitConverter.Int64BitsToDouble(bits - u);
                        if (!(mt > 0)) continue;
                        var opts = new StraightSkeleton2dOptions { MaxTime = mt };
                        var res = StraightSkeleton2d.Compute(gp, opts);
                        if (!res.Ok) continue;
                        string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
                        if (err != "") { found = $"poly={pi}, tEv={tEv:G10}, u={u}: {err}"; break; }
                    }
                    if (found != "") break;
                }
            }
            _out.WriteLine($"SS-2 probe: {(found == "" ? "clean" : found)}");
            Assert.Equal("", found);
        }

        // C20: Arrangement2d symmetric shallow crossing (< 1e-8 rad) misclassified collinear -> Z-detour destroys segment geometry
        [Fact]
        public void C20_Arrangement2d_SymmetricShallowCrossing_CorruptedZDetour()
        {
            var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 1.1e6, 1));
            var segs = new List<(Vector2d, Vector2d)> {
                (new Vector2d(0, 0), new Vector2d(1e6, 0)),
                (new Vector2d(0, -0.002), new Vector2d(1e6, 0.002))
            };
            foreach (var (a, b) in segs) arr.Insert(a, b);
            string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            _out.WriteLine($"A3 Z-detour: V={arr.Graph.VertexCount}, E={arr.Graph.EdgeCount}, err={err}");
            Assert.Equal("", err);
        }
    }
}
