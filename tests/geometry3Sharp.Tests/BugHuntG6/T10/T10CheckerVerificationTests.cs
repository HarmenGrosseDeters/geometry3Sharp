using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T10
{
    /// <summary>
    /// Step 2 verification for Wave T10 independent checker:
    ///  - 20 known-answer cases (4 per class across all 5 Wave T10 classes) -> 0/20 false alarms.
    ///  - 5 planted-fault probes targeting 5 separate library files (StraightSkeleton2d.Output.cs,
    ///    SnapRounding2.Build.cs, PlanarComplex.cs, Arrangement2d.cs, TriangulatedPolygonGenerator.cs)
    ///    with SHA-256 output digests.
    /// </summary>
    [Trait("Category", "BugHuntG6_T10")]
    public class T10CheckerVerificationTests
    {
        readonly ITestOutputHelper _out;
        public T10CheckerVerificationTests(ITestOutputHelper output) { _out = output; }

        static string HashStr(string s)
        {
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(Encoding.UTF8.GetBytes(s))).Replace("-", "").Substring(0, 16);
        }

        static Polygon2d MakePoly(params (double x, double y)[] pts) =>
            new Polygon2d(pts.Select(p => new Vector2d(p.x, p.y)).ToArray());

        static GeneralPolygon2d MakeRectWithHole(double ox, double oy, double w, double h, double margin)
        {
            var outer = MakePoly((ox, oy), (ox + w, oy), (ox + w, oy + h), (ox, oy + h)); // CCW
            var hole = MakePoly((ox + margin, oy + margin), (ox + margin, oy + h - margin),
                                (ox + w - margin, oy + h - margin), (ox + w - margin, oy + margin)); // CW
            var gp = new GeneralPolygon2d(outer);
            gp.AddHole(hole, bCheckContainment: false);
            return gp;
        }

        static GeneralPolygon2d MakeLShape(double ox, double oy)
        {
            return new GeneralPolygon2d(MakePoly(
                (ox, oy), (ox + 6, oy), (ox + 6, oy + 2), (ox + 2, oy + 2), (ox + 2, oy + 6), (ox, oy + 6)));
        }

        [Fact]
        public void T10_KnownAnswer20_ZeroFalseAlarms()
        {
            var failures = new List<string>();
            int passed = 0;

            void RunCase(int id, string name, Func<string> fn)
            {
                string err = fn();
                if (string.IsNullOrEmpty(err)) {
                    passed++;
                    _out.WriteLine($"[Known {id:D2}/20] PASS: {name}");
                } else {
                    failures.Add($"Known {id:D2} ({name}): {err}");
                    _out.WriteLine($"[Known {id:D2}/20] FAIL: {name} -> {err}");
                }
            }

            // 1. StraightSkeleton2d: simple rectangle (exact roof area = 24)
            RunCase(1, "StraightSkeleton2d rectangle", () => {
                var gp = new GeneralPolygon2d(MakePoly((0, 0), (6, 0), (6, 4), (0, 4)));
                var res = StraightSkeleton2d.Compute(gp);
                return T10IndependentChecker.CheckStraightSkeleton2d(gp, null, res);
            });

            // 2. StraightSkeleton2d: non-convex L-shape (reflex vertex split event)
            RunCase(2, "StraightSkeleton2d L-shape", () => {
                var gp = MakeLShape(0, 0);
                var res = StraightSkeleton2d.Compute(gp);
                return T10IndependentChecker.CheckStraightSkeleton2d(gp, null, res);
            });

            // 3. StraightSkeleton2d: square with square hole
            RunCase(3, "StraightSkeleton2d square with hole", () => {
                var gp = MakeRectWithHole(0, 0, 10, 10, 3);
                var res = StraightSkeleton2d.Compute(gp);
                return T10IndependentChecker.CheckStraightSkeleton2d(gp, null, res);
            });

            // 4. StraightSkeleton2d: truncated offset at MaxTime=0.75 on L-shape
            RunCase(4, "StraightSkeleton2d truncated MaxTime=0.75", () => {
                var gp = MakeLShape(0, 0);
                var opts = new StraightSkeleton2dOptions { MaxTime = 0.75 };
                var res = StraightSkeleton2d.Compute(gp, opts);
                if (res.TruncationLoops.Count == 0) return "expected non-empty TruncationLoops";
                return T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
            });

            // 5. SnapRounding2: crossing X segments, binary grid w=0.5
            RunCase(5, "SnapRounding2 crossing X binary grid", () => {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> { new Vector2d(0.1, 0.2), new Vector2d(4.2, 4.1), new Vector2d(0.2, 4.1), new Vector2d(4.1, 0.1) },
                    Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1, 1), new Mesh2Segment(2, 3, 2) }
                };
                var sr = SnapRounding2.Apply(inp, 0.5);
                return T10IndependentChecker.CheckSnapRounding2(inp, 0.5, -1, sr);
            });

            // 6. SnapRounding2: decimal grid (decimalPlaces=2) with square ring + interior crossing segments
            RunCase(6, "SnapRounding2 decimal grid ring + crossings", () => {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> {
                        new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 5), new Vector2d(0, 5),
                        new Vector2d(0.53, 1.04), new Vector2d(4.47, 3.96), new Vector2d(0.51, 3.94), new Vector2d(4.49, 1.02)
                    },
                    Rings = new List<Mesh2Ring> { new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1) },
                    Segments = new List<Mesh2Segment> { new Mesh2Segment(4, 5, 2), new Mesh2Segment(6, 7, 3) }
                };
                var sr = SnapRounding2.Apply(inp, 0.01, default, decimalPlaces: 2);
                return T10IndependentChecker.CheckSnapRounding2(inp, 0.01, 2, sr);
            });

            // 7. SnapRounding2: 5-segment star bundle with shared hot pixels and Heights
            RunCase(7, "SnapRounding2 star bundle with Heights", () => {
                var pts = new List<Vector2d>();
                var segs = new List<Mesh2Segment>();
                var heights = new List<double>();
                for (int k = 0; k < 5; ++k) {
                    double a = 2 * Math.PI * k / 5;
                    pts.Add(new Vector2d(3 * Math.Cos(a), 3 * Math.Sin(a)));
                    heights.Add(10.0 + k);
                }
                for (int k = 0; k < 5; ++k) segs.Add(new Mesh2Segment(k, (k + 2) % 5, k + 1));
                var inp = new ConstrainedMesh2Input { Points = pts, Segments = segs, Heights = heights };
                var sr = SnapRounding2.Apply(inp, 0.25);
                return T10IndependentChecker.CheckSnapRounding2(inp, 0.25, -1, sr);
            });

            // 8. SnapRounding2: ring with hole + exterior HoleSeed far from boundary
            RunCase(8, "SnapRounding2 nested rings with HoleSeed", () => {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> {
                        new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                        new Vector2d(3, 3), new Vector2d(3, 7), new Vector2d(7, 7), new Vector2d(7, 3)
                    },
                    Rings = new List<Mesh2Ring> {
                        new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1),
                        new Mesh2Ring(new[] { 4, 5, 6, 7 }, true, 2)
                    },
                    HoleSeeds = new List<Vector2d> { new Vector2d(5.0, 5.0) }
                };
                var sr = SnapRounding2.Apply(inp, 0.25);
                return T10IndependentChecker.CheckSnapRounding2(inp, 0.25, -1, sr);
            });

            // 9. PlanarComplex: single square (CW/CCW normalization)
            RunCase(9, "PlanarComplex single square", () => {
                var p = MakePoly((0, 0), (10, 0), (10, 8), (0, 8));
                var pc = new PlanarComplex(); pc.Add(p);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                var info = pc.FindSolidRegions(opts);
                return T10IndependentChecker.CheckPlanarComplex(new[] { p }, opts, info);
            });

            // 10. PlanarComplex: outer square + 2 disjoint holes
            RunCase(10, "PlanarComplex outer + 2 disjoint holes", () => {
                var outer = MakePoly((0, 0), (20, 0), (20, 10), (0, 10));
                var h1 = MakePoly((2, 2), (8, 2), (8, 8), (2, 8));
                var h2 = MakePoly((12, 2), (18, 2), (18, 8), (12, 8));
                var pc = new PlanarComplex(); pc.Add(outer); pc.Add(h1); pc.Add(h2);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                var info = pc.FindSolidRegions(opts);
                return T10IndependentChecker.CheckPlanarComplex(new[] { outer, h1, h2 }, opts, info);
            });

            // 11. PlanarComplex: 3-level nesting (outer -> hole -> island inside hole)
            RunCase(11, "PlanarComplex 3-level island in hole", () => {
                var outer = MakePoly((0, 0), (20, 0), (20, 20), (0, 20));
                var hole = MakePoly((2, 2), (18, 2), (18, 18), (2, 18));
                var island = MakePoly((6, 6), (14, 6), (14, 14), (6, 14));
                var pc = new PlanarComplex(); pc.Add(outer); pc.Add(hole); pc.Add(island);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                var info = pc.FindSolidRegions(opts);
                return T10IndependentChecker.CheckPlanarComplex(new[] { outer, hole, island }, opts, info);
            });

            // 12. PlanarComplex: non-convex L-shape with hole + separate triangle
            RunCase(12, "PlanarComplex L-shape with hole + separate triangle", () => {
                var l = MakeLShape(0, 0).Outer;
                var h = MakePoly((0.5, 0.5), (1.5, 0.5), (1.5, 1.5), (0.5, 1.5));
                var tri = MakePoly((10, 0), (14, 0), (12, 3));
                var pc = new PlanarComplex(); pc.Add(l); pc.Add(h); pc.Add(tri);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                var info = pc.FindSolidRegions(opts);
                return T10IndependentChecker.CheckPlanarComplex(new[] { l, h, tri }, opts, info);
            });

            // 13. Arrangement2d: simple X crossing
            RunCase(13, "Arrangement2d X crossing", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-10, -10, 10, 10));
                var segs = new List<(Vector2d, Vector2d)> {
                    (new Vector2d(0, 0), new Vector2d(4, 4)),
                    (new Vector2d(0, 4), new Vector2d(4, 0))
                };
                foreach (var (a, b) in segs) arr.Insert(a, b);
                return T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            });

            // 14. Arrangement2d: 3x3 grid of crossing segments
            RunCase(14, "Arrangement2d 3x3 grid", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 11, 11));
                var segs = new List<(Vector2d, Vector2d)>();
                for (int i = 0; i <= 3; ++i) {
                    segs.Add((new Vector2d(i * 3, 0), new Vector2d(i * 3, 9)));
                    segs.Add((new Vector2d(0, i * 3), new Vector2d(9, i * 3)));
                }
                foreach (var (a, b) in segs) arr.Insert(a, b);
                return T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            });

            // 15. Arrangement2d: overlapping axis-aligned squares
            RunCase(15, "Arrangement2d overlapping squares", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 10, 10));
                var p1 = MakePoly((0, 0), (4, 0), (4, 4), (0, 4));
                var p2 = MakePoly((2, 2), (6, 2), (6, 6), (2, 6));
                arr.Insert(p1); arr.Insert(p2);
                var segs = new List<(Vector2d, Vector2d)>();
                foreach (var poly in new[] { p1, p2 })
                    for (int i = 0; i < poly.VertexCount; ++i) segs.Add((poly[i], poly[(i + 1) % poly.VertexCount]));
                return T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            });

            // 16. Arrangement2d: collinear overlapping horizontal segments
            RunCase(16, "Arrangement2d collinear overlap", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 12, 5));
                var segs = new List<(Vector2d, Vector2d)> {
                    (new Vector2d(0, 1), new Vector2d(6, 1)),
                    (new Vector2d(3, 1), new Vector2d(9, 1)),
                    (new Vector2d(5, 0), new Vector2d(5, 3))
                };
                foreach (var (a, b) in segs) arr.Insert(a, b);
                return T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
            });

            // 17. TriangulatedPolygonGenerator: simple rectangle
            RunCase(17, "TriangulatedPolygonGenerator rectangle", () => {
                var gp = new GeneralPolygon2d(MakePoly((0, 0), (5, 0), (5, 3), (0, 3)));
                var gen = new TriangulatedPolygonGenerator { Polygon = gp };
                var mesh = gen.Generate().MakeDMesh();
                return T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
            });

            // 18. TriangulatedPolygonGenerator: non-convex L-shape with hole
            RunCase(18, "TriangulatedPolygonGenerator L-shape with hole", () => {
                var gp = MakeLShape(0, 0);
                gp.AddHole(MakePoly((0.5, 0.5), (0.5, 1.5), (1.5, 1.5), (1.5, 0.5)), bCheckContainment: false);
                var gen = new TriangulatedPolygonGenerator { Polygon = gp };
                var mesh = gen.Generate().MakeDMesh();
                return T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
            });

            // 19. TriangulatedPolygonGenerator: square with 2 holes and Subdivisions=3
            RunCase(19, "TriangulatedPolygonGenerator 2 holes Subdivisions=3", () => {
                var gp = new GeneralPolygon2d(MakePoly((0, 0), (10, 0), (10, 6), (0, 6)));
                gp.AddHole(MakePoly((1, 1), (1, 5), (4, 5), (4, 1)), bCheckContainment: false);
                gp.AddHole(MakePoly((6, 1), (6, 5), (9, 5), (9, 1)), bCheckContainment: false);
                var gen = new TriangulatedPolygonGenerator { Polygon = gp, Subdivisions = 3 };
                var mesh = gen.Generate().MakeDMesh();
                return T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
            });

            // 20. TriangulatedPolygonGenerator: UTM-shifted polygon at x=500000
            RunCase(20, "TriangulatedPolygonGenerator UTM x=500000", () => {
                var gp = MakeRectWithHole(500000, 500000, 10, 8, 2);
                var gen = new TriangulatedPolygonGenerator { Polygon = gp, Subdivisions = 2 };
                var mesh = gen.Generate().MakeDMesh();
                return T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
            });

            _out.WriteLine($"T10 Known-Answer Summary: {passed}/20 passed, {failures.Count} false alarms.");
            Assert.True(failures.Count == 0, "Known-answer false alarms:\n" + string.Join("\n", failures));
        }

        /// <summary>
        /// Step 2 planted-fault verification harness targeting 5 separate library files (1 per Wave T10 class):
        ///   P1: comp_geom/StraightSkeleton2d.Output.cs
        ///   P2: comp_geom/SnapRounding2.Build.cs
        ///   P3: curve/PlanarComplex.cs
        ///   P4: comp_geom/Arrangement2d.cs
        ///   P5: mesh_generators/TriangulatedPolygonGenerator.cs
        /// Prints SHA-256 output digests and PASS / CAUGHT verdicts for each probe.
        /// </summary>
        [Fact]
        public void T10_PlantedFaultsProbe()
        {
            var results = new List<string>();

            // P1: StraightSkeleton2d
            {
                var gp = MakeLShape(0, 0);
                var res = StraightSkeleton2d.Compute(gp);
                var sb = new StringBuilder();
                sb.Append($"{res.Status}|{res.Nodes.Count}|{res.Faces.Count}|");
                foreach (var nd in res.Nodes) sb.AppendFormat(CultureInfo.InvariantCulture, "{0:G10},{1:G10},{2:G10};", nd.Position.x, nd.Position.y, nd.Time);
                string h = HashStr(sb.ToString());
                string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, null, res);
                results.Add($"P1_StraightSkel | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P2: SnapRounding2
            {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> { new Vector2d(0.1, 0.2), new Vector2d(4.2, 4.1), new Vector2d(0.2, 4.1), new Vector2d(4.1, 0.1) },
                    Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1, 1), new Mesh2Segment(2, 3, 2) }
                };
                var sr = SnapRounding2.Apply(inp, 0.5);
                var sb = new StringBuilder();
                sb.Append($"{sr.Result.Points.Count}|{sr.Result.Segments.Count}|");
                foreach (var p in sr.Result.Points) sb.AppendFormat(CultureInfo.InvariantCulture, "{0:G10},{1:G10};", p.x, p.y);
                foreach (var s in sr.Result.Segments) sb.Append($"{s.A}-{s.B};");
                string h = HashStr(sb.ToString());
                string err = T10IndependentChecker.CheckSnapRounding2(inp, 0.5, -1, sr);
                results.Add($"P2_SnapRounding | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P3: PlanarComplex
            {
                var outer = MakePoly((0, 0), (20, 0), (20, 20), (0, 20));
                var hole = MakePoly((3, 3), (17, 3), (17, 17), (3, 17));
                var island = MakePoly((7, 7), (13, 7), (13, 13), (7, 13));
                var pc = new PlanarComplex(); pc.Add(outer); pc.Add(hole); pc.Add(island);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                var info = pc.FindSolidRegions(opts);
                string h = HashStr(string.Format(CultureInfo.InvariantCulture, "{0}|{1:G15}|{2}", info.Polygons.Count, info.Area,
                    string.Join(",", info.Polygons.Select(p => $"{p.Outer.VertexCount}:{p.Holes.Count}"))));
                string err = T10IndependentChecker.CheckPlanarComplex(new[] { outer, hole, island }, opts, info);
                results.Add($"P3_PlanarComp   | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P4: Arrangement2d
            {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 10, 10));
                var segs = new List<(Vector2d, Vector2d)> {
                    (new Vector2d(0, 0), new Vector2d(6, 6)),
                    (new Vector2d(0, 6), new Vector2d(6, 0)),
                    (new Vector2d(0, 3), new Vector2d(6, 3))
                };
                foreach (var (a, b) in segs) arr.Insert(a, b);
                var sb = new StringBuilder();
                sb.Append($"{arr.Graph.VertexCount}|{arr.Graph.EdgeCount}|");
                foreach (int e in arr.Graph.EdgeIndices()) {
                    var ev = arr.Graph.GetEdgeV(e);
                    var a = arr.Graph.GetVertex(ev.a); var b = arr.Graph.GetVertex(ev.b);
                    sb.AppendFormat(CultureInfo.InvariantCulture, "{0:G8},{1:G8}->{2:G8},{3:G8};", a.x, a.y, b.x, b.y);
                }
                string h = HashStr(sb.ToString());
                string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
                results.Add($"P4_Arrangement  | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            // P5: TriangulatedPolygonGenerator
            {
                var gp = MakeRectWithHole(0, 0, 10, 8, 2);
                var gen = new TriangulatedPolygonGenerator { Polygon = gp, Subdivisions = 2 };
                var mesh = gen.Generate().MakeDMesh();
                var sb = new StringBuilder();
                sb.Append($"{mesh.VertexCount}|{mesh.TriangleCount}|");
                foreach (int t in mesh.TriangleIndices()) {
                    var tv = mesh.GetTriangle(t);
                    sb.Append($"{tv.a},{tv.b},{tv.c};");
                }
                string h = HashStr(sb.ToString());
                string err = T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
                results.Add($"P5_TriPolyGen   | hash={h} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
            }

            foreach (var r in results) _out.WriteLine(r);
        }
    }
}
