using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T10
{
    /// <summary>
    /// Step 3 fixed-seed everyday random campaign (seed=20261226) for Wave T10:
    ///   1. StraightSkeleton2d
    ///   2. SnapRounding2
    ///   3. PlanarComplex
    ///   4. Arrangement2d
    ///   5. TriangulatedPolygonGenerator
    /// Checked with exact fractions, areas that add up, and brute force over all pairs.
    /// Includes per-case timeout, refusal-reason accounting, and a separate 1-line NaN/extreme probe.
    /// </summary>
    [Trait("Category", "BugHuntG6_T10")]
    public class T10RandomCampaignTests
    {
        readonly ITestOutputHelper _out;
        public T10RandomCampaignTests(ITestOutputHelper output) { _out = output; }

        enum OutcomeKind { Right, Refused, TimedOut, SilentlyWrong }
        struct CaseOutcome
        {
            public OutcomeKind Kind;
            public string Category;
            public string Detail;
            public static CaseOutcome Ok() => new CaseOutcome { Kind = OutcomeKind.Right };
            public static CaseOutcome Refused(string reason) => new CaseOutcome { Kind = OutcomeKind.Refused, Category = reason };
            public static CaseOutcome Silent(string cat, string detail) => new CaseOutcome { Kind = OutcomeKind.SilentlyWrong, Category = cat, Detail = detail };
        }

        sealed class CampaignStats
        {
            public int Run, Right, Refused, TimedOut, SilentlyWrong;
            public readonly Dictionary<string, int> RefusalReasons = new Dictionary<string, int>();
            public readonly Dictionary<string, int> SilentCats = new Dictionary<string, int>();
            public readonly List<string> SilentSamples = new List<string>();

            public void Record(string caseName, CaseOutcome o)
            {
                Run++;
                if (o.Kind == OutcomeKind.Right) Right++;
                else if (o.Kind == OutcomeKind.TimedOut) TimedOut++;
                else if (o.Kind == OutcomeKind.Refused) {
                    Refused++;
                    string k = o.Category ?? "Unknown";
                    RefusalReasons[k] = RefusalReasons.TryGetValue(k, out int c) ? c + 1 : 1;
                } else {
                    SilentlyWrong++;
                    string k = o.Category ?? "Unknown";
                    SilentCats[k] = SilentCats.TryGetValue(k, out int c) ? c + 1 : 1;
                    if (SilentSamples.Count < 40)
                        SilentSamples.Add($"  [{k}] {caseName}: {o.Detail}");
                }
            }
        }

        static double Rand(Random rng, double lo, double hi) => lo + (hi - lo) * rng.NextDouble();
        static string Short(string s) => string.IsNullOrEmpty(s) ? "" : (s.Length > 80 ? s.Substring(0, 80) : s);

        static void ExecWithTimeout(CampaignStats stats, string name, Func<CaseOutcome> fn, int timeoutMs = 8000)
        {
            var task = Task.Run(() => {
                try { return fn(); }
                catch (Exception ex) { return CaseOutcome.Refused($"THREW:{ex.GetType().Name}:{Short(ex.Message)}"); }
            });
            if (!task.Wait(timeoutMs)) {
                stats.Record(name, new CaseOutcome { Kind = OutcomeKind.TimedOut, Category = "Timeout" });
                return;
            }
            stats.Record(name, task.Result);
        }

        static Polygon2d MakeStarPolygon(Random rng, double cx, double cy, double rMin, double rMax, int n)
        {
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double ang = 2.0 * Math.PI * i / n + Rand(rng, -0.15, 0.15) * (2.0 * Math.PI / n);
                double r = Rand(rng, rMin, rMax);
                pts[i] = new Vector2d(cx + r * Math.Cos(ang), cy + r * Math.Sin(ang));
            }
            return new Polygon2d(pts);
        }

        static Polygon2d MakePoly(params (double x, double y)[] pts) =>
            new Polygon2d(pts.Select(p => new Vector2d(p.x, p.y)).ToArray());

        [Fact]
        public void T10_RunFullRandomCampaign()
        {
            var stats = new CampaignStats();
            const int SeedBase = 20261226;

            RunStraightSkeletonCampaign(stats, SeedBase + 100);
            RunSnapRoundingCampaign(stats, SeedBase + 300);
            RunPlanarComplexCampaign(stats, SeedBase + 500);
            RunArrangement2dCampaign(stats, SeedBase + 700);
            RunTriangulatedPolyCampaign(stats, SeedBase + 900);

            _out.WriteLine($"=== Wave T10 Full Random Campaign (seed={SeedBase}) ===");
            _out.WriteLine($"run={stats.Run} right={stats.Right} refused={stats.Refused} timedOut={stats.TimedOut} silentlyWrong={stats.SilentlyWrong}");
            if (stats.RefusalReasons.Count > 0) {
                _out.WriteLine("Refused by reason:");
                foreach (var kv in stats.RefusalReasons.OrderByDescending(x => x.Value))
                    _out.WriteLine($"  {kv.Value,4}x  {kv.Key}");
            }
            if (stats.SilentCats.Count > 0) {
                _out.WriteLine("Silently wrong by category:");
                foreach (var kv in stats.SilentCats.OrderByDescending(x => x.Value))
                    _out.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                _out.WriteLine("Samples:");
                foreach (var s in stats.SilentSamples) _out.WriteLine(s);
            }

            RunNanExtremeProbe();
        }

        // ---------------- 1. StraightSkeleton2d ----------------
        void RunStraightSkeletonCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 45; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"StraightSkeleton_{seed}", () => {
                    var rng = new Random(seed);
                    bool shifted = (i % 9 == 0);
                    double ox = shifted ? 500000.0 : Rand(rng, -50, 50);
                    double oy = Rand(rng, -50, 50);
                    int n = rng.Next(4, 12);
                    var outer = MakeStarPolygon(rng, ox, oy, 4.0, 10.0, n);
                    bool outerCW = (i % 4 == 0);
                    if (outerCW) outer.Reverse(); // test CW outer input normalization
                    var gp = new GeneralPolygon2d(outer);
                    if (i % 3 == 0) {
                        var hole = MakeStarPolygon(rng, ox, oy, 0.8, 2.0, rng.Next(3, 7));
                        // GeneralPolygon2d.AddHole requires hole to have opposite orientation to outer
                        if (!outerCW) hole.Reverse();
                        gp.AddHole(hole, bCheckContainment: false);
                    }
                    var opts = new StraightSkeleton2dOptions();
                    if (i % 5 == 2) opts.MaxTime = Rand(rng, 0.3, 1.5);

                    var res = StraightSkeleton2d.Compute(gp, opts);
                    if (!res.Ok) return CaseOutcome.Refused($"StraightSkeleton:{res.Status}:{Short(res.FailureReason)}");
                    string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("StraightSkeleton_Mismatch", err);
                });
            }

            // Targeted probe: MaxTime just below collapse / collision time (SS-1 & SS-2)
            ExecWithTimeout(stats, "StraightSkeleton_NearCollapseTruncation", () => {
                // Acute/obtuse triangle with MaxTime stepped 1-3 ulps below exact inradius
                var tri = MakePoly((0, 0), (100, 51), (2, 49));
                var gp = new GeneralPolygon2d(tri);
                var full = StraightSkeleton2d.Compute(gp);
                if (!full.Ok) return CaseOutcome.Refused($"SS_Full:{full.Status}");
                double tStar = full.MaxSkeletonTime;
                for (int ulps = 1; ulps <= 5; ++ulps) {
                    double mt = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(tStar) - ulps);
                    var opts = new StraightSkeleton2dOptions { MaxTime = mt };
                    var res = StraightSkeleton2d.Compute(gp, opts);
                    if (!res.Ok) continue;
                    string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
                    if (err != "") return CaseOutcome.Silent("StraightSkeleton_NearCollapseTruncLoop", $"ulps={ulps}: {err}");
                }
                return CaseOutcome.Ok();
            });

            // Targeted probe: tilted outer polygon + diamond hole at MaxTime just below collision t*
            ExecWithTimeout(stats, "StraightSkeleton_NearHoleCollisionTruncation", () => {
                var outer = MakePoly((0, 0), (10, 2), (8, 12), (-2, 10));
                var hole = MakePoly((4, 7), (5, 6), (4, 5), (3, 6)); // CW hole opposite CCW outer
                var gp = new GeneralPolygon2d(outer);
                gp.AddHole(hole, bCheckContainment: false);
                var full = StraightSkeleton2d.Compute(gp);
                if (!full.Ok) return CaseOutcome.Refused($"SS_HoleFull:{full.Status}");
                // Check near each internal event time
                var times = full.Nodes.Where(nd => !nd.IsInputVertex && nd.Time > 0).Select(nd => nd.Time).Distinct().OrderBy(t => t).ToList();
                foreach (double tEv in times) {
                    for (int ulps = 1; ulps <= 3; ++ulps) {
                        double mt = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(tEv) - ulps);
                        if (!(mt > 0)) continue;
                        var opts = new StraightSkeleton2dOptions { MaxTime = mt };
                        var res = StraightSkeleton2d.Compute(gp, opts);
                        if (!res.Ok) continue;
                        string err = T10IndependentChecker.CheckStraightSkeleton2d(gp, opts, res);
                        if (err != "") return CaseOutcome.Silent("StraightSkeleton_NearHoleCollision", $"tEv={tEv:G8} ulps={ulps}: {err}");
                    }
                }
                return CaseOutcome.Ok();
            });
        }

        // ---------------- 2. SnapRounding2 ----------------
        void RunSnapRoundingCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 45; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"SnapRounding_{seed}", () => {
                    var rng = new Random(seed);
                    bool shifted = (i % 7 == 0);
                    bool decMode = (i % 3 == 0);
                    int decPlaces = decMode ? (shifted ? 3 : rng.Next(1, 4)) : -1;
                    double tol = decMode ? Math.Pow(10.0, -decPlaces) : (i % 4 == 1 ? 0.3 : 0.25);
                    double ox = shifted ? 500000.0 : Rand(rng, -20, 20);
                    double oy = Rand(rng, -20, 20);
                    int nSegs = rng.Next(6, 18);

                    var pts = new List<Vector2d>();
                    var segs = new List<Mesh2Segment>();
                    var heights = (i % 4 == 0) ? new List<double>() : null;
                    for (int k = 0; k < nSegs; ++k) {
                        int a = pts.Count;
                        pts.Add(new Vector2d(ox + Rand(rng, -5, 5), oy + Rand(rng, -5, 5)));
                        int b = pts.Count;
                        pts.Add(new Vector2d(ox + Rand(rng, -5, 5), oy + Rand(rng, -5, 5)));
                        segs.Add(new Mesh2Segment(a, b, k + 1));
                        if (heights != null) { heights.Add(Rand(rng, 0, 10)); heights.Add(Rand(rng, 0, 10)); }
                    }
                    var inp = new ConstrainedMesh2Input { Points = pts, Segments = segs, Heights = heights };
                    var sr = SnapRounding2.Apply(inp, tol, default, decPlaces);
                    string err = T10IndependentChecker.CheckSnapRounding2(inp, tol, decPlaces, sr);
                    if (err != "") return CaseOutcome.Silent("SnapRounding_Mismatch", err);

                    // Differential fast-path equivalence check on every 5th case
                    if (i % 5 == 0) {
                        var srRef = SnapRounding2.ApplyWithOptions(inp, tol, disableIncrementalForTests: true, default, decPlaces);
                        if (sr.Result.Points.Count != srRef.Result.Points.Count || sr.Result.Segments.Count != srRef.Result.Segments.Count)
                            return CaseOutcome.Silent("SnapRounding_IncrementalDiff", $"pts={sr.Result.Points.Count}/{srRef.Result.Points.Count}, segs={sr.Result.Segments.Count}/{srRef.Result.Segments.Count}");
                    }
                    return CaseOutcome.Ok();
                });
            }

            // Targeted probe SR-1: collinearly-snapping segment extending over a HoleSeed
            ExecWithTimeout(stats, "SnapRounding_CollinearSweptSeed", () => {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> { new Vector2d(0.4, 0.0), new Vector2d(1.6, 0.0) },
                    Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1, 1) },
                    HoleSeeds = new List<Vector2d> { new Vector2d(0.2, 0.0) }
                };
                var sr = SnapRounding2.Apply(inp, 1.0);
                string err = T10IndependentChecker.CheckSnapRounding2(inp, 1.0, -1, sr);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("SnapRounding_CollinearSweptSeed", err);
            });

            // Targeted probe SR-4: zero-length segment (s.A == s.B)
            ExecWithTimeout(stats, "SnapRounding_ZeroLengthSegment", () => {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> { new Vector2d(0.1, 0.1), new Vector2d(3.0, 0.1) },
                    Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 0, 1), new Mesh2Segment(0, 1, 2) }
                };
                var sr = SnapRounding2.Apply(inp, 1.0);
                string err = T10IndependentChecker.CheckSnapRounding2(inp, 1.0, -1, sr);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("SnapRounding_ZeroLengthSegEmitted", err);
            });
        }

        // ---------------- 3. PlanarComplex ----------------
        void RunPlanarComplexCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 45; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"PlanarComplex_{seed}", () => {
                    var rng = new Random(seed);
                    bool shifted = (i % 7 == 0);
                    double ox = shifted ? 500000.0 : Rand(rng, -50, 50);
                    double oy = Rand(rng, -50, 50);
                    bool smallScale = (i % 9 == 4); // radius ~0.04 with default tol=0.1!
                    double sc = smallScale ? 0.004 : 1.0;

                    var loops = new List<Polygon2d>();
                    var outer = MakeStarPolygon(rng, ox, oy, 8.0 * sc, 12.0 * sc, rng.Next(5, 10));
                    if (i % 2 == 0) outer.Reverse();
                    loops.Add(outer);

                    if (i % 3 != 0) {
                        var hole = MakeStarPolygon(rng, ox, oy, 3.0 * sc, 5.5 * sc, rng.Next(4, 8));
                        if (i % 4 == 0) hole.Reverse();
                        loops.Add(hole);
                        if (i % 6 == 1) {
                            var island = MakeStarPolygon(rng, ox, oy, 0.8 * sc, 1.8 * sc, rng.Next(3, 6));
                            loops.Add(island);
                        }
                    }

                    var pc = new PlanarComplex();
                    foreach (var l in loops) pc.Add(l);
                    var opts = smallScale
                        ? PlanarComplex.FindSolidsOptions.Default
                        : new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                    var info = pc.FindSolidRegions(opts);
                    string err = T10IndependentChecker.CheckPlanarComplex(loops, opts, info);
                    if (err != "") return CaseOutcome.Silent("PlanarComplex_Mismatch", err);
                    if (smallScale) {
                        // Also check area loss from default SimplifyDeviationTolerance=0.1 on small polygons!
                        double exactOuter = 0.5 * T10IndependentChecker.IndRat.Abs(T10IndependentChecker.ExactPolygonTwiceArea(outer.Vertices)).ToDouble();
                        double exactHole = loops.Count > 1 ? 0.5 * T10IndependentChecker.IndRat.Abs(T10IndependentChecker.ExactPolygonTwiceArea(loops[1].Vertices)).ToDouble() : 0;
                        double expA = exactOuter - exactHole;
                        if (info.Area < 0.5 * expA || info.Area > 1.5 * expA)
                            return CaseOutcome.Silent("PlanarComplex_DefaultSimplifyCollapsesSmallLoop", $"area={info.Area:G6} vs exact={expA:G6} (outer diam~{20 * sc:G4})");
                    }
                    return CaseOutcome.Ok();
                });
            }

            // Targeted probe P3: touching hole + island with TrustOrientations=true
            ExecWithTimeout(stats, "PlanarComplex_TouchingHoleWithIsland", () => {
                var outer = MakePoly((0, 0), (0, 100), (100, 100), (100, 0)); // CW
                var hole = MakePoly((0, 10), (90, 10), (90, 90), (0, 90)); // CCW, touches x=0
                var island = MakePoly((20, 20), (20, 80), (80, 80), (80, 20)); // CW inside hole
                var pc = new PlanarComplex(); pc.Add(outer); pc.Add(hole); pc.Add(island);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false, TrustOrientations = true };
                var info = pc.FindSolidRegions(opts);
                // Check if island was inverted into a hole of hole!
                if (info.Polygons.Any(gp => gp.Holes.Count > 0 && gp.Outer.VertexCount == 4 && Math.Abs(gp.Outer.Area - 7200) < 1))
                    return CaseOutcome.Silent("PlanarComplex_TouchingHoleInvertsIsland", $"Solids={info.Polygons.Count}, Area={info.Area}, HolesAsSolids={info.HolesAsSolids.Count} (island inverted into hole of touching hole!)");
                return CaseOutcome.Ok();
            });

            // Targeted probe P4: 1-vertex and 2-vertex degenerate loops inside outer
            ExecWithTimeout(stats, "PlanarComplex_DegenerateHoleLoop", () => {
                var outer = MakePoly((0, 0), (10, 0), (10, 10), (0, 10));
                var degen = new Polygon2d(new[] { new Vector2d(2, 5), new Vector2d(8, 5) });
                var pc = new PlanarComplex(); pc.Add(outer); pc.Add(degen);
                var opts = new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false };
                var info = pc.FindSolidRegions(opts);
                string err = T10IndependentChecker.CheckPlanarComplex(new[] { outer, degen }, opts, info);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("PlanarComplex_DegenerateLoopAccepted", err);
            });
        }

        // ---------------- 4. Arrangement2d ----------------
        void RunArrangement2dCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 45; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"Arrangement2d_{seed}", () => {
                    var rng = new Random(seed);
                    bool shifted = (i % 7 == 0);
                    double ox = shifted ? 500000.0 : Rand(rng, -20, 20);
                    double oy = Rand(rng, -20, 20);
                    var arr = new Arrangement2d(new AxisAlignedBox2d(ox - 15, oy - 15, ox + 15, oy + 15));
                    var segs = new List<(Vector2d, Vector2d)>();
                    int nSegs = rng.Next(5, 16);
                    for (int k = 0; k < nSegs; ++k) {
                        var a = new Vector2d(ox + Rand(rng, -8, 8), oy + Rand(rng, -8, 8));
                        var b = new Vector2d(ox + Rand(rng, -8, 8), oy + Rand(rng, -8, 8));
                        if ((b - a).Length < 0.05) continue;
                        segs.Add((a, b));
                        arr.Insert(a, b);
                    }
                    // Add an exact T-junction on every 4th case
                    if (i % 4 == 1 && segs.Count > 0) {
                        var (sa, sb) = segs[0];
                        Vector2d mid = (1.0 / 3.0) * sa + (2.0 / 3.0) * sb;
                        Vector2d end = mid + new Vector2d(Rand(rng, -3, 3), Rand(rng, -3, 3));
                        segs.Add((mid, end));
                        arr.Insert(mid, end);
                    }
                    string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("Arrangement2d_Mismatch", err);
                });
            }

            // Targeted probe A1: unsnapped intersection search vs snapped endpoint -> proper crossing
            ExecWithTimeout(stats, "Arrangement2d_SnapCrossing", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -12, 12, 2));
                var segs = new List<(Vector2d, Vector2d)> {
                    (new Vector2d(0, 0), new Vector2d(0, -1)),
                    (new Vector2d(1, 1e-6), new Vector2d(1, -10)),
                    (new Vector2d(0, 5e-6), new Vector2d(10, 5e-6))
                };
                foreach (var (a, b) in segs) arr.Insert(a, b);
                string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("Arrangement2d_UnsnappedSearchCrossing", err);
            });

            // Targeted probe A3: shallow-angle crossing (< 1e-8 rad) missed or corrupted
            ExecWithTimeout(stats, "Arrangement2d_ShallowCrossing", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 1.1e6, 1));
                var segs = new List<(Vector2d, Vector2d)> {
                    (new Vector2d(0, 0), new Vector2d(1e6, 0)),
                    (new Vector2d(0, -0.001), new Vector2d(1.02e6, 0.003))
                };
                foreach (var (a, b) in segs) arr.Insert(a, b);
                string err = T10IndependentChecker.CheckArrangement2d(segs, arr.VertexSnapTol, arr);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("Arrangement2d_ShallowCrossingMissed", err);
            });

            // Targeted probe A5: VertexSnapTol = 0 on unit square
            ExecWithTimeout(stats, "Arrangement2d_ZeroSnapTol", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-2, -2, 4, 4)) { VertexSnapTol = 0 };
                var sq = MakePoly((0, 0), (2, 0), (2, 2), (0, 2));
                arr.Insert(sq);
                var segs = Enumerable.Range(0, 4).Select(k => (sq[k], sq[(k + 1) % 4])).ToList();
                string err = T10IndependentChecker.CheckArrangement2d(segs, 0, arr);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("Arrangement2d_ZeroSnapTolCorruptsSquare", err);
            });
        }

        // ---------------- 5. TriangulatedPolygonGenerator ----------------
        void RunTriangulatedPolyCampaign(CampaignStats stats, int baseSeed)
        {
            for (int i = 0; i < 45; ++i) {
                int seed = baseSeed + i;
                ExecWithTimeout(stats, $"TriPolyGen_{seed}", () => {
                    var rng = new Random(seed);
                    bool shifted = (i % 7 == 0);
                    double ox = shifted ? 500000.0 : Rand(rng, -50, 50);
                    double oy = Rand(rng, -50, 50);
                    var outer = MakeStarPolygon(rng, ox, oy, 4.0, 10.0, rng.Next(4, 14));
                    var gp = new GeneralPolygon2d(outer);
                    if (i % 3 == 0) {
                        var hole = MakeStarPolygon(rng, ox, oy, 0.8, 2.2, rng.Next(3, 8));
                        hole.Reverse();
                        gp.AddHole(hole, bCheckContainment: false);
                    }
                    bool cw = (i % 5 == 4); // explicitly test Clockwise=true!
                    int subdiv = (i % 4 == 0) ? rng.Next(2, 5) : 1;
                    var gen = new TriangulatedPolygonGenerator {
                        Polygon = gp,
                        Subdivisions = subdiv,
                        Clockwise = cw
                    };
                    var mesh = gen.Generate().MakeDMesh();
                    string err = T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
                    return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent(cw ? "TriPolyGen_ClockwiseIgnored" : "TriPolyGen_Mismatch", err);
                });
            }

            // Targeted probe T2: shifted-coordinate CDT + restoring original[v] flips a triangle CW!
            ExecWithTimeout(stats, "TriPolyGen_ShiftRestoreInvertedTri", () => {
                var poly = MakePoly((0, 0), (100000, 0), (500000, 500000), (100000, 500000), (1000, 1000 - 1.5e-11));
                var gp = new GeneralPolygon2d(poly);
                var gen = new TriangulatedPolygonGenerator { Polygon = gp };
                var mesh = gen.Generate().MakeDMesh();
                string err = T10IndependentChecker.CheckTriangulatedPolygonGenerator(gp, gen, mesh);
                return err == "" ? CaseOutcome.Ok() : CaseOutcome.Silent("TriPolyGen_ShiftRestoreInvertsTri", err);
            });
        }

        void RunNanExtremeProbe()
        {
            var notes = new List<string>();
            void Try(string name, Func<string> f) { try { notes.Add($"{name}={f()}"); } catch (Exception ex) { notes.Add($"{name}=THREW:{ex.GetType().Name}"); } }

            var nanPoly = new GeneralPolygon2d(MakePoly((double.NaN, 0), (1, 0), (0, 1)));
            Try("StraightSkeleton", () => StraightSkeleton2d.Compute(nanPoly).Status.ToString());
            Try("SnapRounding(NaN)", () => {
                var inp = new ConstrainedMesh2Input { Points = new List<Vector2d> { new Vector2d(double.NaN, 0), new Vector2d(1, 0) }, Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1) } };
                return SnapRounding2.Apply(inp, 0.1).Result.Points.Count.ToString();
            });
            Try("SnapRounding(Heights1e-170)", () => {
                var inp = new ConstrainedMesh2Input {
                    Points = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(2e-170, 2e-170), new Vector2d(0, 2e-170), new Vector2d(2e-170, 0) },
                    Segments = new List<Mesh2Segment> { new Mesh2Segment(0, 1), new Mesh2Segment(2, 3) },
                    Heights = new List<double> { 0, 1, 0, 1 }
                };
                var sr = SnapRounding2.Apply(inp, 1e-175);
                return $"Heights[{sr.Result.Heights.Count - 1}]={sr.Result.Heights[sr.Result.Heights.Count - 1]}";
            });
            Try("PlanarComplex(NaN)", () => {
                var pc = new PlanarComplex(); pc.Add(nanPoly.Outer);
                var info = pc.FindSolidRegions(new PlanarComplex.FindSolidsOptions { SimplifyDeviationTolerance = 0, WantCurveSolids = false });
                return $"Polys={info.Polygons.Count},Area={info.Area}";
            });
            Try("Arrangement2d(NaN)", () => {
                var arr = new Arrangement2d(new AxisAlignedBox2d(-1, -1, 2, 2));
                arr.Insert(new Vector2d(double.NaN, 0), new Vector2d(1, 0));
                return $"V={arr.Graph.VertexCount},E={arr.Graph.EdgeCount}";
            });
            Try("TriPolyGen(NaN)", () => new TriangulatedPolygonGenerator { Polygon = nanPoly }.Generate().MakeDMesh().TriangleCount.ToString());
            Try("TriPolyGen(1e-40_UV)", () => {
                var tiny = new GeneralPolygon2d(MakePoly((0, 0), (1e-40, 0), (1e-40, 1e-40), (0, 1e-40)));
                var m = new TriangulatedPolygonGenerator { Polygon = tiny }.Generate().MakeDMesh();
                return $"T={m.TriangleCount},UV0={m.GetVertexUV(0)}";
            });

            _out.WriteLine("NaN/Extreme probe (not findings): " + string.Join(", ", notes));
        }
    }
}
