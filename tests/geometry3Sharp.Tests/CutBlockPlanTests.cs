using System;
using System.Collections.Generic;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary> Step B of docs/internal/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md (section 8): planned cut blocks with a column cutter and a plan-time reach check. </summary>
    public class CutBlockPlanTests
    {
        readonly ITestOutputHelper _out;
        public CutBlockPlanTests(ITestOutputHelper o) { _out = o; }

        /// <summary> one 1 km tile whose heights are <paramref name="f"/>(x, y) at the sample points, plus <paramref name="datum"/> </summary>
        static DgmTileStore Terrain(Func<int, int, double> f, double datum = 0.0)
        {
            int n = DgmTileStore.TileSize;
            var raw = new float[n * n];
            for (int row = 0; row < n; ++row)
                for (int x = 0; x < n; ++x)
                    raw[row * n + x] = (float)(f(x, n - 1 - row) + datum);
            var s = DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "procedural");
            s.DigMode = DigMode.ExactBoolean;
            return s;
        }

        /// <summary> the top surface of the chunk solids at a plan point, from the grid samples and the chunks' triangle split, independent of the mesh code </summary>
        static double GroundAt(DgmTileStore s, double x, double y)
        {
            double u = x - 0.5, v = y - 0.5;
            int i = (int)Math.Floor(u), j = (int)Math.Floor(v);
            double fx = u - i, fy = v - j;
            double zb = s.ZMin + 0.5;
            double H(int a, int b) => Math.Max(zb, s.CellHeight(a, b));
            double h00 = H(i, j), h10 = H(i + 1, j), h11 = H(i + 1, j + 1), h01 = H(i, j + 1);
            return fx >= fy ? h00 + fx * (h10 - h00) + fy * (h11 - h10) : h00 + fx * (h11 - h01) + fy * (h01 - h00);
        }

        // B1: a ridge 0.2 m above the reach top, inside the reach tolerance: the old cutter (top at the reach) is refused, the column cutter is accepted and leaves no roof
        [Fact]
        public void B1_RidgeJustAboveReach_ColumnCutterAccepted_OldCutterRefused()
        {
            const double floor = 30, reach = 50, rIn = 5, rOut = 40, tanB = 1.0;
            Func<int, int, double> f = (x, y) => x >= 548 && x <= 552 ? reach + 0.2 : 45.0;
            var old = Terrain(f);
            old.Carve(500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, floor, reach - floor, tanB, out _);
            Assert.True(old.DigLog[^1].Refused, "canary: the old cutter must see the roof: " + old.DigLog[^1]);

            var s = Terrain(f);
            var chk = CutBlockPlan.CheckBlock(s, 500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, reach, floor, 25.0, tanB);
            _out.WriteLine($"slice max z {string.Join(", ", chk.SliceMaxZ)}");
            Assert.True(chk.Accepted);
            foreach (double fl in chk.SliceFloors) {
                s.Carve(500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, fl, CutBlockPlan.ColumnWindow(fl, reach), tanB, out _);
                var rec = s.DigLog[^1];
                _out.WriteLine(rec.ToString());
                Assert.False(rec.Refused, rec.Reason);
                Assert.False(rec.FellBack, rec.Reason);
                Assert.True(rec.ExactRemovedM3 > 0);
            }
            Assert.Equal(0, s.ExactWorld.WorldOverhangColumns());
            // the ridge at r = 50 lies over the batter face, which rises from rOut at tanB: it is cut down to that plane, and nothing above the reach remains in the footprint
            Assert.True(GroundAt(s, 550.5, 500.5) <= floor + (50.0 - rOut) * tanB + 0.01, "the ridge is cut down to the batter plane");
        }

        // B2: strips that share their edges cut the same volume as one cut of the whole slice and leave nothing above the floor
        [Fact]
        public void B2_StripsTileTheSlice()
        {
            const double floor = 40, reach = 50, rIn = 5, rOut = 40, tanB = 1.0, a0 = -0.4, a1 = 0.4;
            var whole = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            whole.Carve(500.5, 500.5, 0.0, -a0, a1, rIn, rOut, floor, CutBlockPlan.ColumnWindow(floor, reach), tanB, out _);
            double vWhole = whole.DigLog[^1].ExactRemovedM3;

            var strips = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            double[] e = CutBlockPlan.StripEdges(a0, a1, 4);
            double sum = 0;
            for (int i = 0; i + 1 < e.Length; ++i) {
                // axis 0, lo = -start, hi = e[i+1]; every strip after the first starts StripOverlapRad before its edge, inside the ground the previous strip removed
                double start = i == 0 ? e[i] : e[i] - CutBlockPlan.StripOverlapRad;
                strips.Carve(500.5, 500.5, 0.0, -start, e[i + 1], rIn, rOut, floor, CutBlockPlan.ColumnWindow(floor, reach), tanB, out _);
                var rec = strips.DigLog[^1];
                Assert.True(rec.Clean && !rec.Refused && !rec.FellBack, rec.ToString());
                sum += rec.ExactRemovedM3;
            }
            _out.WriteLine($"whole {vWhole:R} strips {sum:R} rel {(sum - vWhole) / vWhole:E2}");
            // both cutters are chord polygons with segments of at most 2 degrees; the strips' shorter intervals get finer chords, so they cut slightly more,
            // by at most the chord loss of a 2-degree segment (relative theta^2 / 12, about 1.0e-4). The pre-registered 1e-9 ignored the chords (doc section 8).
            double chordLoss = Math.Pow(2.0 * Math.PI / 180.0, 2) / 12.0;
            Assert.InRange((sum - vWhole) / vWhole, 0.0, chordLoss);
            Assert.Equal(0, strips.ExactWorld.WorldOverhangColumns());
            // nothing above the floor inside the ring; the grid view interpolates between 1 m samples, so stay 2 m inside every edge
            for (double r = rIn + 2; r <= rOut - 2; r += 1.0)
                for (double a = a0 + 2.0 / r; a <= a1 - 2.0 / r; a += 0.01) {
                    double x = 500.5 + r * Math.Cos(a), y = 500.5 + r * Math.Sin(a);
                    Assert.True(strips.SampleHeight(x, y) <= floor + 0.01, $"left above the floor at r {r} a {a}");
                }
        }

        // B3: the footprint maximum equals a brute-force maximum over the vertices inside and 1 cm samples along the boundary, and is never below it
        [Fact]
        public void B3_FootprintMaxZ_MatchesBruteForce()
        {
            var rnd = new Random(12345);
            var s = Terrain((x, y) => 50 + 6 * Math.Sin(x * 0.37) * Math.Cos(y * 0.23) + 3 * Math.Sin((x + 2 * y) * 0.71));
            int vertexOnly = 0;
            for (int trial = 0; trial < 50; ++trial) {
                double px = 300 + rnd.NextDouble() * 400, py = 300 + rnd.NextDouble() * 400;
                double axis = rnd.NextDouble() * 2 * Math.PI, half = 0.05 + rnd.NextDouble() * 0.5;
                double rIn = 1 + rnd.NextDouble() * 3, rOut = rIn + 1 + rnd.NextDouble() * 8;
                var poly = CutBlockPlan.CutterFootprint(px, py, axis, half, half, rIn, rOut, 40, 2.0, 1.5, s.ZMin);
                double got = CutBlockPlan.FootprintMaxZ(s, poly);
                Assert.Equal(got, CutBlockPlan.FootprintMaxZ(s, poly));   // repeatable

                double brute = double.NegativeInfinity, vertBest = double.NegativeInfinity;
                double xmin = double.MaxValue, xmax = double.MinValue, ymin = double.MaxValue, ymax = double.MinValue;
                foreach (var p in poly) { xmin = Math.Min(xmin, p.x); xmax = Math.Max(xmax, p.x); ymin = Math.Min(ymin, p.y); ymax = Math.Max(ymax, p.y); }
                for (int gx = (int)Math.Floor(xmin - 0.5); gx <= (int)Math.Ceiling(xmax - 0.5); ++gx)
                    for (int gy = (int)Math.Floor(ymin - 0.5); gy <= (int)Math.Ceiling(ymax - 0.5); ++gy) {
                        var q = new Vector2d(gx + 0.5, gy + 0.5);
                        if (!InsidePoly(poly, q)) continue;
                        double z = GroundAt(s, q.x, q.y);
                        brute = Math.Max(brute, z); vertBest = Math.Max(vertBest, z);
                    }
                for (int i = 0; i < poly.Count; ++i) {
                    Vector2d a = poly[i], c = poly[(i + 1) % poly.Count];
                    int steps = Math.Max(1, (int)Math.Ceiling(a.Distance(c) / 0.01));
                    for (int k = 0; k <= steps; ++k) {
                        Vector2d q = a + (c - a) * ((double)k / steps);
                        brute = Math.Max(brute, GroundAt(s, q.x, q.y));
                    }
                }
                if (brute > vertBest + 0.01) vertBest = double.NaN;   // this footprint has its maximum on the boundary
                if (double.IsNaN(vertBest)) vertexOnly++;
                Assert.True(got >= brute - 1e-9, $"trial {trial}: {got} below brute force {brute}");
                Assert.True(got <= brute + 0.05, $"trial {trial}: {got} above brute force {brute}");   // slope below 10 m/m, samples 1 cm apart
            }
            _out.WriteLine($"footprints whose maximum lies on the boundary: {vertexOnly} of 50");
            Assert.True(vertexOnly >= 10, "the trials must reach boundary maxima, or a vertex-only mutant survives");
        }

        static bool InsidePoly(List<Vector2d> poly, Vector2d p)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                Vector2d a = poly[i], c = poly[j];
                if ((a.y > p.y) != (c.y > p.y) && p.x < (c.x - a.x) * (p.y - a.y) / (c.y - a.y) + a.x) inside = !inside;
            }
            return inside;
        }

        // B4: a face 15 m above the reach is rejected at plan time and nothing is dug; the lower slices are flagged too
        [Fact]
        public void B4_TallFaceAboveReach_RejectedAtPlanTime()
        {
            const double floor = 30, reach = 50, rIn = 5, rOut = 40, tanB = 1.0;
            var s = Terrain((x, y) => x >= 555 ? 65.0 : 45.0);
            var chk = CutBlockPlan.CheckBlock(s, 500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, reach, floor, 10.0, tanB);
            _out.WriteLine($"floors {string.Join(", ", chk.SliceFloors)} max {string.Join(", ", chk.SliceMaxZ)}");
            Assert.False(chk.Accepted);
            // the upper slice's footprint ends before the face; the lower slice's batter reaches under it
            Assert.Equal(1, chk.FirstUnreachableSlice);
            Assert.True(chk.SliceMaxZ[0] <= reach + CutBlockPlan.ReachToleranceM && chk.SliceMaxZ[1] > reach + CutBlockPlan.ReachToleranceM);
            Assert.Empty(s.DigLog);
            // the same face 0.3 m above the reach (inside the tolerance) is accepted
            var low = Terrain((x, y) => x >= 555 ? reach + 0.3 : 45.0);
            Assert.True(CutBlockPlan.CheckBlock(low, 500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, reach, floor, 10.0, tanB).Accepted);
        }

        // B5: translation by whole chunks plus a 500 m datum shift gives the same decision and the same maximum (shifted)
        [Fact]
        public void B5_TranslationAndDatumShift_SameResult()
        {
            Func<int, int, double> f = (x, y) => 50 + 6 * Math.Sin(x * 0.37) * Math.Cos(y * 0.23) + (x >= 560 ? 12 : 0);
            int shift = 2 * ExactDigWorld.ChunkCells;
            var a = Terrain(f);
            var b = Terrain((x, y) => f(x - shift, y - shift), 500.0);
            foreach (double reach in new[] { 52.0, 70.0 }) {
                var ca = CutBlockPlan.CheckBlock(a, 500.5, 500.5, 0.1, 0.3, 0.3, 5, 40, reach, 35, 10.0, 1.0);
                var cb = CutBlockPlan.CheckBlock(b, 500.5 + shift, 500.5 + shift, 0.1, 0.3, 0.3, 5, 40, reach + 500, 535, 10.0, 1.0);
                Assert.Equal(ca.Accepted, cb.Accepted);
                Assert.Equal(ca.FirstUnreachableSlice, cb.FirstUnreachableSlice);
                // the stores pack heights in 15 bits over their own height range, so a height can differ by up to one quantum
                double quantum = Math.Max(a.ZMax - a.ZMin, b.ZMax - b.ZMin) / 32767.0;
                for (int i = 0; i < ca.SliceMaxZ.Length; ++i)
                    Assert.InRange(cb.SliceMaxZ[i] - 500 - ca.SliceMaxZ[i], -quantum, quantum);
            }
        }

        // H1 check (3) of section 8.3 (procedural): a seed on a 60 m face (reach 24 m) moves uphill onto the bench above it, whose 20 m face fits the reach;
        // a seed whose footprint holds ground 0.3 m above the reach top stays where it is (within the tolerance). Pre-registered mutants: no move, move
        // downhill, check without the tolerance.
        [Fact]
        public void H1_SeedOnATallFace_MovesUpToTheBenchWhoseFaceFits()
        {
            const double reach = 24.0, rIn = 20.0, rOut = 60.0, sweep = 80.0 * Math.PI / 180.0;
            double tanB = Math.Tan(38.0 * Math.PI / 180.0);
            // x < 500: 40 m; 500..510: the 60 m face; 510..600: the bench at 100 m; 600..610: a 20 m face; beyond: 120 m
            double Z(int x, int y) => x < 500 ? 40.0 : x < 510 ? 40.0 + 6.0 * (x - 500) : x < 600 ? 100.0 : x < 610 ? 100.0 + 2.0 * (x - 600) : 120.0;
            var s = Terrain(Z);
            var seed = new System.Numerics.Vector2(505.5f, 500.5f);
            double Fit(System.Numerics.Vector2 p, out double ground)
            {
                ground = s.SampleHeight(p.X, p.Y);
                var poly = CutBlockPlan.CutterFootprint(p.X, p.Y, 0.0, 0.5 * sweep, 0.5 * sweep, rIn, rOut, ground, CutBlockPlan.ColumnWindow(ground, ground + reach), tanB, s.ZMin);
                return CutBlockPlan.FootprintMaxZ(s, poly) - (ground + reach);
            }
            Assert.True(Fit(seed, out _) > CutBlockPlan.ReachToleranceM);   // canary: the seed's face is far above its reach
            var (pos, steps) = CutBlockPlan.RaiseToReachableBench(s, seed, reach, sweep, rIn, rOut, tanB);
            double over = Fit(pos, out double g);
            _out.WriteLine($"raised to ({pos.X:F1}, {pos.Y:F1}) ground {g:F2} after {steps} steps, footprint max - reach top {over:F2}");
            Assert.True(steps >= 1, $"{steps}");
            Assert.True(pos.X > seed.X + 5f, $"{pos.X}");
            Assert.InRange(g, 99.9, 100.1);   // on the bench, not on the faces
            Assert.True(over <= CutBlockPlan.ReachToleranceM, $"{over}");

            // within the tolerance: flat 40 m with one 1 m cell 0.3 m above the reach top 32 m uphill (+x, the axis on flat ground) from the seed
            var t = Terrain((x, y) => x == 532 && y == 500 ? 40.0 + reach + 0.3 : 40.0);
            var (p2, k2) = CutBlockPlan.RaiseToReachableBench(t, seed, reach, sweep, rIn, rOut, tanB);
            Assert.Equal(0, k2);
            Assert.Equal(seed, p2);
        }

        // H1 judges the stand the plan builds, not the line point: MiningPlan puts each pivot StandOff in front of (downhill of) the bench line traced through
        // the seed. Judged on the line point, the seed stops on the crest of the 60 m face and the stand lands at its foot, with the whole face in its
        // footprint (on the terraced test pit every terrace was then skipped at plan time and no excavator dug). Judged at the stand, the line moves on until
        // the stand itself is on the bench. Mutants: standOff ignored, stand put uphill of the line.
        [Fact]
        public void H1_JudgesTheStandInFrontOfTheLine_NotTheLinePoint()
        {
            const double reach = 24.0, rIn = 20.0, rOut = 60.0, standOff = 54.0, sweep = 80.0 * Math.PI / 180.0;
            double tanB = Math.Tan(38.0 * Math.PI / 180.0);
            // a gentle 0.03 tilt everywhere (the walk needs a gradient), the 60 m face at 500..510 and a 20 m face at 600..610
            double Z(int x, int y) => x < 500 ? 40.0 + 0.03 * (x - 500) : x < 510 ? 40.0 + 6.0 * (x - 500) : x < 600 ? 100.0 + 0.03 * (x - 510)
                : x < 610 ? 102.7 + 2.0 * (x - 600) : 122.7 + 0.03 * (x - 610);
            var s = Terrain(Z);
            var seed = new System.Numerics.Vector2(505.5f, 500.5f);
            double Fit(double sx, double sy, out double ground)
            {
                ground = s.SampleHeight(sx, sy);
                var poly = CutBlockPlan.CutterFootprint(sx, sy, 0.0, 0.5 * sweep, 0.5 * sweep, rIn, rOut, ground, CutBlockPlan.ColumnWindow(ground, ground + reach), tanB, s.ZMin);
                return CutBlockPlan.FootprintMaxZ(s, poly) - (ground + reach);
            }
            // canary: judged on the line point, the raised line's real stand (standOff downhill) has the 60 m face in its footprint
            var (onLine, _) = CutBlockPlan.RaiseToReachableBench(s, seed, reach, sweep, rIn, rOut, tanB);
            double overOld = Fit(onLine.X - standOff, onLine.Y, out double gOld);
            _out.WriteLine($"line-point judged: line at {onLine.X:F1}, stand ground {gOld:F2}, footprint max - reach top {overOld:F2}");
            Assert.True(overOld > CutBlockPlan.ReachToleranceM, $"{overOld}");
            var (pos, steps) = CutBlockPlan.RaiseToReachableBench(s, seed, reach, sweep, rIn, rOut, tanB, standOffM: standOff);
            double over = Fit(pos.X - standOff, pos.Y, out double g);
            _out.WriteLine($"stand judged: line at {pos.X:F1} after {steps} steps, stand ground {g:F2}, footprint max - reach top {over:F2}");
            Assert.True(steps >= 1, $"{steps}");
            Assert.InRange(g, 99.9, 103.0);   // the stand is on the bench, not at the foot of the 60 m face
            Assert.True(over <= CutBlockPlan.ReachToleranceM, $"{over}");
        }

        // B7a (procedural, coordinator level): planned blocks cut a reachable bench whole with no refusal and no pullback, and skip a terrace whose
        // footprint holds a face above the reach at plan time, leaving that face untouched. Same scene as the pullback tests of ConveyorSpreaderTests.
        static (DgmTileStore store, AutoExcavatorUnit unit) BenchScene(double cliffZ, bool planned, double benchZ = 98.0, int cliffY0 = 400, int cliffY1 = 600, double cliffA0 = -10, double cliffA1 = 10)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.DigMode = DigMode.ExactBoolean;
            for (int y = 400; y <= 600; ++y)
                for (int x = 535; x <= 680; ++x) {
                    double ang = Math.Atan2(y + 0.5 - 500.0, x + 0.5 - 500.0);
                    double z = x >= 616 && y >= cliffY0 && y <= cliffY1 && ang >= cliffA0 && ang <= cliffA1 ? cliffZ : benchZ;
                    int tx = x / DgmTileStore.TileSize, ty = y / DgmTileStore.TileSize;
                    int lx = x - tx * DgmTileStore.TileSize, ly = DgmTileStore.TileSize - 1 - (y - ty * DgmTileStore.TileSize);
                    ushort q = (ushort)(Math.Clamp((int)Math.Round((z - store.ZMin) / (store.ZMax - store.ZMin) * 32767.0), 0, 32767) << 1);
                    store.Tiles[ty * store.TilesX + tx][ly * DgmTileStore.TileSize + lx] = q;
                }
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 28f, DeepWindow = 0f, BatterDeg = 38f, SweepTotalDeg = 40f,
                PlannedBlocks = planned, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
            var bench = new List<System.Numerics.Vector2> { new System.Numerics.Vector2(500f, 480f), new System.Numerics.Vector2(500f, 520f) };
            var st = new Station { Pivot = new System.Numerics.Vector2(500f, 500f), Axis = 0f, Lo = 0.25f, Hi = 0.25f, TravelHeading = MathF.PI * 0.5f };
            var unit = new AutoExcavatorUnit("Bagger_1", "Bagger 288", "Absetzer_1", opts.Spec, bench, new List<Station> { st }, opts);
            unit.SyncGround(store);
            var touched = new HashSet<int>();
            for (int i = 0; i < 60; ++i) unit.Step(4.0f, 0.05f, store, null, touched);
            return (store, unit);
        }

        [Fact]
        public void B7a_PlannedBlocks_CutReachableBench_SkipFaceAboveReach()
        {
            // no cliff above the reach (the 98 m bench continues): the terraces are cut whole
            var (s1, u1) = BenchScene(98.0, planned: true);
            _out.WriteLine($"reachable: excavated {s1.ExcavatedM3:F0} m3, footprint max {u1.LastTerraceFootprintMaxZ:F2}, reach top {u1.StationReachTopZ:F2}");
            Assert.Equal(0, u1.UnreachableTerraces);
            Assert.True(s1.ExcavatedM3 > 50.0, $"excavated {s1.ExcavatedM3:F1}");
            Assert.Equal(0, s1.RefusedCuts);
            Assert.Equal(0, s1.PulledBackStrips);
            Assert.Equal(0, s1.PullbackRetries);
            Assert.Equal(0, s1.ExactWorld.WorldOverhangColumns());

            // a 132 m cliff 116 m out, 24 m above the 108 m reach top, inside the column cutter's batter footprint: the terrace is skipped at plan time
            var (s2, u2) = BenchScene(132.0, planned: true);
            _out.WriteLine($"cliff: excavated {s2.ExcavatedM3:F0} m3, terraces skipped {u2.UnreachableTerraces}, footprint max {u2.LastTerraceFootprintMaxZ:F2}");
            Assert.True(u2.UnreachableTerraces > 0);
            Assert.True(u2.LastTerraceFootprintMaxZ > u2.StationReachTopZ + CutBlockPlan.ReachToleranceM);
            Assert.Equal(0, s2.RefusedCuts);
            Assert.Equal(0, s2.PulledBackStrips);
            Assert.InRange(s2.SampleHeight(625.0, 500.0), 131.5, 132.5);
            if (s2.ExactWorld != null) Assert.Equal(0, s2.ExactWorld.WorldOverhangColumns());

            // a cliff only at the edge of the sweep (0.19 to 0.33 rad, the sweep ends at 0.25 rad): still inside the strips' footprints, so the terrace is skipped
            var (s4, u4) = BenchScene(132.0, planned: true, cliffY0: 522, cliffY1: 540);
            _out.WriteLine($"edge cliff: excavated {s4.ExcavatedM3:F0} m3, terraces skipped {u4.UnreachableTerraces}, refused {s4.RefusedCuts}");
            Assert.True(u4.UnreachableTerraces > 0);
            Assert.Equal(0, s4.RefusedCuts);
            Assert.InRange(s4.SampleHeight(630.0, 530.0), 131.5, 132.5);

            // a cliff only in the thin band just past the sweep's end (0.2505 to 0.2585 rad): the strips' own overlap and minimum half arc reach into it, so the
            // footprint must be widened by them, or a strip cuts under the cliff
            var (s5, u5) = BenchScene(132.0, planned: true, cliffA0: 0.2505, cliffA1: 0.2585);
            _out.WriteLine($"margin cliff: excavated {s5.ExcavatedM3:F0} m3, terraces skipped {u5.UnreachableTerraces}, refused {s5.RefusedCuts}");
            Assert.Equal(0, s5.RefusedCuts);
            Assert.True(u5.UnreachableTerraces > 0);

            // a bench 0.2 m above the 108 m reach top (inside the tolerance): accepted and cut with the column cutter; a cutter topped at the reach would be refused
            var (s3, u3) = BenchScene(108.2, planned: true, benchZ: 108.2);
            _out.WriteLine($"ridge: excavated {s3.ExcavatedM3:F0} m3, footprint max {u3.LastTerraceFootprintMaxZ:F2}, refused {s3.RefusedCuts}");
            Assert.Equal(0, u3.UnreachableTerraces);
            Assert.True(s3.ExcavatedM3 > 50.0);
            Assert.Equal(0, s3.RefusedCuts);
            Assert.Equal(0, s3.ExactWorld.WorldOverhangColumns());
        }

        [Fact]
        public void Coordinator_PassesThePlannedBlocksSwitchToItsExcavators()
        {
            foreach (bool planned in new[] { true, false }) {
                var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
                store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);
                var c = new AutoMineCoordinator();
                var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f,
                    PlannedBlocks = planned, Spec = G3Demos.Demos.ExcavatorSpec.Bagger288 };
                string msg = c.BuildAndStart(store, new ConveyorNetwork(), 2, 1, opts);
                Assert.True(c.IsActive, msg);
                Assert.All(c.Excavators, e => Assert.Equal(planned, e.Options.PlannedBlocks));
            }
        }

        [Fact]
        public void SliceFloorsAndStripEdges_AreExactAtTheEnds()
        {
            var f = CutBlockPlan.SliceFloors(50, 20, 10.8);
            Assert.Equal(3, f.Length);
            Assert.Equal(20.0, f[^1]);
            Assert.True(50 - f[0] <= 10.8 && f[0] - f[1] <= 10.8 && f[1] - f[2] <= 10.8);
            var e = CutBlockPlan.StripEdges(-0.37, 0.41, 7);
            Assert.Equal(-0.37, e[0]);
            Assert.Equal(0.41, e[^1]);
        }
    }
}
