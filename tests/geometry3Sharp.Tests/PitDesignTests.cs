using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Pit design and extraction sequence of the lignite demo (pre-registered checks: docs/internal/design/MINE_PIT_DESIGN.md section 2).
    /// All measurements use independent code paths (finite differences of the design surface, polar scans, a Steiner-formula volume oracle, the cell grid),
    /// not the counters of the classes under test. Procedural terrain only; outputs are NOT CERTIFIED.
    /// </summary>
    public class PitDesignTests
    {
        const double Cx = 4000, Cy = 4000;
        static readonly double Deg = Math.PI / 180.0;

        static PitDesign Make(int benches = 4, double radius = 300, Action<PitDesignParameters> tweak = null, double cx = Cx, double cy = Cy, double floorZ = 0, PitFloor floor = null)
        {
            var p = new PitDesignParameters { BenchCount = benches, FloorZ = floorZ };
            tweak?.Invoke(p);
            return PitDesign.Create(floor ?? PitFloor.Ellipse(cx, cy, radius, radius, 360), p);
        }

        static (double area, double perimeter) PolygonAreaPerimeter(PitFloor f, double rx, double ry, int n)
        {
            // the polygon of PitFloor.Ellipse with n vertices
            double a = 0, per = 0;
            for (int i = 0; i < n; ++i) {
                double t0 = 2 * Math.PI * i / n, t1 = 2 * Math.PI * (i + 1) / n;
                double x0 = rx * Math.Cos(t0), y0 = ry * Math.Sin(t0), x1 = rx * Math.Cos(t1), y1 = ry * Math.Sin(t1);
                a += x0 * y1 - x1 * y0; per += Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            }
            return (a / 2, per);
        }

        /// <summary> Steiner oracle: the offset of a convex polygon by d has the area A + P d + pi d^2 </summary>
        static double ExcavationOracle(PitDesign design, double area, double perimeter, double terrainZ, Func<double, double> thicknessOf = null)
        {
            thicknessOf ??= stair => Math.Max(0, terrainZ - stair);
            double v = area * thicknessOf(design.P.FloorZ);
            const double h = 0.01;
            for (double d = h / 2; d < 6000; d += h) {
                double th = thicknessOf(design.StairZ(d));
                if (th <= 0 && d > design.TopZ) break;
                v += th * (perimeter + 2 * Math.PI * d) * h;
            }
            return v;
        }

        // ---------------------------------------------------------------- geometry: batters, berms, benches

        [Fact]
        public void Walls_Berms_AndBenchHeights_AreMeasuredOnTheDesignSurface()
        {
            var design = Make(benches: 4);
            Assert.True(design.Valid, string.Join("; ", design.Issues));
            double tanB = Math.Tan(design.P.BatterDeg * Deg);
            int wallSamples = 0, wallOff = 0, bermSamples = 0, bermOff = 0;
            for (int a = 0; a < 12; ++a) {
                double th = a * Math.PI / 6 + 0.1;
                double ux = Math.Cos(th), uy = Math.Sin(th);
                for (double r = 320; r < 300 + 4 * design.CycleM + 200; r += 0.5) {
                    // the slope along the ray, from the design surface sampled at +-0.25 m (not from StairZ)
                    double z0 = design.DesignZ(Cx + (r - 0.25) * ux, Cy + (r - 0.25) * uy), z1 = design.DesignZ(Cx + (r + 0.25) * ux, Cy + (r + 0.25) * uy);
                    double slopeDeg = Math.Atan2(z1 - z0, 0.5) / Deg;
                    if (slopeDeg > 1.0) {
                        if (slopeDeg > design.P.BatterDeg - 0.5) { ++wallSamples; if (Math.Abs(slopeDeg - design.P.BatterDeg) > 0.1) ++wallOff; }
                        // a sample straddling a crest or toe kink lies between: not counted either way
                    } else { ++bermSamples; if (Math.Abs(slopeDeg) > 1e-6) ++bermOff; }
                }
            }
            Assert.True(wallSamples > 5000);
            Assert.Equal(0, wallOff);
            Assert.Equal(0, bermOff);
            // berm width and bench height on one ray: flat runs between the walls
            var flats = new List<(double z, double len)>();
            double th0 = 0.7, cu = Math.Cos(th0), su = Math.Sin(th0);
            double lastZ = double.NaN, runStart = 0;
            for (double r = 0; r < 300 + 4 * design.CycleM + 100; r += 0.25) {
                double z = design.DesignZ(Cx + r * cu, Cy + r * su);
                if (double.IsNaN(lastZ) || Math.Abs(z - lastZ) > 1e-9) { if (!double.IsNaN(lastZ)) flats.Add((lastZ, r - 0.25 - runStart)); runStart = r; }
                lastZ = z;
            }
            var levels = flats.Where(f => f.len > 5).ToList();
            Assert.True(levels.Count >= 4);
            for (int i = 1; i < levels.Count; ++i) Assert.Equal(design.P.BenchHeightM, levels[i].z - levels[i - 1].z, 6);
            foreach (var f in levels.Skip(1).Take(3)) Assert.InRange(f.len, design.BermWidthM - 1.0, design.BermWidthM + 1.0);
            Assert.True(design.BermWidthM >= design.StandOffM + design.P.Spec.Width / 2 + design.P.BeltClearanceM + design.P.BeltWidthM / 2 + design.P.BermEdgeClearanceM - 1e-9);
            Assert.True(design.BermWidthM >= design.P.Spec.MinBerm);
        }

        // Slow: 3.7 s alone (several pit designs) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Design_RefusesWhatTheMachineCannotWorkOrTheBeltCannotClimb()
        {
            Assert.Contains(Make(tweak: p => p.BermWidthM = 50).Issues, i => i.Contains("below the working minimum"));
            Assert.Contains(Make(tweak: p => p.BenchHeightM = 45).Issues, i => i.Contains("maximum bench"));
            Assert.Contains(Make(radius: 100).Issues, i => i.Contains("floor is too small"));
            Assert.Contains(Make(tweak: p => { p.BenchHeightM = 38; p.BatterDeg = 60; p.BermWidthM = 126.4; p.BeltMaxGradeDeg = 5; }).Issues, i => i.Contains("slope belt"));
            Assert.Throws<ArgumentException>(() => new PitFloor(new List<(double, double)> { (0, 0), (10, 0), (1, 1), (0, 10) }, 3, 3));   // not convex
            Assert.True(Make().Valid);
        }

        // ---------------------------------------------------------------- ramps

        [Fact]
        public void Ramps_ClimbAtTheDesignGrade_AndTheHaulRouteReachesTheTopBerm()
        {
            var design = Make(benches: 4);
            Assert.True(design.Valid, string.Join("; ", design.Issues));
            Assert.Equal(4, design.Ramps.Count);
            double limit = design.P.RampMaxGradeDeg;
            foreach (var r in design.Ramps) {
                var b = design.Benches[r.Bench - 1];
                Assert.Equal(b.ToeZ, r.Centreline[0].Z, 9);
                Assert.Equal(b.CrestZ, r.Centreline[^1].Z, 9);
                Assert.Equal(design.P.RampWidthM, r.WidthM, 9);
                Assert.True(r.WidthM >= design.P.Spec.Width);                              // the ramp takes the machine
                // the grade of every chord, measured from the points (not from the design value)
                for (int i = 1; i < r.Centreline.Length; ++i) {
                    var a = r.Centreline[i - 1]; var c = r.Centreline[i];
                    double g = Math.Atan2(c.Z - a.Z, a.PlanDistance(c)) / Deg;
                    Assert.InRange(g, 0, limit * design.P.RampDesignFraction + 1e-6);
                }
                // the centreline follows the wall line: its signed distance is the wall's at that height
                foreach (var p in r.Centreline) {
                    double dWall = b.ToeD + (p.Z - b.ToeZ) / Math.Tan(design.P.BatterDeg * Deg);
                    Assert.Equal(dWall, design.Floor.SignedDistance(p.X, p.Y), 5);
                }
            }
            var route = design.HaulRoute();
            Assert.Equal(design.TopZ, route[^1].Z, 9);
            Assert.True(PitDesign.MaxGradeDeg(route) <= limit + 1e-6, $"route grade {PitDesign.MaxGradeDeg(route):F3}");
            for (int i = 1; i < route.Count; ++i) Assert.True(route[i - 1].PlanDistance(route[i]) <= design.P.VertexSpacingM + 1e-6);
            // the next ramp starts where the hop from the previous one ends: same ray, same height
            for (int i = 1; i < design.Ramps.Count; ++i) {
                Assert.Equal(design.Ramps[i - 1].EndTheta, design.Ramps[i].StartTheta, 12);
                Assert.Equal(design.Ramps[i - 1].Centreline[^1].Z, design.Ramps[i].Centreline[0].Z, 9);
            }
            // a spiral: the ramps of different benches do not overlap in plan
            Assert.True(design.Ramps.Sum(r => r.LengthM) > 4 * design.P.BenchHeightM / Math.Tan(limit * Deg) * 0.85);
        }

        [Fact]
        public void RampEarthwork_MatchesAnIndependentRasterOfTheFootprint()
        {
            var design = Make(benches: 3, radius: 600);
            foreach (var r in design.Ramps) {
                // 2 m cells over the ramp's bounding box: a cell belongs to the ramp if the foot of the perpendicular on the nearest chord lies inside it
                // and is at most half a width away; the ramp surface there is interpolated along the chord, the ground is the design surface
                double minX = r.Centreline.Min(p => p.X) - 40, maxX = r.Centreline.Max(p => p.X) + 40, minY = r.Centreline.Min(p => p.Y) - 40, maxY = r.Centreline.Max(p => p.Y) + 40;
                double cut = 0, fill = 0; const double h = 2;
                for (double x = minX; x < maxX; x += h) for (double y = minY; y < maxY; y += h) {
                    double best = double.MaxValue, bestZ = 0; bool inside = false;
                    for (int i = 1; i < r.Centreline.Length; ++i) {
                        var a = r.Centreline[i - 1]; var c = r.Centreline[i];
                        double ex = c.X - a.X, ey = c.Y - a.Y, l2 = ex * ex + ey * ey;
                        double t = ((x + h / 2 - a.X) * ex + (y + h / 2 - a.Y) * ey) / l2;
                        double tc = Math.Clamp(t, 0, 1);
                        double dx = a.X + tc * ex - (x + h / 2), dy = a.Y + tc * ey - (y + h / 2);
                        double dist = Math.Sqrt(dx * dx + dy * dy);
                        if (dist < best) { best = dist; bestZ = a.Z + tc * (c.Z - a.Z); inside = t > 0 && t < 1; }
                    }
                    if (!inside || best > r.WidthM / 2) continue;
                    double diff = bestZ - design.DesignZ(x + h / 2, y + h / 2);
                    if (diff > 0) fill += diff * h * h; else cut += -diff * h * h;
                }
                Assert.InRange(fill / r.FillM3, 0.93, 1.07);
                Assert.InRange(cut / r.CutM3, 0.93, 1.07);
                Assert.True(r.CutM3 > 0 && r.FillM3 > 0);
            }
        }

        // ---------------------------------------------------------------- belts

        [Fact]
        public void Belts_AreLevelOnTheBerms_ClimbBelowTheLimit_AndMeetAtSharedNodes()
        {
            var design = Make(benches: 4);
            var net = design.Belts;
            Assert.True(net.MaxGradeDeg() <= design.P.BeltMaxGradeDeg + 1e-9, $"belt {net.MaxGradeDeg():F2} deg");
            Assert.True(net.MaxGradeDeg() > 5);                                              // the slope belts do climb
            Assert.Equal(5, net.Rings.Count);
            for (int r = 0; r < net.Rings.Count; ++r) {
                double z = design.P.FloorZ + r * design.P.BenchHeightM;
                double d = r * design.CycleM - design.BeltOffsetM;
                foreach (int id in net.Rings[r]) {
                    Assert.Equal(z, net.Nodes[id].Z, 12);                                    // level
                    Assert.Equal(d, design.Floor.SignedDistance(net.Nodes[id].X, net.Nodes[id].Y), 6);   // on the berm, at the belt offset from the wall toe
                }
                Assert.Equal(net.Rings[r][0], net.Rings[r][^1]);                              // a closed ring
                if (r < 4) {
                    // belt axis beside the machine: far enough from the stand line, inside the berm
                    double stand = design.Benches[r].StandD, belt = design.Benches[r].BeltD;
                    Assert.True(stand - belt >= design.P.Spec.Width / 2 + design.P.BeltClearanceM - 1e-9);
                    Assert.True(belt >= design.Benches[r].ToeD - design.BermWidthM + design.P.BermEdgeClearanceM + design.P.BeltWidthM / 2 - 1e-9);
                }
            }
            // node continuity: every segment ends in a node, every connector ends in ring nodes, no node is duplicated
            foreach (var s in net.Segments) { Assert.InRange(s.From, 0, net.Nodes.Count - 1); Assert.InRange(s.To, 0, net.Nodes.Count - 1); }
            var members = net.Rings.Select(r => new HashSet<int>(r)).ToList();
            foreach (var c in net.Segments.Where(s => s.IsConnector)) {
                Assert.Contains(c.From, members[c.ConnectorFromRing]);
                Assert.Contains(c.To, members[c.ConnectorFromRing + 1]);
                var pa = net.Nodes[c.From]; var pb = net.Nodes[c.To];      // a slope belt is radial: both ends on one ray from the pit centre
                Assert.Equal(Math.Atan2(pa.Y - Cy, pa.X - Cx), Math.Atan2(pb.Y - Cy, pb.X - Cx), 9);
            }
            Assert.Equal(net.Nodes.Count, net.Nodes.Select(p => (p.X, p.Y, p.Z)).Distinct().Count());
            // connected from the lowest ring to the outlet
            var adj = new Dictionary<int, List<int>>();
            foreach (var s in net.Segments) { if (!adj.TryGetValue(s.From, out var l)) adj[s.From] = l = new List<int>(); l.Add(s.To); }
            var seen = new HashSet<int>(); var q = new Queue<int>(); q.Enqueue(net.Rings[0][0]); seen.Add(net.Rings[0][0]);
            while (q.Count > 0) { int u = q.Dequeue(); if (adj.TryGetValue(u, out var l)) foreach (int v in l) if (seen.Add(v)) q.Enqueue(v); }
            Assert.Contains(net.OutletNode, seen);
            Assert.Equal(net.Nodes[net.OutletNode].Z, design.TopZ, 9);
        }

        // ---------------------------------------------------------------- stand planum on the berm (the T7 contract for the design)

        [Fact]
        public void StationsOnTheBerm_StandOnAPlanum_AtTheDesignStandOff()
        {
            var design = Make(benches: 3);
            foreach (var bench in design.Benches) {
                var line = design.BenchLine(bench.ToeD, 0.2, 1.4);
                var passes = MiningPlan.Build(line, PitDesign.OptionsFor(design.P, 1));
                Assert.NotEmpty(passes);
                foreach (var st in passes[0].Stations) {
                    double d = design.Floor.SignedDistance(st.Pivot.X, st.Pivot.Y);
                    Assert.InRange(d, bench.StandD - 1.0, bench.StandD + 1.0);
                    // height range of the design under the 40 x 40 m footprint
                    double lo = double.MaxValue, hi = double.MinValue;
                    for (int i = -4; i <= 4; ++i) for (int j = -4; j <= 4; ++j) {
                        double z = design.DesignZ(st.Pivot.X + i * 5, st.Pivot.Y + j * 5);
                        lo = Math.Min(lo, z); hi = Math.Max(hi, z);
                    }
                    Assert.True(hi - lo <= 1e-6, $"bench {bench.Index}: footprint range {hi - lo}");
                    Assert.Equal(bench.ToeZ, lo, 9);
                }
            }
        }

        // ---------------------------------------------------------------- blocks: conservation, oracle, invariance

        static PitBlockModel BuildModel(PitDesign design, Func<double, double, double> terrain, double cell = 10, double band = 60, double extent = 1300,
            Action<double, double, double, double, double[]> classify = null, Func<double, double, double, double, PitCoalSample?> coal = null, double? cx = null, double? cy = null)
            => PitBlockModel.Build(design, terrain, (cx ?? Cx) - extent, (cy ?? Cy) - extent, (cx ?? Cx) + extent, (cy ?? Cy) + extent, cell, band, 330, classify, coal);

        [Fact]
        public void BlockVolumes_AreConserved_AndMatchTheSteinerOracle()
        {
            var design = Make(benches: 4);
            const double T = 135;                                                                   // 15 m above the top crest: the top bench takes everything above its toe
            var model = BuildModel(design, (x, y) => T);
            Assert.True(Math.Abs(model.ReferenceExcavationM3 - model.TotalVolumeBankM3) < 1e-9 * model.TotalVolumeBankM3);   // slabs add up to the column heights
            Assert.True(Math.Abs(model.TotalVolumeBankM3 - model.Blocks.Sum(b => b.VolumeBankM3)) < 1e-9 * model.TotalVolumeBankM3);
            var (a, per) = PolygonAreaPerimeter(design.Floor, 300, 300, 360);
            double oracle = ExcavationOracle(design, a, per, T);
            Assert.InRange(model.TotalVolumeBankM3 / oracle, 0.99, 1.01);                          // 10 m raster against an area formula
            // every bench carries volume; the lowest benches carry the interior
            for (int b = 1; b <= 4; ++b) Assert.True(model.Blocks.Where(k => k.Bench == b).Sum(k => k.VolumeBankM3) > 0);
            Assert.All(model.Blocks, k => Assert.True(k.VolumeBankM3 > 0));
        }

        // Slow: 5.2 s alone (the pit design three times, in three frames) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Volumes_AreInvariantUnderTranslationAndRotation()
        {
            const double cell = 10;
            var a = Make(benches: 3, cx: 4000, cy: 4000);
            var b = Make(benches: 3, cx: 5000, cy: 7000, floorZ: 500);                             // shifted by multiples of the cell and the band, datum + 500 m
            var ma = BuildModel(a, (x, y) => 90 + 0.02 * (x - 4000), cell, 60, 1200, null, null, 4000, 4000);
            var mb = BuildModel(b, (x, y) => 590 + 0.02 * (x - 5000), cell, 60, 1200, null, null, 5000, 7000);
            Assert.Equal(ma.TotalVolumeBankM3, mb.TotalVolumeBankM3, 4);
            Assert.Equal(ma.Blocks.Count, mb.Blocks.Count);
            // rotation by 90 deg about the centre of a rotated floor: same volume (the terrain tilt is rotated with it)
            var f0 = PitFloor.Ellipse(4000, 4000, 420, 300, 360, 0);
            var f90 = PitFloor.Ellipse(4000, 4000, 420, 300, 360, Math.PI / 2);
            var d0 = Make(benches: 3, floor: f0); var d90 = Make(benches: 3, floor: f90);
            var m0 = BuildModel(d0, (x, y) => 100 + 0.02 * (x - 4000), cell, 60, 1300, null, null);
            var m90 = BuildModel(d90, (x, y) => 100 + 0.02 * (y - 4000), cell, 60, 1300, null, null);
            Assert.True(Math.Abs(m0.TotalVolumeBankM3 - m90.TotalVolumeBankM3) / m0.TotalVolumeBankM3 < 2e-6);
        }

        // ---------------------------------------------------------------- precedence and schedule

        static (PitDesign design, PitBlockModel model) PrecedenceCase(Func<double, double, double> terrain = null)
        {
            var design = Make(benches: 4, radius: 260);
            var model = BuildModel(design, terrain ?? ((x, y) => 120), cell: 20, band: 80, extent: 1200);
            return (design, model);
        }

        [Fact]
        public void Schedule_NeverMinesASlabBeforeTheSlabAboveIt_MeasuredOnTheCellGrid()
        {
            var (design, model) = PrecedenceCase();
            var machines = new[] { new ExtractionMachine { Id = "A", RateBankM3PerHour = 4000 }, new ExtractionMachine { Id = "B", RateBankM3PerHour = 6000 }, new ExtractionMachine { Id = "C", RateBankM3PerHour = 5000 } };
            var sched = ExtractionScheduler.Run(model, machines);
            Assert.Equal(model.Blocks.Count, sched.Items.Count);
            Assert.Equal(model.Blocks.Count, sched.Items.Select(i => i.Block).Distinct().Count());
            var start = new double[model.Blocks.Count]; var end = new double[model.Blocks.Count];
            foreach (var it in sched.Items) { start[it.Block] = it.StartH; end[it.Block] = it.EndH; }
            // independent of the predecessor lists: column by column, the upper slab ends before the lower one starts
            int columns = 0;
            for (int c = 0; c < model.Nx * model.Ny; ++c)
                for (int b = 0; b + 1 < design.Benches.Count; ++b) {
                    int lower = model.CellBlock[b][c], upper = model.CellBlock[b + 1][c];
                    if (lower < 0 || upper < 0) continue;
                    ++columns;
                    Assert.True(end[upper] <= start[lower] + 1e-9, $"column {c}: bench {b + 2} ends {end[upper]:F2} h, bench {b + 1} starts {start[lower]:F2} h");
                }
            Assert.True(columns > 1000);
            // the lead: when a block of bench b starts, bench b+1 has already finished a full cycle ahead in its sector
            foreach (var blk in model.Blocks.Where(k => k.Bench < 4)) {
                foreach (var p in blk.Predecessors) Assert.True(end[p] <= start[blk.Id] + 1e-9);
            }
            // the lead: the predecessor in the bench above lies one cycle (in bands) ahead, or at the last band of that sector
            int lead = (int)Math.Ceiling(design.CycleM / model.BandM);
            Assert.True(lead >= 2);
            foreach (var blk in model.Blocks.Where(k => k.Bench < 4)) {
                var above = blk.Predecessors.Select(i => model.Blocks[i]).Where(a => a.Bench == blk.Bench + 1 && a.Sector == blk.Sector).ToList();
                if (above.Count == 0) continue;
                var bands = model.Blocks.Where(a => a.Bench == blk.Bench + 1 && a.Sector == blk.Sector).Select(a => a.Band).ToList();
                int want = bands.Where(bd => bd <= Math.Min(bands.Max(), blk.Band + lead)).Max();
                Assert.Equal(want, above.Single().Band);
            }
            // one machine at a time, no overlap
            for (int m = 0; m < machines.Length; ++m) {
                var mine = sched.Items.Where(i => i.Machine == m).OrderBy(i => i.StartH).ToList();
                for (int i = 1; i < mine.Count; ++i) Assert.True(mine[i].StartH >= mine[i - 1].EndH - 1e-9);
            }
            // the schedule of two runs is identical (determinism)
            var again = ExtractionScheduler.Run(model, machines);
            Assert.Equal(sched.Items.Select(i => (i.Block, i.Machine, i.StartH, i.EndH)), again.Items.Select(i => (i.Block, i.Machine, i.StartH, i.EndH)));
        }

        [Fact]
        public void Schedule_OneMachineTakesVolumeOverRate_AndManyMachinesRespectTheLowerBound()
        {
            var (_, model) = PrecedenceCase();
            double total = model.TotalVolumeBankM3;
            var one = ExtractionScheduler.Run(model, new[] { new ExtractionMachine { RateBankM3PerHour = 5000 } });
            Assert.Equal(total / 5000, one.MakespanH, 6);
            var three = ExtractionScheduler.Run(model, Enumerable.Range(0, 3).Select(i => new ExtractionMachine { RateBankM3PerHour = 5000 }).ToList());
            Assert.True(three.MakespanH >= total / 15000 - 1e-9);
            Assert.True(three.MakespanH <= one.MakespanH + 1e-9);
            Assert.True(three.MakespanH < one.MakespanH * 0.9);                                    // the precedence graph leaves room for parallel work
        }

        [Fact]
        public void RampConflictBlocks_AreMinedAfterTheLowerBandsOfTheirBench()
        {
            var (design, model) = PrecedenceCase();
            Assert.Contains(model.Blocks, b => b.RampConflict);
            var sched = ExtractionScheduler.Run(model, new[] { new ExtractionMachine { RateBankM3PerHour = 5000 }, new ExtractionMachine { RateBankM3PerHour = 5000 } });
            var start = new double[model.Blocks.Count]; var end = new double[model.Blocks.Count];
            foreach (var it in sched.Items) { start[it.Block] = it.StartH; end[it.Block] = it.EndH; }
            foreach (var c in model.Blocks.Where(b => b.RampConflict))
                foreach (var o in model.Blocks.Where(b => b.Bench == c.Bench && !b.RampConflict && b.Band < c.Band))
                    Assert.True(end[o.Id] <= start[c.Id] + 1e-9);
        }

        // ---------------------------------------------------------------- classes, stripping ratio, quality

        // layers by absolute height: coal between c1 and c2 (class 3), everything else overburden (class 1)
        static Action<double, double, double, double, double[]> SeamClassifier(double c1, double c2) => (x, y, zTop, zBot, dst) => {
            double coal = Math.Max(0, Math.Min(zTop, c2) - Math.Max(zBot, c1));
            dst[3] += coal; dst[1] += (zTop - zBot) - coal;
        };

        [Fact]
        public void StrippingRatioAndCoalTonnes_MatchTheOracleOnAFlatSeam_AndPeriodsSumToTheTotals()
        {
            var design = Make(benches: 4, radius: 300);
            const double T = 120, c1 = 15, c2 = 40;
            var model = BuildModel(design, (x, y) => T, cell: 10, band: 60, classify: SeamClassifier(c1, c2),
                coal: (x, y, zt, zb) => { double t = Math.Max(0, Math.Min(zt, c2) - Math.Max(zb, c1)); return t > 0 ? new PitCoalSample(t, 9.0 + 0.001 * (x - Cx), 4.0 + 0.002 * (y - Cy), 0.5) : (PitCoalSample?)null; });
            var (a, per) = PolygonAreaPerimeter(design.Floor, 300, 300, 360);
            double coalOracle = ExcavationOracle(design, a, per, T, stair => Math.Max(0, Math.Min(T, c2) - Math.Max(stair, c1)));
            double totalOracle = ExcavationOracle(design, a, per, T);
            double coalVol = model.Blocks.Sum(b => b.CoalBankM3), obVol = model.Blocks.Sum(b => b.OverburdenBankM3);
            Assert.InRange(coalVol / coalOracle, 0.99, 1.01);
            Assert.InRange((coalVol + obVol) / totalOracle, 0.99, 1.01);
            double tonnes = model.Blocks.Sum(b => b.CoalTonnes);
            Assert.Equal(coalVol * DgmTileStore.ClassDensity[3], tonnes, 4);
            // independent weighted quality: re-evaluate every cell directly
            double wc = 0, wt = 0, area = 100;
            for (int iy = 0; iy < model.Ny; ++iy) for (int ix = 0; ix < model.Nx; ++ix) {
                double x = model.X0 + (ix + 0.5) * model.CellM, y = model.Y0 + (iy + 0.5) * model.CellM;
                double stair = design.StairZ(design.Floor.SignedDistance(x, y));
                double t = Math.Max(0, Math.Min(T, c2) - Math.Max(stair, c1));
                // benches split the column into slabs; the coal thickness over all slabs is the same sum
                wc += (9.0 + 0.001 * (x - Cx)) * t * area * DgmTileStore.ClassDensity[3]; wt += t * area * DgmTileStore.ClassDensity[3];
            }
            var sched = ExtractionScheduler.Run(model, new[] { new ExtractionMachine { RateBankM3PerHour = 5000 }, new ExtractionMachine { RateBankM3PerHour = 5000 } }, 24);
            Assert.True(sched.Periods.Count > 3);
            Assert.Equal(obVol, sched.Periods.Sum(p => p.OverburdenBankM3), 3);
            Assert.Equal(coalVol, sched.Periods.Sum(p => p.CoalBankM3), 3);
            Assert.Equal(tonnes, sched.Periods.Sum(p => p.CoalTonnes), 3);
            double weighted = sched.Periods.Sum(p => p.CalorificMJPerKg * p.CoalTonnes) / tonnes;
            Assert.Equal(wc / wt, weighted, 6);
            Assert.Equal(obVol / tonnes, sched.OverallStrippingRatioM3PerT, 9);
            // top-down: the first periods carry overburden only, coal comes later
            Assert.Equal(0, sched.Periods[0].CoalTonnes, 9);
            Assert.True(sched.Periods.Any(p => p.CoalTonnes > 0));
        }

        [Fact]
        public void StoreClasses_PartitionTheVolume_AndADeepPitReachesTheCoal()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -600, zMax: 150, flatZ: 50, tiles: 8);
            double horizon = store.LocalHorizonZRef(Cx, Cy);
            int benches = 15;
            var design = PitDesign.Create(PitFloor.Ellipse(Cx, Cy, 300, 300, 120), new PitDesignParameters { BenchCount = benches, FloorZ = horizon - benches * 30.0 + 30.0 });
            Assert.True(design.Valid, string.Join("; ", design.Issues));
            var model = PitBlockModel.Build(design, (x, y) => horizon, Cx - 2900, Cy - 2900, Cx + 2900, Cy + 2900, 40, 160, 400, PitGeology.Classifier(store));
            var totals = model.ClassTotals();
            Assert.Equal(model.TotalVolumeBankM3, totals.Sum(), 3);
            Assert.Equal(totals[3] * DgmTileStore.ClassDensity[3], model.Blocks.Sum(b => b.CoalTonnes), 3);   // no assay callback: tonnes from the class volume and density
            Assert.True(totals[3] > 0, "the pit never reaches the coal layers (depth 380-445 m below the horizon)");
            var sched = ExtractionScheduler.Run(model, new[] { new ExtractionMachine { RateBankM3PerHour = 8000 } }, 240);
            Assert.True(sched.OverallStrippingRatioM3PerT > 1.0 && sched.OverallStrippingRatioM3PerT < 1000.0 && !double.IsNaN(sched.OverallStrippingRatioM3PerT));
        }

        // ---------------------------------------------------------------- hand-off to the machines

        [Fact]
        public void BlockCandidates_AreStationPlansOfTheDemosOwnPlanner()
        {
            var (design, model) = PrecedenceCase();
            var blk = model.Blocks.First(b => b.Bench == 2 && !b.RampConflict);
            var cand = model.ToBenchCandidate(blk);
            Assert.True(cand.BenchLine.Count >= 2);
            Assert.NotEmpty(cand.Stations);
            Assert.Equal((int)Math.Round(model.BandM / design.P.SliceDepthM), cand.Options.Slices);
            Assert.True(cand.Options.FaceRight);
            Assert.Equal(design.P.BenchHeightM, cand.Options.HighWindow, 3);
            // the face line lies at the block's inner band edge
            foreach (var p in cand.BenchLine) Assert.Equal(blk.DLo, design.Floor.SignedDistance(p.X, p.Y), 1);
            // every block gives a usable candidate or none at all (the innermost bands lie below the floor's deepest point)
            int usable = 0;
            foreach (var any in model.Blocks) {
                var c = model.ToBenchCandidate(any);
                if (c == null) continue;
                ++usable;
                Assert.True(c.BenchLine.Count >= 2 && c.Stations.Count > 0, $"block {any.Id} bench {any.Bench} band {any.Band}");
            }
            Assert.True(usable > model.Blocks.Count / 2);
        }

        [Fact]
        public void PlanAdapter_GivesOneCandidatePerMachine_FromTheirFirstScheduledBlocks()
        {
            var (design, model) = PrecedenceCase();
            var machines = Enumerable.Range(0, 3).Select(i => new ExtractionMachine { RateBankM3PerHour = 4000 }).ToList();
            var sched = ExtractionScheduler.Run(model, machines, 240);
            var opt = PitPlanAdapter.ToOptimizationResult(model, sched, 3);
            Assert.InRange(opt.SelectedBenches.Count, 1, 3);
            Assert.Equal(opt.SelectedBenches.Sum(c => c.CoalBankM3), opt.CoalBankM3, 6);
            Assert.Equal(opt.SelectedBenches.Sum(c => c.OverburdenBankM3), opt.OverburdenBankM3, 6);
            // every candidate is the candidate of the first block its machine starts
            for (int m = 0; m < 3; ++m) {
                var first = sched.Items.Where(i => i.Machine == m).OrderBy(i => i.StartH).Select(i => model.ToBenchCandidate(model.Blocks[i.Block])).FirstOrDefault(c => c != null);
                if (first == null) continue;
                Assert.Contains(opt.SelectedBenches, c => c.BenchLine[0] == first.BenchLine[0] && c.BenchLine[^1] == first.BenchLine[^1]);
            }
            Assert.Equal(0, PitPlanAdapter.ToOptimizationResult(model, sched, 0).SelectedBenches.Count);
        }

        static (DgmTileStore store, PitPlanAdapterCase c) AutoModeCase(DigMode mode)
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 80, tiles: 1, digMode: DigMode.HeightGrid);
            store.CarveSector(512, 512, 0, Math.PI, Math.PI, 0, 200, 50, 30, 0.8, out _);          // an existing pit so the coordinator finds a pit mask
            store.DigMode = mode;
            var design = PitDesign.Create(PitFloor.Ellipse(512, 512, 160, 160, 48), new PitDesignParameters { BenchCount = 1, FloorZ = 50 });
            Assert.True(design.Valid, string.Join("; ", design.Issues));
            var model = PitBlockModel.Build(design, (x, y) => store.SampleHeight(x, y), 112, 112, 912, 912, 25, 60, 200, PitGeology.Classifier(store));
            var sched = ExtractionScheduler.Run(model, new[] { new ExtractionMachine { RateBankM3PerHour = 3000 }, new ExtractionMachine { RateBankM3PerHour = 3000 } }, 48);
            return (store, new PitPlanAdapterCase { Design = design, Model = model, Opt = PitPlanAdapter.ToOptimizationResult(model, sched, 2) });
        }

        sealed class PitPlanAdapterCase { public PitDesign Design; public PitBlockModel Model; public OptimizationResult Opt; }

        [Fact]
        [Trait("Category", "Slow")]   // exact booleans cost about 50 ms per cut; ten coordinator steps are the least that dig under a bench
        public void AutoMode_StartedFromThePitDesignsBenchStack_DigsExactlyWithoutUndercuts()
        {
            var (store, c) = AutoModeCase(DigMode.ExactBoolean);
            Assert.NotEmpty(c.Opt.SelectedBenches);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            string msg = coord.StartOptimized(store, net, c.Opt, 1);
            Assert.True(coord.IsActive, msg);
            Assert.Equal(c.Opt.SelectedBenches.Count, coord.Excavators.Count);                     // one excavator per bench candidate of the design
            double dugBefore = store.ExcavatedM3;
            // I5: a strip waits until the wheel's dig budget covers it, so the first cut comes some minutes after the start; the steps are 60 s long and the run stops after the first applied cut
            for (int i = 0; i < 400 && (i < 2 || store.DigLog.Count(r => !r.Refused) < 1); ++i) coord.Step(60.0f, 0.05f, store, net, out _);
            var applied = store.DigLog.Where(r => !r.Refused).ToList();
            double exact = applied.Sum(r => r.ExactRemovedM3);
            Assert.True(store.ExcavatedM3 > dugBefore, "auto mode dug nothing after the start");
            Assert.True(applied.Count > 0 && exact > 0, $"no exact cut was applied: exact {store.ExactCuts} refused {store.RefusedCuts} unreach {store.UnreachableStrips}");
            Assert.True(applied.Count >= store.RefusedCuts, $"most cuts were refused ({store.RefusedCuts} refused, {applied.Count} applied): the design's benches are out of the wheel's reach");
            Assert.Equal(0, store.FallbackCuts);
            // a refused cut changed nothing (the rule: impossible states are refused, never applied); every cut that was applied is clean, and the world has no overhang
            Assert.All(applied, r => Assert.True(r.Clean, r.ToString() + " " + r.Reason));
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
        }

        [Fact]
        public void OffsetInward_ShrinksAConvexPolygonByTheDistance_AndEmptiesItWhenTooLarge()
        {
            var sq = new List<(double X, double Y)> { (0, 0), (100, 0), (100, 60), (0, 60) };
            var inner = PitFit.OffsetInward(sq, 10);
            Assert.NotNull(inner);
            var fl = new PitFloor(inner, 50, 30);
            Assert.Equal(-20, fl.SignedDistance(50, 30), 6);                                         // 60 wide, 20 deep after 10 m on each side: distance of the centre to the new edges
            Assert.Equal(0, fl.SignedDistance(10, 30), 6);
            Assert.Equal(0, fl.SignedDistance(90, 30), 6);
            Assert.Null(PitFit.OffsetInward(sq, 30));                                                // 60 m wide: nothing left at 30 m
            Assert.Null(PitFit.OffsetInward(sq, 31));
        }

        [Fact]
        public void Fit_NarrowingDesign_PutsTheFloorInsideTheRim_AndTheBenchesFromTheRimLevel()
        {
            const double cell = 25;
            var p = new PitDesignParameters();
            // a wide, deep bowl so that the stair fits inside the rim
            double Wide(double x, double y) => -400 + 0.00002 * ((x - 3000) * (x - 3000) + (y - 3000) * (y - 3000));
            var n = PitFit.FromTerrain(Wide, 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => -520, narrowDown: true);
            Assert.True(n.Floor != null, n.Note);
            Assert.Equal(-520, n.DesignFloorZ, 9);
            Assert.True(n.ContourLevel > -400 && n.UncappedBenchCount >= 4);
            Assert.Equal((int)Math.Ceiling((n.ContourLevel - n.DesignFloorZ) / p.BenchHeightM), n.UncappedBenchCount);
            // the floor lies the stair's run inside the rim of the bowl at that level
            double rimR = Math.Sqrt((n.ContourLevel + 400) / 0.00002);
            var design = PitDesign.Create(n.Floor, new PitDesignParameters { FloorZ = n.DesignFloorZ, BenchCount = n.BenchCount });
            double run = (n.UncappedBenchCount - 1) * design.CycleM + design.WallRunM;
            double maxR = n.Floor.Vertices.Max(v => Math.Sqrt((v.X - 3000) * (v.X - 3000) + (v.Y - 3000) * (v.Y - 3000)));
            Assert.InRange(maxR, rimR - run - 3 * cell, rimR - run + 3 * cell);
        }

        static double WideBowl(double x, double y) => -400 + 0.00002 * ((x - 3000) * (x - 3000) + (y - 3000) * (y - 3000));

        [Fact]
        public void Fit_Narrowing_SamplesTheSeamBaseOverTheFloor_NotAtTheCentre_AndIgnoresNonFiniteSamples()
        {
            const double cell = 25; var p = new PitDesignParameters();
            // a seam that dips toward +x: the deepest base over the floor lies at its +x end
            var dip = PitFit.FromTerrain(WideBowl, 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => -520 - 0.05 * (x - 3000), narrowDown: true);
            Assert.NotNull(dip.Floor);
            double minOver = dip.Floor.Vertices.Min(v => -520 - 0.05 * (v.X - 3000));
            Assert.True(dip.DesignFloorZ <= minOver + 1e-6, $"design floor {dip.DesignFloorZ} not at or below the seam base over the floor {minOver}");
            Assert.True(dip.DesignFloorZ < -520 - 1);                                               // deeper than the centre value
            Assert.True(dip.UncappedBenchCount * p.BenchHeightM >= dip.ContourLevel - dip.DesignFloorZ - 1e-9);   // the stair reaches the rim
            // a NaN base at part of the floor does not poison the result
            var nan = PitFit.FromTerrain(WideBowl, 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => x < 2900 ? double.NaN : -520, narrowDown: true);
            Assert.NotNull(nan.Floor); Assert.True(double.IsFinite(nan.DesignFloorZ));
            // a NaN base at the centre means no seam: no narrowing
            var none = PitFit.FromTerrain(WideBowl, 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => double.NaN, narrowDown: true);
            Assert.True(double.IsFinite(none.DesignFloorZ) || none.Floor == null);
        }

        [Fact]
        public void Fit_Narrowing_NeverRaisesTheFloorAboveTheRim_AndRefusesRimsThatLeaveTheWindow()
        {
            const double cell = 25; var p = new PitDesignParameters();
            var above = PitFit.FromTerrain(WideBowl, 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => -100, narrowDown: true);
            Assert.NotNull(above.Floor);
            Assert.Equal(above.ContourLevel, above.DesignFloorZ, 9);                                // a seam base above the rim level: the floor stays at the rim
            // a seam so deep that no rim inside the 4 km window can hold the stair: no floor, instead of a rim that is cut by the window
            var deep = PitFit.FromTerrain(WideBowl, 1000, 1000, 5000, 5000, cell, p, 0.9, 0.9, (x, y) => -1000, narrowDown: true);
            Assert.Null(deep.Floor);
            Assert.Contains("holds the machine", deep.Note);
        }

        [Fact]
        public void SlopeSizing_FsGrowsWithTheBerm_FallsWithPorePressure_AndAnInvalidDesignHasNoFs()
        {
            var p = new PitDesignParameters();
            Func<double, int> sand = z => 1;
            double f90 = PitSlopeSizing.CriticalFs(p, 90, -300, 300, sand, 0.25, 8), f130 = PitSlopeSizing.CriticalFs(p, 130, -300, 300, sand, 0.25, 8);
            Assert.True(f90 > 1 && f130 > f90, $"Fs {f90:F2} at 90 m, {f130:F2} at 130 m");
            Assert.True(PitSlopeSizing.CriticalFs(p, 130, -300, 300, sand, 0.6, 8) < f130);
            Assert.True(double.IsNaN(PitSlopeSizing.CriticalFs(p, 40, -300, 300, sand, 0.25)));        // berm narrower than the ramp: no design, no Fs
            var steepBelt = new PitDesignParameters { BeltMaxGradeDeg = 10 };
            Assert.True(double.IsNaN(PitSlopeSizing.CriticalFs(steepBelt, 90, -300, 300, sand, 0.25, 8)));   // slope belts steeper than 10 degrees (30 m per 61.5 + 90 m is 11.2): the design refuses, no Fs
        }

        [Fact]
        public void SlopeSizing_UsesTheCallersParameters_NotDefaults()
        {
            var p = new PitDesignParameters { BeltMaxGradeDeg = 10.0 };
            Func<double, int> sand = z => 1;
            Assert.True(double.IsNaN(PitSlopeSizing.CriticalFs(p, 90, -300, 300, sand, 0.25, 8)));      // 30 m per (61.5 + 90) m is 11.2 degrees: refused at a 10 degree belt limit of the caller
            Assert.False(double.IsNaN(PitSlopeSizing.CriticalFs(new PitDesignParameters(), 90, -300, 300, sand, 0.25, 8)));   // valid at the default 16
        }

        [Fact]
        public void SlopeSizing_MinBerm_IsTheBeltGradeLimitWhenTheSlopeIsStable_AndNaNWhenNoBermHolds()
        {
            var p = new PitDesignParameters();
            Func<double, int> sand = z => 1;
            double fs;
            Assert.Equal(p.RampWidthM, PitSlopeSizing.MinBerm(p, -300, 300, sand, 1.25, 0.25, out fs, 8), 9);   // stable and belts easy at 26 degrees: only the ramp width bounds the berm
            Assert.True(fs >= 1.25);
            var steep = new PitDesignParameters { BeltMaxGradeDeg = 10 };                           // belts limited to 10 degrees: the belt grade bounds the berm
            double berm = PitSlopeSizing.MinBerm(steep, -300, 300, sand, 1.25, 0.25, out fs, 8);
            double beltLimit = steep.BenchHeightM / Math.Tan(10 * Math.PI / 180.0) - steep.BenchHeightM / Math.Tan(steep.BatterDeg * Math.PI / 180.0);
            Assert.InRange(berm, beltLimit - 0.5, beltLimit + 1.0);
            Assert.True(fs >= 1.25);
            Assert.True(double.IsNaN(PitSlopeSizing.MinBerm(p, -300, 300, sand, 50.0, 0.25, out _, 8)));   // no berm holds Fs 50
        }

        [Fact]
        public void SlopeSizing_TheCriticalFsIsTheMinimumOverTheNineSurfaces()
        {
            var p = new PitDesignParameters();
            double fs = PitSlopeSizing.CriticalFs(p, 130, -300, 300, z => 1, 0.25, out var per, 8);
            Assert.Equal(9, per.Length);
            Assert.All(per, v => Assert.True(!double.IsNaN(v) && v > 0));
            Assert.Equal(per.Min(), fs, 12);
            Assert.True(per.Max() > per.Min() * 1.05, "the surfaces differ, so a maximum or a first-surface mutant is visible");
        }

        [Fact]
        public void BenchFs_MatchesTheCulmannHeightOfAnUndrainedClay_AndFallsWithPorePressureAndBatter()
        {
            // phi = 0, ru = 0: planar failure at psi = beta/2 gives the Culmann critical height Hc = 4 c sin(beta) cos(phi) / (gamma (1 - cos(beta - phi))): Fs = 1 at h = Hc
            double c = 25, gamma = 20.5, beta = 38.0, b = beta * Math.PI / 180.0;
            double hc = 4 * c * Math.Sin(b) / (gamma * (1 - Math.Cos(b)));
            Assert.InRange(PitSlopeSizing.BenchFs(hc, beta, gamma, c, 0, 0), 0.99, 1.01);
            Assert.True(PitSlopeSizing.BenchFs(30, beta, gamma, 4, 33, 0.25) < PitSlopeSizing.BenchFs(30, beta, gamma, 4, 33, 0.0));
            Assert.True(PitSlopeSizing.BenchFs(30, 50, gamma, 4, 33, 0.0) < PitSlopeSizing.BenchFs(30, 30, gamma, 4, 33, 0.0));
            Assert.True(PitSlopeSizing.BenchFs(30, 25, gamma, 4, 33, 0.0) > 1.25);                    // a flat face in sand holds
            Assert.InRange(PitSlopeSizing.BenchFs(30, 38, 20, 4, 33, 0.25), 0.80, 0.84);               // pinned (pore term: mean depth half its maximum; peak would give 0.46)
            double phiR = 33 * Math.PI / 180.0, hc2 = 4 * 10 * Math.Sin(b) * Math.Cos(phiR) / (20 * (1 - Math.Cos(b - phiR)));   // Culmann with friction
            Assert.InRange(PitSlopeSizing.BenchFs(hc2, beta, 20, 10, 33, 0), 0.99, 1.01);
            Assert.True(double.IsPositiveInfinity(PitSlopeSizing.BenchFs(0, 38, 20, 4, 33, 0)));
        }

        [Fact]
        public void TheDefaultDesignHoldsItsBenchFaces_AndTheDemosSteepExcavatorBatterIsRefusedByDefault()
        {
            var floor = PitFloor.Ellipse(Cx, Cy, 300, 300, 120);
            var def = PitDesign.Create(floor, new PitDesignParameters { BenchCount = 3, FloorZ = -300 });
            Assert.True(def.Valid, string.Join("; ", def.Issues));                                  // 26 degrees: weakest in-situ layer, wet, Fs 1.36
            var steep = PitDesign.Create(floor, new PitDesignParameters { BenchCount = 3, FloorZ = -300, BatterDeg = 38 });   // no BenchFs given: the default check applies
            Assert.False(steep.Valid);
            Assert.Contains(steep.Issues, i => i.Contains("unstable"));
        }

        [Fact]
        public void TheDefaultBenchCheck_IsTheLeastFavourableOfTheInSituClasses_SandDecides()
        {
            var def = PitSlopeSizing.DefaultBenchFs(new PitDesignParameters());
            var g = SlopeStability3D.LayerPropsForClass(1);                                            // sand: the weakest face at every angle checked
            Assert.Equal(PitSlopeSizing.BenchFs(30, 28, g.UnitWeightKNPerM3, g.CohesionKPa, g.FrictionDeg, 0.25), def(-300, 28), 12);
            Assert.InRange(def(-300, 28), 1.23, 1.25);                                                 // below 1.25 at 28 degrees: only sand (class 1) fails there, the others hold
            for (int c = 0; c <= 3; ++c) { var h = SlopeStability3D.LayerPropsForClass(c); Assert.True(def(-300, 26) <= PitSlopeSizing.BenchFs(30, 26, h.UnitWeightKNPerM3, h.CohesionKPa, h.FrictionDeg, 0.25) + 1e-12); }
        }

        [Fact]
        public void StableFaceDeg_IsTheSteepestHoldingAngle_PerMaterialAndHeight()
        {
            double sand30 = PitSlopeSizing.StableFaceDeg(30, -300, z => 1, 0.25, 1.25);
            Assert.Equal(27.5, sand30, 9);                                                       // sand, wet, 30 m: Fs 1.298 at 27, 1.241 at 28, so the 0.5 degree grid gives 27.5 (below 1.25 from 28)
            Assert.True(PitSlopeSizing.BenchFs(30, sand30, 20, 4, 33, 0.25) >= 1.25 && PitSlopeSizing.BenchFs(30, sand30 + 0.5, 20, 4, 33, 0.25) < 1.25);
            Assert.True(PitSlopeSizing.StableFaceDeg(10, -300, z => 1, 0.25, 1.25) > sand30);      // a lower face holds a steeper angle
            Assert.True(PitSlopeSizing.StableFaceDeg(30, -300, z => 3, 0.25, 1.25) > sand30);      // lignite is stronger than sand
            Assert.Equal(0, PitSlopeSizing.StableFaceDeg(30, -300, z => 1, 0.25, 50.0));           // nothing holds Fs 50
        }

        [Fact]
        public void DumpAndFillFaces_HaveTheirOwnStableAngle_BelowThatOfInSituSand()
        {
            double dump30 = PitSlopeSizing.DumpFaceDeg(30);
            Assert.Equal(25.5, dump30, 9);                                                          // class 4 (c 6 kPa, phi 27): Fs 1.249 at 26, 1.30 at 25.5
            Assert.True(dump30 < PitSlopeSizing.StableFaceDeg(30, -300, z => 1, 0.25, 1.25));      // flatter than sand (27.5)
            Assert.True(PitSlopeSizing.DumpFaceDeg(10) > dump30);                                   // a lower dump face holds a steeper angle
            var floor = PitFloor.Ellipse(Cx, Cy, 300, 300, 120);
            var onDump = new PitDesignParameters { BenchCount = 2, FloorZ = -300 };                // the in-situ default batter of 26 degrees
            Assert.True(PitDesign.Create(floor, onDump).Valid);                                     // in-situ ground holds it
            onDump.BenchFs = PitSlopeSizing.DumpBenchFs(onDump);
            var refused = PitDesign.Create(floor, onDump);
            Assert.False(refused.Valid);                                                            // the same faces on made ground do not
            Assert.Contains(refused.Issues, i => i.Contains("unstable"));
            var flat = new PitDesignParameters { BenchCount = 2, FloorZ = -300, BatterDeg = dump30 };
            flat.BenchFs = PitSlopeSizing.DumpBenchFs(flat);
            Assert.DoesNotContain(PitDesign.Create(floor, flat).Issues, i => i.Contains("unstable"));
        }

        [Fact]
        public void AnUnstableBenchFace_IsRefused_ByTheDesign()
        {
            var p = new PitDesignParameters { BenchCount = 3, FloorZ = -300, BatterDeg = 38 };
            var floor = PitFloor.Ellipse(Cx, Cy, 300, 300, 120);
            Func<double, int> sand = z => 1;
            p.BenchFs = PitSlopeSizing.BenchFsFunction(p, sand, 0.25);
            var bad = PitDesign.Create(floor, p);                                                        // 30 m face at 38 degrees in wet sand: Fs below 1
            Assert.False(bad.Valid);
            Assert.Contains(bad.Issues, i => i.Contains("unstable"));
            double a = PitSlopeSizing.MaxStableBatter(p, -300, 3, sand, 0.25, 1.25);
            Assert.InRange(a, 10, 37);                                                                    // flatter than the 38 degree default
            var ok = new PitDesignParameters { BenchCount = 3, FloorZ = -300, BatterDeg = Math.Max(a, 10) };
            ok.BenchFs = PitSlopeSizing.BenchFsFunction(ok, sand, 0.25);
            Assert.DoesNotContain(PitDesign.Create(floor, ok).Issues, i => i.Contains("unstable"));
            // layered ground: strong lignite below -270 holds, sand above does not: the bench at the toe -300 is lignite (middle -285), the bench from -270 is sand (middle -255):
            // looking at the toe height, only the bottom bench or only the first bench would miss the sand benches
            var layered = new PitDesignParameters { BenchCount = 3, FloorZ = -300, BatterDeg = 38 };
            Func<double, int> layers = z => z < -270 ? 3 : 1;   // lignite (c 45 kPa, phi 30) below, sand above
            layered.BenchFs = PitSlopeSizing.BenchFsFunction(layered, layers, 0.25);
            Assert.Contains(PitDesign.Create(floor, layered).Issues, i => i.Contains("unstable"));
            Assert.Contains("bench 2", PitDesign.Create(floor, layered).Issues.First(i => i.Contains("unstable")));            // the lignite bench 1 passes, the sand bench 2 is the first refused
            double aLayered = PitSlopeSizing.MaxStableBatter(layered, -300, 3, layers, 0.25, 1.25);
            Assert.True(aLayered <= PitSlopeSizing.MaxStableBatter(layered, -300, 1, layers, 0.25, 1.25));
            Assert.True(aLayered < 38 && PitSlopeSizing.MaxStableBatter(layered, -300, 1, layers, 0.25, 1.25) >= 28);          // the lignite bench alone holds more than the sand ones
            // a NaN factor of safety is refused, not passed
            var nanp = new PitDesignParameters { BenchCount = 2, FloorZ = -300 };
            nanp.BenchFs = (zToe, deg) => double.NaN;
            Assert.Contains(PitDesign.Create(floor, nanp).Issues, i => i.Contains("unstable"));
            var clay = new PitDesignParameters { BenchCount = 3, FloorZ = -300, BatterDeg = 38 };
            clay.BenchFs = PitSlopeSizing.BenchFsFunction(clay, z => 2, 0.0);
            Assert.DoesNotContain(PitDesign.Create(floor, clay).Issues, i => i.Contains("unstable"));   // dry clay (c 25 kPa, phi 22) holds a 30 m face at 38 degrees
        }

        [Fact]
        public void OriginalSurface_OfABowlInATiltedPlane_GivesThePlaneBack_AndTheRimOfThePit()
        {
            double Plane(double x, double y) => 100 + 0.02 * x + 0.01 * y;
            double Terrain(double x, double y) { double r2 = (x - 5000) * (x - 5000) + (y - 5200) * (y - 5200); double depth = Math.Max(0, 300 * (1 - r2 / (1200.0 * 1200.0))); return Plane(x, y) - depth; }
            var o = PitOriginalSurface.Reconstruct(Terrain, 0, 0, 10000, 10000, 25);
            Assert.Equal("", o.Note);
            foreach (var (x, y) in new[] { (500.0, 800.0), (9000.0, 9500.0), (5000.0, 5200.0), (2000.0, 7000.0) }) Assert.Equal(Plane(x, y), o.ZAt(x, y), 0);   // within 1 m
            Assert.True(o.Rms < 1.0);
            Assert.InRange(o.TiltDeg, 1.0, 1.4);
            // the hull: the circle where the depth exceeds 30 m, radius 1200 sqrt(0.9) = 1138 m
            var fl = new PitFloor(o.Hull, o.DeepestX, o.DeepestY);
            Assert.InRange(-fl.SignedDistance(5000, 5200), 1138 - 60, 1138 + 30);
            Assert.True(o.HullFitShare > 0.9);
            Assert.InRange(o.DeepestX, 4950, 5050);
            // a pit at the window edge: the fit ring is cut, refused with a note instead of a skewed plane
            var edge = PitOriginalSurface.Reconstruct((x, y) => Terrain(x - 4200, y), 0, 0, 10000, 10000, 25);
            Assert.Contains("window edge", edge.Note);
            // no pit in the window: a note, not a one-cell hull
            var flat = PitOriginalSurface.Reconstruct((x, y) => 100 - Math.Max(0, 10 * (1 - ((x - 5000) * (x - 5000) + (y - 5000) * (y - 5000)) / (1000.0 * 1000.0))), 0, 0, 10000, 10000, 25);   // a 10 m dent: no pit
            Assert.Contains("no pit", flat.Note);
            // a 150 m high dump inside the ring is trimmed away: the plane is still recovered; a pit larger than the starting ring radius is found by the iteration
            double Dumped(double x, double y) { double r2 = (x - 5000 - 2500) * (x - 5000 - 2500) + (y - 5200) * (y - 5200); return Terrain(x, y) + (r2 < 400.0 * 400.0 ? 150 * (1 - r2 / (400.0 * 400.0)) : 0); }
            var dumped = PitOriginalSurface.Reconstruct(Dumped, 0, 0, 10000, 10000, 25);
            Assert.Equal("", dumped.Note);
            Assert.Equal(Plane(2000, 7000), dumped.ZAt(2000, 7000), 0);
            double Big(double x, double y) { double r2 = (x - 6000) * (x - 6000) + (y - 5000) * (y - 5000); return Plane(x, y) - Math.Max(0, 300 * (1 - r2 / (2300.0 * 2300.0))); }
            var big = PitOriginalSurface.Reconstruct(Big, 0, 0, 12000, 10000, 25);
            Assert.Equal("", big.Note);
            Assert.InRange(-new PitFloor(big.Hull, big.DeepestX, big.DeepestY).SignedDistance(6000, 5000), 2300 * Math.Sqrt(0.9) - 80, 2300 * Math.Sqrt(0.9) + 30);   // radius above the starting ring (1500 m)
            Assert.InRange(big.HullFitShare, 0.9, 1.0);
        }

        [Fact]
        public void SeamBaseZ_IsTheDeepestCoalBaseBelowTheLocalHorizon()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -600, zMax: 150, flatZ: 50, tiles: 8);
            double deepest = DgmTileStore.LayerTable.Where(l => l.cls == 3 && l.d1 < 1e8).Max(l => l.d1);
            var f = PitGeology.SeamBaseZ(store);
            foreach (var (x, y) in new[] { (Cx, Cy), (Cx + 700, Cy - 500) }) Assert.Equal(store.LocalHorizonZRef(x, y) - deepest, f(x, y), 9);
        }

        [Fact]
        public void BenchHeightAboveTheWheelsReach_IsADesignIssue()
        {
            var spec = ExcavatorSpec.Bagger288;
            var ok = PitDesign.Create(PitFloor.Ellipse(Cx, Cy, 300, 300, 120), new PitDesignParameters { BenchCount = 2, FloorZ = 0, BenchHeightM = spec.Reach - 1 });
            Assert.DoesNotContain(ok.Issues, i => i.Contains("reach"));
            var bad = PitDesign.Create(PitFloor.Ellipse(Cx, Cy, 300, 300, 120), new PitDesignParameters { BenchCount = 2, FloorZ = 0, BenchHeightM = spec.Reach + 2 });
            Assert.False(bad.Valid);
            Assert.Contains(bad.Issues, i => i.Contains("reach"));
        }

        [Fact]
        public void Fit_DeepensTheDesignFloorToTheSeamBase_AndOnlyThenAndNeverRaisesIt()
        {
            const double cell = 25;
            var p = new PitDesignParameters();
            var plain = PitFit.FromTerrain((x, y) => Bowl(x, y), 0, 0, 6000, 6000, cell, p);
            Assert.Equal(plain.FloorZ, plain.DesignFloorZ, 9);                                       // no seam: the floor stays at the contour level
            var deep = PitFit.FromTerrain((x, y) => Bowl(x, y), 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => plain.FloorZ - 70);
            Assert.Equal(plain.FloorZ, deep.FloorZ, 9);                                              // the contour (the floor outline) is unchanged
            Assert.Equal(plain.FloorZ - 70, deep.DesignFloorZ, 9);
            Assert.True(deep.UncappedBenchCount >= plain.UncappedBenchCount + 2);                    // 70 m = 3 more 30 m benches, counted from the deeper floor
            var high = PitFit.FromTerrain((x, y) => Bowl(x, y), 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => plain.FloorZ + 70);
            Assert.Equal(plain.FloorZ, high.DesignFloorZ, 9);                                        // a seam base above the contour never raises the floor
            var inf = PitFit.FromTerrain((x, y) => Bowl(x, y), 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => double.NegativeInfinity);
            Assert.Equal(plain.FloorZ, inf.DesignFloorZ, 9);                                         // a non-finite seam base is ignored
            var nan = PitFit.FromTerrain((x, y) => Bowl(x, y), 0, 0, 6000, 6000, cell, p, 0.9, 0.9, (x, y) => double.NaN);
            Assert.Equal(plain.FloorZ, nan.DesignFloorZ, 9);
        }

        // ---------------------------------------------------------------- fit to a terrain

        static double Bowl(double x, double y, double cx = 3000, double cy = 3000, double dz = 0) => -100 + dz + 0.0004 * ((x - cx) * (x - cx) + (y - cy) * (y - cy));

        [Fact]
        public void Fit_OfAParaboloidPit_FindsItsFloorContour_AndTheDesignIsValid()
        {
            const double cell = 25;
            var fit = PitFit.FromTerrain((x, y) => Bowl(x, y), 0, 0, 6000, 6000, cell, new PitDesignParameters());
            Assert.NotNull(fit.Floor);
            Assert.Equal(-100, fit.MinZ, 0);                                                         // deepest cell: within a cell's height spread of the paraboloid's tip
            double r = Math.Sqrt((fit.FloorZ + 100) / 0.0004);                                       // the contour radius at the chosen level
            Assert.InRange(fit.InscribedM / r, 0.88, 1.02);                                          // the hull of cell centres loses up to one cell
            PitDesign.WorkingBerm(new PitDesignParameters(), out _, out double belt);
            Assert.True(fit.InscribedM >= belt + 60 - 1e-9);                                         // the machine's stand-off, belt and 60 m fit in the floor
            Assert.InRange(fit.FloorFitShare, 0.95, 1.0);
            Assert.False(fit.ReachesWindowEdge);
            Assert.True(fit.Ok, fit.Note);
            var p = new PitDesignParameters { FloorZ = fit.FloorZ, BenchCount = fit.BenchCount };
            var d = PitDesign.Create(fit.Floor, p);
            Assert.True(d.Valid, string.Join("; ", d.Issues));
            Assert.True(fit.BenchCount < fit.UncappedBenchCount);                                    // the corners of the window are 7 km high: the cap is what keeps the design inside
            Assert.True(fit.WindowShare >= 0.9);
        }

        [Fact]
        public void Fit_CapsTheBenchesAtTheWindow_AndIsInvariantUnderShiftAndDatum()
        {
            const double cell = 25;
            // a small window: the uncapped design would leave it
            var small = PitFit.FromTerrain((x, y) => Bowl(x, y, 1500, 1500), 0, 0, 3000, 3000, cell, new PitDesignParameters());
            Assert.True(small.UncappedBenchCount > small.BenchCount, $"{small.UncappedBenchCount} -> {small.BenchCount}");
            Assert.True(small.WindowShare >= 0.9 || small.BenchCount == 1);
            Assert.Equal(small.WindowShare >= 0.9, small.Ok);                                        // a design that leaves the window is flagged, not silent
            // a window that cuts the pit itself is flagged
            var cut = PitFit.FromTerrain((x, y) => Bowl(x, y, 100, 1500), 0, 0, 3000, 3000, cell, new PitDesignParameters());
            Assert.False(cut.Ok);
            // no data: NaN cells are never the deepest cell
            var holes = PitFit.FromTerrain((x, y) => Math.Abs(x - 3000) < 40 && Math.Abs(y - 3000) < 40 ? double.NaN : Bowl(x, y), 0, 0, 6000, 6000, cell, new PitDesignParameters());
            Assert.True(holes.MinZ > -100.5 && holes.Floor != null);
            Assert.False(PitFit.FromTerrain((x, y) => double.NaN, 0, 0, 1000, 1000, cell, new PitDesignParameters()).Ok);
            // shift by whole cells and a datum change
            var a = PitFit.FromTerrain((x, y) => Bowl(x, y, 3000, 3000), 0, 0, 6000, 6000, cell, new PitDesignParameters());
            var b = PitFit.FromTerrain((x, y) => Bowl(x - 1000, y + 500, 3000, 3000, 700), 1000, -500, 7000, 5500, cell, new PitDesignParameters());
            Assert.Equal(a.FloorZ + 700, b.FloorZ, 6);
            Assert.Equal(a.BenchCount, b.BenchCount);
            Assert.Equal(a.InscribedM, b.InscribedM, 3);
            Assert.Equal(a.Floor.Cx + 1000, b.Floor.Cx, 3);
            Assert.Equal(a.Floor.Cy - 500, b.Floor.Cy, 3);
        }

        [Fact]
        public void Fit_OfTwoLobes_FlagsAPoorHullInTheNote()
        {
            // two pits joined by a narrow saddle: the hull of the flooded region overshoots until the lobes are wide
            double Dumbbell(double x, double y) => Math.Min(Bowl(x, y, 2000, 3000), Bowl(x, y, 4300, 3000) + 0.0) + 0.0;
            var fit = PitFit.FromTerrain(Dumbbell, 0, 0, 6000, 6000, 25, new PitDesignParameters());
            Assert.NotNull(fit.Floor);
            Assert.Equal(fit.Note == "", fit.FloorFitShare >= 0.9);                                   // a poor fit is flagged in the note, not hidden
        }

        [Fact]
        public void Fit_RejectsAHullThatOvershootsAnArm_AndCentresTheRaysOnTheLargestInscribedCircle()
        {
            // a bowl with a narrow trench running out of it: at the first level that holds a machine the hull of the flooded region spans the trench
            // and most of it is higher ground; the fit goes up until the hull fits
            double Arm(double x, double y) => Math.Abs(y - 3000) < 60 && x > 3000 && x < 5200 ? -99 + 0.004 * (x - 3000) : double.MaxValue;
            var fit = PitFit.FromTerrain((x, y) => Math.Min(Bowl(x, y), Arm(x, y)), 0, 0, 6000, 6000, 25, new PitDesignParameters());
            Assert.Equal("", fit.Note);
            Assert.True(fit.FloorFitShare >= 0.9);
            Assert.True(fit.FloorZ > -85 + 1e-9, $"level {fit.FloorZ}: the first level that holds a machine (-85) has a poor hull and must be skipped");
            // the ray origin is the pole of the hull: no point of the hull has a larger inscribed circle (brute force on a 10 m raster)
            double best = 0;
            for (double y = 0; y < 6000; y += 10) for (double x = 0; x < 6000; x += 10) best = Math.Max(best, -fit.Floor.SignedDistance(x, y));
            Assert.True(fit.InscribedM >= best - 10, $"pole {fit.InscribedM:F1} m against brute force {best:F1} m");
            Assert.Equal(fit.InscribedM, -fit.Floor.SignedDistance(fit.Floor.Cx, fit.Floor.Cy), 6);
        }
    }
}