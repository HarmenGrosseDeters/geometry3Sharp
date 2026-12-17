using System;
using System.Collections.Generic;
using System.Linq;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.LigniteStress
{
    /// <summary>
    /// Whole-simulation frame test (part 3 of #3000): the same procedural pit, laid out at two places of equal canvases (shift a multiple of the 80 m planning lattice),
    /// the geology anchored to the pit by <see cref="DgmTileStore.GeologyAnchorX"/>, run through <see cref="AutoMineCoordinator"/>. The coordinator works in float32
    /// positions, so bit identity is not claimed: the claim is that the cut count and the first cuts agree with the shift removed, and the divergence time is reported.
    /// </summary>
    public class LigniteWholeSimTests
    {
        readonly ITestOutputHelper _out;
        public LigniteWholeSimTests(ITestOutputHelper o) { _out = o; }

        static DgmTileStore Pit(double cx, double cy)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0, tiles: 3, digMode: DigMode.ExactBoolean);
            store.CarveSector(cx, cy, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            store.GeologyAnchorX = cx; store.GeologyAnchorY = cy;
            store.GeologyHorizonShiftM = 0.0;
            return store;
        }

        static double CoalM3, OverburdenM3;   // of the last Run (tests of this class do not run in parallel with each other: one class, xUnit runs its tests serially)

        static List<DigCutRecord> Run(DgmTileStore store, int steps, float dt)
        {
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f,
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };
            string msg = coord.BuildAndStart(store, net, 2, 1, opts);
            Assert.True(coord.IsActive, msg);
            for (int i = 0; i < steps; ++i) coord.Step(dt, 0.05f, store, net, out _);
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            CoalM3 = rep.CoalDeliveredBankM3; OverburdenM3 = rep.OverburdenDeliveredBankM3;
            return new List<DigCutRecord>(store.DigLog);
        }

        const double TotalTolerance = 1e-6;
        static double RelativeDifference(double a, double b) => Math.Abs(a - b) / Math.Max(1.0, Math.Abs(a));

        [Fact]
        public void TotalTolerance_KillsAOneInTenThousandShift_AndKeepsTheObservedRounding()
        {
            const double v = 38541232.566;
            Assert.True(RelativeDifference(v, v + 0.03) < TotalTolerance);             // ops' local difference (8e-10)
            Assert.True(RelativeDifference(v, v + 5.4e-4) < TotalTolerance);           // the 12000-step runner difference (1.4e-11)
            Assert.False(RelativeDifference(v, v * (1 + 1e-4)) < TotalTolerance);      // the mutant: a volume off by 1e-4
            Assert.False(RelativeDifference(v, v * (1 + 1e-5)) < TotalTolerance);
        }

        static int Steps() => int.TryParse(Environment.GetEnvironmentVariable("G3_WHOLESIM_STEPS"), out int n) ? n : 150;

        static (int n, int firstDiff, double maxPos, double maxOther) Compare(List<DigCutRecord> a, List<DigCutRecord> b, double dx, double dy, double tol = 1e-2)
        {
            int n = Math.Min(a.Count, b.Count), first = -1; double mp = 0, mo = 0;
            for (int i = 0; i < n; ++i) {
                double d = Math.Max(Math.Abs(a[i].Px + dx - b[i].Px), Math.Abs(a[i].Py + dy - b[i].Py));
                double o = Math.Max(Math.Max(Math.Abs(a[i].Axis - b[i].Axis), Math.Abs(a[i].Lo - b[i].Lo)), Math.Max(Math.Abs(a[i].Hi - b[i].Hi), Math.Abs(a[i].FloorZ - b[i].FloorZ)));
                mp = Math.Max(mp, d); mo = Math.Max(mo, o);
                if (first < 0 && Math.Max(d, o) > tol) first = i;
            }
            return (n, first, mp, mo);
        }

        // Slow: two coordinator runs on a 3 km canvas (the step count is G3_WHOLESIM_STEPS, default 150)
        [Fact]
        [Trait("Category", "Nightly")] // two coordinator runs on a 3 km canvas, about 12 s each at the default 150 steps (the run is the check)
        public void ShiftedPit_GivesTheSameCuts_UpToFloatRounding()
        {
            double dx = -320.0, dy = -400.0;   // multiples of the 80 m planning lattice
            int steps = Steps();
            var sa = Pit(1500.0, 1500.0); var sb = Pit(1500.0 + dx, 1500.0 + dy);
            Assert.True(GeologyProbe(sa, sb, dx, dy) < 1e-9);
            var a = Run(sa, steps, 2.0f); double coalA = CoalM3, obA = OverburdenM3;
            var b = Run(sb, steps, 2.0f); double coalB = CoalM3, obB = OverburdenM3;
            var c = Compare(a, b, dx, dy);
            // the belts deliver nothing within the default 150 steps, so material equality is asserted only where something was delivered (a longer G3_WHOLESIM_STEPS)
            _out.WriteLine($"material delivered: coal A {coalA:F3} B {coalB:F3}, overburden A {obA:F3} B {obB:F3} m3");
            if (coalA + obA > 0.0) { Assert.Equal(coalA, coalB, 3); Assert.Equal(obA, obB, 3); }
            _out.WriteLine($"{steps} steps: cuts A {a.Count}, B {b.Count}; compared {c.n}; max position diff {c.maxPos:E2} m, other fields {c.maxOther:E2}; first cut beyond 1 cm: {c.firstDiff}; excavated A {sa.ExcavatedM3:F3} B {sb.ExcavatedM3:F3} m3");
            Assert.True(a.Count > 0);
            Assert.Equal(a.Count, b.Count);
            Assert.True(c.firstDiff < 0, "cut " + c.firstDiff + " differs");
            // The excavated total is a sum of volumes of cuts whose placement is a float32 (Vector2) quantity: a coordinate near 3000 m has a spacing of 2.4e-4 m (2^-12),
            // so a cut moves by up to half of that between the two canvas positions. For a cut of 6 m or more that is a relative volume change of at most 2e-5, with a random
            // sign; over hundreds of cuts the sum of such errors is of the order 2e-5 / sqrt(N) = 1e-6. The bound is therefore relative, 1e-6, not an absolute number of decimals
            // (which on a total of 3.9e7 m3 asked for a relative 1e-11, far below the float32 precision of the planner). A wrong shift or an unanchored geology changes the
            // total by percent, five orders above the bound (the canaries).
            double rel = RelativeDifference(sa.ExcavatedM3, sb.ExcavatedM3);
            _out.WriteLine($"relative difference of the excavated total: {rel:E2}");
            Assert.True(rel < TotalTolerance, $"excavated total differs by a relative {rel:E2}");
        }

        [Fact]
        public void Clone_KeepsTheGeologyShiftAndAnchor()
        {
            var s = Pit(1300.0, 1100.0);
            s.GeologyHorizonShiftM = 7.5;
            var c = s.Clone();
            Assert.Equal(7.5, c.GeologyHorizonShiftM);
            Assert.Equal(1300.0, c.GeologyAnchorX); Assert.Equal(1100.0, c.GeologyAnchorY);
            for (int i = 0; i < 6; ++i) { double x = 900.0 + 230.0 * i, y = 700.0 + 190.0 * i; Assert.Equal(s.LocalHorizonZRef(x, y), c.LocalHorizonZRef(x, y)); }
            var d = DgmTileStore.CreateFlatForTest(flatZ: 80.0, tiles: 3).Clone();   // default anchor (canvas centre) stays NaN
            Assert.True(double.IsNaN(d.GeologyAnchorX) && double.IsNaN(d.GeologyAnchorY));
        }

        // canary 1: the geology left at the canvas centre (not moved with the pit) is seen by the geology probe
        [Fact]
        public void Canary_UnanchoredGeology_IsDetectedByTheProbe()
        {
            double dx = -320.0, dy = -400.0;
            var sa = Pit(1500.0, 1500.0); var sb = Pit(1500.0 + dx, 1500.0 + dy);
            Assert.True(GeologyProbe(sa, sb, dx, dy) < 1e-9, "anchored geology must agree");
            sb.GeologyAnchorX = double.NaN; sb.GeologyAnchorY = double.NaN;
            Assert.True(GeologyProbe(sa, sb, dx, dy) > 1.0, "an unanchored geology went unnoticed");
        }

        /// <summary> largest difference of the reference horizon and the seam surfaces at 64 world points, B at the shifted position </summary>
        static double GeologyProbe(DgmTileStore a, DgmTileStore b, double dx, double dy)
        {
            double m = 0;
            for (int i = 0; i < 8; ++i) for (int j = 0; j < 8; ++j) {
                double x = 1000.0 + 150.0 * i, y = 1100.0 + 130.0 * j;
                m = Math.Max(m, Math.Abs(a.LocalHorizonZRef(x, y) - b.LocalHorizonZRef(x + dx, y + dy)));
                var sa = a.SeamZ(x, y); var sb = b.SeamZ(x + dx, y + dy);
                m = Math.Max(m, Math.Max(Math.Abs(sa.roofZ - sb.roofZ), Math.Abs(sa.baseZ - sb.baseZ)));
            }
            return m;
        }

        // canary 2: a shift that is not the one applied (80 m off) must be seen by the cut comparison
        [Fact]
        [Trait("Category", "Nightly")] // two coordinator runs on a 3 km canvas, about 12 s each
        public void Canary_WrongShift_IsDetectedByTheComparison()
        {
            double dx = -320.0, dy = -400.0;
            var a = Run(Pit(1500.0, 1500.0), Steps(), 2.0f);
            var b = Run(Pit(1500.0 + dx, 1500.0 + dy), Steps(), 2.0f);
            var c = Compare(a, b, dx + 80.0, dy);
            Assert.True(c.firstDiff >= 0, "an 80 m error in the shift went unnoticed");
        }
    }
}
