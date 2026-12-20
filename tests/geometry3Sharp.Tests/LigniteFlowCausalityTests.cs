using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Causality of the lignite demo's material flow (non-certified demo model, assumed parameters): a full downstream stage stops the stage in
    /// front of it, nothing is lost on the way, spoil the terrain cannot take stays in the spreader, machines stop while they are down.
    /// </summary>
    public class LigniteFlowCausalityTests
    {
        static (DgmTileStore store, ConveyorNetwork net, SpreaderAgent spreader) Chain(double bufferBank = 250.0)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 200f), new Vector2(800f, 200f) }, new Vector2(850f, 120f));
            foreach (var s in net.Segments) s.BufferBankM3 = bufferBank;
            var spreader = new SpreaderAgent();
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            return (store, net, spreader);
        }

        // Slow: 3.7 s alone (40000 belt steps) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void BlockedSpreader_StopsTheFeed_QueuesStayBounded_AndNothingIsLost()
        {
            var (store, net, spreader) = Chain();
            double maxCut = 200.0, fed = 0;
            double worstOver = 0;
            // the spreader is never stepped (it is down): the belts fill up and the machine in front of them must stop
            for (int i = 0; i < 20000; ++i) {
                if (net.CanAcceptCut(null)) { net.EnqueueCut(new double[] { 0.0, maxCut, 0.0, 0.0, 0.0 }); fed += maxCut; }
                net.Step(2.0, spreader);
                foreach (var s in net.Segments) worstOver = Math.Max(worstOver, s.QueueBankM3 - s.BufferBankM3);
            }
            Assert.False(net.CanAcceptCut(null));                       // the feed is interlocked
            Assert.True(worstOver <= maxCut + 1e-6, $"queue exceeded its buffer by {worstOver}");
            Assert.Equal(fed, net.TotalEnqueuedBankM3, 6);
            double held = net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3;
            Assert.Equal(fed, net.OverburdenDeliveredBankM3 + held, 6);  // nothing vanished
            Assert.True(held <= net.BufferCapacityBankM3 + net.Segments.Sum(s => s.MaxLoadBankM3) + maxCut, $"held {held}");
            Assert.True(spreader.PendingBankM3 <= spreader.BufferBankM3 + maxCut + 1e-6);
            Assert.Contains(net.Segments, s => s.BlockedSeconds > 0);

            // the spreader comes back (flat ground has no room, so its buffer is made unlimited here: this part checks the drain, not the placement)
            spreader.BufferBankM3 = double.MaxValue;
            for (int i = 0; i < 20000; ++i) {
                net.Step(2.0, spreader);
                spreader.Step(2.0, store, net.DumpBenchSegment, out _, flushAll: true);
            }
            Assert.Equal(0.0, net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 6);
            Assert.Equal(fed, spreader.DumpedBankM3 + spreader.PendingBankM3, 3);
            Assert.True(net.CanAcceptCut(null));
        }

        [Fact]
        public void Canary_WithoutTheInterlock_TheSameChainPilesUpWithoutLimit()
        {
            // same blocked chain as above, but the feeder ignores CanAcceptCut (the behaviour before the flow model): the queue grows with the time
            var (store, net, spreader) = Chain();
            double fed = 0;
            for (int i = 0; i < 20000; ++i) { net.EnqueueCut(new double[] { 0.0, 200.0, 0.0, 0.0, 0.0 }); fed += 200.0; net.Step(2.0, spreader); }
            double over = net.Segments.Max(s => s.QueueBankM3 - s.BufferBankM3);
            Assert.True(over > 1.0e6, "queue over buffer " + over);          // millions of m3 waiting: the 28 % phantom stockpile of the review
            Assert.Equal(fed, net.OverburdenDeliveredBankM3 + net.OverburdenInTransitBankM3, 6);   // still conserved, just not bounded
        }

        [Fact]
        public void Availability_NonFiniteStep_DoesNotHang()
        {
            var m = new MachineAvailability(34.0, 6.0, 3);
            m.Advance(double.PositiveInfinity);
            m.Advance(double.NaN);
            Assert.Equal(0.0, m.UpSeconds + m.DownSeconds, 9);
        }

        [Fact]
        public void Routing_UsesAllSpreadersOfALargeFleet_AndLeastLoadedOfTheClassBlock()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreaders = Enumerable.Range(0, 6).Select(i => ($"sp{i}", (IReadOnlyList<Vector2>)new List<Vector2> { new Vector2(100f + 120f * i, 200f), new Vector2(200f + 120f * i, 200f) })).ToList();
            net.BuildMultiTopology(store, new[] { ("exc0", new Vector2(500f, 700f)) }, spreaders, new Vector2(850f, 120f));
            var used = new HashSet<string>();
            for (int i = 0; i < 600; ++i) {
                net.EnqueueCut(new double[] { 20.0, 100.0, 20.0, 0.0, 20.0 });
                net.Step(30.0, _ => null);
                foreach (var s in net.Segments)
                    if (s.Name.StartsWith("Verbindungsband") && s.Packets.Count + s.Queue.Count > 0) used.Add(s.Name);
            }
            Assert.Equal(6, used.Count);   // before: only 3 of 6 spreaders ever received material
        }

        /// <summary> Link belts (Verbindungsband) that received material when only the given class is fed to a two-spreader fleet </summary>
        static HashSet<string> TwoSpreaderLinksUsed(int materialClass)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            var spreaders = Enumerable.Range(0, 2).Select(i => ($"sp{i}", (IReadOnlyList<Vector2>)new List<Vector2> { new Vector2(150f + 300f * i, 200f), new Vector2(350f + 300f * i, 200f) })).ToList();
            net.BuildMultiTopology(store, new[] { ("exc0", new Vector2(500f, 700f)) }, spreaders, new Vector2(850f, 120f));
            var used = new HashSet<string>();
            var cut = new double[5];
            cut[materialClass] = 150.0;
            double fed = 0;
            for (int i = 0; i < 600; ++i) {
                if (net.CanAcceptCut(null)) { net.EnqueueCut(cut); fed += cut[materialClass]; }
                net.Step(30.0, _ => null);
                foreach (var s in net.Segments)
                    if (s.Name.StartsWith("Verbindungsband") && s.Packets.Count + s.Queue.Count > 0) used.Add(s.Name);
            }
            // routing only picks a destination: everything fed is still on the belts or delivered, nothing created or dropped
            Assert.True(fed > 0);
            Assert.Equal(fed, net.TotalEnqueuedBankM3, 6);
            Assert.Equal(fed, net.OverburdenDeliveredBankM3 + net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 6);
            return used;
        }

        [Theory]
        [InlineData(1)]   // sand
        [InlineData(4)]   // gravel
        public void TwoSpreaders_ShareTheSandAndGravel_WhenOneFallsBehind(int materialClass)
        {
            // Nothing takes material off the dump belts here, so the first spreader's chain fills and the bulk material must move to the other one.
            // Before: sand and gravel always went to the second spreader, so it capped the fleet at its nameplate while the first stood idle.
            var used = TwoSpreaderLinksUsed(materialClass);
            Assert.Equal(new[] { "Verbindungsband -> sp0", "Verbindungsband -> sp1" }, used.OrderBy(x => x, StringComparer.Ordinal));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Distributor_SwitchesClayToTheOtherSpreader_WhenItsSpreaderCannotTakeIt(bool takeover)
        {
            // sp0 (the clay spreader) is full and takes nothing; sp1 takes everything. Holding the clay at the distributor would stop the whole
            // distributor belt (head-of-line); with takeover the flow goes on to sp1 and the deviation is booked.
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork { TakeoverWhenFull = takeover };
            var spreaders = Enumerable.Range(0, 2).Select(i => ($"sp{i}", (IReadOnlyList<Vector2>)new List<Vector2> { new Vector2(150f + 300f * i, 200f), new Vector2(350f + 300f * i, 200f) })).ToList();
            net.BuildMultiTopology(store, new[] { ("exc0", new Vector2(500f, 700f)) }, spreaders, new Vector2(850f, 120f));
            var full = new SpreaderAgent();
            full.ReceiveOverburden(2, full.BufferBankM3 + 1.0);
            Assert.False(full.CanReceive);
            double fed = 0;
            bool sp1GotClay = false;
            for (int i = 0; i < 600; ++i) {
                if (net.CanAcceptCut(null)) { net.EnqueueCut(new double[] { 0.0, 0.0, 150.0, 0.0, 0.0 }); fed += 150.0; }
                net.Step(30.0, id => id == "sp0" ? full : null);
                sp1GotClay |= net.Segments.Any(s => s.Name == "Verbindungsband -> sp1" && s.Packets.Count + s.Queue.Count > 0);
            }
            Assert.Equal(takeover, sp1GotClay);
            if (takeover) {
                Assert.True(net.TakeoverBankM3 > 0.5 * fed, $"{net.TakeoverBankM3} of {fed}");   // once sp0's chain is full, nearly all clay goes on
                Assert.True(net.OverburdenDeliveredBankM3 > 0.5 * fed);
            } else {
                Assert.Equal(0.0, net.TakeoverBankM3);
                Assert.True(fed < 10_000.0, $"{fed}");   // the held clay stops the chain: little more than the belts and buffers hold is fed
            }
            Assert.Equal(fed, net.OverburdenDeliveredBankM3 + net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 6);
        }

        [Fact]
        public void Takeover_PicksTheLeastLoadedSpreaderThatIsNotFull()
        {
            // review of PR 2943: an alternative that is itself full is never chosen; among the others the least loaded one is; ties go to the first
            Assert.Equal(2, ConveyorNetwork.PickTakeoverCandidate(new[] { (false, 300.0), (true, 10.0), (false, 120.0), (false, 250.0) }));
            Assert.Equal(-1, ConveyorNetwork.PickTakeoverCandidate(new[] { (true, 0.0), (true, 5.0) }));
            Assert.Equal(0, ConveyorNetwork.PickTakeoverCandidate(new[] { (false, 80.0), (false, 80.0) }));
            Assert.Equal(-1, ConveyorNetwork.PickTakeoverCandidate(System.Array.Empty<(bool, double)>()));
        }

        [Fact]
        public void Takeover_ThreeSpreaders_SkipsAFullAlternative()
        {
            // sp0 (the clay spreader) and sp1 take nothing; sp2 takes everything. Once sp1's chain is full too, the clay goes to sp2 only.
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork { TakeoverWhenFull = true };
            var spreaders = Enumerable.Range(0, 3).Select(i => ($"sp{i}", (IReadOnlyList<Vector2>)new List<Vector2> { new Vector2(150f + 300f * i, 200f), new Vector2(350f + 300f * i, 200f) })).ToList();
            net.BuildMultiTopology(store, new[] { ("exc0", new Vector2(500f, 700f)) }, spreaders, new Vector2(1150f, 120f));
            var full0 = new SpreaderAgent(); full0.ReceiveOverburden(2, full0.BufferBankM3 + 1.0);
            var full1 = new SpreaderAgent(); full1.ReceiveOverburden(2, full1.BufferBankM3 + 1.0);
            double fed = 0;
            bool sp2GotClay = false;
            for (int i = 0; i < 900; ++i) {
                if (net.CanAcceptCut(null)) { net.EnqueueCut(new double[] { 0.0, 0.0, 150.0, 0.0, 0.0 }); fed += 150.0; }
                net.Step(30.0, id => id == "sp0" ? full0 : id == "sp1" ? full1 : null);
                sp2GotClay |= net.Segments.Any(s => s.Name == "Verbindungsband -> sp2" && s.Packets.Count + s.Queue.Count > 0);
            }
            Assert.True(sp2GotClay);
            Assert.True(fed > 20_000.0, $"{fed}");   // the flow goes on past two spreaders that take nothing
            Assert.True(net.OverburdenDeliveredBankM3 > 0.5 * fed, $"{net.OverburdenDeliveredBankM3} of {fed}");   // sp2 takes it
            Assert.True(net.TakeoverBankM3 > 0.5 * fed, $"{net.TakeoverBankM3} of {fed}");
            Assert.Equal(fed, net.OverburdenDeliveredBankM3 + net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3, 6);
        }

        [Theory]
        [InlineData(2, "Verbindungsband -> sp0")]   // clay stays on the deep Vorkippe
        [InlineData(0, "Verbindungsband -> sp1")]   // topsoil stays on the recultivation spreader
        public void TwoSpreaders_KeepClayAndTopsoilSelective(int materialClass, string onlyLink)
        {
            Assert.Equal(new[] { onlyLink }, TwoSpreaderLinksUsed(materialClass));
        }

        [Fact]
        public void FullBunker_HoldsTheCoalBelt_InsteadOfRejectingCoal()
        {
            var (store, net, spreader) = Chain();
            net.Bunker.CapacityTonnes = 500.0;
            net.Bunker.PowerPlantDrawTPerH = 0.0;
            double fed = 0;
            for (int i = 0; i < 6000; ++i) {
                if (net.CanAcceptCut(null)) { net.EnqueueCut(new double[] { 0.0, 0.0, 0.0, 100.0, 0.0 }); fed += 100.0; }
                net.Step(2.0, spreader);
            }
            Assert.Equal(0.0, net.Bunker.RejectedTonnes, 9);
            Assert.True(net.Bunker.StoredTonnes <= 500.0 + 1e-9);
            Assert.False(net.CanAcceptCut(null));
            Assert.Equal(fed, net.CoalDeliveredBankM3 + net.CoalInTransitBankM3, 6);
            // the plant draws again: the coal flows on and the feed is released
            net.Bunker.PowerPlantDrawTPerH = 4500.0;
            for (int i = 0; i < 6000; ++i) net.Step(2.0, spreader);
            Assert.True(net.CanAcceptCut(null));
        }

        [Fact]
        public void SpoilTheTerrainCannotTake_StaysInTheSpreader_NoDeviation()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 40.0);
            var net = new ConveyorNetwork();
            net.BuildTopology(store, new Vector2(700f, 750f), new List<Vector2> { new Vector2(200f, 300f), new Vector2(800f, 300f) });
            var spreader = new SpreaderAgent { Mode = DumpMode.Tiefschuettung, TargetLiftM = -3.0 };
            spreader.ResetToConveyor(store, net.DumpBenchSegment);
            // flat ground and a target below it: no room anywhere
            spreader.ReceiveOverburden(1, 3000.0);
            for (int i = 0; i < 400; ++i) spreader.Step(2.0, store, net.DumpBenchSegment, out _);
            Assert.Equal(0.0, spreader.PlacedLooseM3, 6);
            Assert.Equal(0.0, spreader.DumpDeviationLooseM3, 6);
            Assert.Equal(3000.0, spreader.PendingBankM3, 6);
            Assert.True(spreader.StalledSeconds > 0);
            var rep = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.Equal(0.0, rep.DumpDeviationLooseM3, 6);
            Assert.True(rep.Closes());
            Assert.Equal(0.0, rep.TerrainSpoilRequestedLooseM3 - rep.TerrainSpoilLooseM3, 6);

            // a void opens at the discharge point: the buffered spoil is placed and the books close with zero deviation
            Vector2 tip = spreader.DischargeTip;
            store.UndercutGuard = false; store.CarveSector(tip.X, tip.Y, 0.0, Math.PI, Math.PI, 0.0, 120.0, 10.0, 40.0, 1.5, out _); store.UndercutGuard = true;   // terrain set-up under the belts of the scene, not a mining cut (#3060)
            for (int i = 0; i < 3000 && spreader.PendingBankM3 > 25.0; ++i) spreader.Step(2.0, store, net.DumpBenchSegment, out _);
            rep = MassBalanceReport.Build(store, net, new[] { spreader });
            Assert.True(spreader.PlacedLooseM3 > 1000.0, "placed " + spreader.PlacedLooseM3);
            Assert.True(rep.Closes());
            Assert.True(Math.Abs(rep.DumpDeviationLooseM3) < 0.02 * Math.Max(1.0, rep.DumpRequestedLooseM3), "deviation " + rep.DumpDeviationLooseM3);
        }

        [Fact]
        public void SpreaderThatIsDown_DoesNotDump_AndBacksUpTheBelts()
        {
            var (store, net, spreader) = Chain();
            spreader.Availability = new MachineAvailability(0.001, 1e6, 7);   // fails within seconds and never comes back
            spreader.Step(3600.0, store, net.DumpBenchSegment, out _);
            Assert.False(spreader.Availability.IsUp);
            spreader.ReceiveOverburden(1, 300.0);
            double pos = spreader.BswDistanceM;
            for (int i = 0; i < 200; ++i) spreader.Step(10.0, store, net.DumpBenchSegment, out _);
            Assert.Equal(0.0, spreader.DumpedBankM3, 9);
            Assert.Equal(pos, spreader.BswDistanceM, 9);
            Assert.Equal(300.0, spreader.PendingBankM3, 9);   // everything fed in is still waiting
            Assert.True(spreader.StalledSeconds > 0);
        }

        [Fact]
        public void MachineAvailability_LongRunShareMatchesMtbfOverMtbfPlusMttr_AndIsStepSizeIndependent()
        {
            var a = new MachineAvailability(34.0, 6.0, 11);
            var b = new MachineAvailability(34.0, 6.0, 11);
            var c = new MachineAvailability(34.0, 6.0, 12);
            double total = 40000.0 * 3600.0;
            for (double t = 0; t < total; t += 60.0) a.Advance(60.0);
            for (double t = 0; t < total; t += 3600.0) b.Advance(3600.0);
            for (double t = 0; t < total; t += 600.0) c.Advance(600.0);
            double share = a.UpSeconds / (a.UpSeconds + a.DownSeconds);
            Assert.InRange(share, 0.85 * 0.97, 0.85 * 1.03);
            Assert.Equal(a.UpSeconds, b.UpSeconds, a.UpSeconds * 1e-9);                    // same seed, other step: identical stop pattern
            Assert.Equal(a.StopCount, b.StopCount);
            Assert.NotEqual(a.UpSeconds, c.UpSeconds);                    // other seed: other pattern
            Assert.Equal(0.85, a.LongRunAvailability, 9);
        }

        [Fact]
        public void WheelPoint_IsTheVolumeCentroidOfTheCutRing_AndFollowsTheMachine()
        {
            // full disc: centroid of a sector of a disc lies at 2/3 R on the axis
            var (x, y, z) = AutoExcavatorUnit.WheelPoint(new Vector2(100f, 200f), 0.0, 0.0, 90.0, 30.0, 20.0);
            Assert.Equal(100.0 + 60.0, x, 9);
            Assert.Equal(200.0, y, 9);
            Assert.Equal(40.0, z, 9);
            // ring: numeric integration of r * (r dr) / (r dr)
            double rIn = 20.0, rOut = 85.0, num = 0, den = 0;
            for (int i = 0; i < 100000; ++i) { double r = rIn + (i + 0.5) * (rOut - rIn) / 100000; num += r * r; den += r; }
            var p = AutoExcavatorUnit.WheelPoint(new Vector2(0f, 0f), Math.PI / 2, rIn, rOut, 0.0, 10.0);
            Assert.Equal(num / den, p.y, 4);
            Assert.Equal(0.0, p.x, 9);
            // metamorphic: the sample point moves with the machine; and it is never the stand itself
            var q = AutoExcavatorUnit.WheelPoint(new Vector2(1000f, -500f), Math.PI / 2, rIn, rOut, 0.0, 10.0);
            Assert.Equal(p.y - 500.0, q.y, 4);
        }

        [Fact]
        public void AssayFunction_IsCalledAtTheWheel_NotAtTheStand()
        {
            Vector2 stand = new Vector2(500f, 500f);
            double sx = 0, sy = 0, sz = 0;
            var r = AutoExcavatorUnit.WheelAssay((px, py, pz) => { sx = px; sy = py; sz = pz; return (10.0, 5.0, 0.3); }, stand, 0f, 30.0, 85.0, 40.0, 24.0);
            Assert.NotNull(r);
            Assert.True(sx - stand.X > 50.0 && sx - stand.X < 85.0);       // inside the ring, far from the stand
            Assert.Equal(500.0, sy, 6);
            Assert.Equal(52.0, sz, 9);
        }

        static DgmTileStore PitStore(double floorZ = -40.0)
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, floorZ, 80.0 - floorZ, 0.8, out _);
            return store;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Fleet_TakesTheCitedSpreaderClassRating_OnTheSpreadersAndTheBeltsThatFeedThem(bool cited)
        {
            // fleet B+C (concept doc 9.12): spreaders and their connecting belts and bridges carry the cited spreader class (15,400 loose m3/h), face and
            // collecting belts keep the excavator's 10,000; off keeps everything at 10,000 loose (8,000 bank) m3/h
            var store = PitStore(floorZ: 60.0);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator { CitedSpreaderClass = cited, Flow = new FlowModelOptions { UseAvailability = false } };
            Assert.True(Start(coord, store, net) != null && coord.IsActive);
            double spr = cited ? CitedRatings.SpreaderLooseM3PerHour / SpreaderAgent.SwellFactor : 8000.0;
            Assert.Equal(12320.0, CitedRatings.SpreaderLineBankM3PerHour, 9);
            Assert.All(coord.Spreaders, x => Assert.Equal(spr, x.agent.CapacityBankM3PerHour, 9));
            foreach (var (sid, _, _, _) in coord.Spreaders) {
                Assert.Equal(spr, net.BridgeBySpreaderId[sid].CapacityBankM3PerHour, 9);
                Assert.Equal(spr, net.Segments.Single(sg => sg.From == net.Bandverteiler && sg.To == net.BswBySpreaderId[sid]).CapacityBankM3PerHour, 9);
            }
            foreach (var e in coord.Excavators) Assert.Equal(8000.0, net.ResolveFaceSegment(e.Id).CapacityBankM3PerHour, 9);
        }

        static string Start(AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net)
        {
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 55f,
                Spec = G3Demos.Demos.ExcavatorSpec.Bagger288
            };
            return coord.BuildAndStart(store, net, 2, 1, opts);
        }

        // the exact dig of the pit costs about 0.05 s a step and is done in the first hour; the books and the queue bound are the same from the first strips on
        // (6 min = 36 steps here: spoil delivered and placed, over 934 m3 from step 30 on and 1549 m3 at most up to 6 h), the 6 h of the earlier version only added idle steps (#1928)
        const double PitRunHours = 0.1;

        static (double queuedPeak, double over, double minedBank, MassBalanceReport rep, int blockedExc) Run(FlowModelOptions flow, double hours)
        {
            var store = PitStore();
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator { Flow = flow };
            Assert.True(Start(coord, store, net) != null && coord.IsActive);
            // a trench along every dump bench, so that the spreaders have room to place spoil (the flat test ground has none below the bench)
            foreach (var (_, _, _, bench) in coord.Spreaders)
                for (double d = 0; d <= bench.LengthM; d += 60.0) {
                    var pt = bench.SamplePointAt(d);
                    store.CarveSector(pt.X, pt.Y, 0.0, Math.PI, Math.PI, 0.0, 110.0, 40.0, 60.0, 1.2, out _);
                }
            double peakQueued = 0, over = 0;
            int steps = (int)(hours * 3600 / 10.0);
            for (int i = 0; i < steps; ++i) {
                coord.Step(10.0f, 0.05f, store, net, out _);
                peakQueued = Math.Max(peakQueued, net.QueuedBankM3);
                foreach (var s in net.Segments) over = Math.Max(over, s.QueueBankM3 - s.BufferBankM3);
            }
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            return (peakQueued, over, store.ExcavatedM3, rep, coord.Excavators.Count(e => e.BlockedSeconds > 0));
        }

        // Slow: two pit runs of 6 simulated minutes, about 6 s alone (the exact dig costs about 0.05 s a step, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Interlock_BoundsTheQueues_AndTheBooksClose()
        {
            var causal = Run(new FlowModelOptions { UseAvailability = false }, PitRunHours);
            var legacy = Run(FlowModelOptions.Nameplate, PitRunHours);
            Assert.True(causal.minedBank > 0 && legacy.minedBank > 0);
            Assert.True(legacy.rep.Closes());   // the old mode conserves too; it is just unbounded (see the canary)
            Assert.True(causal.over < 3000.0, "causal queue over buffer " + causal.over);   // one strip of the wheel at most
            Assert.True(causal.rep.Closes(), "residuals " + causal.rep.BeltResidualBankM3 + " / " + causal.rep.SpreaderResidualBankM3 + " / " + causal.rep.DumpResidualLooseM3);
            // mined = conveyed + placed + bounded buffers: everything mined is either delivered/placed or sits in a counted buffer
            var r = causal.rep;
            Assert.Equal(r.MinedBankM3, r.CoalDeliveredBankM3 + r.SpreaderDumpedBankM3 + r.BufferedBankM3 + r.RemovedWithoutBeltBankM3 + r.DiscardedOnRebuildBankM3 + r.MinedUnbookedBankM3, 3);
        }

        // Slow: 8.7 s alone (two simulated hours of the exact dig in steps of a minute, the assay is called only at the wheel on a real cut, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void CoalAssay_IsSampledAtTheWheel_OnARealCutOfTheAutoMine()
        {
            // the geological horizon is put 305 m above the ground, so the pit floor (120 m lower) lies 425 m below it: in the lignite seam of the layer table (class 3, 409-445 m)
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.GeologyHorizonShiftM = 305.0;
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator { Flow = new FlowModelOptions { UseAvailability = false } };
            Assert.True(Start(coord, store, net) != null && coord.IsActive);
            foreach (var (_, _, agent, _) in coord.Spreaders) agent.BufferBankM3 = double.MaxValue;   // this test is about the assay, not the dump room
            double rIn = MiningPlan.ClearanceRadius(coord.Excavators[0].Options);
            Assert.True(rIn > 10.0);
            var calls = new List<(double x, double y, double z, double nearestStand)>();
            for (int i = 0; i < 120; ++i)   // 2 h in steps of a minute
                coord.Step(60.0f, 0.05f, store, net, out _, (x, y, z) => {
                    double d = coord.Excavators.Min(e => Math.Sqrt((e.Pos.X - x) * (e.Pos.X - x) + (e.Pos.Y - y) * (e.Pos.Y - y)));
                    calls.Add((x, y, z, d));
                    return (10.0, 5.0, 0.3);
                });
            Assert.True(calls.Count > 5, "assay calls " + calls.Count + " removed by class " + string.Join(",", store.RemovedByClass.Select(v => v.ToString("F0"))) + " enq " + net.TotalEnqueuedBankM3);
            Assert.All(calls, c => Assert.True(c.nearestStand >= 0.9 * rIn, $"sampled {c.nearestStand} m from the nearest machine (clearance {rIn})"));
        }

        // Slow: 9 s alone (eight simulated hours in steps of a minute, the dig of the face and then the dead end, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Excavators_StopWhenTheSpreadersCannotTakeMaterial_SoTheMinedVolumeStaysBounded()
        {
            var store = PitStore(floorZ: 60.0);   // a 20 m face inside the reach, so every excavator digs and then blocks (planned blocks skip a 120 m face)
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator { Flow = new FlowModelOptions { UseAvailability = false } };
            Assert.True(Start(coord, store, net) != null && coord.IsActive);
            foreach (var (_, _, agent, _) in coord.Spreaders) agent.BufferBankM3 = 0.0;   // the spreaders accept nothing: the whole chain is dead-ended
            double over = 0;
            for (int i = 0; i < 480; ++i) {   // 8 h in steps of a minute (the first strips wait for the wheel's dig budget, I5: 6 h left one excavator only 57 min of blocked time)
                coord.Step(60.0f, 0.05f, store, net, out _);
                foreach (var s in net.Segments) over = Math.Max(over, s.QueueBankM3 - s.BufferBankM3);
            }
            Assert.All(coord.Excavators, e => Assert.True(e.IsBlockedDownstream));
            Assert.All(coord.Excavators, e => Assert.True(e.BlockedSeconds > 3600.0));
            Assert.True(over < 3000.0, "queue over buffer " + over);
            // without the interlock 6 h would mine ~100,000 m3 here; with it only what fits into the belts and buffers
            double capacity = net.BufferCapacityBankM3 + net.Segments.Sum(s => s.MaxLoadFor(10.0)) + 3000.0 * coord.Excavators.Count;
            var rep = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
            Assert.True(rep.MinedBankM3 > 0 && rep.MinedBankM3 <= capacity, $"mined {rep.MinedBankM3} > holds {capacity}");
            Assert.True(rep.Closes());
            Assert.Equal(0.0, rep.SpreaderReceivedBankM3, 9);
        }

        [Fact]
        public void Spoil_IsNeverLost_OnAPitRun()
        {
            var r = Run(new FlowModelOptions { UseAvailability = false }, PitRunHours).rep;
            Assert.True(r.DumpPlacedLooseM3 > 0);
            Assert.True(Math.Abs(r.DumpDeviationLooseM3) <= 0.02 * r.DumpRequestedLooseM3 + 50.0, "deviation " + r.DumpDeviationLooseM3 + " of " + r.DumpRequestedLooseM3);
            Assert.True(Math.Abs(r.TerrainSpoilRequestedLooseM3 - r.TerrainSpoilLooseM3) <= 0.02 * r.TerrainSpoilRequestedLooseM3 + 50.0);
        }

        // Slow: 4 s alone (two runs of 120 steps of the exact dig) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void ExcavatorThatIsDown_DigsNothing_AndIsDeterministic()
        {
            double Mined(out double downH)
            {
                var store = PitStore();
                var net = new ConveyorNetwork();
                var coord = new AutoMineCoordinator { Flow = new FlowModelOptions { ExcavatorMtbfHours = 0.2, ExcavatorMttrHours = 1e6, UseAvailability = true } };
                Assert.True(Start(coord, store, net) != null);
                double atHalfHour = 0;
                for (int i = 0; i < 120; ++i) {     // 1 h in steps of 30 s: the machines (mean time between failures 12 min) are down at 30 min
                    coord.Step(30.0f, 0.05f, store, net, out _);
                    if (i == 59) atHalfHour = store.ExcavatedM3;
                }
                Assert.All(coord.Excavators, e => Assert.True(e.IsDown));
                downH = coord.Excavators.Sum(e => e.DownSeconds) / 3600.0;
                Assert.Equal(atHalfHour, store.ExcavatedM3, 9);   // after the failure nothing is cut: stopped machines do not dig
                return atHalfHour;
            }
            double a = Mined(out double d1);
            double b = Mined(out double d2);
            Assert.True(a > 0.0, "the excavator dug nothing before it failed");
            Assert.Equal(a, b, 9);
            Assert.Equal(d1, d2, 9);
        }
    }
}
