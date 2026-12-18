using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MinePlanTests
    {
        [Fact]
        public void ExcavatorPresets_CarryNoOperatorTag_AndLegacyPlanNamesStillResolve()
        {
            foreach (var p in G3Demos.Demos.ExcavatorSpec.Presets) Assert.DoesNotContain("RWE", p.Name);
            Assert.DoesNotContain("RWE", new PlanOptions().ExcavatorPreset);
            Assert.Same(G3Demos.Demos.ExcavatorSpec.Bagger293, G3Demos.Demos.ExcavatorSpec.FindPreset("Bagger 293"));
            // plans saved before the tag was dropped
            Assert.Same(G3Demos.Demos.ExcavatorSpec.Bagger293, G3Demos.Demos.ExcavatorSpec.FindPreset("Bagger 293 (RWE)"));
            Assert.Same(G3Demos.Demos.ExcavatorSpec.Bagger288, G3Demos.Demos.ExcavatorSpec.FindPreset("Bagger 288 (RWE)"));
            Assert.Null(G3Demos.Demos.ExcavatorSpec.FindPreset("unknown"));
            Assert.Null(G3Demos.Demos.ExcavatorSpec.FindPreset(null));
            var legacy = new PlanOptions { ExcavatorPreset = "Bagger 293 (RWE)" }.ToMiningOptions();
            Assert.Equal("Bagger 293", legacy.Spec.Name);
        }

        static DgmTileStore PitTerrain()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            return store;
        }

        static MinePlan SmallPlan(int excavators = 2) => new MinePlan {
            Name = "t", Excavators = excavators, Spreaders = 1,
            Options = new PlanOptions { HighWindow = 24f, DeepWindow = 8f },
            Simulation = new PlanSimulation { StepS = 2f, Steps = 600 }
        };

        // An Evaluate costs about 0.6 s plus 0.009 s a step (150 steps 1.2 s, 600 steps 5.9 s: the exact dig); the tests that run it two to four times use fewer steps (#1928)
        static MinePlan Small300() { var p = SmallPlan(2); p.Simulation.Steps = 300; return p; }
        static MinePlan QuickPlan(int excavators = 2) { var p = SmallPlan(excavators); p.Simulation.Steps = 150; return p; }

        static MineTimeModelOptions HalfRate() => new MineTimeModelOptions {
            PerformanceFactor = 0.5, ShiftChangeMinutes = 0, ServiceHours = 0, OverhaulDays = 0, MtbfHours = 0, MttrHours = 0, WeatherEventsPerYear = 0, RampUpMinutes = 0, ColdStart = false };

        [Fact]
        public void Plan_WithTimeModelAndProduction_RoundTripsAndValidates()
        {
            var p = SmallPlan();
            p.TimeModel = new MineTimeModelOptions { Seed = 9, MtbfHours = 33 };
            p.Production = ProductionPlan.Hambach2022();
            var q = MinePlan.FromJson(p.ToJson());
            Assert.Equal(p.ToJson(), q.ToJson());
            Assert.Equal(9, q.TimeModel.Seed); Assert.Equal(25.0, q.Production.CoalMtPerYear);
            Assert.Throws<InvalidDataException>(() => MinePlan.FromJson("{\"timeModel\": {\"performanceFactor\": 0}}"));
            Assert.Throws<InvalidDataException>(() => MinePlan.FromJson("{\"production\": {\"coalMtPerYear\": 5}}"));
        }

        // Slow: 7 s alone (two Evaluates of 300 steps, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Evaluate_WithAHalfRateTimeModel_MovesAboutHalfAndReportsTheOee()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, 60.0, 30.0, 0.8, out _);   // a 20 m face, inside the 24 m reach: planned blocks cut it (a 120 m face is skipped at plan time)
            var plain = PlanEvaluator.Evaluate(store, Small300());
            var timed = Small300(); timed.TimeModel = HalfRate();
            var m = PlanEvaluator.Evaluate(store, timed);
            Assert.Equal(0.5, m.FleetOee, 9);
            Assert.True(plain.ExcavatedBankM3 > 0);
            Assert.True(m.ExcavatedBankM3 < plain.ExcavatedBankM3, $"{m.ExcavatedBankM3} vs {plain.ExcavatedBankM3}");
            Assert.Equal(0.0, plain.FleetOee);
        }

        [Fact]
        public void Evaluate_WithAProductionPlan_ReportsUtilisationAndFeasibility()
        {
            var store = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            var p = QuickPlan(); p.TimeModel = HalfRate(); p.Production = new ProductionPlan { CoalMtPerYear = 1.0, CoalDensityTPerM3 = 1.3, OverburdenM3PerTonne = 1.0 };
            var small = PlanEvaluator.Evaluate(store, p);
            Assert.True(small.ProductionFeasible);
            Assert.InRange(small.ProductionUtilisation, 0.001, 0.2);
            Assert.True(small.FleetOee < 0.5, $"{small.FleetOee}");   // the demand factor lowers the effective share below the half-rate performance
            p.Production = new ProductionPlan { CoalMtPerYear = 100.0, OverburdenM3PerTonne = 5.0 };
            var big = PlanEvaluator.Evaluate(store, p);
            Assert.False(big.ProductionFeasible); Assert.True(big.ProductionUtilisation > 1.0);
            Assert.Equal(0.5, big.FleetOee, 9);   // out of reach: full demand
        }

        [Fact]
        public void Plan_RoundTripsThroughJson()
        {
            var p = SmallPlan();
            p.ExcavationZone = MinePlan.FromVectors(new[] { new System.Numerics.Vector2(1, 2), new System.Numerics.Vector2(30, 2), new System.Numerics.Vector2(30, 40) });
            var q = MinePlan.FromJson(p.ToJson());
            Assert.Equal(p.ToJson(), q.ToJson());
            Assert.Contains("\"schemaVersion\": 2", p.ToJson());
        }

        [Theory]
        [InlineData("{\"schemaVersion\": 3}")]
        [InlineData("{\"schemaVersion\": 0}")]
        [InlineData("{\"mode\": \"fly\"}")]
        [InlineData("{\"pathMarks\": [[1]]}")]
        [InlineData("{\"simulation\": {\"stepS\": 0}}")]
        [InlineData("not json")]
        [InlineData("null")]
        public void Plan_RejectsInvalidInput(string json) => Assert.Throws<InvalidDataException>(() => MinePlan.FromJson(json));

        [Theory]
        [InlineData("../x")]
        [InlineData("a/b")]
        [InlineData("a\\b")]
        [InlineData(".hidden")]
        [InlineData("")]
        public void PlanStore_RejectsNamesWithPaths(string name)
        {
            var store = new MinePlanStore(Path.Combine(Path.GetTempPath(), "g3plans-" + Guid.NewGuid().ToString("N")));
            Assert.False(MinePlanStore.IsValidName(name));
            Assert.Throws<InvalidDataException>(() => store.Save(new MinePlan { Name = name }));
            Assert.Throws<InvalidDataException>(() => store.Load(name));
        }

        [Fact]
        public void PlanStore_SavesLoadsAndLists()
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3plans-" + Guid.NewGuid().ToString("N"));
            try {
                var store = new MinePlanStore(dir);
                Assert.Empty(store.List());
                var p = SmallPlan(3); p.Name = "b"; store.Save(p);
                p.Name = "a"; p.Excavators = 1; store.Save(p);
                p.Name = "a"; p.Excavators = 4; store.Save(p);   // overwrite
                Assert.Equal(new[] { "a", "b" }, store.List().ToArray());
                Assert.Equal(4, store.Load("a").Excavators);
                Assert.Equal(3, store.Load("b").Excavators);
                Assert.Throws<FileNotFoundException>(() => store.Load("c"));
            } finally { if (Directory.Exists(dir)) Directory.Delete(dir, true); }
        }

        [Fact]
        public void Evaluate_IsDeterministic_AndLeavesTheTerrainAlone()
        {
            var terrain = PitTerrain();
            double excavatedBefore = terrain.ExcavatedM3;
            double h = terrain.SampleHeight(260.0, 500.0);
            var a = PlanEvaluator.Evaluate(terrain, QuickPlan());
            var b = PlanEvaluator.Evaluate(terrain, QuickPlan());
            Assert.True(a.ExcavatedBankM3 > 0.0, a.Message);
            Assert.Equal(Newtonsoft(a), Newtonsoft(b));
            Assert.Equal(a.TerrainFingerprint, b.TerrainFingerprint);
            Assert.Equal(excavatedBefore, terrain.ExcavatedM3);
            Assert.Equal(h, terrain.SampleHeight(260.0, 500.0));
        }

        // Nightly: about 2 minutes (a run of 3000 s on three excavators and three spreaders with the exact dig); the run is the check, a steady-state claim that a short run cannot show (#3006)
        [Fact]
        [Trait("Category", "Nightly")]
        public void Evaluate_ThreeExcavatorsWithASpreaderEach_OutDigOne_PastTheStartUp()
        {
            // the crawlers of machines two and three travel to their stands for about 2000 s, and with one spreader all machines share one dump capacity that one machine fills: so a spreader per machine and 3000 s
            var terrain = PitTerrain();
            var p1 = SmallPlan(1); p1.Simulation.StepS = 10f; p1.Simulation.Steps = 300;
            var p3 = SmallPlan(3); p3.Spreaders = 3; p3.Simulation.StepS = 10f; p3.Simulation.Steps = 300;
            var one = PlanEvaluator.Evaluate(terrain, p1);
            var three = PlanEvaluator.Evaluate(terrain, p3);
            Assert.True(three.ExcavatedBankM3 > one.ExcavatedBankM3 * 1.3, $"one {one.ExcavatedBankM3:F0} three {three.ExcavatedBankM3:F0} bank m3");
        }

        // Slow: 6 s alone (an Evaluate with three excavators costs 5 s at 400 steps, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void Evaluate_DifferentPlansGiveDifferentMetrics()
        {
            var terrain = PitTerrain();
            var p1 = SmallPlan(1); p1.Simulation.Steps = 400; var p3 = SmallPlan(3); p3.Simulation.Steps = 400;   // 800 s: in this run only the first machine digs (the crawlers of the other two travel to their stands for about 2000 s, and one spreader and one belt buffer are shared), so three excavators do not out-dig one yet; a run past the start-up with a spreader per machine takes 2 minutes. The plans must differ in their metrics; that three dig more is not a property of a short run
            var one = PlanEvaluator.Evaluate(terrain, p1);
            var three = PlanEvaluator.Evaluate(terrain, p3);
            Assert.NotEqual(one.TerrainFingerprint, three.TerrainFingerprint);
            Assert.NotEqual(one.ExcavatedBankM3, three.ExcavatedBankM3);
            Assert.InRange(three.ExcavatorUtilization, 0.0, 1.0001);
        }

        // Slow: 3-5.6 s alone (two Evaluates of 900 steps) (#1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void PathPlan_IsEvaluable_AndDeterministic()
        {
            var terrain = PitTerrain();
            var plan = SmallPlan(1);
            plan.Mode = "path";
            plan.Options.FaceRight = false;
            plan.PathMarks = MinePlan.FromVectors(new[] { new System.Numerics.Vector2(262f, 420f), new System.Numerics.Vector2(262f, 620f) });
            plan.Simulation.Steps = 900;   // (3000 before #1928: the path is cut from the first strips on)
            var a = PlanEvaluator.Evaluate(terrain, plan);
            var b = PlanEvaluator.Evaluate(terrain, plan);
            Assert.True(a.ExcavatedBankM3 > 0.0, a.Message);
            Assert.Equal(Newtonsoft(a), Newtonsoft(b));
            plan.PathMarks = plan.PathMarks.Take(1).ToList();
            Assert.Contains("two marks", PlanEvaluator.Evaluate(terrain, plan).Message);
        }

        [Fact]
        public void Clone_CopiesOnlyWrittenTiles_AndTheStoresStayIndependent()
        {
            var a = DgmTileStore.CreateFlatForTest(flatZ: 80.0);
            var tile0 = a.Tiles[0];
            var b = a.Clone();
            Assert.Same(tile0, a.Tiles[0]);          // nothing is copied before a write
            Assert.Same(tile0, b.Tiles[0]);
            float h = a.SampleHeight(500.0, 500.0);
            b.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 100.0, 40.0, 100.0, 1.0, out double removed);
            Assert.True(removed > 0.0);
            Assert.Equal(h, a.SampleHeight(500.0, 500.0));       // the original did not change
            Assert.NotSame(tile0, b.Tiles[0]);
            Assert.True(b.SampleHeight(500.0, 500.0) < h);
            // the other direction: the original writes after the clone, the clone keeps the old heights
            var c = a.Clone();
            a.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 100.0, 40.0, 100.0, 1.0, out _);
            Assert.Equal(h, c.SampleHeight(500.0, 500.0));
            Assert.True(a.SampleHeight(500.0, 500.0) < h);
        }

        [Fact]
        public void Evaluate_IsNotAffectedByMiningOnTheOriginalMeanwhile()
        {
            var terrain = PitTerrain();
            var reference = PlanEvaluator.Evaluate(terrain, QuickPlan());
            var copy = terrain.Clone();
            terrain.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 300.0, -60.0, 200.0, 0.8, out _);   // the live terrain changes after the copy
            var m = PlanEvaluator.EvaluateInPlace(copy, QuickPlan());
            Assert.Equal(Newtonsoft(reference), Newtonsoft(m));
        }

        [Fact]
        public void TetBlockModel_ProceduralBoxSeam_MatchesKnownVolumeAndTonnesByClass()
        {
            // 200 x 100 x 50 m box = 1,000,000 m³ -> 1,300,000 t at 1.3 t/m³; eastern half removed by pit box = 500,000 m³ remaining
            var pitCut = SeamBlockModelBuilder.BuildPrismMesh(100.0, 0.0, 200.0, 100.0, (_, _) => -10.0, (_, _) => 60.0, 1, 1);
            var boreholes = new[] {
                new BoreholeSample { Name = "BH-H", X = 40, Y = 50, Z = 25, CalorificMJPerKg = 11.4, AshPercent = 7.5, SulphurPercent = 0.40 },
                new BoreholeSample { Name = "BH-L", X = 160, Y = 50, Z = 25, CalorificMJPerKg = 7.8, AshPercent = 20.0, SulphurPercent = 1.40 }
            };

            var a = SeamBlockModelBuilder.BuildForBoxSeam(0.0, 0.0, 200.0, 100.0, 0.0, 50.0, pitCut, boreholes, seed: 42, targetTets: 350, densityTPerM3: 1.3);
            var b = SeamBlockModelBuilder.BuildForBoxSeam(0.0, 0.0, 200.0, 100.0, 0.0, 50.0, pitCut, boreholes, seed: 42, targetTets: 350, densityTPerM3: 1.3);

            Assert.True(a.Ok);
            Assert.True(a.Synthetic);
            Assert.Equal(SeamBlockModelStatus.Ok, a.Status);
            Assert.Empty(a.ValidityIssues);
            Assert.Equal(1_000_000.0, a.WholeTotalVolumeM3, 3);
            Assert.Equal(1_300_000.0, a.WholeTotalTonnes, 3);
            Assert.Equal(500_000.0, a.RemainingTotalVolumeM3, 3);
            Assert.Equal(650_000.0, a.RemainingTotalTonnes, 3);
            Assert.Equal(a.WholeTotalTonnes, a.ByClass.Sum(c => c.WholeTonnes), 6);
            Assert.Equal(a.RemainingTotalTonnes, a.ByClass.Sum(c => c.RemainingTonnes), 6);
            Assert.Equal(a.WholeTotalTonnes, b.WholeTotalTonnes, 9);
            Assert.Equal(a.RemainingTotalTonnes, b.RemainingTotalTonnes, 9);
        }

        [Fact]
        public void TetBlockModel_UniformBoreholes_AssignSingleQualityClass()
        {
            var boreholes = new[] {
                new BoreholeSample { Name = "B1", X = 25, Y = 25, Z = 25, CalorificMJPerKg = 11.5, AshPercent = 6.5, SulphurPercent = 0.35 },
                new BoreholeSample { Name = "B2", X = 175, Y = 75, Z = 25, CalorificMJPerKg = 11.2, AshPercent = 7.0, SulphurPercent = 0.42 }
            };
            var m = SeamBlockModelBuilder.BuildForBoxSeam(0.0, 0.0, 200.0, 100.0, 0.0, 50.0, null, boreholes, seed: 7, targetTets: 250, densityTPerM3: 1.2);
            Assert.True(m.Ok);
            var high = m.ByClass.Single(c => c.Class == CoalQualityClass.HighGrade);
            Assert.Equal(m.WholeTotalTonnes, high.WholeTonnes, 6);
            Assert.All(m.ByClass.Where(c => c.Class != CoalQualityClass.HighGrade), c => Assert.Equal(0.0, c.WholeTonnes));
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void TetBlockModel_BuildForTerrain_ComputesPositiveTonnesAndIsDeterministic()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 250.0, -430.0, 480.0, 0.7, out _);
            var a = SeamBlockModelBuilder.BuildForTerrain(store, seed: 42, boreholeCount: 12, targetTetsPerBench: 400);
            var b = SeamBlockModelBuilder.BuildForTerrain(store, seed: 42, boreholeCount: 12, targetTetsPerBench: 400);

            Assert.True(a.Ok, a.Error);
            Assert.True(a.Synthetic);
            Assert.True(a.WholeTotalTonnes > 0.0);
            Assert.True(a.RemainingTotalTonnes > 0.0 && a.RemainingTotalTonnes < a.WholeTotalTonnes);
            Assert.Equal(a.WholeTotalTonnes, a.ByClass.Sum(c => c.WholeTonnes), 4);
            Assert.Equal(a.RemainingTotalTonnes, a.ByClass.Sum(c => c.RemainingTonnes), 4);
            Assert.Equal(a.WholeTotalTonnes, b.WholeTotalTonnes, 9);
            Assert.Equal(a.RemainingTotalTonnes, b.RemainingTotalTonnes, 9);
        }

        [Fact]
        public void InterpolateIdw_ReproducesConstant_MatchesBorehole_AndRejectsEmptyOrNonFinite()
        {
            var constant = new[] {
                new BoreholeSample { Name = "A", X = 100, Y = 200, Z = 10, CalorificMJPerKg = 10.8, AshPercent = 8.0, SulphurPercent = 0.4 },
                new BoreholeSample { Name = "B", X = 300, Y = 400, Z = 30, CalorificMJPerKg = 10.8, AshPercent = 8.0, SulphurPercent = 0.4 }
            };
            var cRes = SeamBlockModelBuilder.InterpolateIdw(constant, new g3.Vector3d(210, 290, 22));
            Assert.Equal(10.8, cRes.Calorific, 12);
            Assert.Equal(8.0, cRes.Ash, 12);
            Assert.Equal(0.4, cRes.Sulphur, 12);
            Assert.Equal(CoalQualityClass.HighGrade, cRes.Class);

            var mixed = new[] {
                new BoreholeSample { Name = "A", X = 0, Y = 0, Z = 0, CalorificMJPerKg = 12.0, AshPercent = 6.0, SulphurPercent = 0.3 },
                new BoreholeSample { Name = "B", X = 100, Y = 0, Z = 0, CalorificMJPerKg = 6.0, AshPercent = 28.0, SulphurPercent = 1.6 }
            };
            var atA = SeamBlockModelBuilder.InterpolateIdw(mixed, new g3.Vector3d(0, 0, 0));
            Assert.Equal(12.0, atA.Calorific, 12);
            Assert.Equal(CoalQualityClass.HighGrade, mixed[0].Class);
            Assert.Equal(CoalQualityClass.Waste, mixed[1].Class);

            Assert.False(SeamBlockModelBuilder.TryInterpolateIdw(Array.Empty<BoreholeSample>(), new g3.Vector3d(0, 0, 0), out _, out _, out _, out _, out _));
            Assert.Throws<ArgumentException>(() => SeamBlockModelBuilder.InterpolateIdw(Array.Empty<BoreholeSample>(), new g3.Vector3d(0, 0, 0)));
            Assert.False(SeamBlockModelBuilder.TryInterpolateIdw(mixed, new g3.Vector3d(double.NaN, 0, 0), out _, out _, out _, out _, out _));

            var withNaN = new[] { new BoreholeSample { Name = "Bad", X = 0, Y = 0, Z = 0, CalorificMJPerKg = double.NaN, AshPercent = 10, SulphurPercent = 0.5 } };
            Assert.False(SeamBlockModelBuilder.TryInterpolateIdw(withNaN, new g3.Vector3d(10, 0, 0), out _, out _, out _, out _, out _));
        }

        [Fact]
        public void TetBlockModel_UtmOffsetInvariance_MatchesUnshiftedVolumeAndClasses()
        {
            const double dx = 500_000.0, dy = 5_600_000.0;
            var localPit = SeamBlockModelBuilder.BuildPrismMesh(100.0, 0.0, 200.0, 100.0, (_, _) => -10.0, (_, _) => 60.0, 1, 1);
            var utmPit = SeamBlockModelBuilder.BuildPrismMesh(dx + 100.0, dy + 0.0, dx + 200.0, dy + 100.0, (_, _) => -10.0, (_, _) => 60.0, 1, 1);

            var localBh = new[] {
                new BoreholeSample { Name = "H", X = 40, Y = 50, Z = 25, CalorificMJPerKg = 11.4, AshPercent = 7.5, SulphurPercent = 0.40 },
                new BoreholeSample { Name = "L", X = 160, Y = 50, Z = 25, CalorificMJPerKg = 7.8, AshPercent = 20.0, SulphurPercent = 1.40 }
            };
            var utmBh = localBh.Select(b => new BoreholeSample {
                Name = b.Name, X = b.X + dx, Y = b.Y + dy, Z = b.Z,
                CalorificMJPerKg = b.CalorificMJPerKg, AshPercent = b.AshPercent, SulphurPercent = b.SulphurPercent
            }).ToArray();

            var mLocal = SeamBlockModelBuilder.BuildForBoxSeam(0, 0, 200, 100, 0, 50, localPit, localBh, seed: 42, targetTets: 300);
            var mUtm = SeamBlockModelBuilder.BuildForBoxSeam(dx, dy, dx + 200, dy + 100, 0, 50, utmPit, utmBh, seed: 42, targetTets: 300);

            Assert.True(mUtm.Ok, mUtm.Error);
            Assert.Equal(mLocal.WholeTotalVolumeM3, mUtm.WholeTotalVolumeM3, 3);
            Assert.Equal(mLocal.RemainingTotalVolumeM3, mUtm.RemainingTotalVolumeM3, 3);
            Assert.Equal(mLocal.ByClass.Sum(c => c.WholeTonnes), mUtm.ByClass.Sum(c => c.WholeTonnes), 2);
            var idwLocal = SeamBlockModelBuilder.InterpolateIdw(localBh, new g3.Vector3d(85, 50, 25));
            var idwUtm = SeamBlockModelBuilder.InterpolateIdw(utmBh, new g3.Vector3d(dx + 85, dy + 50, 25));
            Assert.Equal(idwLocal.Calorific, idwUtm.Calorific, 9);
        }

        [Fact]
        public void TetBlockModel_FailurePaths_SetStatusAndDoNotReturnSilentSuccess()
        {
            var noBh = SeamBlockModelBuilder.BuildForBoxSeam(0, 0, 200, 100, 0, 50, null, Array.Empty<BoreholeSample>());
            Assert.False(noBh.Ok);
            Assert.Equal(SeamBlockModelStatus.NoBoreholes, noBh.Status);
            Assert.Equal(0.0, noBh.WholeTotalTonnes);

            var nullStore = SeamBlockModelBuilder.BuildForTerrain(null);
            Assert.False(nullStore.Ok);
            Assert.Equal(SeamBlockModelStatus.InvalidInput, nullStore.Status);

            var openNonManifoldPit = new g3.DMesh3();
            int v0 = openNonManifoldPit.AppendVertex(new g3.Vector3d(0, 0, 0));
            int v1 = openNonManifoldPit.AppendVertex(new g3.Vector3d(100, 0, 0));
            int v2 = openNonManifoldPit.AppendVertex(new g3.Vector3d(50, 100, 50));
            openNonManifoldPit.AppendTriangle(v0, v1, v2);
            var bh = new[] { new BoreholeSample { Name = "B1", X = 50, Y = 50, Z = 25, CalorificMJPerKg = 11, AshPercent = 8, SulphurPercent = 0.4 } };
            var boolFail = SeamBlockModelBuilder.BuildForBoxSeam(0, 0, 200, 100, 0, 50, openNonManifoldPit, bh, targetTets: 120);
            Assert.False(boolFail.Ok);
            Assert.Equal(SeamBlockModelStatus.BooleanFailed, boolFail.Status);

            var store = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: 80.0);
            var driftFail = SeamBlockModelBuilder.BuildForTerrain(store, seed: 42, boreholeCount: 8, targetTetsPerBench: 120, maxVolumeDriftPercent: 1e-6);
            Assert.False(driftFail.Ok);
            Assert.Equal(SeamBlockModelStatus.VolumeDriftExceeded, driftFail.Status);
        }

        [Fact]
        public void QualitySectionOverlay_ColorsSeamCellsDifferentlyByField()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -500.0, zMax: 200.0, flatZ: 80.0);
            var boreholes = SeamBlockModelBuilder.GenerateSyntheticBoreholes(
                0.0, 0.0, store.WidthMetres, store.HeightMetres,
                (x, y) => (store.LocalHorizonZRef(x, y) - DgmTileStore.SeamRoofDepthM, store.LocalHorizonZRef(x, y) - DgmTileStore.SeamBaseDepthM),
                12, seed: 42);
            var model = new SeamTetBlockModel { Seed = 42, Status = SeamBlockModelStatus.Ok };
            model.Boreholes.AddRange(boreholes);

            var a = new System.Numerics.Vector2(0f, (float)(store.HeightMetres * 0.5));
            var b = new System.Numerics.Vector2((float)store.WidthMetres, (float)(store.HeightMetres * 0.5));
            var lith = GeologySurfaces.BuildQualitySection(store, a, b, model, QualityOverlayField.Lithology, stepM: 50.0);
            var qcls = GeologySurfaces.BuildQualitySection(store, a, b, model, QualityOverlayField.QualityClass, stepM: 50.0);
            var heat = GeologySurfaces.BuildQualitySection(store, a, b, model, QualityOverlayField.CalorificValue, stepM: 50.0);

            Assert.Equal(lith.Positions.Length, qcls.Positions.Length);
            Assert.NotEmpty(qcls.Indices);
            int seamDiffs = 0;
            for (int i = 0; i < lith.Colors.Length; ++i)
                if (System.Numerics.Vector3.DistanceSquared(lith.Colors[i], qcls.Colors[i]) > 1e-4f &&
                    System.Numerics.Vector3.DistanceSquared(qcls.Colors[i], heat.Colors[i]) > 1e-4f)
                    ++seamDiffs;
            Assert.True(seamDiffs >= 4);

            // Failed model falls back cleanly to lithology colors
            model.Status = SeamBlockModelStatus.BooleanFailed;
            var fallback = GeologySurfaces.BuildQualitySection(store, a, b, model, QualityOverlayField.QualityClass, stepM: 50.0);
            Assert.Equal(lith.Colors, fallback.Colors);
        }

        [Fact]
        public void MineLifecycle_SequencingSubsidenceAndLakeRefill_ConservesVolumeAndRisesMonotonically()
        {
            var terrain = PitTerrain();
            var w = new PlanWater { WaterTableDepthM = 15.0, PitMinDepthM = 30.0 };
            w.Wells.Add(new WaterWell { Name = "W1", X = 400, Y = 500, QM3PerH = 400, StartDay = -365 });

            var rep = MineLifecycleEvaluator.Evaluate(terrain, w, null, new MineLifecycleOptions {
                Periods = 8, PeriodDays = 180, LakeRecoveryYears = 25, RiverFeedM3PerYear = 5_000_000.0
            });

            Assert.Equal(8, rep.Periods.Count);
            Assert.Equal(rep.TotalCoalTonnes, rep.Periods.Sum(p => p.CoalTonnes), 6);
            Assert.Equal(rep.TotalOverburdenM3, rep.Periods.Sum(p => p.OverburdenM3), 6);
            Assert.True(rep.Periods[^1].CumulativeCoalTonnes >= rep.Periods[0].CumulativeCoalTonnes);
            Assert.True(rep.PeakSubsidenceM > 0.0 && rep.MeanSubsidenceM >= 0.0 && rep.PeakSubsidenceM >= rep.MeanSubsidenceM);

            Assert.Equal(25, rep.LakeSteps.Count);
            for (int i = 1; i < rep.LakeSteps.Count; ++i)
                Assert.True(rep.LakeSteps[i].LakeLevelZ >= rep.LakeSteps[i - 1].LakeLevelZ - 1e-9);
            Assert.InRange(rep.EquilibriumLakeZ, rep.PitFloorZ, rep.PitRimZ + 1e-6);
            Assert.True(rep.FinalLakeVolumeM3 > 0.0);
            Assert.False(rep.Certified);
            Assert.True(rep.NonCertified);
            Assert.True(rep.Synthetic);
            Assert.Contains("NON-CERTIFIED", rep.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("synthetic", rep.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("toy linear", rep.SubsidenceDisclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("without", rep.SubsidenceDisclaimer, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void MineLifecycle_BuildPitLakeSurface_GrowsMonotonicallyWithElevation()
        {
            var terrain = PitTerrain();
            var lowMesh = MineLifecycleEvaluator.BuildPitLakeSurface(terrain, -45.0, gridN: 24);
            Assert.Empty(lowMesh.Indices);

            var midMesh = MineLifecycleEvaluator.BuildPitLakeSurface(terrain, 5.0, gridN: 24);
            var highMesh = MineLifecycleEvaluator.BuildPitLakeSurface(terrain, 45.0, gridN: 24);
            Assert.NotEmpty(midMesh.Indices);
            Assert.True(highMesh.Indices.Length > midMesh.Indices.Length);
            Assert.All(highMesh.Positions, p => {
                Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z));
                Assert.Equal(45.0f, p.Z, 2);
            });
        }

        [Fact]
        public void MineLifecycle_BuildSubsidenceSurface_ZeroWithoutDrawdownAndPositiveWithPumping()
        {
            var terrain = PitTerrain();
            var dryWater = new PlanWater { WaterTableDepthM = 15.0, PitMinDepthM = 30.0 };
            var emptySub = MineLifecycleEvaluator.BuildSubsidenceSurface(terrain, dryWater, null, skeletalStorageCoeff: 1.5e-3, gridN: 20);
            Assert.Empty(emptySub.Indices);

            dryWater.Wells.Add(new WaterWell { Name = "W1", X = 400, Y = 500, QM3PerH = 600, StartDay = -365 });
            var activeSub = MineLifecycleEvaluator.BuildSubsidenceSurface(terrain, dryWater, null, skeletalStorageCoeff: 1.5e-3, gridN: 20);
            Assert.NotEmpty(activeSub.Indices);
            Assert.All(activeSub.Positions, p => Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z)));
        }

        [Fact]
        public void GeologySurfaces_BuildQualitySection_AddsPhreaticRibbonWhenDarcyProvided()
        {
            var terrain = PitTerrain();
            var water = new PlanWater { WaterTableDepthM = 15.0, PitMinDepthM = 30.0 };
            water.Wells.Add(new WaterWell { Name = "W1", X = 420, Y = 500, QM3PerH = 400, StartDay = -365 });
            var darcy = DarcyGroundwater.SolveDarcyForTerrain(terrain, water, new DarcyOptions { DomainGridN = 6, TargetTets = 220 });

            var a = new System.Numerics.Vector2(0f, 500f);
            var b = new System.Numerics.Vector2(1000f, 500f);
            var baseSection = GeologySurfaces.BuildQualitySection(terrain, a, b, null, QualityOverlayField.Lithology, stepM: 50.0, darcyOrNull: null);
            var phreaticSection = GeologySurfaces.BuildQualitySection(terrain, a, b, null, QualityOverlayField.Lithology, stepM: 50.0, darcyOrNull: darcy);

            Assert.False(darcy.Certified);
            Assert.True(darcy.Synthetic);
            Assert.Contains("NON-CERTIFIED", darcy.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.True(phreaticSection.Positions.Length > baseSection.Positions.Length);
            Assert.True(phreaticSection.Indices.Length > baseSection.Indices.Length);
            Assert.Contains(phreaticSection.Colors, c => c.Z > 0.9f && c.Y > 0.9f && c.X < 0.2f);
            Assert.All(phreaticSection.Positions, p => Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z)));
        }

        [Fact]
        public void MineLifecycle_EvaluateCoupledSchedule_TracksMultiPeriodHydroAndSlope()
        {
            var terrain = PitTerrain();
            var water = new PlanWater { WaterTableDepthM = 15.0, PitMinDepthM = 30.0 };
            water.Wells.Add(new WaterWell { Name = "W1", X = 420, Y = 500, QM3PerH = 500, StartDay = 0 });
            water.Wells.Add(new WaterWell { Name = "W2", X = 580, Y = 500, QM3PerH = 500, StartDay = 150 });

            var rep = MineLifecycleEvaluator.EvaluateCoupledSchedule(terrain, water, periods: 3, periodDays: 90.0, DesignSituation.Transient_BS_T);

            Assert.True(rep.Ok);
            Assert.False(rep.Certified);
            Assert.True(rep.Synthetic);
            Assert.Contains("NON-CERTIFIED", rep.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Equal(3, rep.Periods.Count);
            Assert.Equal(1, rep.Periods[0].ActiveWells);
            Assert.Equal(2, rep.Periods[2].ActiveWells);
            Assert.True(rep.Periods[2].TotalWellSinkM3PerDay > rep.Periods[0].TotalWellSinkM3PerDay);
            Assert.True(rep.Periods[2].CutDepthM > rep.Periods[0].CutDepthM);
            Assert.InRange(rep.CriticalPeriodIndex, 1, 3);
            Assert.All(rep.Periods, p => Assert.True(double.IsFinite(p.PumpedBishopFs) && p.PumpedBishopFs > 0.0));
        }

        // Slow: 7 s alone (four Evaluates of 150 steps and the water models, #1928)
        [Fact]
        [Trait("Category", "Slow")]
        public void PlanComparator_Compare_IdenticalPlansHaveZeroDeltaAndDifferentWaterShowsDelta()
        {
            var terrain = PitTerrain();
            var planA = QuickPlan();
            planA.Name = "baseline";
            planA.Water = new PlanWater { WaterTableDepthM = 15.0, PitMinDepthM = 30.0 };

            var same = PlanComparator.Compare(terrain, planA, MinePlan.FromJson(planA.ToJson()));
            Assert.True(same.Ok);
            Assert.False(same.Certified);
            Assert.True(same.NonCertified);
            Assert.True(same.Synthetic);
            Assert.Contains("NON-CERTIFIED", same.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("synthetic", same.Disclaimer, StringComparison.OrdinalIgnoreCase);
            Assert.Equal(0.0, same.Delta.CoalDeliveredBankM3, 6);
            Assert.Equal(0.0, same.Delta.OverburdenDeliveredBankM3, 6);
            Assert.Equal(0.0, same.Delta.WaterEnergyKWh, 6);
            Assert.Equal(0.0, same.Delta.PumpedBishopFs, 6);

            var planB = MinePlan.FromJson(planA.ToJson());
            planB.Name = "pumped";
            planB.Water.Wells.Add(new WaterWell { Name = "W1", X = 420, Y = 500, QM3PerH = 600, StartDay = -365 });
            var diff = PlanComparator.Compare(terrain, planA, planB);
            Assert.True(diff.Ok);
            Assert.True(diff.Delta.WaterPumpedM3 > 0.0);
            Assert.True(diff.Delta.WaterEnergyKWh > 0.0);
            Assert.True(diff.Delta.PumpedBishopFs > 0.0);
        }

        [Fact]
        public void CertifiedTerrainDesigner_CutAndFill_CertifiesSlopeAndComputesStratumVolumes()
        {
            var terrain = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            var toe = Enumerable.Range(0, 8).Select(k => {
                double a = 2.0 * Math.PI * k / 8.0;
                return new System.Numerics.Vector2((float)(500.0 + 90.0 * Math.Cos(a)), (float)(500.0 + 90.0 * Math.Sin(a)));
            }).ToList();

            var cut = CertifiedTerrainDesigner.Design(terrain, new CertifiedSlopeRequest {
                IsCut = true, ToePolygon = toe, FaceSlopeDeg = 40.0,
                ToeElevationOffsetM = -35.0, BenchHeightM = 0.0, BermWidthM = 0.0, SafetyDistanceM = 15.0
            });
            Assert.True(cut.Ok && cut.Certified, $"CUT status={cut.Status} kind={cut.StatusKind} tri={cut.SlopeTriangles} msg={cut.Message}");
            Assert.True(cut.TinTriangles > 0 && cut.SlopeTriangles > 0);
            Assert.True(cut.CutVolumeM3 > 50_000.0, cut.Message);
            Assert.True(Math.Abs(cut.CutVolumeM3 - cut.StratumCutM3.Sum()) <= 1.0,
                $"StratumSum={cut.StratumCutM3.Sum()} CutVol={cut.CutVolumeM3} msg={cut.Message}");
            Assert.True(cut.CatchLineCount > 0);
            Assert.NotEmpty(cut.SlopeMesh.Indices);

            var fill = CertifiedTerrainDesigner.Design(terrain, new CertifiedSlopeRequest {
                IsCut = false, ToePolygon = toe, FaceSlopeDeg = 30.0,
                ToeElevationOffsetM = 25.0, BenchHeightM = 0.0, BermWidthM = 0.0, SafetyDistanceM = 0.0
            });
            Assert.True(fill.Ok && fill.Certified);
            Assert.True(fill.FillVolumeM3 > 50_000.0);
        }

        [Fact]
        public void CertifiedTerrainDesigner_MultiBenchBerms_ReducesInterRampAngleAndBuildsBerms()
        {
            var terrain = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            var toe = Enumerable.Range(0, 8).Select(k => {
                double a = 2.0 * Math.PI * k / 8.0;
                return new System.Numerics.Vector2((float)(500.0 + 80.0 * Math.Cos(a)), (float)(500.0 + 80.0 * Math.Sin(a)));
            }).ToList();

            var rep = CertifiedTerrainDesigner.Design(terrain, new CertifiedSlopeRequest {
                IsCut = true, ToePolygon = toe, FaceSlopeDeg = 42.0,
                ToeElevationOffsetM = -60.0, BenchHeightM = 25.0, BermWidthM = 20.0, SafetyDistanceM = 15.0
            });
            Assert.True(rep.Ok && rep.Certified, $"MULTI status={rep.Status} kind={rep.StatusKind} tri={rep.SlopeTriangles} msg={rep.Message}");
            Assert.True(rep.BenchCount >= 2, $"benches={rep.BenchCount} status={rep.Status} msg={rep.Message}");
            Assert.True(rep.InterRampAngleDeg < 42.0);
            Assert.True(rep.MinBermWidthM >= 19.5);
            Assert.True(rep.SafetyLineCertified && rep.SafetyLineCount > 0);
            Assert.True(rep.CutVolumeM3 > 100_000.0);
        }

        [Fact]
        public void CertifiedTerrainDesigner_WithR1Ramp_AndSafetyLines_IsDeterministic()
        {
            var terrain = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            var toe = Enumerable.Range(0, 8).Select(k => {
                double a = 2.0 * Math.PI * k / 8.0;
                return new System.Numerics.Vector2((float)(500.0 + 130.0 * Math.Cos(a)), (float)(500.0 + 130.0 * Math.Sin(a)));
            }).ToList();
            var req = new CertifiedSlopeRequest {
                IsCut = true, ToePolygon = toe, FaceSlopeDeg = 40.0,
                ToeElevationOffsetM = -30.0, BenchHeightM = 0.0, BermWidthM = 0.0,
                IncludeRamp = true, RampGradePct = 8.0, RampWidthM = 20.0, SafetyDistanceM = 18.0
            };

            var r1 = CertifiedTerrainDesigner.Design(terrain, req);
            var r2 = CertifiedTerrainDesigner.Design(terrain, req);
            Assert.True(r1.Ok && r1.Certified, $"RAMP status={r1.Status} kind={r1.StatusKind} tri={r1.SlopeTriangles} msg={r1.Message}");
            Assert.True(r1.RampBuilt);
            Assert.True(r1.SafetyLineCertified && r1.MinSafetyDistanceM >= 17.5);
            Assert.Equal(r1.CutVolumeM3, r2.CutVolumeM3, 6);
            Assert.Equal(r1.SlopeTriangles, r2.SlopeTriangles);
            Assert.Equal(r1.CatchLineCount, r2.CatchLineCount);
        }

        [Fact]
        public void DgmTileStore_ApplyCertifiedTin_UpdatesHeightsUsingQuadtree()
        {
            var terrain = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            var toe = Enumerable.Range(0, 8).Select(k => {
                double a = 2.0 * Math.PI * k / 8.0;
                return new System.Numerics.Vector2((float)(500.0 + 80.0 * Math.Cos(a)), (float)(500.0 + 80.0 * Math.Sin(a)));
            }).ToList();
            var rep = CertifiedTerrainDesigner.Design(terrain, new CertifiedSlopeRequest {
                IsCut = true, ToePolygon = toe, FaceSlopeDeg = 40.0,
                ToeElevationOffsetM = -30.0, BenchHeightM = 0.0, BermWidthM = 0.0, SafetyDistanceM = 0.0
            });
            Assert.True(rep.Ok && rep.CompositeTin != null, $"APPLY status={rep.Status} kind={rep.StatusKind} comp={rep.CompositeTin != null} msg={rep.Message}");

            var tiles = terrain.ApplyCertifiedTin(rep.CompositeTin, out double removed, out double filled, rep.ShellTin, rep.IsCut);
            Assert.NotEmpty(tiles);
            Assert.True(removed > 50_000.0);
            Assert.Equal(0.0, filled, 6);
            Assert.Equal(removed, terrain.ExcavatedM3, 6);
            Assert.Equal(removed, terrain.RemovedWithoutBeltM3, 6);   // a slope-design cut never goes on a belt: booked as its own line
            Assert.True(terrain.SampleHeight(600.0, 500.0) < 80.0f);
            Assert.Equal(80.0f, terrain.SampleHeight(625.0, 500.0), 1);
        }

        [Fact]
        public void PrimaryPitMask_TwoSeparatePits_KeepsAutoConveyorsAndCriticalSlopeInsideDeepestPit()
        {
            // Build two disconnected basins inside 3000x3000: deep primary Pit A at x=900, shallower steep Pit B at x=2350
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0, tiles: 3);
            store.CarveSector(900.0, 1500.0, 0.0, Math.PI, Math.PI, 0.0, 420.0, -40.0, 125.0, 0.75, out _);
            store.CarveSector(900.0, 1500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -70.0, 60.0, 1.0, out _);
            store.CarveSector(2350.0, 1500.0, 0.0, Math.PI, Math.PI, 0.0, 250.0, 35.0, 50.0, 1.8, out _);

            var mask = AutoMineCoordinator.BuildPrimaryPitMask(store, stepM: 80f, depthThresholdM: 12f);
            Assert.True(mask.HasPit);
            Assert.True(mask.ContainsPit(900f, 1500f));
            Assert.False(mask.ContainsOrNearRim(2350f, 1500f));

            var rim = mask.FindRimPivot(store, new System.Numerics.Vector2(350f, 1500f));
            Assert.True(rim.X < 1650f, $"Rim pivot must border primary west pit, got x={rim.X}");

            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var opts = new MiningOptions { Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, HighWindow = 24f, DeepWindow = 8f, BatterDeg = 45f };
            coord.BuildAndStart(store, net, 2, 1, opts);

            Assert.True(coord.HasMachines);
            Assert.All(coord.Excavators, ex => Assert.True(ex.Pos.X < 1650f, $"Excavator crossed into secondary pit: x={ex.Pos.X}"));
            Assert.All(coord.Spreaders, sp => Assert.True(sp.agent.Pos.X < 1650f, $"Spreader crossed into secondary pit: x={sp.agent.Pos.X}"));
            Assert.NotNull(net.Bandverteiler);
            Assert.True(net.Bandverteiler.Position.X < 1650f, $"Bandverteiler crossed out of primary pit rim: x={net.Bandverteiler.Position.X}");

            coord.Stop();
            Assert.False(coord.IsActive);
            Assert.True(coord.HasMachines); // parked machines remain attached to benches until Clear()
            coord.Clear();
            Assert.False(coord.HasMachines);

            var slope = SlopeStability3D.EvaluateCriticalSlopeForTerrain(store, new PlanWater(), null, DesignSituation.Transient_BS_T);
            Assert.True(slope.PumpedLem.SlipCenterX < 1650.0, $"Critical slope jumped to secondary pit: x={slope.PumpedLem.SlipCenterX}");
        }

        static string Newtonsoft(PlanMetrics m) => System.Text.Json.JsonSerializer.Serialize(m);
    }

    /// <summary>
    /// Baking a certified TerrainSlopeDesign (Directions.Auto, CompositeKinds.Replacement) into the 1 m DEM of the mine demo, with undo,
    /// and the difference map data. Procedural terrain only (flat tile, a heap and a pit).
    /// </summary>
    public class TerrainBakeTests
    {
        const double FlatZ = 80.0;

        /// <summary> a plane rising 0.12 m per metre to the east, 80 m at x = 500: the west side of a platform at 80 m is filled, the east side cut </summary>
        static DgmTileStore HillAndPit(double rippleM = 0.0)
        {
            var s = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: FlatZ);
            double span = s.ZMax - s.ZMin;
            var tile = s.Tiles[0];
            for (int row = 0; row < DgmTileStore.TileSize; ++row)
                for (int x = 0; x < DgmTileStore.TileSize; ++x) {
                    double z = FlatZ + 0.12 * (x + 0.5 - 500.0) + rippleM * Math.Sin(x / 90.0) * Math.Cos(row / 110.0);
                    tile[row * DgmTileStore.TileSize + x] = (ushort)((int)Math.Round((z - s.ZMin) / span * 32767.0) << 1);
                }
            return s;
        }

        static List<Vector2> Octagon(double cx, double cy, double r) => Enumerable.Range(0, 8).Select(k => {
            double a = 2.0 * Math.PI * k / 8.0;
            return new Vector2((float)(cx + r * Math.Cos(a)), (float)(cy + r * Math.Sin(a)));
        }).ToList();

        static CertifiedSlopeRequest AutoRequest() => new CertifiedSlopeRequest {
            Auto = true, ToePolygon = Octagon(500, 500, 100), FaceSlopeDeg = 35.0, ToeElevationZ = FlatZ,
            BenchHeightM = 0.0, BermWidthM = 0.0, SafetyDistanceM = 0.0
        };

        static ushort[][] Snapshot(DgmTileStore s) => s.Tiles.Select(t => (ushort[])t.Clone()).ToArray();

        static void AssertSame(ushort[][] a, DgmTileStore s)
        {
            for (int i = 0; i < a.Length; ++i) Assert.True(a[i].AsSpan().SequenceEqual(s.Tiles[i]), $"tile {i} differs");
        }

        [Fact]
        public void AutoDesign_UsesReplacementPatch_AndJoinsToTheFullComposite()
        {
            var store = HillAndPit(rippleM: 6.0);
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            Assert.True(rep.Ok && rep.Certified, $"{rep.Status} {rep.StatusKind} {rep.Message}");
            Assert.True(rep.IsMixed && !rep.IsCut);
            Assert.NotNull(rep.PatchTin);
            Assert.NotNull(rep.BaseTin);
            Assert.True(rep.PatchTin.TriangleCount > 0 && rep.PatchTin.TriangleCount <= rep.CompositeTin.TriangleCount, $"patch {rep.PatchTin.TriangleCount} composite {rep.CompositeTin.TriangleCount} base {rep.BaseTin.TriangleCount}");
            Assert.True(rep.CutVolumeM3 > 10_000.0 && rep.FillVolumeM3 > 10_000.0, $"cut {rep.CutVolumeM3} fill {rep.FillVolumeM3}");
            // joined composite = base TIN away from the patch
            var baseQt = TriangleQuadtree2d.Over(Tris(rep.BaseTin), parallelBuild: false);
            var compQt = TriangleQuadtree2d.Over(Tris(rep.CompositeTin), parallelBuild: false);
            var patchBox = rep.PatchTin.GetBounds();
            int checkedPoints = 0;
            for (double x = rep.BaseTin.GetBounds().Min.x + 3; x < rep.BaseTin.GetBounds().Max.x - 3; x += 17.3)
                for (double y = rep.BaseTin.GetBounds().Min.y + 3; y < rep.BaseTin.GetBounds().Max.y - 3; y += 17.3) {
                    if (x > patchBox.Min.x - 2 && x < patchBox.Max.x + 2 && y > patchBox.Min.y - 2 && y < patchBox.Max.y + 2) continue;
                    var p = new Vector2d(x, y);
                    if (!baseQt.TryGetHeight(p, out double hb, 0.0)) continue;
                    Assert.True(compQt.TryGetHeight(p, out double hc, 0.0), $"composite has a hole at {x},{y}");
                    Assert.Equal(hb, hc, 6);
                    ++checkedPoints;
                }
            Assert.True(checkedPoints > 50, $"checked {checkedPoints}, base tris {rep.BaseTin.TriangleCount}, patch {rep.PatchTin.TriangleCount}");
        }

        static Triangle3d[] Tris(DMesh3 m)
        {
            var t = new List<Triangle3d>();
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int id in m.TriangleIndices()) { m.GetTriVertices(id, ref a, ref b, ref c); t.Add(new Triangle3d(a, b, c)); }
            return t.ToArray();
        }

        [Fact]
        public void Bake_CutsTheHighSideAndFillsTheLowSide_InOneApply()
        {
            var store = HillAndPit();
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            Assert.True(rep.Ok);
            var r = TerrainBake.Bake(store, rep);
            Assert.NotNull(r.Edit);
            Assert.True(r.RemovedM3 > 10_000.0 && r.FilledM3 > 10_000.0, $"removed {r.RemovedM3} filled {r.FilledM3}");
            // the platform inside the toe is at the design level, also where the ground was higher (east) or lower (west)
            foreach (double x in new[] { 430.0, 500.0, 570.0 })
                Assert.InRange(store.SampleHeight(x, 500), FlatZ - 0.05, FlatZ + 0.05);
            // the slope walls: east above the platform, west below it, nothing beyond daylight
            Assert.True(store.SampleHeight(630, 500) > FlatZ + 3.0);
            Assert.InRange(store.SampleHeight(900.5, 500.5), FlatZ + 0.12 * (900.5 - 500.0) - 0.03, FlatZ + 0.12 * (900.5 - 500.0) + 0.03);
            // the design's exact volumes (slope part) agree with the DEM that was written (1 m DEM against a TIN of 0.5 m error)
            Assert.InRange((r.RemovedM3 - r.FloorRemovedM3 + rep.FloorCutM3) / rep.CutVolumeM3, 0.85, 1.15);
            Assert.InRange((r.FilledM3 - r.FloorFilledM3 + rep.FloorFillM3) / rep.FillVolumeM3, 0.85, 1.15);
            // the design's volumes include the floor and now agree with the bake as a whole, and the strata add up to them
            Assert.InRange(r.RemovedM3 / rep.CutVolumeM3, 0.9, 1.1);
            Assert.InRange(r.FilledM3 / rep.FillVolumeM3, 0.9, 1.1);
            Assert.InRange(r.FloorRemovedM3 / rep.FloorCutM3, 0.98, 1.02);
            Assert.InRange(r.FloorFilledM3 / rep.FloorFillM3, 0.98, 1.02);
            Assert.True(Math.Abs(rep.StratumCutM3.Sum() - rep.CutVolumeM3) <= 1.0, $"strata {rep.StratumCutM3.Sum()} cut {rep.CutVolumeM3}");
            Assert.True(r.FloorRemovedM3 > 1000.0 && r.FloorFilledM3 > 1000.0);
            Assert.True(store.ExcavatedM3 >= r.RemovedM3 && store.SpoilLooseM3 >= r.FilledM3);
        }

        [Fact]
        public void Bake_LeavesTheDemAloneWhereTheDesignEqualsItsTerrain()
        {
            var store = HillAndPit();
            // a 3 m bump 380 m from the centre, outside the toe (130 m) and the slope reach; the 10 m TIN smooths it away
            double before0 = store.SampleHeight(880, 880);
            store.DumpHeap(880.0, 880.0, 400.0, 0.7, out _);
            double before = store.SampleHeight(880, 880);
            Assert.True(before > before0 + 1.0);
            var rep = CertifiedTerrainDesigner.Design(store, new CertifiedSlopeRequest {
                Auto = true, ToePolygon = Octagon(500, 500, 100), FaceSlopeDeg = 35.0, ToeElevationZ = FlatZ, BenchHeightM = 0, BermWidthM = 0, SafetyDistanceM = 0
            });
            Assert.True(rep.Ok);
            TerrainBake.Bake(store, rep);
            Assert.Equal(before, store.SampleHeight(880, 880), 6);
        }

        [Fact]
        public void Undo_RestoresEveryCellAndTheStatistics()
        {
            var store = HillAndPit();
            var snap = Snapshot(store);
            double exc = store.ExcavatedM3, spoil = store.SpoilLooseM3;
            var cls = (double[])store.RemovedByClass.Clone();
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            var r = TerrainBake.Bake(store, rep);
            Assert.False(snap[0].AsSpan().SequenceEqual(store.Tiles[0]));
            var hist = new TerrainEditHistory();
            hist.Push(r.Edit);
            var tiles = hist.UndoLast(store, out string label);
            Assert.NotNull(tiles);
            Assert.Equal(r.Tiles.OrderBy(x => x), tiles.OrderBy(x => x));
            Assert.Equal("certified slope", label);
            AssertSame(snap, store);
            Assert.Equal(exc, store.ExcavatedM3, 6);
            Assert.Equal(spoil, store.SpoilLooseM3, 6);
            for (int i = 0; i < cls.Length; ++i) Assert.Equal(cls[i], store.RemovedByClass[i], 6);
            Assert.Null(hist.UndoLast(store, out _));
        }

        [Fact]
        public void Undo_KeepsLaterWorkElsewhere()
        {
            var store = HillAndPit();
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            var r = TerrainBake.Bake(store, rep);
            store.CarveSector(850.0, 150.0, 0.0, Math.PI, Math.PI, 0.0, 40.0, 40.0, 120.0, 0.8, out double dug);
            Assert.True(dug > 0);
            double zDug = store.SampleHeight(850, 150);
            store.Undo(r.Edit);
            Assert.Equal(zDug, store.SampleHeight(850, 150), 6);
            Assert.Equal(FlatZ + 0.12 * (440.5 - 500.0), store.SampleHeight(440.5, 500.5), 2);
            Assert.Throws<ArgumentException>(() => HillAndPit().Undo(r.Edit));
        }

        [Fact]
        public void Undo_AfterClone_DoesNotChangeTheOtherStore()
        {
            var store = HillAndPit();
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            var r = TerrainBake.Bake(store, rep);
            var copy = store.Clone();
            var snap = Snapshot(copy);
            store.Undo(r.Edit);
            AssertSame(snap, copy);
        }

        [Fact]
        public void DeltaTile_IsZeroUntouched_AndCutMinusFillAfterBake()
        {
            var store = HillAndPit();
            store.CaptureOriginal();
            var delta = new short[DgmTileStore.TileSize * DgmTileStore.TileSize];
            Assert.False(store.ComputeDeltaTile(0, delta));
            Assert.All(delta, d => Assert.Equal(0, d));
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            var r = TerrainBake.Bake(store, rep);
            Assert.True(store.ComputeDeltaTile(0, delta));
            double step = (store.ZMax - store.ZMin) / 32767.0;
            double up = 0, down = 0;
            foreach (short d in delta) { if (d > 0) up += d * step; else down -= d * step; }
            Assert.InRange(down, r.RemovedM3 * 0.98, r.RemovedM3 * 1.02);
            Assert.InRange(up, r.FilledM3 * 0.98, r.FilledM3 * 1.02);
            // undo brings the difference back to zero
            store.Undo(r.Edit);
            Assert.False(store.ComputeDeltaTile(0, delta));
        }

        [Fact]
        public void AutoDesign_IsDeterministic_AndReusable()
        {
            var store = HillAndPit();
            var a = CertifiedTerrainDesigner.Design(store, AutoRequest());
            var b = CertifiedTerrainDesigner.Design(store, AutoRequest());
            Assert.Equal(a.CutVolumeM3, b.CutVolumeM3, 9);
            Assert.Equal(a.FillVolumeM3, b.FillVolumeM3, 9);
            Assert.Equal(a.PatchTin.TriangleCount, b.PatchTin.TriangleCount);
            var s1 = HillAndPit(); var s2 = HillAndPit();
            TerrainBake.Bake(s1, a); TerrainBake.Bake(s2, b);
            for (int i = 0; i < s1.Tiles.Length; ++i) Assert.True(s1.Tiles[i].AsSpan().SequenceEqual(s2.Tiles[i]));
        }

        [Fact]
        public void CutAndFillRequests_StillWork_WithTheReplacementPatch()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: FlatZ);
            var cut = CertifiedTerrainDesigner.Design(store, new CertifiedSlopeRequest {
                IsCut = true, ToePolygon = Octagon(500, 500, 90), FaceSlopeDeg = 40.0, ToeElevationOffsetM = -35.0, BenchHeightM = 0, BermWidthM = 0, SafetyDistanceM = 0 });
            Assert.True(cut.Ok);
            var rc = TerrainBake.Bake(store, cut);
            Assert.True(rc.RemovedM3 > 50_000.0 && rc.FilledM3 < 1.0, $"removed {rc.RemovedM3} filled {rc.FilledM3}");
            Assert.InRange(store.SampleHeight(500, 500), FlatZ - 35.5, FlatZ - 34.5);
            var fillStore = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: FlatZ);
            var fill = CertifiedTerrainDesigner.Design(fillStore, new CertifiedSlopeRequest {
                IsCut = false, ToePolygon = Octagon(500, 500, 90), FaceSlopeDeg = 30.0, ToeElevationOffsetM = 25.0, BenchHeightM = 0, BermWidthM = 0, SafetyDistanceM = 0 });
            Assert.True(fill.Ok);
            var rf = TerrainBake.Bake(fillStore, fill);
            Assert.True(rf.FilledM3 > 50_000.0 && rf.RemovedM3 < 1.0, $"removed {rf.RemovedM3} filled {rf.FilledM3}");
        }

        static DMesh3 Square(double x0, double y0, double x1, double y1, double z0, double z1)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(x0, y0, z0)); m.AppendVertex(new Vector3d(x1, y0, z0));
            m.AppendVertex(new Vector3d(x1, y1, z1)); m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            return m;
        }

        [Fact]
        public void ApplyWithDesignTerrain_KeepsDemDetailWhereTheDesignEqualsTheTin_AndMinMaxElsewhere()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: FlatZ);
            store.DumpHeap(300.0, 300.0, 300.0, 0.7, out _);       // DEM detail the TIN (a flat plane at 80) does not know
            double bump = store.SampleHeight(300, 300);
            Assert.True(bump > FlatZ + 0.5);
            var tin = Square(0, 0, 1000, 1000, FlatZ, FlatZ);
            // design = the TIN, except a ramp strip x in [600,700] that falls to 70 (cut)
            var design = Square(0, 0, 1000, 1000, FlatZ, FlatZ);
            var cutPatch = Square(600, 0, 700, 1000, 70.0, 70.0);
            store.ApplyCertifiedTin(design, out double r0, out double f0, designTerrain: tin);
            Assert.Equal(bump, store.SampleHeight(300, 300), 6);
            Assert.True(r0 == 0.0 && f0 == 0.0);
            store.ApplyCertifiedTin(cutPatch, out double r1, out double f1, designTerrain: tin);
            Assert.InRange(r1, 100.0 * 1000.0 * 9.9, 100.0 * 1000.0 * 10.1);
            Assert.Equal(0.0, f1, 9);
            Assert.Equal(bump, store.SampleHeight(300, 300), 6);
            // a design above the TIN fills only where the DEM is lower: the bump, higher than the fill level, stays
            var fillPatch = Square(250, 250, 350, 350, FlatZ + 0.2, FlatZ + 0.2);
            store.ApplyCertifiedTin(fillPatch, out _, out double f2, designTerrain: tin);
            Assert.Equal(bump, store.SampleHeight(300, 300), 6);
            Assert.True(f2 > 0.0);
        }

        [Fact]
        public void Bake_WhenTheJoinFails_StillWritesOnlyThePatch_NotTheTin()
        {
            var store = HillAndPit(rippleM: 6.0);
            store.DumpHeap(880.0, 880.0, 400.0, 0.7, out _);   // DEM detail the 10 m TIN smooths away
            double bump = store.SampleHeight(880, 880);
            var snap = Snapshot(store);
            CertifiedSlopeReport rep;
            try {
                TerrainBake.ForceJoinFailure = true;
                rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            } finally { TerrainBake.ForceJoinFailure = false; }
            Assert.True(rep.Ok);
            Assert.NotNull(rep.PatchTin);                       // the fallback keeps the patch
            Assert.True(rep.CutVolumeM3 > 10_000.0 && rep.FillVolumeM3 > 10_000.0, "volumes come from the fallback full composite");
            var r = TerrainBake.Bake(store, rep);
            Assert.Equal(bump, store.SampleHeight(880, 880), 6);
            // the same DEM as without the failure
            var other = HillAndPit(rippleM: 6.0);
            other.DumpHeap(880.0, 880.0, 400.0, 0.7, out _);
            TerrainBake.Bake(other, CertifiedTerrainDesigner.Design(other, AutoRequest()));
            for (int i = 0; i < store.Tiles.Length; ++i) Assert.True(store.Tiles[i].AsSpan().SequenceEqual(other.Tiles[i]), "same cells written");
            Assert.NotNull(r.Edit);
        }

        [Fact]
        public void Bake_OfWhatIsAlreadyBaked_ChangesNothing_AndSaysSo()
        {
            var store = HillAndPit();
            var rep = CertifiedTerrainDesigner.Design(store, AutoRequest());
            var first = TerrainBake.Bake(store, rep);
            Assert.StartsWith("Baked", first.Summary());
            var again = TerrainBake.Bake(store, rep);
            Assert.Null(again.Edit);
            Assert.Empty(again.Tiles);
            Assert.StartsWith("Nothing changed", again.Summary());
        }
    }
}
