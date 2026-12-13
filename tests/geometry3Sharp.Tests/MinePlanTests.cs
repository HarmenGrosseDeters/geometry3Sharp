using System;
using System.IO;
using System.Linq;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MinePlanTests
    {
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
            var a = PlanEvaluator.Evaluate(terrain, SmallPlan());
            var b = PlanEvaluator.Evaluate(terrain, SmallPlan());
            Assert.True(a.ExcavatedBankM3 > 0.0, a.Message);
            Assert.Equal(Newtonsoft(a), Newtonsoft(b));
            Assert.Equal(a.TerrainFingerprint, b.TerrainFingerprint);
            Assert.Equal(excavatedBefore, terrain.ExcavatedM3);
            Assert.Equal(h, terrain.SampleHeight(260.0, 500.0));
        }

        [Fact]
        public void Evaluate_DifferentPlansGiveDifferentMetrics()
        {
            var terrain = PitTerrain();
            var p1 = SmallPlan(1); p1.Simulation.Steps = 3000; var p3 = SmallPlan(3); p3.Simulation.Steps = 3000;
            var one = PlanEvaluator.Evaluate(terrain, p1);
            var three = PlanEvaluator.Evaluate(terrain, p3);
            Assert.NotEqual(one.TerrainFingerprint, three.TerrainFingerprint);
            Assert.True(three.ExcavatedBankM3 > one.ExcavatedBankM3);
            Assert.InRange(three.ExcavatorUtilization, 0.0, 1.0001);
        }

        [Fact]
        public void PathPlan_IsEvaluable_AndDeterministic()
        {
            var terrain = PitTerrain();
            var plan = SmallPlan(1);
            plan.Mode = "path";
            plan.Options.FaceRight = false;
            plan.PathMarks = MinePlan.FromVectors(new[] { new System.Numerics.Vector2(262f, 420f), new System.Numerics.Vector2(262f, 620f) });
            plan.Simulation.Steps = 3000;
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
            var reference = PlanEvaluator.Evaluate(terrain, SmallPlan());
            var copy = terrain.Clone();
            terrain.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 300.0, -60.0, 200.0, 0.8, out _);   // the live terrain changes after the copy
            var m = PlanEvaluator.EvaluateInPlace(copy, SmallPlan());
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
                (x, y) => (store.LocalHorizonZRef(x, y) - 380.0, store.LocalHorizonZRef(x, y) - 445.0),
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

        [Fact]
        public void PlanComparator_Compare_IdenticalPlansHaveZeroDeltaAndDifferentWaterShowsDelta()
        {
            var terrain = PitTerrain();
            var planA = SmallPlan();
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
}
