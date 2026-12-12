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
            Assert.Contains("\"schemaVersion\": 1", p.ToJson());
        }

        [Theory]
        [InlineData("{\"schemaVersion\": 2}")]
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

        static string Newtonsoft(PlanMetrics m) => System.Text.Json.JsonSerializer.Serialize(m);
    }
}
