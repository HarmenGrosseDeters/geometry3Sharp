using System;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class CorridorAlignmentTests
    {
        [Fact]
        public void FlatTrench_MatchesAnalyticTrapezoidalPrismVolume_AndDesignSurface()
        {
            // Flat ground at 100 m, corridor forced from 95 m to 95 m -> constant 5 m cut depth, 10 m crown, 1:3 batter.
            // Analytic cross-section area = 10 * 5 + 3 * 5^2 = 50 + 75 = 125 m2; length 200 m -> 25,000 m3.
            var pts = new[] { new Vector2d(0, 0), new Vector2d(200, 0) };
            var cor = CorridorAlignment.Build(pts, (x, y) => 100.0, crownWidthM: 10.0, maxGradeDeg: 6.0,
                kind: CorridorKind.HaulRoad, cutSlopeHperV: 3.0, fillSlopeHperV: 3.0, stationStepM: 10.0,
                startZ: 95.0, endZ: 95.0, name: "FlatTrench", followGround: false);

            Assert.Equal(200.0, cor.TotalLengthM, 9);
            Assert.Equal(25_000.0, cor.TotalCutM3, 6);
            Assert.Equal(0.0, cor.TotalFillM3, 9);
            Assert.Equal(0.0, cor.AchievedMaxGradeDeg, 9);

            // Ground-following mode rises back to 100 m at <= 6 deg, cutting far less earth while honoring both endpoints
            var corFollow = CorridorAlignment.Build(pts, (x, y) => 100.0, crownWidthM: 10.0, maxGradeDeg: 6.0,
                kind: CorridorKind.HaulRoad, cutSlopeHperV: 3.0, fillSlopeHperV: 3.0, stationStepM: 10.0,
                startZ: 95.0, endZ: 95.0, name: "FollowGround", followGround: true);
            Assert.Equal(95.0, corFollow.Stations[0].ProfileZ, 9);
            Assert.Equal(95.0, corFollow.Stations[corFollow.Stations.Count - 1].ProfileZ, 9);
            Assert.True(corFollow.AchievedMaxGradeDeg <= 6.0 + 1e-6);
            Assert.True(corFollow.TotalCutM3 < cor.TotalCutM3 * 0.5);

            // Check transverse template elevations: crown = 95, half-way up batter (lat = 5 + 7.5 = 12.5) = 97.5, daylight (lat >= 20) = 100
            Assert.Equal(95.0, cor.TargetZ(100.0, 0.0), 9);
            Assert.Equal(95.0, cor.TargetZ(100.0, 5.0), 9);
            Assert.Equal(97.5, cor.TargetZ(100.0, 12.5), 9);
            Assert.Equal(100.0, cor.TargetZ(100.0, 20.0), 9);
            Assert.Equal(100.0, cor.TargetZ(100.0, 35.0), 9);

            var ds = cor.ToDesignSurface("E0");
            Assert.Equal(DesignSurfaceKind.Mixed, ds.Kind);
            Assert.Equal("E0", ds.Provenance.BaseEpochName);
            Assert.False(ds.Provenance.UsesFutureEpoch);
        }

        [Fact]
        public void SteepRidge_ClampsGradeToLimit_ForRoadsAndConveyors()
        {
            // Sharp Gaussian hill rising 40 m over ~80 m (raw grade >> 16 deg)
            Func<double, double, double> hill = (x, y) => 100.0 + 40.0 * Math.Exp(-Math.Pow((x - 300.0) / 50.0, 2.0));
            var pts = new[] { new Vector2d(0, 0), new Vector2d(600, 0) };

            var road = CorridorAlignment.Build(pts, hill, crownWidthM: 12.0, maxGradeDeg: 6.0, kind: CorridorKind.HaulRoad, stationStepM: 5.0);
            Assert.True(road.AchievedMaxGradeDeg <= 6.0 + 1e-6, $"road grade {road.AchievedMaxGradeDeg:F3} > 6.0");
            Assert.True(road.TotalCutM3 > 0.0);

            var belt = CorridorAlignment.Build(pts, hill, crownWidthM: 6.0, maxGradeDeg: TerrainPlanner.BeltMaxGradeDeg, kind: CorridorKind.ConveyorBelt, stationStepM: 5.0);
            Assert.True(belt.AchievedMaxGradeDeg <= TerrainPlanner.BeltMaxGradeDeg + 1e-6, $"belt grade {belt.AchievedMaxGradeDeg:F3} > 16.0");
            Assert.Equal(TerrainPlanner.BeltBatterHperV, belt.CutSlopeHperV);
            Assert.True(belt.TotalCutM3 < road.TotalCutM3); // steeper allowed grade & narrower crown cut less earth
        }

        [Fact]
        public void Fillets_SimilarityAll2D_Determinism_AndGuards()
        {
            var corner = new[] { new Vector2d(0, 0), new Vector2d(200, 0), new Vector2d(200, 200) };
            Func<double, double, double> ground = (x, y) => 50.0;
            var c1 = CorridorAlignment.Build(corner, ground, 10.0, 8.0, minBendRadiusM: 50.0, stationStepM: 10.0, startZ: 52.0, endZ: 52.0);
            var c2 = CorridorAlignment.Build(corner, ground, 10.0, 8.0, minBendRadiusM: 50.0, stationStepM: 10.0, startZ: 52.0, endZ: 52.0);

            // Fillet shortens the right-angle corner relative to 400 m polyline
            Assert.True(c1.TotalLengthM < 400.0 - 10.0);
            Assert.Equal(c1.TotalLengthM, c2.TotalLengthM, 12);
            Assert.Equal(c1.TotalFillM3, c2.TotalFillM3, 12);
            Assert.True(c1.TotalFillM3 > 0.0 && c1.TotalCutM3 == 0.0);

            // Similarity.All2D() invariance across scale, rotation, and UTM translation
            foreach (var s in Similarity.All2D()) {
                var moved = new Vector2d[corner.Length];
                for (int i = 0; i < corner.Length; ++i) moved[i] = s.Apply2d(corner[i]);
                double gZ = 50.0 * s.Scale + s.Translation.z;
                double pZ = 52.0 * s.Scale + s.Translation.z;
                var cs = CorridorAlignment.Build(moved, (x, y) => gZ, 10.0 * s.Scale, 8.0,
                    minBendRadiusM: 50.0 * s.Scale, stationStepM: 10.0 * s.Scale, startZ: pZ, endZ: pZ);
                Assert.InRange(cs.TotalLengthM / (c1.TotalLengthM * s.Scale), 1.0 - 1e-9, 1.0 + 1e-9);
                Assert.InRange(cs.TotalFillM3 / (c1.TotalFillM3 * s.Scale * s.Scale * s.Scale), 1.0 - 1e-8, 1.0 + 1e-8);
            }

            // Validation guards
            Assert.Throws<ArgumentException>(() => CorridorAlignment.Build(new[] { new Vector2d(0, 0) }, ground, 10.0, 6.0));
            Assert.Throws<ArgumentException>(() => CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(0, 0) }, ground, 10.0, 6.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => CorridorAlignment.Build(corner, ground, 0.0, 6.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => CorridorAlignment.Build(corner, ground, 10.0, 90.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(1e7, 0) }, ground, 10.0, 6.0, stationStepM: 1.0));
            Assert.Throws<InvalidOperationException>(() => CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(100, 0) }, ground, 10.0, 6.0, startZ: 0.0, endZ: 50.0));
        }

        [Fact]
        public void FixedEndpoints_NearMaxGrade_PreservesBothStartZAndEndZ()
        {
            double maxDeg = Math.Atan(0.1) * 180.0 / Math.PI;
            var pts = new[] { new Vector2d(0, 0), new Vector2d(20, 0) };
            var cor = CorridorAlignment.Build(pts, (x, y) => 0.0, crownWidthM: 6.0, maxGradeDeg: maxDeg,
                stationStepM: 10.0, startZ: 0.0, endZ: 1.9);
            Assert.Equal(0.0, cor.Stations[0].ProfileZ, 9);
            Assert.Equal(1.9, cor.Stations[cor.Stations.Count - 1].ProfileZ, 9);
            Assert.True(cor.AchievedMaxGradeDeg <= maxDeg + 1e-9);
        }

        [Fact]
        public void StepCliff_IsSymmetricUnderReversal_SubZeroFloorZ_AndFilletBudgetGuard()
        {
            Func<double, double, double> cliff = (x, y) => x < 300.0 ? 0.0 : 100.0;
            var lr = CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(600, 0) },
                cliff, crownWidthM: 10.0, maxGradeDeg: 6.0, stationStepM: 10.0, followGround: true);
            var rl = CorridorAlignment.Build(new[] { new Vector2d(600, 0), new Vector2d(0, 0) },
                cliff, crownWidthM: 10.0, maxGradeDeg: 6.0, stationStepM: 10.0, followGround: true);

            Assert.True(lr.AchievedMaxGradeDeg <= 6.0 + 1e-6);
            Assert.True(rl.AchievedMaxGradeDeg <= 6.0 + 1e-6);
            Assert.True(lr.TotalCutM3 > 0.0 && lr.TotalFillM3 > 0.0);
            Assert.Equal(lr.TotalCutM3, rl.TotalCutM3, 6);
            Assert.Equal(lr.TotalFillM3, rl.TotalFillM3, 6);

            // followGround: false without both endpoints must throw loudly
            Assert.Throws<ArgumentException>(() =>
                CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(100, 0) }, cliff, 10.0, 6.0, startZ: 0.0, followGround: false));

            // Large fillet radius exceeding raw point budget must throw before allocating / overflowing int
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(1e8, 0), new Vector2d(1e8, 1e8) },
                    (x, y) => 0.0, crownWidthM: 10.0, maxGradeDeg: 6.0, stationStepM: 1.0, minBendRadiusM: 1e7));

            // Sub-zero NHN pit elevations derive floorZ below min elevation (never clamped at 0)
            var deepPit = CorridorAlignment.Build(new[] { new Vector2d(0, 0), new Vector2d(200, 0) },
                (x, y) => -300.0, crownWidthM: 10.0, maxGradeDeg: 6.0, stationStepM: 10.0,
                startZ: -305.0, endZ: -305.0, followGround: false);
            var ds = deepPit.ToDesignSurface("E0");
            Assert.Equal(-305.0, ds.TargetZ(100.0, 0.0), 9);
            Assert.True(ds.Provenance.FloorZ < -305.0);
        }
    }
}
