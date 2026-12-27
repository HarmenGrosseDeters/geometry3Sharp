using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using static gs.MeshTetrahedralization;

namespace geometry3Sharp.Tests
{
    // the default refuses tets of another shape than the input's and surfaces more than 2 % of the diagonal apart (owner 2026-12-27, #2964: of 200 real models 41 were a wrong Success), and what is set by hand counts
    public class TetShapeLimitsDefaultTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
        static DMesh3 Less(DMesh3 a, DMesh3 b) { var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference); Assert.True(op.Compute()); return op.Result; }
        // a plate with a narrow hole through it and a bar that crosses the plate: the first wrap fills the hole
        static DMesh3 Crossed() { DMesh3 m = Less(Box(0, 0, 0, 40, 40, 10), Box(10, 10, -1, 10.8, 10.8, 11)); MeshEditor.Append(m, Box(25, 25, -5, 32, 32, 15)); return m; }
        // a block with a groove 3 deep, 5.4 % of the diagonal, and at coarse sizes (for the time of the tests) too narrow for the first wrap
        static DMesh3 Grooved() => Less(Box(0, 0, 0, 40, 38, 10), Box(-1, 19, 7, 41, 21, 11));
        static void Coarse(MeshTetrahedralization t) { t.RelativeAlpha = 15; t.RelativeOffset = 900; t.Improve = false; }
        static MeshTetrahedralization Tets(DMesh3 m, Action<MeshTetrahedralization> set = null) { var t = new MeshTetrahedralization(m); set?.Invoke(t); t.Compute(); return t; }
        static void AssertSame(TetMesh3 a, TetMesh3 b) { Assert.Equal(a.Vertices, b.Vertices); Assert.Equal(a.Tets, b.Tets); }

        [Fact]
        public void TheLimitsAreOn_AndFollowTheOthersUntilTheyAreSet()
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1); void check(bool same, double distance, MeshTetrahedralization t) { Assert.Equal(same, t.RequireSameSolid); Assert.Equal(distance, t.MaxWholeDistance); }
            check(true, 0.02, new MeshTetrahedralization(m));
            check(false, 0.02, new MeshTetrahedralization(m) { RequireSameTopology = false });
            check(true, 0.02, new MeshTetrahedralization(m) { MaxVolumeError = 0 });
            foreach (double off in new[] { 0, -1, double.NaN, double.PositiveInfinity }) check(false, 0, new MeshTetrahedralization(m) { MaxVolumeError = off, RequireSameTopology = false });
            check(false, 0.02, new MeshTetrahedralization(m) { MaxVolumeError = 0, RequireSameTopology = false, MaxRelativeDistance = 0.1 });
            check(true, 0.05, new MeshTetrahedralization(m) { MaxWholeDistance = 0.05, RequireSameSolid = true, MaxVolumeError = 0, RequireSameTopology = false });
            check(false, 0, new MeshTetrahedralization(m) { MaxWholeDistance = 0, RequireSameSolid = false });
        }

        [Fact]
        public void AFilledHoleWhereFacesCross_IsRefused_AndTheWayBackKeepsIt()
        {
            MeshTetrahedralization t = Tets(Crossed(), x => { Coarse(x); x.FidelityRetries = 0; }), back = Tets(Crossed(), x => { Coarse(x); x.FidelityRetries = 0; x.RequireSameSolid = false; x.MaxWholeDistance = 0; });
            Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("0 through holes instead of 1 (RequireSameSolid)", t.Error);
            Assert.Equal(TetStatus.Success, back.Status); Assert.Equal(TetMeshFidelity.TopologyResult.Different, back.Fidelity.SolidTopology); Assert.Null(back.Error);
            Assert.Null(TetMeshQuality.NotValidReason(t.Result)); AssertSame(back.Result, t.Result);
        }

        // closed, one part, no hole: neither the volume nor the shape sees the groove
        [Fact]
        public void AFilledGroove_IsRefused_FinerTriesOpenIt_AndALargerLimitTakesIt()
        {
            DMesh3 input = Grooved(); double size = input.GetBounds().DiagonalLength;
            MeshTetrahedralization t = Tets(input, x => { Coarse(x); x.FidelityRetries = 0; }); Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("(MaxWholeDistance = 2 %)", t.Error); Assert.DoesNotContain("volume", t.Error);
            Assert.Null(TetMeshQuality.NotValidReason(t.Result)); Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 0.03, 0.06);
            MeshTetrahedralization larger = Tets(input, x => { Coarse(x); x.FidelityRetries = 0; x.MaxWholeDistance = 0.08; }); Assert.Equal(TetStatus.Success, larger.Status); AssertSame(larger.Result, t.Result);
            MeshTetrahedralization finer = Tets(input, Coarse); Assert.True(finer.Status == TetStatus.Success, finer.Error); Assert.True(finer.Counts["fidelity_retries"] > 0); Assert.InRange(finer.Fidelity.WholeSurfaceDistance / size, 0, 0.02);
            Assert.Null(TetMeshQuality.NotValidReason(finer.Result));
            // on one instance: refused, taken, refused
            t.MaxWholeDistance = 0.08; Assert.True(t.Compute()); AssertSame(larger.Result, t.Result); t.MaxWholeDistance = 0.02; Assert.False(t.Compute()); Assert.Equal(TetStatus.InputNotFollowed, t.Status);
        }

        // who has turned the limits off gets the first try, unmeasured
        [Fact]
        public void WithTheOtherLimitsOff_NothingIsRefused()
        {
            foreach (DMesh3 input in new[] { Crossed(), Grooved() }) {
                MeshTetrahedralization t = Tets(input, x => { Coarse(x); x.MaxVolumeError = 0; x.RequireSameTopology = false; });
                Assert.Equal(TetStatus.Success, t.Status); Assert.False(t.Counts.ContainsKey("fidelity_retries")); Assert.True(double.IsNaN(t.Fidelity.WholeSurfaceDistance)); Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, t.Fidelity.SolidTopology);
                Assert.Equal(TetStatus.InputNotFollowed, Tets(input, x => { Coarse(x); x.MaxVolumeError = 0; x.RequireSameTopology = false; x.FidelityRetries = 0; x.MaxWholeDistance = 0.02; x.RequireSameSolid = true; }).Status);
            }
        }

        // a block with four bumps 3.1 % of the diagonal high: within a tolerance of 4 % they may go, and the limit that is not set by hand does not take that back
        [Fact]
        public void ATolerance_IsNotOverruledByTheLimitThatIsNotSet()
        {
            DMesh3 input = Box(0, 0, 0, 20, 20, 10); double size;
            for (int i = 0; i < 4; ++i) { var op = new ExactMeshBoolean(input, Box(2 + 4 * i, 3 + 2 * i, 9, 3 + 4 * i, 4 + 2 * i, 10.95), ExactMeshBoolean.Operations.Union); Assert.True(op.Compute()); input = op.Result; }
            size = input.GetBounds().DiagonalLength;
            MeshTetrahedralization t = Tets(input, x => x.SurfaceTolerance = 0.04); Assert.True(t.Status == TetStatus.Success, t.Error); Assert.Null(t.SurfaceToleranceRefusal); Assert.InRange(t.Fidelity.WholeSurfaceDistance / size, 0.03, 0.08);
            Assert.Equal(0.02, t.MaxWholeDistance); Assert.Null(TetMeshQuality.NotValidReason(t.Result));
            // set by hand it counts, and the wrap runs
            t = Tets(input, x => { Coarse(x); x.SurfaceTolerance = 0.04; x.MaxWholeDistance = 0.02; x.FidelityRetries = 0; }); Assert.Contains("MaxWholeDistance", t.SurfaceToleranceRefusal);
        }

        // scaled by 2^k the same tets, turned or moved the same answer
        [Fact]
        public void TheAnswerIsThatOfTheScaledAndTurnedInput()
        {
            DMesh3 input = Grooved(); void coarse(MeshTetrahedralization x) { Coarse(x); x.FidelityRetries = 0; }
            MeshTetrahedralization given = Tets(input, coarse);
            foreach (Similarity s in Similarity.All()) {
                MeshTetrahedralization t = Tets(Invariance.Transformed(input, s), coarse); Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("MaxWholeDistance", t.Error);
                if (s.IsExact) { Assert.Equal(given.Result.Tets, t.Result.Tets); Assert.Equal(given.Error, t.Error); }
            }
        }
    }
}
