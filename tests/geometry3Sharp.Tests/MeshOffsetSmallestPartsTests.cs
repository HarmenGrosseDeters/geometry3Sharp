using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.CheckMissingSurface (#3134): an offset that leaves only a very small piece somewhere (0.0002 to 0.012 cells deep), which no refinement finds, said BandCertified
    /// and SurfaceComplete with nothing named. The piece is known: a solid whose insphere has the radius |d| + e keeps a piece around its centre, a tenth of a cell wide or less.
    /// </summary>
    public class MeshOffsetSmallestPartsTests
    {
        static DMesh3 Box(double x, double y, double z, double ex, double ey, double ez)
            => DegenerateFamilies.Box(new Vector3d(x - ex, y - ey, z - ez), new Vector3d(x + ex, y + ey, z + ez));

        // a second part whose offset is found, 11 away
        static DMesh3 BesideABlock(DMesh3 m)
        {
            new MeshEditor(m).AppendMesh(Box(14, 0, 0, 2, 2, 2));
            return m;
        }

        // the same as a hollow space of a block, for the offset outwards
        static DMesh3 InABlock(DMesh3 m)
        {
            m.ReverseOrientation();
            new MeshEditor(m).AppendMesh(Box(0, 0, 0, 9, 9, 9));
            return m;
        }

        static MeshOffset Run(DMesh3 m, double d, bool parallel = true)
        {
            var o = new MeshOffset(m, d) { FallbackToFinerCell = false, UseParallel = parallel };
            o.Compute();
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            return o;
        }

        static void AssertReported(MeshOffset o, double least, double scale = 1)
        {
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.True(o.MissingThinPoints > 0);
            Assert.True(o.MissingThinDistance > least * scale && o.MissingBound >= o.MissingThinDistance, $"{o.MissingThinDistance} {o.MissingBound}");
        }

        // (the cell is 0.25)
        [Theory]
        [InlineData(0.00005)]
        [InlineData(0.0005)]
        [InlineData(0.001)]
        [InlineData(0.002)]
        public void CubeLeftOver_IsNeverComplete(double e)
        {
            AssertReported(Run(BesideABlock(Box(0, 0, 0, 1 + e, 1 + e, 1 + e)), -1), 12.5);
            AssertReported(Run(InABlock(Box(0, 0, 0, 1 + e, 1 + e, 1 + e)), 1), 9.5);
        }

        // turned and moved tetrahedra with an insphere of 1 + e: no face is on the grid, and no two are parallel
        [Theory]
        [InlineData(0.00004)]
        [InlineData(0.0001)]
        [InlineData(0.0005)]
        [InlineData(0.002)]
        public void TetrahedronLeftOver_IsNeverComplete(double e)
        {
            for (int seed = 0; seed < 16; ++seed) {
                var r = new Random(seed);
                var m = new DMesh3();
                double s = Math.Sqrt(3) * (1 + e);
                foreach (var c in new[] { new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1) }) m.AppendVertex(s * c);
                m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 3, 1); m.AppendTriangle(0, 2, 3); m.AppendTriangle(1, 3, 2);
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(r.NextDouble() + 0.1, r.NextDouble(), r.NextDouble()).Normalized, 360 * r.NextDouble()));
                MeshTransforms.Translate(m, new Vector3d(0.3 * r.NextDouble(), 0.3 * r.NextDouble(), 0.3 * r.NextDouble()));
                Assert.True(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x > 0);
                AssertReported(Run(BesideABlock(m), -1), 9);
            }
        }

        // the medial surface of a plate, a bar and a cube of exactly 2 |d| has no volume: nothing is left there, and nothing may be reported. In the axis of the bar four faces meet,
        // so no single triangle is near all of a patch there
        [Theory]
        [InlineData(1, 5, 6, false)]
        [InlineData(1, 1, 6, false)]
        [InlineData(1, 1, 1, false)]
        [InlineData(1, 5, 6, true)]
        [InlineData(1, 1, 6, true)]
        [InlineData(1, 1, 1, true)]
        [InlineData(1.00001, 5, 6, false)]      // (0.00004 cells deep: below the floor of 0.0001)
        [InlineData(1.00001, 1.00001, 6, true)]
        [InlineData(1.00001, 1.00001, 1.00001, false)]
        public void SheetAxisAndCentreWithoutVolume_AreNotReported(double x, double y, double z, bool turned)
        {
            DMesh3 m = BesideABlock(Box(0, 0, 0, x, y, z));
            if (turned) MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            MeshOffset o = Run(m, -1);
            Assert.True(o.SurfaceComplete && o.BandCertified);
            Assert.Equal((0, 0), (o.MissingThinPoints, o.MissingPoints));
        }

        // the cube touches a block with a whole face, and the offset goes outwards: over the faces of the block the middle of the cube is as far away as the offset, but it is inside
        [Theory]
        [InlineData(1 + 1.0 / 2048)]      // (exact, so that the faces touch)
        [InlineData(1 + 1.0 / 1024)]
        public void MiddleOfATouchingCube_OnTheWrongSide_IsNotReported(double e)
        {
            DMesh3 m = Box(0, 0, 0, e, e, e);
            new MeshEditor(m).AppendMesh(Box(e + 3, 0, 0, 3, 3, 3));
            MeshOffset o = Run(m, 1);
            Assert.True(o.SurfaceComplete);
            Assert.Equal(0, o.MissingThinPoints);
        }

        // the bar and the plate a little thicker: the thin part is there all along
        [Theory]
        [InlineData(1.0001, 1.0001, 6)]
        [InlineData(1.0001, 5, 6)]
        public void ThinAxisAndSheet_AreReported(double x, double y, double z)
        {
            MeshOffset o = Run(BesideABlock(Box(0, 0, 0, x, y, z)), -1);
            AssertReported(o, 11);
            Assert.True(o.MissingThinPoints > 1000, $"{o.MissingThinPoints}");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CubeLeftOver_InEveryFrame_SerialAndAgain(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = BesideABlock(Box(0, 0, 0, 1.001, 1.001, 1.001)), m = Invariance.Transformed(plain, s);
            MeshOffset one = Run(plain, -1), o = Run(m, -s.Scale), serial = Run(m, -s.Scale, parallel: false);
            AssertReported(o, 12.5, s.Scale);
            var said = (o.MissingThinPoints, o.MissingThinDistance, o.MissingBound);
            Assert.Equal(said, (serial.MissingThinPoints, serial.MissingThinDistance, serial.MissingBound));
            if (name.StartsWith("scale 2^"))
                Assert.Equal((one.MissingThinPoints, one.MissingThinDistance * s.Scale, one.MissingBound * s.Scale), said);
            o.Compute();
            Assert.Equal(said, (o.MissingThinPoints, o.MissingThinDistance, o.MissingBound));
        }
    }
}
