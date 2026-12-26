using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3930 R5, findings 24 to 28: the rect generators and PointSplatsGenerator. </summary>
    public class PlaneAndSplatGeneratorTests
    {
        static Vector3d AreaVector(MeshGenerator gen, int t)
        {
            Index3i tri = gen.triangles[t];
            Vector3d a = gen.vertices[tri.a], b = gen.vertices[tri.b], c = gen.vertices[tri.c];
            return 0.5 * (b - a).Cross(c - a);
        }

        static TrivialRectGenerator Rect(bool gridded, Index2i map, bool clockwise)
        {
            TrivialRectGenerator gen = gridded ? new GriddedRectGenerator { EdgeVertices = 4 } : new TrivialRectGenerator();
            gen.Width = 3;
            gen.Height = 5;
            gen.IndicesMap = map;
            gen.Clockwise = clockwise;
            gen.Generate();
            return gen;
        }

        // "Set values to negative to mirror on that axis", and Generate() refused negative values. A mirrored rect covers the same
        // place with x or z running the other way along the UVs, and its triangles face as those of the plain one.
        [Theory]
        [InlineData(false, -1, 3, false)]
        [InlineData(false, 1, -3, false)]
        [InlineData(false, -1, -3, false)]
        [InlineData(false, -1, 3, true)]
        [InlineData(true, -1, 3, false)]
        [InlineData(true, 1, -3, false)]
        [InlineData(true, -1, -3, false)]
        [InlineData(true, -1, 3, true)]
        public void IndicesMap_NegativeValue_MirrorsThatAxis(bool gridded, int a, int b, bool clockwise)
        {
            TrivialRectGenerator plain = Rect(gridded, new Index2i(1, 3), clockwise), gen = Rect(gridded, new Index2i(a, b), clockwise);
            Assert.Equal(plain.vertices.Count, gen.vertices.Count);
            for (int i = 0; i < gen.vertices.Count; ++i) {
                Vector3d v = gen.vertices[i];
                Vector2f uv = gen.uv[i];
                Assert.Equal(Math.Sign(a) * (-1.5 + 3.0 * uv.x), v.x, 5);
                Assert.Equal(0.0, v.y);
                Assert.Equal(Math.Sign(b) * (-2.5 + 5.0 * uv.y), v.z, 5);
            }
            for (int t = 0; t < gen.triangles.Count; ++t)
                Assert.True(AreaVector(gen, t).y * AreaVector(plain, t).y > 0, "triangle " + t + " faces the other way");
        }

        [Theory]
        [InlineData(0, 3)]
        [InlineData(1, 0)]
        [InlineData(-4, 3)]
        [InlineData(1, 4)]
        [InlineData(int.MinValue, 3)]
        public void IndicesMap_ThatNamesNoAxis_Throws(int a, int b)
        {
            Assert.Throws<Exception>(() => Rect(false, new Index2i(a, b), false));
            Assert.Throws<Exception>(() => Rect(true, new Index2i(a, b), false));
        }

        // a radius above half the shorter side (the default 0.1 is one for sides below 0.2) turned 6 of 30 triangles over
        [Theory]
        [InlineData(1.0f, 0.1f, 0)]
        [InlineData(0.1f, 1.0f, 0)]
        [InlineData(1.0f, 0.1f, 5)]
        public void RoundRect_RadiusAboveHalfTheShorterSide_IsThatHalf(float width, float height, int sharp)
        {
            Func<float, RoundRectGenerator> make = radius => {
                var g = new RoundRectGenerator { Width = width, Height = height, Radius = radius, SharpCorners = (RoundRectGenerator.Corner)sharp };
                g.Generate();
                return g;
            };
            RoundRectGenerator gen = make(0.1f), half = make(Math.Min(width, height) / 2);
            for (int t = 0; t < gen.triangles.Count; ++t)
                Assert.True(AreaVector(gen, t).y > -1e-7, "triangle " + t + " is turned over: " + AreaVector(gen, t).y);
            Assert.Equal(half.vertices.Count, gen.vertices.Count);
            for (int i = 0; i < gen.vertices.Count; ++i)
                Assert.Equal(half.vertices[i], gen.vertices[i]);
            Vector3d[] loop = gen.GetBorderLoop(), expected = half.GetBorderLoop();
            for (int i = 0; i < loop.Length; ++i)
                Assert.Equal(expected[i], loop[i]);
            Assert.Equal(0.1f, gen.Radius);   // the option stays as the caller set it
        }

        // the corner arcs take radius and angle from differences of positions that were rounded to float at the size of the width
        [Theory]
        [InlineData(true, false)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        [InlineData(false, true)]
        public void RoundRect_LongStrip_CornersKeepTheirHeight(bool sharp, bool upright)
        {
            var gen = new RoundRectGenerator { Width = upright ? 1 : 1e6f, Height = upright ? 1e6f : 1, Radius = 0.01f, CornerSteps = 1 };
            if (sharp)
                gen.SharpCorners = RoundRectGenerator.Corner.BottomLeft | RoundRectGenerator.Corner.BottomRight
                    | RoundRectGenerator.Corner.TopRight | RoundRectGenerator.Corner.TopLeft;
            gen.Generate();
            Assert.Equal(16, gen.vertices.Count);
            // one vertex per corner after the 12 of the inner cross: bottom left, bottom right, top right, top left
            double across = sharp ? 0.5 : 0.49 + 0.01 * Math.Sqrt(0.5);
            double along = 1e6 / 2 - (sharp ? 0 : 0.01 - 0.01 * Math.Sqrt(0.5));
            for (int j = 0; j < 4; ++j) {
                Vector3d v = gen.vertices[12 + j];
                double sx = j == 1 || j == 2 ? 1 : -1, sz = j < 2 ? -1 : 1;
                Assert.Equal(sx * (upright ? across : along), v.x, 5);
                Assert.Equal(sz * (upright ? along : across), v.z, 5);
            }
            Vector3d[] loop = gen.GetBorderLoop();
            for (int j = 0; j < 4; ++j) {
                Vector3d corner = gen.vertices[12 + j];
                Assert.Contains(loop, p => p.Distance(corner) < 1e-5);
            }
        }

        // the points are double and so are the vertices, but the splat was built in a float frame: at 5e6 its corners were one point
        [Theory]
        [InlineData(5000000.3, 4000000.6, 100.25)]
        [InlineData(100.25, -4000000.6, 500000.3)]
        // whole coordinates are exact in float, the corners next to them are not
        [InlineData(5000000, 4000000, 100)]
        [InlineData(500000, 5700000, 100)]
        public void PointSplats_FarFromOrigin_KeepTheirPlaceAndSize(double x, double y, double z)
        {
            Vector3d p = new Vector3d(x, y, z);
            const double radius = 0.1;
            DMesh3 m = PointSplatsGenerator.Generate(new[] { 0 }, i => p, i => Vector3d.AxisZ, radius);
            Assert.Equal(1, m.TriangleCount);
            // an equilateral triangle with circumradius r
            double area = 3 * Math.Sqrt(3) / 4 * radius * radius;
            Assert.Equal(area, m.GetTriArea(0), 6);
            for (int vid = 0; vid < 3; ++vid)
                Assert.Equal(radius, m.GetVertex(vid).Distance(p), 6);
        }

        [Fact]
        public void PointSplats_AtWholeCoordinatesInMapRange_HaveTheirCornersAtTheRadius()
        {
            var rnd = new Random(3930);
            for (int k = 0; k < 2000; ++k) {
                // one large coordinate, on each axis in turn, and a splat plane that holds that axis
                Vector3d p = new Vector3d(rnd.Next(0, 1000), rnd.Next(0, 1000), rnd.Next(0, 1000));
                p[k % 3] = rnd.Next(100000, 6000000);
                Vector3d normal = k % 3 == 0 ? Vector3d.AxisZ : Vector3d.AxisX;
                double radius = 0.05 + rnd.NextDouble();
                DMesh3 m = PointSplatsGenerator.Generate(new[] { 0 }, i => p, i => normal, radius);
                for (int vid = 0; vid < 3; ++vid)
                    Assert.InRange(m.GetVertex(vid).Distance(p), 0.998 * radius, 1.002 * radius);
            }
        }

        // normals outside the range of the float frame: short ones were taken for zero, the splat lay in the xy plane
        [Theory]
        [InlineData(1e-8)]
        [InlineData(1e-20)]
        [InlineData(1e-200)]
        [InlineData(1e30)]
        public void PointSplats_NormalOfAnyLength_SplatIsPerpendicularToIt(double length)
        {
            Vector3d n = new Vector3d(length, 0, 0);
            DMesh3 m = PointSplatsGenerator.Generate(new[] { 0 }, i => Vector3d.Zero, i => n, 1.0);
            Assert.Equal(1.0, (double)m.GetVertexNormal(0).x, 6);
            double area = 3 * Math.Sqrt(3) / 4;
            for (int vid = 0; vid < 3; ++vid)
                Assert.Equal(0.0, m.GetVertex(vid).x, 6);
            Assert.Equal(area, m.GetTriArea(0), 5);
        }
    }
}
