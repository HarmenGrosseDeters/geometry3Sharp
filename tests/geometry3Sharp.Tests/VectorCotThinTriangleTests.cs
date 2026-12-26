using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class VectorCotThinTriangleTests
    {
        // the cotangent came out as 0 below about 1e-4 rad from 0 or pi, and lost digits above it
        [Theory]
        [InlineData(2.0)]
        [InlineData(0.3)]
        [InlineData(0.0999)]
        [InlineData(0.1001)]
        [InlineData(1.000000007e-4)]
        [InlineData(6.3e-5)]
        [InlineData(1e-9)]
        public void VectorCot_SmallAngles_IsTheCotangent(double angle)
        {
            foreach (double a in new[] { angle, Math.PI - angle })
                foreach (double s in new[] { 1.0, 1e-6, 1e6 }) {
                    var u = new Vector3d(3, 4, 0) * s;
                    var turned = new Vector3d(3 * Math.Cos(a) - 4 * Math.Sin(a), 3 * Math.Sin(a) + 4 * Math.Cos(a), 0) * s;
                    double expected = 1 / Math.Tan(a);
                    Assert.InRange(MathUtil.VectorCot(u, turned) / expected, 1 - 1e-6, 1 + 1e-6);
                }
        }

        // above a sine of 0.1 the results keep the bits of the earlier formula
        [Fact]
        public void VectorCot_WideAngle_KeepsItsBits()
        {
            var r = new Random(7);
            for (int i = 0; i < 200; ++i) {
                var u = new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble()) * 3.7;
                var v = new Vector3d(r.NextDouble(), -r.NextDouble(), r.NextDouble()) * 0.9;
                double dot = u.Dot(v), product = u.LengthSquared * v.LengthSquared, d = product - dot * dot;
                if (d > 0.01 * product)
                    Assert.Equal(dot / Math.Sqrt(d), MathUtil.VectorCot(u, v));
            }
        }

        [Fact]
        public void VectorCot_NoAngle_IsZero()
        {
            var u = new Vector3d(0.1, 0.2, 0.3);
            Assert.Equal(0.0, MathUtil.VectorCot(u, 3 * u));      // (parallel up to rounding)
            Assert.Equal(0.0, MathUtil.VectorCot(u, -7 * u));
            Assert.Equal(0.0, MathUtil.VectorCot(u, Vector3d.Zero));
            var huge = new Vector3d(1e200, 1e200, 0);
            Assert.Equal(0.0, MathUtil.VectorCot(huge, new Vector3d(1e200, 0, 0)));      // (squares overflow: no NaN)
        }

        // an open tube of 100 long strips: the angle at the long edges is 6.3e-5 rad
        static DMesh3 Tube(double radius, double height, int slices, Similarity s)
        {
            var mesh = new DMesh3();
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < slices; ++i) {
                    double a = 2 * Math.PI * i / slices;
                    mesh.AppendVertex(s.Apply(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), k * height)));
                }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                mesh.AppendTriangle(i, j, slices + j);
                mesh.AppendTriangle(i, slices + j, slices + i);
            }
            return mesh;
        }

        [Fact]
        public void VoronoiArea_LongThinTriangles_AddsUpToTheArea()
        {
            double[] reference = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mesh = Tube(1, 1000, 100, s);
                double area = 2 * Math.Sin(Math.PI / 100) * 1000 * 100 * s.Scale * s.Scale, sum = 0;
                var areas = new double[mesh.VertexCount];
                MeshCurvature curvature = MeshCurvature.Compute(mesh);
                foreach (int vid in mesh.VertexIndices()) {
                    areas[vid] = MeshWeights.VoronoiArea(mesh, vid);
                    sum += areas[vid];
                    Assert.InRange(areas[vid] / curvature.MixedArea[vid], 1 - 1e-5, 1 + 1e-5);
                }
                Assert.InRange(sum / area, 1 - 1e-6, 1 + 1e-6);
                if (s.Name == Similarity.Identity.Name)
                    reference = areas;
                else if (s.IsExact)
                    for (int i = 0; i < areas.Length; ++i)
                        Assert.Equal(reference[i], areas[i] / (s.Scale * s.Scale));
            }
        }

        // a planar fan around its centre of symmetry: the weights of the two long triangles were dropped or wrong
        [Theory]
        [InlineData(9999.0)]
        [InlineData(9999.999932)]
        public void CotanCentroid_PlanarStarWithSmallAngles_IsTheCentre(double k)
        {
            var mesh = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0, k, 0),
                                           new Vector3d(-2, 0, 0), new Vector3d(0, -1, 0) })
                mesh.AppendVertex(v);
            for (int i = 1; i <= 4; ++i)
                mesh.AppendTriangle(0, i, i % 4 + 1);
            Assert.True(MeshWeights.CotanCentroid(mesh, 0).Length < 1e-11);
        }
    }
}
