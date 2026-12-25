using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class Implicit3dTests
    {
        static DMesh3 SphereMesh(Vector3d center, double radius)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 24 };
            DMesh3 mesh = gen.Generate().MakeDMesh();
            MeshTransforms.Translate(mesh, center);
            return mesh;
        }

        static DMesh3 Contour(BoundedImplicitFunction3d f, AxisAlignedBox3d bounds, double cube)
        {
            bounds.Expand(2 * cube);
            var mc = new MarchingCubes { Implicit = f, Bounds = bounds, CubeSize = cube, IsoValue = 0 };
            mc.Generate();
            return mc.Mesh;
        }

        static double ClosedVolume(DMesh3 mesh)
        {
            Assert.True(mesh.TriangleCount > 0, "empty contour");
            Assert.True(mesh.IsClosed(), "open contour");
            return Math.Abs(MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x);
        }

        // C09: one operand is a signed distance grid, which returns 1.16e77 outside its box
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SmoothOperators_WithSignedDistanceGrid_KeepBothBodies(bool difference)
        {
            var sdf = new MeshSignedDistanceGrid(SphereMesh(new Vector3d(1.8, 0, 0), 1), 0.08) { ExactBandWidth = 3 };
            sdf.Compute();
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1 };
            var grid = new DenseGridTrilinearImplicit(sdf);
            var all = new AxisAlignedBox3d(-1, -1, -1, 2.8, 1, 1);

            BoundedImplicitFunction3d plain = difference
                ? (BoundedImplicitFunction3d)new ImplicitDifference3d { A = sphere, B = grid }
                : new ImplicitUnion3d { A = sphere, B = grid };
            BoundedImplicitFunction3d smooth = difference
                ? (BoundedImplicitFunction3d)new ImplicitSmoothDifference3d { A = sphere, B = grid }
                : new ImplicitSmoothUnion3d { A = sphere, B = grid };

            double expected = ClosedVolume(Contour(plain, all, 0.08));
            double actual = ClosedVolume(Contour(smooth, all, 0.08));
            Assert.InRange(expected, difference ? 4.0 : 8.0, difference ? 4.3 : 8.5);
            Assert.InRange(actual, 0.99 * expected, 1.01 * expected);
        }

        // where neither value dominates, the values are those of the textbook formula, bit for bit
        [Fact]
        public void SmoothOperators_OrdinaryValues_AreUnchanged_AndDominatedValuesKeepTheSmaller()
        {
            var random = new Random(3);
            for (int i = 0; i < 2000; ++i) {
                double a = (random.NextDouble() - 0.5) * 20, b = (random.NextDouble() - 0.5) * 20;
                Assert.Equal((1.0 / 1.5) * (a + b - Math.Sqrt(a * a + b * b - a * b)), Smooth(0, a, b));
                Assert.Equal((1.0 / 1.5) * (a + b + Math.Sqrt(a * a + b * b - a * b)), Smooth(1, a, b));
                Assert.Equal((1.0 / 1.5) * (a - b + Math.Sqrt(a * a + b * b + a * b)), Smooth(2, a, b));
            }
            foreach (double small in new[] { -1.0, -1e-8, 0.0, 1e-8, 1.0 }) {
                foreach (double big in new[] { 1e9, 1.16e77, 1e150 }) {
                    Assert.Equal(small, Smooth(0, small, big), 1e-7);
                    Assert.Equal(small, Smooth(0, big, small), 1e-7);
                    Assert.Equal(small, Smooth(1, small, -big), 1e-7);
                    Assert.Equal(small, Smooth(1, -big, small), 1e-7);
                    Assert.Equal(small, Smooth(2, small, big), 1e-7);
                    // a dominating negative value of the union (positive of the intersection) is not cut short
                    Assert.True(Smooth(0, small, -big) <= -big);
                    Assert.True(Smooth(1, small, big) >= big);
                }
            }
        }

        static double Smooth(int op, double a, double b)
        {
            var fa = new Constant { V = a };
            var fb = new Constant { V = b };
            BoundedImplicitFunction3d f = op == 0 ? new ImplicitSmoothUnion3d { A = fa, B = fb }
                : op == 1 ? (BoundedImplicitFunction3d)new ImplicitSmoothIntersection3d { A = fa, B = fb }
                : new ImplicitSmoothDifference3d { A = fa, B = fb };
            Vector3d p = Vector3d.Zero;
            return f.Value(ref p);
        }

        sealed class Constant : BoundedImplicitFunction3d
        {
            public double V;
            public double Value(ref Vector3d pt) => V;
            public AxisAlignedBox3d Bounds() => AxisAlignedBox3d.UnitPositive;
        }

        [Fact]
        public void SmoothOperators_AreInvariantUnderSimilarity()
        {
            var points = new[] { new Vector3d(0.3, 0.1, -0.2), new Vector3d(0.9, 0.4, 0.2), new Vector3d(3, -1, 2) };
            foreach (Similarity s in Similarity.All()) {
                for (int op = 0; op < 3; ++op) {
                    foreach (Vector3d p in points) {
                        double reference = SphereValue(op, Similarity.Identity, p);
                        double moved = SphereValue(op, s, p) / s.Scale;
                        if (s.IsExact)
                            Assert.Equal(reference, moved);
                        else
                            Assert.Equal(reference, moved, 100 * s.Resolution(10) + 1e-12);
                    }
                }
            }
        }

        static double SphereValue(int op, Similarity s, Vector3d p)
        {
            var a = new ImplicitSphere3d { Origin = s.Apply(Vector3d.Zero), Radius = s.ApplyLength(1) };
            var b = new ImplicitSphere3d { Origin = s.Apply(new Vector3d(1.2, 0.3, 0)), Radius = s.ApplyLength(0.7) };
            BoundedImplicitFunction3d f = op == 0 ? new ImplicitSmoothUnion3d { A = a, B = b }
                : op == 1 ? (BoundedImplicitFunction3d)new ImplicitSmoothIntersection3d { A = a, B = b }
                : new ImplicitSmoothDifference3d { A = a, B = b };
            Vector3d q = s.Apply(p);
            return f.Value(ref q);
        }

        // C02: the bounds of a half-space were the single point Origin
        [Fact]
        public void HalfSpace_CutSphere_ContoursOverItsOwnBounds()
        {
            var sphere = new ImplicitSphere3d { Origin = new Vector3d(4, 0, 0), Radius = 1 };
            var half = new ImplicitHalfSpace3d { Origin = new Vector3d(4, 5, 0), Normal = Vector3d.AxisX };
            var cuts = new BoundedImplicitFunction3d[] {
                new ImplicitIntersection3d { A = sphere, B = half },
                new ImplicitNaryIntersection3d { Children = new List<BoundedImplicitFunction3d> { half, sphere } },
                new ImplicitSmoothIntersection3d { A = sphere, B = half },
                new ImplicitDifference3d { A = sphere, B = half },
                new ImplicitSmoothDifference3d { A = sphere, B = half } };
            foreach (BoundedImplicitFunction3d cut in cuts) {
                Assert.Equal(sphere.Bounds(), cut.Bounds());
                Assert.InRange(ClosedVolume(Contour(cut, cut.Bounds(), 0.05)), 2.05, 2.11);
            }
            Assert.Equal(AxisAlignedBox3d.Infinite, half.Bounds());
            Assert.Equal(AxisAlignedBox3d.Infinite, new ImplicitUnion3d { A = sphere, B = half }.Bounds());
            var blend = new ImplicitBlend3d { A = sphere, B = half, ExpandBounds = 0 };
            Assert.Equal(AxisAlignedBox3d.Infinite, blend.Bounds());
        }

        // C03: the default bounds cut the blend open
        [Fact]
        public void Blend_SmallTouchingSpheres_BoundsHoldTheSurface()
        {
            var blend = new ImplicitBlend3d {
                A = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.02 },
                B = new ImplicitSphere3d { Origin = new Vector3d(0.04, 0, 0), Radius = 0.02 } };
            var wide = new AxisAlignedBox3d(-0.2, -0.2, -0.2, 0.24, 0.2, 0.2);
            double expected = ClosedVolume(Contour(blend, wide, 0.004));
            double actual = ClosedVolume(Contour(blend, blend.Bounds(), 0.004));
            Assert.InRange(actual, 0.98 * expected, 1.02 * expected);
        }

        [Theory]
        [InlineData(0.01, 0.01, 2.0, 0.01)]
        [InlineData(10, 10, 10, 1)]
        [InlineData(0.00001, 100000, 100000, 1)]
        [InlineData(0.3, 0.05, 0.5, 0.02)]
        public void Blend_EveryInsidePointIsInTheBounds(double weightA, double weightB, double power, double radius)
        {
            var blend = new ImplicitBlend3d {
                A = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = radius },
                B = new ImplicitSphere3d { Origin = new Vector3d(radius, 0, 0), Radius = radius },
                WeightA = weightA, WeightB = weightB, Blend = power };
            AxisAlignedBox3d bounds = blend.Bounds();
            foreach (Vector3d direction in new[] { -Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisZ, Vector3d.AxisX }) {
                for (double t = 0; t < 1e6; t = t * 1.01 + 0.01 * radius) {
                    Vector3d p = t * direction;
                    if (blend.Value(ref p) <= 0)
                        Assert.True(bounds.Contains(p), p + " is inside but not in " + bounds);
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MarchingCubesPro_UnboundedBounds_AreRefusedByName(bool parallel)
        {
            var half = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisX };
            var mc = new gs.MarchingCubesPro { Implicit = half, Bounds = half.Bounds(), CubeSize = 0.1, ParallelCompute = parallel };
            Assert.Throws<ArgumentException>(() => mc.Generate());
            Assert.Throws<ArgumentException>(() => mc.GenerateContinuation(new[] { Vector3d.Zero }));
        }

        [Fact]
        public void FieldSampler_UnboundedField_IsSampledOverTheWholeGrid()
        {
            var sampler = new ImplicitFieldSampler3d(new AxisAlignedBox3d(-1, -1, -1, 1, 1, 1), 0.25);
            sampler.Sample(new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisX });
            for (int i = 0; i < sampler.Grid.ni; ++i)
                Assert.Equal((float)(-1 + 0.25 * i), sampler.Grid[i, 3, 5]);
        }
    }
}
