using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.BaseTubeA
{
    [Trait("BugHunt", "OpenContract")]
    public class BaseTubeATests
    {
        // one triangle per entry of Origins, at that point; group ids as given
        class ListGenerator : MeshGenerator
        {
            public Vector3d[] Origins;
            public int[] Groups;
            public override MeshGenerator Generate()
            {
                int n = Origins.Length;
                vertices = new VectorArray3d(3 * n);
                triangles = new IndexArray3i(n);
                groups = Groups;
                for (int i = 0; i < n; ++i) {
                    vertices[3 * i] = Origins[i];
                    vertices[3 * i + 1] = Origins[i] + Vector3d.AxisX;
                    vertices[3 * i + 2] = Origins[i] + Vector3d.AxisY;
                    triangles[i] = new Index3i(3 * i, 3 * i + 1, 3 * i + 2);
                }
                return this;
            }
        }

        static Polygon2d Square(double h)
        {
            return new Polygon2d(new Vector2d[] { new Vector2d(-h, -h), new Vector2d(h, -h), new Vector2d(h, h), new Vector2d(-h, h) });
        }

        static double SignedVolume(MeshGenerator gen)
        {
            double sum = 0;
            for (int i = 0; i < gen.triangles.Count; ++i) {
                Index3i t = gen.triangles[i];
                Vector3d a = gen.vertices[t.a], b = gen.vertices[t.b], c = gen.vertices[t.c];
                sum += a.Dot(b.Cross(c)) / 6.0;
            }
            return sum;
        }

        // "The output normals are currently set to those for a circular profile." Here the profile is a circle, beside the path.
        [Fact]
        public void Tube_CircularProfileBesideThePath_NormalsPointOutward()
        {
            var points = new Vector2d[8];
            for (int k = 0; k < 8; ++k)
                points[k] = new Vector2d(5 + Math.Cos(MathUtil.TwoPI * k / 8), Math.Sin(MathUtil.TwoPI * k / 8));
            var gen = new TubeGenerator {
                Vertices = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(0, 0, 10) }, Polygon = new Polygon2d(points)
            };
            gen.Generate();
            for (int k = 0; k < 8; ++k) {
                Vector3d expected = new Vector3d(Math.Cos(MathUtil.TwoPI * k / 8), Math.Sin(MathUtil.TwoPI * k / 8), 0);
                Vector3d n = gen.normals[k];
                Assert.True(n.Dot(expected) > 0.99, "vertex " + k + ": normal " + n + ", the circle has " + expected);
            }
        }
    }
}
