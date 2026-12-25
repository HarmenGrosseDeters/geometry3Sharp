using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.BaseTubeA
{
    [Trait("BugHunt", "Confirmed")]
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

        // The straight pieces of a pipe along a 100 x 10 rectangle have the section of the profile (area 1). A mitre that is not
        // widened gives cos(45 deg) = 0.707. The rings stand across v[i+1] - v[i-1], the diagonal here: 10/sqrt(10100) = 0.0995.
        [Fact]
        public void Tube_RectangularLoop_ShortSideKeepsItsSection()
        {
            var path = new Polygon2d(new Vector2d[] { new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 10), new Vector2d(0, 10) });
            var gen = new TubeGenerator(path, Frame3f.Identity, Square(0.5));
            gen.Generate();
            const int ringSize = 5;       // NoSharedVertices: 4 + 1
            // the side from (100,0) to (100,10) runs along y: section at its middle, seen along y
            var mid = new Vector3d[4];
            for (int j = 0; j < 4; ++j)
                mid[j] = (gen.vertices[1 * ringSize + j] + gen.vertices[2 * ringSize + j]) * 0.5;
            double area = 0;
            for (int j = 0; j < 4; ++j) {
                Vector3d a = mid[j], b = mid[(j + 1) % 4];
                area += 0.5 * ((a.x - 100) * b.z - (b.x - 100) * a.z);
            }
            area = Math.Abs(area);
            Assert.True(area > 0.70 && area < 1.01, "section area of the short side is " + area + ", the profile has 1");
        }
    }
}
