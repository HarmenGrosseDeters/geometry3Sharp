using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.BaseTubeA
{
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


        // "By default triangles are counter-clockwise seen from outside ... closed generated meshes have positive volume"
        [Fact]
        public void Tube_ClockwiseProfile_HasPositiveVolume()
        {
            var ccw = new Vector2d[] { new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 1), new Vector2d(-1, 1) };
            var cw = new Vector2d[] { ccw[3], ccw[2], ccw[1], ccw[0] };
            var path = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(0, 0, 10) };
            double vCcw = SignedVolume(new TubeGenerator { Vertices = path, Polygon = new Polygon2d(ccw), NoSharedVertices = false }.Generate());
            double vCw = SignedVolume(new TubeGenerator { Vertices = path, Polygon = new Polygon2d(cw), NoSharedVertices = false }.Generate());
            Assert.True(Math.Abs(vCcw - 40) < 1e-3, "counter-clockwise profile: volume " + vCcw);
            Assert.True(Math.Abs(vCw - 40) < 1e-3, "clockwise profile: volume " + vCw + ", expected 40");
        }


        // A point given twice at the start of the path does not change the solid: a box from x = 0 to x = 10, start cap facing -x.
        [Fact]
        public void Tube_FirstPathPointTwice_StartCapStandsAcrossThePath()
        {
            var path = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(0, 0, 0), new Vector3d(10, 0, 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Square(1), NoSharedVertices = false };
            gen.Generate();
            double minX = double.MaxValue;
            for (int i = 0; i < gen.vertices.Count; ++i)
                minX = Math.Min(minX, gen.vertices[i].x);
            Vector3f n = gen.normals[gen.startCapCenterIndex];
            Assert.True(minX > -1e-4, "the tube starts at x = " + minX + ", expected 0");
            Assert.True(n.x < -0.999f, "start cap normal " + n + ", expected (-1,0,0)");
        }


        // MakeMesh(SimpleMesh): WantGroups is on, the groups are there, but they are not passed on
        [Fact]
        public void MakeSimpleMesh_KeepsTheGroups()
        {
            var gen = new ListGenerator { Origins = new Vector3d[] { Vector3d.Zero, new Vector3d(5, 0, 0) }, Groups = new int[] { 7, 3 } };
            SimpleMesh m = gen.Generate().MakeSimpleMesh();
            Assert.True(m.HasTriangleGroups);
            Assert.Equal(7, m.GetTriangleGroup(0));
            Assert.Equal(3, m.GetTriangleGroup(1));
        }


        // "Append the generated vertices and triangles to m": the second part's triangle is at the second part's vertices
        [Fact]
        public void MakeMesh_AppendsToASimpleMeshThatHasVertices()
        {
            SimpleMesh m = new ListGenerator { Origins = new Vector3d[] { Vector3d.Zero } }.Generate().MakeSimpleMesh();
            new ListGenerator { Origins = new Vector3d[] { new Vector3d(5, 0, 0) } }.Generate().MakeMesh(m);
            Assert.Equal(6, m.VertexCount);
            Assert.Equal(2, m.TriangleCount);
            Assert.Equal(5.0, m.GetVertex(m.GetTriangle(1).a).x);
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


        // estimate_normal returns the cross product of two unit vectors, whose length is the sine of the angle between them.
        // The second flat side of this quarter cone (radius 1, height 1) is measured at the tip, 45 deg: length 0.7071.
        [Fact]
        public void EstimateNormal_QuarterCone_NormalsHaveUnitLength()
        {
            var gen = new ConeGenerator { BaseRadius = 1, Height = 1, StartAngleDeg = 0, EndAngleDeg = 90, Slices = 4, NoSharedVertices = true };
            gen.Generate();
            for (int k = 0; k < gen.normals.Count; ++k) {
                double length = ((Vector3d)gen.normals[k]).Length;
                Assert.True(Math.Abs(length - 1) < 1e-4, "normal " + k + " has length " + length);
            }
        }


        // "spread it evenly over the rings, so that the last ring matches the first one": a closing twist below 0.001 rad is taken
        // as 0 (PlaneAngleSignedD), here 0.0477 deg, which leaves a crack of 8.3e-4 at radius 1. With the heights doubled it is 1e-5.
        [Fact]
        public void Tube_NearlyFlatLoop_LastRingMatchesTheFirst()
        {
            var path = new List<Vector3d> {
                new Vector3d(10, 0, 0), new Vector3d(5, 8, 0.1), new Vector3d(-5, 8, 0.2),
                new Vector3d(-10, 0, 0), new Vector3d(-5, -8, 0), new Vector3d(5, -8, 0)
            };
            var gen = new TubeGenerator {
                Vertices = path, Polygon = Polygon2d.MakeCircle(1.0, 8), ClosedLoop = true, Capped = false, NoSharedVertices = true
            };
            gen.Generate();
            const int ringSize = 9;
            double gap = 0;
            for (int j = 0; j < ringSize; ++j)
                gap = Math.Max(gap, gen.vertices[path.Count * ringSize + j].Distance(gen.vertices[j]));
            Assert.True(gap < 1e-4, "the last ring is " + gap + " away from the first");
        }
    }
}
