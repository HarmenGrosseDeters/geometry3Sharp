using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.BaseTubeB
{
    [Trait("BugHunt", "Confirmed")]
    public class BaseTubeBTests
    {
        // signed volume of the generated triangles, from the arrays (positive: counter-clockwise from outside)
        static double SignedVolume(MeshGenerator gen)
        {
            double sum = 0;
            for (int t = 0; t < gen.triangles.Count; ++t) {
                Index3i tri = gen.triangles[t];
                Vector3d a = gen.vertices[tri.a], b = gen.vertices[tri.b], c = gen.vertices[tri.c];
                sum += a.Dot(b.Cross(c)) / 6;
            }
            return sum;
        }

        static List<Vector3d> Path(params Vector3d[] points) { return new List<Vector3d>(points); }

        // a second mesh appended to a SimpleMesh keeps triangle indices that start at 0
        [Fact]
        public void MakeMesh_SimpleMesh_AppendedTrianglesUseTheAppendedVertices()
        {
            var m = new SimpleMesh();
            new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3)) }.Generate().MakeMesh(m);
            new TrivialBox3Generator() { Box = new Box3d(new Vector3d(100, 0, 0), new Vector3d(1, 2, 3)) }.Generate().MakeMesh(m);
            Assert.Equal(16, m.VertexCount);
            Assert.Equal(24, m.TriangleCount);
            // triangles 12..23 are the second box, whose x range is [99, 101]
            for (int t = 12; t < 24; ++t) {
                Index3i tri = m.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    double x = m.GetVertex(tri[j]).x;
                    Assert.True(x >= 99, "triangle " + t + " of the second box uses vertex " + tri[j] + " at x = " + x);
                }
            }
        }

        // WantGroups = true (default), but the SimpleMesh gets group 0 everywhere
        [Fact]
        public void MakeSimpleMesh_KeepsTheTriangleGroups()
        {
            var gen = new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = 5 };
            SimpleMesh m = gen.Generate().MakeSimpleMesh();
            // documented groups: side 1 (2 * 5 triangles), bottom cap 2 (5), top cap 3 (5)
            var count = new int[4];
            for (int t = 0; t < m.TriangleCount; ++t)
                count[m.GetTriangleGroup(t)]++;
            Assert.Equal(new int[] { 0, 10, 5, 5 }, count);
        }

        // a clockwise profile gives an inside-out tube
        [Fact]
        public void Tube_ClockwiseProfile_HasPositiveVolume()
        {
            var profile = new Polygon2d(new Vector2d[] {
                new Vector2d(-2, 1), new Vector2d(2, 1), new Vector2d(2, -1), new Vector2d(-2, -1) });
            var gen = new TubeGenerator() {
                Vertices = Path(Vector3d.Zero, new Vector3d(0, 0, 5)), Polygon = profile, NoSharedVertices = false };
            try {
                gen.Generate();
            } catch (ArgumentException) { return; }      // refusing the profile is fine as well
            // a 4 x 2 x 5 box: 40
            double volume = SignedVolume(gen);
            Assert.True(Math.Abs(volume - 40) < 1e-3, "signed volume " + volume + ", expected 40");
        }

        // a repeated first path point leaves the first ring and the start cap unaligned
        [Fact]
        public void Tube_RepeatedFirstPoint_StaysBetweenThePathEnds()
        {
            var gen = new TubeGenerator() {
                Vertices = Path(Vector3d.Zero, Vector3d.Zero, new Vector3d(5, 0, 0)),
                Polygon = Polygon2d.MakeRectangle(Vector2d.Zero, 4, 2), NoSharedVertices = false };
            try {
                gen.Generate();
            } catch (ArgumentException) { return; }      // refusing the repeated point is fine as well
            // a straight prism along x from 0 to 5
            for (int i = 0; i < gen.vertices.Count; ++i) {
                double x = gen.vertices[i].x;
                Assert.True(x > -1e-3 && x < 5 + 1e-3, "vertex " + i + " is at x = " + x + ", outside [0, 5]");
            }
            Vector3d n = gen.normals[gen.startCapCenterIndex];
            Assert.True(n.Distance(new Vector3d(-1, 0, 0)) < 1e-3, "start cap normal " + n);
        }

        // the propagated quaternion is never normalized, so its length and the radius of the tube drift
        [Fact]
        public void Tube_LongPath_KeepsItsRadius()
        {
            int n = 64000;
            var path = new List<Vector3d>(n);
            for (int i = 0; i < n; ++i)
                path.Add(new Vector3d(5 * Math.Cos(0.02 * i), 5 * Math.Sin(0.02 * i), 0.005 * i));
            var gen = new TubeGenerator() {
                Vertices = path, Polygon = Polygon2d.MakeCircle(1.0, 6), Capped = false, NoSharedVertices = false };
            gen.Generate();
            // (a position is a float: at most 3e-5 off here)
            for (int j = 0; j < 6; ++j) {
                double r = gen.vertices[(n - 1) * 6 + j].Distance(path[n - 1]);
                Assert.True(Math.Abs(r - 1) < 1e-3, "last ring, vertex " + j + ": radius " + r + ", expected 1");
            }
        }
    }
}
