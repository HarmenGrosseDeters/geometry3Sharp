using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Many segments from one point: they are walked from their other end, so the time does not grow with the square of
    /// their number (issue #4069), and the mesh is the same as with the segments given the other way round </summary>
    public class ConstrainedDelaunayMesh2HubTests
    {
        static long Walked => ConstrainedDelaunayMesh2.Builder.SegmentsFromTheOtherEndOnThisThread;

        // point 0 in the middle, n points around it, a segment to each; with ring a closed polygon at half the radius crosses them
        static ConstrainedMesh2Input Star(int n, bool hubFirst, bool ring = false, Func<Vector2d, Vector2d> map = null)
        {
            var random = new Random(1);
            var input = new ConstrainedMesh2Input();
            void Point(Vector2d p) => input.Points.Add(map == null ? p : map(p));
            Point(Vector2d.Zero);
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n, radius = 10 + 990 * random.NextDouble();
                Point(new Vector2d(radius * Math.Cos(t), radius * Math.Sin(t)));
            }
            for (int i = 1; i <= n; ++i) input.Segments.Add(hubFirst ? new Mesh2Segment(0, i, i) : new Mesh2Segment(i, 0, i));
            if (ring) {
                for (int i = 0; i < 7; ++i) Point(new Vector2d(5 * Math.Cos(2 * Math.PI * (i + 0.37) / 7), 5 * Math.Sin(2 * Math.PI * (i + 0.37) / 7)));
                for (int i = 0; i < 7; ++i) input.Segments.Add(new Mesh2Segment(n + 1 + i, n + 1 + (i + 1) % 7, n + 1));
            }
            return input;
        }

        static ConstrainedMesh2 Run(ConstrainedMesh2Input input)
        {
            var result = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, result.Status);
            return result.Mesh;
        }

        // the triangles by their corner positions, in a fixed order: independent of the numbers of the vertices
        static List<string> Triangles(ConstrainedMesh2 mesh) =>
            mesh.Triangles.Select(t => string.Join(" ", new[] { t.a, t.b, t.c }.Select(v => mesh.Vertices[v])
                .Select(p => Math.Round(p.x, 7) + "," + Math.Round(p.y, 7)).OrderBy(s => s, StringComparer.Ordinal))).OrderBy(s => s, StringComparer.Ordinal).ToList();

        static List<string> Pieces(ConstrainedMesh2 mesh) =>
            mesh.Subsegments.Select(s => s.Marker + ": " + string.Join(" ", new[] { s.A, s.B }.Select(v => mesh.Vertices[v])
                .Select(p => Math.Round(p.x, 7) + "," + Math.Round(p.y, 7)).OrderBy(x => x, StringComparer.Ordinal))).OrderBy(s => s, StringComparer.Ordinal).ToList();

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ManySegmentsFromOnePoint_AreWalkedFromTheirOtherEnd_WithTheSameResult(bool ring)
        {
            const int n = 3000;
            long before = Walked;
            var reference = Run(Star(n, hubFirst: false, ring));
            long alreadyRight = Walked - before;
            var mesh = Run(Star(n, hubFirst: true, ring));
            long walked = Walked - before - alreadyRight;
            // every segment but those the point has while it still has few edges
            Assert.True(walked > n - 200, "walked from the other end: " + walked);
            Assert.Equal(Triangles(reference), Triangles(mesh));
            Assert.Equal(Pieces(reference), Pieces(mesh));
        }

        [Fact]
        public void FewSegmentsAtEveryPoint_AreWalkedAsGiven()
        {
            var input = new ConstrainedMesh2Input();
            for (int i = 0; i < 200; ++i) { input.Points.Add(new Vector2d(i, 0)); input.Points.Add(new Vector2d(i + 0.5, 100)); }
            for (int i = 0; i < 200; ++i) input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1));
            long before = Walked;
            Run(input);
            Assert.Equal(before, Walked);
        }

        [Fact]
        public void EverySimilarityOfThePlane_PowersOfTwoBitForBit()
        {
            var plain = Run(Star(500, hubFirst: true, ring: true));
            foreach (var frame in Similarity.All2D()) {
                var mesh = Run(Star(500, hubFirst: true, ring: true, frame.Apply2d));
                Assert.Equal(plain.Triangles.Count, mesh.Triangles.Count);
                if (!frame.IsExact) continue;
                Assert.Equal(plain.Triangles, mesh.Triangles);
                for (int i = 0; i < mesh.Vertices.Count; ++i) Assert.Equal(frame.Scale * plain.Vertices[i], mesh.Vertices[i]);
            }
        }

        [Fact]
        public void ASecondRunOnOneInstance_GivesTheSameMesh()
        {
            var mesher = new ConstrainedDelaunayMesh2();
            var input = Star(1000, hubFirst: true, ring: true);
            var first = mesher.Compute(input).Mesh;
            var second = mesher.Compute(input).Mesh;
            Assert.Equal(first.Triangles, second.Triangles);
            Assert.Equal(first.Vertices, second.Vertices);
        }
    }
}
