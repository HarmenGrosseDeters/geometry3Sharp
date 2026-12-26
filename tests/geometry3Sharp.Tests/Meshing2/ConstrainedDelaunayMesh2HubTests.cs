using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Many segments from one point: they are walked from their other end, so the time does not grow with the square of
    /// their number (issue #4069), and the mesh is the same as with the segments given the other way round. A crossing on one of them is
    /// split in place and the cover test of the output looks only at the lines in the direction asked for (issue #4141) </summary>
    public class ConstrainedDelaunayMesh2HubTests
    {
        static long Walked => ConstrainedDelaunayMesh2.Builder.SegmentsFromTheOtherEndOnThisThread;

        // point 0 in the middle, n points around it, a segment to each; with ring a closed polygon at half the radius crosses them
        static ConstrainedMesh2Input Star(int n, bool hubFirst, bool ring = false, Func<Vector2d, Vector2d> map = null, bool circle = false)
        {
            var random = new Random(1);
            var input = new ConstrainedMesh2Input();
            void Point(Vector2d p) => input.Points.Add(map == null ? p : map(p));
            Point(Vector2d.Zero);
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n, radius = circle ? 1000 : 10 + 990 * random.NextDouble();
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

        static ConstrainedDelaunayMesh2.Builder Builder(ConstrainedMesh2Input input) => new ConstrainedDelaunayMesh2.Builder(input, true, default);

        // the same input with every crossed edge freed before the crossing is inserted (what every crossing did before #4141)
        static ConstrainedMesh2 RunUnconstraining(ConstrainedMesh2Input input)
        {
            ConstrainedDelaunayMesh2.Builder.UnconstrainBeforeSplitForTests = true;
            try {
                return Run(input);
            } finally {
                ConstrainedDelaunayMesh2.Builder.UnconstrainBeforeSplitForTests = false;
            }
        }

        [Fact]
        public void ACrossingOnManyLinesFromOnePoint_IsSplitInPlace_WithTheSameResult()
        {
            const int n = 2000;
            long before = ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread;
            var mesh = Run(Star(n, hubFirst: true, ring: true, circle: true));
            long inPlace = ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread - before;
            long crossed = ConstrainedDelaunayMesh2.Builder.LastCrossedEdgesOnThisThread;
            Assert.True(inPlace > n - 200, "split in place: " + inPlace);
            Assert.True(crossed < 10 * n, "edges crossed: " + crossed + "; split in place " + inPlace);
            var reference = RunUnconstraining(Star(n, hubFirst: true, ring: true, circle: true));
            Assert.Equal(before + inPlace, ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread);
            // the way it was: the recovery of the halves crosses an edge per line, for every line
            Assert.True(ConstrainedDelaunayMesh2.Builder.LastCrossedEdgesOnThisThread > 20L * n, "edges crossed the old way: " + ConstrainedDelaunayMesh2.Builder.LastCrossedEdgesOnThisThread);
            Assert.Equal(Triangles(reference), Triangles(mesh));
            Assert.Equal(Pieces(reference), Pieces(mesh));
        }

        // many lines from one point within a few tolerances of each other, crossed by others
        static ConstrainedMesh2Input Bundle(int seed)
        {
            var random = new Random(seed);
            double Uniform(double a, double b) => a + (b - a) * random.NextDouble();
            var input = new ConstrainedMesh2Input();
            int Point(double x, double y) { input.Points.Add(new Vector2d(x, y)); return input.Points.Count - 1; }
            double spread = 1;   // (no libm: the same input on every platform)
            for (int i = random.Next(9, 13); i > 0; --i) spread /= 10;
            int hub = Point(0, 0);
            for (int i = 0; i < 70; ++i) {
                double x = Uniform(1, 3);
                input.Segments.Add(new Mesh2Segment(hub, Point(x, x * Uniform(-spread, spread)), 1 + i));
            }
            for (int i = 0; i < 6; ++i)
                input.Segments.Add(new Mesh2Segment(Point(Uniform(0, 3), Uniform(-0.5, 0)), Point(Uniform(0, 3), Uniform(0, 0.5)), 1000 + i));
            return input;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(16)]
        [InlineData(18)]
        [InlineData(22)]
        public void LinesWithinTheToleranceOfEachOther_AreNotSplitInPlace(int seed)
        {
            // splitting such a crossing where it is leaves other vertices within the tolerance of the halves than the old way
            long before = ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread;
            var mesh = Run(Bundle(seed));
            Assert.Equal(before, ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread);
            var reference = RunUnconstraining(Bundle(seed));
            Assert.Equal(reference.Triangles, mesh.Triangles);
            Assert.Equal(reference.Vertices, mesh.Vertices);
        }

        [Fact]
        public void ManyLinesAtOnePoint_TheCoverTestLooksOnlyAtTheLinesInItsDirection()
        {
            const int n = 2000;   // (every line its own marker)
            var indexed = Builder(Star(n, hubFirst: true, ring: true));
            var result = indexed.Run();
            Assert.Equal(Triangulation2Status.Success, result.Status);
            Assert.True(indexed.WorkNearChecks < 100L * n, "lines looked at: " + indexed.WorkNearChecks);
            var scanned = Builder(Star(n, hubFirst: true, ring: true));
            scanned.NoCoverDirectionsForTests = true;
            var reference = scanned.Run();
            Assert.True(scanned.WorkNearChecks > (long)n * n / 2, "lines looked at by the scan: " + scanned.WorkNearChecks);
            Assert.Equal(scanned.WorkCoverFallbacks, indexed.WorkCoverFallbacks);
            Assert.Equal(FilterCases.Hash(reference), FilterCases.Hash(result));
        }

        // two lines through one point of one of many lines, at a point that is no double: the second finds the vertex of the first
        // within the tolerance and takes it, instead of splitting beside it
        [Fact]
        public void ASecondCrossingWithinTheTolerance_TakesTheVertexThatIsThere()
        {
            const int n = 200;
            var input = Star(n, hubFirst: true, circle: true);
            var spoke = input.Points[1 + 7];
            var at = 0.01 / 3 * spoke;
            foreach (var d in new[] { new Vector2d(0.03, 0.02), new Vector2d(-0.02, 0.03) }) {
                input.Points.Add(at - d);
                input.Points.Add(at + d / 3);
                input.Segments.Add(new Mesh2Segment(input.Points.Count - 2, input.Points.Count - 1, 1000 + input.Points.Count));
            }
            long before = ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread;
            var mesh = Run(input);
            Assert.True(ConstrainedDelaunayMesh2.Builder.CrossingsSplitInPlaceOnThisThread > before);
            Assert.Equal(input.Points.Count + 1, mesh.Vertices.Count);   // one crossing vertex for the three lines
            var reference = RunUnconstraining(input);
            Assert.Equal(Triangles(reference), Triangles(mesh));
            Assert.Equal(Pieces(reference), Pieces(mesh));
        }

        // lines through and from one point, all within 4e-8 of level, and steep ones across them (no libm: the same everywhere)
        static ConstrainedMesh2Input NearlyLevelLines()
        {
            var random = new Random(39406);
            double Uniform(double a, double b) => a + (b - a) * random.NextDouble();
            var input = new ConstrainedMesh2Input();
            int Point(Vector2d p) { input.Points.Add(p); return input.Points.Count - 1; }
            void Line(Vector2d p, Vector2d q) { int a = Point(p), b = Point(q); input.Segments.Add(new Mesh2Segment(a, b, 1 + random.Next(3))); }
            random.Next(5);
            var o = new Vector2d(Uniform(-1, 1), Uniform(-1, 1));
            random.NextDouble();
            const double spread = 4.04e-8;
            for (int i = random.Next(3, 80); i > 0; --i) {
                double slope = Uniform(-spread, spread), length = Uniform(1, 3);
                var d = new Vector2d(1, slope);
                var p = o - d * (random.Next(2) == 0 ? 0 : Uniform(0, 2));
                Line(p, o + d * length);
            }
            for (int i = random.Next(2, 15); i > 0; --i) {
                var p = new Vector2d(o.x + Uniform(-1, 2), o.y - Uniform(0, 0.5) * (random.Next(2) == 0 ? 1 : spread));
                Line(p, new Vector2d(o.x + Uniform(-1, 2), o.y + Uniform(0, 0.5)));
            }
            return input;
        }

        [Fact]
        public void ACrossingWithAVertexWithinTheTolerance_IsNotSplitInPlace()
        {
            var mesh = Run(NearlyLevelLines());
            var reference = RunUnconstraining(NearlyLevelLines());
            Assert.Equal(reference.Triangles, mesh.Triangles);
            Assert.Equal(reference.Vertices, mesh.Vertices);
        }

        [Fact]
        public void APointSplitsAnEdgeInPlaceOnlyInsideTheTwoTrianglesAtIt()
        {
            // the edge (0,0)-(2,0) with the vertices (1,3) and (1,-3) across it
            double[] x = { 0, 2, 1, 1 }, y = { 0, 0, 3, -3 };
            var k = new DelaunayKernel2(x, y, new[] { 0, 1, 2, 3 });
            Assert.True(k.Build(default));
            k.BeginConstraints();
            int e = k.FindEdge(0, 1);
            Assert.True(e >= 0);
            Assert.True(k.CanSplitEdgeAt(e, 1, 0));
            Assert.True(k.CanSplitEdgeAt(e, 1.1, 0.5));
            // beyond each of the four outer edges, on a corner, and on a hull edge
            foreach (var (px, py) in new[] { (0.2, 1.0), (1.8, 1.0), (0.2, -1.0), (1.8, -1.0), (0.0, 0.0) })
                Assert.False(k.CanSplitEdgeAt(e, px, py), px + " " + py);
            Assert.False(k.CanSplitEdgeAt(k.FindEdge(0, 2), 0.5, 1.5));
        }

        // two points with many lines each, all pointing down, joined by one short line (marker 1); a second line (marker 2) passes
        // above both, between one and two tolerances away, so only the cover test lists it. It runs in another direction than the
        // first, almost half a turn apart in the ordered directions: at their other end
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ALineAtTheOtherEndOfTheOrderedDirections_IsStillListed(bool mirrored)
        {
            double tolerance = 1000 * ConstrainedDelaunayMesh2.AutoToleranceFactor;   // (the input is 1000 wide)
            var input = new ConstrainedMesh2Input();
            int Point(double x, double y) { input.Points.Add(new Vector2d(x, y)); return input.Points.Count - 1; }
            void Line(int a, int b, int marker) => input.Segments.Add(new Mesh2Segment(a, b, marker));
            // the joining line rises or falls, the passing line falls or is level (none of the two slants by more than 1e-10)
            int left = Point(0, 0), right = Point(5, (mirrored ? -0.2 : 0.2) * tolerance);
            int from = Point(-1, (mirrored ? 1.5 : 1.9) * tolerance), to = Point(6, (mirrored ? 1.5 : 1.3) * tolerance);
            Point(-500, 100);
            Point(500, 100);
            var random = new Random(1);
            foreach (int hub in new[] { left, right })
                for (int i = 0; i < 100; ++i) {
                    var p = input.Points[hub];
                    double t = Math.PI * (1.05 + 0.9 * i / 99), radius = 1 + random.NextDouble();
                    Line(hub, Point(p.x + radius * Math.Cos(t), p.y + radius * Math.Sin(t)), 100 + input.Segments.Count);
                }
            Line(left, right, 1);
            Line(from, to, 2);
            var builder = Builder(input);
            var result = builder.Run();
            Assert.Equal(Triangulation2Status.Success, result.Status);
            var joining = result.Mesh.Subsegments.Where(s => s.Markers.Contains(1)).ToList();
            Assert.NotEmpty(joining);
            Assert.All(joining, s => Assert.Contains(2, s.Markers));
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
