using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3930: TubeGenerator at corners, with clockwise profiles, repeated points and long paths. </summary>
    public class TubeGeneratorTests
    {
        static Polygon2d Square(double h)
        {
            return new Polygon2d(new[] { new Vector2d(-h, -h), new Vector2d(h, -h), new Vector2d(h, h), new Vector2d(-h, h) });
        }

        static double SignedVolume(MeshGenerator gen)
        {
            double sum = 0;
            for (int i = 0; i < gen.triangles.Count; ++i) {
                Index3i t = gen.triangles[i];
                sum += gen.vertices[t.a].Dot(gen.vertices[t.b].Cross(gen.vertices[t.c])) / 6;
            }
            return sum;
        }

        // section area of the profile halfway along the side from (width, 0) to (width, 10) of a rectangle loop
        static double ShortSideSection(double width)
        {
            var path = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(width, 0), new Vector2d(width, 10), new Vector2d(0, 10) });
            var gen = new TubeGenerator(path, Frame3f.Identity, Square(0.5));
            gen.Generate();
            const int ringSize = 5;
            var mid = new Vector3d[4];
            for (int j = 0; j < 4; ++j)
                mid[j] = (gen.vertices[1 * ringSize + j] + gen.vertices[2 * ringSize + j]) * 0.5;
            double area = 0;
            for (int j = 0; j < 4; ++j) {
                Vector3d a = mid[j], b = mid[(j + 1) % 4];
                area += 0.5 * ((a.x - width) * b.z - (b.x - width) * a.z);
            }
            return Math.Abs(area);
        }

        // the rings at the corners bisect them, so the short side has the section 1 / sqrt(2), whatever the long side
        [Theory]
        [InlineData(10)]
        [InlineData(100)]
        [InlineData(10000)]
        public void Corner_BetweenSidesOfUnequalLength_DoesNotFlattenTheTube(double width)
        {
            Assert.InRange(ShortSideSection(width), Math.Sqrt(0.5) - 1e-3, Math.Sqrt(0.5) + 1e-3);
        }

        [Theory]
        [InlineData(false, true)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        [InlineData(true, false)]
        public void Triangles_FaceOutwardForEitherDirectionOfTheProfile(bool clockwiseProfile, bool shared)
        {
            var profile = new[] { new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 1), new Vector2d(-1, 1) };
            if (clockwiseProfile)
                Array.Reverse(profile);
            foreach (bool turnInward in new[] { false, true }) {
                var gen = new TubeGenerator {
                    // away from the origin, so that both caps count in the volume
                    Vertices = new List<Vector3d> { new Vector3d(5, 7, 11), new Vector3d(5, 7, 21) },
                    Polygon = new Polygon2d(profile), NoSharedVertices = !shared, Clockwise = turnInward
                };
                gen.Generate();
                // Clockwise = true turns a counter-clockwise profile inward; a clockwise one faces outward either way
                double expected = (turnInward && !clockwiseProfile) ? -40 : 40;
                Assert.InRange(SignedVolume(gen), expected - 1e-3, expected + 1e-3);
            }
        }

        // the smallest cross-section of a tube of radius 1 (8 slices) seen along x, halfway along each segment over 1 long
        static double SmallestSectionAlongX(List<Vector3d> path)
        {
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 8), NoSharedVertices = false };
            gen.Generate();
            double smallest = double.MaxValue;
            for (int i = 0; i + 1 < path.Count; ++i) {
                if (path[i].Distance(path[i + 1]) < 1)
                    continue;
                var mid = new Vector3d[8];
                for (int j = 0; j < 8; ++j)
                    mid[j] = (gen.vertices[i * 8 + j] + gen.vertices[(i + 1) * 8 + j]) * 0.5;
                double area = 0;
                for (int j = 0; j < 8; ++j) {
                    Vector3d a = mid[j], b = mid[(j + 1) % 8];
                    area += 0.5 * (a.y * b.z - b.y * a.z);
                }
                smallest = Math.Min(smallest, Math.Abs(area));
            }
            return smallest / (2 * Math.Sqrt(2));
        }

        // a segment far shorter than the profile (noise in a digitised path) turns the tube next to nothing
        [Theory]
        [InlineData(0, 1e-6)]
        [InlineData(0, 1e-3)]
        [InlineData(-1e-3, 0)]
        [InlineData(1e-3, 1e-3)]
        public void TinySegmentInAStraightPipe_DoesNotPinchIt(double along, double aside)
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(10, 0, 0), new Vector3d(10 + along, aside, 0), new Vector3d(20, aside, 0) };
            Assert.InRange(SmallestSectionAlongX(path), 0.99, 1.0 + 1e-5);
        }

        // two segments shorter than the profile keep the direction from one neighbor to the other
        [Theory]
        [InlineData(1)]
        [InlineData(1e-6)]
        public void ShortSegments_KeepTheDirectionBetweenTheNeighbors(double length)
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(0.3 * length, 0, 0), new Vector3d(0.3 * length, 0.1 * length, 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 8), NoSharedVertices = false };
            gen.Generate();
            Vector3d chord = (path[2] - path[0]).Normalized;
            for (int j = 0; j < 8; ++j)
                Assert.InRange((gen.vertices[8 + j] - path[1]).Dot(chord), -1e-6, 1e-6);
        }

        // equal segments: the rings are those of the difference of the neighbors, bit for bit
        [Fact]
        public void EqualSegments_KeepTheRingsOfTheNeighborDifference()
        {
            var path = new List<Vector3d>();
            for (int i = 0; i < 30; ++i)
                path.Add(new Vector3d(5 * Math.Cos(0.3 * i), 5 * Math.Sin(0.3 * i), 0.4 * i));
            var profile = Polygon2d.MakeCircle(1, 6);
            var gen = new TubeGenerator { Vertices = path, Polygon = profile, Capped = false, NoSharedVertices = false };
            gen.Generate();
            Frame3f f = Frame3f.Identity;
            f.AlignAxis(2, (Vector3f)CurveUtils.GetTangent(path, 0));
            for (int i = 0; i < path.Count; ++i) {
                f.Origin = (Vector3f)path[i];
                f.AlignAxis(2, (Vector3f)CurveUtils.GetTangent(path, i));
                for (int j = 0; j < 6; ++j)
                    Assert.Equal((Vector3d)f.FromPlaneUV((Vector2f)profile[j], 2), gen.vertices[i * 6 + j]);
            }
        }

        // how long a segment counts is measured against the profile, not in absolute units
        [Theory]
        [InlineData(1e-9)]
        [InlineData(1e6)]
        public void CornerOfATinyOrHugeTube_IsBisected(double scale)
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(30 * scale, 0, 0), new Vector3d(30 * scale, 10 * scale, 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Square(0.5 * scale), NoSharedVertices = false };
            gen.Generate();
            Vector3d across = new Vector3d(1, 1, 0).Normalized;
            for (int j = 0; j < 4; ++j)
                Assert.InRange((gen.vertices[4 + j] - path[1]).Dot(across) / scale, -1e-4, 1e-4);
        }

        // the first corner of a closed path takes its incoming segment from the end of the list
        [Fact]
        public void ClosedPath_RingsBisectEveryCorner()
        {
            var path = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(100, 0), new Vector2d(100, 10), new Vector2d(0, 10) });
            var gen = new TubeGenerator(path, Frame3f.Identity, Square(0.5));
            gen.Generate();
            for (int i = 0; i < 4; ++i) {
                Vector3d at = gen.Vertices[i];
                Vector3d incoming = (at - gen.Vertices[(i + 3) % 4]).Normalized, outgoing = (gen.Vertices[(i + 1) % 4] - at).Normalized;
                Vector3d across = (incoming + outgoing).Normalized;
                for (int j = 0; j < 4; ++j)
                    Assert.InRange((gen.vertices[i * 5 + j] - at).Dot(across), -1e-5, 1e-5);
            }
        }

        // on a closed path that is not flat the twist of the frame is spread over the rings: the last one is the first
        [Fact]
        public void ClosedTwistedPathWithUnequalSides_JoinsItsEnds()
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(20, 0, 0), new Vector3d(20, 3, 0), new Vector3d(9, 8, 6), new Vector3d(0, 4, 2) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Square(0.5), ClosedLoop = true, Capped = false };
            gen.Generate();
            for (int j = 0; j < 4; ++j)
                Assert.InRange(gen.vertices[5 * 5 + j].Distance(gen.vertices[j]), 0, 1e-5);
        }

        // copies of one point in a row are looked through once, and change nothing
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ManyCopiesOfOnePoint_TakeLinearTime(bool closed)
        {
            var points = new List<Vector3d> { Vector3d.Zero, new Vector3d(5, 0, 0), new Vector3d(5, 3, 0) };
            var many = new List<Vector3d>(points);
            many.InsertRange(1, Enumerable.Repeat(points[1], 100000));
            many.InsertRange(0, Enumerable.Repeat(points[0], 100000));
            Func<List<Vector3d>, TubeGenerator> make = path => {
                var g = new TubeGenerator { Vertices = path, Polygon = Square(0.5), ClosedLoop = closed, Capped = !closed, NoSharedVertices = false };
                g.Generate();
                return g;
            };
            TubeGenerator plain = make(points), copies = make(many);
            foreach (var pair in new[] { (0, 0), (100000, 0), (100001, 1), (200001, 1), (200002, 2) })
                for (int j = 0; j < 4; ++j)
                    Assert.InRange(copies.vertices[pair.Item1 * 4 + j].Distance(plain.vertices[pair.Item2 * 4 + j]), 0, 1e-4);
        }

        [Theory]
        [InlineData(0, false)]
        [InlineData(1, false)]
        [InlineData(0, true)]
        [InlineData(1, true)]
        public void PathOfFewerThanTwoPoints_Throws(int count, bool closed)
        {
            var gen = new TubeGenerator { Vertices = new List<Vector3d>(new Vector3d[count]), Polygon = Square(1), ClosedLoop = closed };
            Assert.Throws<ArgumentOutOfRangeException>(() => gen.Generate());
        }

        // the usual way to write a loop: the last point repeats the first. Every ring is the ring of the loop without the copy.
        [Fact]
        public void ClosedPathWhoseLastPointRepeatsTheFirst_GivesTheSameRings()
        {
            var points = new List<Vector3d> { Vector3d.Zero, new Vector3d(10, 0, 0), new Vector3d(10, 0, 3), new Vector3d(0, 0, 10) };
            var withCopy = new List<Vector3d>(points) { points[0] };
            Func<List<Vector3d>, TubeGenerator> make = path => {
                var g = new TubeGenerator { Vertices = path, Polygon = Square(1), ClosedLoop = true, NoSharedVertices = false };
                g.Generate();
                return g;
            };
            TubeGenerator plain = make(points), copy = make(withCopy);
            for (int ri = 0; ri < withCopy.Count; ++ri)
                for (int j = 0; j < 4; ++j)
                    Assert.InRange(copy.vertices[ri * 4 + j].Distance(plain.vertices[ri % points.Count * 4 + j]), 0, 1e-5);
        }

        // a point given twice changes nothing: the rings of both copies are the ring of the point
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void RepeatedPoint_GivesTheTubeOfThePathWithoutIt(int repeated)
        {
            var points = new List<Vector3d> { Vector3d.Zero, new Vector3d(5, 0, 0), new Vector3d(5, 3, 0) };
            var withCopy = new List<Vector3d>(points);
            withCopy.Insert(repeated, points[repeated]);
            Func<List<Vector3d>, TubeGenerator> make = path => {
                var g = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeRectangle(Vector2d.Zero, 1, 2), NoSharedVertices = false };
                g.Generate();
                return g;
            };
            TubeGenerator plain = make(points), copy = make(withCopy);
            for (int ri = 0; ri < withCopy.Count; ++ri) {
                int from = ri > repeated ? ri - 1 : ri;
                for (int j = 0; j < 4; ++j)
                    Assert.InRange(copy.vertices[ri * 4 + j].Distance(plain.vertices[from * 4 + j]), 0, 1e-5);
            }
            Assert.InRange(((Vector3d)copy.normals[copy.startCapCenterIndex]).Distance(-Vector3d.AxisX), 0, 1e-5);
            Assert.InRange(SignedVolume(copy) - SignedVolume(plain), -1e-4, 1e-4);
        }

        // a path that turns (all but) back on itself keeps rings across its segments, not along them
        [Theory]
        [InlineData(0)]
        [InlineData(1e-9)]
        public void PathThatTurnsBack_HasRingsOfTheFullSize(double sideways)
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(5, 0, 0), new Vector3d(1, sideways, 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 8), NoSharedVertices = false };
            gen.Generate();
            for (int i = 0; i < 24; ++i) {
                Vector3d d = gen.vertices[i] - path[i / 8];
                Assert.InRange(d.Length, 1 - 1e-5, 1 + 1e-5);
                Assert.InRange(d.x, -1e-5, 1e-5);
            }
        }

        [Fact]
        public void LongCurvedPath_KeepsItsRadius()
        {
            int n = 64000;
            var path = new List<Vector3d>(n);
            for (int i = 0; i < n; ++i)
                path.Add(new Vector3d(5 * Math.Cos(0.02 * i), 5 * Math.Sin(0.02 * i), 0.005 * i));
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1.0, 6), Capped = false, NoSharedVertices = false };
            gen.Generate();
            for (int i = n - 100; i < n; ++i)
                for (int j = 0; j < 6; ++j)
                    Assert.InRange(gen.vertices[i * 6 + j].Distance(path[i]), 1 - 1e-3, 1 + 1e-3);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Invariance(bool closed)
        {
            var path = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(7, 0, 0), new Vector3d(7, 2, 0), new Vector3d(7, 2, 0),
                new Vector3d(6, 5, 3), new Vector3d(0, 4, 2) };
            var profile = new[] { new Vector2d(0.5, -0.25), new Vector2d(0, 0.5), new Vector2d(-0.5, -0.25) };
            Func<Similarity, TubeGenerator> make = sim => {
                var g = new TubeGenerator {
                    Vertices = path.Select(sim.Apply).ToList(), Polygon = new Polygon2d(profile.Select(v => v * sim.Scale).ToArray()),
                    ClosedLoop = closed, Capped = !closed, NoSharedVertices = false
                };
                g.Generate();
                return g;
            };
            TubeGenerator reference = make(Similarity.Identity);
            // (not far from the origin: the frame that carries the profile is in float, row S10 of docs/ROBUSTNESS_SWEEP.md)
            foreach (var sim in Similarity.All().Where(s => s.Translation == Vector3d.Zero)) {
                TubeGenerator gen = make(sim);
                Assert.Equal(reference.triangles.Count, gen.triangles.Count);
                for (int i = 0; i < gen.triangles.Count; ++i)
                    Assert.Equal(reference.triangles[i], gen.triangles[i]);
                if (sim.IsExact) {
                    for (int i = 0; i < gen.vertices.Count; ++i)
                        Assert.Equal(reference.vertices[i], sim.Inverse(gen.vertices[i]));
                } else {
                    // the profile may start at another angle around the path; its distance from each path point stays
                    for (int ri = 0; ri < path.Count; ++ri)
                        for (int j = 0; j < 3; ++j)
                            Assert.InRange(gen.vertices[ri * 3 + j].Distance(sim.Apply(path[ri])) / sim.Scale,
                                profile[j].Length - 1e-5, profile[j].Length + 1e-5);
                }
            }
        }
    }
}
