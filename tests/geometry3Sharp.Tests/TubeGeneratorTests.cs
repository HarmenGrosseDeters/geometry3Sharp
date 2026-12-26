using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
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

        // the rings at the corners are mitred, so the short side has the whole section, whatever the long side
        [Theory]
        [InlineData(10)]
        [InlineData(100)]
        [InlineData(10000)]
        public void Corner_BetweenSidesOfUnequalLength_DoesNotFlattenTheTube(double width)
        {
            Assert.InRange(ShortSideSection(width), 1 - 1e-3, 1 + 1e-3);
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

        static double DistanceToLine(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d d = (b - a).Normalized;
            return (p - a - (p - a).Dot(d) * d).Length;
        }

        // mitre joints: every ring point is at its profile radius from both segments that meet there, so that each
        // segment is a cylinder of the asked radius
        [Theory]
        [InlineData(0.3)]
        [InlineData(1.2)]
        [InlineData(1.9)]
        public void Corners_KeepTheRadiusAlongBothSegments(double turn)
        {
            var path = new List<Vector3d>();
            for (int i = 0; i < 12; ++i)
                path.Add(new Vector3d(20 * Math.Cos(turn * i), 20 * Math.Sin(turn * i), 3.0 * i));
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 8), Capped = false, NoSharedVertices = false };
            gen.Generate();
            for (int i = 1; i + 1 < path.Count; ++i)
                for (int j = 0; j < 8; ++j) {
                    // the normal stays that of the round tube: the widening only moves the point along the bend
                    Vector3d n = (Vector3d)gen.normals[i * 8 + j], shift = gen.vertices[i * 8 + j] - path[i] - n;
                    Vector3d bend = ((path[i + 1] - path[i]).Normalized - (path[i] - path[i - 1]).Normalized).Normalized;
                    Assert.InRange((shift - shift.Dot(bend) * bend).Length, 0, 1e-5);
                    Assert.InRange(DistanceToLine(gen.vertices[i * 8 + j], path[i - 1], path[i]), Math.Cos(Math.PI / 8) - 1e-5, 1 + 1e-5);
                    // the same point on both sides: the two segments meet without a step
                    Assert.InRange(DistanceToLine(gen.vertices[i * 8 + j], path[i - 1], path[i])
                        - DistanceToLine(gen.vertices[i * 8 + j], path[i], path[i + 1]), -1e-5, 1e-5);
                }
        }

        // on a straight path nothing is widened
        [Fact]
        public void StraightPath_KeepsTheProfile()
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(3, 0, 0), new Vector3d(4, 0, 0), new Vector3d(19, 0, 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 8), NoSharedVertices = false };
            gen.Generate();
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 8; ++j)
                    Assert.InRange(gen.vertices[i * 8 + j].Distance(path[i]), 1 - 1e-6, 1 + 1e-6);
        }

        // the widening is at most MiterLimit, and a corner between short segments is widened only as far as they reach
        [Theory]
        [InlineData(100, 2.7, 2.0, 2.0)]
        [InlineData(100, 2.7, 6.0, 4.566)]
        [InlineData(100, 1.5707963, 1.2, 1.2)]
        [InlineData(0.5, 2.0, 2.0, 1.04)]
        [InlineData(1.3, 1.5707963, 2.0, 1.2)]
        public void Widening_IsLimited(double leg, double turn, double limit, double largest)
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(leg, 0, 0), new Vector3d(leg * (1 + Math.Cos(turn)), leg * Math.Sin(turn), 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 16), MiterLimit = limit, NoSharedVertices = false };
            gen.Generate();
            double widest = Enumerable.Range(0, 16).Max(j => gen.vertices[16 + j].Distance(path[1]));
            // (a corner of long legs is widened to the limit; with 16 points the tip can fall between two of them)
            Assert.InRange(widest, (leg > 10) ? 0.98 * largest : 1 - 1e-5, largest + 1e-3);
        }

        // how far a corner is widened counts from the farthest profile point, not from the first
        [Fact]
        public void Widening_IsLimitedByTheFarthestProfilePoint()
        {
            var path = Path(0,0,0, 1.3,0,0, 1.3,1.3,0);
            var profile = new Polygon2d(new[] { new Vector2d(0.1, 0), new Vector2d(0, 1), new Vector2d(-1, 0), new Vector2d(0, -1) });
            var gen = new TubeGenerator { Vertices = path, Polygon = profile, NoSharedVertices = false };
            gen.Generate();
            Assert.InRange(Enumerable.Range(0, 4).Max(j => gen.vertices[4 + j].Distance(path[1])), 1, 1.2);
        }

        // where one segment is shorter than the profile the ring leans towards the other; widened, it stays in its plane
        [Fact]
        public void WidenedRing_StaysAcrossItsDirection()
        {
            var path = Path(0,0,0, 100,0,0, 100,0.9,0);
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 16), NoSharedVertices = false };
            gen.Generate();
            TubeGenerator.Ring ring = gen.make_rings(1.0)[1];
            Assert.True(ring.Widen > 1.05);
            for (int j = 0; j < 16; ++j)
                Assert.InRange((gen.vertices[16 + j] - path[1]).Dot(ring.Direction), -1e-5, 1e-5);
        }

        // a path that all but turns back keeps the whole section where the difference of its neighbors does
        [Theory]
        [InlineData(1e-3)]
        [InlineData(0.05)]
        public void PathThatNearlyTurnsBack_IsNotPressedFlat(double aside)
        {
            var path = new List<Vector3d> { Vector3d.Zero, new Vector3d(20, 0, 0), new Vector3d(12, aside, 0) };
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 16), NoSharedVertices = false };
            gen.Generate();
            for (int j = 0; j < 16; ++j)
                Assert.InRange((gen.vertices[16 + j] - path[1]).Dot(Vector3d.AxisX), -0.1, 0.1);
        }

        // a segment that folds in the result has the ring across the difference of the neighbors at both ends, also where
        // only the change of the ring at a neighbor made it fold
        [Fact]
        public void SegmentsThatFold_HaveThePlainRingAtBothEnds()
        {
            var paths = new List<List<Vector3d>> {
                Path(0,0,0, -0.6,2.9,1.5, -1.7,4.2,1.1, -2.1,3.5,1.2, -2.5,3.3,1.4, -3.5,2.9,1.2, -3.6,2.4,1.5),
                Path(0,0,0, 5.5,1.3,-2.3, 6.2,2.4,-2.1, 6.8,2,-2.3, 7.2,1.9,-2.3, 7.1,0.2,-2.7),
            };
            var random = new Random(3);
            for (int k = 0; k < 300; ++k) {
                var path = new List<Vector3d> { Vector3d.Zero };
                for (int i = 0; i < 8; ++i)
                    path.Add(path[i] + (0.1 + 3 * random.NextDouble()) * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized);
                paths.Add(path);
            }
            foreach (var path in paths) {
                TubeGenerator.Ring[] rings = new TubeGenerator { Vertices = path }.make_rings(1.0);
                for (int i = 0; i + 1 < path.Count; ++i) {
                    if (TubeGenerator.folds(path[i + 1] - path[i], rings[i], rings[i + 1], 1.0) == false)
                        continue;
                    for (int end = i; end <= i + 1; ++end) {
                        Assert.Equal(1, rings[end].Widen);
                        Assert.Equal(CurveUtils.GetTangent(path, end), rings[end].Direction);
                    }
                }
            }
        }

        // a mitre reaches further from the path than the profile: a leg that passes the outside of a corner 2.2 radii
        // away is crossed by the widened tube, not by one with MiterLimit 1
        [Fact]
        public void MiterLimit_One_KeepsTheTubeWithinTheRadiusOfThePath()
        {
            double tip = 2.2 / Math.Sqrt(2);
            var path = Path(0,0,0, 10,0,0, 10,10,0, 25,10,8, 10 + tip,-tip,8, 10 + tip,-tip,-8);
            Func<double, TubeGenerator> make = limit => {
                var g = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 32), MiterLimit = limit, NoSharedVertices = false };
                g.Generate();
                return g;
            };
            TubeGenerator narrow = make(1), wide = make(2);
            for (int j = 0; j < 32; ++j)
                Assert.InRange(narrow.vertices[32 + j].Distance(path[1]), 1 - 1e-5, 1 + 1e-5);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(narrow.MakeDMesh()));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(wide.MakeDMesh()));
        }

        [Theory]
        [InlineData(0.999)]
        [InlineData(double.NaN)]
        public void MiterLimit_BelowOne_IsRefused(double limit)
        {
            var gen = new TubeGenerator { Vertices = Path(0,0,0, 1,0,0), MiterLimit = limit };
            Assert.Throws<ArgumentOutOfRangeException>(() => gen.Generate());
        }

        // where corners fall back, the rings still do not depend on where a loop starts, which way it runs, or whether
        // the first point is repeated at the end
        [Fact]
        public void RingsOfAFoldedLoop_DoNotDependOnItsStart()
        {
            var random = new Random(11);
            for (int k = 0; k < 300; ++k) {
                var path = new List<Vector3d>();
                int n = 4 + random.Next(6);
                for (int i = 0; i < n; ++i)
                    path.Add(4 * new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble()));
                TubeGenerator.Ring[] rings = Loop(path);
                var withCopy = new List<Vector3d>(path) { path[0] };
                TubeGenerator.Ring[] copied = Loop(withCopy);
                int shift = 1 + random.Next(n - 1);
                TubeGenerator.Ring[] shifted = Loop(path.Skip(shift).Concat(path.Take(shift)).ToList());
                TubeGenerator.Ring[] reversed = Loop(Enumerable.Reverse(path).ToList());
                for (int i = 0; i <= n; ++i)
                    AssertSameRing(rings[i % n], copied[i], 1);
                for (int i = 0; i < n; ++i) {
                    AssertSameRing(rings[(i + shift) % n], shifted[i], 1);
                    AssertSameRing(rings[n - 1 - i], reversed[i], -1);
                }
            }
        }

        // sides of equal length: their midpoints decide which folded one is handled first
        [Fact]
        public void RingsOfALoopWithEqualSides_DoNotDependOnItsDirection()
        {
            var path = Path(2,2,0, 0,3,0, 0,2,1, 0,1,0);
            TubeGenerator.Ring[] rings = Loop(path), reversed = Loop(Enumerable.Reverse(path).ToList());
            for (int i = 0; i < 4; ++i)
                AssertSameRing(rings[3 - i], reversed[i], -1);
        }

        static TubeGenerator.Ring[] Loop(List<Vector3d> path)
        {
            return new TubeGenerator { Vertices = path, ClosedLoop = true }.make_rings(1.0);
        }

        static void AssertSameRing(TubeGenerator.Ring expected, TubeGenerator.Ring ring, double sign)
        {
            Assert.InRange((expected.Direction - sign * ring.Direction).Length, 0, 1e-9);
            Assert.InRange(ring.Widen - expected.Widen, -1e-9, 1e-9);
        }

        static List<Vector3d> Path(params double[] xyz)
        {
            var path = new List<Vector3d>();
            for (int i = 0; i < xyz.Length; i += 3)
                path.Add(new Vector3d(xyz[i], xyz[i + 1], xyz[i + 2]));
            return path;
        }

        // two corners of 90 degrees in different planes, 1.12 radii apart: the widened rings would cross, the unwidened do not
        [Fact]
        public void ShortSegmentBetweenTwoCorners_IsNotFolded()
        {
            var path = Path(0,0,0, 10,0,0, 10,1.12,0, 10,1.12,10);
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 16), NoSharedVertices = false };
            gen.Generate();
            // both corners keep the halfway ring without the widening
            for (int i = 16; i < 48; ++i)
                Assert.InRange(gen.vertices[i].Distance(path[i / 16]), 1 - 1e-5, 1 + 1e-5);
        }

        // short segments at which a ring would face against its segment
        [Fact]
        public void RingThatWouldFaceBackwards_IsNotUsed()
        {
            var path = Path(0,0,0, 6.7,0.6,0, 7,0.2,0.1, 9.4,3.6,-0.7, 7.7,4.2,-0.5, 5.8,3,-0.7);
            var gen = new TubeGenerator { Vertices = path, Polygon = Polygon2d.MakeCircle(1, 8), Capped = false, NoSharedVertices = false };
            Assert.False(MeshRepairMetrics.HasSelfIntersections(gen.Generate().MakeDMesh()));
        }

        // the tube with every ring across the difference of the neighbors, as before the mitre joints
        static DMesh3 NeighborDifferenceTube(List<Vector3d> path, Polygon2d profile)
        {
            var mesh = new DMesh3();
            Frame3f f = Frame3f.Identity;
            f.AlignAxis(2, (Vector3f)CurveUtils.GetTangent(path, 0));
            int n = profile.VertexCount;
            for (int i = 0; i < path.Count; ++i) {
                f.Origin = (Vector3f)path[i];
                f.AlignAxis(2, (Vector3f)CurveUtils.GetTangent(path, i));
                for (int j = 0; j < n; ++j)
                    mesh.AppendVertex((Vector3d)f.FromPlaneUV((Vector2f)profile[j], 2));
            }
            for (int i = 0; i + 1 < path.Count; ++i)
                for (int k = 0; k < n; ++k) {
                    int a = i * n + k, b = i * n + (k + 1) % n;
                    mesh.AppendTriangle(a, b, b + n);
                    mesh.AppendTriangle(a, b + n, a + n);
                }
            return mesh;
        }

        // true if two parts of the path that are far apart along it come within a diameter of each other
        static bool ComesNearItself(List<Vector3d> path, double diameter)
        {
            for (int i = 0; i + 1 < path.Count; ++i)
                for (int j = i + 2; j + 1 < path.Count; ++j) {
                    double between = 0;
                    for (int k = i + 1; k < j; ++k)
                        between += path[k].Distance(path[k + 1]);
                    if (between < 2 * diameter)
                        continue;
                    var d = new DistSegment3Segment3(new Segment3d(path[i], path[i + 1]), new Segment3d(path[j], path[j + 1]));
                    d.Compute();
                    if (d.DistanceSquared < diameter * diameter)
                        return true;
                }
            return false;
        }

        // no mitre folds a tube that was clean: paths with segments far shorter and longer than the profile, which
        // nowhere come near themselves
        [Fact]
        public void NoPathWhoseTubeWasClean_CrossesItselfNow()
        {
            var random = new Random(5);
            var profile = Polygon2d.MakeCircle(1, 8);
            int tried = 0, wasClean = 0;
            for (int k = 0; k < 4000 && tried < 400; ++k) {
                var path = new List<Vector3d> { Vector3d.Zero };
                double heading = 0;
                for (int i = 0; i < 6; ++i) {
                    heading += (random.NextDouble() - 0.5) * 3;
                    double length = (i % 2 == 0) ? 3 + 6 * random.NextDouble() : 0.1 + 2 * random.NextDouble();
                    path.Add(path[i] + length * new Vector3d(Math.Cos(heading), Math.Sin(heading), 0.2 * random.NextDouble()).Normalized);
                }
                if (ComesNearItself(path, 2.5))
                    continue;
                ++tried;
                if (MeshRepairMetrics.HasSelfIntersections(NeighborDifferenceTube(path, profile)))
                    continue;
                ++wasClean;
                var gen = new TubeGenerator { Vertices = path, Polygon = profile, Capped = false, NoSharedVertices = false };
                Assert.False(MeshRepairMetrics.HasSelfIntersections(gen.Generate().MakeDMesh()), "path " + k);
            }
            Assert.True(wasClean > 50, wasClean + " of " + tried);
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
            var points = new List<Vector3d> { Vector3d.Zero, new Vector3d(10, 0, 0), new Vector3d(10, 4, 3), new Vector3d(5, 9, 1), new Vector3d(0, 0, 10) };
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
                    ClosedLoop = closed, Capped = !closed, NoSharedVertices = false,
                    // the profile starts where the frame says: turned with the path
                    Frame = new Frame3f(Vector3f.Zero, (Vector3f)sim.ApplyDirection(Vector3d.AxisX),
                        (Vector3f)sim.ApplyDirection(Vector3d.AxisY), (Vector3f)sim.ApplyDirection(Vector3d.AxisZ))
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
                    for (int i = 0; i < gen.vertices.Count; ++i)
                        Assert.InRange(gen.vertices[i].Distance(sim.Apply(reference.vertices[i])) / sim.Scale, 0, 1e-4);
                }
            }
        }
    }
}
