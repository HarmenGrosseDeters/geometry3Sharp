using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshQueries, point-triangle and triangle-triangle queries on needles, flat triangles and meshes with gaps (#3898, package 12) </summary>
    public class MeshQueriesDegenerateTests
    {
        // one triangle, corner normals X, Y, Z
        static DMesh3 Triangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3(true);
            m.AppendVertex(new NewVertexInfo(a, new Vector3f(1, 0, 0)));
            m.AppendVertex(new NewVertexInfo(b, new Vector3f(0, 1, 0)));
            m.AppendVertex(new NewVertexInfo(c, new Vector3f(0, 0, 1)));
            m.AppendTriangle(0, 1, 2);
            return m;
        }

        static void Near(Vector3d expected, Vector3d actual, double tolerance)
        {
            Assert.True((expected - actual).Length < tolerance, "expected " + expected + ", got " + actual);
        }

        // ---- EdgeLengthStats ----

        static double Length(DMesh3 m, int eid)
        {
            Index2i v = m.GetEdgeV(eid);
            return (m.GetVertex(v.a) - m.GetVertex(v.b)).Length;
        }

        [Theory]
        [InlineData(0)]
        [InlineData(10)]
        public void EdgeLengthStats_WithoutEdges_AreZero(int samples)
        {
            DMesh3 emptied = Triangle(Vector3d.Zero, new Vector3d(3, 0, 0), new Vector3d(0, 4, 0));
            emptied.RemoveTriangle(0);
            Assert.True(emptied.MaxEdgeID > 0);
            foreach (DMesh3 m in new[] { emptied, new DMesh3() }) {
                MeshQueries.EdgeLengthStats(m, out double min, out double max, out double avg, samples);
                Assert.Equal((0.0, 0.0, 0.0), (min, max, avg));
            }
        }

        [Fact]
        public void EdgeLengthStats_SamplesThatAllFallIntoGaps()
        {
            foreach (int keep in new[] { 5000, 17, 6900 }) {
                DMesh3 m = new GriddedRectGenerator() { Width = 1, Height = 2, EdgeVertices = 60 }.Generate().MakeDMesh();
                foreach (int t in m.TriangleIndices().ToArray())
                    if (t != keep) m.RemoveTriangle(t);
                double[] lengths = m.EdgeIndices().Select(e => Length(m, e)).ToArray();
                Assert.Equal(3, lengths.Length);
                MeshQueries.EdgeLengthStats(m, out double min, out double max, out double avg, 5);
                Assert.Equal(lengths.Min(), min, 12);
                Assert.Equal(lengths.Max(), max, 12);
                Assert.Equal(lengths.Average(), avg, 12);
            }
        }

        [Fact]
        public void EdgeLengthStatsFromEdges_OfNoEdges_AreZero()
        {
            DMesh3 m = Triangle(Vector3d.Zero, new Vector3d(3, 0, 0), new Vector3d(0, 4, 0));
            foreach (int[] edges in new[] { new int[0], new[] { 77, -1 } }) {
                MeshQueries.EdgeLengthStatsFromEdges(m, edges, out double min, out double max, out double avg);
                Assert.Equal((0.0, 0.0, 0.0), (min, max, avg));
            }
            MeshQueries.EdgeLengthStatsFromEdges(m, m.EdgeIndices(), out double lo, out double hi, out double mean);
            Assert.Equal((3.0, 5.0, 4.0), (lo, hi, mean));
        }

        // ---- frames ----

        [Theory]
        [InlineData(0.0)]
        [InlineData(1e-9)]
        [InlineData(1e-8)]
        [InlineData(1e-6)]
        public void NearestPointFrames_OnFlatAndNeedleTriangles(double h)
        {
            // corner normals X, Y at the ends of the long edge: at 0.3 along it the normal is 0.7 X + 0.3 Y
            DMesh3 m = Triangle(Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0.5, h, 0));
            var tree = new DMeshAABBTree3(m, true);
            var query = new Vector3d(0.3, -0.5, 1);
            Vector3d normal = new Vector3d(0.7, 0.3, 0).Normalized;
            Frame3d d = MeshQueries.NearestPointFrameD(m, tree, query);
            Near(new Vector3d(0.3, 0, 0), d.Origin, 1e-12);
            Near(normal, d.Z, 1e-9);
            Frame3f f = MeshQueries.NearestPointFrame(m, tree, query);
            Near(new Vector3d(0.3, 0, 0), (Vector3d)f.Origin, 1e-6);
            Near(normal, (Vector3d)f.Z, 1e-5);
        }

        [Fact]
        public void RayHitPointFrames_OnANeedle()
        {
            const double h = 1e-7;
            DMesh3 m = Triangle(Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, h, 0));
            var tree = new DMeshAABBTree3(m, true);
            var hit = new Vector3d(0.5, 0.25 * h, 0);           // half way: 0.5 V0 + 0.25 V1 + 0.25 V2
            Vector3d normal = new Vector3d(0.5, 0.25, 0.25).Normalized;
            Assert.True(MeshQueries.RayHitPointFrameD(m, tree, new Ray3d(hit + Vector3d.AxisZ, -Vector3d.AxisZ), out Frame3d d));
            Near(hit, d.Origin, 1e-12);
            Near(normal, d.Z, 1e-6);
            Assert.True(MeshQueries.RayHitPointFrame(m, tree, new Ray3d(hit + Vector3d.AxisZ, -Vector3d.AxisZ), out Frame3f f));
            Near(hit, (Vector3d)f.Origin, 1e-6);
            Near(normal, (Vector3d)f.Z, 1e-5);
        }

        [Fact]
        public void Frames_ForcedFaceNormal()
        {
            DMesh3 m = Triangle(Vector3d.Zero, new Vector3d(4, 0, 0), new Vector3d(0, 4, 0));
            var tree = new DMeshAABBTree3(m, true);
            var p = new Vector3d(1, 2, 0);
            Vector3d interpolated = new Vector3d(1, 1, 2).Normalized;
            var ray = new Ray3d(p + 3 * Vector3d.AxisZ, -Vector3d.AxisZ);
            Near(interpolated, MeshQueries.NearestPointFrameD(m, tree, ray.Origin).Z, 1e-9);
            Near(Vector3d.AxisZ, MeshQueries.NearestPointFrameD(m, tree, ray.Origin, true).Z, 1e-9);
            Assert.True(MeshQueries.RayHitPointFrameD(m, tree, ray, out Frame3d hit));
            Near(interpolated, hit.Z, 1e-9);
            Assert.True(MeshQueries.RayHitPointFrameD(m, tree, ray, out hit, true));
            Near(Vector3d.AxisZ, hit.Z, 1e-9);
        }

        [Fact]
        public void BaryCoords_ExceptionNamesTheMethod()
        {
            DMesh3 m = Triangle(Vector3d.Zero, new Vector3d(4, 0, 0), new Vector3d(0, 4, 0));
            Assert.Contains("BaryCoords", Assert.Throws<Exception>(() => MeshQueries.BaryCoords(m, 7, Vector3d.Zero)).Message);
        }

        // ---- distance to a needle ----

        // V0, V1 = V0 + (1, 0), V2 = V0 + (1, width) in a turned plane, and points above and beside it. The nearest point is known: the foot
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ClosestPointOnANeedle_IsTheFoot(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rand = new Random(2);
            var plane = new Frame3d(Vector3d.Zero, new Vector3d(1, 2, 3).Normalized);
            foreach (double width in new[] { 2e-7, 1.5e-6, 5e-6, 1e-5, 2.5e-5, 4e-5, 1e-3, 0.5 }) {
                // the error of a rounded determinant (2^-53 / width^2) or half the width (the nearest edge), whichever is smaller; and the rounding of the corners
                double allowed = 1e-14 + Math.Min(0.5 * width, 2e-15 / (width * width)) + 16 * s.Resolution(1) / Math.Min(1, width);
                for (int i = 0; i < 200; ++i) {
                    double x = 0.1 + 0.8 * rand.NextDouble();
                    var foot = plane.FromFrameP(new Vector3d(x, width * x * rand.NextDouble(), 0));
                    Vector3d p = foot + plane.Z;
                    var t = new Triangle3d(s.Apply(Vector3d.Zero), s.Apply(plane.FromFrameP(new Vector3d(1, 0, 0))), s.Apply(plane.FromFrameP(new Vector3d(1, width, 0))));
                    int first = i % 3;
                    t = new Triangle3d(t[first], t[(first + 1) % 3], t[(first + 2) % 3]);
                    DistPoint3Triangle3 q = new DistPoint3Triangle3(s.Apply(p), t).Compute();
                    double off = (s.Inverse(q.TriangleClosest) - foot).Length;
                    Assert.True(off <= allowed, "width " + width + ": off by " + off + ", allowed " + allowed);
                    Vector3d bary = q.TriangleBaryCoords;
                    Assert.Equal(1.0, bary.x + bary.y + bary.z, 12);
                    Near(s.Inverse(q.TriangleClosest), s.Inverse(bary.x * t.V0 + bary.y * t.V1 + bary.z * t.V2), 1e-12 + 16 * s.Resolution(1));
                    // the two other ways to the distance give the same number
                    var m = new DMesh3();
                    m.AppendTriangle(m.AppendVertex(t.V0), m.AppendVertex(t.V1), m.AppendVertex(t.V2));
                    double d2 = MeshQueries.TriDistanceSqr(m, 0, s.Apply(p));
                    Assert.True(Math.Abs(d2 - q.DistanceSquared) <= 1e-12 * d2, d2 + " and " + q.DistanceSquared);
                }
            }
        }

        // ---- IntrTriangle3Triangle3: cached results ----

        static readonly Triangle3d Flat = new Triangle3d(Vector3d.Zero, new Vector3d(4, 0, 0), new Vector3d(0, 4, 0));

        [Fact]
        public void Find_AfterReportCoplanarIntersectionChanges()
        {
            var q = new IntrTriangle3Triangle3(Flat, new Triangle3d(new Vector3d(1, 1, 0), new Vector3d(5, 1, 0), new Vector3d(1, 5, 0)));
            for (int i = 0; i < 2; ++i) {
                q.ReportCoplanarIntersection = false;
                Assert.False(q.Find());
                Assert.Equal(IntersectionType.Empty, q.Type);
                Assert.Equal(0, q.Quantity);
                q.ReportCoplanarIntersection = true;
                Assert.True(q.Find());
                Assert.Equal(IntersectionType.Polygon, q.Type);
                Assert.True(q.Quantity >= 3);
            }
        }

        [Fact]
        public void Find_AfterTest_KeepsTheTypeOfTheContact()
        {
            var crossing = new Triangle3d(new Vector3d(1, 1, -1), new Vector3d(2, 1, -1), new Vector3d(1.5, 1, 2));
            var q = new IntrTriangle3Triangle3(Flat, crossing);
            Assert.True(q.Find());
            Assert.Equal(IntersectionType.Segment, q.Type);
            Vector3dTuple3 points = q.Points;
            Assert.True(q.Test());
            Assert.Equal(IntersectionType.Unknown, q.Type);     // (as documented: Test() does not know the contact)
            Assert.True(q.Find());
            Assert.Equal(IntersectionType.Segment, q.Type);
            Assert.Equal(2, q.Quantity);
            Assert.Equal(points.V0, q.Points.V0);
            Assert.Equal(points.V1, q.Points.V1);
            // another triangle: computed again
            q.Triangle1 = new Triangle3d(new Vector3d(1, 1, 1), new Vector3d(2, 1, 1), new Vector3d(1.5, 1, 2));
            Assert.False(q.Find());
            Assert.Equal(IntersectionType.Empty, q.Type);
        }
    }
}
