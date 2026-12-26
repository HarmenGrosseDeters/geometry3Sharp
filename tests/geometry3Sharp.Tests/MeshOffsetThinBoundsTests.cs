using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3147: on a mesh of long thin triangles that run diagonally, MeshOffset uses bounds of the tree's boxes and triangles in ten more directions
    /// (DMeshAABBTree3.UseDirectionBoundsIfTheyPay). They change the time only: every answer must be that of the tree without them, bit for bit.
    /// </summary>
    public class MeshOffsetThinBoundsTests
    {
        // a rod along a diagonal, its side of long triangles
        static DMesh3 Rod(int slices = 240, double length = 12)
        {
            var gen = new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = (float)length, Slices = slices, NoSharedVertices = false };
            var m = new DMesh3(gen.Generate().MakeDMesh(), true);
            Quaterniond turn = new Quaterniond(new Vector3d(1, 0.2, -0.7).Normalized, 50);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, turn * m.GetVertex(v));
            Assert.True(m.IsClosed());
            return m;
        }
        static DMesh3 Ball() => new DMesh3(new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 10, NoSharedVertices = false }.Generate().MakeDMesh(), true);

        // two rods that touch the ball's box, the second without a turn: ties at edges and corners
        static DMesh3 Mixed()
        {
            DMesh3 m = Rod(60, 12);
            DMesh3 ball = Ball();
            MeshTransforms.Translate(ball, new Vector3d(4, 1, 1));
            MeshEditor.Append(m, ball);
            var straight = new DMesh3(new CappedCylinderGenerator { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 9, Slices = 32, NoSharedVertices = false }.Generate().MakeDMesh(), true);
            MeshTransforms.Translate(straight, new Vector3d(-5, 0, 0));
            MeshEditor.Append(m, straight);
            return m;
        }

        // points on the surface, at vertices and edges (ties), near it, around it, far away
        static List<Vector3d> Points(DMesh3 m, double size)
        {
            var rand = new Random(5);
            var p = new List<Vector3d>();
            int[] tris = m.TriangleIndices().ToArray();
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int i = 0; i < 400; ++i) {
                int t = tris[rand.Next(tris.Length)];
                m.GetTriVertices(t, ref a, ref b, ref c);
                double u = rand.NextDouble(), v = (1 - u) * rand.NextDouble();
                Vector3d x = a + u * (b - a) + v * (c - a), n = m.GetTriNormal(t);
                foreach (double off in new[] { 0, 1e-9, -1e-4, 0.01, -0.02, 0.3 }) p.Add(x + off * size * n);
                p.Add(a); p.Add(0.5 * (a + b)); p.Add(a + 0.1 * size * n);
            }
            Vector3d mid = m.CachedBounds.Center;
            for (int i = 0; i < 200; ++i)
                p.Add(mid + 3 * size * new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, rand.NextDouble() - 0.5));
            p.Add(mid); p.Add(mid + 1000 * size * new Vector3d(1, -2, 3));
            return p;
        }

        static void SameAnswers(DMesh3 m, double size)
        {
            var plain = new DMeshAABBTree3(m, true);
            var bounded = new DMeshAABBTree3(m, true);
            bounded.BuildDirectionBounds();
            Assert.True(bounded.HasDirectionBounds);
            int inside = 0, i = 0;
            foreach (Vector3d p in Points(m, size)) {
                int want = plain.FindNearestTriangle(p, out double wantSqr), got = bounded.FindNearestTriangle(p, out double gotSqr);
                Assert.Equal(BitConverter.DoubleToInt64Bits(wantSqr), BitConverter.DoubleToInt64Bits(gotSqr));
                Assert.Equal(want, got);
                double limit = Math.Sqrt(wantSqr) * ((i++ % 2 == 0) ? 1.0000001 : 0.9999999);
                if (limit > 0) Assert.Equal(plain.FindNearestTriangle(p, limit), bounded.FindNearestTriangle(p, limit));
                bool isIn = plain.IsInside(p);
                Assert.Equal(isIn, bounded.IsInside(p));
                if (isIn) ++inside;
                MeshOffset.signed_distance_bounds(m, plain, p, out double lo0, out double hi0);
                MeshOffset.signed_distance_bounds(m, bounded, p, out double lo1, out double hi1);
                Assert.Equal(BitConverter.DoubleToInt64Bits(lo0), BitConverter.DoubleToInt64Bits(lo1));
                Assert.Equal(BitConverter.DoubleToInt64Bits(hi0), BitConverter.DoubleToInt64Bits(hi1));
            }
            Assert.True(inside > 100);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Answers_AreThoseWithoutTheBounds(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            SameAnswers(Invariance.Transformed(Mixed(), s), s.Scale);
        }

        [Fact]
        public void Answers_AreThoseWithoutTheBounds_OnLongThinTriangles()
        {
            DMesh3 m = Rod();
            SameAnswers(m, 1);
            MeshTransforms.Translate(m, new Vector3d(4e5, 5.6e6, 100));
            SameAnswers(m, 1);
        }

        // the lower bound that the certificate computes for a needle can be below its distance by more than the last digits (until #3898 by up to 1e-3), and it has to count
        // although another triangle is nearer
        [Fact]
        public void CertificateBounds_CountNeedles()
        {
            var rand = new Random(2);
            Vector3d n = new Vector3d(1, 1, 0).Normalized, u = new Vector3d(1, -1, 0).Normalized, w = Vector3d.AxisZ;     // (a plane that the bounds are exact for)
            int below = 0;
            for (int i = 0; i < 3000; ++i) {
                double angle = 2 * Math.PI * rand.NextDouble();
                Vector3d along = Math.Cos(angle) * u + Math.Sin(angle) * w, across = along.Cross(n);
                Vector3d a = 5 * rand.NextDouble() * u, b = a + 174 * along, c = b + 0.02 * across;
                double t = rand.NextDouble();
                Vector3d p = a + t * (b - a) + 0.5 * t * (c - b) + n;
                var m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                double needle = Math.Sqrt(MeshQueries.TriDistanceSqr(m, 0, p)), lower = MeshOffset.triangle_lower(m, 0, p);
                if (!(lower < needle * (1 - 1e-13))) continue;
                Assert.True(lower > needle * (1 - 1e-10));
                ++below;
                Vector3d near = p + 0.5 * (lower + needle) * n;        // a small triangle on the other side, between the needle's distance and its lower bound
                m.AppendTriangle(m.AppendVertex(near), m.AppendVertex(near + 0.1 * u), m.AppendVertex(near + 0.1 * w));
                var plain = new DMeshAABBTree3(m, true);
                var bounded = new DMeshAABBTree3(m, true);
                bounded.BuildDirectionBounds();
                Assert.Equal(1, plain.FindNearestTriangle(p));
                MeshOffset.signed_distance_bounds(m, plain, p, out double lo0, out double hi0);
                MeshOffset.signed_distance_bounds(m, bounded, p, out double lo1, out double hi1);
                Assert.Equal(lower, Math.Min(Math.Abs(lo0), Math.Abs(hi0)));
                Assert.Equal(BitConverter.DoubleToInt64Bits(lo0), BitConverter.DoubleToInt64Bits(lo1));
                Assert.Equal(BitConverter.DoubleToInt64Bits(hi0), BitConverter.DoubleToInt64Bits(hi1));
            }
            Assert.True(below > 10, below.ToString());
        }

        // triangles in a plane x + y + z = 0 and the like, and points in them: a value on its bound in some direction in every question
        [Fact]
        public void Answers_AreThoseWithoutTheBounds_InTheirDirections()
        {
            var m = new DMesh3();
            var corners = new List<int>();
            foreach (Vector3d p in new[] { new Vector3d(3, 0, 0), new Vector3d(-3, 0, 0), new Vector3d(0, 3, 0), new Vector3d(0, -3, 0), new Vector3d(0, 0, 3), new Vector3d(0, 0, -3) })
                corners.Add(m.AppendVertex(p));
            for (int x = 0; x < 2; ++x)
                for (int y = 2; y < 4; ++y)
                    for (int z = 4; z < 6; ++z)
                        if ((x + y + z) % 2 == 0) m.AppendTriangle(corners[x], corners[y], corners[z]);
                        else m.AppendTriangle(corners[x], corners[z], corners[y]);
            Assert.True(m.IsClosed());
            foreach (int e in m.EdgeIndices().ToArray()) Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out _));
            SameAnswers(m, 1);
            MeshTransforms.Translate(m, new Vector3d(412345.1, 5612345.3, 123.7));      // (the values along the directions are rounded)
            SameAnswers(m, 1);
        }

        [Fact]
        public void Switch_IsOnForThinDiagonalTrianglesOnly()
        {
            foreach (double d in new[] { 0.3, -0.2 }) {
                Assert.True(new DMeshAABBTree3(Rod(), true).UseDirectionBoundsIfTheyPay(d));
                var tree = new DMeshAABBTree3(Ball(), true);
                Assert.False(tree.UseDirectionBoundsIfTheyPay(d));
                Assert.False(tree.HasDirectionBounds);
                tree = new DMeshAABBTree3(Rod(240, 100), true);         // (its triangles are thin, but run along none of the directions)
                Assert.False(tree.UseDirectionBoundsIfTheyPay(d));
                Assert.False(tree.HasDirectionBounds);
            }
        }

        [Fact]
        public void Bounds_FollowAChangedMesh()
        {
            DMesh3 m = Rod();
            var tree = new DMeshAABBTree3(m, true);
            Assert.True(tree.UseDirectionBoundsIfTheyPay(0.3));
            MeshTransforms.Translate(m, new Vector3d(0.1, 0, 0));
            Assert.False(tree.UseDirectionBoundsIfTheyPay(0.3));    // (the tree is out of date)
            Assert.False(tree.HasDirectionBounds);
            tree.Build();
            Assert.True(tree.UseDirectionBoundsIfTheyPay(0.3));
            tree.Build();
            Assert.False(tree.HasDirectionBounds);                  // (those of the tree before)
        }

        static MeshOffset Offset(DMesh3 m, double d, bool bounds, bool parallel = true)
        {
            var o = new MeshOffset(m, d) { RelativeCellSize = 0.5, ThinTriangleBounds = bounds, UseParallel = parallel };
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            Assert.True(o.Result.IsClosed());
            return o;
        }
        static void Same(MeshOffset a, MeshOffset b)
        {
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.BandDeviation), BitConverter.DoubleToInt64Bits(b.BandDeviation));
            Assert.Equal(a.UncertifiedTriangles, b.UncertifiedTriangles);
            Assert.Equal(a.BandCertified, b.BandCertified);
            Assert.Equal(a.SurfaceComplete, b.SurfaceComplete);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.MissingBound), BitConverter.DoubleToInt64Bits(b.MissingBound));
            Assert.Equal(a.Result.Vertices(), b.Result.Vertices());
            Assert.Equal(a.Result.Triangles(), b.Result.Triangles());
        }

        [Theory]
        [InlineData(0.3)]
        [InlineData(-0.3)]
        public void Offset_IsTheSameWithAndWithoutTheBounds(double d)
        {
            DMesh3 m = Rod(100, 5);
            MeshOffset with = Offset(m, d, true);
            Assert.True(with.UsedThinTriangleBounds);
            MeshOffset without = Offset(m, d, false);
            Assert.False(without.UsedThinTriangleBounds);
            Same(without, with);
            Same(with, Offset(m, d, true, false));
            Assert.True(with.Compute());
            Same(without, with);
        }
    }
}
