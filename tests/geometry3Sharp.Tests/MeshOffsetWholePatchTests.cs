using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The check for missing surface takes a patch of the offset surface as covered where one triangle of the result is near to all of its corners
    /// (MeshOffset.PatchSearch.covered, #3894), not only where a ball around it is: far less work at a tight tolerance, and still a proof.
    /// </summary>
    public class MeshOffsetWholePatchTests
    {
        const double Ad = 0.1, H = 0.025;

        static DMesh3 Box(double size) => new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.5 * size * Vector3d.One, 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();

        static DMesh3 Turned(DMesh3 m)
        {
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            return m;
        }

        static DMesh3 Offset(DMesh3 m, double d)
        {
            var o = new MeshOffset(new DMesh3(m), d) { RelativeCellSize = 0.25, RefineMissingSurface = false };
            Assert.True(o.Compute());
            return o.Result;
        }

        static MeshOffset.Cover Check(DMesh3 m, DMesh3 result, double d, double tol, bool ballsOnly = false, bool parallel = true, double h = H)
        {
            using (ballsOnly ? new BallsOnly() : null)
                return MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), result, d, h, tol, parallel, () => false);
        }

        // points of the offset of the box [0, size]^3 to the outside: faces, arcs over the edges, eighths of balls over the corners
        static IEnumerable<Vector3d> OutsideOf(double size, int n)
        {
            var rnd = new Random(3);
            for (int i = 0; i < n; ++i) {
                Vector3d p = Vector3d.Zero, dir = Vector3d.Zero;
                int free = i % 3;           // directions along which the point is inside the box's side: 2 (face), 1 (edge), 0 (corner)
                int turn = rnd.Next(3);
                for (int k = 0; k < 3; ++k) {
                    int a = (k + turn) % 3;
                    if (k < free) p[a] = size * rnd.NextDouble();
                    else { bool far = rnd.Next(2) == 0; p[a] = far ? size : 0; dir[a] = (far ? 1 : -1) * (1e-3 + rnd.NextDouble()); }
                }
                yield return p + Ad * dir.Normalized;
            }
        }

        [Fact]
        public void ATinyTolerance_IsProvenOnAFlatOffset_WithFewPatches()
        {
            // (the seams between two triangles of the result still take patches as small as the tolerance: a small box)
            DMesh3 m = Box(0.3), own = Offset(m, -Ad);
            const double Tol = 1e-3 * H;
            MeshOffset.Cover now = Check(m, own, -Ad, Tol), balls = Check(m, own, -Ad, Tol, true);
            Assert.True(balls.Bound > Tol, "the balls alone reach their limit");
            Assert.Equal(Tol, now.Bound);
            Assert.Empty(now.Missing);
            Assert.True(5 * now.Patches < balls.Patches, now.Patches + " patches, before " + balls.Patches);
        }

        // round edges and corners, a tolerance just below and just above the largest distance of the offset surface from the result
        [Fact]
        public void TheTolerance_IsKeptToAFewPercent_OverEdgesAndCorners()
        {
            const double Size = 0.3;
            DMesh3 m = Box(Size), own = Offset(m, Ad);
            var tree = new DMeshAABBTree3(own, true);
            double worst = 0;
            foreach (Vector3d y in OutsideOf(Size, 60000)) worst = Math.Max(worst, Distance(tree, y));
            Assert.InRange(worst, 1e-3 * H, 0.4 * H);
            MeshOffset.Cover below = Check(m, own, Ad, 0.97 * worst), above = Check(m, own, Ad, 1.1 * worst);
            Assert.True(below.Bound >= worst, below.Bound + " below " + worst);
            Assert.Equal(1.1 * worst, above.Bound);
        }

        static double Distance(DMeshAABBTree3 tree, Vector3d p) { double sq; tree.FindNearestTriangle(p, out sq); return Math.Sqrt(sq); }

        // faults planted in the middle of flat parts, narrower than a patch: a dent, and a triangle left out
        [Theory]
        [InlineData(0.05)] [InlineData(0.2)] [InlineData(0.4)]
        public void AFaultInTheResult_IsSeen(double tolCells)
        {
            const double Size = 0.3;
            double tol = tolCells * H;
            DMesh3 m = Box(Size), own = Offset(m, Ad);
            double z = Size + Ad;
            Vector3d middle = new Vector3d(0.5 * Size, 0.5 * Size, z);
            int v = own.VertexIndices().OrderBy(i => own.GetVertex(i).DistanceSquared(middle)).First();
            Vector3d at = own.GetVertex(v);
            Assert.True(Math.Abs(at.z - z) < 1e-9);
            var dent = new DMesh3(own);
            dent.SetVertex(v, at - new Vector3d(0, 0, 0.5 * H + 2 * tol));
            var hole = new DMesh3(own);
            foreach (int t in hole.VtxTrianglesItr(v).ToArray()) hole.RemoveTriangle(t, false, false);
            foreach (DMesh3 result in new[] { dent, hole }) {
                double off = Distance(new DMeshAABBTree3(result, true), at);
                Assert.True(off > tol);
                MeshOffset.Cover now = Check(m, result, Ad, tol);
                Assert.True(now.Bound >= off, now.Bound + " below " + off);
                Assert.Contains(now.Missing, y => y.Distance(at) < H);
            }
        }

        // one corner of the patch out of reach is enough: the result may end there
        [Fact]
        public void EveryCornerOfAPatch_IsAsked()
        {
            var one = new DMesh3();
            one.AppendVertex(new Vector3d(-9, -9, 0)); one.AppendVertex(new Vector3d(9, -9, 0)); one.AppendVertex(new Vector3d(0, 9, 0));
            one.AppendTriangle(0, 1, 2);
            var dir = new Vector3d[4];
            for (int i = 0; i < 4; ++i) dir[i] = Vector3d.AxisZ;
            for (int far = -1; far < 4; ++far) {
                var under = new Vector3d[4];
                for (int i = 0; i < 4; ++i) under[i] = new Vector3d(i & 1, i >> 1, i == far ? -0.8 : -1);
                Assert.Equal(far < 0, MeshOffset.hull_near(one, 0, under, dir, 1, 0.02, 0.1));
                Assert.True(MeshOffset.hull_near(one, 0, under, dir, 1, 0.02, 0.25));
            }
        }

        [Fact]
        public void SerialAndScaled_GiveTheSame_AndTheDefaultToleranceIsUnchanged()
        {
            DMesh3 m = Turned(Box(0.3)), own = Offset(m, Ad);
            MeshOffset.Cover now = Check(m, own, Ad, 0.1 * H), serial = Check(m, own, Ad, 0.1 * H, false, false);
            AssertSame(now, serial, 1);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact))
                AssertSame(now, Check(Invariance.Transformed(m, s), Invariance.Transformed(own, s), s.Scale * Ad, s.Scale * 0.1 * H, h: s.Scale * H), s.Scale);
            foreach (Similarity s in Similarity.All()) {
                MeshOffset.Cover there = Check(Invariance.Transformed(m, s), Invariance.Transformed(own, s), s.Scale * Ad, s.Scale * 0.4 * H, h: s.Scale * H);
                Assert.InRange(there.Bound / s.Scale, 0.4 * H * (1 - 1e-9), 0.4 * H * (1 + 1e-9));
            }
            AssertSame(Check(m, own, Ad, 0.5 * H, true), Check(m, own, Ad, 0.5 * H), 1);
        }

        static void AssertSame(MeshOffset.Cover a, MeshOffset.Cover b, double scale)
        {
            Assert.Equal(a.Patches, b.Patches);
            Assert.Equal(a.Bound, b.Bound / scale, 12);
            Assert.Equal(a.Missing.Count, b.Missing.Count);
            Assert.Equal(a.Open.Count, b.Open.Count);
        }
    }
}
