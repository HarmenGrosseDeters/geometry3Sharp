using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// NestingVotes: how many of a few points per part lie inside another part, counted in one pass over that part's triangles. Judged against the exact
    /// winding number of each part, and the parts to turn against a body of which every small part's place is known.
    /// </summary>
    public class NestingVotesTests
    {
        static DMesh3 Box(Vector3d c, double h)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 Ball(double r, int n)
        {
            return new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = n }.Generate().MakeDMesh();
        }

        // the parts of the mesh with their boxes, points and the parts whose boxes contain each
        sealed class Parts
        {
            public readonly DMesh3 Mesh;
            public readonly List<int[]> Closed;
            public readonly List<AxisAlignedBox3d> Boxes;
            public readonly List<int>[] Containers;
            public readonly List<Vector3d>[] Points;

            public Parts(DMesh3 mesh, Func<int, AxisAlignedBox3d, List<Vector3d>> points)
            {
                Mesh = mesh;
                var find = new MeshConnectedComponents(mesh);
                find.FindConnectedT();
                Closed = find.Components.Select(c => c.Indices).ToList();
                Boxes = Closed.Select(c => {
                    var box = AxisAlignedBox3d.Empty;
                    foreach (int t in c) box.Contain(mesh.GetTriBounds(t));
                    return box;
                }).ToList();
                Containers = MeshPostRepairCleanup.enclosing_boxes(Boxes);
                Points = Boxes.Select((b, i) => points(i, b)).ToArray();
            }

            public NestingVotes Votes() { return new NestingVotes(Mesh, Closed, Containers, i => Points[i]); }

            public List<int> All()
            {
                NestingVotes votes = Votes();
                return Enumerable.Range(0, Closed.Count).SelectMany(i => Containers[i].Select(j => votes.Of(i, j))).ToList();
            }

            public List<int> Expected()
            {
                var trees = Closed.Select(c => new DMeshAABBTree3(new DSubmesh3(Mesh, c).SubMesh, true)).ToList();
                return Enumerable.Range(0, Closed.Count).SelectMany(i => Containers[i].Select(j => Points[i].Count(p => Math.Abs(trees[j].WindingNumber(p)) > 0.5))).ToList();
            }
        }

        // a ball with a hollow space and boxes at random places in its box: in the wall, in the hollow space, outside the ball
        static DMesh3 Scene(int seed)
        {
            var r = new Random(seed);
            DMesh3 m = Ball(10, 24);
            DMesh3 hollow = Ball(6, 12);
            hollow.ReverseOrientation(false);
            MeshEditor.Append(m, hollow);
            for (int k = 0; k < 40; ++k) {
                DMesh3 b = Box(new Vector3d(18 * r.NextDouble() - 9, 18 * r.NextDouble() - 9, 18 * r.NextDouble() - 9), 0.05 + 0.4 * r.NextDouble());
                if (r.Next(2) == 0)
                    b.ReverseOrientation(false);
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static List<Vector3d> SomeIn(int seed, AxisAlignedBox3d b, int n = 9)
        {
            var r = new Random(seed);
            return Enumerable.Range(0, n).Select(_ => b.Min + new Vector3d(r.NextDouble() * b.Width, r.NextDouble() * b.Height, r.NextDouble() * b.Depth)).ToList();
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Counts_AreThoseOfTheWindingNumber_InEveryFrame(string name)
        {
            for (int seed = 0; seed < 4; ++seed) {
                var parts = new Parts(Invariance.Transformed(Scene(seed), Similarity.ByName(name)), (i, b) => SomeIn(i, b));
                List<int> votes = parts.All();
                Assert.DoesNotContain(NestingVotes.Unknown, votes);
                Assert.Equal(parts.Expected(), votes);
                Assert.Contains(0, votes);
                Assert.Contains(9, votes);
                Assert.Contains(votes, v => v > 0 && v < 9);       // (a box in the wall of the ball)
            }
        }

        [Fact]
        public void Counts_AreRight_WhereRaysMeetEdgesAndCorners()
        {
            // points at the heights of the corners of a grid of boxes: every ray in +x runs through edges, corners and along faces
            DMesh3 m = Box(Vector3d.Zero, 10);
            MeshEditor.Append(m, Box(new Vector3d(5, 0, 0), 2));
            MeshEditor.Append(m, Box(Vector3d.Zero, 9));
            MeshEditor.Append(m, Box(new Vector3d(-5, 0, 0), 2));
            var parts = new Parts(m, (i, b) => new List<Vector3d> {
                new Vector3d(-5, 2, 2), new Vector3d(-5, -2, 2), new Vector3d(-5, 0, 0), new Vector3d(-5, 2, 0), new Vector3d(-8, 2, -2), new Vector3d(-9.5, 9, 9), new Vector3d(-9.5, 0, 0) });
            List<int> votes = parts.All();
            Assert.DoesNotContain(NestingVotes.Unknown, votes);
            Assert.Equal(parts.Expected(), votes);
        }

        [Fact]
        public void Counts_AreRight_AtTheHeightsOfTheCorners()
        {
            // for every corner of a ball a point in it at the same height and one beside it: the triangles above it begin exactly at the height of the ray
            DMesh3 m = Ball(10, 12);
            List<Vector3d> corners = m.Vertices().Where((v, i) => i % 5 == 0 && Math.Abs(v.z) < 9).ToList();     // (with all of them the count gives up: too many points per triangle)
            MeshEditor.Append(m, Box(Vector3d.Zero, 1));
            var parts = new Parts(m, (i, b) => corners.SelectMany(v => new[] { new Vector3d(0.9 * v.x, 0.9 * v.y, v.z), new Vector3d(-11, v.y, v.z) }).ToList());
            NestingVotes votes = parts.Votes();
            int box = parts.Closed.FindIndex(c => c.Length == 12);
            Assert.Equal(corners.Count, votes.Of(box, 1 - box));
            Assert.Equal(parts.Expected(), parts.All());
        }

        [Fact]
        public void APointOnTheTopCorner_IsUnknown()
        {
            // (each triangle there ends exactly at the height of the point)
            foreach (Vector3d corner in new[] { new Vector3d(10, 10, 10), new Vector3d(-10, -10, -10), new Vector3d(10, -10, 10), new Vector3d(0, 0, 10) }) {
                DMesh3 m = Box(Vector3d.Zero, 10);
                MeshEditor.Append(m, Box(Vector3d.Zero, 1));
                Assert.Equal(new[] { NestingVotes.Unknown }, new Parts(m, (i, b) => new List<Vector3d> { corner }).All());
            }
        }

        [Fact]
        public void APointOnTheOtherPart_IsUnknown_ForThatPartOnly()
        {
            DMesh3 m = Box(Vector3d.Zero, 10);
            MeshEditor.Append(m, Box(new Vector3d(9, 0, 0), 1));       // (touches the wall at x = 10)
            MeshEditor.Append(m, Box(new Vector3d(-5, 0, 0), 1));
            var parts = new Parts(m, (i, b) => new List<Vector3d> { b.Center, new Vector3d(b.Max.x, b.Center.y, b.Center.z) });
            int touching = parts.Boxes.FindIndex(b => b.Center.x == 9), free = parts.Boxes.FindIndex(b => b.Center.x == -5), body = parts.Boxes.FindIndex(b => b.Width == 20);
            NestingVotes votes = parts.Votes();
            Assert.Equal(NestingVotes.Unknown, votes.Of(touching, body));
            Assert.Equal(2, votes.Of(free, body));
        }

        [Fact]
        public void APartWhoseTrianglesDisagree_IsUnknown()
        {
            // without open edges, but no whole winding number: the answer would depend on the direction of the ray (real model 51323)
            foreach (int turned in new[] { 0, 700, 1500, Ball(10, 16).MaxTriangleID - 1 }) {
                DMesh3 m = Ball(10, 16);
                m.ReverseTriOrientation(turned);
                MeshEditor.Append(m, Box(Vector3d.Zero, 1));
                Assert.Equal(new[] { NestingVotes.Unknown }, new Parts(m, (i, b) => SomeIn(i, b)).All());
            }
        }

        [Fact]
        public void NumbersThatAreNotFinite_AreUnknown()
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                DMesh3 m = Box(Vector3d.Zero, 10);
                MeshEditor.Append(m, Box(Vector3d.Zero, 1));
                Assert.Equal(new[] { NestingVotes.Unknown }, new Parts(m, (i, b) => new List<Vector3d> { b.Center, new Vector3d(bad, 0, 0) }).All());
            }
            DMesh3 far = Box(Vector3d.Zero, 10);
            far.SetVertex(far.GetTriangle(0).a, new Vector3d(double.PositiveInfinity, 20, 20));
            MeshEditor.Append(far, Box(Vector3d.Zero, 1));
            Assert.Equal(new[] { NestingVotes.Unknown }, new Parts(far, (i, b) => new List<Vector3d> { b.Center }).All());
        }

        // at each corner of the large box: the bounds of a triangle leave out a NaN that is not in its first corner
        [Fact]
        public void ACornerThatIsNotFinite_DoesNotThrow()
        {
            DMesh3 box = Box(Vector3d.Zero, 10);
            foreach (int v in box.VertexIndices())
                foreach (Vector3d bad in new[] { new Vector3d(double.NaN, double.NaN, double.NaN), new Vector3d(double.NaN, 5, 5), new Vector3d(5, 5, double.NaN) }) {
                    DMesh3 m = new DMesh3(box);
                    m.SetVertex(v, bad);
                    MeshEditor.Append(m, Box(Vector3d.Zero, 1));
                    MeshPostRepairCleanup.FindInvertedComponents(m);
                    WindingContouring.OrientedCopy(m);
                }
        }

        // every order of the triangles and of the corners in them: each side of a triangle can be the one that shows it
        [Fact]
        public void OneTurnedTriangle_IsSeenInEveryOrder()
        {
            Vector3d[] corners = { new Vector3d(-20, -20, -20), new Vector3d(60, -20, -20), new Vector3d(-20, 60, -20), new Vector3d(-20, -20, 60) };
            Index3i[] tris = { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(0, 3, 2) };
            foreach (bool turn in new[] { false, true })
                for (int code = 0; code < 256 * 81; ++code) {
                    int[] order = { code & 3, (code >> 2) & 3, (code >> 4) & 3, (code >> 6) & 3 };
                    if (order.Distinct().Count() < 4) continue;
                    var m = new DMesh3(false, false, false, false);
                    foreach (Vector3d p in corners) m.AppendVertex(p);
                    int first = code / 256;
                    foreach (int t in order) {
                        Index3i tv = tris[t];
                        int k = first % 3;
                        first /= 3;
                        if (turn && t == 0) tv = new Index3i(tv.b, tv.a, tv.c);
                        m.AppendTriangle(tv[k], tv[(k + 1) % 3], tv[(k + 2) % 3]);
                    }
                    MeshEditor.Append(m, Box(Vector3d.Zero, 1));
                    Assert.Equal(new[] { turn ? NestingVotes.Unknown : 1 }, new Parts(m, (i, b) => new List<Vector3d> { b.Center }).All());
                }
        }

        [Fact]
        public void ManyPointsAndLongTriangles_UseTreeFallback_AndMatchExactWinding()
        {
            // 100 boxes with 9 points each at the height of every triangle of a box: the 1D z-scan hits its test cap and switches to the AABB ray tree
            DMesh3 m = Box(Vector3d.Zero, 10);
            for (int k = 0; k < 100; ++k)
                MeshEditor.Append(m, Box(new Vector3d(-9 + 0.18 * k, 0, 0), 0.05));
            var parts = new Parts(m, (i, b) => SomeIn(i, b));
            NestingVotes nv = parts.Votes();
            List<int> votes = Enumerable.Range(0, parts.Closed.Count).SelectMany(i => parts.Containers[i].Select(j => nv.Of(i, j))).ToList();
            Assert.Equal(100, votes.Count);
            Assert.True(nv.TreeFallbacks > 0);
            Assert.DoesNotContain(NestingVotes.Unknown, votes);
            Assert.Equal(parts.Expected(), votes);

            // When all 100 small parts sit inside a non-convex container's bounding box but outside its solid, no container FWN tree is built
            DMesh3 l = LShape(Vector3d.Zero, 10);
            for (int k = 0; k < 100; ++k)
                MeshEditor.Append(l, Box(new Vector3d(1.0 + 0.07 * k, 4.0, -4.0 + 0.08 * k), 0.05));
            MeshPostRepairCleanup.ContainerTreesBuilt = 0;
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(l, null));
            Assert.Equal(0, MeshPostRepairCleanup.ContainerTreesBuilt);
        }

        static DMesh3 LShape(Vector3d c, double s, bool flip = false)
        {
            Vector2d[] poly = {
                new Vector2d(-s, -s), new Vector2d(s, -s), new Vector2d(s, -0.3 * s),
                new Vector2d(-0.3 * s, -0.3 * s), new Vector2d(-0.3 * s, s), new Vector2d(-s, s)
            };
            var m = new DMesh3(false, false, false, false);
            for (int i = 0; i < 6; ++i) m.AppendVertex(c + new Vector3d(poly[i].x, poly[i].y, -s));
            for (int i = 0; i < 6; ++i) m.AppendVertex(c + new Vector3d(poly[i].x, poly[i].y, s));
            for (int i = 0; i < 6; ++i) {
                int j = (i + 1) % 6;
                m.AppendTriangle(i, j, 6 + j);
                m.AppendTriangle(i, 6 + j, 6 + i);
            }
            int[,] tris = { { 0, 1, 2 }, { 0, 2, 3 }, { 0, 3, 5 }, { 3, 4, 5 } };
            for (int k = 0; k < 4; ++k) {
                int a = tris[k, 0], b = tris[k, 1], d = tris[k, 2];
                m.AppendTriangle(a, d, b);
                m.AppendTriangle(6 + a, 6 + b, 6 + d);
            }
            if (flip) m.ReverseOrientation(false);
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TreeFallback_MatchesWindingAndOrientation_InEveryFrame(string name)
        {
            // Non-convex container + 3-deep nested shells + inside-out parts + rays hitting exact corner/edge heights (past 64-tri limit)
            DMesh3 m = LShape(Vector3d.Zero, 10);
            DMesh3 inner1 = Box(new Vector3d(-6.5, -6.5, 0), 2.5);
            inner1.ReverseOrientation(false);
            MeshEditor.Append(m, inner1);
            MeshEditor.Append(m, Box(new Vector3d(-6.5, -6.5, 0), 1.5));
            DMesh3 inner3 = Box(new Vector3d(-6.5, -6.5, 0), 0.7);
            inner3.ReverseOrientation(false);
            MeshEditor.Append(m, inner3);
            for (int k = 0; k < 95; ++k) {
                double y = (k % 5 == 0) ? 0.0 : (k % 2 == 0 ? 4.0 : -6.5);
                double z = (k % 7 == 0) ? 0.0 : (-7.0 + 0.14 * k);
                double x = (y > 0) ? (1.0 + 0.07 * k) : (-9.0 + 0.04 * (k % 20));
                DMesh3 p = Box(new Vector3d(x, y, z), 0.05);
                if (k % 3 == 0) p.ReverseOrientation(false);
                MeshEditor.Append(m, p);
            }
            DMesh3 t = Invariance.Transformed(m, Similarity.ByName(name));
            var parts = new Parts(t, (i, b) => SomeIn(i, b));
            NestingVotes nv = parts.Votes();
            List<int> votes = Enumerable.Range(0, parts.Closed.Count).SelectMany(i => parts.Containers[i].Select(j => nv.Of(i, j))).ToList();
            Assert.True(nv.TreeFallbacks > 0);
            Assert.DoesNotContain(NestingVotes.Unknown, votes);
            Assert.Equal(parts.Expected(), votes);

            List<int[]> flips = MeshPostRepairCleanup.OrientationFlips(t, null);
            Assert.NotEmpty(flips);
            Assert.True(MeshPostRepairCleanup.HasOrientationFlips(t));
            Assert.Equal("inside-out components", MeshRobustRepair.NotCleanReason(t, false));
        }

        [Fact]
        public void TreeFallback_ParallelEqualsSerial_AndHonorsCancel()
        {
            DMesh3 m = LShape(Vector3d.Zero, 10);
            var r = new Random(42);
            for (int k = 0; k < 110; ++k) {
                DMesh3 p = Box(new Vector3d((r.NextDouble() * 1.6 - 0.8) * 10, (r.NextDouble() * 1.6 - 0.8) * 10, (r.NextDouble() * 1.6 - 0.8) * 10), 0.08);
                if (k % 4 == 0) p.ReverseOrientation(false);
                MeshEditor.Append(m, p);
            }
            var parts = new Parts(m, (i, b) => SomeIn(i, b));
            NestingVotes parNv = parts.Votes();
            List<int> parVotes = Enumerable.Range(0, parts.Closed.Count).SelectMany(i => parts.Containers[i].Select(j => parNv.Of(i, j))).ToList();
            Assert.True(parNv.TreeFallbacks > 0);
            List<int> parFlips = MeshPostRepairCleanup.OrientationFlips(m, null).Select(c => c.Min()).OrderBy(x => x).ToList();

            foreach (int order in new[] { 0, -1, 7 }) {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = order;
                try {
                    NestingVotes serNv = parts.Votes();
                    List<int> serVotes = Enumerable.Range(0, parts.Closed.Count).SelectMany(i => parts.Containers[i].Select(j => serNv.Of(i, j))).ToList();
                    Assert.Equal(parVotes, serVotes);
                    List<int> serFlips = MeshPostRepairCleanup.OrientationFlips(m, null).Select(c => c.Min()).OrderBy(x => x).ToList();
                    Assert.Equal(parFlips, serFlips);
                } finally {
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.SerialOnThisThread = false;
                }
            }

            // Cancellation before and mid-way during NestingVotes / NotCleanReasonCancellable
            int calls = 0;
            Assert.Equal("cancelled", MeshRobustRepair.NotCleanReasonCancellable(m, false, () => true));
            Assert.Equal("cancelled", MeshRobustRepair.NotCleanReasonCancellable(m, false, () => ++calls >= 2));
            var cancelNv = new NestingVotes(parts.Mesh, parts.Closed, parts.Containers, i => parts.Points[i], () => true);
            int container = Enumerable.Range(0, parts.Closed.Count).First(j => parts.Containers.Any(c => c.Contains(j)));
            int child = Enumerable.Range(0, parts.Closed.Count).First(i => parts.Containers[i].Contains(container));
            Assert.Equal(NestingVotes.Unknown, cancelNv.Of(child, container));
        }

        [Fact]
        public void HasOrientationFlips_StopsAtFirstFlip_WithoutBuildingLaterContainerTrees()
        {
            // Component 0 is inside-out; component 1 is a container enclosing 100 small boxes inside its solid.
            // HasOrientationFlips stops at component 0 and builds 0 container trees, whereas full OrientationFlips builds 1.
            DMesh3 m = Box(new Vector3d(100, 0, 0), 1);
            m.ReverseOrientation(false);
            MeshEditor.Append(m, Box(Vector3d.Zero, 10));
            for (int k = 0; k < 100; ++k)
                MeshEditor.Append(m, Box(new Vector3d(-9 + 0.18 * k, 0, 0), 0.05));
            MeshPostRepairCleanup.ContainerTreesBuilt = 0;
            Assert.Equal("inside-out components", MeshRobustRepair.NotCleanReason(m, false));
            Assert.Equal(0, MeshPostRepairCleanup.ContainerTreesBuilt);

            MeshPostRepairCleanup.ContainerTreesBuilt = 0;
            Assert.Single(MeshPostRepairCleanup.OrientationFlips(m, null));
            Assert.Equal(1, MeshPostRepairCleanup.ContainerTreesBuilt);
        }

        [Fact]
        public void SeveralBlocks_AndASerialRun_GiveTheSameCounts()
        {
            // more triangles than one block of the parallel loop
            DMesh3 m = Ball(10, 80);
            Assert.True(m.TriangleCount > 2 * 16384);
            for (int k = 0; k < 9; ++k)
                MeshEditor.Append(m, Box(new Vector3d(-8 + 2 * k, 1, 2), 0.3));
            // (their rays leave the ball through each of its six sides, so through every block)
            foreach (Vector3d side in new[] { Vector3d.AxisY, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ, Vector3d.AxisX })
                MeshEditor.Append(m, Box(9 * side, 0.3));
            MeshEditor.Append(m, Box(new Vector3d(8, 8, 8), 0.3));
            // and beside it, where the rays enter the ball and leave it again: without one of the blocks some would count as inside
            foreach (double y in new[] { -6, -3.5, 3.5, 6 })
                foreach (double z in new[] { -6, -3.5, 3.5, 6 })
                    MeshEditor.Append(m, Box(new Vector3d(-9.5, y, z), 0.3));
            var parts = new Parts(m, (i, b) => SomeIn(i, b));
            List<int> votes = parts.All();
            Assert.Equal(Enumerable.Repeat(9, 14).Concat(Enumerable.Repeat(0, 17)), votes);
            for (int run = 0; run < 3; ++run)
                Assert.Equal(votes, parts.All());
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal(votes, parts.All());
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SmallPartsBesideALargeBody_NeedNoTree_AndTheSamePartsAreTurned(string name)
        {
            // boxes in the corners of the ball's box, outside the ball, every second inside out: those are turned, and no tree of the ball is built to find that out
            DMesh3 m = Ball(10, 40);
            int first = m.MaxTriangleID;
            for (int k = 0; k < 8; ++k) {
                DMesh3 b = Box(new Vector3d((k & 1) == 0 ? 9 : -9, (k & 2) == 0 ? 9 : -9, (k & 4) == 0 ? 9 : -9), 0.5);
                if (k % 2 == 1)
                    b.ReverseOrientation(false);
                MeshEditor.Append(m, b);
            }
            m = Invariance.Transformed(m, Similarity.ByName(name));
            foreach (bool parity in new[] { false, true }) {
                MeshPostRepairCleanup.ContainerTreesBuilt = 0;
                List<int[]> turn = parity ? MeshPostRepairCleanup.FindInvertedComponents(m) : MeshPostRepairCleanup.OrientationFlips(m, null);
                Assert.Equal(4, turn.Count);
                Assert.All(turn, c => Assert.Equal(1, (c.Min() - first) / 12 % 2));
                Assert.Equal(0, MeshPostRepairCleanup.ContainerTreesBuilt);
            }
        }

        [Theory]       // (frames without a rotation: in the others the box can leave the ball's box, so that nothing is asked)
        [InlineData("identity")]
        [InlineData("utm")]
        [InlineData("scale 2^-10")]
        [InlineData("scale 2^10")]
        [InlineData("scale 1e-3")]
        [InlineData("scale 1e3")]
        public void AFlatPart_IsAskedOfTheWindingNumber(string name)
        {
            // a closed box without thickness has no inside for a point: its samples lie on its own surface, and where that lies on the wall of the body the rounding of the
            // winding number decides, as before. So the body's tree is built for it, but not for the same box with a thickness
            foreach (double thickness in new[] { 0, 0.5 }) {
                DMesh3 m = Ball(10, 16);
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(8.5, 8.5, 8.5), new Vector3d(1, 1, thickness)), NoSharedVertices = false }.Generate().MakeDMesh());
                m = Invariance.Transformed(m, Similarity.ByName(name));
                MeshPostRepairCleanup.ContainerTreesBuilt = 0;
                Assert.Empty(MeshPostRepairCleanup.OrientationFlips(m, null));
                Assert.Equal(thickness == 0 ? 1 : 0, MeshPostRepairCleanup.ContainerTreesBuilt);
            }
        }

        [Fact]
        public void TreeFallback_PointsOnCornersEdgesAndFaces_GiveUnknown()
        {
            // Enough points in the z-span of a 12-triangle box to exceed TestsPerTriangle = 64 and enter count_via_tree.
            // Points exactly on corners, edges, and faces of the container must return Unknown (kills mutant 1: On never set).
            DMesh3 m = Box(Vector3d.Zero, 10);
            for (int k = 0; k < 100; ++k)
                MeshEditor.Append(m, Box(new Vector3d(-8 + 0.16 * k, -2 + (k % 5), -8 + 0.16 * k), 0.05));
            Vector3d[] surfacePoints = {
                new Vector3d(10, 10, 10),
                new Vector3d(-10, -10, -10),
                new Vector3d(10, 10, 0),
                new Vector3d(0, 10, -10),
                new Vector3d(10, 0, 0),
                new Vector3d(0, 0, 10),
            };
            foreach (Vector3d sp in surfacePoints)
                MeshEditor.Append(m, Box(0.5 * sp, 0.05));
            var parts = new Parts(m, (i, b) => {
                if (i == 0) return SomeIn(i, b);
                if (i <= 100) return SomeIn(i, b, 9);
                return new List<Vector3d> { surfacePoints[i - 101] };
            });
            NestingVotes votes = parts.Votes();
            for (int i = 1; i <= 100; ++i)
                Assert.Equal(9, votes.Of(i, 0));
            for (int i = 101; i < parts.Closed.Count; ++i)
                Assert.Equal(NestingVotes.Unknown, votes.Of(i, 0));
            Assert.Equal(1, votes.TreeFallbacks);
        }

        [Fact]
        public void TreeFallback_ReversedContainerTriangle_GivesUnknownForEveryPart()
        {
            // Subdivided container (48 tris -> 1D scan cap = 64 * 48 = 3072 tests) where the last triangle is reversed
            // and the earlier side triangles already exceed the cap before reaching its neighbours,
            // so count_via_tree runs (TreeFallbacks == 1) and must still reject the container (kills mutant 4: no agrees_with_neighbours in count_via_tree).
            DMesh3 container = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            int lastTri = container.MaxTriangleID - 1;
            container.ReverseTriOrientation(lastTri);
            DMesh3 m = new DMesh3(container);
            for (int k = 0; k < 180; ++k) {
                double z = -9.0 + 18.0 * (k + 0.5) / 180.0;
                MeshEditor.Append(m, Box(new Vector3d(-8 + 0.08 * k, -2 + (k % 5), z), 0.02));
            }
            var parts = new Parts(m, (i, b) => SomeIn(i, b, 20));
            NestingVotes votes = parts.Votes();
            for (int i = 1; i < parts.Closed.Count; ++i)
                Assert.Equal(NestingVotes.Unknown, votes.Of(i, 0));
            Assert.Equal(1, votes.TreeFallbacks);
        }

        [Fact]
        public void TreeFallback_PartWithFirstPointOnSurfaceAndOthersInside_StaysUnknown()
        {
            // In count_via_tree, points are sorted by z: placing the on-surface point at the smallest z ensures it sets result[n] = Unknown
            // before the strictly interior points of the same part are processed (kills mutant 5: no result[n] != Unknown check).
            DMesh3 m = Box(Vector3d.Zero, 10);
            for (int k = 0; k < 100; ++k)
                MeshEditor.Append(m, Box(new Vector3d(-8 + 0.16 * k, 1, -8 + 0.16 * k), 0.05));
            MeshEditor.Append(m, Box(Vector3d.Zero, 1));
            int mixedIdx = 101;
            var parts = new Parts(m, (i, b) => {
                if (i == mixedIdx)
                    return new List<Vector3d> {
                        new Vector3d(0, 0, -10),
                        new Vector3d(0, 0, 0),
                        new Vector3d(1, 1, 1),
                        new Vector3d(-1, 1, 2),
                        new Vector3d(2, -1, 3),
                    };
                return SomeIn(i, b, 9);
            });
            NestingVotes votes = parts.Votes();
            Assert.Equal(NestingVotes.Unknown, votes.Of(mixedIdx, 0));
            for (int i = 1; i <= 100; ++i)
                Assert.Equal(9, votes.Of(i, 0));
            Assert.Equal(1, votes.TreeFallbacks);
        }

        [Fact]
        public void HasOrientationFlips_MatchesOrientationFlips_WhenParityRuleDiffers()
        {
            // Outward box inside an outward box: parity rule (FindInvertedComponents) flags the inner box as flipped,
            // whereas the nonzero rule (OrientationFlips) keeps both outward (kills mutant 6: nonzero = false).
            DMesh3 outwardInOutward = Box(Vector3d.Zero, 10);
            MeshEditor.Append(outwardInOutward, Box(Vector3d.Zero, 4));
            Assert.NotEmpty(MeshPostRepairCleanup.FindInvertedComponents(outwardInOutward));
            Assert.Empty(MeshPostRepairCleanup.OrientationFlips(outwardInOutward, null));
            Assert.False(MeshPostRepairCleanup.HasOrientationFlips(outwardInOutward));
            Assert.False(MeshPostRepairCleanup.HasOrientationFlips(outwardInOutward, () => false));

            // Outward box inside an outward box inside an outward box with an inward box in the core:
            // parity depth 3 expects inward (not flipped), while parity flags depth 1; check HasOrientationFlips matches OrientationFlips.
            DMesh3 nested = Box(Vector3d.Zero, 10);
            MeshEditor.Append(nested, Box(Vector3d.Zero, 6));
            DMesh3 core = Box(Vector3d.Zero, 2);
            core.ReverseOrientation(false);
            MeshEditor.Append(nested, core);
            bool expectedNonzero = MeshPostRepairCleanup.OrientationFlips(nested, null).Count > 0;
            Assert.Equal(expectedNonzero, MeshPostRepairCleanup.HasOrientationFlips(nested));
            Assert.Equal(expectedNonzero, MeshPostRepairCleanup.HasOrientationFlips(nested, () => false));

            // Inward box inside an inward box: nonzero flags both, verify HasOrientationFlips agrees (true).
            DMesh3 inwardInInward = Box(Vector3d.Zero, 10);
            inwardInInward.ReverseOrientation(false);
            DMesh3 innerInward = Box(Vector3d.Zero, 4);
            innerInward.ReverseOrientation(false);
            MeshEditor.Append(inwardInInward, innerInward);
            Assert.NotEmpty(MeshPostRepairCleanup.OrientationFlips(inwardInInward, null));
            Assert.True(MeshPostRepairCleanup.HasOrientationFlips(inwardInInward));
        }
    }
}
