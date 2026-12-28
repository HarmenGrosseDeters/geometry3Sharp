using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4050: many layers close together, balls inside each other: the search for crossing triangles leaves out only pairs without a
    // common point, and its work grows with the number of triangles, not with the square of the number of layers
    public class CloseLayerPairsTests : IDisposable
    {
        public void Dispose()
        {
            CloseLayerPairs.DisableOnThisThread = CloseLayerPairs.ForceOnThisThread = false;
            OutlierBoxPartition.ForceOnThisThread = OutlierBoxPartition.DisableOnThisThread = false;
            MeshRepairMetrics.HubDegree = 0;
            MeshRepairMetrics.RecordUnsorted = false;
            gParallel.SerialOnThisThread = false;
        }

        // count balls (a cube grid with k points per edge) of radius 1, 1 - gap, ...; those in turned are turned a little and so cross their neighbours
        static DMesh3 Balls(int count, int k, double gap, params int[] turned)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = k, Radius = 1, NoSharedVertices = false }.Generate().MakeDMesh();
            var m = new DMesh3();
            for (int i = 0; i < count; ++i) {
                var layer = new DMesh3(ball);
                MeshTransforms.Scale(layer, 1 - gap * i);
                if (turned.Contains(i))
                    MeshTransforms.Rotate(layer, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 7));
                MeshEditor.Append(m, layer);
            }
            return m;
        }

        // the same with triangles that touch: copies of some at the same place, with one corner on another triangle's edge or in its plane, and long needles through all layers
        static DMesh3 Mixed(int seed)
        {
            // (the fan first, so that the triangles without a hub have other numbers in their own list)
            var m = new DMesh3();
            AddFan(m, 0.5);
            MeshEditor.Append(m, Balls(6, 6, 2e-3, 3));
            var random = new Random(seed);
            int n = m.TriangleCount;
            for (int i = 0; i < 60; ++i) {
                Index3i t = m.GetTriangle(random.Next(n));
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                Vector3d at = i % 3 == 0 ? a : i % 3 == 1 ? 0.5 * (a + b) : (a + b + c) / 3;
                double length = i % 4 == 0 ? 3 : 0.1;
                Func<Vector3d> near = () => at * (1 + length * random.NextDouble()) + 0.05 * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                m.AppendTriangle(m.AppendVertex(at), m.AppendVertex(near()), m.AppendVertex(near()));
                if (i % 10 == 0)
                    m.AppendTriangle(m.AppendVertex(c), m.AppendVertex(b), m.AppendVertex(a));
            }
            return m;
        }

        static Triangle3d Triangle(DMesh3 m, int t)
        {
            Index3i v = m.GetTriangle(t);
            return new Triangle3d(m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c));
        }

        static List<Index2i> AllPairs(DMesh3 m)
        {
            var pairs = new List<Index2i>();
            int[] tris = m.TriangleIndices().ToArray();
            for (int i = 0; i < tris.Length; ++i)
                for (int j = i + 1; j < tris.Length; ++j) {
                    Triangle3d S = Triangle(m, tris[i]), T = Triangle(m, tris[j]);
                    if (ExactTriangleIntersection.IsDegenerate(ref S) == false && ExactTriangleIntersection.IsDegenerate(ref T) == false
                        && Remesher.pair_intersects(m.GetTriangle(tris[i]), ref S, m.GetTriangle(tris[j]), ref T))
                        pairs.Add(new Index2i(tris[i], tris[j]));
                }
            return pairs;
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheCheck_FindsThePairsOfAllPairs(string frame)
        {
            DMesh3 m = Invariance.Transformed(Mixed(5), Similarity.ByName(frame));
            List<Index2i> all = AllPairs(m);
            Assert.True(all.Count > 200, $"{all.Count} pairs");
            CloseLayerPairs.ForceOnThisThread = true;
            // (without hubs, with some, and both with the long needles apart from the others)
            foreach (bool partition in new[] { false, true })
                foreach (int hubDegree in new[] { 64, 1000 }) {
                    OutlierBoxPartition.ForceOnThisThread = partition;
                    OutlierBoxPartition.DisableOnThisThread = partition == false;
                    MeshRepairMetrics.HubDegree = hubDegree;
                    long used = CloseLayerPairs.Activations, parts = OutlierBoxPartition.LastActivations;
                    Assert.Equal(all, MeshRepairMetrics.SelfIntersectionPairs(m));
                    Assert.Equal(1, CloseLayerPairs.Activations - used);
                    Assert.Equal(partition, OutlierBoxPartition.LastActivations > parts);
                    Assert.Equal(hubDegree == 64, MeshRepairMetrics.LastJoinHubs > 0);
                    Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
                }
        }

        // A corner of one triangle exactly on an edge of the other, both on their own side of it: they touch, but the rounded
        // projections on the normal can come out apart. Integers of 26 bits: the point in the middle of the edge is exact, its
        // projection is not. Without the margin of the intervals some of these pairs are lost.
        [Fact]
        public void TrianglesThatTouchInOnePoint_AreNeverLeftOut()
        {
            var random = new Random(11);
            Func<int, Vector3d> point = size => new Vector3d(2 * random.Next(-size, size), 2 * random.Next(-size, size), 2 * random.Next(-size, size));
            const int count = 3000;
            var tris = new List<Triangle3d>();
            for (int i = 0; i < count; ++i) {
                Vector3d a = point(1 << 25), b = point(1 << 25), c = point(1 << 25);
                Vector3d on = 0.5 * (a + b), up = (b - a).Cross(c - a).Normalized;
                Func<Vector3d> above = () => {
                    Vector3d p = on + (1 << 24) * up + point(1 << 21);
                    return new Vector3d(Math.Round(p.x), Math.Round(p.y), Math.Round(p.z));
                };
                tris.Add(new Triangle3d(a, b, c));
                tris.Add(new Triangle3d(on, above(), above()));
            }
            CloseLayerPairs.ForceOnThisThread = true;
            int lost = 0;
            for (int i = 0; i < count; ++i)
                foreach (bool turned in new[] { false, true }) {
                    Triangle3d S = tris[2 * i + (turned ? 1 : 0)], T = tris[2 * i + (turned ? 0 : 1)];
                    if (ExactTriangleIntersection.Intersects(ref S, ref T) == false)
                        Assert.Fail("the triangles of the test don't touch");
                    if (Pairs(new[] { S, T }).Count != 1)
                        lost++;
                }
            Assert.Equal(0, lost);
        }

        // the same with eight copies of each: two leaves, of which one test leaves out all pairs or none
        [Fact]
        public void LeavesThatTouchInOnePoint_AreNeverLeftOut()
        {
            var random = new Random(12);
            Func<int, Vector3d> point = size => new Vector3d(2 * random.Next(-size, size), 2 * random.Next(-size, size), 2 * random.Next(-size, size));
            CloseLayerPairs.ForceOnThisThread = true;
            for (int i = 0; i < 2000; ++i) {
                Vector3d a = point(1 << 25), b = point(1 << 25), c = point(1 << 25);
                Vector3d on = 0.5 * (a + b), up = (b - a).Cross(c - a).Normalized;
                Vector3d p = on + (1 << 25) * up;
                var S = new Triangle3d(a, b, c);
                var T = new Triangle3d(on, new Vector3d(Math.Round(p.x), Math.Round(p.y), Math.Round(p.z)), new Vector3d(Math.Round(p.x) + 1024, Math.Round(p.y), Math.Round(p.z)));
                List<Index2i> found = Pairs(Enumerable.Repeat(S, 8).Concat(Enumerable.Repeat(T, 8)).ToArray());
                Assert.Equal(16 * 15 / 2, found.Count);
            }
        }

        static List<Index2i> Pairs(Triangle3d[] tris)
        {
            var boxes = tris.Select(t => { var b = new AxisAlignedBox3d(t.V0); b.Contain(t.V1); b.Contain(t.V2); return b; }).ToList();
            CloseLayerPairs join = CloseLayerPairs.TryBuild(new TriangleBoxTree(boxes), boxes,
                (int i, out Vector3d v0, out Vector3d v1, out Vector3d v2) => { v0 = tris[i].V0; v1 = tris[i].V1; v2 = tris[i].V2; });
            var found = new List<Index2i>();
            foreach (Index2i task in join.Tasks)
                join.SelfPairs(task, (i, j) => { found.Add(new Index2i(Math.Min(i, j), Math.Max(i, j))); return true; });
            Assert.Equal(found.Count, found.Distinct().Count());
            return found;
        }

        [Fact]
        public void TrianglesWithCornersThatAreNotFinite_AreNotLeftOut()
        {
            var S = new Triangle3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY);
            CloseLayerPairs.ForceOnThisThread = true;
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity, double.MaxValue, 2 }) {
                var T = new Triangle3d(new Vector3d(0, 0, 1), new Vector3d(1, 0, bad), new Vector3d(0, 1, 1));
                var all = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(2, 2, 2));
                var boxes = new List<AxisAlignedBox3d> { all, all };
                var tris = new[] { S, T };
                CloseLayerPairs join = CloseLayerPairs.TryBuild(new TriangleBoxTree(boxes), boxes,
                    (int i, out Vector3d v0, out Vector3d v1, out Vector3d v2) => { v0 = tris[i].V0; v1 = tris[i].V1; v2 = tris[i].V2; });
                int found = 0;
                foreach (Index2i task in join.Tasks)
                    join.SelfPairs(task, (i, j) => { found++; return true; });
                // (the largest double: the margin is larger than the distance)
                Assert.Equal(bad == 2 ? 0 : 1, found);
            }
        }

        // The box of a triangle with a NaN goes into the boxes of all nodes above it. The crossings of the other triangles are still found, and a check that throws on such a triangle
        // without this join throws with it
        [Theory]
        [InlineData(1000, true)]
        [InlineData(0, false)]
        public void OneTriangleWithANaN_HidesNoOther(double far, bool crossings)
        {
            DMesh3 m = crossings ? Balls(24, 10, 1e-3, 5, 17) : Balls(24, 10, 1e-3);
            CloseLayerPairs.DisableOnThisThread = true;
            List<Index2i> before = MeshRepairMetrics.SelfIntersectionPairs(m);
            Assert.Equal(crossings, before.Count > 1000);
            m.AppendTriangle(m.AppendVertex(new Vector3d(double.NaN, far, far)), m.AppendVertex(new Vector3d(1, far + 1, far)), m.AppendVertex(new Vector3d(1, far, far + 1)));
            foreach (bool disable in new[] { true, false }) {
                CloseLayerPairs.DisableOnThisThread = disable;
                long used = CloseLayerPairs.Activations;
                if (crossings)
                    Assert.Equal(before, MeshRepairMetrics.SelfIntersectionPairs(m));
                else
                    Assert.ThrowsAny<Exception>(() => MeshRepairMetrics.HasSelfIntersections(m));
                Assert.Equal(disable ? 0 : 1, CloseLayerPairs.Activations - used);
            }
        }

        // (found in the review: with a margin eight times smaller this pair is lost)
        [Fact]
        public void TwoTrianglesThatTouchFarFromTheOrigin_AreNotLeftOut()
        {
            var S = new Triangle3d(new Vector3d(610930907363.263, -398510081410.48047, -373044790419.555), new Vector3d(610930907368.263, -398510081405.48047, -373044790412.055),
                new Vector3d(610930907355.763, -398510081415.48047, -373044790424.555));
            var T = new Triangle3d(new Vector3d(610930907367.2864, -398510081406.45703, -373044790413.51984), new Vector3d(610930907367.2864, -398510081401.45703, -373044790418.51984),
                new Vector3d(610930907364.7864, -398510081406.45703, -373044790418.51984));
            Assert.True(ExactTriangleIntersection.Intersects(ref S, ref T));
            CloseLayerPairs.ForceOnThisThread = true;
            Assert.Single(Pairs(new[] { S, T }));
            Assert.Single(Pairs(new[] { T, S }));
        }

        // (counted, not timed: on master 40 layers need four times the pairs per triangle of 10)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheWorkPerTriangle_DoesNotGrowWithTheNumberOfLayers(bool hubs)
        {
            var perTriangle = new List<double>();
            foreach (int layers in new[] { 20, 80 }) {
                DMesh3 m = Balls(layers, 14, 1e-4);
                if (hubs)
                    AddFan(m, 5);
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
                Assert.Equal(hubs, MeshRepairMetrics.LastJoinHubs > 0);
                perTriangle.Add(MeshRepairMetrics.LastJoinWork / (double)m.TriangleCount);
            }
            Assert.True(perTriangle[1] < 1.5 * perTriangle[0] && perTriangle[1] < 60, string.Join(", ", perTriangle));
        }

        // a fan of 80 triangles around (x, 0, 0): its centre is a hub, and the others are searched as the triangles without a hub
        static void AddFan(DMesh3 m, double x)
        {
            int hub = m.AppendVertex(new Vector3d(x, 0, 0)), first = m.VertexCount;
            for (int i = 0; i <= 80; ++i)
                m.AppendVertex(new Vector3d(x + Math.Cos(0.07 * i), Math.Sin(0.07 * i), 0));
            for (int i = 0; i < 80; ++i)
                m.AppendTriangle(hub, first + i, first + i + 1);
        }

        [Fact]
        public void TheCheck_IsTheSame_SerialRepeatedAndInScaledFrames()
        {
            DMesh3 m = Balls(24, 10, 1e-3, 5, 17);
            MeshRepairMetrics.RecordUnsorted = true;
            CloseLayerPairs.DisableOnThisThread = true;
            List<Index2i> master = MeshRepairMetrics.SelfIntersectionPairs(m);
            CloseLayerPairs.DisableOnThisThread = false;
            long used = CloseLayerPairs.Activations;
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(m), unsorted = MeshRepairMetrics.LastJoinUnsorted;
            long work = MeshRepairMetrics.LastJoinWork;
            Assert.Equal(1, CloseLayerPairs.Activations - used);
            Assert.True(pairs.Count > 1000, $"{pairs.Count} pairs");
            Assert.Equal(master, pairs);
            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large }) {
                Assert.Equal(pairs, MeshRepairMetrics.SelfIntersectionPairs(Invariance.Transformed(m, s)));
                Assert.Equal(unsorted, MeshRepairMetrics.LastJoinUnsorted);
                Assert.Equal(work, MeshRepairMetrics.LastJoinWork);
            }
            gParallel.SerialOnThisThread = true;
            Assert.Equal(pairs, MeshRepairMetrics.SelfIntersectionPairs(m));
            Assert.Equal(unsorted, MeshRepairMetrics.LastJoinUnsorted);
            Assert.Equal(work, MeshRepairMetrics.LastJoinWork);
        }

        [Fact]
        public void AMeshWithoutLayers_KeepsThePlainJoin()
        {
            long used = CloseLayerPairs.Activations;
            Assert.False(MeshRepairMetrics.HasSelfIntersections(Balls(1, 40, 0)));
            Assert.Equal(0, CloseLayerPairs.Activations - used);
        }
    }
}
