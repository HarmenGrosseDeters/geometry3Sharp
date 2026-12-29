using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4050: the searches of StraightRimFanTests leave out only pairs without a common point: the same pairs, the same triangles of a face
    // with a cut and the same booleans as without the axes of the thin triangles
    public class StraightRimFanSamePairsTests : IDisposable
    {
        public void Dispose()
        {
            ExactMeshAlignedBoxes.DisableOnThisThread = ExactMeshAlignedBoxes.ForceOnThisThread = false;
            ExactMeshArrangement.PutOffFromOnThisThread = 0;
            ExactMeshArrangement.DisableHubJoinOnThisThread = MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            MeshRoundingRepair.NoLocalFirstSearchOnThisThread = MeshRoundingRepair.CheckOnThisThread = false;
            gParallel.SerialOnThisThread = false;
        }

        // the bar with triangles that cut its fan and its walls, that touch the plane of the fan in a point or an edge (in the
        // face, on its rim or outside), or lie near it without a common point; and a second fan across the first
        static DMesh3 Cut(int k, double degrees, int seed, int cutters = 160)
        {
            DMesh3 m = StraightRimFanTests.Bar(k, degrees);
            var q = new Quaterniond(Vector3d.AxisZ, degrees);
            var random = new Random(seed);
            Func<double, Vector3d> at = z => {
                Vector3d p = q * new Vector3d(0.09 * random.NextDouble() - 0.02, 10.5 * random.NextDouble() - 0.25, 0);
                return new Vector3d(p.x, p.y, z);
            };
            for (int i = 0; i < cutters; ++i) {
                double size = random.Next(2) == 0 ? 0.03 : 0.3;
                Vector3d a = at(i % 4 < 3 ? 1 : 1 + 0.1 * (random.NextDouble() - 0.5));
                if (i % 8 == 1) a = m.GetVertex(random.Next(2 * k + 2));
                Func<double, Vector3d> near = z => {
                    Vector3d p = a + size * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, 0);
                    return new Vector3d(p.x, p.y, z);
                };
                Vector3d b = near(i % 4 == 1 ? 1 : 1 + 0.2 * random.NextDouble()), c = near(i % 4 == 2 ? 1 - 0.2 * random.NextDouble() : 1 + 0.2 * random.NextDouble());
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            // (an edge in the plane of the fan right across the face, both ends outside it)
            for (int i = 0; i < 4; ++i) {
                Vector3d a = q * new Vector3d(-0.01, 2 * i + 1.3, 0), b = q * new Vector3d(0.06, 2 * i + 1.31, 0);
                m.AppendTriangle(m.AppendVertex(new Vector3d(a.x, a.y, 1)), m.AppendVertex(new Vector3d(b.x, b.y, 1)), m.AppendVertex(new Vector3d(b.x, a.y, 1.1)));
            }
            // (small triangles through the middle of the first and the last triangle of the fan only)
            foreach (int t in new[] { 2, 6 * k + 5 }) {
                Vector3d a = m.GetTriCentroid(t);
                double size = 0.001;
                m.AppendTriangle(m.AppendVertex(a + size * Vector3d.AxisZ), m.AppendVertex(a - size * Vector3d.AxisZ), m.AppendVertex(a + size * new Vector3d(0.3, 0.2, 1)));
            }
            int hub = m.AppendVertex(at(1.01));
            var rim = Enumerable.Range(0, 80).Select(i => {
                Vector3d p = q * new Vector3d(0.3, 0.1 * i, 0);
                return m.AppendVertex(new Vector3d(p.x, p.y, 0.98));
            }).ToArray();
            for (int i = 0; i + 1 < rim.Length; ++i)
                m.AppendTriangle(hub, rim[i], rim[i + 1]);
            return m;
        }

        static List<Index2i> AllPairs(DMesh3 m)
        {
            var pairs = new List<Index2i>();
            Func<int, Triangle3d> triangle = t => { Index3i v = m.GetTriangle(t); return new Triangle3d(m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c)); };
            foreach (int s in m.TriangleIndices())
                foreach (int t in m.TriangleIndices()) {
                    if (t <= s) continue;
                    Triangle3d S = triangle(s), T = triangle(t);
                    if (ExactTriangleIntersection.IsDegenerate(ref S) == false && ExactTriangleIntersection.IsDegenerate(ref T) == false
                        && Remesher.pair_intersects(m.GetTriangle(s), ref S, m.GetTriangle(t), ref T))
                        pairs.Add(new Index2i(s, t));
                }
            return pairs;
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheCheck_FindsThePairsOfAllPairs(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double degrees in new[] { 0.0, 30 }) {
                DMesh3 m = Invariance.Transformed(Cut(70, degrees, 7), s);
                List<Index2i> all = AllPairs(m);
                Assert.True(all.Count > 200, $"{all.Count} pairs");
                foreach (bool aligned in new[] { false, true }) {
                    ExactMeshAlignedBoxes.DisableOnThisThread = aligned == false;
                    ExactMeshAlignedBoxes.ForceOnThisThread = aligned;
                    Assert.Equal(all, MeshRepairMetrics.SelfIntersectionPairs(m));
                    Assert.True(MeshRepairMetrics.LastJoinHubs >= 2);
                }
            }
        }

        [Fact]
        public void TheCheck_DoesTheSameWork_InScaledFramesAndSerial()
        {
            DMesh3 m = Cut(300, 30, 3);
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(m);
            long work = MeshRepairMetrics.LastJoinWork;
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                Assert.Equal(pairs, MeshRepairMetrics.SelfIntersectionPairs(Invariance.Transformed(m, s)));
                Assert.Equal(work, MeshRepairMetrics.LastJoinWork);
            }
            gParallel.SerialOnThisThread = true;
            Assert.Equal(pairs, MeshRepairMetrics.SelfIntersectionPairs(m));
            Assert.Equal(work, MeshRepairMetrics.LastJoinWork);
        }

        static DMesh3 Tool(DMesh3 m)
        {
            var box = new TrivialBox3Generator { Box = new Box3d(m.GetVertex(3), new Vector3d(0.02, 0.02, 0.5)), NoSharedVertices = false };
            box.Generate();
            return box.MakeDMesh();
        }

        static ExactMeshArrangement Arrange(DMesh3 m, bool linear, bool plane = true)
        {
            var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m), Tool(m) }) {
                SelfIntersections = true, SelfJoin = true, RegionClipping = true, KeepCandidatePairs = true, LinearCoplanarPairs = linear };
            arr.Compute();
            Assert.Equal(linear, arr.UsedLinearCoplanarPairs || plane == false);
            return arr;
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheSelfJoinOfABoolean_FindsThePairsOfTheBoxJoin(string frame)
        {
            foreach (double degrees in new[] { 0.0, 30 }) {
                DMesh3 m = Invariance.Transformed(Cut(100, degrees, 11, 40), Similarity.ByName(frame));
                ExactMeshArrangement.DisableHubJoinOnThisThread = true;
                ExactMeshArrangement all = Arrange(m, false);
                ExactMeshArrangement.DisableHubJoinOnThisThread = false;
                Assert.True(all.CandidatePairList.Count > 100);
                foreach (bool aligned in new[] { false, true }) {
                    ExactMeshAlignedBoxes.DisableOnThisThread = aligned == false;
                    ExactMeshAlignedBoxes.ForceOnThisThread = aligned;
                    ExactMeshArrangement got = Arrange(m, false);
                    Assert.True(got.SelfJoinHubs >= 2, $"{got.SelfJoinHubs} hubs");
                    Assert.Equal(all.CandidatePairList.OrderBy(x => x), got.CandidatePairList.OrderBy(x => x));
                    Assert.Equal(all.NeededList, got.NeededList);
                }
                Dispose();
            }
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheLeavesPutOff_GetTheAnswerOfTheirOwnQuery(string frame)
        {
            foreach (double degrees in new[] { 0.0, 30 }) {
                DMesh3 m = Invariance.Transformed(Cut(600, degrees, 5, 40), Similarity.ByName(frame));
                // (the face stays one plane, so that it is taken as a whole, where the frame does not round)
                bool plane = Similarity.ByName(frame).IsExact;
                ExactMeshArrangement.PutOffFromOnThisThread = int.MaxValue;
                ExactMeshArrangement own = Arrange(m, true, plane);
                Assert.Equal(0, own.ProxyLeavesPutOff);
                Assert.True(plane == false || own.NeededExtraList.Count > 20, $"{own.NeededExtraList?.Count} leaves");
                foreach (int from in new[] { -1, 1, 0 }) {
                    ExactMeshArrangement.PutOffFromOnThisThread = from;
                    ExactMeshArrangement got = Arrange(m, true, plane);
                    Assert.True(plane == false || got.ProxyLeavesPutOff > 500, $"{got.ProxyLeavesPutOff} put off");
                    Assert.Equal(own.NeededExtraList, got.NeededExtraList);
                    Assert.Equal(own.NeededList, got.NeededList);
                    Assert.Equal(own.CandidatePairList, got.CandidatePairList);
                    int first = got.ProxyLeavesPutOff;
                    got.Compute();
                    Assert.Equal(first, got.ProxyLeavesPutOff);         // (reuse)
                    Assert.Equal(own.NeededExtraList, got.NeededExtraList);
                }
            }
        }

        [Theory]
        [InlineData(ExactMeshBoolean.Operations.Union)]
        [InlineData(ExactMeshBoolean.Operations.Difference)]
        public void Booleans_AreThoseOfTheOwnQueriesAndOfTheOtherPath(ExactMeshBoolean.Operations op)
        {
            DMesh3 m = StraightRimFanTests.Bar(600, 30);
            Func<int, bool, string> run = (from, linear) => {
                try {
                    ExactMeshArrangement.PutOffFromOnThisThread = from;
                    var b = new ExactMeshBoolean(new DMesh3(m), Tool(m), op) { ArrangementLinearCoplanarPairs = linear };
                    Assert.True(b.Compute(), b.Error);
                    Assert.True(b.Result.IsClosed());
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(b.Result));
                    return RoundingDirtyTreeTests.Print(b.Result);
                } finally { ExactMeshArrangement.PutOffFromOnThisThread = 0; }
            };
            string own = run(int.MaxValue, true);
            Assert.Equal(own, run(0, true));
            Assert.Equal(own, run(-1, true));
            Assert.Equal(own, run(0, false));
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheRoundingRepair_FindsThePairsOfTheBoxSearch(string frame)
        {
            MeshRoundingRepair.NoLocalFirstSearchOnThisThread = true;
            foreach (double degrees in new[] { 0.0, 30 })
                foreach (bool exact in new[] { false, true }) {
                    DMesh3 m = Invariance.Transformed(Cut(80, degrees, 9), Similarity.ByName(frame));
                    int bar = 2 * (2 * 80 + 2) + 1;
                    Func<MeshRoundingRepair> run = () => {
                        var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true };
                        if (exact) r.ExactVertexF = v => v < bar && v % 3 != 0;
                        r.Apply();
                        return r;
                    };
                    MeshRoundingRepair.DisableHubJoinOnThisThread = true;
                    MeshRoundingRepair all = run();
                    MeshRoundingRepair.DisableHubJoinOnThisThread = false;
                    // (the check: every pair left out is tested)
                    foreach (int way in new[] { 0, 1, 2, 3 }) {
                        MeshRoundingRepair.CheckOnThisThread = way >= 2;
                        ExactMeshAlignedBoxes.DisableOnThisThread = way % 2 == 0;
                        ExactMeshAlignedBoxes.ForceOnThisThread = way % 2 == 1;
                        MeshRoundingRepair got = run();
                        Assert.True(got.LastFullSearchHubs >= 2 && got.InitialIntersections > 100, $"{got.InitialIntersections} pairs");
                        Assert.Equal(all.InitialIntersections, got.InitialIntersections);
                        Assert.Equal(all.SkippedExactQueries, got.SkippedExactQueries);
                    }
                    MeshRoundingRepair.CheckOnThisThread = ExactMeshAlignedBoxes.ForceOnThisThread = false;
                }
        }

        // the same with a common point in the middle of the long edge, where the margins are all that keeps it: the triangle lies on one side
        // of the point, which has no rounding in any frame
        [Fact]
        public void TheAxesOfAThinTriangle_KeepAPointOnItsLongEdge()
        {
            var random = new Random(4);
            Func<Vector3d> point = () => new Vector3d(random.Next(-1000, 1001), random.Next(-1000, 1001), random.Next(-1000, 1001));
            var axes = new double[TriangleSeparatingAxes.Stride];
            int thin = 0;
            for (int i = 0; i < 100000; ++i) {
                double size = Math.Pow(2, random.Next(-20, 20));
                Vector3d v = size * point(), a = -(1 + i % 7) * v, b = v, c = b + 0.02 * size * point();
                Matrix3d frame = Matrix3d.AxisAngleD((point() + 0.5 * Vector3d.One).Normalized, 360 * random.NextDouble());
                AxisAlignedBox3d box, zero;
                Assert.True(ExactMeshAlignedBoxes.Box(ref frame, a, b, c, out box) && ExactMeshAlignedBoxes.Box(ref frame, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, out zero));
                if (ExactMeshAlignedBoxes.ThinAxes(ref frame, ref box, a, b, c, axes) == false)
                    continue;
                thin++;
                Assert.False(TriangleSeparatingAxes.BoxApart(axes, 0, 0, 0, 0, 0, 0, 0), $"{a} {b} {c}");
            }
            Assert.True(thin > 20000, $"{thin} thin");
        }

        // a fan with a round rim finds few boxes per triangle: it never asks with the axes, and one with straight sides soon does
        [Theory]
        [InlineData(127, 100000, false)]
        [InlineData(128, 64 + 8 * 1000, false)]
        [InlineData(128, 65 + 8 * 1000, true)]
        public void TheAxes_AreAskedOnlyWhereTheRunFoundManyBoxes(int fan, long before, bool axes)
        {
            Matrix3d frame = Matrix3d.Identity;
            var a = new Vector3d(0, 0, 0); var b = new Vector3d(10, 10, 0); var c = new Vector3d(10, 10.01, 0);
            Func<double, double, AxisAlignedBox3d> at = (x, y) => new AxisAlignedBox3d(new Vector3d(x, y, 0), 0.1);
            var tree = new TriangleBoxTree(new List<AxisAlignedBox3d> { at(5, 5), at(9, 1), at(20, 20) });
            var hits = new List<int> { 7 };
            long found = before;
            bool asked = ExactMeshAlignedBoxes.Query(tree, ref frame, new AxisAlignedBox3d(a, c), a, b, c, fan, 1000, ref found, new double[TriangleSeparatingAxes.Stride], hits);
            Assert.Equal(axes, asked);
            Assert.Equal(axes ? new[] { 0, 7 } : new[] { 0, 1, 7 }, hits.OrderBy(x => x));
            Assert.Equal(before + (axes ? 1 : 2), found);
        }

        // the check mode of the rounding repair tests also the pairs that the search left out (the search where only triangles that are not exact ask; without
        // exact triangles the check compares with the search of all box pairs)
        [Fact]
        public void TheCheckOfTheRoundingRepair_CountsThePairsLeftOut()
        {
            MeshRoundingRepair.NoLocalFirstSearchOnThisThread = true;
            Func<bool, long> apart = check => {
                try {
                    MeshRoundingRepair.CheckOnThisThread = check;
                    var r = new MeshRoundingRepair(StraightRimFanTests.Bar(300, 30)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = v => false };
                    r.Apply();
                    return r.AxisApartPairs;
                } finally { MeshRoundingRepair.CheckOnThisThread = false; }
            };
            long plain = apart(false), all = apart(true);
            Assert.True(plain > 0 && all > 2 * plain, $"{plain} pairs apart in the search, {all} with those left out");
        }

        // two triangles with a common point are never left out, whatever the frame and however wide the coordinates
        [Fact]
        public void TheAxesOfAThinTriangle_NeverLeaveOutATriangleThatMeetsIt()
        {
            var random = new Random(2);
            Func<double, Vector3d> point = size => size * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            var axes = new double[TriangleSeparatingAxes.Stride];
            int thin = 0, apart = 0;
            for (int i = 0; i < 20000; ++i) {
                double size = Math.Pow(2, random.Next(-20, 20));
                Vector3d offset = i % 3 == 0 ? 1000 * point(size) : Vector3d.Zero;
                var frame = i % 5 == 0 ? Matrix3d.Identity : Matrix3d.AxisAngleD(point(1).Normalized, 360 * random.NextDouble());
                Vector3d a = offset + point(size), b = offset + point(size), c = b + point(0.01 * size);
                AxisAlignedBox3d box, other;
                Assert.True(ExactMeshAlignedBoxes.Box(ref frame, a, b, c, out box));
                if (ExactMeshAlignedBoxes.ThinAxes(ref frame, ref box, a, b, c, axes) == false)
                    continue;
                thin++;
                // (one corner in common: a common point without any rounding)
                Vector3d p = i % 2 == 0 ? a : c;
                Assert.True(ExactMeshAlignedBoxes.Box(ref frame, p, p, p, out other));
                Assert.False(TriangleSeparatingAxes.BoxApart(axes, 0, other.Min.x, other.Min.y, other.Min.z, other.Max.x, other.Max.y, other.Max.z));
                p = offset + point(size);
                Assert.True(ExactMeshAlignedBoxes.Box(ref frame, p, p, p, out other));
                apart += TriangleSeparatingAxes.BoxApart(axes, 0, other.Min.x, other.Min.y, other.Min.z, other.Max.x, other.Max.y, other.Max.z) ? 1 : 0;
            }
            Assert.True(thin > 5000 && apart > thin / 2, $"{thin} thin, {apart} apart");
        }
    }
}
