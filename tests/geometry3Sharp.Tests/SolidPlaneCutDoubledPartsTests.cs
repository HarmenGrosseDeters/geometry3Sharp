using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using CutStatus = gs.SolidPlaneCut.CutStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> SolidPlaneCut.ReadOneSide (#3729): solids stored with both sides of every triangle, which cancel to nothing in a winding number </summary>
    public class SolidPlaneCutDoubledPartsTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                new MeshEditor(m).AppendMesh(p);
            return m;
        }

        static DMesh3 BothSides(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return Join(m, r);
        }

        static void AssertSame(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices().Select(a.GetVertex), b.VertexIndices().Select(b.GetVertex));
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
        }

        static void AssertHalf(DMesh3 half, double volume, double unit)
        {
            Assert.True(half.IsClosed() && Invariance.AllFinite(half));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(half));
            Assert.Equal(volume, Invariance.Volume(half) / unit, 4);
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ADoubledSolid_IsCutLikeThePlainOne_InEveryFrame(bool exact)
        {
            // alone, and beside a plain one
            foreach (DMesh3 rest in new[] { new DMesh3(), Box(0, 0, 0, 4, 4, 4) })
                foreach (Similarity f in Similarity.All()) {
                    DMesh3 file = Invariance.Transformed(Join(rest, BothSides(Box(10, 0, 0, 12, 1, 4))), f), before = new DMesh3(file);
                    double unit = Math.Abs(Invariance.Volume(Invariance.Transformed(Box(0, 0, 0, 1, 1, 1), f)));
                    Vector3d on = f.Apply(new Vector3d(0, 0, 1)), n = (f.Apply(new Vector3d(0, 0, 2)) - on).Normalized;
                    var cut = new SolidPlaneCut(file, on, n) { SkipFastPath = exact };
                    var plain = new SolidPlaneCut(Invariance.Transformed(Join(rest, Box(10, 0, 0, 12, 1, 4)), f), on, n) { SkipFastPath = exact };
                    Assert.True(plain.Compute(), plain.Status + ": " + plain.Error);
                    // twice on one instance
                    for (int run = 0; run < 2; ++run) {
                        Assert.True(cut.Compute(), cut.Status + ": " + cut.Error);
                        AssertHalf(cut.Kept, rest.TriangleCount > 0 ? 16 + 2 : 2, unit);
                        AssertHalf(cut.Removed, rest.TriangleCount > 0 ? 48 + 6 : 6, unit);
                        // (the fast way goes by the edge ids, which differ, so its triangles can lie another way in the same faces)
                        if (exact) {
                            AssertSame(plain.Kept, cut.Kept);
                            AssertSame(plain.Removed, cut.Removed);
                        }
                        Assert.Equal((1, true, false), (cut.DoubledInput.Parts, cut.DoubledInput.ReadOneSide, cut.DoubledInput.UnclearSides));
                        Assert.Same(file, cut.Mesh);
                        AssertSame(before, file);
                    }
                }
        }

        // groups: 0 none (marked by TagCutFaces), 1 the same on both sides, 2 different ones
        [Theory]
        [InlineData(false, 0)] [InlineData(false, 1)] [InlineData(false, 2)]
        [InlineData(true, 0)] [InlineData(true, 1)] [InlineData(true, 2)]
        public void ADoubledSolid_HasMarkedCutFacesThatFitTogether(bool exact, int groups)
        {
            DMesh3 box = Box(10, 0, 0, 12, 1, 4), back = new DMesh3(box);
            back.ReverseOrientation();
            var file = new DMesh3();
            foreach (DMesh3 side in new[] { box, back }) {
                if (groups > 0)
                    side.EnableTriangleGroups(side == back && groups == 2 ? 7 : 3);
                if (groups > 0 && !file.HasTriangleGroups)
                    file.EnableTriangleGroups();
                new MeshEditor(file).AppendMesh(side, out int[] _);
                if (groups > 0)
                    foreach (int tid in file.TriangleIndices().Skip(file.TriangleCount - side.TriangleCount).ToArray())
                        file.SetTriangleGroup(tid, side.GetTriangleGroup(0));
            }
            Vector3d on = new Vector3d(11, 0.5, 1.3), n = new Vector3d(0.1, 0.2, 1).Normalized;
            var cut = new SolidPlaneCut(file, on, n) { SkipFastPath = exact, TagCutFaces = groups == 0 };
            for (int run = 0; run < 2; ++run) {
                Assert.True(cut.Compute(), cut.Status + ": " + cut.Error);
                Assert.Equal(1, cut.DoubledInput.Parts);
                Assert.Equal((exact, !exact), (cut.IsExact, cut.CutFacesMatch));
                Assert.True(cut.CutGroupID > 0 && (groups == 0 || cut.CutGroupID != 3));
                var faces = new System.Collections.Generic.List<string>[2];
                for (int k = 0; k < 2; ++k) {
                    DMesh3 half = k == 0 ? cut.Kept : cut.Removed;
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(half));
                    faces[k] = new System.Collections.Generic.List<string>();
                    double area = 0;
                    foreach (int tid in half.TriangleIndices()) {
                        bool inPlane = Math.Abs(half.GetTriNormal(tid).Dot(n)) > 1 - 1e-9 && Math.Abs((half.GetTriCentroid(tid) - on).Dot(n)) < 1e-9;
                        Assert.Equal(inPlane, half.GetTriangleGroup(tid) == cut.CutGroupID);
                        if (!inPlane)
                            continue;
                        area += half.GetTriArea(tid);
                        // (reversed in the other half, and from its smallest corner)
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        half.GetTriVertices(tid, ref a, ref b, ref c);
                        var corners = (k == 0 ? new[] { a, b, c } : new[] { c, b, a }).Select(v => FormattableString.Invariant($"{v.x:R} {v.y:R} {v.z:R}")).ToArray();
                        int first = Array.IndexOf(corners, corners.OrderBy(x => x, StringComparer.Ordinal).First());
                        faces[k].Add(corners[first] + "|" + corners[(first + 1) % 3] + "|" + corners[(first + 2) % 3]);
                    }
                    Assert.Equal(2 / n.z, area, 9);
                    faces[k].Sort(StringComparer.Ordinal);
                }
                if (!exact)
                    Assert.Equal(faces[0], faces[1]);
            }
        }

        [Fact]
        public void WithoutADoubledPart_TheSwitchChangesNothing()
        {
            DMesh3 file = Join(Box(0, 0, 0, 4, 4, 4), Box(10, 0, 0, 12, 1, 4));
            foreach (bool exact in new[] { false, true }) {
                SolidPlaneCut on = new SolidPlaneCut(file, new Vector3d(0, 0, 1), new Vector3d(0.1, 0.2, 1)) { SkipFastPath = exact }, off = new SolidPlaneCut(file, on.PlaneOrigin, on.PlaneNormal) { SkipFastPath = exact, ReadOneSide = false };
                Assert.True(on.Compute() && off.Compute());
                AssertSame(off.Kept, on.Kept);
                AssertSame(off.Removed, on.Removed);
                Assert.Null(on.DoubledInput);
            }
        }

        [Fact]
        public void TheMeshAsGiven_IsNotRead_ButNamed()
        {
            // the way before: the doubled box is nothing for the exact cut
            var cut = new SolidPlaneCut(Join(Box(0, 0, 0, 4, 4, 4), BothSides(Box(10, 0, 0, 12, 1, 4))), new Vector3d(0, 0, 1), Vector3d.AxisZ) { SkipFastPath = true, ReadOneSide = false };
            Assert.True(cut.Compute(), cut.Status + ": " + cut.Error);
            AssertHalf(cut.Kept, 16, 1);
            Assert.Equal((1, false), (cut.DoubledInput.Parts, cut.DoubledInput.ReadOneSide));
        }

        [Fact]
        public void AnOpenDoubledSolid_IsRefusedAsOpen()
        {
            DMesh3 open = Box(10, 0, 0, 12, 1, 4);
            open.RemoveTriangle(0);
            var cut = new SolidPlaneCut(Join(Box(0, 0, 0, 4, 4, 4), BothSides(open)), new Vector3d(0, 0, 1), Vector3d.AxisZ);
            Assert.False(cut.Compute());
            Assert.Equal(CutStatus.OpenInput, cut.Status);
            Assert.Equal(1, cut.DoubledInput.OpenParts);
            Assert.Null(cut.Kept);
            // a reused instance with a sound mesh
            cut.Mesh = Box(0, 0, 0, 4, 4, 4);
            Assert.True(cut.Compute());
            Assert.Null(cut.DoubledInput);
        }

        [Fact]
        public void CutEach_ReadsTheSame()
        {
            DMesh3 file = Join(Box(0, 0, 0, 4, 4, 4), BothSides(Box(10, 0, 0, 12, 1, 4)));
            Vector3d[] at = Enumerable.Range(0, 40).Select(i => new Vector3d(0, 0, 0.09 * (i + 1))).ToArray(), n = at.Select((_, i) => new Vector3d(0.01 * i, 0, 1)).ToArray();
            SolidPlaneCut[] all = SolidPlaneCut.CutEach(file, at, n);
            for (int i = 0; i < at.Length; ++i) {
                var one = new SolidPlaneCut(file, at[i], n[i]);
                Assert.True(one.Compute() && all[i].Status == CutStatus.Success);
                AssertSame(one.Kept, all[i].Kept);
                AssertSame(one.Removed, all[i].Removed);
                Assert.True(all[i].DoubledInput.ReadOneSide);
                Assert.Same(file, all[i].Mesh);
            }
        }
    }
}
