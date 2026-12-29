using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair where the minimal fill of a hole cuts through the surface beside it (#4098): the fills that do not are taken where they alone make the whole result clean
    /// </summary>
    public class MeshRobustRepairOtherFillsTests
    {
        // (deep, so that the space at the hole, where the open file does not say what is solid, is a small share of it)
        static DMesh3 Notched(double deeper = 60)
        {
            DMesh3 m = MeshAutoRepairIntersectingFillTests.IndentedOpenBox();
            for (int v = 0; v < 8; ++v)
                m.SetVertex(v, m.GetVertex(v) - new Vector3d(0, 0, deeper));
            return m;
        }

        static MeshRobustRepair Repaired(DMesh3 m, List<bool> kept = null)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { ConfigureRepair = a => { if (a.Mesh.TriangleCount > 0) kept?.Add(a.KeepIntersectingFills); } };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        [Fact]
        public void AFillThatCrosses_IsReplaced_AndNothingElseChanges()
        {
            var kept = new List<bool>();
            MeshRobustRepair r = Repaired(Notched(), kept);
            Assert.Equal(new[] { true, false }, kept);
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            Assert.Equal("", r.FallbackReason);
            // (the 22 triangles of the box, each as it was, and a fill of 6 on its 8 corners)
            Assert.Equal(16, r.Mesh.VertexCount);
            Assert.Equal(28, r.Mesh.TriangleCount);
            DMesh3 box = Notched();
            var tree = new DMeshAABBTree3(r.Mesh, true);
            Assert.All(box.TriangleIndices(), t => Assert.InRange(MeshQueries.NearestPointDistance(r.Mesh, tree, box.GetTriCentroid(t)), 0, 1e-9));
        }

        // (the minimal fill that was given up has another area, so its numbers would show)
        [Fact]
        public void TheReportedFill_IsTheOneOfTheResult()
        {
            DMesh3 box = Notched();
            double given = MeshMeasurements.AreaT(box, box.TriangleIndices());
            MeshRobustRepair r = Repaired(box);
            double added = MeshMeasurements.AreaT(r.Mesh, r.Mesh.TriangleIndices()) - given;
            var minimal = new MeshAutoRepair(Notched()) { KeepIntersectingFills = true };
            minimal.Apply();
            Assert.False(System.Math.Abs(minimal.LargestHoleFillArea - added) < 0.01 * added, minimal.LargestHoleFillArea + " " + added);
            Assert.Equal(1, r.HoleFillCount);
            Assert.InRange(r.LargestHoleFillShare, 0.999 * added / given, 1.001 * added / given);
        }

        // (the exact step runs on the first fills, and the report is theirs)
        [Fact]
        public void WhereTheOtherFillsAreNotTaken_TheReportIsOfTheFirstOnes()
        {
            DMesh3 m = Notched(10);
            foreach (int v in new[] { 10, 13 })
                m.SetVertex(v, m.GetVertex(v) - new Vector3d(0, 0, 1));
            MeshRobustRepair r = Repaired(m);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            double[] areas = new[] { true, false }.Select(keep => { var a = new MeshAutoRepair(new DMesh3(m)) { KeepIntersectingFills = keep }; a.Apply(); return a.LargestHoleFillArea; }).ToArray();
            Assert.True(System.Math.Abs(areas[0] - areas[1]) > 0.01 * areas[0]);
            double given = MeshMeasurements.AreaT(m, m.TriangleIndices());
            Assert.Equal(1, r.HoleFillCount);
            Assert.InRange(r.LargestHoleFillShare, 0.999 * areas[0] / given, 1.001 * areas[0] / given);
        }

        public static IEnumerable<object[]> Frames() { return Similarity.All().Select(s => new object[] { s }); }

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(Similarity f)
        {
            DMesh3 plain = Repaired(Notched()).Mesh;
            MeshRobustRepair r = Repaired(Invariance.Transformed(Notched(), f));
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            Assert.Equal(plain.TriangleCount, r.Mesh.TriangleCount);
            if (f.IsExact)
                Assert.Equal("", Invariance.Difference(plain, Invariance.MappedBack(r.Mesh, f)));
        }

        [Fact]
        public void OneInstanceTwice_GivesTheSame()
        {
            MeshRobustRepair r = Repaired(Notched());
            DMesh3 first = new DMesh3(r.Mesh);
            r.Mesh = Notched();
            Assert.True(r.Apply());
            Assert.Equal("", Invariance.Difference(first, r.Mesh));
        }

        // a small block inside the hole meets every fill: the exact step joins it to the minimal one, as before
        [Fact]
        public void WhereNoFillIsClean_TheExactStepRuns()
        {
            DMesh3 m = Notched();
            MeshEditor.Append(m, MeshAutoRepairIntersectingFillTests.Block(0.5, 2, 2.25, 0.05, 0.05, 0.75));
            var kept = new List<bool>();
            MeshRobustRepair r = Repaired(m, kept);
            Assert.Equal(false, kept[1]);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            Assert.Equal("self-intersections", r.FallbackReason);
        }

        // the surface crosses itself without a fill too: no second try
        [Fact]
        public void WhereTheSurfaceCrossesItself_NoOtherFillIsTried()
        {
            DMesh3 m = Notched();
            MeshEditor.Append(m, MeshAutoRepairIntersectingFillTests.Block(0, 2, 1, 0.3, 0.3, 0.3));
            var kept = new List<bool>();
            Repaired(m, kept);
            Assert.DoesNotContain(false, kept);
        }

        // the other fills are clean, but they lie too far from what the open file encloses: the first result goes to the exact step as before, not to the grid
        [Theory]
        [MemberData(nameof(Frames))]
        public void WhereTheOtherFillsChangeTheVolume_TheExactStepRuns(Similarity f)
        {
            DMesh3 m = Notched(10);
            foreach (int v in new[] { 10, 13 })
                m.SetVertex(v, m.GetVertex(v) - new Vector3d(0, 0, 1));
            var kept = new List<bool>();
            MeshRobustRepair r = Repaired(Invariance.Transformed(m, f), kept);
            Assert.Equal(new[] { true, false }, kept);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            Assert.Equal("self-intersections", r.FallbackReason);
            // (the 22 triangles of the box, some of them cut, and the fill)
            Assert.InRange(r.Mesh.TriangleCount, 28, 40);
        }

        // a closed box with a hollow space beside the open one: the repair turns every closed part outward, so the second result has to follow the input's orientation as the first one does
        [Theory]
        [MemberData(nameof(Frames))]
        public void AHollowSpaceBesideTheHole_StaysHollow(Similarity f)
        {
            DMesh3 m = Notched(), inner = MeshAutoRepairIntersectingFillTests.Block(20, 2, 2, 2, 2, 2);
            inner.ReverseOrientation();
            MeshEditor.Append(m, MeshAutoRepairIntersectingFillTests.Block(20, 2, 2, 4, 4, 4));
            MeshEditor.Append(m, inner);
            MeshRobustRepair r = Repaired(Invariance.Transformed(m, f));
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            Assert.Equal("", r.FallbackReason);
            Assert.Equal(28 + 24, r.Mesh.TriangleCount);
            double solid(DMesh3 mesh) { return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x; }
            double side = f.Apply(new Vector3d(1, 0, 0)).Distance(f.Apply(Vector3d.Zero)), alone = solid(Repaired(Notched()).Mesh);
            Assert.Equal(1, solid(r.Mesh) / (side * side * side) / (alone + 512 - 64), 4);
        }
    }
}
