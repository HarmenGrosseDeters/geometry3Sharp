using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.HollowSpacesFilled and UnclearShellsFilled (#3248): the caller learns of every hollow space of the input that the result fills </summary>
    public class MeshRobustRepairHollowsTests
    {
        static DMesh3 Outward(DMesh3 m)
        {
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Box(double cx, double half, int n)
        {
            return Outward(new GridBox3Generator() { Box = new Box3d(new Vector3d(cx, 0, 0), new Vector3d(half, half, half)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh());
        }
        static DMesh3 Ball(double z, double radius, bool outward)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, 0.01, 0.02, z);
            Outward(m);
            if (outward == false) m.ReverseOrientation();
            return m;
        }
        static DMesh3 WithHoles(DMesh3 m)
        {
            m.RemoveTriangle(7);
            m.RemoveTriangle(31);
            return new DMesh3(m, true);
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static void Check(int filled, int unclear, MeshRobustRepair r)
        {
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(filled + " " + unclear, r.HollowSpacesFilled + " " + r.UnclearShellsFilled);
        }
        static bool Solid(DMesh3 m, double z)
        {
            return new DMeshAABBTree3(m, true).WindingNumber(new Vector3d(0.01, 0.02, z)) > 0.5;
        }

        [Fact]
        public void AHollowSpaceBelowTheCells_FilledByTheSolidify_IsReported()
        {
            // two hollow spaces, one far below a cell; the exact path keeps both
            Func<DMesh3> input = () => Joined(Box(0, 5, 6), Ball(2.5, 2, false), Ball(-2.5, 0.05, false), Box(5, 1, 3));
            var solidify = new MeshRobustRepair(input()) { ExactResolve = false, SolidifyResolution = 48 };
            for (int run = 0; run < 2; ++run) {
                solidify.Mesh = input();
                Check(1, 0, solidify);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, solidify.ResultPath);
                Assert.True(Solid(solidify.Mesh, -2.5) && Solid(solidify.Mesh, 2.5) == false);
            }
            var exact = new MeshRobustRepair(input());
            Check(0, 0, exact);
            Assert.False(Solid(exact.Mesh, -2.5) || Solid(exact.Mesh, 2.5));

            // the report does not outlive its run
            solidify.Mesh = Box(0, 1, 3);
            Check(0, 0, solidify);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void AShellThatRunsTheSameWay_IsReportedAsUnclear(bool holes, bool crossing)
        {
            DMesh3 outer = holes ? WithHoles(Box(0, 5, 6)) : Box(0, 5, 6);
            DMesh3 rest = crossing ? Box(5, 1, 3) : new DMesh3();
            var r = new MeshRobustRepair(Joined(outer, Ball(0.5, 3, true), rest));
            Check(0, 1, r);
            Assert.True(Solid(r.Mesh, 0.5));
            // (the count of before does not see it in a body with holes)
            Assert.Equal(holes ? 0 : 1, r.ComponentsFlippedByNesting);
            // the wall the right way round: hollow, nothing to report
            r.Mesh = Joined(outer, Ball(0.5, 3, false), rest);
            Check(0, 0, r);
            Assert.False(Solid(r.Mesh, 0.5));
        }

        [Fact]
        public void ABodyInAHollowSpace_ASheetAndAPartBeside_AreNotReported()
        {
            var sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(-4, -4, -4)), sheet.AppendVertex(new Vector3d(-2, -4, -4)), sheet.AppendVertex(new Vector3d(-4, -2, -3)));
            Check(0, 0, new MeshRobustRepair(Joined(Box(0, 5, 6), Ball(0.5, 3, false), Ball(0.5, 1, true), sheet, Box(5, 1, 3), Box(20, 1, 3))));
        }

        // an open triangle whose box holds the whole scene, so that every part is looked at
        static DMesh3 Diagonal()
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(new Vector3d(-9, -9, -9)), m.AppendVertex(new Vector3d(9, 9, 9)), m.AppendVertex(new Vector3d(9, 9, 8)));
            return m;
        }

        [Fact]
        public void OnlyWhatTheResultFills_IsCounted()
        {
            string Count(DMesh3 reading, DMesh3 result)
            {
                MeshRobustRepairHollows.Count(reading, result, out int filled, out int unclear);
                return filled + " " + unclear;
            }
            DMesh3 full = Box(0, 5, 2), hollow = Joined(Box(0, 5, 6), Ball(0.5, 3, false));
            Assert.Equal("1 0", Count(hollow, full));
            Assert.Equal("0 0", Count(hollow, hollow));
            Assert.Equal("0 1", Count(Joined(Box(0, 5, 6), Ball(0.5, 3, true)), full));
            Assert.Equal("0 0", Count(Joined(Box(0, 5, 6), Ball(0.5, 3, true)), hollow));
            // two solids that overlap by half, of either orientation: no shell inside the other
            DMesh3 half = Box(4.5, 1, 3), turned = new DMesh3(half);
            turned.ReverseOrientation();
            Assert.True(MeshRobustRepairHollows.HasInnerShell(Joined(Diagonal(), half)));
            foreach (DMesh3 part in new[] { half, turned })
                Assert.Equal("0 0", Count(Joined(Box(0, 4.5, 6), Diagonal(), part), Box(0, 9, 2)));
            // a body that leaves only a narrow gap in its hollow space: most points of the wall's box are in the body, which is solid by right
            DMesh3 narrow = Joined(hollow, Ball(0.5, 2.6, true));
            Assert.Equal("0 0", Count(narrow, narrow));
        }

        [Fact]
        public void InEveryFrame_AndSerial_TheSameCount()
        {
            DMesh3 input = Joined(WithHoles(Box(0, 5, 6)), Ball(2.5, 1.5, true), Ball(-2.5, 0.05, false), Box(5, 1, 3)), filled = Box(0, 5, 2);
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepairHollows.Count(Invariance.Transformed(input, sim), Invariance.Transformed(filled, sim), out int hollow, out int unclear);
                Assert.Equal(sim.Name + " 1 1", sim.Name + " " + hollow + " " + unclear);
            }
            MeshRobustRepairHollows.Count(input, filled, out int hollow1, out int unclear1, false);
            Assert.Equal("1 1", hollow1 + " " + unclear1);
            Assert.False(MeshRobustRepairHollows.HasInnerShell(Joined(Box(0, 1, 2), Box(3, 1, 2))));
            Assert.True(MeshRobustRepairHollows.HasInnerShell(input));
        }
    }
}
