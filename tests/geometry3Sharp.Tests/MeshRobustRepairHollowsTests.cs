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

        static void AssertClean(DMesh3 m)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(m.IsClosed());
            Assert.True(Invariance.AllFinite(m));
        }
        static DMesh3 TwoHollows()
        {
            return Joined(Box(0, 5, 6), Ball(2.5, 2, false), Ball(-2.5, 0.05, false), Box(5, 1, 3));
        }

        [Fact]
        public void AHollowSpaceBelowTheCells_FilledByTheSolidify_IsPutBack()
        {
            // two hollow spaces, one far below a cell; the exact path keeps both
            var r = new MeshRobustRepair(TwoHollows()) { ExactResolve = false, SolidifyResolution = 48, MeasureResultVolumeIoU = true };
            DMesh3 first = null;
            for (int run = 0; run < 2; ++run) {
                r.Mesh = TwoHollows();
                Check(0, 0, r);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
                Assert.True(r.HollowSpacesPutBack);
                Assert.False(Solid(r.Mesh, -2.5) || Solid(r.Mesh, 2.5));
                AssertClean(r.Mesh);
                first = first ?? new DMesh3(r.Mesh);
                Assert.Equal("", Invariance.Difference(first, r.Mesh));
            }
            var exact = new MeshRobustRepair(TwoHollows());
            Check(0, 0, exact);
            Assert.False(exact.HollowSpacesPutBack);
            Assert.False(Solid(exact.Mesh, -2.5) || Solid(exact.Mesh, 2.5));

            // the outputs do not outlive their run
            r.Mesh = Box(0, 1, 3);
            Check(0, 0, r);
            Assert.False(r.HollowSpacesPutBack);
        }

        [Fact]
        public void AHollowSpaceThatIsNotPutBack_IsRefused_OrReported()
        {
            var r = new MeshRobustRepair(TwoHollows()) { ExactResolve = false, SolidifyResolution = 48, NoHollowsPutBack = true };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled, r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.Equal(1, r.HollowSpacesFilled);
            Assert.True(Solid(r.Mesh, -2.5));
            r.Mesh = TwoHollows();
            r.RefuseFilledHollows = false;
            Check(1, 0, r);
            Assert.True(Solid(r.Mesh, -2.5) && Solid(r.Mesh, 2.5) == false);
        }

        [Fact]
        public void AWallThatTheCoarseResultCutsThrough_IsRefused_TheOthersArePutBack()
        {
            // a hollow ball 0.02 below the face, with cells of 0.8 at the crossing box: the solidify's face runs through it
            Func<DMesh3> input = () => Joined(Box(0, 5, 6), Ball(4.45, 0.5, false), Ball(-2.5, 0.05, false), Box(5, 1, 3));
            var r = new MeshRobustRepair(input()) { ExactResolve = false, SolidifyResolution = 14 };
            bool ok = r.Apply();
            Assert.False(ok, "V " + Invariance.Volume(r.Mesh));
            Assert.StartsWith(MeshRobustRepair.HollowFilled, r.ResultReason);
            Assert.True(r.HollowSpacesPutBack);
            Assert.Equal(1, r.HollowSpacesFilled);
            Assert.False(Solid(r.Mesh, -2.5));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        [Fact]
        public void TheAlphaWrap_GetsTheHollowSpaceBack()
        {
            var r = new MeshRobustRepair(Joined(Box(0, 5, 6), Ball(0.5, 1.5, false), Box(5, 1, 3))) { ExactResolve = false, SkipSolidifyForTests = true, WrapRelativeAlpha = 15 };
            Check(0, 0, r);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.True(r.HollowSpacesPutBack);
            Assert.False(Solid(r.Mesh, 0.5));
            AssertClean(r.Mesh);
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
                MeshRobustRepairHollows.Count(reading, reading, result, out int filled, out int unclear);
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

        static DMesh3 PutBack(DMesh3 input, DMesh3 result)
        {
            return MeshRobustRepairHollows.WithWalls(input, input, result, true, () => false);
        }

        [Fact]
        public void TheBodyInAHollowSpace_AndTheHollowSpaceInIt_ArePutBackToo()
        {
            // body, hollow space, a body in it with its own hollow space
            DMesh3 input = Joined(Box(0, 5, 6), Ball(0.5, 3, false), Ball(0.5, 2, true), Ball(0.5, 1, false)), back = PutBack(input, Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 9);
            foreach (var p in new[] { (4.5, true), (3.0, false), (2.0, true), (0.5, false) })
                Assert.Equal(p.Item2, Solid(back, p.Item1));
        }

        [Fact]
        public void WhatTheResultHasInTheHollowSpace_Goes()
        {
            // the result has a hollow space of a third of the volume; or the wall itself, turned outward
            DMesh3 input = Joined(Box(0, 5, 6), Ball(0.5, 3, false));
            foreach (DMesh3 left in new[] { Ball(0.5, 1.5, false), Ball(0.5, 3, true) }) {
                DMesh3 back = PutBack(input, Joined(Box(0, 5, 2), left));
                AssertClean(back);
                Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 9);
            }
            // nothing to do; the result is smaller than the hollow space; it has a part that reaches into the hollow space
            Assert.Null(PutBack(input, Joined(Box(0, 5, 2), Ball(0.5, 2.9, false))));
            Assert.Null(PutBack(input, Box(0, 2.5, 2)));
            Assert.Null(PutBack(input, Joined(Box(0, 5, 2), Box(3, 1, 2))));
        }

        [Fact]
        public void AWallWithHolesAndDoubledTriangles_IsRepairedByItself()
        {
            // the triangle modelled twice, beside a missing one, is a loose piece of the welded reading
            DMesh3 wall = Ball(0.5, 3, false), open = new DMesh3(wall);
            open.RemoveTriangle(7);
            open = new DMesh3(open, true);
            DMesh3 input = Joined(Box(0, 5, 6), open), back = PutBack(input, Box(0, 5, 2));
            AssertClean(back);
            Assert.InRange(Invariance.Volume(back), 1000 + Invariance.Volume(wall) - 1e-9, 1000 + 0.95 * Invariance.Volume(wall));
        }

        [Fact]
        public void TheLoosePiecesOfAWall_CloseItsHole_AsTheInputHasIt()
        {
            // the triangles at the ball's top (all of its cap) are pieces of their own, as the welded reading leaves them where one is modelled twice: with them the wall
            // is whole, without them its hole is closed by a flat fill
            DMesh3 wall = Ball(0.5, 3, false), rest = new DMesh3(wall), caps = new DMesh3();
            foreach (int t in wall.TriangleIndices().Where(t => wall.GetTriCentroid(t).z > 2.9).ToArray()) {
                rest.RemoveTriangle(t);
                Vector3d a = Vector3d.Zero, b = a, c = a;
                wall.GetTriVertices(t, ref a, ref b, ref c);
                for (int twice = 0; twice < 2; ++twice)
                    caps.AppendTriangle(caps.AppendVertex(a), caps.AppendVertex(b), caps.AppendVertex(c));
            }
            Assert.InRange(caps.TriangleCount, 8, 40);
            DMesh3 back = PutBack(Joined(Box(0, 5, 6), new DMesh3(rest, true), caps), Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(1000 + Invariance.Volume(wall), Invariance.Volume(back), 9);
        }

        [Fact]
        public void AClosedWallThatCrossesItself_IsRepaired()
        {
            // a vertex of the ball pulled through the other side
            DMesh3 wall = Ball(0.5, 2, false);
            int top = wall.VertexIndices().OrderByDescending(v => wall.GetVertex(v).z).First();
            wall.SetVertex(top, new Vector3d(0.01, 0.02, -2.5));
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(wall));
            DMesh3 back = PutBack(Joined(Box(0, 5, 6), wall), Box(0, 5, 2));
            AssertClean(back);
            Assert.False(new DMeshAABBTree3(back, true).WindingNumber(new Vector3d(1.5, 0.02, 0.5)) > 0.5);
        }

        [Theory]
        [InlineData(0, 5, 0)]
        [InlineData(5, 11, 4)]
        public void ACubeWithTwoTrianglesMissing_AsAWall_IsPutBack(int a, int b, double off)
        {
            // the open cube's own volume (each loop capped from its centroid) differs from 64 by more than 1 %. The first is closed as it was; for the second the fill of
            // the holes crosses itself, and the solidify cuts the corner a little (off: at most)
            DMesh3 wall = Box(0, 2, 2);
            wall.RemoveTriangle(a);
            wall.RemoveTriangle(b);
            wall.ReverseOrientation();
            DMesh3 back = PutBack(Joined(Box(0, 5, 6), new DMesh3(wall, true)), Box(0, 5, 2));
            AssertClean(back);
            Assert.InRange(1000 - Invariance.Volume(back), 64 - off - 1e-9, 64 + 1e-9);
        }

        [Fact]
        public void TrianglesOfAWallModelledTwice_CountOnce()
        {
            // every third triangle is loose beside its hole, twice: a soup with the doubles comes back with 58.7 of 64
            DMesh3 wall = Box(0, 2, 3), twice = new DMesh3();
            wall.ReverseOrientation();
            foreach (int t in wall.TriangleIndices().Where(t => t % 3 == 1).ToArray()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                wall.GetTriVertices(t, ref a, ref b, ref c);
                for (int k = 0; k < 2; ++k)
                    twice.AppendTriangle(twice.AppendVertex(a), twice.AppendVertex(b), twice.AppendVertex(c));
                wall.RemoveTriangle(t);
            }
            DMesh3 back = PutBack(Joined(Box(0, 5, 6), new DMesh3(wall, true), twice), Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(1000 - 64, Invariance.Volume(back), 9);
        }

        [Fact]
        public void ADentWhoseTopLiesInThePlaneOfTheFace_IsCutOut()
        {
            // the wall of the space meets the face of the body, so it cannot just be added; a closed space with a body in it, beside it, is put back as before
            Func<DMesh3> dent = () => {
                DMesh3 m = Box(0, 1, 2);
                m.ReverseOrientation();
                MeshTransforms.Translate(m, 0.3, 0.2, 4);
                return m;
            };
            DMesh3 input = Joined(Box(0, 5, 6), dent(), Ball(-2.5, 1.5, false), Ball(-2.5, 0.5, true));
            double expected = Invariance.Volume(input);
            DMesh3 back = PutBack(input, Box(0, 5, 2)), first = null;
            AssertClean(back);
            Assert.Equal(expected, Invariance.Volume(back), 9);
            Assert.False(Solid(back, 4) || Solid(back, -1.5));
            Assert.True(Solid(back, -2.5));
            // a body in the dent itself stays, and the whole repair gives the same in every frame
            DMesh3 withBody = Joined(Box(0, 5, 6), dent(), Ball(4, 0.5, true));
            back = PutBack(withBody, Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(withBody), Invariance.Volume(back), 9);
            foreach (Similarity sim in Similarity.All()) {
                if (sim.IsExact == false)
                    continue;       // (turned, the faces lie in one plane only within the rounding)
                DMesh3 m = Invariance.MappedBack(PutBack(Invariance.Transformed(input, sim), Invariance.Transformed(Box(0, 5, 2), sim)), sim);
                first = first ?? m;
                Assert.Equal("", Invariance.Difference(first, m));
            }
        }

        [Fact]
        public void TheBodyInAHollowSpaceThatTheResultKept_IsNotAddedAgain()
        {
            DMesh3 kept = Joined(Ball(2.5, 1.5, false), Ball(2.5, 0.5, true));
            DMesh3 input = Joined(Box(0, 5, 6), kept, Ball(-2.5, 1, false)), back = PutBack(input, Joined(Box(0, 5, 2), kept));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 9);
        }

        [Fact]
        public void AResultRefusedForAnotherReason_StillCountsItsHollowSpaces()
        {
            // the repair drops a separate small ball too
            var r = new MeshRobustRepair(Joined(Box(0, 5, 6), Ball(-2.5, 0.05, false), Ball(9, 0.3, true))) { RepairF = (m) => Box(0, 5, 2), NoHollowsPutBack = true };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled + "; " + MeshRobustRepair.LostSeparatePart, r.ResultReason);
            Assert.Equal(1, r.HollowSpacesFilled);
        }

        // a gap across the body, tilted: it fills almost nothing of its box, so points drawn in the box miss it
        [Theory]
        [InlineData(1e-3, false)]
        [InlineData(1e-6, false)]
        [InlineData(1e-6, true)]
        public void AThinTiltedGap_IsSeen_AndPutBack(double thickness, bool sameWay)
        {
            DMesh3 gap = Outward(new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, thickness / 2)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh());
            MeshTransforms.Rotate(gap, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 0.5).Normalized, 40));
            if (sameWay == false) gap.ReverseOrientation();
            DMesh3 body = Box(0, 5, 4), input = Joined(body, gap);
            MeshRobustRepairHollows.Count(input, input, body, out int filled, out int unclear);
            Assert.Equal(sameWay ? "0 1" : "1 0", filled + " " + unclear);
            MeshRobustRepairHollows.Count(input, input, input, out filled, out unclear);
            Assert.Equal(sameWay ? "0 1" : "0 0", filled + " " + unclear);
            if (sameWay)
                return;
            DMesh3 back = MeshRobustRepairHollows.WithWalls(input, input, body, true, () => false);
            AssertClean(back);
            Assert.Equal(1000 - 16 * thickness, Invariance.Volume(back), 9);
            Assert.Equal(input.TriangleCount, back.TriangleCount);
        }

        [Fact]
        public void InEveryFrame_TheSameResult_WithTheWallsPutBack()
        {
            DMesh3 first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(TwoHollows(), sim)) { ExactResolve = false, SolidifyResolution = 48 };
                Assert.True(r.Apply(), sim.Name);
                Assert.True(r.HollowSpacesPutBack, sim.Name);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.False(Solid(back, -2.5) || Solid(back, 2.5));
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        [Fact]
        public void AWallThatTheReadingTurns_CountsAsTheInputHasIt()
        {
            // the reading lacks a third of the body's triangles and has the wall turned outward: its winding number around the wall is about 0.65 and says nothing
            DMesh3 body = Box(0, 5, 3), full = Box(0, 5, 2);
            foreach (int t in body.TriangleIndices().Where(t => t % 3 == 0).ToArray())
                body.RemoveTriangle(t);
            DMesh3 given = Joined(Box(0, 5, 3), Ball(0.5, 2, false)), reading = Joined(new DMesh3(body, true), Ball(0.5, 2, true));
            MeshRobustRepairHollows.Count(reading, reading, full, out int filled, out int unclear);
            Assert.Equal("0 0", filled + " " + unclear);
            MeshRobustRepairHollows.Count(reading, given, full, out filled, out unclear);
            Assert.Equal(1, filled);
        }

        [Fact]
        public void InEveryFrame_AndSerial_TheSameCount()
        {
            DMesh3 input = Joined(WithHoles(Box(0, 5, 6)), Ball(2.5, 1.5, true), Ball(-2.5, 0.05, false), Box(5, 1, 3)), filled = Box(0, 5, 2);
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepairHollows.Count(Invariance.Transformed(input, sim), Invariance.Transformed(input, sim), Invariance.Transformed(filled, sim), out int hollow, out int unclear);
                Assert.Equal(sim.Name + " 1 1", sim.Name + " " + hollow + " " + unclear);
            }
            MeshRobustRepairHollows.Count(input, input, filled, out int hollow1, out int unclear1, false);
            Assert.Equal("1 1", hollow1 + " " + unclear1);
            Assert.False(MeshRobustRepairHollows.HasInnerShell(Joined(Box(0, 1, 2), Box(3, 1, 2))));
            Assert.True(MeshRobustRepairHollows.HasInnerShell(input));
        }
    }
}
