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
            var r = new MeshRobustRepair(TwoHollows()) { WrapInput = MeshRobustRepair.InputWraps.None, ExactResolve = false, SolidifyResolution = 48, NoHollowsPutBack = true };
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
            var r = new MeshRobustRepair(input()) { WrapInput = MeshRobustRepair.InputWraps.None, ExactResolve = false, SolidifyResolution = 14 };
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

        static string Count(DMesh3 reading, DMesh3 result)
        {
            MeshRobustRepairHollows.Count(reading, reading, result, out int filled, out int unclear);
            return filled + " " + unclear;
        }

        [Fact]
        public void OnlyWhatTheResultFills_IsCounted()
        {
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

        // the walls that the repair turns outward come back as bodies, and its rounding may move them by 1e-5 of the mesh. Beside a small wall that is more than 1e-6 of the wall:
        // the body stayed, crossed the wall that was put back, and the result was refused (#4098)
        [Fact]
        public void ASmallWallThatTheRepairTurnedAndMoved_IsPutBack()
        {
            DMesh3 input = Joined(Box(0, 5, 6), Ball(2.5, 2, false), Ball(-2.5, 0.05, false));
            double size = input.CachedBounds.DiagonalLength;
            foreach ((double moved, bool fits) in new[] { (0.0, true), (3e-6, true), (1e-4, false) }) {
                DMesh3 back = PutBack(input, Joined(Box(0, 5, 2), Ball(2.5, 2, true), Moved(Ball(-2.5, 0.05, true), moved * size)));
                AssertClean(back);
                // (what lies too far off for the rounding stays: the space is not put back, but the other one is)
                Assert.Equal(fits, Math.Abs(Invariance.Volume(back) - Invariance.Volume(input)) < 1e-6);
                Assert.False(Solid(back, 2.5));
                Assert.Equal(fits == false, Solid(back, -2.5));
            }
            // two copies of it, both moved: which one is the wall is not known, so both stay. With one of them turned, the other one would fill the space
            DMesh3 one = Moved(Ball(-2.5, 0.05, true), 3e-6 * size), other = Moved(Ball(-2.5, 0.04999, true), 3e-6 * size);
            foreach (DMesh3 two in new[] { Joined(one, other), Joined(other, one) }) {
                DMesh3 back = PutBack(input, Joined(Box(0, 5, 2), Ball(2.5, 2, true), two));
                Assert.Equal(Invariance.Volume(Joined(Box(0, 5, 2), Ball(2.5, 2, false), two)), Invariance.Volume(back), 9);
            }
        }
        // what the rounding moved it away from crosses the wall as the file has it: here the wall below it
        [Fact]
        public void ASmallWallThatTheRepairMovedOffAnother_StaysWhereItIsNow()
        {
            DMesh3 input = Joined(Box(0, 5, 6), Ball(2.5, 2, false), Ball(-2.5, 0.05, false), Ball(-2.4 - 2e-5, 0.05, false));
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(input));
            DMesh3 result = Joined(Box(0, 5, 2), Ball(2.5, 2, true), Ball(-2.5, 0.05, true), Ball(-2.4 + 3e-5, 0.05, true)), back = PutBack(input, result);
            AssertClean(back);
            Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 9);
        }
        // every other vertex moved to and fro along x
        static DMesh3 Moved(DMesh3 m, double by)
        {
            foreach (int v in m.VertexIndices().ToArray())
                m.SetVertex(v, m.GetVertex(v) + (v % 2 == 0 ? by : -by) * Vector3d.AxisX);
            return m;
        }

        // a part that lies on a thin wall everywhere but does not cover it, and one that covers it but reaches further, are not the wall
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AShorterOrLongerPlateOnAThinWall_IsNoCopyOfIt(bool longer)
        {
            DMesh3 around = Joined(Box(0, 5, 6), Ball(2.5, 2, false)), wide = Bar(new Vector3d(0, 0, -2.5), new Vector3d(1, 1, 1e-4)), narrow = Bar(new Vector3d(-0.4, 0, -2.5 + 5e-5), new Vector3d(0.5, 0.9, 1e-4));
            DMesh3 wall = longer ? narrow : wide, plate = longer ? wide : narrow;
            wall.ReverseOrientation();
            Assert.Equal(wall.TriangleCount, plate.TriangleCount);
            DMesh3 back = PutBack(Joined(around, wall), Joined(Box(0, 5, 2), Ball(2.5, 2, true), plate));
            Assert.Equal(Invariance.Volume(around) + Invariance.Volume(plate), Invariance.Volume(back), 9);
        }

        // the outside of a thin shell is as near to the wall as a moved copy of it, but it stays where the wall fits as it is
        [Fact]
        public void TheOutsideOfAThinShell_IsNoCopyOfItsWall()
        {
            DMesh3 input = Joined(Ball(0, 3.0001, true), Ball(0, 3, false), Ball(9, 1, true)), back = PutBack(input, Joined(Ball(0, 3.0001, true), Ball(9, 1, true)));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 9);
            // also beside a wall whose copy was moved: each is tried by itself then
            input = Joined(Ball(20, 3.0001, true), Ball(20, 3, false), Box(0, 5, 6), Ball(-2.5, 0.05, false));
            back = PutBack(input, Joined(Ball(20, 3.0001, true), Box(0, 5, 2), Moved(Ball(-2.5, 0.05, true), 3e-6 * input.CachedBounds.DiagonalLength)));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 6);
        }

        // a thin ball that nearly fills a small hollow space: the wall around the ball, which the result has kept, is as near to the ball's own wall as a moved copy. Turned, it would fill the space
        [Theory]
        [InlineData(0.05, 1e-4, 1e-6)]
        [InlineData(0.01, 1e-5, 3e-7)]
        public void AThinBallInASmallHollowSpace_IsNoCopyOfItsWall(double radius, double gap, double thickness)
        {
            DMesh3 input = Joined(Box(0, 5, 2), Ball(1, radius, false), Ball(1, radius - gap, true), Ball(1, radius - gap - thickness, false), Box(5, 1, 3));
            var r = new MeshRobustRepair(input);
            Check(0, 0, r);
            AssertClean(r.Mesh);
            Assert.False(Solid(r.Mesh, 1));
            Assert.True(Solid(r.Mesh, 2));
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
            var r = new MeshRobustRepair(Joined(Box(0, 5, 6), Ball(-2.5, 0.05, false), Ball(9, 0.3, true))) { WrapInput = MeshRobustRepair.InputWraps.None, RepairF = (m) => Box(0, 5, 2), NoHollowsPutBack = true };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled + "; " + MeshRobustRepair.LostSeparatePart, r.ResultReason);
            Assert.Equal(1, r.HollowSpacesFilled);
        }

        // a call that failed before gets nothing back: its result stays as it is
        [Fact]
        public void AFailedCall_GetsNoWallsBack()
        {
            Func<DMesh3> filled = () => Joined(Box(0, 5, 2), Ball(1e7, 1, true));
            var r = new MeshRobustRepair(Joined(Box(0, 5, 6), Ball(-2.5, 0.5, false), Ball(1e7, 1, true))) { WrapInput = MeshRobustRepair.InputWraps.None, RepairF = (m) => filled(), ForceLostPartForTests = (alpha) => true };
            Assert.False(r.Apply());
            Assert.StartsWith(MeshRobustRepair.HollowFilled + "; scale disparity", r.ResultReason);
            Assert.False(r.HollowSpacesPutBack);
            Assert.True(Solid(r.Mesh, -2.5));
        }

        // every triangle with corners of its own
        static DMesh3 Loose(DMesh3 m)
        {
            var loose = new DMesh3();
            foreach (int t in m.TriangleIndices())
                loose.AppendTriangle(loose.AppendVertex(m.GetTriVertex(t, 0)), loose.AppendVertex(m.GetTriVertex(t, 1)), loose.AppendVertex(m.GetTriVertex(t, 2)));
            return loose;
        }

        static DMesh3 Reversed(DMesh3 m)
        {
            m.ReverseOrientation();
            return m;
        }
        static bool MergeCoincidentEdges(DMesh3 m)
        {
            return new gs.MergeCoincidentEdges(m).Apply() && m.IsClosed();
        }
        static DMesh3 Bar(Vector3d center, Vector3d half)
        {
            return Outward(new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh());
        }

        // a file with two-sided surfaces: the second shell runs against the first and lies on it, nothing is between them
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ABodyStoredWithTwoSides_IsNoHollowSpace(int which)
        {
            DMesh3 input = which == 0 ? Joined(Box(0, 5, 6), Reversed(Box(0, 5, 6)))
                : which == 1 ? Joined(Box(0, 5, 6), Reversed(Box(0, 5, 4)))
                : which == 2 ? Joined(Ball(0, 5, true), Ball(0, 5, false))
                : Joined(Box(0, 5, 6), Box(20, 2, 3), Reversed(Box(20, 2, 3)));
            double volume = which == 2 ? Invariance.Volume(Ball(0, 5, true)) : which == 3 ? 1064 : 1000;
            var r = new MeshRobustRepair(new DMesh3(input));
            Check(0, 0, r);
            Assert.False(r.HollowSpacesPutBack);
            AssertClean(r.Mesh);
            Assert.Equal(volume, Invariance.Volume(r.Mesh), 6);
            foreach (bool wrap in new[] { false, true }) {
                r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, ExactResolve = false, SolidifyResolution = 32, SkipSolidifyForTests = wrap, WrapRelativeAlpha = 15 };
                r.RepairF = m => new DMesh3();      // (no result of its own: the fallbacks)
                r.Apply();
                Assert.Equal(0, r.HollowSpacesFilled);
                if (r.Mesh.TriangleCount > 0)
                    Assert.False(r.HollowSpacesPutBack);
            }
        }

        // the other side has holes too: 7 of 10 triangles of it are enough
        [Fact]
        public void ABodyStoredWithTwoSides_TheOtherWithHoles_IsNoHollowSpace()
        {
            for (int seed = 0; seed < 10; ++seed) {
                var rnd = new Random(seed);
                DMesh3 other = Box(0, 5, 3);
                foreach (int t in other.TriangleIndices().OrderBy(_ => rnd.Next()).Take(other.TriangleCount / 5).ToArray())
                    other.RemoveTriangle(t);
                DMesh3 input = Joined(new DMesh3(other, true), Reversed(Box(0, 5, 3)));
                MeshRobustRepairHollows.Count(input, input, Box(0, 5, 2), out int filled, out _);
                Assert.Equal(0, filled);
            }
        }

        // a ball in a hollow space: twice, with two sides, and two that cross. put_back alone would drop them
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(0.3)]
        [InlineData(0.8)]
        [InlineData(1.5)]
        public void BodiesInAHollowSpaceThatAreThereTwiceOrCross_AreKept(double apart)
        {
            DMesh3 around = Joined(Box(0, 5, 6), Ball(0.5, 3, false));
            DMesh3 second = apart == 1 ? Ball(0, 1, false) : Ball(apart, 1, true);
            DMesh3 back = PutBack(Joined(around, Ball(0, 1, true), second), Box(0, 5, 2));
            AssertClean(back);
            double empty = Invariance.Volume(around), ball = Invariance.Volume(Ball(0, 1, true)), h = 1 - apart / 2;
            // (what the two balls have in common: two caps of height h)
            double common = apart == 0 || apart == 1 ? ball : 2 * Math.PI * h * h * (1 - h / 3) * ball / (4 * Math.PI / 3);
            Assert.InRange(Invariance.Volume(back), empty + 2 * ball - common - 0.05 * ball, empty + 2 * ball - common + 0.05 * ball);
        }

        // an island with a hollow space of its own and a body in that, beside a pillar: the exact cut keeps each of them
        [Fact]
        public void ABodyInAHollowSpaceOfTheIsland_BesideAPillar_IsKept()
        {
            DMesh3 pillar = Bar(new Vector3d(2.5, 0, 0), new Vector3d(0.2, 0.2, 4.5)), island = Joined(Ball(0, 1.5, true), Ball(0, 1, false), Ball(0, 0.5, true));
            DMesh3 around = Joined(Box(0, 5, 6), Reversed(Box(0, 4, 3)));
            DMesh3 back = PutBack(Joined(around, pillar, island), Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(around) + Invariance.Volume(island) + 0.4 * 0.4 * 8, Invariance.Volume(back), 6);
        }

        // a space with a pillar whose island has a space with a pillar of its own: both walls in one cut
        [Fact]
        public void APillarInTheSpace_AndOneInTheSpaceOfTheIsland_AreKept()
        {
            DMesh3 around = Joined(Box(0, 5, 6), Reversed(Box(0, 4, 3))), island = Joined(Box(0, 2, 3), Reversed(Box(0, 1, 3)));
            DMesh3 pillar = Bar(new Vector3d(3, 0, 0), new Vector3d(0.2, 0.2, 4.5)), inner = Bar(new Vector3d(0.3, 0, 0), new Vector3d(0.2, 0.2, 1.5));
            DMesh3 back = PutBack(Joined(around, island, pillar, inner), Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(around) + Invariance.Volume(island) + 0.4 * 0.4 * (8 + 2), Invariance.Volume(back), 6);
        }

        // two bodies that cross, in the space of an island beside a pillar: both walls are in one cut, the space of the island is empty beside the bodies only
        [Fact]
        public void TwoBodiesThatCross_InTheSpaceOfTheIsland_BesideAPillar_AreKept()
        {
            DMesh3 around = Joined(Box(0, 5, 6), Reversed(Box(0, 4, 3))), island = Joined(Box(0, 2, 3), Reversed(Box(0, 1.5, 3)));
            DMesh3 pillar = Bar(new Vector3d(3, 0, 0), new Vector3d(0.2, 0.2, 4.5));
            DMesh3 one = Bar(new Vector3d(-0.3, 0, 0), new Vector3d(0.5, 0.5, 0.5)), two = Bar(new Vector3d(0.3, 0.1, 0.05), new Vector3d(0.5, 0.45, 0.4));
            DMesh3 back = PutBack(Joined(around, island, pillar, one, two), Box(0, 5, 2));
            AssertClean(back);
            double bodies = 1 + 0.9 * 0.8 - 0.4 * 0.85 * 0.8;       // (without what they have in common)
            Assert.Equal(Invariance.Volume(around) + Invariance.Volume(island) + 0.4 * 0.4 * 8 + bodies, Invariance.Volume(back), 6);
        }

        // a pillar that goes into the island: the island is a part of the cut then, and in it only once, else its own space is filled
        [Fact]
        public void AnIslandWithASpace_ThatAPillarGoesInto_KeepsItsSpace()
        {
            DMesh3 around = Joined(Box(0, 5, 6), Reversed(Box(0, 4, 3))), island = Joined(Box(0, 2, 3), Reversed(Box(0, 1, 3)));
            DMesh3 pillar = Bar(new Vector3d(1.3, 0, 2.95), new Vector3d(0.6, 0.6, 1.75));        // (from 1.2 to 4.7: 0.8 of it is in the island)
            DMesh3 back = PutBack(Joined(around, island, pillar), Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(around) + Invariance.Volume(island) + 1.2 * 1.2 * 2, Invariance.Volume(back), 6);
        }

        // the same hole, seen from a body in the space: the winding numbers of space and body alone cancel, but it runs outward in a wall that runs inward
        [Fact]
        public void ABodyInTheSpaceOfABodyWithALargeHole_IsNoHollowSpace()
        {
            DMesh3 outer = Box(0, 5, 2);
            foreach (int t in outer.TriangleIndices().ToArray())
                if (outer.GetTriNormal(t).z > -0.5 && outer.GetTriNormal(t).x > -0.5) outer.RemoveTriangle(t);      // (two of six faces stay)
            outer = new DMesh3(outer, true);
            DMesh3 body = Ball(3, 1, true), input = Joined(outer, Reversed(Box(0, 4.5, 4)), body);
            Assert.Equal("0 0", Count(input, Joined(Box(0, 5, 2), Reversed(Box(0, 4.5, 4)), body)));
            // (turned alone, without the wall around it, it is one)
            input = Joined(Box(0, 5, 2), Ball(3, 1, false));
            Assert.Equal("1 0", Count(input, Box(0, 5, 2)));
        }

        // the body around two spaces has a large hole, so its winding number at the wall is small: it is still no solid in the space, which it would fill, and the kept space with it
        [Fact]
        public void TheBodyAroundWithALargeHole_IsNoSolidInTheSpace()
        {
            // (two triangles missing, in every pair; where they meet at an edge of the body, its winding number at the corner of the wall is about 1/4)
            DMesh3 kept = Ball(-4.2, 0.5, false), filled = Reversed(Outward(new GridBox3Generator() { Box = new Box3d(new Vector3d(0, 0, 0.7), new Vector3d(4.8, 4.8, 4.1)),
                EdgeVertices = 8, NoSharedVertices = false }.Generate().MakeDMesh()));
            int seen = 0;
            for (int pair = 0; pair < 144; ++pair) {
                if (pair / 12 >= pair % 12)
                    continue;
                DMesh3 body = Box(0, 5, 2);
                body.RemoveTriangle(pair / 12);
                body.RemoveTriangle(pair % 12);
                DMesh3 back = PutBack(Joined(new DMesh3(body, true), kept, filled), Joined(Box(0, 5, 2), kept));
                if (back == null)
                    continue;       // (the hole is so near that the space is no space for the check)
                ++seen;
                AssertClean(back);
                Assert.Equal(1000 + Invariance.Volume(kept) + Invariance.Volume(filled), Invariance.Volume(back), 6);
            }
            Assert.InRange(seen, 30, 66);
        }

        // the body in the space is almost all space itself: random points in it miss its wall
        [Theory]
        [InlineData(0.5)]
        [InlineData(0.8)]
        [InlineData(0.9)]
        [InlineData(0.95)]
        [InlineData(0.98)]
        public void ABodyWithAThinWall_InAHollowSpace_IsKept(double inner)
        {
            foreach (bool ball in new[] { false, true }) {
                Func<double, bool, DMesh3> shape = (r, outward) => ball ? Ball(0.5, r, outward) : outward ? Box(0.1, r, 4) : Reversed(Box(0.1, r, 4));
                foreach (bool pillar in new[] { false, true }) {        // (with a pillar: by the exact cut)
                    DMesh3 input = Joined(Box(0, 5, 6), shape(3.5, false), shape(2, true), shape(2 * inner, false));
                    double expected = Invariance.Volume(input);
                    if (pillar) {
                        if (ball) continue;
                        MeshEditor.Append(input, Bar(new Vector3d(3, 0, 0), new Vector3d(0.2, 0.2, 4)));
                        expected += 0.4 * 0.4 * 7;
                    }
                    DMesh3 back = PutBack(input, Box(0, 5, 2));
                    AssertClean(back);
                    Assert.Equal(expected, Invariance.Volume(back), 6);
                }
            }
        }

        // the two sides of a body in the space have a hole each at the same place, so the weld joins them there: one closed component that encloses nothing
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ABodyWhoseTwoSidesTheWeldJoined_InAHollowSpace_IsKept(bool pillar)
        {
            DMesh3 side = Box(0.1, 1.5, 3), other = Reversed(Box(0.1, 1.5, 3));
            side.RemoveTriangle(5);
            other.RemoveTriangle(5);
            DMesh3 body = Joined(new DMesh3(side, true), new DMesh3(other, true));
            Assert.True(MergeCoincidentEdges(body));
            Assert.Equal(0, Invariance.Volume(body), 9);
            body = new DMesh3(body, true);
            for (int seed = 0; seed < 4; ++seed) {
                // (in any order: the first copy of a triangle is once of the one side, once of the other)
                var rnd = new Random(seed);
                var mixed = new DMesh3();
                foreach (int vid in body.VertexIndices())
                    mixed.AppendVertex(body.GetVertex(vid));
                foreach (int t in body.TriangleIndices().OrderBy(_ => rnd.Next()).ToArray())
                    Assert.True(mixed.AppendTriangle(body.GetTriangle(t)) >= 0);
                DMesh3 input = Joined(Box(0, 5, 6), Reversed(Box(0, 3.5, 4)), mixed);
                if (pillar)
                    MeshEditor.Append(input, Bar(new Vector3d(2.5, 0, 0), new Vector3d(0.2, 0.2, 4)));
                DMesh3 back = PutBack(input, Box(0, 5, 2));
                AssertClean(back);
                // (the hole is at an edge of the box, and its fill cuts the edge off, or one triangle more)
                double expected = 1000 - 343 + 27 + (pillar ? 0.4 * 0.4 * 7 : 0);
                Assert.InRange(Invariance.Volume(back), expected - 0.6, expected + 1e-9);
                // in the material it is no hollow space
                input = Joined(Box(0, 5, 6), mixed);
                MeshRobustRepairHollows.Count(input, input, Box(0, 5, 2), out int filled, out _);
                Assert.Equal(0, filled);
            }
        }

        // the reading lost one side of a small body in the material: the other side looks like the wall of a space, but the file as given is solid there
        [Fact]
        public void WhatTheFileAsGivenHasSolid_IsNoHollowSpace()
        {
            DMesh3 reading = Joined(Box(0, 5, 6), Ball(1, 2, false)), given = Joined(reading, Ball(1, 2, true));
            MeshRobustRepairHollows.Count(reading, given, Box(0, 5, 2), out int filled, out _);
            Assert.Equal(0, filled);
            Assert.Null(MeshRobustRepairHollows.WithWalls(reading, given, Box(0, 5, 2), true, () => false));
            MeshRobustRepairHollows.Count(reading, reading, Box(0, 5, 2), out filled, out _);
            Assert.Equal(1, filled);
            // solid in the file as given, but without another side of the wall there: no evidence against the space
            MeshRobustRepairHollows.Count(reading, Box(0, 5, 6), Box(0, 5, 2), out filled, out _);
            Assert.Equal(1, filled);
        }

        // a pipe in a beam of loose sheets, which the reading has turned inside out: the numbers of the two cancel out, but the pipe runs outward and the file as given is solid there
        [Fact]
        public void ABodyInABodyThatTheReadingTurned_IsNoHollowSpace()
        {
            DMesh3 body = Box(0, 5, 6), turned = Reversed(Box(0, 5, 6)), pipe = Ball(1, 2, true), result = Box(0, 5, 2);
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3> at = m => Invariance.Transformed(m, sim);
                DMesh3 reading = at(Joined(turned, pipe)), given = at(Joined(body, turned, pipe));
                MeshRobustRepairHollows.Count(reading, given, at(result), out int filled, out _);
                Assert.True(filled == 0, sim.ToString());
                Assert.Null(MeshRobustRepairHollows.WithWalls(reading, given, at(result), true, () => false));
                // (the file as given is empty there: a hollow space of a body that is stored inside out)
                MeshRobustRepairHollows.Count(reading, reading, at(result), out filled, out _);
                Assert.True(filled == 1, sim.ToString());
            }
        }

        // a body stored inside out with a hollow space whose wall is stored twice: the file as given says 1 in the space, as in a body
        [Fact]
        public void AWallStoredTwiceInAnInsideOutBody_IsAHollowSpace()
        {
            DMesh3 turned = Reversed(Box(0, 5, 6)), wall = Ball(1, 2, true), result = Box(0, 5, 2);
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3> at = m => Invariance.Transformed(m, sim);
                DMesh3 reading = at(Joined(turned, wall)), given = at(Joined(turned, wall, wall));
                MeshRobustRepairHollows.Count(reading, given, at(result), out int filled, out _);
                Assert.True(filled == 1, sim.ToString());
                DMesh3 back = MeshRobustRepairHollows.WithWalls(reading, given, at(result), true, () => false);
                Assert.True(back != null && MeshRobustRepair.NotCleanReason(back, true) == "", sim.ToString());
                MeshRobustRepairHollows.Count(reading, given, back, out filled, out _);
                Assert.True(filled == 0, sim.ToString());
            }
        }

        // the weld may have moved the vertices of the one side a little: the other side is then beside it, not on it
        [Fact]
        public void TheOtherSideALittleBesideTheWall_IsTheOtherSide()
        {
            DMesh3 reading = Joined(Box(0, 5, 6), Ball(1, 2, false)), other = Ball(1, 2, true);
            var rnd = new Random(3);
            foreach (int vid in other.VertexIndices())
                other.SetVertex(vid, other.GetVertex(vid) + 1e-3 * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepairHollows.Count(Invariance.Transformed(reading, sim), Invariance.Transformed(Joined(reading, other), sim), Invariance.Transformed(Box(0, 5, 2), sim), out int filled, out _);
                Assert.True(filled == 0, sim.ToString());
            }
        }

        // a loose ball fills most of the space and runs the other way close to the wall, but it is not the other side of the wall. Two of five wall triangles are turned
        [Fact]
        public void ABallCloseToATurnedWall_IsNotTheOtherSideOfIt()
        {
            DMesh3 wall = Ball(0, 2, false), turned = new DMesh3(wall), body = Box(0, 5, 6), ball = Ball(0, 1.9, true);
            foreach (int t in wall.TriangleIndices().Where(t => t % 5 < 2))
                turned.ReverseTriOrientation(t);
            MeshRobustRepairHollows.Count(Joined(body, wall, ball), Joined(body, turned, ball), Box(0, 5, 2), out int filled, out _);
            Assert.Equal(1, filled);
        }

        // the tops of the dents lie in the plane of the face up to the rounding only: a cut there would leave films without a thickness, which overlap each other
        [Fact]
        public void DentsInATurnedOrFineFace_AreCutOutTogether()
        {
            Func<DMesh3> dents = () => {
                var m = new DMesh3();
                for (int i = 0; i < 6; ++i)
                    MeshEditor.Append(m, Reversed(Bar(new Vector3d(-4 + 1.25 * i, -4.35, 4.5), new Vector3d(0.25, 0.25, 0.5))));
                return m;
            };
            // (every other vertex of the face is one step of its coordinate too high, as a rounded turn leaves them)
            DMesh3 body = Box(0, 5, 41);
            foreach (int vid in body.VertexIndices()) {
                Vector3d v = body.GetVertex(vid);
                if (v.z == 5 && vid % 2 == 0)
                    body.SetVertex(vid, new Vector3d(v.x, v.y, 5 + Math.Pow(2, -50)));
            }
            DMesh3 input = Joined(body, dents(), Ball(0, 1.5, false));
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 back = PutBack(Invariance.Transformed(input, sim), Invariance.Transformed(body, sim));
                AssertClean(back);
                DMesh3 m = Invariance.MappedBack(back, sim);
                // (the frame itself rounds the coordinates)
                Assert.Equal(Invariance.Volume(Invariance.MappedBack(Invariance.Transformed(input, sim), sim)), Invariance.Volume(m), 6);
            }
        }

        // a thin skin around a hollow space is no body with two sides
        [Fact]
        public void ABodyThatIsAThinSkin_KeepsItsHollowSpace()
        {
            DMesh3 input = Joined(Box(0, 5, 6), Reversed(Box(0, 5 * (1 - 1e-5), 6)));
            MeshRobustRepairHollows.Count(input, input, Box(0, 5, 2), out int filled, out _);
            Assert.Equal(1, filled);
            // (a dent has a part of its surface on the face: a hollow space that shares half of its wall)
            input = Joined(Box(0, 5, 6), Reversed(Bar(new Vector3d(0, 0, 4), new Vector3d(5, 5, 1))));
            MeshRobustRepairHollows.Count(input, input, Box(0, 5, 2), out filled, out _);
            Assert.Equal(1, filled);
        }

        // a pillar from floor to ceiling, a rib in one wall, a pillar that also leaves the body
        [Theory]
        [InlineData(0, 0, 4, 790)]
        [InlineData(0, 2.5, 1.5, 786)]
        [InlineData(0, -2.5, 1.5, 786)]
        [InlineData(0, 0, 7, 794)]
        public void ASolidPartThatGoesThroughTheWall_IsKept(double x, double z, double halfLength, double volume)
        {
            DMesh3 input = Joined(Box(0, 5, 6), Reversed(Box(0, 3, 4)), Bar(new Vector3d(x, 0.1, z), new Vector3d(0.5, 0.5, halfLength)));
            DMesh3 outer = halfLength > 5 ? Joined(Box(0, 5, 2)) : Box(0, 5, 2);
            if (halfLength > 5) {
                var union = new ExactMeshBoolean(new[] { outer, Bar(new Vector3d(x, 0.1, z), new Vector3d(0.5, 0.5, halfLength)) }, w => w[0] > 0 || w[1] > 0);
                Assert.True(union.Compute());
                outer = union.Result;
            }
            DMesh3 back = PutBack(input, outer);
            AssertClean(back);
            Assert.Equal(volume, Invariance.Volume(back), 9);
            // the same with the triangles of the part in the space first in the file
            var sorted = new DMesh3();
            DMesh3 part = Bar(new Vector3d(x, 0.1, z), new Vector3d(0.5, 0.5, halfLength));
            foreach (int t in part.TriangleIndices().OrderBy(t => Math.Abs(part.GetTriCentroid(t).z)).ToArray()) {
                Index3i v = part.GetTriangle(t);
                sorted.AppendTriangle(sorted.AppendVertex(part.GetVertex(v.a)), sorted.AppendVertex(part.GetVertex(v.b)), sorted.AppendVertex(part.GetVertex(v.c)));
            }
            Assert.True(MergeCoincidentEdges(sorted));
            back = PutBack(Joined(Box(0, 5, 6), Reversed(Box(0, 3, 4)), sorted), outer);
            AssertClean(back);
            Assert.Equal(volume, Invariance.Volume(back), 9);
            // two spaces, one without such a part
            input = Joined(input, Reversed(Bar(new Vector3d(4, 0, 0), new Vector3d(0.5, 0.5, 0.5))));
            back = PutBack(input, outer);
            AssertClean(back);
            Assert.Equal(volume - 1, Invariance.Volume(back), 9);
        }

        // the reading has holes in the wall and most triangles of the body twice, so its winding number says solid in the space, which is empty in the file as given: the body
        // around the space is still no part that goes through its wall
        [Fact]
        public void TheBodyAroundAWallWithHoles_DoesNotFillTheSpace()
        {
            DMesh3 body = Box(0, 5, 2), wall = Reversed(Box(0, 3, 4)), open = new DMesh3(wall), twice = new DMesh3();
            foreach (int t in body.TriangleIndices().Where(t => t % 5 != 0).ToArray()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                body.GetTriVertices(t, ref a, ref b, ref c);
                twice.AppendTriangle(twice.AppendVertex(a), twice.AppendVertex(b), twice.AppendVertex(c));
            }
            foreach (int t in new[] { 4, 13, 22, 31, 40, 49, 58, 67, 76, 85, 94, 103 })
                open.RemoveTriangle(t);
            DMesh3 back = MeshRobustRepairHollows.WithWalls(Joined(body, twice, new DMesh3(open, true)), Joined(body, wall), body, true, () => false);
            AssertClean(back);
            Assert.InRange(Invariance.Volume(back), 1000 - 216 - 1e-9, 1000 - 200);
        }

        // a plate much thinner than its box, which random points miss, and a bar much longer than the space, whose triangles have their centres far outside it
        [Fact]
        public void AThinPlateAndALongBar_ThroughTheWall_AreKept()
        {
            DMesh3 plate = Bar(Vector3d.Zero, new Vector3d(3.5, 3.5, 0.0005));
            MeshTransforms.Rotate(plate, Vector3d.Zero, new Quaterniond(new Vector3d(1, 0.3, 0), 40));
            DMesh3 outer = Box(0, 9, 2), wall = Reversed(Ball(0, 3, true));
            DMesh3 back = PutBack(Joined(outer, wall, plate), outer);
            AssertClean(back);
            double space = Invariance.Volume(Ball(0, 3, true)), full = 18 * 18 * 18 - space;
            Assert.InRange(Invariance.Volume(back) - full, 0.02, 0.03);     // (the part of the plate in the ball: 9 pi * 0.001)

            DMesh3 bar = Outward(new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(8, 0.1, 0.1)), NoSharedVertices = false }.Generate().MakeDMesh());
            back = PutBack(Joined(outer, Reversed(Box(0, 0.5, 2)), bar), outer);
            AssertClean(back);
            Assert.Equal(18 * 18 * 18 - 1 + 0.04, Invariance.Volume(back), 9);
        }

        // the surface of a coarse result goes through the wall: nothing is cut, that would open the space to the outside
        [Fact]
        public void AWallWithAPillarThatTheResultCrosses_IsNotCut()
        {
            DMesh3 input = Joined(Box(0, 5, 6), Reversed(Box(0, 3, 4)), Bar(new Vector3d(0, 0.1, 0), new Vector3d(0.5, 0.5, 4)));
            DMesh3 coarse = Bar(new Vector3d(-1.25, 0, 0), new Vector3d(3.75, 5, 5));      // (ends at x = 2.5, in the space)
            Assert.Null(PutBack(input, coarse));
        }

        // a space with a pillar through its wall and an island whose own hollow space the result has kept
        [Fact]
        public void AHollowSpaceThatTheResultKept_StaysInTheIsland_AlsoBesideAPillar()
        {
            DMesh3 input = Joined(Box(0, 5, 6), Reversed(Box(0, 3, 4)), Ball(0, 1.5, true), Ball(0, 1, false), Bar(new Vector3d(2.4, 0, 0), new Vector3d(0.3, 0.3, 4)));
            DMesh3 back = PutBack(input, Joined(Box(0, 5, 2), Ball(0, 1, false)));
            AssertClean(back);
            Assert.Equal(1000 - 216 + 0.36 * 6 + Invariance.Volume(Ball(0, 1.5, true)) - Invariance.Volume(Ball(0, 1, true)), Invariance.Volume(back), 6);
        }

        // a body in another one, stored as loose triangles with two sides, the inward one first, and gaps in both: the reading keeps the inward side only and has 0 in it, the
        // file as given has 1. It is no hollow space
        [Theory]
        [InlineData(3)]
        [InlineData(6)]
        public void ALooseBodyWithTwoSidesAndGaps_IsNotEmptied(int missing)
        {
            for (int seed = 0; seed < 8; ++seed) {
                var rnd = new Random(seed);
                DMesh3 m = Box(0, 5, 3), side = seed % 2 == 0 ? Box(0, 2, 3) : Ball(0, 2, true);
                foreach (bool inward in new[] { true, false }) {
                    side.ReverseOrientation();
                    foreach (int t in side.TriangleIndices().OrderBy(_ => rnd.Next()).Skip(missing).ToArray())
                        m.AppendTriangle(m.AppendVertex(side.GetTriVertex(t, 0)), m.AppendVertex(side.GetTriVertex(t, 1)), m.AppendVertex(side.GetTriVertex(t, 2)));
                }
                MeshEditor.Append(m, Bar(new Vector3d(5, 3.5, 3.5), new Vector3d(0.25, 0.25, 0.25)));
                var r = new MeshRobustRepair(m) { ExactResolve = false, SolidifyResolution = 32, SkipSolidifyForTests = true, WrapRelativeAlpha = 20 };
                Assert.True(r.Apply(), seed + ": " + r.ResultReason);
                Assert.True(new DMeshAABBTree3(r.Mesh, true).WindingNumber(new Vector3d(0.1, 0.2, 0.3)) > 0.5, "seed " + seed);
            }
        }

        // a quarter of the wall's triangles is turned in the file: around 1/2 at the points of the space, and still a hollow space
        [Fact]
        public void AWallWithTurnedTriangles_IsStillAHollowSpace()
        {
            DMesh3 body = Box(0, 5, 4), wall = Ball(0.5, 2, false), turned = new DMesh3(wall);
            foreach (int t in wall.TriangleIndices().Where(t => t % 4 == 0))
                turned.ReverseTriOrientation(t);
            MeshRobustRepairHollows.Count(Joined(body, wall), Joined(body, turned), Box(0, 5, 2), out int filled, out int unclear);
            Assert.Equal("1 0", filled + " " + unclear);
        }

        // up to nearly half of them, at random or all on one side: the file as given reads solid in the space from 3/8 on, and only half would leave open which side is solid
        [Theory]
        [InlineData(0.3, false)]
        [InlineData(0.35, false)]
        [InlineData(0.45, false)]
        [InlineData(0.35, true)]
        [InlineData(0.45, true)]
        public void AWallWithManyTurnedTriangles_StaysEmpty(double share, bool oneSide)
        {
            for (int seed = 0; seed < 4; ++seed) {
                DMesh3 body = Box(0, 5, 4), wall = seed % 2 == 0 ? Ball(0.5, 2, false) : Reversed(Box(0.5, 2, 4)), turned = new DMesh3(wall);
                var rnd = new Random(seed);
                int[] order = wall.TriangleIndices().OrderBy(t => oneSide ? wall.GetTriCentroid(t).x : rnd.NextDouble()).ToArray();
                foreach (int t in order.Take((int)(share * order.Length)))
                    turned.ReverseTriOrientation(t);
                MeshRobustRepairHollows.Count(Joined(body, wall), Joined(body, turned), Box(0, 5, 2), out int filled, out int unclear);
                Assert.Equal("1 0", filled + " " + unclear);
                if (seed > 1)
                    continue;
                var r = new MeshRobustRepair(Loose(Joined(body, turned))) { ExactResolve = false, SolidifyResolution = 32, SkipSolidifyForTests = true, WrapRelativeAlpha = 20 };
                Assert.True(r.Apply(), seed + ": " + r.ResultReason);
                AssertClean(r.Mesh);
                Assert.InRange(new DMeshAABBTree3(r.Mesh, true).WindingNumber(new Vector3d(0.6, 0.7, 0.8)), -0.1, 0.1);
            }
        }

        // a ball in the space that the file itself has inside out: no wall of a space, because nothing around it is solid, so the space comes back with the ball as a body
        [Fact]
        public void ABallInsideOutInTheFile_InTheSpace_IsABody()
        {
            DMesh3 back = PutBack(Joined(Box(0, 5, 4), Ball(0, 3, false), Ball(0, 1.5, false)), Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(1000 - Invariance.Volume(Ball(0, 3, true)) + Invariance.Volume(Ball(0, 1.5, true)), Invariance.Volume(back), 6);
        }

        // the same for the space in a body in a space: it is no solid that has to be kept
        [Fact]
        public void AWallWithTurnedTriangles_InABodyInASpace_IsPutBack()
        {
            DMesh3 wall = Ball(0, 1, false), turned = new DMesh3(wall);
            foreach (int t in wall.TriangleIndices().Where(t => t * 7 % 10 < 3))
                turned.ReverseTriOrientation(t);
            DMesh3 around = Joined(Box(0, 5, 4), Ball(0, 3, false), Ball(0, 2, true));
            DMesh3 back = MeshRobustRepairHollows.WithWalls(Joined(around, wall), Joined(around, turned), Box(0, 5, 2), true, () => false);
            AssertClean(back);
            Assert.Equal(Invariance.Volume(Joined(around, wall)), Invariance.Volume(back), 6);
        }

        // a dent with slanted sides whose opening lies in the face: it is moved out of the face for the cut, by so little that the volume stays
        [Fact]
        public void ADentWithSlantedSides_KeepsItsVolume()
        {
            DMesh3 dent = Bar(new Vector3d(0.3, 0.2, 4), new Vector3d(2, 2, 1));
            foreach (int v in dent.VertexIndices()) {
                Vector3d p = dent.GetVertex(v);
                double k = p.z > 4.5 ? 1 : p.z > 3.5 ? 0.75 : 0.5;
                dent.SetVertex(v, new Vector3d(0.3 + k * (p.x - 0.3), 0.2 + k * (p.y - 0.2), p.z));
            }
            DMesh3 back = PutBack(Joined(Box(0, 5, 6), Reversed(new DMesh3(dent))), Box(0, 5, 2));
            AssertClean(back);
            Assert.InRange(Invariance.Volume(back), 1000 - Invariance.Volume(dent) - 1e-6, 1000 - Invariance.Volume(dent) + 1e-6);
        }

        // a body inside a body, both outward: the space gets it back as one solid, not as two
        [Fact]
        public void ABodyInABody_InTheSpace_ComesBackOnce()
        {
            DMesh3 input = Joined(Box(0, 5, 4), Ball(0, 3, false), Ball(0, 2, true), Ball(0, 1, true));
            DMesh3 back = PutBack(input, Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(1000 - Invariance.Volume(Ball(0, 3, true)) + Invariance.Volume(Ball(0, 2, true)), Invariance.Volume(back), 6);
        }

        // Two boxes that touch in the space, which the weld has joined through a missing triangle into one shell, with one of them the wrong way round: each must be in the result
        // by itself, or the space is not put back
        [Theory]
        [InlineData(1.0, 1.0)]
        [InlineData(1.0, 0.7)]
        [InlineData(0.7, 1.0)]
        public void TwoTouchingBodies_OneTurnedByTheWeld_NoneIsLost(double first, double second)
        {
            DMesh3 a = Bar(new Vector3d(-first, 0, 0), new Vector3d(first, 1, 1)), b = Bar(new Vector3d(second, 0, 0), new Vector3d(second, 1, 1));
            foreach (DMesh3 m in new[] { a, b })
                m.RemoveTriangle(m.TriangleIndices().First(t => Math.Abs(m.GetTriNormal(t).x) > 0.9 && Math.Abs(m.GetTriCentroid(t).x) < 1e-9 && m.GetTriCentroid(t).y > m.GetTriCentroid(t).z));
            Func<DMesh3, double, bool> At = (m, x) => new DMeshAABBTree3(m, true).WindingNumber(new Vector3d(x, 0.1, 0.2)) > 0.5;
            DMesh3 joined = Joined(a, Reversed(new DMesh3(b)));
            MergeCoincidentEdges(joined);
            DMesh3 body = Box(0, 5, 4), space = Reversed(Box(0, 3, 4));
            DMesh3 reading = Joined(body, space, joined), given = Joined(body, space, a, b);
            var parts = new MeshConnectedComponents(reading);
            parts.FindConnectedT();
            Assert.Equal(3, parts.Count);
            DMesh3 back = MeshRobustRepairHollows.WithWalls(reading, given, Box(0, 5, 2), true, () => false);
            if (back != null) {
                AssertClean(back);
                Assert.True(At(back, -0.7) && At(back, 0.7), "one of the bodies went");
            }
        }

        // the result has kept the space in the body of the island: it is not lost when the space around it goes back
        [Fact]
        public void AHollowSpaceThatTheResultKept_StaysInTheIsland()
        {
            DMesh3 input = Joined(Box(0, 5, 6), Ball(0.5, 3, false), Ball(0.5, 2, true), Ball(0.5, 1, false));
            DMesh3 back = PutBack(input, Joined(Box(0, 5, 2), Ball(0.5, 1, false)));
            AssertClean(back);
            Assert.Equal(Invariance.Volume(input), Invariance.Volume(back), 9);
        }

        // 100 spaces and a dent in the plane of the face, which only the exact cut puts back
        [Fact]
        public void OneWallThatDoesNotFit_DoesNotCostTheOthers()
        {
            var parts = new System.Collections.Generic.List<DMesh3> { Box(0, 5, 6) };
            for (int i = 0; i < 100; ++i)
                parts.Add(Reversed(Bar(new Vector3d(-4 + 0.8 * (i % 10), -4 + 0.8 * (i / 10), 0), new Vector3d(0.2, 0.2, 0.2))));
            parts.Insert(50, Reversed(Bar(new Vector3d(0, 0, 4.5), new Vector3d(1, 1, 0.5))));
            DMesh3 input = Joined(parts.ToArray()), back = PutBack(input, Box(0, 5, 2));
            AssertClean(back);
            Assert.Equal(1000 - 100 * 0.064 - 4, Invariance.Volume(back), 9);
        }

        // a body in the space that cannot be closed: the space is not put back without it
        [Fact]
        public void ABodyInTheSpaceThatCannotBeClosed_IsNotDropped()
        {
            DMesh3 body = Bar(Vector3d.Zero, new Vector3d(1, 1, 1));
            foreach (int t in body.TriangleIndices().Where(t => body.GetTriNormal(t).z > 0.9).Skip(1).ToArray())
                body.RemoveTriangle(t);
            DMesh3 input = Joined(Box(0, 5, 6), Reversed(Box(0, 3, 4)), new DMesh3(body, true));
            DMesh3 back = PutBack(input, Box(0, 5, 2));
            if (back != null)
                Assert.True(Solid(back, 0), "the body went");
        }

        // a cancel at any poll: false, or the result without a cancel
        [Fact]
        public void ACancelDuringThePutBack_IsACancel()
        {
            // (without the refusal, which would give false too, and without the mark of lost surface and the check for filled spaces, where a cancel ends only these)
            Func<MeshRobustRepair> repair = () => new MeshRobustRepair(TwoHollows()) { ExactResolve = false, SolidifyResolution = 32, RefuseFilledHollows = false, MarkLostSurface = false, WrapInput = MeshRobustRepair.InputWraps.None };
            int polls = 0;
            MeshRobustRepair whole = repair();
            whole.CancelF = () => { System.Threading.Interlocked.Increment(ref polls); return false; };
            Assert.True(whole.Apply(), whole.ResultReason);
            Assert.True(whole.HollowSpacesPutBack);
            // (the count differs a little between runs, there are parallel loops: what counts is whether the cancel was seen)
            int seen = 0;
            for (int before = 200; before >= 0; before -= before > 20 ? 20 : 1) {
                int n = 0, at = polls - before;
                MeshRobustRepair r = repair();
                r.CancelF = () => System.Threading.Interlocked.Increment(ref n) > at;
                bool ok = r.Apply();
                Assert.True(n <= at ? ok : ok == false, "cancelled at poll " + at + " of " + polls + ": " + ok);
                seen += n > at ? 1 : 0;
            }
            Assert.True(seen > 5, seen.ToString());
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

        static DMesh3 TiltedGap(double thickness)
        {
            DMesh3 gap = Outward(new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, thickness / 2)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh());
            MeshTransforms.Rotate(gap, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 0.5).Normalized, 40));
            gap.ReverseOrientation();
            return gap;
        }
        static string Thin(DMesh3 input, DMesh3 result, bool parallel = true)
        {
            MeshRobustRepairHollows.Counts c = MeshRobustRepairHollows.Count(input, input, result, parallel);
            return c.Filled + " " + c.Thin;
        }

        /// <summary> the file has a body in a body, or a wall that runs the wrong way (winding number 2); the reading has turned the body: the file does not say that a hollow space is there </summary>
        [Fact]
        public void WhereTheFileIsSolidTwice_ATurnedShellIsUnclear_NotHollow()
        {
            DMesh3 body = Box(0, 5, 4), hollow = Joined(body, Ball(0, 1, false)), twice = Joined(Reversed(Box(0, 5, 4)), Ball(0, 1, false));
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepairHollows.Counts c = MeshRobustRepairHollows.Count(Invariance.Transformed(hollow, sim), Invariance.Transformed(twice, sim), Invariance.Transformed(body, sim));
                Assert.Equal(sim.Name + " 0 1", sim.Name + " " + c.Filled + " " + c.Unclear);
            }
            // the weld has turned the wall itself: the file has its other side, nothing is counted
            MeshRobustRepairHollows.Count(hollow, Joined(Box(0, 5, 4), Ball(0, 1, true)), body, out int turnedFilled, out int turnedUnclear);
            Assert.Equal("0 0", turnedFilled + " " + turnedUnclear);
            // the result has the space: nothing is filled
            MeshRobustRepairHollows.Count(hollow, twice, hollow, out int filled, out int unclear);
            Assert.Equal("0 0", filled + " " + unclear);
            // a file with the space, also inside out, has a hollow space
            MeshRobustRepairHollows.Count(hollow, Reversed(hollow), body, out filled, out unclear);
            Assert.Equal("1 0", filled + " " + unclear);
        }

        /// <summary> triangles with their own corners: the wall of a gap is then a separate part, which the check for lost parts must not ask for where the gap may be filled </summary>
        [Theory]
        [InlineData(1e-8, true)]
        [InlineData(0.3e-4, true)]
        [InlineData(0.9e-4, true)]
        [InlineData(1.1e-4, false)]
        public void AGapAtRoundingLevel_OfLooseTriangles_IsNoLostPart(double thickness, bool passes)
        {
            var r = new MeshRobustRepair(Loose(Joined(Box(0, 5, 4), Ball(4.8, 0.5, true), TiltedGap(thickness)))) { WrapInput = MeshRobustRepair.InputWraps.None, ExactResolve = false, SolidifyResolution = 48, NoHollowsPutBack = true };
            Assert.True(passes == r.Apply(), r.ResultReason);
            // (the weld of the reading joins the two sides of so thin a gap: only the check for lost parts sees it)
            Assert.Equal(passes ? "" : MeshRobustRepair.LostHollowSpace, r.ResultReason);
            Assert.Equal(passes ? "1 1" : "0 0", r.HollowSpacesFilled + " " + r.ThinHollowSpacesFilled);
            // (the gap with joined corners in a loose body: both checks see it, and it is counted once)
            r.Mesh = Joined(Loose(Joined(Box(0, 5, 4), Ball(4.8, 0.5, true))), TiltedGap(thickness));
            Assert.True(passes == r.Apply(), r.ResultReason);
            Assert.Equal("1 " + (passes ? 1 : 0), r.HollowSpacesFilled + " " + r.ThinHollowSpacesFilled);
            // (the same plate as a body in the body is no hollow space: not counted as one)
            r.Mesh = Loose(Joined(Box(0, 5, 4), Ball(4.8, 0.5, true), Reversed(TiltedGap(thickness))));
            Assert.False(r.Apply());
            if (thickness > 0.5e-4)      // (thinner: named an open part)
                Assert.Equal(MeshRobustRepair.LostSeparatePart, r.ResultReason);
            Assert.Equal("0 0", r.HollowSpacesFilled + " " + r.ThinHollowSpacesFilled);
            // a real space beside it is still asked for
            r.Mesh = Loose(Joined(Box(0, 5, 4), Ball(4.8, 0.5, true), TiltedGap(thickness), Ball(-3.5, 0.05, false)));
            Assert.False(r.Apply());
            Assert.Contains(MeshRobustRepair.LostHollowSpace, r.ResultReason);
        }

        // the limit is 1e-5 of the body (10), so 1e-4 (owner 2026-12-23)
        [Theory]
        [InlineData(0.9e-4, true)]
        [InlineData(1.1e-4, false)]
        public void AGapAtRoundingLevel_IsCounted_NotRefused(double thickness, bool passes)
        {
            var r = new MeshRobustRepair(Joined(Box(0, 5, 4), TiltedGap(thickness))) { WrapInput = MeshRobustRepair.InputWraps.None, ExactResolve = false, SolidifyResolution = 48, NoHollowsPutBack = true };
            for (int run = 0; run < 2; ++run) {
                r.Mesh = Joined(Box(0, 5, 4), Ball(4.8, 0.5, true), TiltedGap(thickness));
                Assert.True(passes == r.Apply(), r.ResultReason);
                Assert.Equal(passes ? "" : MeshRobustRepair.HollowFilled, r.ResultReason);
                Assert.Equal("1 " + (passes ? 1 : 0), r.HollowSpacesFilled + " " + r.ThinHollowSpacesFilled);
                AssertClean(r.Mesh);
            }
            // a real hollow space beside it still refuses, and the next call starts again
            r.Mesh = Joined(Box(0, 5, 4), Ball(4.8, 0.5, true), TiltedGap(thickness), Ball(-3.5, 0.05, false));
            Assert.False(r.Apply());
            Assert.Equal("2 " + (passes ? 1 : 0), r.HollowSpacesFilled + " " + r.ThinHollowSpacesFilled);
            r.Mesh = Box(0, 5, 4);
            Assert.True(r.Apply());
            Assert.Equal("0 0", r.HollowSpacesFilled + " " + r.ThinHollowSpacesFilled);
        }

        [Fact]
        public void TheLimitForAGap_IsOfTheBodyAroundIt()
        {
            DMesh3 body = Box(0, 5, 4), gap = TiltedGap(2e-4);
            // a part far away, a large one beside, and a larger body around the space that the body is in
            Assert.Equal("1 0", Thin(Joined(body, gap, Box(1e4, 5, 2)), Joined(body, Box(1e4, 5, 2))));
            Assert.Equal("1 0", Thin(Joined(body, gap, Box(1100, 1000, 2)), Joined(body, Box(1100, 1000, 2))));
            DMesh3 space = Box(0, 50, 2);
            space.ReverseOrientation();
            Assert.Equal("1 0", Thin(Joined(Box(0, 100, 2), space, body, gap), Joined(Box(0, 100, 2), space, body)));
            Assert.Equal("1 1", Thin(Joined(Box(0, 100, 2), gap), Box(0, 100, 2)));
            // small bodies of the input that overlap are one body in the result
            DMesh3 row = Joined(body, Box(8, 5, 4), Box(16, 5, 4), gap), bar = Bar(new Vector3d(8, 0, 0), new Vector3d(13, 5, 5));
            Assert.Equal("1 1", Thin(row, bar));
            Assert.Equal("1 0", Thin(row, Joined(body, Box(16, 5, 4))));
            // a small body whose box has the gap in it, but that does not enclose it
            DMesh3 beside = Bar(Vector3d.Zero, new Vector3d(5, 0.05, 0.05));
            MeshTransforms.Rotate(beside, Vector3d.Zero, new Quaterniond(Vector3d.AxisX, Vector3d.One.Normalized));
            MeshTransforms.Translate(beside, 0.85, -0.85, 0);
            Assert.True(beside.CachedBounds.Contains(gap.CachedBounds.Center));
            Assert.Equal("1 1", Thin(Joined(Box(0, 100, 2), gap), Joined(Box(0, 100, 2), beside)));
        }

        [Fact]
        public void AShellThatCrossesItself_IsAsThickAsItsLobes()
        {
            // a bow tie: the lobes run against each other, the signed volume is 0
            var bow = new DMesh3();
            var at = new[] { new Vector2d(-1, -0.5), new Vector2d(1, 0.5), new Vector2d(1, -0.5), new Vector2d(-1, 0.5) };
            foreach (double z in new[] { -1.0, 1.0 })
                foreach (Vector2d p in at) bow.AppendVertex(new Vector3d(p.x, p.y, z));
            bow.AppendVertex(new Vector3d(0, 0, -1));
            bow.AppendVertex(new Vector3d(0, 0, 1));
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                bow.AppendTriangle(i, j, 4 + j);
                bow.AppendTriangle(i, 4 + j, 4 + i);
                bow.AppendTriangle(j, i, 8);
                bow.AppendTriangle(4 + i, 4 + j, 9);
            }
            Assert.True(bow.IsClosed());
            Assert.Equal(0, Invariance.Volume(bow), 12);
            DMesh3 body = Box(0, 5, 4);
            Assert.Equal("1 0", Thin(Joined(body, bow), body));
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void AGapWithOneThickPlace_IsNotThin(int first)
        {
            // thin at every centre, thick towards one corner of a face: the order of the corners says nothing
            const double t = 2e-5;       // (the thick place: 1.3e-4 at the corner, 1.08e-4 where it is asked, 0.93e-4 at most at the centres)
            var gap = new DMesh3();
            foreach (var p in new[] { new Vector2d(-2, -2), new Vector2d(2, -2), new Vector2d(0, 2) })
                foreach (double z in new[] { -t / 2, t / 2 }) gap.AppendVertex(new Vector3d(p.x, p.y, z + (p.y > 0 && z > 0 ? 1.1e-4 : 0)));
            void Tri(int a, int b, int c) { int[] v = { a, b, c }; gap.AppendTriangle(v[first], v[(first + 1) % 3], v[(first + 2) % 3]); }
            Tri(0, 2, 4); Tri(1, 5, 3);
            foreach (var e in new[] { new Index2i(0, 2), new Index2i(2, 4), new Index2i(4, 0) }) { Tri(e.a, e.a + 1, e.b); Tri(e.b, e.a + 1, e.b + 1); }
            Assert.True(gap.IsClosed());
            DMesh3 body = Box(0, 5, 4);
            Assert.Equal("1 0", Thin(Joined(body, gap), body));
            foreach (int v in gap.VertexIndices()) {        // (without the thick place)
                Vector3d p = gap.GetVertex(v);
                gap.SetVertex(v, new Vector3d(p.x, p.y, v % 2 == 0 ? -t / 2 : t / 2));
            }
            Assert.Equal("1 1", Thin(Joined(body, gap), body));
        }

        [Fact]
        public void ABentGap_IsAsThinAsItsArms()
        {
            // a U in the plane, 2 long and 5e-5 thick: between the arms, outside of the gap, there is much room
            const double t = 5e-5;
            var at = new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(2 - t, 2), new Vector2d(2 - t, t), new Vector2d(t, t), new Vector2d(t, 2), new Vector2d(0, 2) };
            var gap = new DMesh3();
            foreach (double z in new[] { -1.0, 1.0 })
                foreach (Vector2d p in at) gap.AppendVertex(new Vector3d(p.x, p.y, z));
            for (int i = 0; i < 8; ++i) {
                int j = (i + 1) % 8;
                gap.AppendTriangle(i, 8 + j, j);
                gap.AppendTriangle(i, 8 + i, 8 + j);
            }
            foreach (Index3i c in new[] { new Index3i(4, 1, 2), new Index3i(4, 2, 3), new Index3i(5, 0, 1), new Index3i(5, 1, 4), new Index3i(5, 6, 7), new Index3i(5, 7, 0) }) {
                gap.AppendTriangle(c.a, c.b, c.c);
                gap.AppendTriangle(8 + c.a, 8 + c.c, 8 + c.b);
            }
            Assert.True(gap.IsClosed());
            DMesh3 body = Box(0, 5, 4);
            Assert.Equal("1 1", Thin(Joined(body, gap), body));
        }

        [Fact]
        public void TheLimitForAGap_InEveryFrame_AndSerial()
        {
            DMesh3 body = Box(0, 5, 4), input = Joined(body, TiltedGap(0.8e-4));
            foreach (Similarity sim in Similarity.All())
                Assert.Equal(sim.Name + " 1 1", sim.Name + " " + Thin(Invariance.Transformed(input, sim), Invariance.Transformed(body, sim)));
            Assert.Equal("1 1", Thin(input, body, false));
        }

        [Fact]
        public void TheHollowSpaces_AreAskedOnce_IfNothingIsPutBack()
        {
            var r = new MeshRobustRepair(TwoHollows()) { ExactResolve = false, SolidifyResolution = 48 };
            Check(0, 0, r);
            Assert.True(r.HollowsAskedTwice);
            r.Mesh = Joined(Box(0, 5, 6), Ball(2.5, 2, false), Ball(-2.5, 1, true), Box(5, 1, 3));
            Check(0, 1, r);
            Assert.False(r.HollowsAskedTwice || r.HollowSpacesPutBack);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AShellThatSticksOutALittle_IsStillLookedAt(bool sameWay)
        {
            // at each side of the body, a sixteenth of each shell is outside
            var input = Joined(Box(0, 5, 6), Diagonal());
            foreach (Vector3d side in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisX, -Vector3d.AxisY, -Vector3d.AxisZ }) {
                for (int k = 0; k < 4; ++k) {
                    Vector3d along = side.Cross(new Vector3d(side.y, side.z, side.x));
                    DMesh3 shell = Bar(4.125 * side + (k < 2 ? 2 : -2) * along + (k % 2 == 0 ? 2 : -2) * side.Cross(along), new Vector3d(1, 1, 1));
                    if (sameWay == false) shell.ReverseOrientation();
                    MeshEditor.Append(input, shell);
                }
            }
            Assert.Equal(sameWay ? "0 24" : "24 0", Count(input, Box(0, 9, 2)));
        }

        [Fact]
        public void AShellMostlyOutside_IsNoHollowSpace_WhateverIsSolidThere()
        {
            // a third of the shell is in the body, the rest beside it, within the box of a loose triangle
            DMesh3 body = Box(0, 4.5, 6), shell = Box(5.5, 1.5, 3);
            shell.ReverseOrientation();
            DMesh3 input = Joined(body, Diagonal(), shell);
            Assert.True(MeshRobustRepairHollows.HasInnerShell(input));
            Assert.Equal("0 0", Count(input, Box(0, 9, 2)));
            shell.ReverseOrientation();
            Assert.Equal("0 0", Count(Joined(body, Diagonal(), shell), Box(0, 9, 2)));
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

        [Fact]
        public void ACancelInsidePutWallsBackCutOut_ReturnsFalseAndCancelled()
        {
            Func<DMesh3> dentScene = () => {
                DMesh3 dent = Box(0, 1, 2);
                dent.ReverseOrientation();
                MeshTransforms.Translate(dent, 0.3, 0.2, 4);
                return Joined(Box(0, 5, 6), dent, Ball(-2.5, 1.5, false), Ball(-2.5, 0.5, true));
            };
            // Measure how many CancelF polls occur inside put_walls_back (which runs cut_out and clean).
            int totalPolls = 0;
            DMesh3 whole = MeshRobustRepairHollows.WithWalls(dentScene(), dentScene(), Box(0, 5, 2), true, () => {
                System.Threading.Interlocked.Increment(ref totalPolls);
                return false;
            });
            Assert.NotNull(whole);
            AssertClean(whole);
            Assert.True(totalPolls > 10, "expected cancel polls inside cut_out/clean/put_walls_back, got " + totalPolls);

            // Cancel across put_walls_back (including inside cut_out, clean, and NotCleanReasonCancellable).
            int seen = 0;
            for (int at = 1; at <= totalPolls; at += Math.Max(1, totalPolls / 12)) {
                int n = 0;
                DMesh3 input = dentScene();
                var r = new MeshRobustRepair(input) {
                    RepairF = _ => Box(0, 5, 2),
                    ExactResolve = false,
                    RefuseFilledHollows = false,
                    MarkLostSurface = false,
                    WrapInput = MeshRobustRepair.InputWraps.None,
                    CancelF = () => System.Threading.Interlocked.Increment(ref n) >= at
                };
                // Drive WithWalls directly for exact poll coverage inside put_walls_back/cut_out/clean.
                int m = 0;
                DMesh3 cancelled = MeshRobustRepairHollows.WithWalls(input, input, Box(0, 5, 2), true, () => System.Threading.Interlocked.Increment(ref m) >= at);
                if (m >= at) {
                    Assert.Null(cancelled);
                    ++seen;
                }
                // Full Apply() with cancel at poll `at` must never report success when cancelled.
                bool ok = r.Apply();
                if (n >= at) {
                    Assert.False(ok, "Apply() returned true after cancel at poll " + at);
                    Assert.Equal("cancelled", r.ResultReason);
                }
            }
            Assert.True(seen > 5, "expected multiple cancelled WithWalls runs, got " + seen);

            // Cancelled token before WithWalls returns null immediately without reporting a result.
            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                Assert.Null(MeshRobustRepairHollows.WithWalls(dentScene(), dentScene(), Box(0, 5, 2), true, () => false, out _, cancellation: cts.Token));
            }
        }

        [Fact]
        public void NotCleanReasonCancellable_NeverReturnsEmptyWhenCancelled()
        {
            DMesh3 clean = Box(0, 1, 2);
            Assert.Equal("", MeshRobustRepair.NotCleanReasonCancellable(clean, true, () => false));
            Assert.Equal("cancelled", MeshRobustRepair.NotCleanReasonCancellable(clean, true, () => true));
            for (int at = 1; at <= 6; ++at) {
                int n = 0;
                string reason = MeshRobustRepair.NotCleanReasonCancellable(clean, true, () => ++n >= at);
                if (n >= at)
                    Assert.Equal("cancelled", reason);
                else
                    Assert.Equal("", reason);
            }
            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                Assert.Equal("cancelled", MeshRobustRepair.NotCleanReasonCancellable(clean, true, () => false, cts.Token));
            }
        }

        [Fact]
        public void SelfIntersectionPairsAtMost_CancelFOnly_StopsEarly()
        {
            DMesh3 dense = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 20 }.Generate().MakeDMesh();
            var full = MeshRepairMetrics.SelfIntersectionPairsAtMost(dense, 0, default, () => false);
            long fullWork = MeshRepairMetrics.LastJoinWork;
            Assert.Empty(full);
            Assert.True(fullWork > 1000, "expected substantial join work on dense sphere, got " + fullWork);

            int polls = 0;
            MeshRepairMetrics.SelfIntersectionPairsAtMost(dense, 0, default, () => System.Threading.Interlocked.Increment(ref polls) >= 2);
            long earlyWork = MeshRepairMetrics.LastJoinWork;
            Assert.True(polls >= 2);
            Assert.True(earlyWork < fullWork, "expected early cancel work " + earlyWork + " < full work " + fullWork);

            int n = 0;
            Assert.Equal("cancelled", MeshRobustRepair.NotCleanReasonCancellable(dense, true, () => System.Threading.Interlocked.Increment(ref n) >= 6));
            Assert.True(n >= 6);
        }

        static DMesh3 Point1Scene()
        {
            return Joined(Box(0, 5, 6), Ball(4.45, 0.5, false), Ball(-2.5, 0.05, false), Box(5, 1, 2));
        }

        static DMesh3 DentScene()
        {
            DMesh3 dent = Box(0, 1, 2);
            dent.ReverseOrientation();
            MeshTransforms.Translate(dent, 0.3, 0.2, 4);
            return Joined(Box(0, 5, 6), dent, Ball(-2.5, 1.5, false), Ball(-2.5, 0.5, true));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CancelBetweenHollowsAndHollowsCheck_IsNeverSuccess(bool onceOnly)
        {
            Func<MeshRobustRepair> make = () => new MeshRobustRepair(Point1Scene()) {
                ExactResolve = false,
                SolidifyResolution = 14,
                MarkLostSurface = false,
                WrapInput = MeshRobustRepair.InputWraps.None
            };
            MeshRobustRepair plain = make();
            Assert.False(plain.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled, plain.ResultReason);
            Assert.Equal(1, plain.HollowSpacesFilled);

            int between = 0;
            MeshRobustRepair probe = make();
            probe.CancelF = () => {
                if (probe.PhaseMilliseconds.ContainsKey("hollows") && !probe.PhaseMilliseconds.ContainsKey("hollows_check"))
                    System.Threading.Interlocked.Increment(ref between);
                return false;
            };
            Assert.False(probe.Apply());
            Assert.True(between >= 2, "expected at least 2 polls between hollows and hollows_check, got " + between);

            for (int k = 1; k <= between; ++k) {
                int after = 0;
                int target = k;
                MeshRobustRepair r = make();
                r.CancelF = () => {
                    if (!r.PhaseMilliseconds.ContainsKey("hollows")) return false;
                    int cur = System.Threading.Interlocked.Increment(ref after);
                    return onceOnly ? cur == target : cur >= target;
                };
                bool ok = r.Apply();
                Assert.False(ok, $"onceOnly={onceOnly}, k={k} of {between}: Apply() returned true");
                Assert.False(r.CutShortByCancel);
                Assert.True(r.ResultReason == "cancelled" || r.ResultReason == MeshRobustRepair.HollowFilled,
                    $"onceOnly={onceOnly}, k={k}: unexpected reason '{r.ResultReason}'");
            }
        }

        [Fact]
        public void SingleYesBetweenRestAndHollowsCheck_NeverReturnsTrueWithSelfIntersectionsOrFilledHollow()
        {
            Func<MeshRobustRepair> make = () => new MeshRobustRepair(Point1Scene()) {
                ExactResolve = false,
                SolidifyResolution = 14,
                MarkLostSurface = false,
                WrapInput = MeshRobustRepair.InputWraps.None
            };
            int window = 0;
            MeshRobustRepair probe = make();
            probe.CancelF = () => {
                if (probe.PhaseMilliseconds.ContainsKey("rest") && !probe.PhaseMilliseconds.ContainsKey("hollows_check"))
                    System.Threading.Interlocked.Increment(ref window);
                return false;
            };
            Assert.False(probe.Apply());
            Assert.True(window >= 5, "expected polls between rest and hollows_check, got " + window);

            var targets = new System.Collections.Generic.SortedSet<int>();
            for (int i = 0; i < 31; ++i)
                targets.Add(window <= 1 ? 1 : 1 + (int)((long)i * (window - 1) / 30));
            for (int k = Math.Max(1, window - 9); k <= window; ++k)
                targets.Add(k);

            int seen = 0;
            foreach (int target in targets) {
                int after = 0;
                MeshRobustRepair r = make();
                r.CancelF = () => {
                    if (!r.PhaseMilliseconds.ContainsKey("rest")) return false;
                    return System.Threading.Interlocked.Increment(ref after) == target;
                };
                bool ok = r.Apply();
                if (after >= target) ++seen;
                Assert.False(ok, $"single-yes k={target} of {window} returned true (clean='{MeshRobustRepair.NotCleanReason(r.Mesh, true)}')");
                Assert.False(r.CutShortByCancel);
            }
            Assert.True(seen >= targets.Count / 2, "expected window polls to fire, got " + seen);
        }

        [Fact]
        public void NotCleanReasonCancellable_SingleYesOnCrossingBoxes_NeverReturnsClean()
        {
            DMesh3 crossing = Joined(Box(0, 1, 2), Box(0.5, 1, 2));
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(crossing, true));

            int total = 0;
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReasonCancellable(crossing, true, () => {
                System.Threading.Interlocked.Increment(ref total);
                return false;
            }));
            Assert.True(total >= 5, "expected multiple polls on crossing boxes, got " + total);

            int cancelledCount = 0;
            for (int k = 1; k <= total; ++k) {
                int n = 0;
                int target = k;
                string reason = MeshRobustRepair.NotCleanReasonCancellable(crossing, true, () => System.Threading.Interlocked.Increment(ref n) == target);
                Assert.NotEqual("", reason);
                Assert.True(reason == "cancelled" || reason == "self-intersections", $"k={k}: unexpected reason '{reason}'");
                if (reason == "cancelled") ++cancelledCount;
            }
            Assert.True(cancelledCount > 0, "expected at least one single-yes poll to return cancelled");
        }

        [Fact]
        public void Count_SingleYes_ReportsCancelled()
        {
            DMesh3 input = TwoHollows();
            DMesh3 filled = Box(0, 5, 2);
            int total = 0;
            MeshRobustRepairHollows.Counts plain = MeshRobustRepairHollows.Count(input, input, filled, true, () => {
                System.Threading.Interlocked.Increment(ref total);
                return false;
            });
            Assert.False(plain.Cancelled);
            Assert.True(plain.Filled > 0);
            Assert.True(total >= 5, "expected multiple polls in Count, got " + total);

            int seen = 0;
            for (int k = 1; k <= total; ++k) {
                int n = 0;
                int target = k;
                MeshRobustRepairHollows.Counts c = MeshRobustRepairHollows.Count(input, input, filled, true, () => System.Threading.Interlocked.Increment(ref n) == target);
                if (n >= target) {
                    Assert.True(c.Cancelled, $"k={k} of {total}: Count returned Cancelled=false after single-yes fired");
                    ++seen;
                }
            }
            Assert.True(seen >= 3, "expected multiple cancelled Count runs, got " + seen);
        }

        [Fact]
        public void TwoHollows_NoHollowsPutBack_SingleYesInHollowsCheck_NeverReturnsTrue()
        {
            Func<MeshRobustRepair> make = () => new MeshRobustRepair(TwoHollows()) {
                ExactResolve = false,
                SolidifyResolution = 32,
                NoHollowsPutBack = true,
                MarkLostSurface = false,
                WrapInput = MeshRobustRepair.InputWraps.None
            };
            int window = 0;
            MeshRobustRepair probe = make();
            probe.CancelF = () => {
                if (probe.PhaseMilliseconds.ContainsKey("rest") && !probe.PhaseMilliseconds.ContainsKey("hollows_check"))
                    System.Threading.Interlocked.Increment(ref window);
                return false;
            };
            Assert.False(probe.Apply());
            Assert.True(probe.HollowSpacesFilled > 0);
            Assert.True(window >= 5, "expected polls in hollows_check window, got " + window);

            var targets = new System.Collections.Generic.SortedSet<int>();
            for (int i = 0; i < 15; ++i)
                targets.Add(window <= 1 ? 1 : 1 + (int)((long)i * (window - 1) / 14));
            for (int k = Math.Max(1, window - 29); k <= window; ++k)
                targets.Add(k);

            int seen = 0;
            foreach (int target in targets) {
                int after = 0;
                MeshRobustRepair r = make();
                r.CancelF = () => {
                    if (!r.PhaseMilliseconds.ContainsKey("rest")) return false;
                    return System.Threading.Interlocked.Increment(ref after) == target;
                };
                bool ok = r.Apply();
                if (after >= target) ++seen;
                Assert.False(ok, $"single-yes k={target} of {window} returned true with HollowSpacesFilled={r.HollowSpacesFilled}");
                Assert.False(r.CutShortByCancel);
            }
            Assert.True(seen >= targets.Count / 2, "expected window polls to fire, got " + seen);
        }

        [Fact]
        public void WithWalls_SingleYes_ReturnsNullAndCancelled()
        {
            DMesh3 input = DentScene();
            int total = 0;
            DMesh3 plain = MeshRobustRepairHollows.WithWalls(input, input, Box(0, 5, 2), true, () => {
                System.Threading.Interlocked.Increment(ref total);
                return false;
            }, out var plainCounts, false, null, false, default, out bool plainCancelled);
            Assert.NotNull(plain);
            Assert.False(plainCancelled);
            Assert.False(plainCounts.Cancelled);
            Assert.True(total > 10);

            int seen = 0;
            for (int k = 1; k <= total; k += Math.Max(1, total / 15)) {
                int n = 0;
                int target = k;
                DMesh3 res = MeshRobustRepairHollows.WithWalls(DentScene(), DentScene(), Box(0, 5, 2), true,
                    () => System.Threading.Interlocked.Increment(ref n) == target, out var c, false, null, false, default, out bool cancelled);
                if (n >= target) {
                    Assert.Null(res);
                    Assert.True(cancelled, $"k={k} of {total}: WithWalls returned cancelled=false");
                    Assert.True(c.Cancelled);
                    ++seen;
                }
            }
            Assert.True(seen > 5, "expected multiple cancelled WithWalls runs, got " + seen);
        }

        [Fact]
        public void CutOut_PassesCancellationTokenToExactMeshBoolean()
        {
            // Cancel the token immediately before cut_out invokes ExactMeshBoolean.Compute(),
            // with CancelF returning false, so only the token passed into cut_out stops Compute().
            using (var cts = new System.Threading.CancellationTokenSource()) {
                bool seenCut = false;
                ExactMeshBoolean.BooleanStatus cutStatus = ExactMeshBoolean.BooleanStatus.Success;
                DMesh3 cutResult = null;
                try {
                    MeshRobustRepairHollows.CutOutBeforeBooleanTestHook = cut => cts.Cancel();
                    MeshRobustRepairHollows.CutOutBooleanTestHook = cut => {
                        seenCut = true;
                        cutStatus = cut.Status;
                        cutResult = cut.Result;
                    };
                    DMesh3 res = MeshRobustRepairHollows.WithWalls(DentScene(), DentScene(), Box(0, 5, 2), true, () => false,
                        out var counts, false, null, false, cts.Token, out bool cancelled);
                    Assert.True(seenCut, "expected cut_out ExactMeshBoolean.Compute() to execute");
                    Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, cutStatus);
                    Assert.Null(cutResult);
                    Assert.Null(res);
                    Assert.True(cancelled);
                    Assert.True(counts.Cancelled);
                } finally {
                    MeshRobustRepairHollows.CutOutBeforeBooleanTestHook = null;
                    MeshRobustRepairHollows.CutOutBooleanTestHook = null;
                }
            }
        }
    }
}

