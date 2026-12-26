using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;
using Turned = gs.SolidBooleanPipeline.TurnedParts;

namespace geometry3Sharp.Tests
{
    /// <summary> SolidBooleanPipeline with RepairOnRefusal: closed parts that are inside out beside others that are not (#3729, web pair 408) </summary>
    public class SolidBooleanPipelineTurnedPartsTests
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

        static DMesh3 Reversed(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }

        // a body [0, 4]^3 with a foot of 0.625, of which 0.25 is in the body: together 64.375. The triangle by which the boolean counts inside-out parts has its middle in the body, where
        // the foot's -1 and the body's 1 add up to 0, so the reversed foot is not seen
        static DMesh3 Foot() => Box(3, 3, 3, 5.5, 3.5, 3.5);
        static DMesh3 BodyWithFoot(bool mirrored) => Join(Box(0, 0, 0, 4, 4, 4), mirrored ? Reversed(Foot()) : Foot());
        // cuts the end off the foot (0.125), and nothing else
        static DMesh3 Tool() => Box(5, 3, 2, 7, 4, 4);
        static readonly Ops[] AllOps = { Ops.Union, Ops.Intersection, Ops.Difference };
        static double Expected(Ops op) => op == Ops.Union ? 64.375 + 4 - 0.125 : op == Ops.Intersection ? 0.125 : 64.25;

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, bool repair)
        {
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = repair, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            p.Compute();
            return p;
        }

        static void AssertSolid(SolidBooleanPipeline p, double volume, double tolerance)
        {
            Assert.True(p.Status == PS.Success, p.Status + ": " + p.Error);
            Assert.True(Invariance.AllFinite(p.Result));
            Assert.True(p.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.True(Math.Abs(Invariance.Volume(p.Result) - volume) <= tolerance, "volume " + Invariance.Volume(p.Result) + ", expected " + volume);
        }

        [Fact]
        public void AnInsideOutPart_IsTurned()
        {
            foreach (Ops op in AllOps) {
                DMesh3 a = BodyWithFoot(true);
                var before = new DMesh3(a);
                SolidBooleanPipeline p = Run(a, Tool(), op, true);
                AssertSolid(p, Expected(op), 1e-12);
                // (the run as given has an answer too, without the foot: another one takes its place only with a mark)
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.Contains("as given, the inputs have another result", p.Report.Route.Single().Change);
                // the exact boolean of the turned file: no repair, the same mesh as for the file with the right orientation
                Assert.Empty(p.Report.RepairedInputs);
                Assert.True(Invariance.Volume(Run(BodyWithFoot(false), Tool(), op, false).Result) == Invariance.Volume(p.Result));
                Assert.Equal(before.TriangleIndices().Select(before.GetTriangle), a.TriangleIndices().Select(a.GetTriangle));
                Assert.Same(a, p.Inputs[0]);
                SolidBooleanTurnedInput u = Assert.Single(p.Report.TurnedInputs);
                Assert.Equal((0, 1, 12), (u.Index, u.Parts, u.Triangles));
                Assert.Equal(0.625, u.Volume, 12);
                Assert.Equal(new[] { "TurnParts" }, p.Report.Route.Select(s => s.Name));
                // without the option nothing changes: the foot is lost
                SolidBooleanPipeline off = Run(a, Tool(), op, false);
                Assert.Empty(off.Report.TurnedInputs);
                // (0.25 of the body is gone with it: there the two add up to 0)
                Assert.Equal(PS.Success, off.Status);
                Assert.Equal(op == Ops.Union ? 64 - 0.25 + 4 : op == Ops.Intersection ? 0 : 63.75, Invariance.Volume(off.Result), 12);
            }
        }

        [Fact]
        public void TheWallOfAHollowSpace_Stays()
        {
            DMesh3 hollow = Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(1, 1, 1, 3, 3, 3)));
            SolidBooleanPipeline p = Run(hollow, Box(2, 2, 2, 6, 6, 6), Ops.Union, true);
            AssertSolid(p, 56 + 64 - 8 + 1, 1e-12);
            Assert.Empty(p.Report.TurnedInputs);
            // also one that comes out of the body with less than a half: what it is, the file does not say
            Assert.Null(Turned.Find(Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(1, 1, 1, 4.5, 3, 3))), out _));
        }

        [Fact]
        public void AFileThatIsInsideOutAsAWhole_AndASolidWithItsHollowSpace_AreLeftToTheRepair()
        {
            Assert.Null(Turned.Find(Join(Reversed(Box(0, 0, 0, 4, 4, 4)), Reversed(Box(5, 0, 0, 6, 1, 1))), out _));
            DMesh3 shell = Reversed(Join(Box(6, 0, 0, 9, 3, 3), Reversed(Box(7, 1, 1, 8, 2, 2))));
            DMesh3 a = Join(Box(0, 0, 0, 4, 4, 4), shell);
            Assert.Null(Turned.Find(a, out _));
            AssertSolid(Run(a, Box(20, 0, 0, 21, 1, 1), Ops.Union, true), 64 + 26 + 1, 1e-9);
        }

        [Fact]
        public void InsideOutParts_InEachOther_LeaveNoHole()
        {
            // both are solid (winding numbers -1 and -2). Only the inner one turned would leave the inner one empty
            DMesh3 two = Reversed(Join(Box(6, 0, 0, 9, 3, 3), Box(7, 1, 1, 8, 2, 2)));
            DMesh3 a = Join(Box(0, 0, 0, 4, 4, 4), two);
            Assert.Equal(2, Turned.Find(a, out double volume).Count);
            Assert.Equal(28, volume, 9);
            AssertSolid(Run(a, Box(20, 0, 0, 21, 1, 1), Ops.Union, true), 64 + 27 + 1, 1e-9);
            // an open one inside may as well be the rest of a hollow space: both stay
            DMesh3 open = Box(6.2, 0.2, 0.2, 6.5, 0.5, 0.5);
            open.RemoveTriangle(0);
            Assert.Null(Turned.Find(Join(Box(0, 0, 0, 4, 4, 4), Reversed(Join(Box(6, 0, 0, 9, 3, 3), open))), out _));
            // one that is left (it has a hollow space in it) and one that reaches into it: turned alone, it would cancel the other one where they overlap
            DMesh3 shell = Reversed(Join(Box(6, 0, 0, 9, 3, 3), Reversed(Box(7, 1, 1, 8, 2, 2))));
            DMesh3 b = Join(Box(0, 0, 0, 4, 4, 4), shell, Reversed(Box(8.5, 0.5, 0.5, 12, 1, 1)));
            Assert.Null(Turned.Find(b, out volume));
            Assert.Equal(0, volume);
            // so does the next one, which reaches into that
            Assert.Null(Turned.Find(Join(b, Reversed(Box(11, 0.5, 0.5, 15, 1, 1))), out _));
            SolidBooleanPipeline p = Run(b, Box(20, 0, 0, 21, 1, 1), Ops.Union, true);
            AssertSolid(p, 64 + 26 + 3 * 0.25 + 1, 1e-9);
        }

        [Fact]
        public void OpenParts_FlatParts_AndPlainFiles_Stay()
        {
            DMesh3 open = Reversed(Foot());
            open.RemoveTriangle(0);
            Assert.Null(Turned.Find(Join(Box(0, 0, 0, 4, 4, 4), open), out _));
            Assert.Null(Turned.Find(Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(5, 0, 0, 6, 1, 0))), out _));
            Assert.Null(Turned.Find(Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(5, 0, 0, 6, 1, 1e-12))), out _));
            Assert.Null(Turned.Find(BodyWithFoot(false), out _));
            Assert.Null(Turned.Find(Reversed(Foot()), out _));
            Assert.Null(Turned.Find(new DMesh3(), out _));
        }

        [Fact]
        public void AThinDiagonalPart_IsTurned()
        {
            // a rod of 0.01 x 0.01 x 10 along a diagonal: a hundred-thousandth of its box
            DMesh3 rod = Box(-0.005, -0.005, 0, 0.005, 0.005, 10);
            MeshTransforms.Rotate(rod, Vector3d.Zero, new Quaterniond(new Vector3d(1, -1, 0).Normalized, 54.7));
            MeshTransforms.Translate(rod, new Vector3d(5, 5, 5));
            List<int> part = Assert.Single(Turned.Find(Join(Box(0, 0, 0, 4, 4, 4), Reversed(rod)), out double volume));
            Assert.Equal(12, part.Count);
            Assert.Equal(0.001, volume, 9);
        }

        [Fact]
        public void AThinCurvedWall_IsTurned()
        {
            // a bowl with a wall of a hundred-thousandth of its size: no line between two points of its surface runs far in it
            DMesh3 bowl = Bowl(1, 0.99999);
            List<int> part = Assert.Single(Turned.Find(Join(Box(3, 0, 0, 7, 4, 4), Reversed(bowl)), out double volume));
            Assert.Equal(bowl.TriangleCount, part.Count);
            Assert.InRange(volume, 1e-5, 1e-3);
        }

        // the lower part of a sphere of flat triangles, with an inner copy and the rim between the two
        static DMesh3 Bowl(double outer, double inner)
        {
            const int N = 24, Rows = 10;
            var m = new DMesh3();
            int V(int side, int row, int k) => 1 + side * (1 + Rows * N) + (row - 1) * N + (k + N) % N;
            foreach (double r in new[] { outer, inner }) {
                m.AppendVertex(new Vector3d(0, 0, -r));
                for (int row = 1; row <= Rows; ++row)
                    for (int k = 0; k < N; ++k) {
                        double a = Math.PI * 0.6 * row / Rows, b = 2 * Math.PI * k / N;
                        m.AppendVertex(new Vector3d(r * Math.Sin(a) * Math.Cos(b), r * Math.Sin(a) * Math.Sin(b), -r * Math.Cos(a)));
                    }
            }
            void T(int side, int a, int b, int c) => m.AppendTriangle(a, side == 0 ? b : c, side == 0 ? c : b);
            for (int side = 0; side < 2; ++side)
                for (int k = 0; k < N; ++k) {
                    T(side, side * (1 + Rows * N), V(side, 1, k + 1), V(side, 1, k));
                    for (int row = 1; row < Rows; ++row) {
                        T(side, V(side, row, k), V(side, row, k + 1), V(side, row + 1, k + 1));
                        T(side, V(side, row, k), V(side, row + 1, k + 1), V(side, row + 1, k));
                    }
                }
            for (int k = 0; k < N; ++k) {
                T(0, V(0, Rows, k), V(0, Rows, k + 1), V(1, Rows, k + 1));
                T(0, V(0, Rows, k), V(1, Rows, k + 1), V(1, Rows, k));
            }
            Assert.True(m.IsClosed());
            Assert.True(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x > 0);
            return m;
        }

        [Fact]
        public void APartThatFacesOut_IsLeftAlone()
        {
            // a plain cube in two boxes that are inside out: the winding number in it is 1 - 2, but it is no part to turn
            DMesh3 file = Join(Join(Box(10, 0, 0, 20, 10, 10), Box(1, 1, 1, 2, 2, 2)), Join(Reversed(Box(0, 0, 0, 3, 3, 3)), Reversed(Box(0.5, 0.5, 0.5, 3.5, 3.5, 3.5))));
            Assert.Null(Turned.Find(file, out double volume));
            Assert.Equal(0, volume);
        }

        [Fact]
        public void TheReport_NamesTheInput()
        {
            DMesh3 file = Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(3, 3, 3, 5.5, 3.5, 3.5)));
            foreach (int at in new[] { 0, 1 }) {
                DMesh3 other = Box(5, 2, 2, 7, 4, 4);
                SolidBooleanPipeline p = at == 0 ? Run(file, other, Ops.Union, true) : Run(other, file, Ops.Union, true);
                Assert.True(p.Status == PS.Success, p.Status + ": " + p.Error);
                Assert.Equal(at, Assert.Single(p.Report.TurnedInputs).Index);
            }
        }

        [Fact]
        public void TheCallersChoice_GoesFirst()
        {
            var given = new SolidBooleanPipeline(BodyWithFoot(true), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, AllowInsideOutInputs = true };
            given.Compute();
            Assert.Empty(given.Report.TurnedInputs);
            var nesting = new SolidBooleanPipeline(BodyWithFoot(true), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, Orientation = ExactMeshBoolean.OrientationModes.ByNesting };
            nesting.Compute();
            Assert.Empty(nesting.Report.TurnedInputs);
        }

        [Fact]
        public void APartWithBothSides_IsReadFirst_ThenTheOthersAreTurned()
        {
            DMesh3 extra = Box(10, 0, 0, 11, 1, 1);
            DMesh3 a = Join(BodyWithFoot(true), extra, Reversed(extra));
            SolidBooleanPipeline p = Run(a, Tool(), Ops.Union, true);
            AssertSolid(p, 68.25 + 1, 1e-12);
            Assert.Equal(new[] { "ReadOneSide", "TurnParts" }, p.Report.Route.Select(s => s.Name));
            Assert.Equal(a.TriangleCount, p.Report.InputTriangles[0]);
        }

        [Fact]
        public void TheCache_AndAReusedInstance_GiveTheSame()
        {
            DMesh3 a = BodyWithFoot(true), b = Tool();
            var cache = new SolidBooleanRepairCache();
            var p = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
            for (int round = 0; round < 2; ++round)
                foreach (Ops op in AllOps) {
                    p.Operation = op;
                    p.Compute();
                    AssertSolid(p, Expected(op), 1e-12);
                    Assert.Equal(1, Assert.Single(p.Report.TurnedInputs).Parts);
                    Assert.Equal(Run(a, b, op, true).Result.Vertices(), p.Result.Vertices());
                }
            // the same cache for a run that does not turn
            p.AllowInsideOutInputs = true;
            p.Compute();
            Assert.Empty(p.Report.TurnedInputs);
        }

        // the volume of a file: its union with a box far away
        static void AssertVolume(double volume, bool marked, DMesh3 file, bool turned = false)
        {
            SolidBooleanPipeline p = Run(file, Box(50, 50, 50, 51, 51, 51), Ops.Union, true);
            AssertSolid(p, volume + 1, 1e-6);
            Assert.Equal(marked, p.Report.RepairVolumeNotConfirmed);
            Assert.Equal(turned, p.Report.TurnedInputs.Exists(u => u.Parts > 0));
        }

        [Fact]
        public void HollowSpaces_WhoseWallsLieOverEachOther_StayHollow()
        {
            // 1 - 1 - 1 = -1 between two walls that face inward, as in a solid that is inside out
            DMesh3 body = Box(0, 0, 0, 4, 4, 4), wall = Reversed(Box(1, 1, 1, 3, 3, 3));
            AssertVolume(56, true, Join(body, wall, wall));
            AssertVolume(57, true, Join(body, wall, wall, Reversed(Box(6, 0, 0, 7, 1, 1))));
            AssertVolume(54.4, true, Join(body, Reversed(Box(0.5, 0.5, 0.5, 2.5, 2.5, 2.5)), Reversed(Box(0.5, 0.5, 0.9, 2.5, 2.5, 2.9))));
            // stored at two sizes: the repair fills it, and says so
            AssertVolume(64, true, Join(body, wall, Reversed(Box(1.01, 1.01, 1.01, 2.99, 2.99, 2.99))));
            // (the two walls have the same corners, so they are one part)
            Assert.Null(Turned.Find(Join(body, wall, wall), out _, out int unclear, out int between));
            Assert.Equal((1, 0), (unclear, between));
        }

        [Fact]
        public void APartThatIsMostlyInTheBody_MayBeEither_AndIsMarked()
        {
            // 1.5 of its 2.5 are in the body: the end of a rod, or a hollow space that is open to the side. The boolean takes it for one that cancels (nothing outside, a dent in the body)
            DMesh3 body = Box(0, 0, 0, 4, 4, 4), deep = Reversed(Box(2.5, 1, 1, 5, 2, 2));
            AssertVolume(64 - 1.5, true, Join(body, deep));
            SolidBooleanPipeline p = Run(Join(body, deep), Box(50, 50, 50, 51, 51, 51), Ops.Union, true);
            SolidBooleanTurnedInput u = Assert.Single(p.Report.TurnedInputs);
            Assert.Equal((0, 0, 1, 0), (u.Index, u.Parts, u.UnclearParts, u.Triangles));
            Assert.DoesNotContain("TurnParts", p.Report.Route.Select(s => s.Name));
            // another one that is clear stays as well: turned, it would take away the reason to repair the file, and the first one would be lost
            Assert.Null(Turned.Find(Join(body, deep, Reversed(Box(6, 0, 0, 7, 1, 1))), out _, out int unclear, out int between));
            Assert.Equal((1, 1), (unclear, between));
            // the mark also comes from the cache, and not without the option
            var cached = new SolidBooleanPipeline(Join(body, deep), Box(50, 50, 50, 51, 51, 51), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = new SolidBooleanRepairCache() };
            for (int round = 0; round < 2; ++round) {
                cached.Compute();
                Assert.True(cached.Report.RepairVolumeNotConfirmed);
            }
            Assert.False(Run(Join(body, deep), Box(50, 50, 50, 51, 51, 51), Ops.Union, false).Report.RepairVolumeNotConfirmed);
        }

        [Theory]
        [InlineData(0.93)] [InlineData(0.97)] [InlineData(0.99)]
        public void APartWithAShortEndOutside_IsMarked_AndTheOthersAreTurned(double share)
        {
            // a rod of 3 with this share in the body: the points in it do not find the end, and the boolean loses it with a dent in the body
            DMesh3 body = Box(0, 0, 0, 4, 4, 4), rod = Reversed(Box(4 - 3 * share, 1.5, 1.5, 7 - 3 * share, 2.5, 2.5));
            AssertVolume(64 - 3 * share, true, Join(body, rod));
            AssertVolume(64 - 3 * share + 1, true, Join(body, rod, Reversed(Box(10, 0, 0, 11, 1, 1))), true);
            Turned.Find(Join(body, rod), out _, out int unclear, out int between);
            Assert.Equal((1, 1), (unclear, between));
            foreach (Similarity s in Similarity.All()) {
                Turned.Find(Invariance.Transformed(Join(body, rod), s), out _, out unclear, out between);
                Assert.Equal((1, 1), (unclear, between));
            }
            // wholly in the body: a hollow space
            AssertVolume(64 - 3, false, Join(body, Reversed(Box(0.5, 1.5, 1.5, 3.5, 2.5, 2.5))));
            // also a thin one close to the skin (a step into it can end outside of the body)
            Turned.Find(Join(body, Reversed(Box(1, 1, 3.9998, 3, 3, 3.9999))), out _, out unclear, out _);
            Assert.Equal(0, unclear);
        }

        [Fact]
        public void AnUnclearPart_NotInTheOthers_InARepairedFile_IsNotMarked()
        {
            // an open part that is inside out, and a closed one over it (one would cancel the other), away from the body: the file is refused as open and repaired
            DMesh3 a = Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(6, 0, 0, 9, 3, 3)), Box(7, 1, 1, 7.2, 1.2, 1.2));
            Assert.Null(Turned.Find(a, out _, out int unclear, out int between));
            Assert.Equal((1, 0), (unclear, between));
            SolidBooleanPipeline p = Run(a, Box(50, 50, 50, 51, 51, 51), Ops.Union, true);
            Assert.Equal(PS.Success, p.Status);
            Assert.NotEmpty(p.Report.RepairedInputs);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void APlateWithoutAPointBetweenItsSides_IsUnclear()
        {
            // a plate as thick as the distance of two numbers at its place: no point lies between its two sides
            DMesh3 sliver = Reversed(Box(1e6, 0, 0, 1e6 + 1, 1, 1e-8));
            MeshTransforms.Translate(sliver, new Vector3d(0, 0, 1e8));
            DMesh3 file = Join(Box(0, 0, 0, 4, 4, 4), sliver);
            Turned.Find(file, out _, out int unclear, out int _);
            Assert.Equal(1, unclear);
        }

        [Fact]
        public void ASolidInAHollowSpace_AndAnInsideOutHollowPart_AreLeftToTheRepair()
        {
            DMesh3 body = Box(0, 0, 0, 4, 4, 4), wall = Reversed(Box(1, 1, 1, 3, 3, 3));
            AssertVolume(57, false, Join(body, wall, Box(1.5, 1.5, 1.5, 2.5, 2.5, 2.5)));
            // inside out itself: the file is refused and repaired, and the checks after that find the solid
            AssertVolume(57, false, Join(body, wall, Reversed(Box(1.5, 1.5, 1.5, 2.5, 2.5, 2.5))));
            DMesh3 shell = Reversed(Join(Box(6, 0, 0, 9, 3, 3), Reversed(Box(7, 1, 1, 8, 2, 2))));
            Assert.Null(Turned.Find(Join(body, shell), out _, out int unclear, out int between));
            Assert.Equal((1, 1), (unclear, between));
            AssertVolume(64 + 26, true, Join(body, shell));
            var cached = new SolidBooleanPipeline(Join(body, shell), Box(50, 50, 50, 51, 51, 51), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = new SolidBooleanRepairCache() };
            for (int round = 0; round < 2; ++round) {
                cached.Compute();
                Assert.NotEmpty(cached.Report.RepairedInputs);
                Assert.True(cached.Report.RepairVolumeNotConfirmed);
            }
        }

        [Fact]
        public void APartOverTheOpeningOfAnother_IsTurned()
        {
            // the open box gives the points in it a part of a winding number, so theirs is between -0.9 and -0.5
            DMesh3 open = Box(0, 0, 0, 4, 4, 4);
            foreach (int t in open.TriangleIndices().ToArray())
                if (open.GetTriNormal(t).z > 0.5)
                    open.RemoveTriangle(t, false, false);
            Assert.Single(Turned.Find(Join(open, Reversed(Box(1.5, 1.5, 4.1, 2.5, 2.5, 4.3))), out double volume));
            Assert.Equal(0.2, volume, 9);
        }

        [Fact]
        public void APartInOneWithBothSides_IsLookedAtInTheCopy()
        {
            // as given, the doubled box is nothing, and the part in front of it would be clear. In the copy 1.5 of its 2.5 are in the box
            DMesh3 box = Box(6, 0, 0, 10, 4, 4);
            DMesh3 file = Join(Box(0, 0, 0, 4, 4, 4), box, Reversed(box), Reversed(Box(8.5, 1, 1, 11, 2, 2)));
            Assert.NotNull(Turned.Find(file, out _));
            SolidBooleanPipeline p = Run(file, Box(50, 50, 50, 51, 51, 51), Ops.Union, true);
            Assert.Equal(new[] { "ReadOneSide" }, p.Report.Route.Select(s => s.Name));
            Assert.Equal((0, 1), (p.Report.TurnedInputs[0].Parts, p.Report.TurnedInputs[0].UnclearParts));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            // one without a volume in a part does not keep it from being turned
            DMesh3 core = Box(7, 1, 1, 8, 2, 2);
            foreach (Similarity s in Similarity.All())
                Assert.Single(Turned.Find(Invariance.Transformed(Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(6, 0, 0, 9, 3, 3)), core, Reversed(core)), s), out _));
        }

        [Fact]
        public void ACornerThatIsNotFinite_IsAnOrdinaryRefusal()
        {
            DMesh3 file = BodyWithFoot(true);
            file.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            SolidBooleanPipeline p = Run(file, Tool(), Ops.Union, true), off = Run(file, Tool(), Ops.Union, false);
            Assert.NotEqual(PS.Success, p.Status);
            Assert.Equal(off.Status, p.Status);
            Assert.Empty(p.Report.TurnedInputs);
        }

        [Fact]
        public void AnUnclearPart_IsMarked_AlsoWhereTheBooleanDoesNotRefuse()
        {
            // two hollow spaces that cross. The triangles by which the boolean counts inside-out parts are not where they do, so it does not refuse, and no repair compares the result
            DMesh3 file = Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(0.75, 1, 0.5, 2, 2, 2)), Reversed(Box(1, 0.75, 0.75, 1.75, 1.75, 1.5)));
            var p = new SolidBooleanPipeline(file, Box(50, 50, 50, 51, 51, 51), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = new SolidBooleanRepairCache() };
            for (int round = 0; round < 2; ++round) {
                p.Compute();
                AssertSolid(p, 64 - 1.875 - 0.5625 + 0.421875 + 1, 1e-12);
                Assert.Empty(p.Report.RepairedInputs);
                Assert.Equal((0, 2), (Assert.Single(p.Report.TurnedInputs).Parts, p.Report.TurnedInputs[0].UnclearParts));
                Assert.True(p.Report.RepairVolumeNotConfirmed);
            }
        }

        [Fact]
        public void AnOpenPartThatIsInsideOut_KeepsTheOneOverIt_AndAllOthers()
        {
            // turned, the closed one would cancel the open one where they overlap
            DMesh3 open = Reversed(Box(6, 0, 0, 9, 3, 3));
            open.RemoveTriangle(0);
            DMesh3 a = Join(Box(0, 0, 0, 4, 4, 4), open, Reversed(Box(6.5, 0.5, 0.5, 9.5, 1, 1)), Reversed(Box(20, 0, 0, 21, 1, 1)));
            Assert.Null(Turned.Find(a, out _, out int unclear, out _));
            Assert.Equal(1, unclear);
        }

        [Fact]
        public void EveryFrame_TurnsTheSamePart()
        {
            DMesh3 a = Join(BodyWithFoot(true), Reversed(Box(1, 1, 1, 2, 2, 2)));
            List<int> first = Assert.Single(Turned.Find(a, out double volume));
            Assert.Equal(0.625, volume, 12);
            foreach (Similarity s in Similarity.All())
                Assert.Equal(first, Assert.Single(Turned.Find(Invariance.Transformed(a, s), out _)));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                Turned.Find(Invariance.Transformed(a, s), out double scaled);
                Assert.Equal(volume * s.Scale * s.Scale * s.Scale, scaled);
            }
        }

        // the search for such parts comes after the first run and is left out where an answer shows that there is none
        static List<string> Steps(DMesh3 a, DMesh3 b, Ops op, out SolidBooleanPipeline p, bool always = false, Action<SolidBooleanPipeline, string> at = null)
        {
            var steps = new List<string>();
            var run = p = new SolidBooleanPipeline(a, b, op) { TurnSearchAlwaysForTests = always, RepairOnRefusalRemember = false };
            run.TurnStepsForTests = s => {
                steps.Add(s);
                at?.Invoke(run, s);
            };
            run.Compute();
            return steps;
        }

        [Fact]
        public void ASolidWithHollowSpaces_IsNotSearched()
        {
            DMesh3 hollow = Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(1, 1, 1, 2, 2, 2)), Reversed(Box(2.5, 1, 1, 3, 2, 2)), Box(1.25, 1.25, 1.25, 1.75, 1.75, 1.75));
            foreach (Ops op in AllOps)
                foreach (bool swap in new[] { false, true }) {
                    DMesh3 tool = Box(1.5, 1.5, 1.5, 6, 6, 6);
                    Assert.Empty(Steps(swap ? tool : hollow, swap ? hollow : tool, op, out SolidBooleanPipeline p));
                    Assert.Equal(PS.Success, p.Status);
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                }
        }

        // (3, 2, 4) to (8, 7, 7) with an inside-out bar from y = 1 to 3: as given a dent, turned a solid with the bar's end. The small box lies wholly in the dent, so that no surface of it is near a surface with a
        // winding number of -1, and an Intersection does not look at the crossings of the bar and the body
        [Theory]
        [InlineData(Ops.Union, 87.0)]
        [InlineData(Ops.Intersection, 0.125)]
        [InlineData(Ops.Difference, 86.875)]
        public void ABodyInTheDentOfAnInsideOutPart_IsSeen(Ops op, double volume)
        {
            DMesh3 a = Join(Box(3, 2, 4, 8, 7, 7), Reversed(Box(4, 1, 5, 7, 3, 8))), small = Box(5, 2.2, 5.2, 5.5, 2.7, 5.7);
            Assert.Equal(new[] { "search", "turned run" }, Steps(a, small, op, out SolidBooleanPipeline p));
            AssertSolid(p, volume, 1e-9);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            Assert.Contains("as given, the inputs have another result", p.Report.Route.Single(s => s.Name == "TurnParts").Change);
            if (op == Ops.Difference)
                return;
            Steps(small, a, op, out p);
            AssertSolid(p, volume, 1e-9);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void AnAnswerAsGiven_StaysWhereTheTurnedRunFails()
        {
            DMesh3 a = BodyWithFoot(true), open = Box(0, 0, 0, 1, 1, 1);
            open.RemoveTriangle(0);
            foreach (Ops op in AllOps) {
                List<string> steps = Steps(a, Tool(), op, out SolidBooleanPipeline p, false, (run, s) => {
                    if (s == "turned run")
                        run.Inputs[0] = open;
                });
                Assert.Equal(new[] { "search", "turned run", "run as given" }, steps);
                Assert.Equal(PS.Success, p.Status);
                Assert.Equal(op == Ops.Union ? 64 - 0.25 + 4 : op == Ops.Intersection ? 0 : 63.75, Invariance.Volume(p.Result), 12);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                SolidBooleanTurnedInput u = Assert.Single(p.Report.TurnedInputs);
                Assert.Equal((0, 1), (u.Parts, u.UnclearParts));
                Assert.DoesNotContain(p.Report.Route, s => s.Name == "TurnParts");
            }
        }

        // what the search leaves out changes nothing: the same answers as with a search after every run, and one that differs from the run without RepairOnRefusal is marked
        [Fact]
        public void RandomScenes_TheSearchLeavesNothingOut()
        {
            int searched = 0, left = 0, changed = 0;
            for (int seed = 0; seed < 70; ++seed) {
                var r = new Random(seed);
                double at() => r.Next(8) + (seed % 3 == 0 ? 0.25 * r.NextDouble() : 0);
                DMesh3 body()
                {
                    var parts = new List<DMesh3>();
                    for (int n = 1 + r.Next(3), k = 0; k < n; ++k) {
                        var o = new Vector3d(at(), at(), at());
                        var d = new Vector3d(1 + at(), 1 + at(), 1 + at());
                        DMesh3 box(double from, double to) => Box(o.x + from * d.x, o.y + from * d.y, o.z + from * d.z, o.x + to * d.x, o.y + to * d.y, o.z + to * d.z);
                        int kind = r.Next(5);
                        parts.Add((kind == 0 || kind == 2) && k > 0 ? Reversed(box(0, 1)) : box(0, 1));
                        if (kind == 1) {
                            parts.Add(Reversed(box(0.25, 0.75)));
                            if (r.Next(2) == 0)
                                parts.Add(box(0.375, 0.625));
                        }
                    }
                    return Join(parts.ToArray());
                }
                DMesh3 a = body(), b = body();
                // (half of them: a small box in the first body, eg wholly in the dent of an inside-out part)
                if (seed % 2 == 1) {
                    AxisAlignedBox3d box = a.CachedBounds;
                    Vector3d o = box.Min + new Vector3d(r.NextDouble() * box.Width, r.NextDouble() * box.Height, r.NextDouble() * box.Depth);
                    b = Box(o.x, o.y, o.z, o.x + 0.25, o.y + 0.25, o.z + 0.25);
                    if (seed % 4 == 1)
                        (a, b) = (b, a);
                }
                foreach (Ops op in AllOps) {
                    int steps = Steps(a, b, op, out SolidBooleanPipeline p).Count;
                    Steps(a, b, op, out SolidBooleanPipeline all, true);
                    Assert.Equal(all.Status, p.Status);
                    if (p.Status != PS.Success)
                        continue;
                    double volume = Invariance.Volume(p.Result);
                    Assert.True(Math.Abs(volume - Invariance.Volume(all.Result)) < 1e-6, "seed " + seed + " " + op);
                    Assert.Equal(all.Report.RepairVolumeNotConfirmed, p.Report.RepairVolumeNotConfirmed);
                    _ = steps > 0 ? ++searched : ++left;
                    var off = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = false };
                    if (off.Compute() && Math.Abs(volume - Invariance.Volume(off.Result)) > 1e-6) {
                        ++changed;
                        Assert.True(p.Report.RepairVolumeNotConfirmed, "seed " + seed + " " + op);
                    }
                }
            }
            Assert.True(searched > 20 && left > 20 && changed > 2, searched + " searched, " + left + " not, " + changed + " changed");
        }

        // turned, the first input gains the end of its foot (0.625) and the second one cuts as much off its bar: another solid with the same volume and the same area
        [Fact]
        public void ADifferenceThatGainsWhatItLoses_IsMarked()
        {
            DMesh3 a = Join(Box(0, 0, 0, 4, 4, 4), Reversed(Box(3, 2.5, 2.5, 5.5, 3, 3)), Box(0.9, 10, 0, 5, 12.5, 2.5));
            DMesh3 b = Join(Box(-4.5, 9.25, -0.75, -0.5, 13.25, 3.25), Reversed(Box(-1.5, 9.75, -0.25, 1, 12.75, 2.75)));
            var asGiven = new SolidBooleanPipeline(a, b, Ops.Difference) { RepairOnRefusal = false };
            Assert.True(asGiven.Compute(), asGiven.Error);
            var p = new SolidBooleanPipeline(a, b, Ops.Difference);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(Invariance.Volume(asGiven.Result), Invariance.Volume(p.Result), 9);
            Assert.Equal(5.0, asGiven.Result.CachedBounds.Max.x);
            Assert.Equal(5.5, p.Result.CachedBounds.Max.x);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the inside-out part is in the second input of a Difference, or two of them cross each other and no other surface: the first run has an answer, and its self-crossings are not known
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AnInsideOutPart_ThatTheFirstRunDoesNotSee_IsLookedFor(bool two)
        {
            DMesh3 small = two ? Box(3.4, 5.3, 2.2, 3.9, 5.7, 2.6) : Box(2.3, 2.7, 2.1, 3.1, 3.5, 2.9);
            DMesh3 b = two ? Join(Box(2, 2, 0, 7, 7, 5), Reversed(Box(3.2, 3.1, 2.4, 5.7, 5.8, 4.9)), Reversed(Box(3, 4.1, 1.2, 5.8, 5.9, 3.7)))
                : Join(Box(0, 1, 1, 7, 6, 7), Reversed(Box(2, 3, 1, 8, 5, 6)));
            Assert.NotEmpty(Steps(small, b, Ops.Difference, out SolidBooleanPipeline p));
            Steps(small, b, Ops.Difference, out SolidBooleanPipeline all, true);
            Assert.Equal((all.Status, all.Report.RepairVolumeNotConfirmed), (p.Status, p.Report.RepairVolumeNotConfirmed));
            Assert.Equal(PS.Success, p.Status);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }
    }
}
