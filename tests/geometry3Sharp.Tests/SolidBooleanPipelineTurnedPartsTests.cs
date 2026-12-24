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
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = repair };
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
            var given = new SolidBooleanPipeline(BodyWithFoot(true), Tool(), Ops.Union) { RepairOnRefusal = true, AllowInsideOutInputs = true };
            given.Compute();
            Assert.Empty(given.Report.TurnedInputs);
            var nesting = new SolidBooleanPipeline(BodyWithFoot(true), Tool(), Ops.Union) { RepairOnRefusal = true, Orientation = ExactMeshBoolean.OrientationModes.ByNesting };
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
            var p = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalCache = cache };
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
    }
}
