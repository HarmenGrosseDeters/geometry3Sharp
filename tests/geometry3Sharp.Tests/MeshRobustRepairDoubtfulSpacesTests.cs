using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Hollow spaces of the result that the input does not clearly have were not reported. #4679: a space that was open to the outside in the input and is an inner space of the result, behind a lid that the repair made, was not reported </summary>
    public class MeshRobustRepairDoubtfulSpacesTests
    {
        const MeshRobustRepair.Losses Unclear = MeshRobustRepair.Losses.UnclearHollowSpace;

        static DMesh3 Box(Vector3d min, Vector3d max, bool inward = false, int n = 6)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward) m.ReverseOrientation();
            return m;
        }

        static DMesh3 Without(DMesh3 m, Func<Vector3d, bool> gone)
        {
            foreach (int t in m.TriangleIndices().ToArray())
                if (gone(m.GetTriCentroid(t))) m.RemoveTriangle(t);
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        // a body with an opening in its top, and below it a tub without a lid that does not quite reach up to it, eg the cockpit of an airplane
        static DMesh3 Cockpit(bool opening) => Join(Without(Box(Vector3d.Zero, 10 * Vector3d.One), p => opening && p.z > 9.99 && Math.Abs(p.x - 5) < 3 && Math.Abs(p.y - 5) < 3),
            Without(Box(new Vector3d(2.5, 2.5, 4), new Vector3d(7.5, 7.5, 9.9), true), p => p.z > 9.89));

        // the outer wall of a disk and the walls of two holes, all without the flat faces
        static DMesh3 Disk(double recess)
        {
            DMesh3 wall(double x, double radius, double z0, double z1, bool inward)
            {
                var m = new DMesh3();
                const int n = 32;
                for (int i = 0; i < 2 * n; ++i)
                    m.AppendVertex(new Vector3d(x + radius * Math.Cos(Math.PI * (i / 2) / (n / 2)), radius * Math.Sin(Math.PI * (i / 2) / (n / 2)), i % 2 == 0 ? z0 : z1));
                for (int i = 0; i < n; ++i) {
                    int a = 2 * i, b = 2 * ((i + 1) % n);
                    m.AppendTriangle(a, b, b + 1);
                    m.AppendTriangle(a, b + 1, a + 1);
                }
                if (inward) m.ReverseOrientation();
                return m;
            }
            return Join(wall(0, 10, 0, 4, false), wall(-4.5, 2, recess, 4 - recess, true), wall(4.5, 2, recess, 4 - recess, true));
        }

        [Fact]
        public void AnOpenTubThatGetsALid_IsReported()
        {
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(Cockpit(true), sim));
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.Equal(1, r.DoubtfulHollowSpaces);
                // (the lids over opening and tub are a new wall 0.1 thick, near the limit for ThinNewWall: 0.5 % of the diagonal of the box, which a rotation changes)
                Assert.Equal(Unclear, r.ResultLosses & ~MeshRobustRepair.Losses.ThinNewWall);
                // (computed twice, the second time with nothing to report)
                r.MarkLostSurface = false;
                Assert.True(r.Apply());
                Assert.Equal((0, MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
            }
        }

        // the same tub in a body without the opening: nobody could look into it
        [Fact]
        public void ASpaceThatWasClosedOff_IsNot()
        {
            var r = new MeshRobustRepair(Cockpit(false));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(1000 - 25 * 5.9, Invariance.Volume(r.Mesh), 6);
            Assert.Equal((0, MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
        }

        // #4698, #4699: a solid inside a shell with 7 of 12 triangles turned: the shell counts as turned, the solid then as a hollow space
        [Theory]
        [InlineData(0, 0)]
        [InlineData(5, 0)]      // (most of the shell runs outward: two solids)
        [InlineData(7, 1)]
        [InlineData(10, 1)]
        [InlineData(12, 0)]     // (all of it runs inward: the file is inside out)
        public void ASolidInAShellWithTurnedTriangles_IsDoubtful(int turned, int doubtful)
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 shell = Box(Vector3d.Zero, 2 * Vector3d.One, false, 2);
                foreach (int t in shell.TriangleIndices().Take(turned).ToArray()) shell.ReverseTriOrientation(t);
                DMesh3 m = Invariance.Transformed(Join(shell, Box(0.5 * Vector3d.One, 1.5 * Vector3d.One, false, 2)), sim);
                var robust = new MeshRobustRepair(new DMesh3(m));
                Assert.True(robust.Apply(), robust.ResultReason);
                Assert.Equal((doubtful, doubtful > 0 ? Unclear : MeshRobustRepair.Losses.None), (robust.DoubtfulHollowSpaces, robust.ResultLosses));
                var auto = new MeshAutoRepair(new DMesh3(m));
                Assert.True(auto.Apply());
                Assert.Equal(doubtful, auto.DoubtfulHollowSpaces);
            }
        }

        // the limit is a thousandth of the input's surface, as for the other marks (cube of 10: 0.6)
        [Theory]
        [InlineData(0.2, 0)]
        [InlineData(0.5, 1)]
        public void ASmallSolidInAShellWithTurnedTriangles_CountsFromAThousandth(double size, int doubtful)
        {
            DMesh3 shell = Box(Vector3d.Zero, 10 * Vector3d.One, false, 2);
            foreach (int t in shell.TriangleIndices().Take(10).ToArray()) shell.ReverseTriOrientation(t);
            var r = new MeshRobustRepair(Join(shell, Box(5 * Vector3d.One, (5 + size) * Vector3d.One, false, 2)));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(doubtful, r.DoubtfulHollowSpaces);
        }
        [Theory]
        [InlineData(0.4, 0)]
        [InlineData(1, 1)]
        public void ASmallOpenTub_CountsFromAThousandth(double width, int doubtful)
        {
            double h = 0.5 * width;
            DMesh3 body = Without(Box(Vector3d.Zero, 10 * Vector3d.One, false, 51), p => p.z > 9.99 && Math.Abs(p.x - 5) < h && Math.Abs(p.y - 5) < h),
                tub = Without(Box(new Vector3d(4.9 - h, 4.9 - h, 9), new Vector3d(5.1 + h, 5.1 + h, 9.95), true), p => p.z > 9.94);
            var r = new MeshRobustRepair(Join(body, tub));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(doubtful, r.DoubtfulHollowSpaces);
        }

        // the shell that counts is the smallest one around the solid: not the block whose hollow space it lies in, nor a body beside it
        [Fact]
        public void OtherBodiesDontHideATurnedShell()
        {
            DMesh3 shell = Box(-5 * Vector3d.One, 5 * Vector3d.One, false, 2);
            foreach (int t in shell.TriangleIndices().Take(10).ToArray()) shell.ReverseTriOrientation(t);
            var r = new MeshRobustRepair(Join(shell, Box(-2 * Vector3d.One, 2 * Vector3d.One, false, 2), Box(-10 * Vector3d.One, 10 * Vector3d.One), Box(-7 * Vector3d.One, 7 * Vector3d.One, true),
                Box(new Vector3d(20, 0, 0), new Vector3d(25, 5, 5))));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal((1, Unclear), (r.DoubtfulHollowSpaces, r.ResultLosses));
        }

        // a hollow block stored inside out as a whole says clearly what it is, also beside a right one and in the hollow space of a right one
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AWholeBlockInsideOut_HasAClearSpace(bool inAnother)
        {
            DMesh3 m = Join(Box(-5 * Vector3d.One, 5 * Vector3d.One, true, 2), Box(-2 * Vector3d.One, 2 * Vector3d.One, false, 2));
            m = inAnother ? Join(m, Box(-10 * Vector3d.One, 10 * Vector3d.One), Box(-7 * Vector3d.One, 7 * Vector3d.One, true)) : Join(m, Box(new Vector3d(20, 0, 0), new Vector3d(25, 5, 5)));
            var r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(inAnother ? 8000 - 2744 + 936 : 936 + 125, Invariance.Volume(r.Mesh), 6);
            Assert.Equal(0, r.DoubtfulHollowSpaces);
        }

        // such a block in a frame: that has a larger box and less volume than the block, but it is not what encloses the space
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AWholeBlockInsideOut_InAFrame_HasAClearSpace(bool cage)
        {
            DMesh3 frame = Box(-8 * Vector3d.One, 8 * Vector3d.One, false, 2);
            for (int axis = cage ? 0 : 2; axis < 3; ++axis) {
                Vector3d half = 7.2 * Vector3d.One;
                half[axis] = 9;
                var cut = new ExactMeshBoolean(frame, Box(-half, half, false, 2), ExactMeshBoolean.Operations.Difference);
                Assert.True(cut.Compute(), cut.Error);
                frame = cut.Result;
            }
            double volume = 936 + Invariance.Volume(frame);
            var r = new MeshRobustRepair(Join(Box(-5 * Vector3d.One, 5 * Vector3d.One, true, 2), Box(-2 * Vector3d.One, 2 * Vector3d.One, false, 2), frame));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(volume, Invariance.Volume(r.Mesh), 6);
            Assert.Equal((0, MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
        }

        // such a block that touches another one: both are one part of the result, half of which runs against the file
        [Fact]
        public void AWholeBlockInsideOut_ThatTouchesAnother_HasAClearSpace()
        {
            var r = new MeshRobustRepair(Join(Box(new Vector3d(6, -2, -2), new Vector3d(10, 2, 2), true), Box(new Vector3d(7, -1, -1), new Vector3d(9, 1, 1)), Box(new Vector3d(2, -2, -2), new Vector3d(6, 2, 2))));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.InRange(Invariance.Volume(r.Mesh), 119.99, 120.01);
            Assert.Equal((0, MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
        }

        // where the share x of the shell runs inward, the file winds 2 - 2 x times around the solid in it: the limit is where a tenth does not. The middles of one side, and of two (seen from inside, about 9 % of all each)
        [Theory]
        [InlineData(1, 0)]
        [InlineData(2, 1)]
        public void AShellThatRunsOutwardInPart_IsDoubtfulFromATenth(int sides, int doubtful)
        {
            DMesh3 shell = Box(-5 * Vector3d.One, 5 * Vector3d.One, true), solid = Box(-2 * Vector3d.One, 2 * Vector3d.One);
            foreach (int t in shell.TriangleIndices().Where(t => {
                Vector3d p = shell.GetTriCentroid(t);
                return Math.Abs(p.x) < 3 && Math.Abs(p.y) < 3 && (p.z > 4.99 || (sides == 2 && p.z < -4.99));
            }).ToArray())
                shell.ReverseTriOrientation(t);
            Assert.Equal(doubtful, MeshRepairDoubtfulSpaces.Count(Join(shell, solid), Join(Box(-5 * Vector3d.One, 5 * Vector3d.One), Box(-2 * Vector3d.One, 2 * Vector3d.One, true)), null));
        }

        // a wall of which only a part runs against the file is not turned: 7 of 12 triangles
        [Fact]
        public void AWallThatIsTurnedInPart_IsNotDoubtful()
        {
            DMesh3 turned(DMesh3 m, int count)
            {
                foreach (int t in m.TriangleIndices().Take(count).ToArray()) m.ReverseTriOrientation(t);
                return m;
            }
            DMesh3 outer() => Box(Vector3d.Zero, 2 * Vector3d.One, false, 2);
            DMesh3 inner(bool inward) => Box(0.5 * Vector3d.One, 1.5 * Vector3d.One, inward, 2);
            int count(int turnedTriangles) => MeshRepairDoubtfulSpaces.Count(Join(turned(outer(), 10), turned(inner(true), turnedTriangles)), Join(outer(), inner(true)), null);
            Assert.Equal((0, 1), (count(7), count(12)));
        }

        // (a lid on a solid is no hollow space)
        [Fact]
        public void TwoOpenBoxes_HaveNone()
        {
            var r = new MeshRobustRepair(Join(Without(Box(Vector3d.Zero, 5 * Vector3d.One), p => p.z > 4.99), Without(Box(new Vector3d(20, 0, 0), new Vector3d(25, 5, 5)), p => p.z > 4.99)));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(0, r.DoubtfulHollowSpaces);
        }

        // a hollow block with a hole of 1 x 1 in both walls: near to each other one can look in, far apart hardly (a small opening is no reason to doubt the space)
        [Theory]
        [InlineData(8, 1)]
        [InlineData(3.5, 0)]
        public void OnlyAWideWayIn_MakesASpaceDoubtful(double top, int doubtful)
        {
            bool hole(Vector3d p) => Math.Abs(p.x - 5) < 0.5 && Math.Abs(p.y - 5) < 0.5;
            var r = new MeshRobustRepair(Join(Without(Box(Vector3d.Zero, 10 * Vector3d.One, false, 21), p => p.z > 9.99 && hole(p)),
                Without(Box(2 * Vector3d.One, new Vector3d(8, 8, top), true, 13), p => p.z > top - 0.01 && hole(p))));
            Assert.True(r.Apply(), r.ResultReason);
            var parts = new MeshConnectedComponents(r.Mesh);
            parts.FindConnectedT();
            Assert.Equal(2, parts.Count);
            Assert.Equal(doubtful, r.DoubtfulHollowSpaces);
        }

        [Theory]
        [InlineData(SolidBooleanPipeline.InputRepairModes.AutoRepair)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.Refuse)]      // (repaired by RepairOnRefusal)
        public void TheReportOfThePipeline_HasTheCount(SolidBooleanPipeline.InputRepairModes mode)
        {
            var p = new SolidBooleanPipeline(new[] { Cockpit(true), Box(new Vector3d(4, 4, -2), new Vector3d(6, 6, 2)) }, ExactMeshBoolean.Operations.Union) { InputRepair = mode, RepairOnRefusal = mode == SolidBooleanPipeline.InputRepairModes.Refuse, RepairOnRefusalRefuseNotConfirmed = false };
            p.Compute();
            SolidBooleanInputRepair r = p.Report.RepairedInputs.Single(x => x.Index == 0);
            Assert.Equal((mode == SolidBooleanPipeline.InputRepairModes.Refuse ? "MeshRobustRepair" : "MeshAutoRepair", 1), (r.Method, r.DoubtfulHollowSpaces));
        }

        // the same where every closed copy lost another body of the file (its cracks are wider than each weld), far from the operation
        [Fact]
        public void TheReportOfThePipeline_HasTheCount_OfACopyWithLosses()
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = 10, EdgeVertices = 8, NoSharedVertices = false }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, 40, 0, 0);
            var p = new SolidBooleanPipeline(Join(Cockpit(true), SolidBooleanPipelineAutoRepairLossTests.Cracked(ball, 1e-3, 1)), Box(new Vector3d(4, 4, -2), new Vector3d(6, 6, 2)), ExactMeshBoolean.Operations.Intersection) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair };
            Assert.True(p.Compute(), p.Error);
            SolidBooleanInputRepair r = p.Report.RepairedInputs.Single(x => x.Index == 0);
            Assert.Equal(("MeshAutoRepair", 1), (r.Method, r.DoubtfulHollowSpaces));
        }

        [Fact]
        public void ThroughHolesOfADiskWithoutFaces_AreDoubtful()
        {
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshAutoRepair(Invariance.Transformed(Disk(0.01), sim));
                Assert.True(r.Apply());
                Assert.Equal((2, 2), (r.KeptHollowSpaces, r.DoubtfulHollowSpaces));
            }
            // (with the faces they are holes)
            var closed = new MeshAutoRepair(Join(Box(Vector3d.Zero, 10 * Vector3d.One), Box(3 * Vector3d.One, 6 * Vector3d.One, true)));
            Assert.True(closed.Apply());
            Assert.Equal((1, 0), (closed.KeptHollowSpaces, closed.DoubtfulHollowSpaces));
        }

        // the questions that the marks of this class ask CancelF, for tests that count them
        internal static int Questions(DMesh3 given, MeshRobustRepair r)
        {
            int n = 1;      // (whether to look at all)
            Func<bool> ask = () => { ++n; return false; };
            MeshRepairDoubtfulSpaces.Count(given, r.Mesh, ask);
            if ((r.ResultLosses & MeshRobustRepair.Losses.NarrowSpace) == 0 && r.ResultPath != MeshRobustRepair.ResultPaths.Solidify && r.ResultPath != MeshRobustRepair.ResultPaths.AlphaWrap)
                MeshRepairDoubtfulSpaces.IsCutOff(given, r.Mesh, ask);
            return n;
        }

        // a block of 20 x 10 x 10 with a bore from the right to x = end
        static DMesh3 Bore(double end, double half = 2, int n = 3)
        {
            var cut = new ExactMeshBoolean(Box(Vector3d.Zero, new Vector3d(20, 10, 10)), Box(new Vector3d(end, 5 - half, 5 - half), new Vector3d(21, 5 + half, 5 + half), false, n), ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute(), cut.Error);
            return cut.Result;
        }

        // the result has a lid at x = 9 in the bore: what the file has there decides
        [Fact]
        public void ABoreThatIsFilledHalfway_IsCutOff()
        {
            DMesh3 file = Bore(4), result = Bore(9);
            Assert.True(MeshRepairDoubtfulSpaces.IsCutOff(file, result, null));
            Assert.False(MeshRepairDoubtfulSpaces.IsCutOff(file, file, null));
            Assert.False(MeshRepairDoubtfulSpaces.IsCutOff(file, result, () => true));
            // a lid of many small triangles counts as one; one below a thousandth of the surface does not
            Assert.True(MeshRepairDoubtfulSpaces.IsCutOff(file, Bore(9, 2, 9), null));
            Assert.False(MeshRepairDoubtfulSpaces.IsCutOff(Bore(4, 0.3), Bore(9, 0.3), null));
            // what lies behind the lid is still there, as a space of its own
            Assert.False(MeshRepairDoubtfulSpaces.IsCutOff(file, Join(Bore(9), Box(new Vector3d(4, 3, 3), new Vector3d(8.99, 7, 7), true)), null));
            // the report of a repair with this result says so
            foreach (DMesh3 input in new[] { file, result }) {
                var r = new MeshRobustRepair(new DMesh3(result));
                Assert.True(r.Apply(), r.ResultReason);
                r.mark_doubtful_spaces(input);
                Assert.Equal((0, input == file ? MeshRobustRepair.Losses.NarrowSpace : MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
            }
            // it ends there, the end itself is missing; or it goes on at some of its four sides
            DMesh3 open = Without(Bore(9), p => p.x > 8.99 && p.x < 9.01 && Math.Abs(p.y - 5) < 2 && Math.Abs(p.z - 5) < 2);
            for (int sides = 0; sides < 5; ++sides)
                Assert.Equal((sides, sides > 1), (sides, MeshRepairDoubtfulSpaces.IsCutOff(Join(open, Without(Box(new Vector3d(4, 3, 3), new Vector3d(9, 7, 7), true),
                    p => p.x < 4.01 || p.x > 8.99 || p.y < 3.01 && sides < 1 || p.z > 6.99 && sides < 2 || p.y > 6.99 && sides < 3 || p.z < 3.01 && sides < 4)), result, null)));
        }

        // the file goes on at one of the two long sides of the lid: 40 % of its rim
        [Fact]
        public void ABoreThatGoesOnAtLessThanHalfOfTheRim_IsNotCutOff()
        {
            Vector3d min = new Vector3d(9, 3, 4.5), max = new Vector3d(21, 7, 5.5);
            var cut = new ExactMeshBoolean(Box(Vector3d.Zero, new Vector3d(20, 10, 10)), Box(min, max), ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute(), cut.Error);
            DMesh3 open = Without(new DMesh3(cut.Result), p => p.x > 8.99 && p.x < 9.01 && Math.Abs(p.y - 5) < 2 && Math.Abs(p.z - 5) < 0.5);
            bool cutOff(int sides) => MeshRepairDoubtfulSpaces.IsCutOff(Join(open, Without(Box(new Vector3d(4, 3, 4.5), new Vector3d(9, 7, 5.5), true),
                p => p.x < 4.01 || p.x > 8.99 || p.y < 3.01 || p.y > 6.99 || p.z > 5.49 && sides < 2)), cut.Result, null);
            Assert.Equal((false, true), (cutOff(1), cutOff(2)));
        }

        // the grid step makes all of the surface anew: that it lies apart from the file says nothing
        [Fact]
        public void AResultOfTheGridStep_IsNotAskedForNewSurface()
        {
            var r = new MeshRobustRepair(Join(Box(Vector3d.Zero, 10 * Vector3d.One), Without(Box(new Vector3d(3, 3, 3), new Vector3d(7, 7, 10), true), p => p.z < 3.01 || p.z > 9.99))) { RepairF = x => new DMesh3(), ExactResolve = false };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal((MeshRobustRepair.ResultPaths.Solidify, MeshRobustRepair.Losses.None), (r.ResultPath, r.ResultLosses & MeshRobustRepair.Losses.NarrowSpace));
        }

        // the inner wall of a bottle: it is open at the top and runs against the upper part of the space, so that one half reads as solid and the other as hollow
        [Fact]
        public void AnInnerSpaceWithALidAcrossItsWalls_IsDoubtful()
        {
            DMesh3 file(double end) => Join(Box(Vector3d.Zero, new Vector3d(10, 10, 20)), Without(Box(new Vector3d(3, 3, end), new Vector3d(7, 7, 19), true), p => p.z < end + 0.01));
            DMesh3 result = Join(Box(Vector3d.Zero, new Vector3d(10, 10, 20)), Box(new Vector3d(3, 3, 14), new Vector3d(7, 7, 19), true));
            Assert.Equal((0, 1), (MeshRepairDoubtfulSpaces.Count(file(14), result, null), MeshRepairDoubtfulSpaces.Count(file(1), result, null)));
        }

        // a small hollow space in solid material, which the repair left between faces that it closed one by one
        [Fact]
        public void AHollowSpaceInSolidMaterial_IsDoubtful()
        {
            DMesh3 block(params DMesh3[] more) => Join(more.Prepend(Box(Vector3d.Zero, 20 * Vector3d.One)).ToArray());
            DMesh3 space = Box(new Vector3d(8, 8, 8), new Vector3d(9, 9, 9), true, 2), small = Box(new Vector3d(8, 8, 8), new Vector3d(8.5, 8.5, 8.5), true, 2);
            int count(DMesh3 file, DMesh3 result) => MeshRepairDoubtfulSpaces.Count(file, result, null);
            Assert.Equal((1, 0), (count(block(), block(space)), count(block(), block(small))));      // (6 and 1.5 of 2,400)
            // the file has all of its wall, but another body covers it: that is counted elsewhere (WallsAcrossBodies)
            Assert.Equal(0, count(block(space, Box(new Vector3d(7, 7, 7), new Vector3d(10, 10, 10))), block(space)));
            // the file has it, though not all of its wall
            Assert.Equal(0, count(block(Without(new DMesh3(space), p => p.z > 8.99)), block(space)));
            // two of its six sides are missing: in the middle the file is a third solid
            DMesh3 wide = Box(8 * Vector3d.One, 12 * Vector3d.One, true, 2);
            Assert.Equal(0, count(block(Without(new DMesh3(wide), p => p.z > 11.99 || p.z < 8.01)), block(wide)));
        }
    }
}
