using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Modes = gs.SolidBooleanPipeline.InputRepairModes;

namespace geometry3Sharp.Tests
{
    // InputRepair (#3414): MeshAutoRepair can throw away most of a file with cracks and still give a closed mesh. The pipeline compares each copy with the input, tries wider welds and else refuses
    public class SolidBooleanPipelineAutoRepairLossTests
    {
        static DMesh3 Ball()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 10, EdgeVertices = 8, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        // every triangle with its own corners, each moved by up to size along every axis
        internal static DMesh3 Cracked(DMesh3 m, double size, int seed)
        {
            var r = new Random(seed);
            var c = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                var n = new int[3];
                for (int k = 0; k < 3; ++k)
                    n[k] = c.AppendVertex(m.GetVertex(v[k]) + 2 * size * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                c.AppendTriangle(n[0], n[1], n[2]);
            }
            return c;
        }

        static DMesh3 Far() { return Box(100, 0.5); }

        static DMesh3 Box(double center, double half)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new Vector3d(center, center, center), new Vector3d(half, half, half)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        [Theory]
        [InlineData(1e-7, 20)]
        [InlineData(3e-7, 20)]
        [InlineData(1e-6, 19)]
        [InlineData(3e-6, 19)]
        [InlineData(1e-5, 0)]
        public void ABallWithCracks_IsRightOrRefused(double size, int leastRight)
        {
            DMesh3 ball = Ball();
            int right = 0;
            for (int seed = 0; seed < 20; ++seed) {
                var p = new SolidBooleanPipeline(Cracked(ball, size, seed), Far(), Ops.Union) { InputRepair = Modes.AutoRepair };
                if (!p.Compute()) {
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                    continue;
                }
                double volume = Invariance.Volume(p.Result) - 1;
                Assert.True(Math.Abs(volume - Invariance.Volume(ball)) < 1e-3 * volume, "seed " + seed + ": volume " + volume);
                if (size > 5e-7)       // (below, the first weld gives what it always gave)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                right++;
            }
            Assert.True(right >= leastRight, right + " of 20 right");
        }

        [Fact]
        public void ABallWithCracks_IsTheSameInEveryFrame_AndTwice()
        {
            DMesh3 file = Cracked(Ball(), 1e-6, 1), first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Invariance.Transformed(file, s), before = new DMesh3(a);
                var p = new SolidBooleanPipeline(a, Invariance.Transformed(Far(), s), Ops.Union) { InputRepair = Modes.AutoRepair };
                int triangles = 0;
                for (int run = 0; run < 2; ++run) {
                    Assert.True(p.Compute(), p.Error);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                    Assert.True(run == 0 || triangles == p.Result.TriangleCount);
                    triangles = p.Result.TriangleCount;
                }
                first = first ?? p.Result;
                Assert.Equal(first.TriangleCount, triangles);
                Assert.True(before.IsSameMesh(a, true));
            }
        }

        // a ball whose cracks are wider than every weld, and a whole box beside it: each copy has the box alone. The result decides: refused where the ball is missing, else right and marked
        public static IEnumerable<object[]> Frames() { return Similarity.All().Select(s => new object[] { s.Name }); }

        [Theory]
        [MemberData(nameof(Frames))]
        public void WhereEveryCopyLostTheSolid_TheResultDecides(string frame)
        {
            DMesh3 file = Cracked(Ball(), 1e-3, 1);
            MeshEditor.Append(file, Box(30, 3));
            {
                Similarity s = Similarity.All().Single(x => x.Name == frame);
                Func<DMesh3, DMesh3, Ops, SolidBooleanPipeline> make = (a, b, op) => new SolidBooleanPipeline(Invariance.Transformed(a, s), Invariance.Transformed(b, s), op) { InputRepair = Modes.AutoRepair };
                foreach (SolidBooleanPipeline p in new[] { make(file, Far(), Ops.Union), make(Far(), file, Ops.Union), make(file, Box(30, 1), Ops.Difference), make(Box(0, 5), file, Ops.Intersection), make(Box(0, 5), file, Ops.Difference) }) {
                    Assert.False(p.Compute());
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                    Assert.Contains("another solid than the input", p.Error);
                    Assert.Null(p.Result);
                    Assert.Contains(p.Report.Route, r => r.Name == "Refused" && r.Input == (p.Inputs[0].TriangleCount == file.TriangleCount ? 0 : 1));
                }
                // (the volume that the ball has no part in)
                foreach ((SolidBooleanPipeline p, double volume) in new[] { (make(Far(), file, Ops.Difference), 1.0), (make(file, Box(33, 3), Ops.Intersection), 27), (make(Far(), file, Ops.Intersection), 0) })
                    for (int run = 0; run < 2; ++run) {
                        Assert.True(p.Compute(), s.Name + " " + p.Error);
                        Assert.True(p.Report.RepairVolumeNotConfirmed, s.Name);
                        Assert.Contains(p.Report.Route, r => r.Name == "InputRepair" && r.Change.Contains("another solid than the input"));
                        if (volume > 0)
                            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                        Assert.Equal(volume, Invariance.Volume(p.Result) / Math.Pow(s.Scale, 3), 5);
                    }
            }
        }

        // the marks and reasons of one run do not stay for the next, a cutting surface is no way around the refusal, and MeshRobustRepair is tried where that fails and it is allowed
        [Fact]
        public void WhereEveryCopyLostTheSolid_OtherWays()
        {
            DMesh3 file = Cracked(Ball(), 1e-3, 1);
            MeshEditor.Append(file, Box(30, 3));
            var p = new SolidBooleanPipeline(Far(), file, Ops.Difference) { InputRepair = Modes.AutoRepair };
            Assert.True(p.Compute(), p.Error);
            p.Inputs[1] = Box(100, 0.25);
            Assert.True(p.Compute(), p.Error);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            p = new SolidBooleanPipeline(file, Sheet(30), Ops.Difference) { InputRepair = Modes.AutoRepair, InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } };
            Assert.False(p.Compute());
            p = new SolidBooleanPipeline(file, Far(), Ops.Union) { InputRepair = Modes.AutoRepairThenRobust };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("MeshRobustRepair", p.Report.RepairedInputs.Single().Method);
            double expected = 1 + 216 + Invariance.Volume(Ball());
            Assert.True(Math.Abs(Invariance.Volume(p.Result) - expected) < 0.01 * expected);
        }

        // one ball whose cracks only a wider weld closes, and one that no weld closes: the copy that lost less is used
        [Fact]
        public void OfTheCopiesThatLostAPart_TheBestIsUsed()
        {
            DMesh3 near = Cracked(Ball(), 1e-5, 1), lost = Cracked(Ball(), 1e-3, 2);
            MeshTransforms.Translate(lost, new Vector3d(-40, 0, 0));
            MeshEditor.Append(near, lost);
            MeshEditor.Append(near, Box(30, 3));
            var p = new SolidBooleanPipeline(Box(0, 2), near, Ops.Intersection) { InputRepair = Modes.AutoRepair };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            Assert.Equal(64, Invariance.Volume(p.Result), 4);
        }

        // a wider weld is tried only where it can join something
        [Fact]
        public void AWiderWeld_NeedsBoundaryVerticesThatAreNear()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 open = Ball();
                open.RemoveTriangle(3);
                Assert.False(SolidBooleanPipeline.HasNearBoundary(Invariance.Transformed(Ball(), s), 1e-8, 4e-7));
                Assert.False(SolidBooleanPipeline.HasNearBoundary(Invariance.Transformed(open, s), 1e-8, 4e-7));
                DMesh3 cracked = Invariance.Transformed(Cracked(Ball(), 1e-6, 1), s);        // (3e-8 of the diagonal)
                Assert.True(SolidBooleanPipeline.HasNearBoundary(cracked, 1e-8, 4e-7));
                Assert.False(SolidBooleanPipeline.HasNearBoundary(cracked, 1e-6, 4e-6));
                Assert.True(s.Name != "identity" || SolidBooleanPipeline.HasNearBoundary(cracked, 1e-10, 1e-9) == false);      // (in the others rounding moves some as little as that)
            }
        }

        // the share is one of the whole solid: a few clear points say little where the rest of a large solid is not clear
        [Fact]
        public void TheClearShare_IsOneOfTheWholeSolid()
        {
            Assert.True(new SolidBooleanPipeline.ResultCheck { Solid = 60, ClearWrong = 8 }.ClearlyExceeds(0.01));
            Assert.False(new SolidBooleanPipeline.ResultCheck { Solid = 201, ClearWrong = 4 }.ClearlyExceeds(0.01));
            Assert.True(new SolidBooleanPipeline.ResultCheck { ClearSolid = 60, ClearWrong = 8 }.ClearlyExceeds(0.01));
            Assert.False(new SolidBooleanPipeline.ResultCheck { Solid = 60, ClearSolid = 1000, ClearWrong = 8 }.ClearlyExceeds(0.01));
            Assert.True(new SolidBooleanPipeline.ResultCheck { ClearWrong = 4 }.ClearlyExceeds(0.01));
        }

        // a bowl is unclear near its opening: the samples go on until the clear ones decide. And where they show an error, no lost part is looked for
        [Fact]
        public void TheCheck_GoesOnUntilTheClearPointsDecide()
        {
            DMesh3 bowl = Ball(), nothing = Far();
            foreach (int t in bowl.TriangleIndices().ToList())
                if (bowl.GetTriCentroid(t).z > 4)
                    bowl.RemoveTriangle(t);
            Func<DMesh3, bool, SolidBooleanPipeline.ResultCheck> run = (copy, clear) => SolidBooleanPipeline.ResultCheck.Run(new List<DMesh3> { bowl }, Ops.Union, copy, 0.01, default, false, clear, clear);
            SolidBooleanPipeline.ResultCheck early = run(Ball(), false), late = run(Ball(), true);
            Assert.True(late.ClearSolid > early.ClearSolid, late.ClearSolid + " " + early.ClearSolid);
            Assert.True(run(nothing, false).LostParts > 0);
            Assert.True(run(nothing, true).ClearlyExceeds(0.01));
            Assert.Equal(0, run(nothing, true).LostParts);
        }

        // what the check says: a part that is gone, one that was added, one that ran the other way in the file, and nothing where the file is not clear
        [Fact]
        public void TheCheck_CountsWhatIsClearlyWrong()
        {
            DMesh3 two = Ball(), inside = Ball(), far = Far();
            MeshEditor.Append(two, far);
            Func<DMesh3, DMesh3, SolidBooleanPipeline.ResultCheck> run = (file, copy) => SolidBooleanPipeline.ResultCheck.Run(new List<DMesh3> { file }, Ops.Union, copy, 0.01, default);
            Assert.False(run(two, two).ClearlyExceeds(0.01));
            Assert.Equal(0, run(two, two).ClearWrong);
            SolidBooleanPipeline.ResultCheck gone = run(two, far), added = run(far, two);
            Assert.True(gone.ClearlyExceeds(0.01) && added.ClearlyExceeds(0.01));
            Assert.Equal(0, gone.ClearInsideOut);
            Assert.Equal(1, gone.LostParts);
            inside.ReverseOrientation();
            MeshEditor.Append(inside, far);
            SolidBooleanPipeline.ResultCheck turned = run(inside, far);
            Assert.True(turned.ClearlyExceeds(0.01));
            Assert.Equal(turned.ClearWrong, turned.ClearInsideOut);
            // half a ball without its lid, closed by one that bulges: a guess, but not clearly wrong
            DMesh3 cup = Ball();
            foreach (int t in cup.TriangleIndices().Where(t => cup.GetTriCentroid(t).z > 0).ToArray())
                cup.RemoveTriangle(t);
            DMesh3 lid = Ball();
            foreach (int v in lid.VertexIndices()) {
                Vector3d x = lid.GetVertex(v);
                lid.SetVertex(v, new Vector3d(x.x, x.y, x.z > 0 ? 0.2 * x.z : x.z));
            }
            SolidBooleanPipeline.ResultCheck closed = run(new DMesh3(cup, true), lid);
            Assert.True(closed.Exceeds(0.01));
            Assert.False(closed.ClearlyExceeds(0.01));
        }

        // the wall of a hollow space is known by its triangles, which a wider weld moves farther
        [Fact]
        public void AHollowBallWithCracks_StaysHollow()
        {
            DMesh3 hollow = Ball(), wall = Ball();
            MeshTransforms.Scale(wall, 0.5);
            wall.ReverseOrientation();
            MeshEditor.Append(hollow, wall);
            double volume = Invariance.Volume(hollow);
            int right = 0;
            foreach (double size in new[] { 1e-7, 1e-6, 3e-6, 1e-5, 2e-5, 3e-5 })
                for (int seed = 0; seed < 4; ++seed) {
                    var p = new SolidBooleanPipeline(Cracked(hollow, size, seed), Far(), Ops.Union) { InputRepair = Modes.AutoRepair };
                    if (!p.Compute())
                        continue;
                    Assert.True(Math.Abs(Invariance.Volume(p.Result) - 1 - volume) < 1e-3 * volume, "cracks " + size + ", seed " + seed + ": volume " + Invariance.Volume(p.Result));
                    right++;
                }
            Assert.True(right >= 12, right + " of 24 right");
        }

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, Modes mode = Modes.AutoRepair)
        {
            var p = new SolidBooleanPipeline(a, b, op) { InputRepair = mode };
            p.Compute();
            return p;
        }

        // a small box beside a large ball is less than 1 % of the input, so the copy without it passes: where the operation takes the box alone, the result has nothing of it
        [Fact]
        public void ASmallPartThatTheCopyLost_IsRefusedWhereItIsAllOfTheResult()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 file = Ball();
                MeshEditor.Append(file, Cracked(Box(15, 0.33), 5e-6, 1));
                Func<DMesh3, DMesh3> at = m => Invariance.Transformed(m, s);
                double small = Math.Pow(0.66, 3);
                foreach ((SolidBooleanPipeline p, double volume) in new[] { (Run(at(file), at(Box(15, 0.5)), Ops.Intersection), small), (Run(at(Box(15, 0.5)), at(file), Ops.Difference), 1 - small) }) {
                    if (s.Name.Contains("1e-3, utm")) {       // (so small that far away the rounding of the coordinates closes the cracks)
                        Assert.True(p.Result != null, p.Error);
                        Assert.Equal(volume, Invariance.Volume(p.Result) / Math.Pow(s.Scale, 3), 2);
                        continue;
                    }
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                    Assert.Contains("does not agree with the inputs as given", p.Error);
                    Assert.Null(p.Result);
                }
                // (with the ball it is a small part that is missing: marked. Without it nothing is)
                SolidBooleanPipeline all = Run(at(file), at(Far()), Ops.Union), ball = Run(at(file), at(Box(0, 5)), Ops.Intersection);
                Assert.True(all.Result != null && (s.Name.Contains("1e-3, utm") || all.Report.RepairVolumeNotConfirmed), all.Error);
                Assert.True(ball.Result != null && !ball.Report.RepairVolumeNotConfirmed, ball.Error);
                Assert.Equal(1000, Invariance.Volume(ball.Result) / Math.Pow(s.Scale, 3), 4);
            }
        }

        static DMesh3 BallAt(double x, double radius)
        {
            DMesh3 m = Ball();
            MeshTransforms.Scale(m, radius / 10);
            MeshTransforms.Translate(m, new Vector3d(x, 0, 0));
            return m;
        }

        static DMesh3 Bowl()
        {
            DMesh3 m = Ball();
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).z > 4)
                    m.RemoveTriangle(t);
            return m;
        }

        // nobody knows how a bowl was closed: its copy is not refused, but marked. It is right again where the operation does not come near the opening
        [Fact]
        public void ACopyThatMayDiffer_IsMarkedNotRefused()
        {
            SolidBooleanPipeline p = Run(Bowl(), Far(), Ops.Union);
            Assert.True(p.Result != null, p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            Assert.DoesNotContain(p.Report.Route, r => r.Change.Contains("another solid than the input"));
            DMesh3 tool = Box(0, 2);
            MeshTransforms.Translate(tool, new Vector3d(0, 0, -5));
            p = Run(Bowl(), tool, Ops.Intersection);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.Equal(64, Invariance.Volume(p.Result), 4);
        }

        static DMesh3 Sheet(double z)
        {
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(-20, -20, z), new Vector3d(50, -20, z), new Vector3d(50, 50, z), new Vector3d(-20, 50, z) })
                sheet.AppendVertex(v);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            return sheet;
        }

        // most of what differs is at the opening of the bowl, where nothing is clear. The ball that is missing is clear, but only 1.4 % of the solid: the first samples do not show it
        [Fact]
        public void TheResult_IsSampledUntilTheClearPointsDecide()
        {
            DMesh3 file = Bowl();
            MeshEditor.Append(file, Cracked(BallAt(20, 2.35), 1e-3, 1));
            SolidBooleanPipeline p = Run(file, Far(), Ops.Union);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
            Assert.Contains("does not agree with the inputs as given", p.Error);
        }

        // the six sides of a box, each by itself: the weld joins corners that are up to twice its distance apart
        [Fact]
        public void SidesAsFarApartAsTheWidestWeldJoins_AreClosed()
        {
            DMesh3 box = Box(0, 5), sides = new DMesh3();
            double apart = 1.1e-6 * box.CachedBounds.DiagonalLength;
            foreach (int t in box.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero, n = apart * box.GetTriNormal(t);
                box.GetTriVertices(t, ref a, ref b, ref c);
                sides.AppendTriangle(sides.AppendVertex(a + n), sides.AppendVertex(b + n), sides.AppendVertex(c + n));
            }
            SolidBooleanPipeline p = Run(sides, Far(), Ops.Union);
            Assert.True(p.Result != null, p.Error);
            Assert.Equal(1001, Invariance.Volume(p.Result), 2);
        }

        // a copy that lost a ball and filled what may be a hollow space: the report says both
        [Fact]
        public void ALossyCopy_SaysWhatItFilledToo()
        {
            DMesh3 file = Box(0, 5);
            foreach (Vector3d v in new[] { new Vector3d(-1, -1, -1), new Vector3d(1, 1, -1), new Vector3d(1, -1, 1), new Vector3d(-1, 1, 1) })
                file.AppendVertex(v);
            int k = file.MaxVertexID - 4;
            file.AppendTriangle(k, k + 2, k + 1);
            file.AppendTriangle(k, k + 1, k + 3);
            MeshEditor.Append(file, Cracked(BallAt(40, 10), 1e-3, 1));
            SolidBooleanPipeline p = Run(file, Box(0, 6), Ops.Intersection);
            Assert.True(p.Result != null, p.Error);
            Assert.Contains("another solid than the input", p.Report.Route.Single(r => r.Name == "InputRepair").Change);
            Assert.Equal(1, p.Report.RepairedInputs.Single().UnclearHollowSpaces);
        }

        // MeshRobustRepair makes a new surface: the small ball grows by 9 %. That shows where the operation takes it alone. Refused where a copy of MeshAutoRepair lost it before (that was
        // no result either), marked where there was none
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ARobustCopy_IsMarkedOrRefusedWhereTheResultDiffers(bool skip)
        {
            DMesh3 file = Cracked(Ball(), 7e-3, 1);
            MeshEditor.Append(file, Cracked(BallAt(15, 0.5), 7e-5, 1));
            Func<DMesh3, Ops, SolidBooleanPipeline> run = (tool, op) => {
                var p = new SolidBooleanPipeline(file, tool, op) { InputRepair = Modes.AutoRepairThenRobust, SkipAutoRepairForTests = skip };
                p.Compute();
                return p;
            };
            SolidBooleanPipeline small = run(BoxAt(15, 0.65), Ops.Intersection), all = run(Far(), Ops.Union);
            Assert.Equal("MeshRobustRepair", small.Report.RepairedInputs.Single().Method);
            Assert.Equal(skip ? SolidBooleanPipeline.PipelineStatus.Success : SolidBooleanPipeline.PipelineStatus.OpenInput, small.Status);
            Assert.Equal(skip, small.Report.RepairVolumeNotConfirmed);
            Assert.True(all.Result != null, all.Error);
            Assert.Equal("MeshRobustRepair", all.Report.RepairedInputs.Single().Method);
            Assert.False(all.Report.RepairVolumeNotConfirmed);
            Assert.Equal(skip ? 0 : 1, all.Report.Route.Count(r => r.Change.Contains("done again with MeshRobustRepair")));
        }

        // MeshAutoRepair loses the cracked box, MeshRobustRepair another one. The copy of MeshAutoRepair goes first and is right where the operation takes the other box; the one of
        // MeshRobustRepair alone has nothing there: refused
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ARobustCopyThatLostAPart_IsNeitherFirstNorASuccess(bool skip)
        {
            DMesh3 file = Ball(), box = BoxAt(27, 2.5);
            file.RemoveTriangle(3);
            box.RemoveTriangle(3);
            MeshEditor.Append(file, box);
            MeshEditor.Append(file, Cracked(BoxAt(15, 3), 2.5e-4, 1));
            MeshEditor.Append(file, Cracked(BallAt(35, 0.3), 1e-4, 2));
            var p = new SolidBooleanPipeline(file, BoxAt(27, 4), Ops.Intersection) { InputRepair = Modes.AutoRepairThenRobust, SkipAutoRepairForTests = skip };
            Assert.Equal(!skip, p.Compute());
            Assert.Equal(skip ? "MeshRobustRepair" : "MeshAutoRepair", p.Report.RepairedInputs.Single().Method);
            if (skip) {
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                Assert.Contains("InputRepair closed it on a copy, and the result does not agree", p.Error);
            } else {
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.Equal(125, Invariance.Volume(p.Result), 4);
            }
        }

        static DMesh3 BoxAt(double x, double half)
        {
            DMesh3 m = Box(0, half);
            MeshTransforms.Translate(m, new Vector3d(x, 0, 0));
            return m;
        }

        // a cutting surface: no point is in the solid that it gives, so nothing speaks for the copy. A copy that lost a part is refused, any other is marked
        [Fact]
        public void WithACuttingSurface_AClosedCopyIsMarked_AndALossyOneRefused()
        {
            foreach (Similarity s in Similarity.All()) {
                Func<DMesh3, SolidBooleanPipeline> cut = file => {
                    var p = new SolidBooleanPipeline(Invariance.Transformed(Box(0, 15), s), Invariance.Transformed(file, s), Ops.Difference) { InputRepair = Modes.AutoRepair, InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } };
                    p.Inputs.Add(Invariance.Transformed(Sheet(1.3), s));
                    p.Compute();
                    return p;
                };
                SolidBooleanPipeline bowl = cut(Bowl());
                Assert.True(bowl.Result != null, s.Name + " " + bowl.Error);
                Assert.True(bowl.Report.RepairVolumeNotConfirmed, s.Name);
                DMesh3 lossy = Cracked(Ball(), 1e-3, 1);
                DMesh3 box = Box(0, 1);
                MeshTransforms.Translate(box, new Vector3d(13, 13, 1.3));
                MeshEditor.Append(lossy, box);
                SolidBooleanPipeline lost = cut(lossy);
                Assert.True(lost.Result == null && lost.Error.Contains("another solid than the input"), s.Name + " " + lost.Error);
            }
        }

        // what one run found does not stay for the next: a closed copy after a lossy one is not marked for it
        [Fact]
        public void ALossyCopy_DoesNotMarkTheNextRun()
        {
            DMesh3 lossy = Cracked(Ball(), 1e-3, 1);
            MeshEditor.Append(lossy, Box(30, 3));
            var p = new SolidBooleanPipeline(Far(), lossy, Ops.Difference) { InputRepair = Modes.AutoRepair };
            Assert.True(p.Compute() && p.Report.RepairVolumeNotConfirmed, p.Error);
            p.Inputs[1] = Cracked(Ball(), 1e-7, 1);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("MeshAutoRepair", p.Report.RepairedInputs.Single().Method);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }
    }
}
