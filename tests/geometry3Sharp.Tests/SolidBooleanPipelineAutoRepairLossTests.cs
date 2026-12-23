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

        // the marks and reasons of one run do not stay for the next, a cutting surface is no way around the refusal, and MeshRobustRepair goes first where it is allowed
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
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(-20, -20, 30), new Vector3d(50, -20, 30), new Vector3d(50, 50, 30), new Vector3d(-20, 50, 30) })
                sheet.AppendVertex(v);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            p = new SolidBooleanPipeline(file, sheet, Ops.Difference) { InputRepair = Modes.AutoRepair, InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } };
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
    }
}
