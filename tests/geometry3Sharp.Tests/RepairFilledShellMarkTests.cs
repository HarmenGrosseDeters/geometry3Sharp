using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// RepairOnRefusal of an input refused as inside out: the repair takes what has a negative winding number for solid, so a hollow
    /// stored more often than the solid around it is filled. The input does not say what was meant; the result must say so.
    /// </summary>
    public class RepairFilledShellMarkTests
    {
        static DMesh3 Cube(double lo, double hi) =>
            new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(lo, lo, lo), new Vector3d(hi, hi, hi))) }.Generate().MakeDMesh();

        static DMesh3 Inverted(DMesh3 mesh)
        {
            var copy = new DMesh3(mesh);
            copy.ReverseOrientation();
            return copy;
        }

        static DMesh3 Together(IEnumerable<DMesh3> parts)
        {
            var all = new DMesh3(parts.First());
            var editor = new MeshEditor(all);
            foreach (DMesh3 part in parts.Skip(1))
                editor.AppendMesh(part);
            return all;
        }

        /// <summary> the box (0,0,0)-(6,6,6) stored this many times, and in it the hollow (2,2,2)-(4,4,4) stored this many times </summary>
        static DMesh3 Stored(int solid, int hollow) =>
            Together(Enumerable.Range(0, solid).Select(_ => Cube(0, 6)).Concat(Enumerable.Range(0, hollow).Select(_ => Inverted(Cube(2, 4)))));

        static SolidBooleanPipeline Run(DMesh3 mesh, DMesh3 other)
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { mesh, other }, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            return p;
        }

        [Theory]
        [InlineData(2, 3)] [InlineData(2, 5)] [InlineData(3, 4)] [InlineData(3, 6)] [InlineData(4, 5)] [InlineData(4, 7)]
        public void AFilledHollow_IsMarked(int solid, int hollow)
        {
            SolidBooleanPipeline p = Run(Stored(solid, hollow), Cube(8, 9));
            Assert.Equal(217, ResultChecks.Volume(p.Result), 9);
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the copies of the hollow wall lie a little apart, so no single copy is counted as a filled shell; the only counted one is a body
        // stored inside of the solid, which is solid without doubt and says nothing about the hollow
        [Theory]
        [InlineData(2, 3, 1e-6)] [InlineData(2, 3, 1e-5)] [InlineData(2, 3, 1e-3)] [InlineData(3, 4, 1e-6)] [InlineData(3, 4, 1e-3)]
        public void AFilledHollow_OfWallsApart_IsMarked_BesideAShellThatIsSolid(int solid, int hollow, double apart)
        {
            DMesh3 at(DMesh3 mesh, int copy)
            {
                MeshTransforms.Translate(mesh, copy * apart * new Vector3d(1, 0.7, 0.3));
                return mesh;
            }
            DMesh3 file = Together(Enumerable.Range(0, solid).Select(i => at(Cube(0, 6), i))
                .Concat(Enumerable.Range(0, hollow).Select(i => at(Inverted(Cube(2, 4)), i))).Append(Cube(0.5, 1)));
            SolidBooleanPipeline p = Run(file, Cube(8, 9));
            Assert.InRange(ResultChecks.Volume(p.Result), 216.9, 217.3);
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            // (in every frame, and in a run that takes the repair of an earlier one)
            foreach (Similarity frame in Similarity.All()) {
                var cache = new SolidBooleanRepairCache();
                DMesh3 moved = Invariance.Transformed(file, frame), other = Invariance.Transformed(Cube(8, 9), frame);
                for (int run = 0; run < 2; ++run) {
                    var q = new SolidBooleanPipeline(new List<DMesh3> { moved, other }, Ops.Union) { RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
                    Assert.True(q.Compute(), frame.Name + ": " + q.Error);
                    Assert.Equal(run == 1, q.Report.RepairedInputs.Single().Reused);
                    Assert.True(q.Report.RepairVolumeNotConfirmed, frame.Name + " " + run);
                }
            }
        }

        // a body in such a hollow: the winding number is 0 in the body and -1 beside it, so the result is empty where the body is and solid in the rest of the hollow, both wrong.
        // Most of the hollow being empty in the result settles nothing. (Small, so that the check of the result by points does not see it)
        [Theory]
        [InlineData(0.356)] [InlineData(0.345)]
        public void AHollowFilledOnlyBesideABody_IsMarked_BesideAShellThatIsSolid(double half)
        {
            DMesh3 Ball(int copy)
            {
                DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 0.46, EdgeVertices = 5, NoSharedVertices = false }.Generate().MakeDMesh();
                if (ResultChecks.Volume(ball) > 0)
                    ball.ReverseOrientation();
                MeshTransforms.Translate(ball, new Vector3d(3, 3, 3) + copy * 1e-3 * new Vector3d(0.23, 0.63, 0.74));
                return ball;
            }
            DMesh3 body = Moved(Cube(-half, half), 0);
            MeshTransforms.Translate(body, new Vector3d(2.991, 2.886, 2.838));
            DMesh3 file = Together(Enumerable.Range(0, 3).Select(i => Moved(Cube(0, 6), i * 2e-5)).Concat(Enumerable.Range(0, 4).Select(Ball)).Append(body).Append(Cube(0.5, 1)));
            SolidBooleanPipeline p = Run(file, Cube(8, 9));
            Assert.InRange(ResultChecks.Volume(p.Result), 217 - 8.1 * half * half * half, 217 - 7.9 * half * half * half);
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the body nearly fills the hollow, so few of the points in the hollow, or none, lie in the gap that is filled
        [Theory]
        [InlineData(2, 2e-3, 1.2347204315, 1)] [InlineData(2, 9e-5, 1.2347204315, 1)] [InlineData(3, 5e-6, 1.2347204315, 1)] [InlineData(2, 5e-6, 1.25, 1)] [InlineData(2, 9e-5, 1.2347204315, 0.06)]
        [InlineData(2, 9e-5, 1.2347204315, 0.01)]
        public void AHollowNearlyFilledByABody_IsMarked_BesideAShellThatIsSolid(int solid, double apart, double radius, double size)
        {
            var hollow = new Vector3d(1.34049462543, 0.69107662453, -0.78964611273);
            var turn = new Quaterniond(-0.24817409, -0.14327324, -0.57775405, 0.764253);
            DMesh3 At(DMesh3 mesh, int copy, double by = 1) { MeshTransforms.Translate(mesh, by * copy * apart * new Vector3d(1, 0.7, 0.3)); return mesh; }
            DMesh3 Ball(double r, int n, bool inward, Vector3d at)
            {
                DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = size * r, EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
                if (ResultChecks.Volume(ball) > 0 == inward)
                    ball.ReverseOrientation();
                MeshTransforms.Rotate(ball, Vector3d.Zero, turn);
                MeshTransforms.Translate(ball, size * at);
                return ball;
            }
            DMesh3 Settled() { DMesh3 box = Cube(-0.15, 0.15); MeshTransforms.Translate(box, new Vector3d(-5.4, -4.4, -4.4)); return box; }
            DMesh3 Body() => new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(6, 5, 5)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            // (the largest one is finer than the hollow and touches it nearly everywhere: no point drawn in it lies in the gap)
            DMesh3 inner = Ball(radius, radius > 1.24 ? 12 : 8, false, new Vector3d(1.34997774434, 0.69578761958, -0.80246379804));
            DMesh3 file = Together(Enumerable.Range(0, solid).Select(i => At(Body(), i))
                .Concat(Enumerable.Range(0, solid + 1).Select(i => At(Ball(1.2695420067, 5, true, hollow), i, size)))
                .Append(inner)
                .Append(Settled()));
            SolidBooleanPipeline p = Run(file, Cube(8, 9));
            double body = ResultChecks.Volume(inner);      // (empty in the result, and the gap around it solid. The boxes a little apart add a rim of about 220 times their distance)
            Assert.InRange(ResultChecks.Volume(p.Result), 1201 - 1.1 * body, 1201 + 300 * (solid - 1) * apart - 0.9 * body);
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            // (a hollow space of a hundred-millionth of the body is too small to matter: real files have such specks, web pair 835)
            Assert.Equal(size > 0.03, p.Report.RepairVolumeNotConfirmed);
        }

        // a small inside-out box that lies in a large hollow space and sticks into its wall: a widening of the hollow, or a body stored inside out? The more of it is in the wall, the more of
        // its sides have the other sign beside them (0.1: between a quarter and half of its area)
        [Theory]
        [InlineData(0.1)] [InlineData(0.2)] [InlineData(0.3)]
        public void ASmallInsideOutBox_InTheWallOfALargeHollow_IsMarked(double share)
        {
            DMesh3 Fine(Vector3d lo, Vector3d hi, int n)
            {
                DMesh3 box = new GridBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(lo, hi)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
                if (ResultChecks.Volume(box) > 0)
                    box.ReverseOrientation();
                return box;
            }
            DMesh3 file = Together(new[] { Cube(0, 6), Fine(new Vector3d(1, 1, 1), new Vector3d(5, 5, 5), 33),
                Fine(new Vector3d(4.5 + 0.5 * share, 2.75, 2.75), new Vector3d(5 + 0.5 * share, 3.25, 3.25), 3), Cube(0.3, 0.7) });
            SolidBooleanPipeline p = Run(file, Cube(8, 9));
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a body in a hollow space, and a tiny box beside it that is inside out: a few triangles of the other sign near a wall make no hollow space of the body (web pairs 752, 777, 835 and 838)
        [Fact]
        public void ABodyBesideATinyInsideOutBox_IsNotMarked()
        {
            DMesh3 file = Together(new[] { Cube(0, 6), Inverted(Cube(1, 5)), Cube(2, 4), Inverted(Cube(1.9, 1.99)), Moved(Cube(0, 6), 20), Moved(Cube(2, 4), 20) });
            SolidBooleanPipeline p = Run(file, Cube(8, 9));
            Assert.True(p.Report.RepairedInputs.Single().UnclearShellsFilled > 0);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // with the default such a result is refused: the refusal says why
        [Fact]
        public void AFilledHollow_IsRefusedByDefault_AndNamed()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Stored(2, 3), Cube(8, 9) }, Ops.Union);
            Assert.False(p.Compute());
            Assert.True(p.Report.RepairResultRefused);
            Assert.Equal(217, ResultChecks.Volume(p.Report.UnconfirmedResult), 9);
            Assert.Contains("may be a hollow space", p.Report.Route.Last(r => r.Name == "RepairOnRefusal").Change);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AFilledHollow_IsMarked_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            SolidBooleanPipeline p = Run(Invariance.Transformed(Stored(2, 3), s), Invariance.Transformed(Cube(8, 9), s));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the run stops at the first input that it refuses, so the inside-out one may not be the reason of the refusal: another input has
        // a hole (behind or before it in the list) or a flipped triangle, or the hole is in the same mesh
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)]
        public void AFilledHollow_IsMarked_AlsoWhereAnotherDefectIsRefusedFirst(int scene)
        {
            DMesh3 open = Cube(8, 9), flipped = Cube(8, 9), far = Cube(12, 13);
            open.RemoveTriangle(open.TriangleIndices().First());
            flipped.ReverseTriOrientation(0);
            DMesh3 hollow = Stored(2, 3);
            var inputs = scene == 0 ? new List<DMesh3> { hollow, open } : scene == 1 ? new List<DMesh3> { open, hollow }
                : scene == 2 ? new List<DMesh3> { hollow, flipped } : new List<DMesh3> { Together(new[] { hollow, new DMesh3(open, true) }), far };
            var first = new SolidBooleanPipeline(inputs, Ops.Union) { RepairOnRefusal = false };
            Assert.False(first.Compute());
            Assert.NotEqual(SolidBooleanPipeline.PipelineStatus.InsideOutInput, first.Status);
            var p = new SolidBooleanPipeline(inputs, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        static DMesh3 Moved(DMesh3 mesh, double d, double across = 0) { MeshTransforms.Translate(mesh, d, across, 0.6 * across); return mesh; }
        // a box with two inside-out boxes in it that overlap: the winding number is -1 where they do, and no turning helps
        static DMesh3 Negative(double x) => Together(new[] { Moved(Cube(0, 2), x), Moved(Inverted(Cube(0.5, 1)), x), Moved(Inverted(Cube(0.7, 1.3)), x) });

        /// <summary> a body in a body that runs the same way is solid, also in a file that is inside out elsewhere: the winding number is 2 in it and 1 around it (web pairs 838 and 869) </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ABodyInABody_IsSolid_AlsoWhereTheFileIsInsideOutElsewhere(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 open = Moved(Cube(0, 1), 30);        // (what the run refuses)
            open.RemoveTriangle(open.TriangleIndices().First());
            var p = new SolidBooleanPipeline(new List<DMesh3> { Invariance.Transformed(Together(new[] { Cube(0, 6), Cube(2, 4), Negative(20), open }), s), Invariance.Transformed(Cube(8, 9), s) }, Ops.Union);
            Assert.True(p.Compute(), p.Status + ": " + p.Error + string.Join("|", p.Report.Route.Select(r => r.Name + ": " + r.Change)));
            Assert.True(p.Report.RepairedInputs.Exists(r => r.UnclearShellsFilled > 0), string.Join("|", p.Report.Route.Select(r => r.Name + ": " + r.Change)));
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        /// <summary> any number of copies of the solid and of the shell in it, in both directions, exactly the same or a little apart: a shell with the other sign than around it is marked where it is filled </summary>
        [Theory]
        [InlineData(0.0)] [InlineData(1e-4)] [InlineData(0.03)]
        public void AShellWithTheOtherSign_IsAlwaysMarked(double apart)
        {
            int asked = 0, settled = 0;
            IEnumerable<DMesh3> Copies(int n, double lo, double hi) => Enumerable.Range(0, Math.Abs(n)).Select(i => Moved(n > 0 ? Cube(lo, hi) : Inverted(Cube(lo, hi)), i * apart, 0.7 * i * apart));
            for (int solid = -3; solid <= 3; ++solid)
                for (int shell = -5; shell <= 5; ++shell) {
                    if (solid == 0 || shell == 0 || solid + shell == 0)
                        continue;
                    var p = new SolidBooleanPipeline(new List<DMesh3> { Together(Copies(solid, 0, 6).Concat(Copies(shell, 2, 4)).Concat(new[] { Negative(20) })), Cube(8, 9) }, Ops.Union) { RepairOnRefusalRefuseNotConfirmed = false };
                    if (!p.Compute() || !p.Report.RepairedInputs.Exists(r => r.UnclearShellsFilled > 0))
                        continue;
                    ++asked;
                    Assert.True(solid * (solid + shell) > 0 || p.Report.RepairVolumeNotConfirmed, solid + " copies of the solid, " + shell + " of the shell: filled without a mark");
                    if (!p.Report.RepairVolumeNotConfirmed) ++settled;
                }
            Assert.True(asked > 10 && settled > 3, asked + " asked, " + settled + " settled");
        }

        // a shell filled in an input without a negative winding number, here one with a hole, is only reported, as before
        [Fact]
        public void AShellFilledInAnOpenInput_IsNotMarkedForIt()
        {
            DMesh3 outer = Cube(0, 6);
            outer.RemoveTriangle(outer.TriangleIndices().First());
            SolidBooleanPipeline p = Run(Together(new[] { outer, Cube(2, 4) }), Cube(8, 9));
            Assert.Equal(1, p.Report.RepairedInputs.Single().UnclearShellsFilled);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // a solid stored several times inside out has no hollow, and an inside-out body with a hollow stored more often has a filled one
        [Fact]
        public void AnInsideOutFile_IsMarkedOnlyForAHollow()
        {
            for (int copies = 1; copies <= 4; ++copies) {
                SolidBooleanPipeline p = Run(Together(Enumerable.Range(0, copies).Select(_ => Inverted(Cube(0, 6)))), Cube(8, 9));
                Assert.Equal(217, ResultChecks.Volume(p.Result), 9);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
            }
            Assert.True(Run(Inverted(Stored(2, 3)), Cube(8, 9)).Report.RepairVolumeNotConfirmed);
        }

        // no shell filled: a hollow that the repair keeps, and a hollow body that is inside out as a whole
        [Fact]
        public void AKeptHollow_IsNotMarkedForIt()
        {
            SolidBooleanPipeline whole = Run(Inverted(Together(new[] { Cube(0, 6), Inverted(Cube(2, 4)) })), Cube(8, 9));
            Assert.Equal(209, ResultChecks.Volume(whole.Result), 9);
            Assert.Equal(0, whole.Report.RepairedInputs.Single().UnclearShellsFilled);
            Assert.False(whole.Report.RepairVolumeNotConfirmed);
        }
    }
}
