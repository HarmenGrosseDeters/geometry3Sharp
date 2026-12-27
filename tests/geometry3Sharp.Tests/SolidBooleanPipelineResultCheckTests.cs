using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Check = gs.SolidBooleanPipeline.ResultCheck;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary> SolidBooleanPipeline.ResultCheck (#1786): the result of RepairOnRefusal against the inputs as given, and the mark that it decides </summary>
    public class SolidBooleanPipelineResultCheckTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Reversed(DMesh3 m) { m.ReverseOrientation(); return m; }
        static DMesh3 WithoutTriangle(DMesh3 m) { m.RemoveTriangle(0); return m; }
        static DMesh3 WithAFlip(DMesh3 m) { m.ReverseTriOrientation(0); return m; }

        // the workpiece [0, 4]^3 and the tool [1, 3] x [1, 3] x [2, 6]: union 72, intersection 8, difference 56
        static DMesh3 Workpiece() => Box(0, 0, 0, 4, 4, 4);
        static DMesh3 Tool() => Box(1, 1, 2, 3, 3, 6);

        static DMesh3 Exact(DMesh3 a, DMesh3 b, Ops op)
        {
            var e = new ExactMeshBoolean(a, b, op);
            Assert.True(e.Compute());
            return e.Result;
        }

        static Check Run(DMesh3 a, DMesh3 b, Ops op, DMesh3 result, bool serial = false, double max = 0.01)
            => Check.Run(new List<DMesh3> { a, b }, op, result, max, CancellationToken.None, serial);

        // the right result, also of inputs with a hole, a flip or the wrong side out: no point differs
        [Theory]
        [InlineData(Ops.Union)] [InlineData(Ops.Intersection)] [InlineData(Ops.Difference)]
        public void ARightResult_HasNoError(Ops op)
        {
            DMesh3 right = Exact(Workpiece(), Tool(), op);
            foreach (DMesh3 a in new[] { Workpiece(), WithAFlip(Workpiece()), Reversed(Workpiece()) })
                foreach (DMesh3 b in new[] { Tool(), WithAFlip(Tool()), Reversed(Tool()) }) {
                    Check c = Run(a, b, op, right);
                    Assert.Equal(0, c.Wrong);
                    Assert.Equal(0.0, c.Share);
                    Assert.True(c.Solid > 1000, c.Solid.ToString());
                    Assert.False(c.Exceeds(0.01));
                    Assert.False(c.Exceeds(0));
                }
        }

        // known errors: the share is that of the solid that the operation should give, not of the inputs
        [Theory]
        [InlineData(Ops.Union, 5.5, 2.0 / 72)] [InlineData(Ops.Difference, 5.5, 0.0)] [InlineData(Ops.Intersection, 5.5, 0.0)]
        [InlineData(Ops.Union, 6.5, 2.0 / 72)] [InlineData(Ops.Union, 5.75, 1.0 / 72)]
        public void AToolThatTheRepairChanged_GivesTheKnownError(Ops op, double top, double share)
        {
            Check c = Run(Workpiece(), Tool(), op, Exact(Workpiece(), Box(1, 1, 2, 3, 3, top), op));
            Assert.InRange(c.Share, share * 0.8, share * 1.2);
            Assert.Equal(share > 0.01, c.Exceeds(0.01));
            Assert.False(c.Exceeds(0.05));
        }

        // a loss of 0.4 % of an input that is half of the Intersection
        [Fact]
        public void ASmallLoss_IsLargeForASmallResult()
        {
            DMesh3 tool = Box(0, 0, 0, 1, 1, 0.5);
            DMesh3 lost = Exact(Workpiece(), Box(-1, -1, -1, 0.5, 1, 0.5), Ops.Difference);     // 64 - 0.25
            Check inter = Run(Workpiece(), tool, Ops.Intersection, Exact(lost, tool, Ops.Intersection));
            Assert.InRange(inter.Share, 0.45, 0.55);
            Assert.True(inter.Exceeds(0.01));
            Check union = Run(Workpiece(), Box(5, 0, 0, 6, 1, 1), Ops.Union, Exact(lost, Box(5, 0, 0, 6, 1, 1), Ops.Union));
            Assert.InRange(union.Share, 0.002, 0.006);
            Assert.False(union.Exceeds(0.01));
        }

        // a tool of 1e-6 of the workpiece: the points are drawn where both inputs are, so a small Intersection gets as many as a large one
        [Fact]
        public void ASmallIntersection_GetsEnoughPoints()
        {
            DMesh3 big = Box(0, 0, 0, 100, 100, 100), tool = Box(50, 50, 50, 51, 51, 51);
            Check c = Run(big, tool, Ops.Intersection, Box(50, 50, 50, 51, 51, 50.95));
            Assert.True(c.Solid > 1000, c.Solid.ToString());
            Assert.InRange(c.Share, 0.035, 0.065);
        }

        [Theory]
        [InlineData(Ops.Union, true)] [InlineData(Ops.Intersection, true)] [InlineData(Ops.Difference, true)]
        [InlineData(Ops.Union, false)] [InlineData(Ops.Intersection, false)] [InlineData(Ops.Difference, false)]
        public void AnEmptyResult_IsRightOnlyWhereTheOperationGivesNothing(Ops op, bool apart)
        {
            DMesh3 tool = apart ? Box(10, 0, 0, 11, 1, 1) : Tool();
            Check c = Run(Workpiece(), tool, op, new DMesh3());
            bool right = op == Ops.Intersection && apart;
            Assert.Equal(right ? 0.0 : 1.0, c.Share);
            Assert.Equal(!right, c.Exceeds(0.01));
            // a solid where nothing should be
            if (right) {
                c = Run(Workpiece(), tool, op, Box(2, 2, 2, 3, 3, 3));
                Assert.Equal(0, c.Solid);
                Assert.Equal(1.0, c.Share);
                Assert.True(c.Exceeds(0.5));
            }
            c = Run(Tool(), Workpiece(), Ops.Difference, new DMesh3());         // (4 x 2 x 2 above the workpiece)
            Assert.Equal(1.0, c.Share);
        }

        // no point in the solid that should be there: not measured, and not "no error"
        [Fact]
        public void ASolidTooThinForTheSamples_IsNotMeasured()
        {
            DMesh3 bar = Box(0, 0, 0, 4, .002, .002), quarter = Box(0, 0, 0, 1, .002, .002);
            foreach (DMesh3 m in new[] { bar, quarter })
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, -2, 1).Normalized, 50));
            Check c = Run(bar, Box(10, 0, 0, 11, 1, 1), Ops.Difference, quarter);
            Assert.Equal((0, 0), (c.Solid, c.Wrong));
            Assert.True(double.IsNaN(c.Share));
            Assert.False(c.Exceeds(0.01));
        }

        // nothing measured in the pipeline: the volume of the repair decides. The tool is a smaller sphere along the diagonal, 1e-9 beside the corner of the first: the Intersection is empty,
        // and no point and no cell of the check can tell. A little farther away the cells show that it is empty, whatever the repair did
        [Theory]
        [InlineData(true, 1e-9)] [InlineData(false, 1e-9)] [InlineData(true, .02)] [InlineData(false, .02)]
        public void Pipeline_NothingMeasured_TheVolumeOfTheRepairDecides(bool right, double gap)
        {
            DMesh3 tool = Sphere(10, 0);
            int tools = tool.TriangleCount;
            MeshTransforms.Scale(tool, 2 / 3.0);
            MeshTransforms.Translate(tool, (.5 / Math.Sqrt(3) + gap) * new Vector3d(1, 1, 1));
            var p = new SolidBooleanPipeline(WithAFlip(Sphere(8, 0)), tool, Ops.Intersection) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false,
                RobustRepairSetupForTests = r => { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; if (r.Mesh.TriangleCount != tools) r.RepairF = m => right ? Sphere(8, 0) : Box(-.1, -.1, -.1, .1, .1, .1); } };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(0, p.Result.TriangleCount);
            Assert.Equal(gap < .01 ? double.NaN : 0, p.Report.RepairResultError);
            Assert.Equal(!right && gap < .01, p.Report.RepairVolumeNotConfirmed);
        }

        // the triangles of a file without shared vertices (jitter: and with corners that do not match)
        static DMesh3 Soup(DMesh3 m, double jitter = 0)
        {
            var soup = new DMesh3();
            var rnd = new Random(3);
            Func<int, int> add = v => soup.AppendVertex(m.GetVertex(v) + jitter * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()));
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                soup.AppendTriangle(add(v.a), add(v.b), add(v.c));
            }
            return soup;
        }

        static DMesh3 Sphere(int n, double x)
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube { Radius = .3, EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(s) < 0)
                s.ReverseOrientation();
            MeshTransforms.Translate(s, new Vector3d(x, 0, 0));
            return s;
        }

        // the inside of a part gets its points however the file stores the triangles
        [Theory]
        [InlineData(8, "soup")] [InlineData(32, "soup")] [InlineData(8, "cracks")] [InlineData(32, "cracks")] [InlineData(32, "welded")]
        public void ALostPart_IsSeen_AlsoInASoup(int n, string kind)
        {
            DMesh3 body = Box(-.5, -.5, -.5, .5, .5, .5), full = Join(body, Sphere(n, 2)), tool = Box(-.2, -.2, .5, .2, .2, 1.5);
            double lost = Invariance.Volume(Sphere(n, 2)), share = lost / (1 + lost + .16);
            DMesh3 a = kind == "welded" ? full : Soup(full, kind == "soup" ? 0 : 1e-9);
            Check c = Run(a, tool, Ops.Union, Exact(body, tool, Ops.Union), max: 0);     // (max 0: all samples)
            Assert.InRange(c.Share, share * 0.8, share * 1.2);
            if (kind == "soup") {
                Check w = Run(full, tool, Ops.Union, Exact(body, tool, Ops.Union), max: 0);
                Assert.Equal((w.Solid, w.Wrong), (c.Solid, c.Wrong));
            }
            Assert.True(Run(a, tool, Ops.Union, Exact(body, tool, Ops.Union)).Exceeds(0.01));
        }

        // parts that are open by themselves share a box only where they meet: two of them far apart get their points each
        [Fact]
        public void ALostPart_IsSeen_WhereOpenPartsAreFarApart()
        {
            DMesh3 body = Box(-.5, -.5, -.5, .5, .5, .5), far = Sphere(8, 0), tool = Box(-.2, -.2, .5, .2, .2, 1.5);
            double lost = Invariance.Volume(far), share = lost / (1 + lost + .16);
            MeshTransforms.Translate(far, new Vector3d(1000, 1000, 1000));
            Assert.InRange(Run(Soup(Join(body, far), 1e-9), tool, Ops.Union, Exact(body, tool, Ops.Union), max: 0).Share, share * 0.8, share * 1.2);
        }

        // loose triangles between two solids far apart, below and above any number of them, take no points from the solids
        [Theory]
        [InlineData(100)] [InlineData(4000)]
        public void ALostPart_IsSeen_BetweenManyLooseTriangles(int loose)
        {
            DMesh3 big = Sphere(12, 0), small = Sphere(12, 0);
            MeshTransforms.Scale(big, 5.0 / 3);
            MeshTransforms.Scale(small, 2.5 / 3);
            MeshTransforms.Translate(small, new Vector3d(30, 30, 30));
            double share = Invariance.Volume(small) / (Invariance.Volume(small) + Invariance.Volume(big));
            DMesh3 m = WithoutTriangle(Join(big, small));
            var rnd = new Random(5);
            for (int i = 0; i < loose; ++i) {
                var p = new Vector3d(30 * rnd.NextDouble(), 30 * rnd.NextDouble(), 30 * rnd.NextDouble());
                m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(p + new Vector3d(.01, 0, 0)), m.AppendVertex(p + new Vector3d(0, .01, .01)));
            }
            DMesh3 far = Box(100, 0, 0, 101, 1, 1);
            Check c = Run(m, far, Ops.Difference, big);
            Assert.InRange(c.Share, 0.8 * share, 1.2 * share);
            var p1 = new SolidBooleanPipeline(m, far, Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false,
                RobustRepairSetupForTests = r => { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; if (r.Mesh.TriangleCount > 12) r.RepairF = x => new DMesh3(big); } };
            Assert.True(p1.Compute(), p1.Error);
            Assert.True(p1.Report.RepairVolumeNotConfirmed);
        }

        // a cube whose six faces (two triangles each) are pulled out and do not touch, and a plate that has only its top and bottom: solids by their winding number
        [Theory]
        [InlineData(0.4, 0.02, true)] [InlineData(0.4, 0.05, true)] [InlineData(0.1, 0, false)]
        public void ALostPart_IsSeen_WhoseFacesDoNotTouch(double height, double gap, bool rim)
        {
            DMesh3 big = Sphere(12, 0), part = Box(1, -.2, -height / 2, 1.4, .2, height / 2), faces = new DMesh3();
            MeshTransforms.Scale(big, 5.0 / 3);
            foreach (int t in part.TriangleIndices()) {
                Vector3d n = part.GetTriNormal(t);
                if (!rim && Math.Abs(n.z) < 0.5)
                    continue;
                Index3i v = part.GetTriangle(t);
                faces.AppendTriangle(faces.AppendVertex(part.GetVertex(v.a) + gap * n), faces.AppendVertex(part.GetVertex(v.b) + gap * n), faces.AppendVertex(part.GetVertex(v.c) + gap * n));
            }
            Check c = Run(Join(big, faces), Box(100, 0, 0, 101, 1, 1), Ops.Difference, big);
            double share = 0.16 * height / (0.16 * height + Invariance.Volume(big));
            Assert.InRange(c.Share, 0.5 * share, 2 * share);
            Assert.True(c.Exceeds(0.01));
        }

        [Fact]
        public void Decides_NeedsAnErrorOrEnoughPoints()
        {
            Assert.False(new Check { Solid = 0 }.Decides(0.01));
            Assert.False(new Check { Solid = 800 }.Decides(0.01));       // (3 sigma: 9 / 809)
            Assert.True(new Check { Solid = 1000 }.Decides(0.01));
            Assert.True(new Check { Solid = 10, Wrong = 1 }.Decides(0.01));
            Assert.True(new Check { NothingByBoxes = true }.Decides(0.01));
        }

        // fewer than four triangles that belong together enclose nothing: no box, closed (a triangle and its back) or open
        [Fact]
        public void AddBoxes_NoBoxForLooseTriangles()
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1);
            for (int i = 1; i <= 6; ++i) {
                int a = m.AppendVertex(new Vector3d(10 * i, 0, 0)), b = m.AppendVertex(new Vector3d(10 * i + 1, 0, 0)), c = m.AppendVertex(new Vector3d(10 * i, 1, 0));
                m.AppendTriangle(a, b, c);
                if (i > 3)
                    m.AppendTriangle(m.AppendVertex(m.GetVertex(b)), m.AppendVertex(m.GetVertex(a)), m.AppendVertex(m.GetVertex(c)));
            }
            var boxes = new List<AxisAlignedBox3d>();
            Check.AddBoxes(m, boxes);
            Assert.InRange(Assert.Single(boxes).Max.x, 1, 1.1);
        }

        // six loose faces find each other and get the tight box of all; two open boxes with the same gap stay apart
        [Fact]
        public void AddBoxes_LooseFacesReachFarther_AndAreSampledInTheirOwnBox()
        {
            DMesh3 box = Box(0, 0, 0, 1, 1, 1), faces = new DMesh3();
            foreach (int t in box.TriangleIndices()) {
                Vector3d n = 0.1 * box.GetTriNormal(t);
                Index3i v = box.GetTriangle(t);
                faces.AppendTriangle(faces.AppendVertex(box.GetVertex(v.a) + n), faces.AppendVertex(box.GetVertex(v.b) + n), faces.AppendVertex(box.GetVertex(v.c) + n));
            }
            var boxes = new List<AxisAlignedBox3d>();
            Check.AddBoxes(faces, boxes);
            Assert.InRange(Assert.Single(boxes).Max.x, 1.1, 1.12);
            boxes.Clear();
            Check.AddBoxes(Join(WithoutTriangle(Box(0, 0, 0, 1, 1, 1)), WithoutTriangle(Box(1.2, 0, 0, 2.2, 1, 1))), boxes);
            Assert.Equal(2, boxes.Count);
        }

        // boxes that meet, also through a group that has grown, in any order; what is left at the limit is one group
        [Fact]
        public void Merged_JoinsTheBoxesThatMeet()
        {
            Func<double, double, double, double, Check.Group> box = (x0, x1, y0, y1) => new Check.Group { Box = new AxisAlignedBox3d(x0, y0, 0, x1, y1, 1), Reach = new AxisAlignedBox3d(x0, y0, 0, x1, y1, 1), Triangles = 1 };
            // the last one joins the first two, and the box of the three meets the fourth
            var boxes = new List<Check.Group> { box(0, 10, 0, 1), box(1, 10, 4, 5), box(2, 3, .5, 4.5), box(0, .5, 2, 3), box(20, 21, 0, 1), box(20.5, 22, 0, 1), box(40, 41, 0, 1) };
            foreach (bool reverse in new[] { false, true }) {
                if (reverse)
                    boxes.Reverse();
                Assert.Equal(new[] { 1, 2, 4 }, Check.Merged(boxes, 1000).Select(g => g.Triangles).OrderBy(n => n));
                Check.Group all = Assert.Single(Check.Merged(boxes, 0));
                Assert.Equal((7, 0.0, 41.0), (all.Triangles, all.Box.Min.x, all.Box.Max.x));
            }
            Assert.All(boxes, g => Assert.Equal(1, g.Triangles));
            // Reach decides who meets, Box what is sampled
            Check.Group p = box(0, 1, 0, 1), q = box(3, 4, 0, 1);
            Assert.Equal(2, Check.Merged(new List<Check.Group> { p, q }, 1000).Count);
            p.Reach.Expand(1.2);
            q.Reach.Expand(1.2);
            Check.Group both = Assert.Single(Check.Merged(new List<Check.Group> { q, p }, 1000));
            Assert.Equal((0.0, 4.0, -1.2, 5.2), (both.Box.Min.x, both.Box.Max.x, both.Reach.Min.x, both.Reach.Max.x));
        }

        // a first round without a point in the solid is not the end: the later rounds find some
        [Fact]
        public void AThinSolid_GetsMoreRounds()
        {
            DMesh3 bar = Box(0, 0, 0, 4, .02, .02), quarter = Box(0, 0, 0, 1, .02, .02);
            foreach (DMesh3 m in new[] { bar, quarter })
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, -2, 1).Normalized, 50));
            Check c = Run(bar, Box(10, 0, 0, 11, 1, 1), Ops.Difference, quarter);
            Assert.True(c.Wrong > 0, c.Solid + " " + c.Wrong);
            Assert.True(c.Exceeds(0.01));
        }

        [Fact]
        public void PartsOf_AreTakenByPosition_OrientedAndMeasuredFromTheirCentre()
        {
            DMesh3 box = Box(1000, 0, 0, 1001, 1, 1), hole = Box(2000, 0, 0, 2001, 1, 1);
            for (int t = 0; t < 5; ++t)
                box.ReverseTriOrientation(t);
            hole.RemoveTriangle(0);
            var parts = Check.PartsOf(Soup(Join(box, hole)));
            Assert.Equal(new[] { 12, 11 }, parts.Select(p => p.triangles));
            Assert.Equal(1.0, parts[0].volume, 9);
            Assert.Equal(11 / 12.0, parts[1].volume, 9);
            Assert.Equal(1000.0, parts[0].box.Min.x);
            Assert.Equal(2001.0, parts[1].box.Max.x);
        }

        [Fact]
        public void Pipeline_ASoupThatLosesAPart_IsMarked()
        {
            DMesh3 body = Box(-.5, -.5, -.5, .5, .5, .5), full = Join(body, Sphere(32, 2));
            full.RemoveTriangle(0);
            var p = new SolidBooleanPipeline(Soup(full), Box(-.2, -.2, .5, .2, .2, 1.5), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false,
                RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount > 12) { r.RepairF = m => new DMesh3(body); r.MinVolumeIoU = 0; r.PassThroughCleanParts = false; } } };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            Assert.InRange(p.Report.RepairResultError, 0.05, 0.12);
        }

        // several tools: Intersection is in all, Difference in none, Union in any
        [Theory]
        [InlineData(Ops.Union, 66.0)] [InlineData(Ops.Intersection, 2.0)] [InlineData(Ops.Difference, 58.0)]
        public void ThreeInputs(Ops op, double volume)
        {
            // [0, 4]^3 with [1, 2] x [1, 3] x [2, 4] and [1, 3] x [1, 2] x [2, 5]: the tools have 4 each inside and 2 in common, the last one 2 above
            var given = new List<DMesh3> { Workpiece(), Box(1, 1, 2, 2, 3, 4), Box(1, 1, 2, 3, 2, 5) };
            DMesh3 right = op == Ops.Union ? Exact(given[0], given[2], op) : op == Ops.Intersection ? Box(1, 1, 2, 2, 2, 4) : Exact(Exact(given[0], given[1], op), given[2], op);
            Assert.Equal(volume, MeshMeasurements.VolumeArea(right, right.TriangleIndices(), right.GetVertex).x, 9);
            Assert.Equal(0, Check.Run(given, op, right, 0.01, CancellationToken.None).Wrong);
            DMesh3 two = op == Ops.Union ? given[0] : Exact(given[0], given[1], op);          // (the last tool forgotten)
            Assert.True(Check.Run(given, op, two, 0.01, CancellationToken.None).Exceeds(0.01));
        }

        // parts of one file with their own orientation: the file as given has the solid of each, also where one part has a flip and is oriented alone
        [Fact]
        public void Parts_WithDifferentOrientation_AreAllSolid()
        {
            DMesh3 file = Join(Workpiece(), Reversed(Box(10, 0, 0, 14, 4, 4)), WithAFlip(Box(20, 0, 0, 24, 4, 4)), Reversed(WithAFlip(Box(30, 0, 0, 34, 4, 4))));
            DMesh3 tool = Box(-1, -1, 3, 40, 5, 5);
            DMesh3 right = Exact(Join(Workpiece(), Box(10, 0, 0, 14, 4, 4), Box(20, 0, 0, 24, 4, 4), Box(30, 0, 0, 34, 4, 4)), tool, Ops.Difference);
            Assert.Equal(0, Run(file, tool, Ops.Difference, right).Wrong);
            foreach (int lost in new[] { 0, 1, 2, 3 }) {
                DMesh3 without = Join(Enumerable.Range(0, 4).Where(i => i != lost).Select(i => Box(10 * i, 0, 0, 10 * i + 4, 4, 4)).ToArray());
                Assert.InRange(Run(file, tool, Ops.Difference, Exact(without, tool, Ops.Difference)).Share, 0.22, 0.28);
            }
        }

        // a cavity is the other orientation inside a part. It stays one when another part of the file needs to be oriented, and it is one as triangle soup too
        [Fact]
        public void ACavity_StaysACavity()
        {
            DMesh3 hollow = Join(Workpiece(), Reversed(Box(1, 1, 1, 3, 3, 3))), far = Box(10, 0, 0, 11, 1, 1);
            foreach (DMesh3 file in new[] { hollow, Join(hollow, WithAFlip(Box(20, 0, 0, 21, 1, 1))) }) {
                var soup = new DMesh3();
                foreach (int t in file.TriangleIndices()) {
                    Index3i f = file.GetTriangle(t);
                    soup.AppendTriangle(soup.AppendVertex(file.GetVertex(f.a)), soup.AppendVertex(file.GetVertex(f.b)), soup.AppendVertex(file.GetVertex(f.c)));
                }
                bool second = file.TriangleCount > hollow.TriangleCount;
                DMesh3 right = second ? Join(hollow, Box(20, 0, 0, 21, 1, 1), far) : Join(hollow, far), filled = second ? Join(Workpiece(), Box(20, 0, 0, 21, 1, 1), far) : Join(Workpiece(), far);
                foreach (DMesh3 m in new[] { file, soup }) {
                    Assert.Equal(0, Run(m, far, Ops.Union, right).Wrong);
                    Assert.InRange(Run(m, far, Ops.Union, filled).Share, 0.12, 0.17);       // 8 of 57 or 58
                }
            }
        }

        // an open patch, half of it turned: the file's own winding number is near 0 in the middle, where the reading (and a repair) sees a solid. A closed patch is solid in any case, and a few
        // turned triangles take nothing from the middle. At 1 %: the share by the file's own word is seen from the points where all winding numbers are clear
        [Theory]
        [InlineData(true, 0.0, true)] [InlineData(true, 0.25, false)] [InlineData(true, -0.1, true)] [InlineData(false, 0.0, false)]
        public void AnOpenPatchThatContradictsItself_IsComparedAsGivenToo(bool open, double above, bool seen)
        {
            DMesh3 ball = Sphere(4, 0), given = new DMesh3(ball), far = Box(20, 0, 0, 21, 1, 1);
            foreach (int t in ball.TriangleIndices())
                if (ball.GetTriCentroid(t).z > above)
                    given.ReverseTriOrientation(t);
            if (open)
                given.RemoveTriangle(ball.TriangleIndices().OrderBy(t => ball.GetTriCentroid(t).z).First());
            Check.Reading(given, out DMesh3 file);
            Assert.Equal(open, MeshRepairMetrics.InconsistentlyOrientedEdges(file) > 0);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 g = Invariance.Transformed(given, s), b = Invariance.Transformed(far, s), right = Invariance.Transformed(Join(ball, far), s);
                Check first = null;
                foreach (bool serial in new[] { false, true, false }) {
                    Check c = Run(g, b, Ops.Union, right, serial);
                    Assert.True(c.Share < 0.01, c.Share.ToString());
                    Assert.Equal(seen, c.Exceeds(0.01));
                    Assert.Equal(seen, c.Error(0.01) > 0.01);
                    Assert.Equal(open, c.FileSolid + c.FileWrong > 0);
                    first = first ?? c;
                    Assert.Equal((first.Solid, first.Wrong, first.FileSolid, first.FileWrong), (c.Solid, c.Wrong, c.FileSolid, c.FileWrong));
                }
            }
        }

        // a closed patch that contradicts itself is solid, also beside an open one, and with a fin at one of its edges (three triangles there: no opening)
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void AClosedPatchThatContradictsItself_IsSolid(bool fin)
        {
            DMesh3 half = Sphere(4, 0), open = Sphere(4, 2), right = Join(half, open), far = Box(20, 0, 0, 21, 1, 1);
            foreach (int t in right.TriangleIndices().Take(half.TriangleCount).ToArray())
                if (right.GetTriCentroid(t).z > 0)
                    half.ReverseTriOrientation(t);
            open.ReverseTriOrientation(0);
            open.RemoveTriangle(open.TriangleCount - 1);
            DMesh3 given = fin ? half : Join(half, open);
            if (fin) {
                Index3i e = given.GetTriangle(0);
                given.AppendTriangle(given.AppendVertex(given.GetVertex(e.a)), given.AppendVertex(given.GetVertex(e.b)), given.AppendVertex(1.1 * given.GetVertex(e.a)));
            }
            Check c = Run(given, far, Ops.Union, Join(fin ? Sphere(4, 0) : right, far));
            Assert.False(c.Exceeds(0.01));
            Assert.Equal(fin, c.FileSolid == 0);
        }

        // near the turned triangles the winding number says nothing: only clear points count
        [Fact]
        public void TheFilesWord_IsTakenFromClearPoints()
        {
            DMesh3 ball = Sphere(4, 0), given = new DMesh3(ball), far = Box(2, 0, 0, 2.1, .1, .1);
            foreach (int t in ball.TriangleIndices())
                if (ball.GetTriCentroid(t).z > 0.2)
                    given.ReverseTriOrientation(t);
            given.RemoveTriangle(ball.TriangleIndices().OrderBy(t => ball.GetTriCentroid(t).z).First());
            Check c = Run(given, far, Ops.Union, Join(ball, far));
            Assert.InRange(c.FileSolid, c.Solid / 10, c.Solid / 2);         // (without that rule: 80 %)
        }

        // one share without a point in the solid by the file, and one that is found although the reading says nothing
        [Fact]
        public void TheFilesWord_Decides()
        {
            var c = new Check { FileWrong = 5 };
            Assert.True(c.Exceeds(0.01));
            Assert.True(c.Decides(0.01));
            Assert.Equal(1.0, c.Error(0.01));
            c = new Check { FileWrong = 50, FileSolid = 200 };
            Assert.True(c.Decides(0.01));
            Assert.Equal(0.25, c.Error(0.01));
            c = new Check { FileWrong = 2, FileSolid = 200, Solid = 10000, Wrong = 10 };       // 1 % by the file is within the chance of so few points
            Assert.False(c.Exceeds(0.01));
            Assert.Equal(0.001, c.Error(0.01));
            Assert.False(new Check { FileWrong = 544, FileSolid = 52447 }.Exceeds(0.01));       // 1.04 %
            // most of the solid is not clear by the file: what is left of it says nothing
            c = new Check { FileWrong = 1266, FileSolid = 5, FileAny = 3900, FileClear = 1271, Solid = 2229 };
            Assert.False(c.Exceeds(0.01));
            Assert.Equal(0.0, c.Error(0.01));
            c.FileClear = 1300;
            Assert.True(c.Exceeds(0.01));
        }

        // the pipeline marks it
        [Fact]
        public void Pipeline_AnOpenPatchThatContradictsItself_IsMarked()
        {
            foreach (double above in new[] { 0.0, 0.25 }) {
                DMesh3 ball = Sphere(4, 0), given = new DMesh3(ball);
                foreach (int t in ball.TriangleIndices())
                    if (ball.GetTriCentroid(t).z > above)
                        given.ReverseTriOrientation(t);
                given.RemoveTriangle(ball.TriangleIndices().OrderBy(t => ball.GetTriCentroid(t).z).First());
                int nt = given.TriangleCount;
                var p = new SolidBooleanPipeline(given, Box(20, 0, 0, 21, 1, 1), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => {
                    r.MinVolumeIoU = 0;
                    if (r.Mesh.TriangleCount == nt)
                        r.RepairF = m => new DMesh3(ball);
                } };
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(above == 0, p.Report.RepairVolumeNotConfirmed);
                Assert.Equal(above == 0, p.Report.RepairResultError > 0.01);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            }
        }

        [Fact]
        public void Reading_LeavesAConsistentMesh_AndOrientsOnlyThePartThatContradictsItself()
        {
            DMesh3 good = Join(Workpiece(), Reversed(Box(10, 0, 0, 14, 4, 4)));
            Assert.Same(good, Check.Reading(good));
            DMesh3 bad = Join(good, WithAFlip(Box(20, 0, 0, 24, 4, 4)));
            DMesh3 before = new DMesh3(bad), read = Check.Reading(bad);
            Assert.Equal(before.TriangleIndices().Select(before.GetTriangle), bad.TriangleIndices().Select(bad.GetTriangle));
            Assert.Equal(bad.TriangleCount, read.TriangleCount);
            Assert.Equal(0, MeshRepairMetrics.InconsistentlyOrientedEdges(read));
            Assert.Equal(64.0, MeshMeasurements.VolumeArea(read, read.TriangleIndices(), read.GetVertex).x, 9);      // 64 - 64 + 64
            Assert.Equal(0, Check.Reading(new DMesh3()).TriangleCount);
            // an edge with three triangles says nothing about the orientation of any of them: a fin at the edge of a box, in both orientations, first or last in the file
            foreach (bool turned in new[] { false, true })
                foreach (bool first in new[] { false, true }) {
                    DMesh3 fin = new DMesh3();
                    fin.AppendTriangle(fin.AppendVertex(new Vector3d(0, 0, 0)), fin.AppendVertex(new Vector3d(4, 0, 0)), fin.AppendVertex(new Vector3d(2, -3, -3)));
                    if (turned)
                        fin.ReverseOrientation();
                    DMesh3 m = first ? Join(fin, Workpiece()) : Join(Workpiece(), fin);
                    Assert.Same(m, Check.Reading(m));
                }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariant(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                DMesh3 a = WithAFlip(Workpiece()), b = Tool(), result = Exact(Workpiece(), Box(1, 1, 2.05, 3, 3, 5.5), op);       // (no share near 1 %, where the points of a rotated frame may decide otherwise)
                Check c0 = Run(a, b, op, result), c = Run(Invariance.Transformed(a, s), Invariance.Transformed(b, s), op, Invariance.Transformed(result, s));
                double share = op == Ops.Union ? 2.0 / 72 : op == Ops.Intersection ? 0.025 : 0.2 / 56;
                Assert.InRange(Math.Abs(c.Wrong - share * c.Solid), 0, 4 * Math.Sqrt(share * c.Solid));        // (4 standard deviations of the count)
                Assert.Equal(c0.Exceeds(0.01), c.Exceeds(0.01));
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Assert.Equal((c0.Solid, c0.Wrong), (c.Solid, c.Wrong));
            }
        }

        [Fact]
        public void Parallel_EqualsSerial_AndRepeatedRuns()
        {
            DMesh3 a = WithAFlip(Workpiece()), b = Tool(), result = Exact(Workpiece(), Box(1, 1, 2, 3, 3, 5.7), Ops.Union);
            Check first = Run(a, b, Ops.Union, result, true);
            Assert.True(first.Solid > Check.FirstSamples);      // (near the limit: several rounds)
            for (int i = 0; i < 3; ++i) {
                Check c = Run(a, b, Ops.Union, result);
                Assert.Equal((first.Solid, first.Wrong), (c.Solid, c.Wrong));
            }
        }

        [Fact]
        public void ACancelledCheck_GivesNothing()
        {
            var cancel = new CancellationTokenSource();
            cancel.Cancel();
            Assert.Null(Check.Run(new List<DMesh3> { Workpiece(), Tool() }, Ops.Union, Workpiece(), 0.01, cancel.Token));
        }

        // few points in the solid: an error that was seen is not excluded, no error is
        [Theory]
        [InlineData(100, 0, false)] [InlineData(100, 1, true)] [InlineData(0, 0, false)] [InlineData(0, 1, true)]
        [InlineData(10000, 60, false)] [InlineData(10000, 90, true)] [InlineData(10000, 200, true)]
        public void Exceeds_NeedsAnErrorThatWasSeen(int solid, int wrong, bool exceeds)
        {
            Assert.Equal(exceeds, new Check { Solid = solid, Wrong = wrong }.Exceeds(0.01));
        }

        // the pipeline: a repair that loses a corner (0.25 of 64, its own volume IoU is 0.996) which is half of the Intersection
        [Theory]
        [InlineData(Ops.Intersection, true)] [InlineData(Ops.Union, false)]
        public void Pipeline_MarksByTheResult_NotByTheVolumeOfTheRepair(Ops op, bool marked)
        {
            DMesh3 lost = Exact(Workpiece(), Box(-1, -1, -1, 0.5, 1, 0.5), Ops.Difference);
            var p = new SolidBooleanPipeline(WithoutTriangle(Workpiece()), Box(0, 0, 0, 1, 1, 0.5), op) {
                RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 11) { r.RepairF = m => new DMesh3(lost); r.PassThroughCleanParts = false; } }
            };
            // (Union: the tool fills the corner again)
            Assert.True(p.Compute(), p.Error);
            Assert.InRange(p.Report.RepairedInputs[0].VolumeIoU, 0.99, 0.9999);
            Assert.Equal(marked, p.Report.RepairVolumeNotConfirmed);
            Assert.InRange(p.Report.RepairResultError, marked ? 0.4 : 0, marked ? 0.6 : 0.005);
        }

        [Fact]
        public void Pipeline_ACancelDuringTheCheck_KeepsTheResult_Marked()
        {
            var cancel = new CancellationTokenSource();
            var p = new SolidBooleanPipeline(Workpiece(), WithoutTriangle(Tool()), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, Cancellation = cancel.Token, BeforeResultCheckForTests = cancel.Cancel };
            Assert.True(p.Compute(), p.Error);
            Assert.True(double.IsNaN(p.Report.RepairResultError));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a repair that changes the tool only where the Difference does not see it
        [Fact]
        public void Pipeline_DoesNotMarkAChangeThatTheResultDoesNotHave()
        {
            var p = new SolidBooleanPipeline(Workpiece(), WithoutTriangle(Tool()), Ops.Difference) {
                RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 11) { r.RepairF = m => Box(1, 1, 2, 3, 3, 5); r.MinVolumeIoU = 0; r.PassThroughCleanParts = false; } }
            };
            Assert.True(p.Compute(), p.Error);
            Assert.InRange(p.Report.RepairedInputs[0].VolumeIoU, 0.7, 0.8);
            Assert.Equal(0.0, p.Report.RepairResultError);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            // no repair, no number
            p = new SolidBooleanPipeline(Workpiece(), Tool(), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute());
            Assert.True(double.IsNaN(p.Report.RepairResultError));
        }
    }
}
