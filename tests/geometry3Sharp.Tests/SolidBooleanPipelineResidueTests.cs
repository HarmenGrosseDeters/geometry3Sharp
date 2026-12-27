using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1786: the last run of RepairOnRefusal (step Residue) accepts two residues of the rounding that no edit can clean: a splinter of the exact result far thinner than the
    /// rounding's bound, and a tiny triangle of an input that is degenerate only by the size of the result. Everything else is still refused
    /// </summary>
    public class SolidBooleanPipelineResidueTests
    {
        static DMesh3 Hexahedron(Vector3d[] v)
        {
            var m = new DMesh3();
            foreach (Vector3d p in v)
                m.AppendVertex(p);
            int[] f = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            for (int i = 0; i < f.Length; i += 3)
                m.AppendTriangle(f[i], f[i + 1], f[i + 2]);
            return m;
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var v = new Vector3d[8];
            for (int i = 0; i < 8; i++)
                v[i] = new Vector3d((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1);
            return Hexahedron(v);
        }

        static DMesh3 Workpiece() => Box(0, 0, 0, 4, 4, 4);

        // a slab across the corner (0, 0, 0) of the workpiece, between the planes x + y + z = tip and x + y + z = 2: the Difference leaves the body and a tip with the edge tip
        static DMesh3 CornerSlab(double tip)
        {
            Vector3d n = new Vector3d(1, 1, 1).Normalized, u = new Vector3d(1, -1, 0).Normalized, w = n.Cross(u);
            var v = new Vector3d[8];
            for (int i = 0; i < 8; i++)
                v[i] = ((i & 1) == 0 ? -4 : 4) * u + ((i & 2) == 0 ? -4 : 4) * w + ((i & 4) == 0 ? tip : 2) / Math.Sqrt(3) * n;
            return Hexahedron(v);
        }

        const double Tip = 5e-6;        // 7e-7 of the diagonal: its faces are below the limit of a degenerate triangle, and it is about 1e-7 thick

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        static string[] Names(SolidBooleanPipeline p) => p.Report.Route.Select(s => s.Name).ToArray();

        static void AssertSameMesh(DMesh3 x, DMesh3 y)
        {
            Assert.Equal(x.TriangleCount, y.TriangleCount);
            Assert.Equal(x.VertexIndices().Select(x.GetVertex), y.VertexIndices().Select(y.GetVertex));
            Assert.Equal(x.TriangleIndices().Select(x.GetTriangle), y.TriangleIndices().Select(y.GetTriangle));
        }

        [Fact]
        public void ALostSplinter_IsAccepted_AndListed()
        {
            var p = new SolidBooleanPipeline(Workpiece(), CornerSlab(Tip), Ops.Difference) { RepairOnRefusal = false };
            Assert.False(p.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, p.BooleanStatus);
            string refusal = p.Error;
            p.RepairOnRefusal = p.RepairOnRefusalNewSurface = true;
            p.RepairOnRefusalRefuseNotConfirmed = false;
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("Residue", Names(p).Last());
            Assert.Equal(refusal, p.Report.Route.Last().Reason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.Equal(SolidBooleanResultKind.Solid, p.Report.ResultKind);
            Assert.InRange(Volume(p.Result), 64 - 8.0 / 6 - 1e-4, 64 - 8.0 / 6 + 1e-4);
            var lost = Assert.Single(p.Report.RoundingRemoved, r => r.Resolvable);
            Assert.True(lost.Thickness < 1e-6 * 7, lost.Thickness.ToString());
            Assert.Equal(0, p.Report.InputDegenerateKept);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ALostSplinter_Invariant(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var p0 = new SolidBooleanPipeline(Workpiece(), CornerSlab(Tip), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p0.Compute(), p0.Error);
            var p = new SolidBooleanPipeline(Invariance.Transformed(Workpiece(), s), Invariance.Transformed(CornerSlab(Tip), s), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            double k = Math.Pow(s.Scale, 3);
            Assert.InRange(Volume(p.Result), (64 - 8.0 / 6 - 1e-4) * k, (64 - 8.0 / 6 + 1e-4) * k);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                Assert.Equal(Names(p0), Names(p));
                AssertSameMesh(Invariance.Transformed(p0.Result, s), p.Result);
            }
        }

        // the same tip, but as a part of an input: a small part next to a large one is not a splinter of the boolean, and the result must not lose it silently
        [Theory]
        [InlineData(Ops.Union, 1)] [InlineData(Ops.Difference, 1)] [InlineData(Ops.Union, 100)] [InlineData(Ops.Difference, 100)]
        public void AWholePartOfAnInput_IsNeverGivenUpSilently(Ops op, double length)
        {
            double e = Math.Pow(2, -10);
            DMesh3 big = Box(0, 0, 0, 1024, 1024, 1024), cube = Box(1100, 0, 0, 1100 + length * e, e, e);
            if (op == Ops.Difference)
                MeshEditor.Append(big, cube);
            var p = new SolidBooleanPipeline(big, op == Ops.Union ? cube : Box(-100, -100, -100, 100, 100, 100), op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            // (the repair of the inputs is not the subject)
            p.RobustRepairSetupForTests = r => r.RepairF = m => m;
            bool ok = p.Compute();
            if (ok)
                Assert.True(p.Report.RepairVolumeNotConfirmed && p.Report.RoundingRemoved.Count > 0 || p.Result.VertexIndices().Any(v => p.Result.GetVertex(v).x > 1050), "the part is lost");
            else
                Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, p.BooleanStatus);
            // (dust does not stop the result, a part longer than the rounding may move a vertex does)
            Assert.Equal(length == 1, ok);
        }

        // the inputs need the repair AND its run ends with the splinter: the step comes after the repair too (the inputs as given stay refused for the flip)
        [Fact]
        public void ALostSplinter_AfterARepairOfTheInput_IsAccepted()
        {
            DMesh3 flipped = Workpiece();
            flipped.ReverseTriOrientation(0);
            var p = new SolidBooleanPipeline(flipped, CornerSlab(Tip), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(new[] { "RepairOnRefusal", "Residue" }, Names(p).Where(n => n == "RepairOnRefusal" || n == "Residue"));
            Assert.Equal(0, p.Report.RepairedInputs[0].Index);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.InRange(Volume(p.Result), 64 - 8.0 / 6 - 1e-4, 64 - 8.0 / 6 + 1e-4);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // the limit of the thickness decides, and it is a tenth of what the rounding may move a vertex
        [Fact]
        public void TheThicknessLimit_Decides()
        {
            Assert.Equal(1e-6, SolidBooleanPipeline.ResidueThickness);
            var op = new ExactMeshBoolean(Workpiece(), CornerSlab(Tip), Ops.Difference) { StrictRounding = true };
            Assert.False(op.Compute());
            double t = op.Rounding.RemovedComponentInfos.Single(r => r.Resolvable).MeasuredThickness;
            Assert.True(t > 0);
            Assert.True(op.Rounding.OnlyResiduesBlock(t, 0, out double volume));
            Assert.True(volume > 0 && volume < 1e-15);
            Assert.False(op.Rounding.OnlyResiduesBlock(t * 0.999, 0, out _));
        }

        // the same small cube, but only the repaired copy has it: a splinter that the repair made. Where the input as given has it too, it is a part of the input
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ASplinterThatTheRepairMade_IsAccepted_ALostPartOfTheInputIsMarked(bool given)
        {
            double e = Math.Pow(2, -10);
            DMesh3 withCube = Box(0, 0, 0, 1024, 1024, 1024), input = Box(0, 0, 0, 1024, 1024, 1024);
            MeshEditor.Append(withCube, Box(1100, 0, 0, 1100 + e, e, e));
            if (given)
                input = new DMesh3(withCube);
            input.ReverseTriOrientation(0);
            // (the repaired copy is given by the cache: the repair itself takes care not to make or lose such a part)
            var cache = new SolidBooleanRepairCache();
            cache.Add(new SolidBooleanRepairCache.Entry(input) { Repaired = withCube, RepairedTimestamp = withCube.Timestamp, Path = MeshRobustRepair.ResultPaths.ExactResolve, VolumeIoU = 1 });
            var p = new SolidBooleanPipeline(input, Box(-100, -100, -100, 100, 100, 100), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
            Assert.True(p.Compute(), string.Join(" | ", p.Report.Route.Select(s => s.Name + " " + s.Change)));
            Assert.Contains(p.Report.Route, s => s.Name == "RepairOnRefusal");
            Assert.Equal("Residue", Names(p).Last());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.Equal(1024.0 * 1024 * 1024 - 1e6, Volume(p.Result), 3);
            Assert.Equal(given, p.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void LosesASolidOf_LooksForWholeComponents()
        {
            var op = new ExactMeshBoolean(Workpiece(), CornerSlab(Tip), Ops.Difference) { StrictRounding = true };
            Assert.False(op.Compute());
            Assert.Equal(1, op.Rounding.RemovedResolvable);
            Assert.False(SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { op.MeshA, op.MeshB }, op.Rounding, out _));
            DMesh3 tip = Box(0, 0, 0, Tip / 2, Tip / 2, Tip / 2), withTip = Workpiece();
            MeshEditor.Append(withTip, tip);
            Assert.False(SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { withTip, Workpiece() }, op.Rounding, out bool tipIsDust));
            Assert.True(tipIsDust);
            Assert.False(SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { withTip }, null, out _));
            // a part a little larger than the piece: the rounding may have moved the piece by up to its bound
            MeshRoundingRepair.RemovedComponentInfo info = op.Rounding.RemovedComponentInfos.Single(r => r.Resolvable);
            info.Bounds = new AxisAlignedBox3d(new Vector3d(5, 5, 5), new Vector3d(6, 6, 6));
            info.MeasuredVolume = info.Volume = 0;
            Func<double, bool> loses = by => SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { Box(5 - by, 5, 5, 6, 6, 6) }, op.Rounding, out _);
            Assert.True(op.Rounding.MaxLength > 0);
            Assert.True(loses(0));
            Assert.True(loses(0.9 * op.Rounding.MaxLength));
            Assert.False(loses(1.1 * op.Rounding.MaxLength));
            // dust, a part whose vertices the rounding may move to one point: said, and no loss
            foreach (double size in new[] { 0.99, 1.01 }) {
                double s = size * 2 * op.Rounding.MaxLength / Math.Sqrt(3);
                Assert.Equal(size > 1, SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { Box(5.5, 5.5, 5.5, 5.5 + s, 5.5 + s, 5.5 + s) }, op.Rounding, out bool dust));
                Assert.Equal(size < 1, dust);
            }
            // a piece inside the box of a part, up to the same bound: it counts by its volume
            info.MeasuredVolume = 0.02;
            Func<double, bool> inside = by => SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { Box(5 + by, 5, 5, 6, 6, 7) }, op.Rounding, out _);
            Assert.False(inside(0));
            info.MeasuredVolume = -0.03;
            Assert.True(inside(0));
            Assert.True(inside(0.9 * op.Rounding.MaxLength));
            Assert.False(inside(1.1 * op.Rounding.MaxLength));
            // several pieces of one part are added up: each 0.75 % of it, together 1.5 %
            info.MeasuredVolume = -0.015;
            Assert.False(inside(0));
            op.Rounding.RemovedComponentInfos.Add(new MeshRoundingRepair.RemovedComponentInfo { Resolvable = true, Bounds = info.Bounds, MeasuredBefore = true, MeasuredVolume = 0.015 });
            Assert.True(inside(0));
            // a loose triangle encloses nothing that could be lost
            var loose = new DMesh3();
            loose.AppendTriangle(loose.AppendVertex(new Vector3d(4, 4, 4)), loose.AppendVertex(new Vector3d(8, 8, 4)), loose.AppendVertex(new Vector3d(8, 8, 8)));
            Assert.False(SolidBooleanPipeline.LosesASolidOf(new List<DMesh3> { loose }, op.Rounding, out _));
        }

        // a thin part of an input that the tool cuts in two is lost in two pieces, each smaller than the part (also where the file stores loose triangles, or is refused for a flip first)
        [Theory]
        [InlineData(1.0, "")] [InlineData(0.1, "")] [InlineData(0.001, "")] [InlineData(1.0, "soup")] [InlineData(0.1, "flip")]
        public void AThinPartOfAnInput_CutInTwo_IsNotGivenUp(double length, string kind)
        {
            double e = 4e-6;
            DMesh3 a = Box(0, 0, 0, 4, 4, 4);
            MeshEditor.Append(a, Box(1, 1, 5, 1 + length, 1 + e, 5 + e));
            var p = new SolidBooleanPipeline(a, Box(1 + .45 * length, 0, 4.5, 1 + .55 * length, 2, 6), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            if (kind == "flip")
                a.ReverseTriOrientation(0);
            if (kind == "soup") {
                var soup = new DMesh3();
                foreach (int t in a.TriangleIndices()) {
                    Index3i v = a.GetTriangle(t);
                    soup.AppendTriangle(soup.AppendVertex(a.GetVertex(v.a)), soup.AppendVertex(a.GetVertex(v.b)), soup.AppendVertex(a.GetVertex(v.c)));
                }
                p.Inputs[0] = soup;
            }
            Assert.True(!p.Compute() || p.Result.CachedBounds.Max.z > 4.5, "the bar is lost: " + string.Join(",", Names(p)));
        }

        // the step changes the boolean of the call and not the parts of a batched union, and it does not lower a limit that the caller has set
        [Fact]
        public void TheLimits_AreSetForTheCallOnly()
        {
            var meshes = new List<DMesh3> { Workpiece(), CornerSlab(Tip) };
            var active = new List<int> { 0, 1 };
            var p = new SolidBooleanPipeline(meshes, Ops.Difference) { RepairOnRefusal = false, residueRun = true };
            ExactMeshBoolean op = p.runBoolean(meshes, active);
            Assert.True(op.AcceptInputDegenerates);
            Assert.InRange(op.AcceptThinRemovedThickness, 6e-6, 2e-5);
            op = p.runBoolean(meshes, active, batchLeaf: true);
            Assert.False(op.AcceptInputDegenerates);
            Assert.Equal(0, op.AcceptThinRemovedThickness);
            p.ConfigureBoolean = o => o.AcceptThinRemovedThickness = 0.5;
            Assert.Equal(0.5, p.runBoolean(meshes, active).AcceptThinRemovedThickness);
        }

        [Fact]
        public void CornersKey_DoesNotDependOnTheOrder()
        {
            var v = new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) };
            var keys = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b)
                    if (a != b) {
                        var m = new DMesh3();
                        m.AppendTriangle(m.AppendVertex(v[a]), m.AppendVertex(v[b]), m.AppendVertex(v[3 - a - b]));
                        keys.Add(MeshRoundingRepair.corners_key(m, 0));
                    }
            Assert.Single(keys);
        }

        // a unit box beside the workpiece with a vertex next to a corner on one edge: two triangles of about the given area. The unit box alone has the limit 3e-12, the union 1e-10
        static DMesh3 WithTinyTriangles(double area)
        {
            DMesh3 m = Box(6, 0, 0, 7, 1, 1);
            int eid = m.EdgeIndices().First(e => m.GetVertex(m.GetEdgeV(e).a).Distance(m.GetVertex(m.GetEdgeV(e).b)) == 1);
            Index2i ev = m.GetEdgeV(eid);
            Vector3d p = m.GetVertex(ev.a), q = m.GetVertex(ev.b);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(eid, out DMesh3.EdgeSplitInfo split));
            m.SetVertex(split.vNew, p + 2 * area * (q - p));
            return m;
        }

        // (a rounding without edits stands for the triangles of real files that no edit can remove)
        static void NoEdits(ExactMeshBoolean op) { op.FirstRepairMaxPassesForTests = 0; op.RetryMaxPassesForTests = 0; }

        [Fact]
        public void ATinyTriangleOfAnInput_IsAccepted_AndCounted()
        {
            DMesh3 b = WithTinyTriangles(2e-11);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
            var p = new SolidBooleanPipeline(Workpiece(), b, Ops.Union) { RepairOnRefusal = false, ConfigureBoolean = NoEdits };
            Assert.False(p.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, p.BooleanStatus);
            Assert.Equal(0, p.Report.InputDegenerateKept);
            p.RepairOnRefusal = p.RepairOnRefusalNewSurface = true;
            p.RepairOnRefusalRefuseNotConfirmed = false;
            for (int run = 0; run < 2; ++run) {
                Assert.True(p.Compute(), p.Error);
                Assert.Equal("Residue", Names(p).Last());
                Assert.Equal(2, p.Report.InputDegenerateKept);
                Assert.False(p.Report.Clean);
                Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(p.Result));
                Assert.Equal(65, Volume(p.Result), 9);
            }
            p.RepairOnRefusal = false;
            Assert.False(p.Compute());
            Assert.Equal(0, p.Report.InputDegenerateKept);
        }

        static ExactMeshBoolean Boolean(DMesh3 a, DMesh3 b, bool accept)
        {
            var op = new ExactMeshBoolean(a, b, Ops.Union) { StrictRounding = true, AcceptInputDegenerates = accept };
            NoEdits(op);
            op.Compute();
            return op;
        }

        [Fact]
        public void OnlyTrianglesThatAreFineInTheirInput_AreAccepted()
        {
            ExactMeshBoolean op = Boolean(Workpiece(), WithTinyTriangles(2e-11), true);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            Assert.Equal(2, op.AcceptedInputDegenerates);
            Assert.False(op.RoundingClean);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, Boolean(Workpiece(), WithTinyTriangles(2e-11), false).Status);
            // degenerate in the input too
            op = Boolean(Workpiece(), WithTinyTriangles(1e-12), true);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.Equal(0, op.AcceptedInputDegenerates);
            // one input with both kinds: the bad pair still refuses
            DMesh3 both = WithTinyTriangles(2e-11), bad = WithTinyTriangles(1e-12);
            MeshTransforms.Translate(bad, new Vector3d(0, 2, 0));
            op = new ExactMeshBoolean(new List<DMesh3> { Workpiece(), both, bad }, Ops.Union) { StrictRounding = true, AcceptInputDegenerates = true };
            NoEdits(op);
            Assert.False(op.Compute());
            Assert.Equal(0, op.AcceptedInputDegenerates);
            // a triangle that the boolean cut is none of an input
            op = Boolean(Box(5.5, -1, -1, 6.5, 2, 2), WithTinyTriangles(2e-11), true);
            Assert.True(op.Status == ExactMeshBoolean.BooleanStatus.Success ? op.AcceptedInputDegenerates == op.Rounding.RemainingDegenerate : op.AcceptedInputDegenerates == 0);
            // the count of a run does not stay for the next one
            op = Boolean(Workpiece(), WithTinyTriangles(2e-11), true);
            op.Meshes = new List<DMesh3> { Workpiece(), Box(6, 0, 0, 7, 1, 1) };
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptedInputDegenerates);
        }

        // no other blemish passes with the accepted triangles
        [Fact]
        public void AnyOtherDefect_StillBlocks()
        {
            Func<MeshRoundingRepair> make = () => new MeshRoundingRepair(Workpiece()) { RemainingDegenerate = 2 };
            Assert.True(make().OnlyResiduesBlock(1, 2, out _));
            Assert.False(make().OnlyResiduesBlock(1, 1, out _));
            Assert.False(make().OnlyResiduesBlock(1, 0, out _));
            MeshRoundingRepair r = make(); r.RemainingIntersections = 1; Assert.False(r.OnlyResiduesBlock(1, 2, out _));
            r = make(); r.RemainingFalseContacts = 1; Assert.False(r.OnlyResiduesBlock(1, 2, out _));
            r = make(); r.ScaleDisparity = 1; Assert.False(r.OnlyResiduesBlock(1, 2, out _));
            r = make(); r.OutsideRange = true; Assert.False(r.OnlyResiduesBlock(1, 2, out _));
            Assert.False(new MeshRoundingRepair(Workpiece()).OnlyResiduesBlock(1, 0, out _));
        }
    }
}
