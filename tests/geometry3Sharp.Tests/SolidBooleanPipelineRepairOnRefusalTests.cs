using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> SolidBooleanPipeline.RepairOnRefusal (#1786): the raw input first, the repair of the inputs only where that refuses </summary>
    public class SolidBooleanPipelineRepairOnRefusalTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();

        // the workpiece [0, 4]^3 and the tool [1, 3] x [1, 3] x [2, 6]: union 64 + 8, intersection 8, difference 56
        static DMesh3 Workpiece() => Box(0, 0, 0, 4, 4, 4);
        static DMesh3 Tool() => Box(1, 1, 2, 3, 3, 6);
        static double Expected(Ops op) => op == Ops.Union ? 72 : op == Ops.Intersection ? 8 : 56;

        static DMesh3 Defective(DMesh3 m, string defect)
        {
            switch (defect) {
                case "missing": m.RemoveTriangle(0); break;
                case "flipped": m.ReverseTriOrientation(0); break;
                case "inside-out": m.ReverseOrientation(); break;
                default: throw new ArgumentException(defect);
            }
            return m;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        static string Names(SolidBooleanPipeline p) => string.Join(",", p.Report.Route.Select(s => s.Name));

        static void AssertSolid(SolidBooleanPipeline p, double volume, double tolerance)
        {
            Assert.True(p.Status == PS.Success, p.Status + ": " + p.Error);
            Assert.True(Invariance.AllFinite(p.Result));
            Assert.True(p.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.True(Math.Abs(Volume(p.Result) - volume) <= tolerance, "volume " + Volume(p.Result) + ", expected " + volume);
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.Equal(a.VertexIndices().Select(a.GetVertex), b.VertexIndices().Select(b.GetVertex));
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
        }

        [Theory]
        [InlineData("missing", Ops.Union, 1)] [InlineData("missing", Ops.Intersection, 1)] [InlineData("missing", Ops.Difference, 1)] [InlineData("missing", Ops.Difference, 0)]
        [InlineData("flipped", Ops.Union, 1)] [InlineData("flipped", Ops.Intersection, 0)] [InlineData("flipped", Ops.Difference, 1)]
        [InlineData("inside-out", Ops.Union, 1)] [InlineData("inside-out", Ops.Intersection, 0)] [InlineData("inside-out", Ops.Difference, 1)]
        public void ADefectiveSolid_IsRefusedWithoutTheOption_AndRightWithIt(string defect, Ops op, int which)
        {
            var inputs = new List<DMesh3> { Workpiece(), Tool() };
            Defective(inputs[which], defect);
            var before = inputs.Select(m => new DMesh3(m)).ToList();
            var off = new SolidBooleanPipeline(inputs, op) { RepairOnRefusal = false };
            Assert.False(off.Compute());
            var on = new SolidBooleanPipeline(inputs, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            List<DMesh3> list = on.Inputs;
            Assert.True(on.Compute(), on.Status + ": " + on.Error + " " + string.Join(" | ", on.Report.Route.Select(s => s.Name + " " + s.Change)));
            AssertSolid(on, Expected(op), 1e-12);
            Assert.True(on.Report.Clean);
            // the inputs are the caller's, unchanged, and the report describes them as given
            Assert.Same(list, on.Inputs);
            for (int i = 0; i < 2; ++i) {
                Assert.Same(inputs[i], on.Inputs[i]);
                AssertSameMesh(before[i], inputs[i]);
            }
            Assert.Equal(inputs.Select(m => m.TriangleCount), on.Report.InputTriangles);
            Assert.Equal(off.Report.InputClosed, on.Report.InputClosed);
            // which path, and what the repair changed
            SolidBooleanInputRepair r = Assert.Single(on.Report.RepairedInputs);
            Assert.Equal(which, r.Index);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.None, r.RepairPath);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.PassThrough, r.RepairPath);
            Assert.Equal(inputs[which].TriangleCount, r.TrianglesBefore);
            Assert.Equal(12, r.TrianglesAfter);
            Assert.Equal(which == 0 ? 64 : 16, r.VolumeAfter, 12);
            Assert.Equal(which == 0 ? 96 : 40, r.AreaAfter, 12);
            SolidBooleanPipeline.MeasureInput(inputs[which], out double volume, out double area);
            Assert.Equal(volume, r.VolumeBefore);
            Assert.Equal(area, r.AreaBefore);
            Assert.InRange(r.VolumeIoU, 0.99, 1.0);
            Assert.False(on.Report.RepairVolumeNotConfirmed);
            SolidBooleanRouteStep s = on.Report.Route.Last(x => x.Name == "RepairOnRefusal");
            Assert.StartsWith(off.Status + ": ", s.Reason);
            Assert.Contains("input " + which + " by " + r.RepairPath, s.Change);
        }

        [Fact]
        public void ARepairThatLosesVolume_MarksTheResult()
        {
            // the repair of the test gives a tool that is 0.5 shorter: 14 of 16
            Action<MeshRobustRepair> loses = r => { r.RepairF = m => Box(1, 1, 2, 3, 3, 5.5); r.MinVolumeIoU = 0; r.PassThroughCleanParts = false; };
            DMesh3 tool = Defective(Tool(), "missing");
            var p = new SolidBooleanPipeline(Workpiece(), tool, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 11) loses(r); } };
            Assert.True(p.Compute(), p.Error);
            AssertSolid(p, 70, 1e-12);          // (marked, not refused)
            Assert.Equal(0.875, Assert.Single(p.Report.RepairedInputs).VolumeIoU, 2);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            Assert.Contains("volume IoU 0.8", p.Report.Route.Last(x => x.Name == "RepairOnRefusal").Change);
            // the limit is the caller's
            Assert.InRange(p.Report.RepairResultError, 0.02, 0.035);       // 2 of 72
            p.RepairOnRefusalMaxResultError = 0.1;
            Assert.True(p.Compute());
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            p.RepairOnRefusalMaxResultError = 0.01;
            Assert.True(p.Compute());
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            // and the mark is gone with a run that needs no repair
            p.Inputs[1] = Tool();
            Assert.True(p.Compute());
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // the surface that the repair made up is invented: the check compares with the inputs as given, as it does after InputRepair
        [Fact]
        public void NoInventedSurface_ComparesWithTheInputsAsGiven()
        {
            DMesh3 open = Tool();
            foreach (int t in open.TriangleIndices().Where(t => open.GetTriNormal(t).z > 0.5).ToList()) open.RemoveTriangle(t);
            var plain = new SolidBooleanPipeline(Workpiece(), open, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(plain.Compute(), plain.Error);
            AssertSolid(plain, 72, 1e-12);
            var p = new SolidBooleanPipeline(Workpiece(), open, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, Verification = SolidBooleanPipeline.VerificationModes.NoInventedSurface };
            Assert.False(p.Compute());
            Assert.Equal(PS.VerificationFailed, p.Status);
            Assert.Null(p.Result);
            Assert.Equal(1.0 / 28, p.Report.InventedSurfaceShare, 9);      // the cap, 4 of 112
            Assert.Same(open, p.Inputs[1]);
            // nothing made up: a reversed box
            DMesh3 reversed = Tool();
            reversed.ReverseOrientation();
            p = new SolidBooleanPipeline(Workpiece(), reversed, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, Verification = SolidBooleanPipeline.VerificationModes.NoInventedSurface };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(0, p.Report.InventedSurfaceShare);
        }

        // a wide open input that is no tool: the copy agrees with the winding number solid of the open input, whatever is missing, so its openness marks the result
        [Theory]
        [InlineData(Ops.Union)]
        [InlineData(Ops.Intersection)]
        public void AWideOpenInput_MarksTheResult(Ops op)
        {
            var p = new SolidBooleanPipeline(Workpiece(), VeryOpenTool(), op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            SolidBooleanInputRepair r = Assert.Single(p.Report.RepairedInputs);
            Assert.Equal(6.0 / 14.0, r.OpenShare, 12);
            Assert.False(r.ClosedSurface);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            p.RepairOnRefusalMaxResultError = 1;
            Assert.True(p.Compute());
            Assert.True(p.Report.RepairVolumeNotConfirmed);       // (by the openness alone)
            p.RepairOnRefusalMarkOpenShare = 0.5;
            Assert.True(p.Compute());
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // a flat sheet encloses nothing, so the volume that the copy keeps cannot be measured
        [Fact]
        public void AVolumeThatCannotBeMeasured_MarksTheResult()
        {
            var sheet = new DMesh3();
            foreach (var q in new[] { new Vector3d(1, 1, 5), new Vector3d(3, 1, 5), new Vector3d(3, 3, 5), new Vector3d(1, 3, 5) }) sheet.AppendVertex(q);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            var p = new SolidBooleanPipeline(Workpiece(), sheet, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalMarkOpenShare = 10, RepairOnRefusalMinVolumeIoU = 0 };
            Assert.True(p.Compute(), p.Error);
            Assert.True(double.IsNaN(p.Report.RepairedInputs.Last().VolumeIoU));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // an edge with three triangles is open by count (odd): the third is a flap, two loops of cap 0.5 at the box edge
        [Fact]
        public void OpenShare_CountsAnEdgeWithThreeTriangles()
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1);
            int e = m.EdgeIndices().First(x => m.GetEdgePoint(x, 0).Distance(m.GetEdgePoint(x, 1)) < 1.1);
            Index2i ev = m.GetEdgeV(e);
            Vector3d a = m.GetVertex(ev.a), b = m.GetVertex(ev.b), out1 = 0.5 * (a + b) + (0.5 * (a + b) - new Vector3d(0.5, 0.5, 0.5));
            // (vertices of its own, welded by position)
            m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(out1));
            double flap = 0.5 * (b - a).Cross(out1 - a).Length;
            Assert.Equal(flap / (6 + flap), SolidBooleanPipeline.OpenShare(m), 12);
        }

        [Fact]
        public void TheCache_RepairsEachInputOnce_WithTheSameResults()
        {
            DMesh3 a = Defective(Workpiece(), "missing"), b = Defective(Tool(), "missing");
            var cache = new SolidBooleanRepairCache();
            int repairs = 0;
            Func<Ops, SolidBooleanRepairCache, SolidBooleanPipeline> run = (op, c) => {
                var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = c, RobustRepairSetupForTests = r => ++repairs };
                Assert.True(p.Compute(), p.Error);
                AssertSolid(p, Expected(op), 1e-12);
                return p;
            };
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                SolidBooleanPipeline alone = run(op, null);
                repairs = 0;
                SolidBooleanPipeline cached = run(op, cache);
                Assert.Equal(op == Ops.Union ? 2 : 0, repairs);
                AssertSameMesh(alone.Result, cached.Result);
                Assert.Equal(2, cached.Report.RepairedInputs.Count);
                for (int i = 0; i < 2; ++i) {
                    SolidBooleanInputRepair x = alone.Report.RepairedInputs[i], y = cached.Report.RepairedInputs[i];
                    Assert.Equal((x.Index, x.RepairPath, x.VolumeIoU, x.VolumeAfter, x.AreaAfter, x.TrianglesAfter), (y.Index, y.RepairPath, y.VolumeIoU, y.VolumeAfter, y.AreaAfter, y.TrianglesAfter));
                    Assert.False(x.Reused);
                    Assert.Equal(op != Ops.Union, y.Reused);
                }
            }
            Assert.Equal(2, cache.Count);
            cache.Clear();
            Assert.Equal(0, cache.Count);
            repairs = 0;
            run(Ops.Union, cache);
            Assert.Equal(2, repairs);
        }

        [Fact]
        public void TheCache_DoesNotUseTheRepairOfAChangedInput()
        {
            DMesh3 b = Defective(Tool(), "missing");
            var cache = new SolidBooleanRepairCache();
            var p = new SolidBooleanPipeline(Workpiece(), b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
            Assert.True(p.Compute(), p.Error);
            AssertSolid(p, 72, 1e-12);
            foreach (int v in b.VertexIndices().ToArray())
                if (b.GetVertex(v).z == 6)
                    b.SetVertex(v, b.GetVertex(v) + 2 * Vector3d.AxisZ);
            Assert.True(p.Compute(), p.Error);
            AssertSolid(p, 80, 1e-12);
            Assert.False(Assert.Single(p.Report.RepairedInputs).Reused);
            Assert.Equal(2, cache.Count);       // (the old state of b is gone)
            // a copy that somebody changed is not used either
            Assert.True(p.Compute(), p.Error);
            Assert.True(Assert.Single(p.Report.RepairedInputs).Reused);
            DMesh3 copy = cache.Find(b).Repaired;
            copy.SetVertex(copy.VertexIndices().First(), Vector3d.Zero);
            Assert.True(p.Compute(), p.Error);
            AssertSolid(p, 80, 1e-12);
            Assert.False(Assert.Single(p.Report.RepairedInputs).Reused);
        }

        [Fact]
        public void TheCache_KeepsARefusal_ButNoCancelledRepair_AndNotMoreThanItsCapacity()
        {
            DMesh3 a = Workpiece(), b = Defective(Tool(), "missing");
            var cache = new SolidBooleanRepairCache();
            int repairs = 0;
            var p = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
            var cancel = new System.Threading.CancellationTokenSource();
            p.Cancellation = cancel.Token;
            p.RobustRepairSetupForTests = r => cancel.Cancel();
            Assert.False(p.Compute());
            Assert.Equal(PS.Cancelled, p.Status);
            Assert.Equal(0, cache.Count);
            p.Cancellation = System.Threading.CancellationToken.None;
            p.RobustRepairSetupForTests = r => { if (++repairs == 2) { r.RepairF = m => m; r.ExactResolve = false; r.SolidifyResolution = 0; r.AlphaWrapFallback = false; } };
            var changes = new List<string>();
            for (int k = 0; k < 2; ++k) {
                Assert.False(p.Compute());
                Assert.Equal(PS.OpenInput, p.Status);
                changes.Add(p.Report.Route.Last(x => x.Name == "RepairOnRefusal").Change);
            }
            Assert.Equal(2, repairs);
            Assert.Contains("refused input 1", changes[0]);
            Assert.Equal(changes[0], changes[1]);

            var small = new SolidBooleanRepairCache(1);
            var q = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = small };
            Assert.True(q.Compute(), q.Error);
            Assert.Equal(1, small.Count);
            Assert.Null(small.Find(a));
            Assert.NotNull(small.Find(b));
            Assert.Throws<ArgumentOutOfRangeException>(() => new SolidBooleanRepairCache(0));
        }

        [Fact]
        public void TheCache_SharedByParallelPipelines_GivesTheSameResults()
        {
            DMesh3 a = Defective(Workpiece(), "missing"), b = Defective(Tool(), "missing");
            var ops = new[] { Ops.Union, Ops.Intersection, Ops.Difference };
            var alone = ops.Select(op => { var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false }; Assert.True(p.Compute()); return p.Result; }).ToList();
            var cache = new SolidBooleanRepairCache();
            var got = new DMesh3[12];
            System.Threading.Tasks.Parallel.For(0, got.Length, k => {
                var p = new SolidBooleanPipeline(a, b, ops[k % 3]) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
                if (p.Compute()) got[k] = p.Result;
            });
            for (int k = 0; k < got.Length; ++k)
                AssertSameMesh(alone[k % 3], got[k]);
            Assert.Equal(2, cache.Count);
        }

        [Fact]
        public void ARunThatSucceeds_IsNotTouched()
        {
            // (a self-intersecting input: the boolean takes it, a repair would resolve it first)
            DMesh3 two = Workpiece();
            MeshEditor.Append(two, Box(3, 3, 3, 5, 5, 5));
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                var off = new SolidBooleanPipeline(two, Tool(), op) { RepairOnRefusal = false };
                var on = new SolidBooleanPipeline(two, Tool(), op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => throw new InvalidOperationException("repaired") };
                Assert.True(off.Compute());
                Assert.True(on.Compute());
                AssertSameMesh(off.Result, on.Result);
                Assert.Equal(Names(off), Names(on));
                Assert.Empty(on.Report.RepairedInputs);
            }
        }

        // ---- open cutting surfaces: a closed copy would be a solid that nobody meant

        // the surface over [1, 3]^2 with height f, n x n quads
        static DMesh3 Graph(int n, Func<double, double, double> f)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = 1 + 2.0 * i / n, y = 1 + 2.0 * j / n;
                    m.AppendVertex(new Vector3d(x, y, f(x, y)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    m.AppendTriangle(a, a + 1, a + n + 2);
                    m.AppendTriangle(a, a + n + 2, a + n + 1);
                }
            return m;
        }

        static DMesh3 Sheet(string kind)
        {
            switch (kind) {
                case "flat": return Graph(1, (x, y) => 2);
                case "wavy": return Graph(12, (x, y) => 2 + 0.3 * Math.Sin(4 * x) * Math.Cos(3 * y));
                case "half sphere": return Graph(16, (x, y) => 1 + Math.Sqrt(Math.Max(0, 1 - Math.Pow(Math.Max(Math.Abs(x - 2), Math.Abs(y - 2)), 2))));
                case "U": {
                    // a channel along y: two walls and a floor, open at the top and at both ends
                    DMesh3 m = Box(1, 1, 1, 2, 3, 2);
                    foreach (int t in m.TriangleIndices().ToArray()) {
                        Vector3d n = m.GetTriNormal(t);
                        if (n.z > 0.5 || Math.Abs(n.y) > 0.5)
                            m.RemoveTriangle(t);
                    }
                    return m;
                }
            }
            throw new ArgumentException(kind);
        }

        [Theory]
        [InlineData("flat")] [InlineData("wavy")] [InlineData("half sphere")] [InlineData("U")]
        public void AnOpenCuttingSurface_StaysRefused(string kind)
        {
            foreach (bool reversed in new[] { false, true }) {
                DMesh3 sheet = Sheet(kind);
                if (reversed)
                    sheet.ReverseOrientation();
                Assert.False(sheet.IsClosed());
                var off = new SolidBooleanPipeline(Workpiece(), sheet, Ops.Difference) { RepairOnRefusal = false };
                var on = new SolidBooleanPipeline(Workpiece(), sheet, Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                Assert.False(off.Compute());
                Assert.False(on.Compute());
                Assert.Null(on.Result);
                Assert.Equal(off.Status, on.Status);
                Assert.StartsWith(off.Error.TrimEnd(), on.Error);
                Assert.Equal(Names(off) + ",RepairOnRefusal", Names(on));
                Assert.Contains("looks like a cutting surface", on.Report.Route.Last().Change);
                Assert.Empty(on.Report.RepairedInputs);
            }
        }

        static DMesh3 FlatTool() => Box(1, 1, 3, 3, 3, 4.5);

        // the flat tool without its top and without one triangle of its bottom: a share between the two limits (caps of 6 for 14 of area)
        static DMesh3 VeryOpenTool()
        {
            DMesh3 m = FlatTool();
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriNormal(t).z > 0.5)
                    m.RemoveTriangle(t);
            m.RemoveTriangle(m.TriangleIndices().First(t => m.GetTriNormal(t).z < -0.5));
            return m;
        }

        [Fact]
        public void AVeryOpenTool_IsClosedOnlyAfterTheRefusalAsASurface_AndMarked()
        {
            Assert.Equal(6.0 / 14.0, SolidBooleanPipeline.OpenShare(VeryOpenTool()), 12);
            foreach (bool openFirst in new[] { false, true }) {
                DMesh3 a = openFirst ? Defective(Workpiece(), "missing") : Workpiece();
                var p = new SolidBooleanPipeline(a, VeryOpenTool(), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                Assert.True(p.Compute(), p.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                var right = new SolidBooleanPipeline(Workpiece(), FlatTool(), Ops.Difference) { RepairOnRefusal = false };
                Assert.True(right.Compute(), right.Error);
                Assert.InRange(Volume(p.Result) / Volume(right.Result), 0.99, 1.01);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.Equal(openFirst ? new[] { 0, 1 } : new[] { 1 }, p.Report.RepairedInputs.Select(r => r.Index));
                Assert.True(p.Report.RepairedInputs.Last().ClosedSurface);
                if (openFirst) Assert.False(p.Report.RepairedInputs[0].ClosedSurface);
                string change = p.Report.Route.First(s => s.Name == "RepairOnRefusal").Change;
                Assert.Contains("may be a cutting surface, closed into a solid", change);
                Assert.Equal(openFirst, change.Contains("failed (OpenInput"));
                // not marked for the openness where the caller sets the limit higher, and refused where it is not to be closed
                p.RepairOnRefusalMarkOpenShare = 0.45;
                Assert.True(p.Compute(), p.Error);
                Assert.DoesNotContain(p.Report.RepairedInputs, r => r.ClosedSurface);
                Assert.Equal(p.Report.RepairedInputs.Any(r => !(r.VolumeIoU >= 0.99)), p.Report.RepairVolumeNotConfirmed);
                p.RepairOnRefusalMarkOpenShare = p.RepairOnRefusalMaxOpenShare = 0.25;
                Assert.False(p.Compute());
                Assert.Equal(PS.OpenInput, p.Status);
            }
            // the other operations have no cutting surfaces
            var u = new SolidBooleanPipeline(Workpiece(), VeryOpenTool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(u.Compute(), u.Error);
            Assert.False(u.Report.RepairedInputs.Single().ClosedSurface);
        }

        // a second, closed piece with a flipped triangle: the run with the tool as a surface is refused for its orientation, not as an open input
        [Fact]
        public void AVeryOpenTool_WithAFlippedTriangleInAClosedPiece_IsClosedToo()
        {
            DMesh3 piece = Box(1, 1, 1, 2, 2, 2), flipped = VeryOpenTool();
            int first = piece.TriangleIndices().First();
            var at = piece.VertexIndices().ToDictionary(v => v, v => flipped.AppendVertex(piece.GetVertex(v)));
            foreach (int t in piece.TriangleIndices()) {
                Index3i f = piece.GetTriangle(t);
                Assert.True(flipped.AppendTriangle(at[t == first ? f.b : f.a], at[t == first ? f.a : f.b], at[f.c]) >= 0);
            }
            Assert.InRange(SolidBooleanPipeline.OpenShare(flipped), 0.26, 0.44);
            var p = new SolidBooleanPipeline(Workpiece(), flipped, Ops.Difference) { RepairOnRefusal = false };
            Assert.False(p.Compute());
            Assert.Equal(PS.InconsistentOrientation, p.Status);
            foreach (bool openFirst in new[] { false, true }) {
                p = new SolidBooleanPipeline(openFirst ? Defective(Workpiece(), "missing") : Workpiece(), flipped, Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                Assert.True(p.Compute(), p.Error + p.Report.Route.Last().Change);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                Assert.InRange(Volume(p.Result), 58.8, 59.2);      // 64 - 2 * 2 * 1 - 1
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.True(p.Report.RepairedInputs.Last().ClosedSurface);
            }
        }

        // several tools: the entries are in the order of the inputs, and a refused repair of one open tool leaves no entry of the others
        [Fact]
        public void SeveralOpenTools_AreClosedTogether_OrNotAtAll()
        {
            DMesh3 far = VeryOpenTool(), hole = Defective(Tool(), "missing");
            MeshTransforms.Translate(far, new Vector3d(0, 0, -3.75));     // through the bottom of the workpiece
            foreach (int refuse in new[] { 0, 3 }) {
                int n = 0;
                var p = new SolidBooleanPipeline(Workpiece(), hole, Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                p.Inputs = refuse == 0 ? new List<DMesh3> { Workpiece(), far, hole } : new List<DMesh3> { Defective(Workpiece(), "missing"), VeryOpenTool(), far };
                p.RobustRepairSetupForTests = r => { if (++n == refuse) { r.RepairF = m => m; r.ExactResolve = false; r.SolidifyResolution = 0; r.AlphaWrapFallback = false; } };
                Assert.Equal(refuse == 0, p.Compute());
                string change = p.Report.Route.First(s => s.Name == "RepairOnRefusal").Change;
                if (refuse == 0) {
                    Assert.Equal(new[] { 1, 2 }, p.Report.RepairedInputs.Select(r => r.Index));
                    Assert.Equal(new[] { true, false }, p.Report.RepairedInputs.Select(r => r.ClosedSurface));
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                } else {
                    Assert.Contains("refused input 2", change);
                    Assert.DoesNotContain("input 1 by", change);
                }
            }
        }

        // a repair of the open tool that is refused: the first refusal stands, and no entry of it is left
        [Fact]
        public void AVeryOpenTool_WhoseRepairIsRefused_LeavesTheFirstRefusal()
        {
            var off = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), VeryOpenTool(), Ops.Difference) { RepairOnRefusal = false };
            Assert.False(off.Compute());
            int n = 0;
            var p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), VeryOpenTool(), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            p.RobustRepairSetupForTests = r => { if (++n == 2) { r.RepairF = m => m; r.ExactResolve = false; r.SolidifyResolution = 0; r.AlphaWrapFallback = false; } };
            Assert.False(p.Compute());
            Assert.Equal(2, n);
            Assert.Null(p.Result);
            Assert.Equal(off.Status, p.Status);
            Assert.StartsWith(off.Error.TrimEnd(), p.Error);
            Assert.Empty(p.Report.RepairedInputs);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.Contains("refused input 1", p.Report.Route.Last(s => s.Name == "RepairOnRefusal").Change);
        }

        [Fact]
        public void TheLimitOfTheOpenShare_IsTheCallers()
        {
            // the half sphere, with the guard off: the closed copy is a solid that the caller did not state, which is why the guard exists
            var p = new SolidBooleanPipeline(Workpiece(), Sheet("half sphere"), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalMaxOpenShare = 1 };
            Assert.True(p.Compute(), p.Error);
            Assert.True(Volume(p.Result) < 63);
            // and with a limit of 0 a tool with one missing triangle is refused too
            p = new SolidBooleanPipeline(Workpiece(), Defective(Tool(), "missing"), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalMaxOpenShare = 0 };
            Assert.False(p.Compute());
            Assert.Contains("looks like a cutting surface", p.Report.Route.Last().Change);
            // the first input and the operands of the other operations are solids by their role
            p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), Tool(), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalMaxOpenShare = 0 };
            Assert.True(p.Compute());
            p = new SolidBooleanPipeline(Workpiece(), Defective(Tool(), "missing"), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalMaxOpenShare = 0 };
            Assert.True(p.Compute());
            foreach (double bad in new[] { -0.1, double.NaN }) {
                p = new SolidBooleanPipeline(Workpiece(), Tool(), Ops.Union) { RepairOnRefusal = false, RepairOnRefusalMaxOpenShare = bad };
                Assert.False(p.Compute());
                Assert.Equal(PS.InvalidInput, p.Status);
                p = new SolidBooleanPipeline(Workpiece(), Tool(), Ops.Union) { RepairOnRefusal = false, RepairOnRefusalMarkOpenShare = bad };
                Assert.False(p.Compute());
                Assert.Equal(PS.InvalidInput, p.Status);
            }
        }

        [Fact]
        public void OpenShare_OfKnownShapes()
        {
            double S(DMesh3 m) => SolidBooleanPipeline.OpenShare(m);
            Assert.Equal(0, S(new DMesh3()));
            Assert.Equal(0, S(Workpiece()));
            Assert.Equal(1, S(Sheet("flat")), 12);
            // a cube without one face, and without two opposite faces (two loops)
            DMesh3 cube = Workpiece();
            foreach (int t in cube.TriangleIndices().ToArray())
                if (cube.GetTriNormal(t).z > 0.5)
                    cube.RemoveTriangle(t);
            Assert.Equal(0.2, S(cube), 12);
            foreach (int t in cube.TriangleIndices().ToArray())
                if (cube.GetTriNormal(t).z < -0.5)
                    cube.RemoveTriangle(t);
            Assert.Equal(0.5, S(cube), 12);
            Assert.True(S(Sheet("U")) > 0.33);
            Assert.True(S(Sheet("half sphere")) > 0.4);
            // flipped triangles, split vertices and duplicated pairs of triangles do not open a mesh
            Assert.Equal(0, S(Defective(Workpiece(), "flipped")));
            var soup = new DMesh3();
            DMesh3 box = Workpiece();
            foreach (int t in box.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                box.GetTriVertices(t, ref a, ref b, ref c);
                soup.AppendTriangle(soup.AppendVertex(a), soup.AppendVertex(b), soup.AppendVertex(c));
            }
            Assert.Equal(0, S(soup));
            // two boundary loops that share a vertex: a cap each (the walk along the first one enters the second one at that vertex)
            var bow = new DMesh3();
            int x = bow.AppendVertex(new Vector3d(1, 0, 0)), y = bow.AppendVertex(new Vector3d(1, 1, 0)), z = bow.AppendVertex(new Vector3d(0, 1, 0)), o = bow.AppendVertex(Vector3d.Zero);
            int u = bow.AppendVertex(new Vector3d(-1, 0, 0)), v = bow.AppendVertex(new Vector3d(0, -1, 0));
            bow.AppendTriangle(x, y, z);
            bow.AppendTriangle(o, u, v);
            bow.AppendTriangle(x, z, o);
            Assert.Equal(1, S(bow), 12);
        }

        [Fact]
        public void OpenShare_IsTheSameInEveryFrame()
        {
            DMesh3 m = Sheet("half sphere");
            double s0 = SolidBooleanPipeline.OpenShare(m);
            foreach (Similarity s in Similarity.All()) {
                double si = SolidBooleanPipeline.OpenShare(Invariance.Transformed(m, s));
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Assert.Equal(s0, si);
                else
                    Assert.Equal(s0, si, 6);
            }
        }

        // ---- the first refusal stays the result

        [Fact]
        public void ARefusedRepair_LeavesTheFirstRefusal()
        {
            // (a repair that is told to do nothing cannot close the tool)
            Action<MeshRobustRepair> noRepair = r => { r.RepairF = m => m; r.ExactResolve = false; r.SolidifyResolution = 0; r.AlphaWrapFallback = false; };
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                DMesh3 tool = Defective(Tool(), "missing");
                var off = new SolidBooleanPipeline(Workpiece(), tool, op) { RepairOnRefusal = false };
                var on = new SolidBooleanPipeline(Workpiece(), tool, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = noRepair };
                Assert.False(off.Compute());
                Assert.False(on.Compute());
                Assert.Null(on.Result);
                Assert.Equal(off.Status, on.Status);
                Assert.StartsWith(off.Error.TrimEnd(), on.Error);
                Assert.Equal(off.BooleanStatus, on.BooleanStatus);
                Assert.Equal(off.SheetReason, on.SheetReason);
                Assert.Contains("MeshRobustRepair refused input 1", on.Report.Route.Last().Change);
                Assert.Equal(off.Report.Remediations.Select(r => r.ActionId), on.Report.Remediations.Select(r => r.ActionId));
            }
        }

        [Fact]
        public void AStatedSheet_AndInvalidInputs_AreNotRepaired()
        {
            Action<MeshRobustRepair> never = r => throw new InvalidOperationException("repaired");
            var roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
            var p = new SolidBooleanPipeline(Workpiece(), Sheet("half sphere"), Ops.Difference) { InputRoles = roles, RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = never };
            Assert.False(p.Compute());
            Assert.DoesNotContain("RepairOnRefusal", Names(p));
            DMesh3 nan = Tool();
            nan.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            p = new SolidBooleanPipeline(Workpiece(), nan, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = never };
            Assert.False(p.Compute());
            Assert.Equal(PS.InvalidInput, p.Status);
        }

        [Fact]
        public void ASheet_IsUsedAsItIs_NextToARepairedSolid()
        {
            DMesh3 sheet = Graph(1, (x, y) => 0);
            MeshTransforms.Translate(sheet, -2, -2, 0);
            MeshTransforms.Scale(sheet, 5);
            MeshTransforms.Translate(sheet, 2, 2, 2);
            // stated, or taken for a sheet by the pipeline
            foreach (var roles in new[] { new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }, null }) {
                var p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), sheet, Ops.Difference) { RepairOnRefusal = false, InputRoles = roles };
                Assert.False(p.Compute());
                p = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), sheet, Ops.Difference) { InputRoles = roles, RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                Assert.True(p.Compute(), p.Status + " " + p.BooleanStatus + " " + p.Error);
                AssertSolid(p, 32, 1e-12);
                Assert.Equal(0, Assert.Single(p.Report.RepairedInputs).Index);
                // (no point is inside a surface, so the result is not compared with the inputs)
                Assert.True(double.IsNaN(p.Report.RepairResultError));
                Assert.False(p.Report.RepairVolumeNotConfirmed);
            }
            // a stated sheet that looks like a solid with a hole (a box without one triangle of its top, 0.05 of its area): the caller's word counts
            DMesh3 box = Box(-1, -1, 2, 5, 5, 9);
            box.RemoveTriangle(box.TriangleIndices().First(t => box.GetTriCentroid(t).z == 9));
            Assert.True(SolidBooleanPipeline.OpenShare(box) < 0.1);
            var stated = new SolidBooleanPipeline(Defective(Workpiece(), "missing"), box, Ops.Difference) {
                InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }, RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false
            };
            Assert.True(stated.Compute(), stated.Status + " " + stated.BooleanStatus + " " + stated.Error);
            Assert.Equal(0, Assert.Single(stated.Report.RepairedInputs).Index);
            Assert.True(double.IsNaN(stated.Report.RepairResultError));
            Assert.False(stated.Report.RepairVolumeNotConfirmed);
            // no solid to compare the result with: the volume that the repaired copy keeps decides (7/8 here)
            stated.RobustRepairSetupForTests = r => { r.RepairF = m => Box(0, 0, 0, 4, 4, 3.5); r.MinVolumeIoU = 0; r.PassThroughCleanParts = false; };
            Assert.True(stated.Compute(), stated.Error);
            Assert.InRange(stated.Report.RepairedInputs[0].VolumeIoU, 0.86, 0.89);
            Assert.True(stated.Report.RepairVolumeNotConfirmed);
            stated.RepairOnRefusalMinVolumeIoU = 0.8;
            Assert.True(stated.Compute(), stated.Error);
            Assert.False(stated.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void ACancelInTheRepair_IsCancelled()
        {
            var source = new CancellationTokenSource();
            DMesh3 tool = Defective(Tool(), "missing");
            var p = new SolidBooleanPipeline(Workpiece(), tool, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, Cancellation = source.Token, RobustRepairSetupForTests = r => source.Cancel() };
            List<DMesh3> inputs = p.Inputs;
            Assert.False(p.Compute());
            Assert.Equal(PS.Cancelled, p.Status);
            Assert.Null(p.Result);
            Assert.Same(inputs, p.Inputs);
        }

        [Fact]
        public void AnEmptyIntersectionOfRepairedInputs_IsAResult()
        {
            // (the solids are apart: the first run refused the open one, no solid was lost)
            var p = new SolidBooleanPipeline(Workpiece(), Defective(Box(8, 8, 8, 9, 9, 9), "missing"), Ops.Intersection) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(0, p.Result.TriangleCount);
            Assert.Equal(SolidBooleanResultKind.EmptyExact, p.Report.ResultKind);
        }

        [Fact]
        public void ARoundingRefusal_IsAnswered_AndAnEmptyResultOfItIsRejected()
        {
            List<DMesh3> inputs = SolidBooleanPipelineInputGridTests.RefusedFragment();
            var off = new SolidBooleanPipeline(inputs, Ops.Difference) { RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None };
            Assert.False(off.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, off.BooleanStatus);
            // the inputs are clean: the repair has nothing to do, and the boolean is not run once more
            int booleans = 0;
            var on = new SolidBooleanPipeline(inputs, Ops.Difference) { AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None, RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, ConfigureBoolean = b => booleans++ };
            Assert.False(on.Compute());
            Assert.Equal(3, booleans);      // (the run, the last run of the conflict search and the step Residue)
            Assert.StartsWith(off.Error.TrimEnd(), on.Error);
            Assert.StartsWith("BooleanFailed: RoundingNotClean", on.Report.Route.Last(x => x.Name == "RepairOnRefusal").Reason);
            Assert.Contains("nothing to repair", on.Report.Route.Last(x => x.Name == "RepairOnRefusal").Change);
            // a repair that leaves nothing of the first input's solid (here: a repair of the test puts a box around everything in the tool's place) is no answer to a rounding refusal
            AxisAlignedBox3d all = inputs[0].GetBounds();
            all.Contain(inputs[1].GetBounds());
            all.Expand(all.MaxDim);
            int input = 0;
            Action<MeshRobustRepair> loses = r => {
                if (input++ == 0)
                    return;
                r.PassThroughCleanParts = false;
                r.RepairF = m => Box(all.Min.x, all.Min.y, all.Min.z, all.Max.x, all.Max.y, all.Max.z);
                r.MinVolumeIoU = 0;
            };
            on = new SolidBooleanPipeline(inputs, Ops.Difference) { AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None, RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = loses };
            Assert.False(on.Compute());
            Assert.Null(on.Result);
            Assert.Equal(off.Status, on.Status);
            Assert.StartsWith(off.Error.TrimEnd(), on.Error);
            Assert.Contains("its result is empty although the first input is not", on.Report.Route.Last(x => x.Name == "RepairOnRefusal").Change);
            Assert.EndsWith(" The run with repaired copies of the inputs (RepairOnRefusal) gave no answer either: its result is empty although the first input is not", on.Error.TrimEnd('.'));
            // nothing of the rejected run stays, its provenance neither (at the effort limit of the rounding no other run comes after it)
            input = 0;
            on.TrackFaceProvenance = true;
            on.ConfigureBoolean = op => op.RoundingMaxPairTests = 1;
            Assert.False(on.Compute());
            Assert.Equal("RepairOnRefusal", on.Report.Route.Last().Name);
            Assert.Contains("its result is empty although the first input is not", on.Report.Route.Last().Change);
            Assert.Null(on.ResultProvenance);
        }

        [Fact]
        public void ARunThatFailsAgain_LeavesTheFirstRefusal()
        {
            // (the run with the repaired inputs, the second boolean, gets a budget of one piece)
            DMesh3 tool = Defective(Tool(), "missing");
            var off = new SolidBooleanPipeline(Workpiece(), tool, Ops.Union) { RepairOnRefusal = false };
            Assert.False(off.Compute());
            int runs = 0;
            var on = new SolidBooleanPipeline(Workpiece(), tool, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, ConfigureBoolean = b => { if (++runs == 2) b.MaxPieces = 1; } };
            Assert.False(on.Compute());
            Assert.Equal(2, runs);
            Assert.Null(on.Result);
            Assert.Equal(PS.OpenInput, on.Status);
            Assert.StartsWith(off.Error.TrimEnd(), on.Error);
            Assert.Equal(off.BooleanStatus, on.BooleanStatus);
            Assert.Equal(Names(off) + ",RepairOnRefusal", Names(on));
            Assert.Contains("it failed too (BooleanFailed: BudgetExceeded", on.Report.Route.Last().Change);
            Assert.Contains(" The run with repaired copies of the inputs (RepairOnRefusal) gave no answer either: BooleanFailed: BudgetExceeded", on.Error);
            Assert.Empty(on.Report.RepairedInputs);
            Assert.Equal(off.Report.InputClosed, on.Report.InputClosed);
            Assert.Equal(off.Report.Remediations.Select(r => r.ActionId), on.Report.Remediations.Select(r => r.ActionId));
        }

        [Fact]
        public void ARunThatFailsAgain_LeavesTheAdviceOfTheFirstRoundingRefusal()
        {
            // (the place and the counts of the first rounding are in the advice; the run with the repaired inputs stops at its budget, before any rounding)
            SolidBooleanPipeline Pipe() => new SolidBooleanPipeline(SolidBooleanPipelineInputGridTests.RefusedFragment(), Ops.Difference) { RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None };
            string Text(SolidBooleanPipeline p) => string.Join("\n", p.Report.Remediations.Select(r => r.ActionId + " " + r.TargetInput + " " + r.Risk + " " + r.HasWitnessPoint + r.WitnessPoint + string.Join(",", r.ParameterDelta) + string.Join(",", r.Metrics)));
            SolidBooleanPipeline off = Pipe(), on = Pipe();
            Assert.False(off.Compute());
            Assert.Equal(PS.BooleanFailed, off.Status);
            bool repaired = false;
            on.RepairOnRefusal = on.RepairOnRefusalNewSurface = true;
            on.RepairOnRefusalRefuseNotConfirmed = false;
            on.RobustRepairSetupForTests = r => {      // (the inputs are clean: a repair of the test changes them)
                repaired = true;
                r.PassThroughCleanParts = false;
                r.RepairF = m => new DMesh3(m);
                r.MinVolumeIoU = 0;
            };
            on.ConfigureBoolean = b => { if (repaired) b.MaxPieces = 1; };
            Assert.False(on.Compute());
            Assert.True(repaired);
            Assert.Contains("it failed too (BooleanFailed: BudgetExceeded", on.Report.Route.Last().Change);
            Assert.StartsWith(off.Error.TrimEnd(), on.Error);
            Assert.Equal(Text(off), Text(on));
        }

        [Fact]
        public void TheProvenanceOfARepairedInput_IsNone()
        {
            var p = new SolidBooleanPipeline(Workpiece(), Defective(Tool(), "missing"), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, TrackFaceProvenance = true };
            Assert.True(p.Compute());
            Assert.Equal(p.Result.MaxTriangleID, p.ResultProvenance.Length);
            Assert.Contains(p.ResultProvenance, x => x.IsValid && x.MeshIndex == 0);
            Assert.DoesNotContain(p.ResultProvenance, x => x.IsValid && x.MeshIndex == 1);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariant(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 a = Workpiece(), b = Defective(Tool(), "missing");
            var p0 = new SolidBooleanPipeline(a, b, Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p0.Compute());
            var p = new SolidBooleanPipeline(Invariance.Transformed(a, s), Invariance.Transformed(b, s), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            double k = Math.Pow(s.Scale, 3);
            AssertSolid(p, 56 * k, 1e-4 * k);
            Assert.Equal(Names(p0), Names(p));
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                AssertSameMesh(Invariance.Transformed(p0.Result, s), p.Result);
        }

        [Fact]
        public void ComputeTwice_AndOnTwoInstances_GivesTheSame()
        {
            DMesh3 a = Defective(Workpiece(), "flipped"), b = Defective(Tool(), "missing");
            var p = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute());
            DMesh3 first = p.Result;
            string route = Names(p);
            Assert.Equal(2, p.Report.RepairedInputs.Count);
            Assert.True(p.Compute());
            AssertSameMesh(first, p.Result);
            Assert.Equal(route, Names(p));
            Assert.Equal(2, p.Report.RepairedInputs.Count);
            p.RepairOnRefusal = false;
            Assert.False(p.Compute());
            Assert.Null(p.Result);
            Assert.Empty(p.Report.RepairedInputs);
            var q = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(q.Compute());
            AssertSameMesh(first, q.Result);
        }

        // a Success with a defect in its result (#1786, pair 307). The defect is made by the reduction, which runs only on the fine meshes: the "repair" of the test gives the same boxes coarse
        static SolidBooleanPipeline NotClean(Func<DMesh3, DMesh3> repair)
        {
            Func<double, double, double, double, double, double, DMesh3> grid = (x0, y0, z0, x1, y1, z1) => new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))), EdgeVertices = 9, NoSharedVertices = false }.Generate().MakeDMesh();
            return new SolidBooleanPipeline(new List<DMesh3> { grid(-2, -.3, -.3, 2, .3, .3), grid(-.3, -2, -.3, .3, 2, .3), grid(-.3, -.3, -2, .3, .3, 2), grid(1.4, 1.4, -.3, 2, 2, .3) }, Ops.Union) {
                RepairOnRefusal = false, TargetTriangleCount = 80, PreventSelfIntersections = false, MinTriangleQuality = 0,
                RobustRepairSetupForTests = r => { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; if (r.Mesh.TriangleCount > 12) r.RepairF = repair; }
            };
        }

        static DMesh3 Coarse(DMesh3 m, double shift = 0)
        {
            AxisAlignedBox3d b = m.CachedBounds;
            return Box(b.Min.x, b.Min.y, b.Min.z, b.Max.x + shift, b.Max.y, b.Max.z);
        }

        [Fact]
        public void AResultThatIsNotClean_IsReplacedByACleanOne()
        {
            var p = NotClean(m => Coarse(m));
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(SolidBooleanResultKind.SolidNotClean, p.Report.ResultKind);
            string why = p.Report.NotCleanReason;
            p.RepairOnRefusal = p.RepairOnRefusalNewSurface = true;
            p.RepairOnRefusalRefuseNotConfirmed = false;
            for (int run = 0; run < 2; ++run) {
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(SolidBooleanResultKind.Solid, p.Report.ResultKind);
                AssertSolid(p, 3 * 4 * .36 - 2 * .216 + .216, 1e-9);
                Assert.Equal(4, p.Report.RepairedInputs.Count);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
                Assert.Equal("the result is not clean: " + why, p.Report.Route.Single(s => s.Name == "RepairOnRefusal").Reason);
            }
        }

        // no better result: the first one stays, bit for bit, with its report
        [Theory]
        [InlineData("same", "not clean either")] [InlineData("other solid", "may differ")] [InlineData("no repair", "nothing to repair")]
        public void AResultThatIsNotClean_StaysWhereTheRepairDoesNotHelp(string repair, string said)
        {
            var off = NotClean(null);
            Assert.True(off.Compute(), off.Error);
            var p = NotClean(m => repair == "same" ? new DMesh3(m) : Coarse(m, 0.5));
            if (repair == "no repair")
                p.RobustRepairSetupForTests = null;         // (the inputs are clean)
            p.RepairOnRefusal = p.RepairOnRefusalNewSurface = true;
            p.RepairOnRefusalRefuseNotConfirmed = false;
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(PS.Success, p.Status);
            AssertSameMesh(off.Result, p.Result);
            Assert.Equal(off.Report.NotCleanReason, p.Report.NotCleanReason);
            Assert.Equal(SolidBooleanResultKind.SolidNotClean, p.Report.ResultKind);
            Assert.Empty(p.Report.RepairedInputs);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.Contains(said, p.Report.Route.Single(s => s.Name == "RepairOnRefusal").Change);
            Assert.Contains("the first result stays", p.Report.Route.Single(s => s.Name == "RepairOnRefusal").Change);
        }

        [Fact]
        public void AResultThatIsNotClean_ACancelInTheRepair_IsCancelled()
        {
            var cancel = new CancellationTokenSource();
            var p = NotClean(m => { cancel.Cancel(); return Coarse(m); });
            p.RepairOnRefusal = p.RepairOnRefusalNewSurface = true;
            p.RepairOnRefusalRefuseNotConfirmed = false;
            p.Cancellation = cancel.Token;
            Assert.False(p.Compute());
            Assert.Equal(PS.Cancelled, p.Status);
            Assert.Null(p.Result);
        }

        // the first input counts like the others
        [Fact]
        public void AWideOpenFirstInput_MarksTheResult()
        {
            var p = new SolidBooleanPipeline(VeryOpenTool(), Workpiece(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(0, Assert.Single(p.Report.RepairedInputs).Index);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the meshes of an earlier run are no references of a later one on the same instance
        [Fact]
        public void NoInventedSurface_AfterARepairedRun_ComparesWithTheNewInputs()
        {
            DMesh3 reversed = Tool();
            reversed.ReverseOrientation();
            var p = new SolidBooleanPipeline(Workpiece(), reversed, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, Verification = SolidBooleanPipeline.VerificationModes.NoInventedSurface };
            Assert.True(p.Compute(), p.Error);
            p.Inputs = new List<DMesh3> { Box(20, 0, 0, 24, 4, 4), Box(21, 1, 2, 23, 3, 6) };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(0, p.Report.InventedSurfaceShare);
        }
    }
}
