using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.SolidBooleanPipelineInputGridChainTests;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SolidBooleanPipeline.InputGrid: an input whose snapped copy has triangle pairs that intersect or touch where the input
    /// does not makes the run use every input as given, and Report.InputsUsedUnsnapped says so (#1805).
    /// </summary>
    public class SolidBooleanPipelineInputGridFallbackTests
    {
        const ExactMeshBoolean.Operations D = ExactMeshBoolean.Operations.Difference;

        // the third step of the rotated chain (37 degrees, 2^-13): the snap of the result of the second step folds triangles at
        // the junction of the rib and the plate (old code: 3 contacts)
        static (DMesh3 A, DMesh3 Tool, double Grid) RotatedThirdStep()
        {
            Matrix3d r = Frame(37);
            double g = ScaleB(1, -13);
            DMesh3 a = RunChain(r, g, steps: 2);
            return (a, Moved(Chain()[2].Tool, r), g);
        }

        [Fact]
        public void FoldingSnap_UsesTheInputAsGiven_AndReportsIt()
        {
            var (a, tool, g) = RotatedThirdStep();
            SolidBooleanPipeline.Snapped(a, g, out int movedA);
            SolidBooleanPipeline.Snapped(tool, g, out int movedTool);
            Assert.True(movedA > 0 && movedTool > 0);

            var p = new SolidBooleanPipeline(a, tool, D) { InputGrid = g };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(new[] { 0, 1 }, p.Report.InputsUsedUnsnapped);     // the first input folds; all inputs are used as given
            Assert.Equal(0, p.Report.InputSnappedVertices);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
            Assert.Equal(0, p.Report.ContactsResult);

            // the run without InputGrid, bit for bit
            var q = new SolidBooleanPipeline(a, tool, D);
            Assert.True(q.Compute(), q.Error);
            Assert.Equal("", Invariance.Difference(q.Result, p.Result));

            // and with Verification: the tolerance has no grid cell in it, as without InputGrid
            var pv = new SolidBooleanPipeline(a, tool, D) { InputGrid = g, Verification = SolidBooleanPipeline.VerificationModes.NoInventedSurface };
            var qv = new SolidBooleanPipeline(a, tool, D) { Verification = SolidBooleanPipeline.VerificationModes.NoInventedSurface };
            Assert.True(pv.Compute(), pv.Error);
            Assert.True(qv.Compute(), qv.Error);
            Assert.True(qv.Report.InventedSurfaceTolerance > 0);
            Assert.Equal(qv.Report.InventedSurfaceTolerance, pv.Report.InventedSurfaceTolerance);

            // Diagnose sees the same inputs
            var d = new SolidBooleanPipeline(a, tool, D) { InputGrid = g };
            d.Diagnose();
            Assert.Equal(new[] { 0, 1 }, d.Report.InputsUsedUnsnapped);
            Assert.Equal(0, d.Report.InputSnappedVertices);
        }

        // a second run in the same Compute (the fallback after a refused sheet) snaps and checks again, and reports it
        [Fact]
        public void FoldingSnap_RunAfterARefusedSheet_ReportsItToo()
        {
            var (a, _, g) = RotatedThirdStep();
            DMesh3 box = ScenarioParts.Box(new Vector3d(40, 20, 4), new Vector3d(44, 24, 12));
            foreach (int t in box.TriangleIndices().ToList())
                if (box.GetTriCentroid(t).z < 4 + 1e-9)
                    box.RemoveTriangle(t);      // open at its bottom, which is inside the plate: the sheet role refuses its rim
            Assert.False(box.IsClosed());
            var p = new SolidBooleanPipeline(a, Moved(box, Frame(37)), D) { InputGrid = g };
            p.Compute();
            Assert.Contains(p.Report.Route, s => s.Name == "Fallback");
            Assert.Equal(new[] { 0, 1 }, p.Report.InputsUsedUnsnapped);
        }

        // reuse: Compute twice on one instance gives the same result and report
        [Fact]
        public void FoldingSnap_ComputeTwice_GivesTheSameResult()
        {
            var (a, tool, g) = RotatedThirdStep();
            var p = new SolidBooleanPipeline(a, tool, D) { InputGrid = g };
            Assert.True(p.Compute(), p.Error);
            DMesh3 first = p.Result;
            int[] used = p.Report.InputsUsedUnsnapped.ToArray();
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("", Invariance.Difference(first, p.Result));
            Assert.Equal(used, p.Report.InputsUsedUnsnapped);
        }

        // contacts the input has already do not count: two boxes in one input that touch along a face, off the grid, in the
        // frame of the axes (the snap is a translation of both by -1/32 here), are snapped
        [Fact]
        public void ContactOfTheInputAsGiven_DoesNotPreventTheSnap()
        {
            double g = ScaleB(1, -4);
            double o = 1.0 / 32;     // (every corner and the centre and extent of each box are exact, so the shared face is one plane)
            var two = ScenarioParts.Box(new Vector3d(o, o, o), new Vector3d(1 + o, 1 + o, 1 + o));
            new MeshEditor(two).AppendMesh(ScenarioParts.Box(new Vector3d(1 + o, o, o), new Vector3d(2 + o, 1 + o, 1 + o)));
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(two));
            DMesh3 tool = ScenarioParts.Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 3));

            var p = new SolidBooleanPipeline(two, tool, D) { InputGrid = g };
            p.Compute();
            Assert.Empty(p.Report.InputsUsedUnsnapped);
            Assert.Equal(two.VertexCount, p.Report.InputSnappedVertices);     // (the tool is on the grid)
        }

        [Fact]
        public void AxisAlignedChain_NeverFallsBack_AndNoGridGivesNoEntries()
        {
            RunChain(Matrix3d.Identity, ScaleB(1, -13), check: (name, p) => {
                Assert.True(p.Report.InputsUsedUnsnapped.Count == 0, name);
            });
            var plain = new SolidBooleanPipeline(Plate(), Chain()[0].Tool, ExactMeshBoolean.Operations.Union);
            Assert.True(plain.Compute(), plain.Error);
            Assert.Empty(plain.Report.InputsUsedUnsnapped);
        }
        // vertices at one position count as one in the copy before the snap too: an unwelded soup of two triangles with an edge in common
        // (each with its own vertices) is no contact before the snap; the snap moves the apexes onto one point across the shared edge, which
        // is new (review of #2216: with raw vertex ids, or the ids of the snapped copy, for the copy before, the pair counts as there before)
        [Fact]
        public void NewPairs_SoupSharingAnEdge_IsMergedByPositionInTheCopyBefore()
        {
            var soup = new DMesh3();
            Func<double, double, double, int> v = (x, y, z) => soup.AppendVertex(new Vector3d(x, y, z));
            soup.AppendTriangle(v(0, 0.6, 0), v(4, 0.4, 0), v(1, 0.9, 0));
            soup.AppendTriangle(v(0, 0.6, 0), v(1, 0.52, 0), v(4, 0.4, 0));
            DMesh3 snapped = SolidBooleanPipeline.Snapped(soup, 1.0, out int moved);
            Assert.Equal(soup.VertexCount, moved);     // (all six vertices move)
            Assert.True(MeshRepairMetrics.HasNewSelfIntersections(soup, snapped));
            // and the pipeline reports it (the soup is open: used as given, so the run is the one without InputGrid)
            var other = ScenarioParts.Box(new Vector3d(10, 10, 10), new Vector3d(12, 12, 12));
            var p = new SolidBooleanPipeline(soup, other, ExactMeshBoolean.Operations.Union) { InputGrid = 1.0 };
            p.Diagnose();
            Assert.Equal(new[] { 0, 1 }, p.Report.InputsUsedUnsnapped);
        }

        // a component that the snap collapses (a closed tetrahedron of 0.005 next to the box, on the grid of 2^-6: below half a cell, above the rounding bound of the unsnapped run) has degenerate triangles
        // after it and none before, and no pair of triangles that is new: the self-join skips degenerate triangles, so only the scan for
        // them sees the fold (#2216 review: a cylinder of 8000 slices lost triangles to the snap and failed in the boolean)
        static DMesh3 BoxWithASpeck()
        {
            DMesh3 m = ScenarioParts.Box(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10));
            var speck = new DMesh3();
            int a = speck.AppendVertex(new Vector3d(20, 0, 0)), b = speck.AppendVertex(new Vector3d(20 + 0.005, 0, 0));
            int c = speck.AppendVertex(new Vector3d(20, 0.005, 0)), d = speck.AppendVertex(new Vector3d(20, 0, 0.005));
            speck.AppendTriangle(a, c, b); speck.AppendTriangle(a, b, d); speck.AppendTriangle(a, d, c); speck.AppendTriangle(b, c, d);
            MeshEditor.Append(m, speck);
            return m;
        }

        [Fact]
        public void SnapThatMakesATriangleDegenerate_IsAFold()
        {
            double g = ScaleB(1, -6);
            DMesh3 input = BoxWithASpeck();
            DMesh3 snapped = SolidBooleanPipeline.Snapped(input, g, out int moved);
            Assert.True(moved > 0);
            Assert.True(snapped.TriangleIndices().Any(t => { var T = new Triangle3d(snapped.GetVertex(snapped.GetTriangle(t).a), snapped.GetVertex(snapped.GetTriangle(t).b), snapped.GetVertex(snapped.GetTriangle(t).c)); return ExactTriangleIntersection.IsDegenerate(ref T); }));
            Assert.True(MeshRepairMetrics.HasNewSelfIntersections(input, snapped));
            Assert.False(MeshRepairMetrics.HasNewSelfIntersections(snapped, snapped));
            Assert.False(MeshRepairMetrics.HasNewSelfIntersections(input, new DMesh3(input)));
            // a triangle that is a segment before and after (its vertices move along it) is no fold
            var line = new DMesh3();
            line.AppendTriangle(line.AppendVertex(new Vector3d(0.1, 0, 0)), line.AppendVertex(new Vector3d(1.1, 0, 0)), line.AppendVertex(new Vector3d(2.1, 0, 0)));
            DMesh3 lineSnapped = SolidBooleanPipeline.Snapped(line, 1.0, out int lineMoved);
            Assert.Equal(3, lineMoved);
            Assert.False(MeshRepairMetrics.HasNewSelfIntersections(line, lineSnapped));

            var tool = ScenarioParts.Box(new Vector3d(5, 5, 5), new Vector3d(15, 15, 15));
            var p = new SolidBooleanPipeline(input, tool, ExactMeshBoolean.Operations.Difference) { InputGrid = g };
            Assert.True(p.Compute(), p.Status + " " + p.Error);
            Assert.Equal(new[] { 0, 1 }, p.Report.InputsUsedUnsnapped);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
            var q = new SolidBooleanPipeline(input, tool, ExactMeshBoolean.Operations.Difference);
            Assert.True(q.Compute(), q.Error);
            Assert.Equal("", Invariance.Difference(q.Result, p.Result));
        }

        // a token that is cancelled before the check stops the join: no answer from it (the pipeline polls the token itself)
        [Fact]
        public void NewPairs_CancelledCheck_StopsTheJoin()
        {
            var soup = new DMesh3();
            Func<double, double, double, int> v = (x, y, z) => soup.AppendVertex(new Vector3d(x, y, z));
            soup.AppendTriangle(v(0, 0.6, 0), v(4, 0.4, 0), v(1, 0.9, 0));
            soup.AppendTriangle(v(0, 0.6, 0), v(1, 0.52, 0), v(4, 0.4, 0));
            DMesh3 snapped = SolidBooleanPipeline.Snapped(soup, 1.0, out _);
            using (var cts = new System.Threading.CancellationTokenSource()) {
                Assert.True(MeshRepairMetrics.HasNewSelfIntersections(soup, snapped, cts.Token));
                cts.Cancel();
                Assert.False(MeshRepairMetrics.HasNewSelfIntersections(soup, snapped, cts.Token));
            }
            // and through the pipeline: cancelled before Compute, the status is Cancelled
            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                var p = new SolidBooleanPipeline(BoxWithASpeck(), ScenarioParts.Box(new Vector3d(5, 5, 5), new Vector3d(15, 15, 15)), ExactMeshBoolean.Operations.Difference) { InputGrid = ScaleB(1, -6), Cancellation = cts.Token };
                Assert.False(p.Compute());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.Cancelled, p.Status);
            }
        }

        // a cancel wins over the thin-input refusal (review of #2216: the check of the snap is long, and a run cancelled in it that then
        // reported ThinInput hid the cancel; the order was the same without InputGrid)
        [Theory]
        [InlineData(0.0, SolidBooleanPipeline.ThinInputModes.Refuse)]
        [InlineData(0.0, SolidBooleanPipeline.ThinInputModes.TreatAsEmpty)]
        [InlineData(1.0 / 8192, SolidBooleanPipeline.ThinInputModes.Refuse)]
        [InlineData(1.0 / 8192, SolidBooleanPipeline.ThinInputModes.TreatAsEmpty)]
        public void CancelledRun_WithAThinInput_IsCancelled(double grid, SolidBooleanPipeline.ThinInputModes mode)
        {
            DMesh3 slab = ScenarioParts.Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1e-3));       // thinner than MinThickness
            DMesh3 solid = ScenarioParts.Box(new Vector3d(2, 0, 0), new Vector3d(3, 1, 1));
            using (var cts = new System.Threading.CancellationTokenSource()) {
                // not cancelled: the refusal (Refuse) or the run (TreatAsEmpty)
                var control = new SolidBooleanPipeline(slab, solid, ExactMeshBoolean.Operations.Union) { InputGrid = grid, MinThickness = 1e-2, ThinInputs = mode, Cancellation = cts.Token };
                Assert.Equal(mode != SolidBooleanPipeline.ThinInputModes.Refuse, control.Compute());
                Assert.Equal(mode == SolidBooleanPipeline.ThinInputModes.Refuse ? SolidBooleanPipeline.PipelineStatus.ThinInput : SolidBooleanPipeline.PipelineStatus.Success, control.Status);
                cts.Cancel();
                var p = new SolidBooleanPipeline(slab, solid, ExactMeshBoolean.Operations.Union) { InputGrid = grid, MinThickness = 1e-2, ThinInputs = mode, Cancellation = cts.Token };
                Assert.False(p.Compute());
                Assert.Equal(SolidBooleanPipeline.PipelineStatus.Cancelled, p.Status);
                Assert.Null(p.Result);
            }
        }

        // the metric: a pair counts as there before only where both triangles are non-degenerate before; a collinear triangle
        // lying in another one that the snap opens into a triangle through it is a new pair; a pair that did not move is never new
        [Fact]
        public void NewPairs_DegenerateBefore_CountsAsNew()
        {
            var before = new DMesh3();
            int a = before.AppendVertex(new Vector3d(0, 0, 0)), b = before.AppendVertex(new Vector3d(4, 0, 0)), c = before.AppendVertex(new Vector3d(0, 4, 0));
            int d = before.AppendVertex(new Vector3d(1, 1, 0)), e = before.AppendVertex(new Vector3d(2, 1, 0)), f = before.AppendVertex(new Vector3d(3, 1, 0));
            before.AppendTriangle(a, b, c);
            before.AppendTriangle(d, e, f);
            var after = new DMesh3(before);
            after.SetVertex(e, new Vector3d(2, 1, 1));
            after.SetVertex(f, new Vector3d(3, 1, -1));
            Assert.True(MeshRepairMetrics.HasNewSelfIntersections(before, after));
            Assert.False(MeshRepairMetrics.HasNewSelfIntersections(after, after));
            Assert.False(MeshRepairMetrics.HasNewSelfIntersections(after, new DMesh3(after)));
        }
    }
}
