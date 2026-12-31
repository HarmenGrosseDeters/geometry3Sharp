using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using g3;
using gs;
using Xunit;
using H = geometry3Sharp.Tests.MetamorphicGapHelpers;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The conflict stage of MeshRoundingRepair (#2978): what it may not move, its limits, and that the operations which answer an unclean rounding with a
    /// step of their own keep their results (the review of PR #3243)
    /// </summary>
    public class MeshRoundingRepairTestsConflictLimits
    {
        static DMesh3 Input() { return SafeRoundingBoundTests.UtmCases().First(c => c.name == "Cluster k30 count 4 seed 0").mesh; }

        // the state with two crossings that the repair leaves without the stage, as a mesh of its own
        static DMesh3 State()
        {
            var op = new ExactMeshBoolean(Input(), new DMesh3(), ExactMeshBoolean.Operations.Union) { StrictRounding = true, RoundingConflictSearch = false };
            Assert.False(op.Compute());
            return new DMesh3(op.Rounding.Mesh, true);
        }

        static MeshRoundingRepair Repair(DMesh3 m, Action<MeshRoundingRepair> set = null, bool conflict = true)
        {
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, UlpFactor = 0, ConflictSearch = conflict };
            set?.Invoke(r);
            r.Apply();
            return r;
        }

        // the two vertices that the stage moves in State(), in id order
        static List<int> Moved()
        {
            DMesh3 off = State(), on = State();
            Repair(off, conflict: false);
            Assert.Equal(1, Repair(on).ConflictMoves);
            List<int> moved = off.VertexIndices().Where(v => off.GetVertex(v) != on.GetVertex(v)).ToList();
            Assert.Equal(2, moved.Count);
            return moved;
        }

        static string Same(DMesh3 a, DMesh3 b, IEnumerable<int> vertices)
        {
            foreach (int v in vertices)
                if (a.IsVertex(v) != b.IsVertex(v) || (a.IsVertex(v) && a.GetVertex(v) != b.GetVertex(v)))
                    return "vertex " + v + " moved";
            return "";
        }

        [Fact]
        public void Default_OnlyWithStrictRounding()
        {
            DMesh3 m = State();
            Assert.False(new MeshRoundingRepair(m).ConflictSearch);
            Func<bool, bool?, ExactMeshBoolean> run = (strict, search) => {
                var op = new ExactMeshBoolean(Input(), new DMesh3(), ExactMeshBoolean.Operations.Union) { StrictRounding = strict };
                Assert.Null(op.RoundingConflictSearch);
                op.RoundingConflictSearch = search;
                Assert.Equal(!strict || search != false, op.Compute());
                return op;
            };
            Assert.Equal(1, run(true, null).Rounding.ConflictMoves);
            // without StrictRounding a result that is not clean is a success: the same mesh as before, unless asked for
            ExactMeshBoolean off = run(false, false), byDefault = run(false, null), on = run(false, true);
            Assert.False(byDefault.Rounding.ConflictSearch);
            Assert.True(on.Rounding.ConflictSearch);
            Assert.Equal("", Invariance.Difference(off.Result, byDefault.Result));
        }

        [Fact]
        public void ABoundaryVertex_IsNotMoved()
        {
            int searched = 0;
            foreach (int v in Moved())
                foreach (int t in State().VtxTrianglesItr(v).ToList()) {
                    DMesh3 off = State();
                    off.RemoveTriangle(t, false, false);
                    Assert.True(off.IsBoundaryVertex(v));
                    var on = new DMesh3(off, true);
                    List<int> rim = on.VertexIndices().Where(on.IsBoundaryVertex).ToList();
                    Assert.Contains(v, rim);
                    Repair(off, conflict: false);
                    if (Repair(on).ConflictSearchProposals > 0)
                        ++searched;
                    Assert.Equal("", Same(off, on, rim));
                }
            Assert.True(searched > 0, "the stage did not run");
        }

        [Fact]
        public void ABowtieVertex_IsNotMoved()
        {
            foreach (int v in Moved()) {
                DMesh3 m = State();
                // a small tetrahedron that hangs on v alone, outside of the solid (above it)
                double top = m.VertexIndices().Max(x => m.GetVertex(x).z), h = 1e-3 * MeshRepairMetrics.TriangleBounds(m).DiagonalLength;
                Vector3d c = m.GetVertex(v);
                int a = m.AppendVertex(new Vector3d(c.x - h, c.y - h, top + h)), b = m.AppendVertex(new Vector3d(c.x + h, c.y - h, top + h)), d = m.AppendVertex(new Vector3d(c.x, c.y + h, top + h));
                Assert.True(m.AppendTriangle(v, b, a) >= 0 && m.AppendTriangle(v, d, b) >= 0 && m.AppendTriangle(v, a, d) >= 0 && m.AppendTriangle(a, b, d) >= 0);
                Assert.True(m.IsBowtieVertex(v));
                DMesh3 off = new DMesh3(m), on = new DMesh3(m);
                Repair(off, x => x.RemoveTinyComponents = false, false);
                MeshRoundingRepair r = Repair(on, x => x.RemoveTinyComponents = false);
                Assert.True(r.ConflictSearchProposals > 0);
                Assert.Equal("", Same(off, on, new[] { v }));
            }
        }

        [Fact]
        public void AnInsideOutComponent_IsNotSearched()
        {
            DMesh3 m = State();
            m.ReverseOrientation();
            MeshRoundingRepair r = Repair(m);
            Assert.True(r.RemainingIntersections > 0);
            Assert.Equal(0, r.ConflictMoves);
            Assert.Equal(0, r.ConflictSearchProposals);
        }

        // (#2641) the same surface as the wall of a cavity: negative volume, but as it should be
        [Fact]
        public void ACavity_IsSearched()
        {
            DMesh3 m = State();
            m.ReverseOrientation();
            AxisAlignedBox3d b = m.CachedBounds;
            b.Expand(1e-3 * b.DiagonalLength);
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(b) }.Generate().MakeDMesh());
            MeshRoundingRepair r = Repair(m);
            Assert.True(r.ConflictSearchProposals > 0);
            Assert.True(r.ConflictMoves > 0);
            Assert.Equal(0, r.RemainingIntersections);
        }

        [Fact]
        public void TheEvaluationsPerCrossing_AreCapped()
        {
            MeshRoundingRepair r = Repair(State(), x => { x.ConflictEvaluationsPerDefect = 40; x.JointSampleTries = 0; });
            Assert.Equal(2, r.RemainingIntersections);
            Assert.InRange(r.ConflictSearchProposals, 1, 2 * 40);
            Assert.False(r.EvaluationLimitReached);
        }

        [Fact]
        public void TheSearchesWithoutAMove_AreCapped()
        {
            // two crossings that 40 evaluations each do not repair: the second one is not searched once the first has used up the cap
            MeshRoundingRepair r = Repair(State(), x => { x.ConflictEvaluationsPerDefect = 40; x.ConflictWastedProposals = 1; x.JointSampleTries = 0; });
            Assert.Equal(2, r.RemainingIntersections);
            Assert.InRange(r.ConflictSearchProposals, 1, 40);
        }

        // a cylinder with fan caps of k triangles; a small tetrahedron goes through one triangle of the upper cap, by far more than the bound
        static DMesh3 Fan(int k)
        {
            var m = new DMesh3();
            for (int z = 0; z < 2; ++z)
                for (int i = 0; i < k; ++i)
                    m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / k), Math.Sin(2 * Math.PI * i / k), z));
            int lo = m.AppendVertex(new Vector3d(0, 0, 0)), up = m.AppendVertex(new Vector3d(0, 0, 1));
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                m.AppendTriangle(i, j, k + j); m.AppendTriangle(i, k + j, k + i);
                m.AppendTriangle(lo, j, i); m.AppendTriangle(up, k + i, k + j);
            }
            double t = Math.PI / k, r = 0.2 / k;
            var c = new Vector3d(0.6 * Math.Cos(t), 0.6 * Math.Sin(t), 1);
            int a = m.AppendVertex(c + new Vector3d(r, 0, -r)), b = m.AppendVertex(c + new Vector3d(0, r, -r)), d = m.AppendVertex(c + new Vector3d(-r, -r, -r)), e = m.AppendVertex(c + new Vector3d(0, 0, r));
            m.AppendTriangle(a, d, b); m.AppendTriangle(a, b, e); m.AppendTriangle(b, d, e); m.AppendTriangle(d, a, e);
            return m;
        }

        [Fact]
        public void TheScanOfAHub_StaysWithinThePairTests()
        {
            // every pair of two triangles at a hub is a test: without a limit within the scan the work grows with k squared (128 million tests at k = 16,000)
            const long budget = 200000;
            foreach (int k in new[] { 250, 1000, 4000 }) {
                Action<MeshRoundingRepair> set = x => { x.MaxDisplacement = 1e-9; x.MaxPairTests = budget; x.PairTestsMaxGrowth = 1; x.PairTestsMaxParts = 1; x.RemoveTinyComponents = false; };
                MeshRoundingRepair off = Repair(Fan(k), set, false), r = Repair(Fan(k), set);
                Assert.True(off.RemainingIntersections > 0);
                Assert.Equal(off.RemainingIntersections, r.RemainingIntersections);
                Assert.True(r.ExactPairTests > off.ExactPairTests, "the stage did not run");
                // (the joint sample stage has a budget of its own)
                Assert.InRange(r.ExactPairTests, 0, budget + budget / MeshRoundingRepair.JointSamplePairTestsDivisor + off.ExactPairTests);
                Assert.False(r.EvaluationLimitReached);
            }
        }

        [Fact]
        public void OneProposalOfTheJointSample_AtAHub_StaysWithinThePairTests()
        {
            // (each two of the hub's 1,000 triangles are a pair, about 500,000 tests for one proposal: the limit holds within it too)
            const int k = 1000, hub = 2 * k + 1, most = 5000;
            MeshRoundingRepair r = Repair(Fan(k), x => { x.MaxDisplacement = 1e-6; x.RemoveTinyComponents = false; }, false);
            var up = new[] { new KeyValuePair<int, Vector3d>(hub, r.Mesh.GetVertex(hub) + 0.5 * r.MaxLength * Vector3d.AxisZ) };
            long before = r.ExactPairTests;
            Assert.True(r.SampleForTests(up, 0, 100));
            Assert.True(r.ExactPairTests - before > 20 * most, "tests: " + (r.ExactPairTests - before));
            before = r.ExactPairTests;
            Assert.False(r.SampleForTests(up, 0, 100, most));
            Assert.InRange(r.ExactPairTests - before, 1, most);
        }

        // ---- the operations with an answer of their own ----

        static T Without<T>(Func<T> f)
        {
            MeshRoundingRepair.NoConflictSearchOnThisThread = true;
            try { return f(); } finally { MeshRoundingRepair.NoConflictSearchOnThisThread = false; }
        }

        // (the cure of the rounding leftovers, on by default (#4491), answers this input too)
        static readonly Action<ExactMeshBoolean> NoLeftoverCure = b => b.RoundingLeftoverCure = false;

        static SolidBooleanPipeline Pipeline(SolidBooleanPipeline.AutomaticStepModes? steps = null, Action<ExactMeshBoolean> configure = null)
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Input() }, ExactMeshBoolean.Operations.Union) { RepairOnRefusal = false, ConfigureBoolean = configure };
            if (steps != null)
                p.AutomaticSteps = steps.Value;
            p.Compute();
            return p;
        }

        [Fact]
        public void Pipeline_AnsweredByTheGrid_SameResultAsWithoutTheStage()
        {
            SolidBooleanPipeline off = Without(() => Pipeline()), on = Pipeline();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, off.Status);
            Assert.Contains(off.Report.Route, s => s.Name == "Grid");
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(off.Report.Route.Select(s => s.Name), on.Report.Route.Select(s => s.Name));
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        [Fact]
        public void Pipeline_WithoutTheGrid_IsAnsweredByTheStage_AfterTheFailure()
        {
            SolidBooleanPipeline off = Without(() => Pipeline(SolidBooleanPipeline.AutomaticStepModes.None, NoLeftoverCure)), on = Pipeline(SolidBooleanPipeline.AutomaticStepModes.None, NoLeftoverCure);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.BooleanFailed, off.Status);
            Assert.True(on.Status == SolidBooleanPipeline.PipelineStatus.Success, on.Error);
            Assert.Equal("", on.Error ?? "");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, false));
            Assert.True(on.Result.IsClosed());
            SolidBooleanRouteStep step = on.Report.Route.Single(s => s.Name == "ConflictSearch");
            Assert.Contains("RoundingNotClean", step.Reason);
            Assert.DoesNotContain("failed too", step.Change);
            // where that run fails too, the first failure is the result
            step = off.Report.Route.Single(s => s.Name == "ConflictSearch");
            Assert.Contains("failed too", step.Change);
            Assert.Contains("2 intersecting pairs", off.Error);
            Assert.Null(off.Result);
            // used twice: the same
            var first = new DMesh3(on.Result);
            Assert.True(on.Compute());
            Assert.Equal("", Invariance.Difference(first, on.Result));
        }

        [Fact]
        public void Pipeline_TheLastRunFailsInAnotherWay_TheFirstFailureIsTheResult()
        {
            // the second run stops at a budget of one piece: its status, error and report are not those of the call
            int booleans = 0;
            SolidBooleanPipeline p = Pipeline(SolidBooleanPipeline.AutomaticStepModes.None, b => { NoLeftoverCure(b); if (++booleans > 1) b.MaxPieces = 1; });
            Assert.Equal(2, booleans);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.BooleanFailed, p.Status);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, p.BooleanStatus);
            Assert.Contains("2 intersecting pairs", p.Error);
            Assert.Null(p.Result);
            Assert.Null(p.ResultProvenance);
            SolidBooleanRouteStep step = p.Report.Route.Single(s => s.Name == "ConflictSearch");
            Assert.Contains("failed too", step.Change);
            Assert.Contains("BudgetExceeded", step.Change);
            SolidBooleanPipeline off = Without(() => Pipeline(SolidBooleanPipeline.AutomaticStepModes.None, NoLeftoverCure));
            Assert.Equal(off.Error, p.Error);
            // (the report is the one of the first run: every field but the times)
            foreach (System.Reflection.FieldInfo f in typeof(SolidBooleanReport).GetFields().Where(f => f.FieldType.IsValueType && f.Name.EndsWith("Milliseconds") == false))
                Assert.True(Equals(f.GetValue(off.Report), f.GetValue(p.Report)), f.Name);
            // (and the advice, with the counts and the place of the first rounding)
            Func<SolidBooleanPipeline, string> advice = q => string.Join("\n", q.Report.Remediations.Select(r => r.ActionId + " " + r.TargetInput + " " + r.HasWitnessPoint + " " + r.WitnessPoint + " "
                + string.Join(",", r.Metrics.Where(m => m.Key.EndsWith("ms") == false)) + " " + string.Join(",", r.ParameterDelta)));
            Assert.Contains("[remaining_intersections, 2]", advice(off));
            Assert.Equal(advice(off), advice(p));
        }

        [Fact]
        public void Pipeline_AfterTheFallback_TheLastRunUsesTheInputsAsSolidsToo()
        {
            // the tool: a small box without one triangle in the middle of the input. The sheet role refuses it, the Fallback closes it, the rounding leaves the crossings, and the
            // last run must not try the sheet role again
            DMesh3 input = Input();
            AxisAlignedBox3d b = input.GetBounds();
            double h = 0.02 * b.MaxDim;
            DMesh3 tool = new TrivialBox3Generator { Box = new Box3d(b.Center, new Vector3d(h, h, h)) }.Generate().MakeDMesh();
            tool.RemoveTriangle(0);
            var p = new SolidBooleanPipeline(input, tool, ExactMeshBoolean.Operations.Difference) {
                RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None, InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(new[] { "SheetRole", "Fallback", "InputRepair", "ConflictSearch", "InputRepair" }, p.Report.Route.Select(s => s.Name));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result, false));
            Assert.True(p.Result.IsClosed());
        }

        [Fact]
        public void Pipeline_TheOffsetOfAnOpenSheet_HasTheStageInTheLastRunOnly()
        {
            // the offset that thickens an open sheet answers a refusal in the pipeline's first run without its own last run (MeshMiteredOffset.SkipConflictRun)
            DMesh3 input = Input();
            AxisAlignedBox3d b = input.GetBounds();
            double h = 0.02 * b.MaxDim;
            var sheet = new DMesh3();
            foreach (var (x, y) in new[] { (-h, -h), (h, -h), (h, h), (-h, h) })
                sheet.AppendVertex(b.Center + new Vector3d(x, y, 0));
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            var skipped = new List<bool>();
            var p = new SolidBooleanPipeline(input, sheet, ExactMeshBoolean.Operations.Union) {
                RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None, InputRepair = SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet, OpenSheetHalfThickness = h / 4,
                SheetOffsetSetupForTests = m => skipped.Add(m.SkipConflictRun)
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Contains(p.Report.Route, s => s.Name == "ConflictSearch");
            Assert.Equal(new[] { true, false }, skipped);
        }

#if NET    // (ExactCodeAnalyzerTests.RepoRoot is in the net10.0 project only)
        [Fact]
        public void EveryOperationThatBuildsABoolean_DecidesOnTheStage()
        {
            // an operation that goes on from an unclean union in its own way must not take the default (true): its successful results would change
            // (docs/internal/design/SAFE_ROUNDING.md 9.2, "Where it runs"). A new caller in mesh_ops sets RoundingConflictSearch, has SafeRounding = false, or is added here
            // with the reason
            var byDefault = new SortedDictionary<string, int>(StringComparer.Ordinal) {
                { "ExactMeshBoolean.cs", 3 },               // the batch entry points: direct calls
                { "ExactMeshBoolean.Input.cs", 3 },         // the orientation check and OrientedByNesting (nest_input, an arrangement only) and Resolve, a direct call
                { "LazyExactMesh.cs", 5 },                  // direct calls
                { "ExactMeshPartition.cs", 1 },             // no mesh output
                { "ExactMeshSweptVolume.Builder.cs", 2 },   // an unclean union is the failure of the call
                { "ExactMeshSweptVolume.Rotation.cs", 1 },  // new with these cures, so no earlier result changes; not strict, so the stage itself does not run, and the end is checked
                { "MeshRobustRepairHollows.cs", 1 },        // an unclean cut is dropped, and the repair goes on with the result before it
                { "SolidBooleanPipeline.Batch.cs", 2 },     // set after ConfigureBoolean
                { "TetMeshFidelity.cs", 2 },                // only its volume is used; an unclean intersection gives NaN, and the wrap runs. The other is ExactMeshBoolean.Resolve with a cancel, a direct call too
                { "TetMeshFidelity.Solid.cs", 1 },          // only its parts and holes are counted and distances to it measured; an unclean union is the answer "not known"
            };
            var found = new SortedDictionary<string, int>(StringComparer.Ordinal);
            var off = new List<string>();
            foreach (string file in Directory.GetFiles(Path.Combine(ExactCodeAnalyzerTests.RepoRoot(), "mesh_ops"), "*.cs")) {
                string text = string.Join("\n", File.ReadAllLines(file).Where(l => l.TrimStart().StartsWith("//") == false)), name = Path.GetFileName(file);
                foreach (Match m in Regex.Matches(text, @"new ExactMeshBoolean\(")) {
                    // the statement, with its object initializer
                    int depth = 0, end = m.Index;
                    for (; end < text.Length && (text[end] != ';' || depth > 0); ++end)
                        depth += text[end] == '{' ? 1 : text[end] == '}' ? -1 : 0;
                    string statement = text.Substring(m.Index, end - m.Index);
                    if (statement.Contains("RoundingConflictSearch = false"))
                        off.Add(name);
                    else if (statement.Contains("RoundingConflictSearch = conflictRun") == false && Regex.IsMatch(statement, @"\bSafeRounding = false") == false)
                        found[name] = found.TryGetValue(name, out int n) ? n + 1 : 1;
                }
            }
            Assert.Equal(byDefault, found);
            off.Sort(StringComparer.Ordinal);
            Assert.Equal(new[] { "ExactMeshMinkowskiSum.PatchSweep.cs", "MeshConvexDecomposition.Merge.cs", "MeshRobustRepairCompletion.cs", "MeshRobustRepairExactResolve.cs", "MeshSheetExtension.cs" }, off);
        }
#endif

        [Fact]
        public void Pipeline_AnEmptyResultOfTheLastRun_IsRejected()
        {
            // on the last run a closed box that holds the whole input is subtracted: a clean result without a triangle
            int booleans = 0;
            DMesh3 big = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(1e8, 1e8, 1e8)) }.Generate().MakeDMesh();
            var p = new SolidBooleanPipeline(new List<DMesh3> { Input(), new DMesh3() }, ExactMeshBoolean.Operations.Difference) { RepairOnRefusal = false, AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None };
            p.ConfigureBoolean = b => { if (++booleans == 2) b.Meshes[1] = big; };
            Assert.False(p.Compute());
            Assert.Equal(2, booleans);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, p.BooleanStatus);
            Assert.Null(p.Result);
            Assert.Contains("its result is empty although the first input is not", p.Report.Route.Single(s => s.Name == "ConflictSearch").Change);
        }

        [Fact]
        public void Pipeline_ConfigureBooleanCanSwitchItOff()
        {
            SolidBooleanPipeline p = Pipeline(SolidBooleanPipeline.AutomaticStepModes.None, b => b.RoundingConflictSearch = false);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.BooleanFailed, p.Status);
        }

        [Fact]
        public void RobustRepair_SameResultAsWithoutTheStage()
        {
            Func<MeshRobustRepair> run = () => {
                var r = new MeshRobustRepair(Input()) { StrictRounding = true };
                r.Apply();
                return r;
            };
            MeshRobustRepair off = Without(run), on = run();
            Assert.Equal(off.ResultReason, on.ResultReason);
            Assert.Equal(off.ExactResolveReason, on.ExactResolveReason);
            Assert.False(on.ExactResolveRounding.ConflictSearch);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        // #3194, as MeshRoundingRepairTestsConflict
        static MeshMiteredOffset Offset(bool skip)
        {
            const int seed = 1040110;
            DMesh3 mesh = H.SeededSolid(seed, allowSlivers: false);
            double d = (0.03 + 0.03 * new Random(unchecked(seed * 3571 + 19)).NextDouble()) * H.TriBounds(mesh).DiagonalLength;
            var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = 4.0, MaxPieces = 1500000, SkipConflictRun = skip };
            op.Compute();
            return op;
        }

        // an input with an edge below the resolution also gets the run with such edges collapsed (#2363); where it refuses too (this edge), the last run still follows
        [Fact]
        public void MiteredOffset_TheStageRunsAfterTheCollapseRun()
        {
            MeshMiteredOffset op = Offset(false);
            var m = new DMesh3(op.Mesh);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(7, out _, 1e-9));
            op.Mesh = m;
            bool cleanBefore = true;
            op.ConflictRunSetupForTests = () => cleanBefore = op.RoundingClean;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.NeedleRuns);
            Assert.Equal(1, op.ConflictRuns);
            Assert.False(cleanBefore);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
        }

        // a contact was left, not only degenerate triangles: the last run keeps the retry orders of the caller
        [Fact]
        public void MiteredOffset_AContactLeft_TheLastRunKeepsTheRetryOrders()
        {
            MeshMiteredOffset op = Offset(true);
            op.SkipConflictRun = false;
            op.RepairRetryOrders = 3;
            var last = new HashSet<int>();
            op.BooleanCreatedHook = b => { if (op.ConflictRuns > 0) last.Add(b.RoundingRetryOrders); };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(new[] { 3 }, last);
            // the next offset of the same instance has only a degenerate triangle left: what the one before left does not count
            last.Clear();
            op.Mesh = MeshMiteredOffsetDegenerateLeftTests.Block(22300);
            op.Mode = MeshMiteredOffset.OffsetModes.Inward;
            op.Distance = 0.005 * op.Mesh.CachedBounds.DiagonalLength;
            op.BooleanCreatedHook = b => { if (op.ConflictRuns > 0) last.Add(b.RoundingRetryOrders); else b.RoundingRetryOrders = 0; };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(new[] { 0 }, last);
        }

        [Fact]
        public void MiteredOffset_TheStageIsALastRunOfItsOwn()
        {
            MeshMiteredOffset op = Offset(false), skipped = Offset(true);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(1, op.ConflictRuns);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, skipped.Status);
            Assert.Equal(0, skipped.ConflictRuns);
            Assert.Contains("1 contacts made by the rounding left", skipped.Error);
            // where that run fails in another way (here: at a budget of one piece), the refusal of the runs before is the one reported
            op.ConflictRunSetupForTests = () => op.MaxPieces = 1;
            Assert.False(op.Compute());
            Assert.Equal(1, op.ConflictRuns);
            Assert.Null(op.Result);
            Assert.Equal(skipped.Status, op.Status);
            Assert.Equal(skipped.Error, op.Error);
            op.MaxPieces = skipped.MaxPieces;
            // an offset that succeeds has no such run
            op.Mesh = DegenerateFamilies.Sphere(4);
            op.Distance = 0.01;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.ConflictRuns);
        }
    }
}
