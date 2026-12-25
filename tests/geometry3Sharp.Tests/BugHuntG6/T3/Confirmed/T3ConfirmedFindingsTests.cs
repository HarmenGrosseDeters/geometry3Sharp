using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T3.Confirmed
{
    /// <summary>
    /// Minimal deterministic red tests for Bug Hunt Wave T3 confirmed findings (F01-F10),
    /// ordered strictly by how easily ordinary input hits each bug (easiest first).
    /// Every test asserts the documented contract or basic geometric/side-output soundness
    /// and currently FAILS (RED) on origin/master.
    /// </summary>
    public class T3ConfirmedFindingsTests
    {
        // =========================================================================
        // F01 (Easiest): Remesher permanently pins 100% of newly split vertices along
        // any 1-edge feature/boundary span between pinned corners, and skips curve projection.
        // Found by: Reading (verified on TrivialBox3Generator + ConstrainVtxSpanTo).
        // =========================================================================
        [Fact]
        public void F01_Remesher_SplitBetweenPinnedCorners_PinsAllNewCreaseVerticesAndSkipsCurveProjection()
        {
            // Part A: Standard 12-triangle coarse box + PreserveBoundaryAndFeatures(rem, 30)
            var boxGen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)) };
            boxGen.Generate();
            DMesh3 box = boxGen.MakeDMesh();
            int cornerCount = box.VertexCount; // 8 corners

            var rem = new Remesher(box);
            MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30.0);
            rem.SetTargetEdgeLength(0.5);
            rem.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(box)));
            for (int p = 0; p < 3; ++p)
                rem.BasicRemeshPass();

            int newCreasePinned = 0;
            int newCreaseWithCurveTarget = 0;
            foreach (int vid in box.VertexIndices()) {
                if (vid < cornerCount) continue;
                VertexConstraint vc = rem.Constraints.GetVertexConstraint(vid);
                if (vc.Fixed) newCreasePinned++;
                if (vc.Target != null) newCreaseWithCurveTarget++;
            }

            // Part B: 2-vertex curved ConstrainVtxSpanTo (quarter-circle arc of radius 1)
            DMesh3 arcMesh = new DMesh3();
            int v0 = arcMesh.AppendVertex(new Vector3d(1, 0, 0));
            int v1 = arcMesh.AppendVertex(new Vector3d(0, 1, 0));
            int v2 = arcMesh.AppendVertex(new Vector3d(0, 0, 0));
            arcMesh.AppendTriangle(v0, v1, v2);

            var arcCurve = new DCurve3();
            for (int k = 0; k <= 32; ++k) {
                double th = 0.5 * Math.PI * k / 32.0;
                arcCurve.AppendVertex(new Vector3d(Math.Cos(th), Math.Sin(th), 0));
            }
            var remArc = new Remesher(arcMesh);
            MeshConstraintUtil.ConstrainVtxSpanTo(remArc, new[] { v0, v1 }, new DCurveProjectionTarget(arcCurve));
            remArc.SetTargetEdgeLength(0.3);
            remArc.EnableSmoothing = false;
            remArc.BasicRemeshPass();

            double maxDistFromArc = 0.0;
            foreach (int vid in arcMesh.VertexIndices()) {
                if (vid <= v2) continue;
                Vector3d p = arcMesh.GetVertex(vid);
                // Any vertex split along the constrained span (v0, v1) must lie on the unit circle arc, not the straight chord!
                if (remArc.Constraints.HasVertexConstraint(vid)) {
                    double err = Math.Abs(p.Length - 1.0);
                    if (err > maxDistFromArc) maxDistFromArc = err;
                }
            }

            Assert.True(newCreasePinned == 0 && newCreaseWithCurveTarget > 0 && maxDistFromArc < 1e-2,
                $"F01: split vertices along 1-edge feature spans between pinned corners were permanently pinned " +
                $"(box12: newCreasePinned={newCreasePinned}, newCreaseWithCurveTarget={newCreaseWithCurveTarget}; " +
                $"curved ConstrainVtxSpanTo maxDistFromArc={maxDistFromArc:F4}, expected < 0.01).");
        }

        // =========================================================================
        // F02: MeshConstraintUtil.PreserveBoundaryAndFeatures(RegionRemesher, ...)
        // overwrites RegionRemesher's locked border constraints, tearing open BaseMesh
        // while BackPropropagate() returns true.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F02_RegionRemesher_PreserveBoundaryAndFeatures_ClobbersLockedBorderAndTearsOpenBaseMesh()
        {
            DMesh3 box = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 4), div: 4);
            var regionTris = new List<int>();
            foreach (int tid in box.TriangleIndices()) {
                Vector3d n = box.GetTriNormal(tid);
                if (n.z > 0.5 || n.y < -0.5)
                    regionTris.Add(tid);
            }

            var rr = new RegionRemesher(box, regionTris.ToArray());
            MeshConstraintUtil.PreserveBoundaryAndFeatures(rr, 30.0);
            rr.SetTargetEdgeLength(0.4);
            rr.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(box)));
            for (int p = 0; p < 3; ++p)
                rr.BasicRemeshPass();
            bool ok = rr.BackPropropagate();

            var topo = T3IndependentOracle.AnalyzeTopology(box, new T3IndependentOracle.TriMeshData(box, false));
            Assert.True(ok && topo.IsClosedManifold && topo.OpenBoundaryEdges == 0 && topo.BowtieVertices == 0,
                $"F02: PreserveBoundaryAndFeatures(RegionRemesher) overwrote locked submesh border constraints; " +
                $"BackPropropagate()={ok}, IsClosedManifold={topo.IsClosedManifold}, openEdges={topo.OpenBoundaryEdges}, bowties={topo.BowtieVertices}.");
        }

        // =========================================================================
        // F03: RemeshQualityPass silently corrupts vertex colors/UVs/normals in
        // collapse_pass and move_pass (even though try_split explicitly preserves them).
        // Found by: Random campaign (Campaign_06 seed 36002, Campaign_10A seed 40108) + Reading.
        // =========================================================================
        [Fact]
        public void F03_RemeshQualityPass_Seed40108_CorruptsVertexColorContentOnCollapseAndRelocation()
        {
            var gc = T3RandomGenerator.Generate(40108, forceKind: T3RandomGenerator.ShapeKind.NeedleTriangleBox);
            DMesh3 reference = gc.Mesh;
            DMesh3 work = new DMesh3(reference);

            var qp = new RemeshQualityPass(work, reference) {
                MaxDeviation = gc.Diag * 0.02,
                TwoSided = true,
                PreventSelfIntersections = true,
                TargetMinAngleDegrees = 44.0
            };
            RemeshQualityResult res = qp.Compute();
            Assert.Equal(RemeshQualityStatus.Improved, res.Status);

            var cr = T3IndependentOracle.Verify(reference, work, new T3IndependentOracle.MethodExpectation {
                MethodName = "F03_RemeshQualityPass_Seed40108",
                CheckVertexColorsByContent = true,
                ColorTol = 0.08,
                CheckNormalAgreement = false
            });
            Assert.True(cr.Passed,
                $"F03 (seed 40108): RemeshQualityPass reported Improved (collapses={res.Collapses}, relocations={res.Relocations}, splits={res.Splits}) " +
                $"but silently corrupted vertex color content: {cr.Failure}");
        }

        // =========================================================================
        // F04: Reducer.FullProjectionPass() (default TargetProjectionMode.AfterRefinement)
        // silently moves open boundary vertices despite PreserveBoundaryShape=true and
        // creates exact self-intersections despite PreventSelfIntersections=true.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F04_Reducer_DefaultAfterRefinementProjection_BypassesPreserveBoundaryShapeAndSelfIntersectionGuard()
        {
            // Part A: Open mesh with default PreserveBoundaryShape = true and default ProjectionMode = AfterRefinement
            DMesh3 sheet = T3RandomGenerator.Generate(1, forceKind: T3RandomGenerator.ShapeKind.OpenSheetGrid, forceAttributes: false, forceUTM: false).Mesh;
            DMesh3 shiftedTarget = new DMesh3(sheet);
            MeshTransforms.Translate(shiftedTarget, new Vector3d(0, 0, 0.5));

            var bdryBefore = new Dictionary<int, Vector3d>();
            foreach (int vid in sheet.VertexIndices())
                if (sheet.IsBoundaryVertex(vid))
                    bdryBefore[vid] = sheet.GetVertex(vid);

            var redA = new Reducer(sheet) { PreserveBoundaryShape = true, PreventSelfIntersections = true };
            redA.SetProjectionTarget(MeshProjectionTarget.Auto(shiftedTarget));
            redA.ReduceToTriangleCount(30);

            double maxBdryMove = 0.0;
            foreach (var kv in bdryBefore) {
                if (sheet.IsVertex(kv.Key)) {
                    double d = sheet.GetVertex(kv.Key).Distance(kv.Value);
                    if (d > maxBdryMove) maxBdryMove = d;
                }
            }

            // Part B: Thin concentric hollow sphere with PreventSelfIntersections = true projected onto shifted mid-sphere
            DMesh3 shell = T3CheckerCalibrationTests.MakeSphere(1.0, 6);
            DMesh3 inner = T3CheckerCalibrationTests.MakeSphere(0.95, 6);
            inner.ReverseOrientation();
            MeshEditor.Append(shell, inner);
            DMesh3 midTarget = T3CheckerCalibrationTests.MakeSphere(0.975, 6);
            MeshTransforms.Translate(midTarget, new Vector3d(0, 0, 0.08));

            var redB = new Reducer(shell) { PreventSelfIntersections = true, PreventFoldOver = true };
            redB.SetProjectionTarget(MeshProjectionTarget.Auto(midTarget));
            redB.ReduceToTriangleCount(shell.TriangleCount - 40);
            var xings = T3IndependentOracle.CheckExactIntersections(new T3IndependentOracle.TriMeshData(shell, false), false);
            int totalXings = xings.CrossingPairs + xings.CoplanarOverlapPairs + xings.SharedEdgeOverlapPairs;

            Assert.True(maxBdryMove < 1e-12 && totalXings == 0,
                $"F04: Reducer default AfterRefinement projection bypassed guards: maxBdryMove={maxBdryMove:F4} (PreserveBoundaryShape=true), " +
                $"newExactIntersections={totalXings} (PreventSelfIntersections=true).");
        }

        // =========================================================================
        // F05: Reducer silently deletes EdgeConstraint.FullyConstrained edges and erases
        // their constraints when PreserveBoundaryShape flips collapse_to = a.
        // Found by: Random campaign (Campaign_01 seed 31032) + Reading.
        // =========================================================================
        [Fact]
        public void F05_Reducer_PreserveBoundaryShape_DeletesFullyConstrainedGroupBoundaryEdges()
        {
            DMesh3 sheet = new DMesh3(false, false, false, true);
            int nx = 6, ny = 4;
            int[,] gv = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix)
                for (int iy = 0; iy <= ny; ++iy)
                    gv[ix, iy] = sheet.AppendVertex(new Vector3d(ix, iy, 0));
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    int g = (ix < nx / 2) ? 1 : 2;
                    sheet.AppendTriangle(gv[ix, iy], gv[ix + 1, iy], gv[ix + 1, iy + 1], g);
                    sheet.AppendTriangle(gv[ix, iy], gv[ix + 1, iy + 1], gv[ix, iy + 1], g);
                }
            }

            DMesh3 input = new DMesh3(sheet);
            var cons = new MeshConstraints();
            MeshConstraintUtil.FixAllGroupBoundaryEdges(cons, sheet, bPinVertices: false);
            var fixedEdges = new List<Tuple<Vector3d, Vector3d>>();
            foreach (int eid in sheet.EdgeIndices()) {
                if (cons.HasEdgeConstraint(eid) && !cons.GetEdgeConstraint(eid).IsUnconstrained) {
                    Index2i ev = sheet.GetEdgeV(eid);
                    fixedEdges.Add(Tuple.Create(sheet.GetVertex(ev.a), sheet.GetVertex(ev.b)));
                }
            }

            var red = new Reducer(sheet) { PreserveBoundaryShape = true };
            red.SetExternalConstraints(cons);
            red.ReduceToTriangleCount(12);

            var cr = T3IndependentOracle.Verify(input, sheet, new T3IndependentOracle.MethodExpectation {
                MethodName = "F05_Reducer_FullyConstrained",
                ExactUnsplitEdges = fixedEdges,
                CheckGroupsByContent = true,
                GroupBorderMargin = 0.05
            });
            Assert.True(cr.Passed,
                $"F05: Reducer deleted FullyConstrained group-boundary edges when PreserveBoundaryShape flipped collapse_to=a: {cr.Failure}");
        }

        // =========================================================================
        // F06: RemeshQualityPass ignores EdgeRefineFlags (FullyConstrained / NoSplit /
        // NoCollapse) in Constraints, splitting FixEdges even between two Fixed vertices
        // and collapsing FullyConstrained crease edges.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F06_RemeshQualityPass_Constraints_SplitsAndCollapsesFullyConstrainedEdges()
        {
            // Part A: FixEdges marks edge FullyConstrained AND pins both endpoints, yet RemeshQualityPass splits it!
            DMesh3 boxA = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 4), div: 4);
            int va = -1, vb = -1;
            foreach (int v in boxA.VertexIndices()) {
                Vector3d p = boxA.GetVertex(v);
                if (Math.Abs(p.z - 4.0) < 1e-9 && Math.Abs(p.y) < 1e-9 && Math.Abs(p.x - 1.0) < 1e-9) va = v;
                if (Math.Abs(p.z - 4.0) < 1e-9 && Math.Abs(p.y) < 1e-9 && Math.Abs(p.x - 2.0) < 1e-9) vb = v;
            }
            int eabA = boxA.FindEdge(va, vb);
            Index2i opp = boxA.GetEdgeOpposingV(eabA);
            int vTop = Math.Abs(boxA.GetVertex(opp.a).z - 4.0) < 1e-9 ? opp.a : opp.b;
            boxA.SetVertex(vTop, new Vector3d(1.5, 0.04, 4.0)); // obtuse cap opposite eabA
            DMesh3 refA = new DMesh3(boxA);

            var consA = new MeshConstraints();
            MeshConstraintUtil.FixEdges(consA, boxA, new[] { eabA }); // FullyConstrained + va,vb Fixed
            consA.SetOrUpdateVertexConstraint(vTop, VertexConstraint.Pinned);
            var qpA = new RemeshQualityPass(boxA, refA) {
                MaxDeviation = 0.2, Constraints = consA, TargetMinAngleDegrees = 45.0,
                EnableCollapses = false, EnableFlips = false, EnableRelocation = false
            };
            RemeshQualityResult resA = qpA.Compute();
            bool splitTargetIntact = (boxA.FindEdge(va, vb) != DMesh3.InvalidID);

            // Part B: FullyConstrained crease edge (unpinned endpoints) is collapsed!
            DMesh3 boxB = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(4, 4, 4), div: 4);
            int ca = -1, cb = -1;
            foreach (int v in boxB.VertexIndices()) {
                Vector3d p = boxB.GetVertex(v);
                if (Math.Abs(p.z - 4.0) < 1e-9 && Math.Abs(p.y) < 1e-9 && Math.Abs(p.x - 1.0) < 1e-9) ca = v;
                if (Math.Abs(p.z - 4.0) < 1e-9 && Math.Abs(p.y) < 1e-9 && Math.Abs(p.x - 2.0) < 1e-9) cb = v;
            }
            boxB.SetVertex(cb, new Vector3d(1.04, 0.0, 4.0));
            DMesh3 refB = new DMesh3(boxB);
            int eabB = boxB.FindEdge(ca, cb);
            var consB = new MeshConstraints();
            foreach (int eid in boxB.EdgeIndices()) {
                Index2i et = boxB.GetEdgeT(eid);
                if (et.b != DMesh3.InvalidID && boxB.GetTriNormal(et.a).Dot(boxB.GetTriNormal(et.b)) < 0.5)
                    consB.SetOrUpdateEdgeConstraint(eid, eid == eabB ? EdgeConstraint.FullyConstrained : new EdgeConstraint(EdgeRefineFlags.NoFlip));
            }
            var qpB = new RemeshQualityPass(boxB, refB) {
                MaxDeviation = 0.2, Constraints = consB, TargetMinAngleDegrees = 45.0,
                EnableSplits = false, EnableFlips = false, EnableRelocation = false
            };
            RemeshQualityResult resB = qpB.Compute();
            bool collapseTargetIntact = (boxB.FindEdge(ca, cb) != DMesh3.InvalidID);

            Assert.True(splitTargetIntact && collapseTargetIntact,
                $"F06: RemeshQualityPass ignored EdgeConstraint.FullyConstrained: " +
                $"PartA(FixEdges) intact={splitTargetIntact} (splits={resA.Splits}, creaseIns={resA.CreaseInsertions}); " +
                $"PartB(FullyConstrained) intact={collapseTargetIntact} (collapses={resB.Collapses}, creaseRem={resB.CreaseRemovals}).");
        }

        // =========================================================================
        // F07: PartitionedReducer with Configure = r => r.PairCoincidentVertices = true
        // succeeds on serial fallback but crashes with misleading AggregateException
        // ("does not support edge constraints") when UsedPartition == true.
        // Found by: Random campaign (Campaign_02 seed 32016) + Reading.
        // =========================================================================
        [Fact]
        public void F07_PartitionedReducer_Seed32016_PairCoincidentVertices_CrashesOnlyWhenPartitioned()
        {
            DMesh3 sphere = T3CheckerCalibrationTests.MakeSphere(1.0, 5); // 192 tris
            var prSerial = new PartitionedReducer {
                MinTriangles = 1000, MaxThreads = 2,
                Configure = r => { r.PairCoincidentVertices = true; }
            };
            DMesh3 serialOut = prSerial.Reduce(sphere, 1e-3);
            Assert.False(prSerial.UsedPartition);
            Assert.True(serialOut.TriangleCount > 0);

            // Same valid mesh & Configure, only MinTriangles lowered so partitioning runs ->
            // must either succeed cleanly OR reject upfront consistently with ArgumentException in both paths,
            // NOT crash in worker threads with AggregateException("does not support edge constraints")!
            var prPart = new PartitionedReducer {
                MinTriangles = 50, MaxThreads = 2,
                Configure = r => { r.PairCoincidentVertices = true; }
            };
            Exception caught = Record.Exception(() => prPart.Reduce(sphere, 1e-3));
            Assert.True(caught == null,
                $"F07 (seed 32016): PartitionedReducer succeeded below MinTriangles but threw {caught?.GetType().Name} when partitioned: {caught?.Message}");
        }

        // =========================================================================
        // F08: CertifiedRemesher reports Status == Certified (Violations.Total == 0)
        // on an ordinary rotated thin box while emitting an output vertex floating
        // 0.0334 (> 3% of box size) off the input surface (btpi Cramer's-rule blow-up).
        // Found by: Reading + verified on random rotated boxes (seed 5506).
        // =========================================================================
        [Fact]
        public void F08_CertifiedRemesher_Seed5506_CertifiedResultContainsOffSurfaceVertex()
        {
            var rng = new Random(5506);
            DMesh3 box = T3CheckerCalibrationTests.MakeSubdividedBox(Vector3d.Zero, new Vector3d(2, 2, 0.3), div: 2);
            Vector3d ax = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1).Normalized;
            double ang = 17.3 + rng.NextDouble() * 300.0;
            Quaterniond q = new Quaterniond(ax, ang);
            foreach (int v in box.VertexIndices())
                box.SetVertex(v, q * box.GetVertex(v));

            double rMax = 0.25 + rng.NextDouble() * 0.6;
            double rho = 1.0 + rng.NextDouble() * 0.4;
            var op = new CertifiedRemesher { MaxBallRadius = rMax, RadiusEdgeBound = rho, MaxSamples = 2500 };
            op.Compute(box);

            Assert.Equal(CertifiedRemesher.ResultStatus.Certified, op.Status);
            Assert.Equal(0, op.Violations.Total);

            var inData = new T3IndependentOracle.TriMeshData(box, buildBvh: true);
            double maxVertexOffSurface = 0.0;
            int worstVid = -1;
            foreach (int vid in op.Result.VertexIndices()) {
                double d = Math.Sqrt(inData.ExactClosest(op.Result.GetVertex(vid)).DistSq);
                if (d > maxVertexOffSurface) { maxVertexOffSurface = d; worstVid = vid; }
            }

            Assert.True(maxVertexOffSurface < 1e-6,
                $"F08 (seed 5506): CertifiedRemesher returned Certified (Violations.Total=0, rMax={rMax:F4}) " +
                $"but vertex v{worstVid} lies {maxVertexOffSurface:G6} off the input surface (expected on-surface < 1e-6).");
        }

        // =========================================================================
        // F09: Remesher quality-flip override (flip_improves_poor) bypasses
        // PreventNormalFlips=true and EdgeFlipTolerance, rotating a triangle by 157 deg.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F09_Remesher_FlipImprovesPoor_BypassesPreventNormalFlipsAndEdgeFlipTolerance()
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0.5, 1.0, 0));
            int v3 = m.AppendVertex(new Vector3d(0.5, 0.05, 0.02)); // poor skinny triangle bent >150 deg from t0
            int t0 = m.AppendTriangle(v0, v1, v2);
            int t1 = m.AppendTriangle(v1, v0, v3);
            Vector3d n1Before = m.GetTriNormal(t1);

            var rem = new Remesher(m) {
                PreventNormalFlips = true,
                EdgeFlipTolerance = 0.5,
                MinTriangleQuality = 0.2,
                EnableSplits = false,
                EnableCollapses = false,
                EnableSmoothing = false,
                EnableFlips = true
            };
            rem.SetTargetEdgeLength(1.0);
            rem.BasicRemeshPass();

            bool flipped = (m.FindEdge(v2, v3) != DMesh3.InvalidID);
            double minDotWithOldT1 = 1.0;
            foreach (int tid in m.TriangleIndices()) {
                double d = m.GetTriNormal(tid).Dot(n1Before);
                if (d < minDotWithOldT1) minDotWithOldT1 = d;
            }

            Assert.True(!flipped && minDotWithOldT1 >= 0.5,
                $"F09: Remesher flipped edge despite PreventNormalFlips=true and EdgeFlipTolerance=0.5 " +
                $"(flipped={flipped}, minDotWithOldT1={minDotWithOldT1:F3}, ~157 deg flip).");
        }

        // =========================================================================
        // F10: RemeshQualityPass leaves interior bowtie vertices completely unguarded,
        // relocating a shared two-cone bowtie apex by ~0.40 and warping both lobes.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F10_RemeshQualityPass_UnguardedInteriorBowtieVertex_MovesSharedApex()
        {
            DMesh3 m = new DMesh3();
            int vApex = m.AppendVertex(Vector3d.Zero);
            int a0 = m.AppendVertex(new Vector3d(1, 0, 1));
            int a1 = m.AppendVertex(new Vector3d(0.99, 0.08, 1)); // skinny needle triangle at shared bowtie apex
            int a2 = m.AppendVertex(new Vector3d(-1, 1, 1));
            int a3 = m.AppendVertex(new Vector3d(-1, -1, 1));
            m.AppendTriangle(vApex, a1, a0);
            m.AppendTriangle(vApex, a2, a1);
            m.AppendTriangle(vApex, a3, a2);
            m.AppendTriangle(vApex, a0, a3);
            m.AppendTriangle(a0, a1, a2);
            m.AppendTriangle(a0, a2, a3);

            int b0 = m.AppendVertex(new Vector3d(1, 0, -1));
            int b1 = m.AppendVertex(new Vector3d(0, 1, -1));
            int b2 = m.AppendVertex(new Vector3d(-1, 0, -1));
            int b3 = m.AppendVertex(new Vector3d(0, -1, -1));
            m.AppendTriangle(vApex, b0, b1);
            m.AppendTriangle(vApex, b1, b2);
            m.AppendTriangle(vApex, b2, b3);
            m.AppendTriangle(vApex, b3, b0);
            m.AppendTriangle(b0, b3, b2);
            m.AppendTriangle(b0, b2, b1);

            Assert.True(m.IsBowtieVertex(vApex));
            DMesh3 refM = new DMesh3(m);
            var qp = new RemeshQualityPass(m, refM) {
                MaxDeviation = 0.5,
                TargetMinAngleDegrees = 45.0,
                CreaseAngleDegrees = 170.0 // smooth/non-crease bowtie junction
            };
            RemeshQualityResult res = qp.Compute();
            Assert.Equal(RemeshQualityStatus.Improved, res.Status);

            double apexMove = m.IsVertex(vApex) ? m.GetVertex(vApex).Distance(Vector3d.Zero) : double.PositiveInfinity;
            Assert.True(apexMove < 1e-9,
                $"F10: RemeshQualityPass moved unguarded interior bowtie vertex vApex by {apexMove:F4} (relocations={res.Relocations}).");
        }
    }
}
