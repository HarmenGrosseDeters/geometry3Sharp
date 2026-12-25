using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T3.Confirmed
{
    /// <summary>
    /// Minimal deterministic red tests for Bug Hunt Wave T3 confirmed findings (F01-F06),
    /// audited by an independent adversarial doubter under a strict public-docs-only barrier
    /// and ordered strictly by how easily ordinary input meets each defect (easiest first).
    /// Every test asserts a documented public contract and currently FAILS (RED) on origin/master.
    /// </summary>
    public class T3ConfirmedFindingsTests
    {
        // =========================================================================
        // F01 (Easiest): Remesher permanently pins 100% of newly split interior crease
        // vertices along any 1-edge feature span between pinned corners (and skips
        // curve projection on 2-vertex ConstrainVtxSpanTo spans).
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F01_Remesher_SplitBetweenPinnedCorners_PinsAllNewCreaseVerticesAndSkipsCurveProjection()
        {
            // Part A: Standard 12-triangle coarse box + canonical PreserveBoundaryAndFeatures(rem, 30)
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
        // silently overwrites RegionRemesher's locked border constraints, tearing open
        // BaseMesh while BackPropropagate() returns true.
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
        // F03: Default Reducer (PreserveBoundaryShape = true) deletes EdgeConstraint.FullyConstrained
        // group-boundary edges and clears their constraints when PreserveBoundaryShape flips
        // collapse_to = a, directly violating EdgeConstraint's contract.
        // Found by: Random campaign (Campaign_01 seed 31032) + Reading.
        // =========================================================================
        [Fact]
        public void F03_Reducer_PreserveBoundaryShape_DeletesFullyConstrainedGroupBoundaryEdges()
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

            var cons = new MeshConstraints();
            MeshConstraintUtil.FixAllGroupBoundaryEdges(cons, sheet, bPinVertices: false);
            var origConstrainedEdgeIds = new List<int>();
            foreach (int eid in sheet.EdgeIndices()) {
                if (cons.HasEdgeConstraint(eid) && !cons.GetEdgeConstraint(eid).IsUnconstrained)
                    origConstrainedEdgeIds.Add(eid);
            }
            Assert.Equal(4, origConstrainedEdgeIds.Count);

            var red = new Reducer(sheet) { PreserveBoundaryShape = true };
            red.SetExternalConstraints(cons);
            red.ReduceToTriangleCount(12);

            int survivingConstrainedEdges = 0;
            foreach (int eid in origConstrainedEdgeIds) {
                if (sheet.IsEdge(eid) && cons.HasEdgeConstraint(eid) && !cons.GetEdgeConstraint(eid).IsUnconstrained)
                    survivingConstrainedEdges++;
            }

            Assert.True(survivingConstrainedEdges == origConstrainedEdgeIds.Count,
                $"F03: Reducer deleted FullyConstrained group-boundary edges when PreserveBoundaryShape flipped collapse_to=a: " +
                $"only {survivingConstrainedEdges}/{origConstrainedEdgeIds.Count} original FullyConstrained edges survived with their constraint intact.");
        }

        // =========================================================================
        // F04: Default CertifiedRemesher reports Status == Certified (Violations.Total == 0)
        // on an ordinary unit-scale rotated thin box (seed 5506) while emitting vertex v5
        // floating 0.03339 (>11% of box thickness) off the input surface.
        // Found by: Reading + verified on random rotated boxes (seed 5506).
        // =========================================================================
        [Fact]
        public void F04_CertifiedRemesher_Seed5506_CertifiedResultContainsOffSurfaceVertex()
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
                $"F04 (seed 5506): CertifiedRemesher returned Certified (Violations.Total=0, rMax={rMax:F4}) " +
                $"but vertex v{worstVid} lies {maxVertexOffSurface:G6} off the input surface (expected on-surface < 1e-6).");
        }

        // =========================================================================
        // F05: PartitionedReducer with Configure = r => r.PairCoincidentVertices = true
        // passes upfront scratch-reducer validation and succeeds below MinTriangles, but
        // crashes in worker threads with misleading AggregateException("does not support
        // edge constraints") once UsedPartition == true.
        // Found by: Random campaign (Campaign_02 seed 32016) + Reading.
        // =========================================================================
        [Fact]
        public void F05_PartitionedReducer_Seed32016_PairCoincidentVertices_InconsistentAggregateCrashWhenPartitioned()
        {
            DMesh3 sphere = T3CheckerCalibrationTests.MakeSphere(1.0, 5); // 192 tris

            var prSerial = new PartitionedReducer {
                MinTriangles = 1000, MaxThreads = 2,
                Configure = r => { r.PairCoincidentVertices = true; }
            };
            DMesh3 serialOut = null;
            Exception serialEx = Record.Exception(() => { serialOut = prSerial.Reduce(sphere, 1e-3); });

            var prPart = new PartitionedReducer {
                MinTriangles = 50, MaxThreads = 2,
                Configure = r => { r.PairCoincidentVertices = true; }
            };
            DMesh3 partOut = null;
            Exception partEx = Record.Exception(() => { partOut = prPart.Reduce(sphere, 1e-3); });

            // Either BOTH paths succeed cleanly, OR BOTH paths consistently refuse upfront with ArgumentException
            // (matching MaxDeviation / Constraints validation). Serial-succeeds + partitioned-AggregateException is broken.
            bool bothSucceeded = (serialEx == null && partEx == null && serialOut != null && partOut != null);
            bool bothRefusedUpfront = (serialEx is ArgumentException && partEx is ArgumentException);

            Assert.True(bothSucceeded || bothRefusedUpfront,
                $"F05 (seed 32016): PartitionedReducer handled PairCoincidentVertices inconsistently across MinTriangles: " +
                $"serial={(serialEx == null ? "ok(tris=" + serialOut.TriangleCount + ")" : serialEx.GetType().Name + ": " + serialEx.Message)} | " +
                $"partitioned={(partEx == null ? "ok(tris=" + partOut.TriangleCount + ")" : partEx.GetType().Name + ": " + partEx.Message)}.");
        }

        // =========================================================================
        // F06: Remesher quality-flip override (flip_improves_poor) bypasses
        // PreventNormalFlips = true and EdgeFlipTolerance = 0.5, rotating a non-flat
        // triangle (q ~ 0.124 >> 1e-6) by ~157 degrees.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void F06_Remesher_FlipImprovesPoor_BypassesPreventNormalFlipsAndEdgeFlipTolerance()
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0.5, 1.0, 0));
            int v3 = m.AppendVertex(new Vector3d(0.5, 0.05, 0.02)); // non-flat poor triangle (q ~ 0.124) bent >150 deg from t0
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
                $"F06: Remesher flipped edge despite PreventNormalFlips=true and EdgeFlipTolerance=0.5 " +
                $"(flipped={flipped}, minDotWithOldT1={minDotWithOldT1:F3}, ~157 deg flip).");
        }
    }
}
