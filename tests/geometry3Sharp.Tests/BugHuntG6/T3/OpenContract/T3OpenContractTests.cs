using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T3.OpenContract
{
    /// <summary>
    /// Open-contract questions surfaced by Bug Hunt Wave T3 and reviewed by the fresh
    /// adversarial doubter, ordered strictly by how easily ordinary input meets them
    /// (easiest first).
    /// </summary>
    public class T3OpenContractTests
    {
        // =========================================================================
        // OC01 (Easiest): All six in-place refiners (Reducer, Remesher, RemesherPro,
        // RegionRemesher, GuardedRemesh, RemeshQualityPass) keep HasVertexColors /
        // HasVertexUVs / HasVertexNormals == true while silently letting attribute
        // content drift by 0.25-0.90 across collapses, smoothing, and relocations
        // (unlike PartitionedReducer, which explicitly strips and documents dropping
        // attributes).
        // Found by: Calibration KA04 + Random campaign (50+ seeds across 6 classes).
        // =========================================================================
        [Fact]
        public void OC01_InPlaceRefiners_Seeds31008And40108_SilentVertexAttributeContentDriftWithoutStrippingOrDocs()
        {
            // Witness A: Reducer (seed 31008)
            var gcRed = T3RandomGenerator.Generate(31008, forceKind: T3RandomGenerator.ShapeKind.ThinPlate, forceAttributes: true, forceUTM: false);
            DMesh3 redWork = new DMesh3(gcRed.Mesh);
            var r = new Reducer(redWork) { MaxDeviation = gcRed.Diag * 0.02, PreventFoldOver = true };
            r.ReduceToTriangleCount(Math.Max(12, gcRed.Mesh.TriangleCount / 4));
            Assert.True(redWork.HasVertexColors && redWork.HasVertexUVs && redWork.HasVertexNormals);
            var crRed = T3IndependentOracle.Verify(gcRed.Mesh, redWork, new T3IndependentOracle.MethodExpectation {
                MethodName = "OC01_Reducer_Seed31008",
                CheckVertexColorsByContent = true, ColorTol = 0.10,
                CheckNormalAgreement = false, RequireNoNewCrossings = false
            });

            // Witness B: RemeshQualityPass (seed 40108)
            var gcQp = T3RandomGenerator.Generate(40108, forceKind: T3RandomGenerator.ShapeKind.NeedleTriangleBox);
            DMesh3 qpWork = new DMesh3(gcQp.Mesh);
            var qp = new RemeshQualityPass(qpWork, gcQp.Mesh) {
                MaxDeviation = gcQp.Diag * 0.02, TwoSided = true,
                PreventSelfIntersections = true, TargetMinAngleDegrees = 44.0
            };
            RemeshQualityResult qr = qp.Compute();
            Assert.Equal(RemeshQualityStatus.Improved, qr.Status);
            Assert.True(qpWork.HasVertexColors && qpWork.HasVertexUVs && qpWork.HasVertexNormals);
            var crQp = T3IndependentOracle.Verify(gcQp.Mesh, qpWork, new T3IndependentOracle.MethodExpectation {
                MethodName = "OC01_RemeshQualityPass_Seed40108",
                CheckVertexColorsByContent = true, ColorTol = 0.10,
                CheckNormalAgreement = false
            });

            Assert.True(crRed.Passed && crQp.Passed,
                $"OC01: in-place refiners kept HasVertexColors=true while silently drifting vertex colors: " +
                $"Reducer(seed 31008)=[{crRed.Failure}] | RemeshQualityPass(seed 40108)=[{crQp.Failure}]");
        }

        // =========================================================================
        // OC02: RemeshQualityPass.Constraints ignores EdgeRefineFlags (FullyConstrained,
        // NoSplit, NoCollapse), splitting FixEdges edges even between two Fixed vertices
        // and collapsing FullyConstrained crease edges.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void OC02_RemeshQualityPass_Constraints_IgnoresEdgeRefineFlagsOnFixEdgesAndFullyConstrained()
        {
            // Part A: FixEdges (FullyConstrained + both endpoints Fixed) gets split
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
            boxA.SetVertex(vTop, new Vector3d(1.5, 0.04, 4.0));
            DMesh3 refA = new DMesh3(boxA);

            var consA = new MeshConstraints();
            MeshConstraintUtil.FixEdges(consA, boxA, new[] { eabA });
            consA.SetOrUpdateVertexConstraint(vTop, VertexConstraint.Pinned);
            var qpA = new RemeshQualityPass(boxA, refA) {
                MaxDeviation = 0.2, Constraints = consA, TargetMinAngleDegrees = 45.0,
                EnableCollapses = false, EnableFlips = false, EnableRelocation = false
            };
            RemeshQualityResult resA = qpA.Compute();
            bool splitTargetIntact = (boxA.FindEdge(va, vb) != DMesh3.InvalidID);

            // Part B: FullyConstrained crease edge (unpinned endpoints) gets collapsed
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
                $"OC02: RemeshQualityPass.Constraints ignored EdgeRefineFlags: " +
                $"PartA(FixEdges) intact={splitTargetIntact} (splits={resA.Splits}, creaseIns={resA.CreaseInsertions}); " +
                $"PartB(FullyConstrained) intact={collapseTargetIntact} (collapses={resB.Collapses}, creaseRem={resB.CreaseRemovals}).");
        }

        // =========================================================================
        // OC03: RemeshQualityPass flips edges across triangle-group boundaries when
        // Constraints == null, silently rotating group borders on multi-group meshes.
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void OC03_RemeshQualityPass_WithoutConstraints_FlipsAcrossTriangleGroupBoundary()
        {
            DMesh3 m = new DMesh3(false, false, false, true);
            int v0 = m.AppendVertex(new Vector3d(-2, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(0, -0.3, 0));
            int v2 = m.AppendVertex(new Vector3d(+2, 0, 0));
            int v3 = m.AppendVertex(new Vector3d(0, +0.3, 0));
            m.AppendTriangle(v0, v1, v2, 1);
            m.AppendTriangle(v0, v2, v3, 2);
            DMesh3 refM = new DMesh3(m);

            var qp = new RemeshQualityPass(m, refM) {
                MaxDeviation = 0.1,
                TargetMinAngleDegrees = 45.0,
                EnableCollapses = false, EnableSplits = false, EnableRelocation = false
            };
            RemeshQualityResult res = qp.Compute();
            bool groupBorderKept = (m.FindEdge(v0, v2) != DMesh3.InvalidID);
            Assert.True(groupBorderKept,
                $"OC03: RemeshQualityPass flipped triangle-group boundary edge (v0,v2) without Constraints (status={res.Status}, flips={res.Flips}).");
        }

        // =========================================================================
        // OC04: Reducer default AfterRefinement projection (FullProjectionPass) moves
        // open boundary vertices despite PreserveBoundaryShape=true and creates exact
        // self-intersections despite PreventSelfIntersections=true when projecting onto
        // an external/non-matching target (unlike MaxDeviation, those two properties do
        // not disclaim AfterRefinement projection).
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void OC04_Reducer_DefaultAfterRefinementProjection_UnguardedAgainstPreserveBoundaryShapeAndSelfIntersections()
        {
            DMesh3 sheet = T3RandomGenerator.Generate(1, forceKind: T3RandomGenerator.ShapeKind.OpenSheetGrid, forceAttributes: false, forceUTM: false).Mesh;
            DMesh3 shiftedTarget = new DMesh3(sheet);
            MeshTransforms.Translate(shiftedTarget, new Vector3d(0, 0, 0.5));

            var bdryBefore = new Dictionary<int, Vector3d>();
            foreach (int vid in sheet.VertexIndices())
                if (sheet.IsBoundaryVertex(vid))
                    bdryBefore[vid] = sheet.GetVertex(vid);

            var red = new Reducer(sheet) { PreserveBoundaryShape = true, PreventSelfIntersections = true };
            red.SetProjectionTarget(MeshProjectionTarget.Auto(shiftedTarget));
            red.ReduceToTriangleCount(30);

            double maxBdryMove = 0.0;
            foreach (var kv in bdryBefore) {
                if (sheet.IsVertex(kv.Key)) {
                    double d = sheet.GetVertex(kv.Key).Distance(kv.Value);
                    if (d > maxBdryMove) maxBdryMove = d;
                }
            }

            Assert.True(maxBdryMove < 1e-12,
                $"OC04: Reducer default AfterRefinement projection moved open boundary vertices by {maxBdryMove:F4} despite PreserveBoundaryShape=true.");
        }

        // =========================================================================
        // OC05: RemeshQualityPass without Constraints relocates smooth/non-crease
        // interior bowtie vertices within MaxDeviation rather than auto-pinning them
        // (unlike Reducer, which explicitly pins bowtie vertices automatically).
        // Found by: Reading.
        // =========================================================================
        [Fact]
        public void OC05_RemeshQualityPass_WithoutConstraints_RelocatesNonCreaseInteriorBowtieVertex()
        {
            DMesh3 m = new DMesh3();
            int vApex = m.AppendVertex(Vector3d.Zero);
            int a0 = m.AppendVertex(new Vector3d(1, 0, 1));
            int a1 = m.AppendVertex(new Vector3d(0.99, 0.08, 1));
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
                CreaseAngleDegrees = 170.0
            };
            RemeshQualityResult res = qp.Compute();
            Assert.Equal(RemeshQualityStatus.Improved, res.Status);

            double apexMove = m.IsVertex(vApex) ? m.GetVertex(vApex).Distance(Vector3d.Zero) : double.PositiveInfinity;
            Assert.True(apexMove < 1e-9,
                $"OC05: RemeshQualityPass relocated non-crease interior bowtie vertex vApex by {apexMove:F4} (relocations={res.Relocations}).");
        }
    }
}
