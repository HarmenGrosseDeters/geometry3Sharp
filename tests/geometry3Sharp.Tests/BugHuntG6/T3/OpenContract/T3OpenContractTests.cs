using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T3.OpenContract
{
    /// <summary>
    /// Open-contract questions surfaced by Bug Hunt Wave T3, ordered strictly by
    /// how easily ordinary input meets them (easiest first).
    /// </summary>
    public class T3OpenContractTests
    {
        // =========================================================================
        // OC01 (Easiest): Reducer, Remesher, RemesherPro, RegionRemesher, and GuardedRemesh
        // leave HasVertexColors / HasVertexUVs / HasVertexNormals == true while silently
        // letting vertex attributes drift by 0.25-0.90 across collapses and smoothing
        // (unlike PartitionedReducer, which explicitly strips and documents dropping attributes).
        // Found by: Calibration KA04 + Random campaign (50+ seeds across 5 classes).
        // =========================================================================
        [Fact]
        public void OC01_ReducerAndRemesher_Seed31008_SilentVertexAttributeContentDriftWithoutStrippingOrDocs()
        {
            var gc = T3RandomGenerator.Generate(31008, forceKind: T3RandomGenerator.ShapeKind.ThinPlate, forceAttributes: true, forceUTM: false);
            DMesh3 input = gc.Mesh;
            DMesh3 reduced = new DMesh3(input);
            var r = new Reducer(reduced) { MaxDeviation = gc.Diag * 0.02, PreventFoldOver = true };
            r.ReduceToTriangleCount(Math.Max(12, input.TriangleCount / 4));

            Assert.True(reduced.HasVertexColors && reduced.HasVertexUVs && reduced.HasVertexNormals);
            var cr = T3IndependentOracle.Verify(input, reduced, new T3IndependentOracle.MethodExpectation {
                MethodName = "OC01_Reducer_Seed31008",
                CheckVertexColorsByContent = true,
                ColorTol = 0.10,
                CheckNormalAgreement = false,
                RequireNoNewCrossings = false
            });
            Assert.True(cr.Passed,
                $"OC01 (seed 31008): Reducer kept HasVertexColors=true but vertex colors drifted far from surface field: {cr.Failure}");
        }

        // =========================================================================
        // OC02: RemeshQualityPass flips edges across triangle-group borders when
        // Constraints == null, silently rotating group boundaries on multi-group meshes.
        // Found by: Reading (Auditor A).
        // =========================================================================
        [Fact]
        public void OC02_RemeshQualityPass_WithoutConstraints_FlipsAcrossTriangleGroupBoundary()
        {
            // Planar 2-group diamond where diagonal (v0, v2) separates group 1 and group 2 and is a long diagonal of two skinny tris!
            DMesh3 m = new DMesh3(false, false, false, true);
            int v0 = m.AppendVertex(new Vector3d(-2, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(0, -0.3, 0));
            int v2 = m.AppendVertex(new Vector3d(+2, 0, 0));
            int v3 = m.AppendVertex(new Vector3d(0, +0.3, 0));
            m.AppendTriangle(v0, v1, v2, 1); // group 1 (y < 0)
            m.AppendTriangle(v0, v2, v3, 2); // group 2 (y > 0)
            DMesh3 refM = new DMesh3(m);

            var qp = new RemeshQualityPass(m, refM) {
                MaxDeviation = 0.1,
                TargetMinAngleDegrees = 45.0,
                EnableCollapses = false, EnableSplits = false, EnableRelocation = false
            };
            RemeshQualityResult res = qp.Compute();
            bool groupBorderKept = (m.FindEdge(v0, v2) != DMesh3.InvalidID);
            Assert.True(groupBorderKept,
                $"OC02: RemeshQualityPass flipped triangle-group boundary edge (v0,v2) without Constraints (status={res.Status}, flips={res.Flips}).");
        }

        // =========================================================================
        // OC03: CertifiedRemesher returns Uncertified on clean, well-separated multi-part
        // solids (Campaign_05 seed 35030: 4 parts -> 8 components, 68 open edges) because
        // RestrictedDelaunayRefinement gives up permanently on a single refused candidate point.
        // Found by: Random campaign (Campaign_05 seed 35030) + Reading (Auditor B).
        // =========================================================================
        [Fact]
        public void OC03_CertifiedRemesher_Seed35030_CleanMultiPartSolid_SpuriousUncertifiedRefusal()
        {
            var gc = T3RandomGenerator.Generate(35030, forceClosed: true, forceAttributes: false);
            var op = new CertifiedRemesher {
                MaxBallRadius = gc.Diag * 0.20,
                RadiusEdgeBound = 1.05,
                MaxSamples = 4000
            };
            op.Compute(gc.Mesh);

            Assert.True(op.Status == CertifiedRemesher.ResultStatus.Certified,
                $"OC03 (seed 35030): CertifiedRemesher refused clean 4-part closed manifold with Status={op.Status}, " +
                $"Violations={op.Violations.Total} (E={op.Violations.EdgeClause},A={op.Violations.ArcClause},C={op.Violations.CellClause}).");
        }
    }
}
