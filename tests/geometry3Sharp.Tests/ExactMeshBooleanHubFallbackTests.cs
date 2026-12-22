using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // #2230: a fan cap whose corners were snapped to a grid has thousands of small coplanar groups at its hub. The path choice then
    // falls back ("every plane put up") and every proxy queried the whole star of its hub, quadratic in the degree (65 s at 32k
    // triangles). A fallback caused by the planes of hub triangles now takes the legacy pair path (same arrangement; the pair diagnostics may differ); a fallback
    // from planes two meshes share keeps putting every plane up.
    public class ExactMeshBooleanHubFallbackTests
    {
        const double Grid = 1.0 / 16384;     // the InputGrid of the pipeline's grid step

        // a rotated fan-capped cylinder (radius 0.5, height 1) and a box cutting its rim, both snapped to the grid (grid 2^k keeps
        // the structure under power-of-two frames, so the frames of Similarity that are exact give the same decisions)
        static List<DMesh3> Inputs(int slices, Similarity sim)
        {
            DMesh3 cyl = new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = slices }.Generate().MakeDMesh();
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37);      // (degrees: up to 2026-12 this passed radians, a tilt of 0.65 degrees)
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(q * new Vector3d(0.7, 0, 0.1), new Vector3d(0.3, 0.2, 0.2)) }.Generate().MakeDMesh();
            foreach (DMesh3 m in new[] { cyl, box }) {
                for (int v = 0; v < m.MaxVertexID; ++v) {
                    if (!m.IsVertex(v))
                        continue;
                    Vector3d p = m == cyl ? q * m.GetVertex(v) : m.GetVertex(v);
                    p = new Vector3d(Math.Round(p.x / Grid) * Grid, Math.Round(p.y / Grid) * Grid, Math.Round(p.z / Grid) * Grid);
                    m.SetVertex(v, sim.Apply(p));
                }
            }
            return new List<DMesh3> { cyl, box };
        }

        static ExactMeshBoolean Run(int slices, Similarity sim = null, bool oldBehaviour = false)
        {
            List<DMesh3> inputs = Inputs(slices, sim ?? Similarity.Identity);
            ExactMeshArrangement.NoHubFallbackToLegacyOnThisThread = oldBehaviour;
            try {
                var op = new ExactMeshBoolean(inputs[0], inputs[1], Ops.Difference) { StrictRounding = true };
                op.Compute();
                return op;
            } finally {
                ExactMeshArrangement.NoHubFallbackToLegacyOnThisThread = false;
            }
        }

        [Fact]
        public void SnappedFan_FallbackFromHubTriangles_TakesTheLegacyPath()
        {
            ExactMeshBoolean op = Run(2000);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            Assert.True(op.Counts.ContainsKey("path_choice_fallback_hub"));
            Assert.Equal(1, op.Counts["path_choice_fallback"]);
            Assert.Equal(1, op.Counts["path_choice_fallback_hub"]);
            Assert.Equal(0, op.Counts["path_choice_early_exit"]);
            Assert.False(op.Arrangement.UsedLinearCoplanarPairs);
            Assert.True(op.Arrangement.SelfJoinHubs >= 2);          // (the hub-star join of the legacy path ran)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
        }

        [Fact]
        public void SnappedFan_ResultIsBitIdenticalToPuttingEveryPlaneUp()
        {
            ExactMeshBoolean now = Run(2000);
            ExactMeshBoolean old = Run(2000, null, oldBehaviour: true);
            Assert.True(old.Arrangement.UsedLinearCoplanarPairs);   // (the old behaviour, reachable for the comparison)
            Assert.Equal(old.Result.TriangleCount, now.Result.TriangleCount);
            Assert.Equal("", Invariance.Difference(old.Result, now.Result));
            Assert.Equal(old.Counts["pieces"], now.Counts["pieces"]);
            Assert.Equal(old.Counts["intersecting_pairs"], now.Counts["intersecting_pairs"]);
        }

        [Fact]
        public void SnappedFan_EveryExactFrame_GivesTheSameResultBitForBit()
        {
            ExactMeshBoolean op0 = Run(2000);
            int exact = 0;
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact)
                    continue;
                exact++;
                ExactMeshBoolean op = Run(2000, sim);
                Assert.True(op.Status == ExactMeshBoolean.BooleanStatus.Success, sim.Name);
                Assert.Equal(1, op.Counts["path_choice_fallback_hub"]);
                Assert.Equal("", Invariance.Difference(op0.Result, Invariance.MappedBack(op.Result, sim)));
            }
            Assert.True(exact >= 3);
        }

        [Fact]
        public void ReusedInstance_GivesTheSame()
        {
            List<DMesh3> inputs = Inputs(2000, Similarity.Identity);
            var op = new ExactMeshBoolean(inputs[0], inputs[1], Ops.Difference) { StrictRounding = true };
            Assert.True(op.Compute());
            DMesh3 first = op.Result;
            Assert.True(op.Compute());
            Assert.Equal(1, op.Counts["path_choice_fallback_hub"]);
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }

        [Fact]
        public void UnsnappedFan_HasNoFallback()
        {
            DMesh3 cyl = new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = 2000 }.Generate().MakeDMesh();
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.7, 0, 0.1), new Vector3d(0.3, 0.2, 0.2)) }.Generate().MakeDMesh();
            var op = new ExactMeshBoolean(cyl, box, Ops.Difference) { StrictRounding = true };
            Assert.True(op.Compute());
            Assert.Equal(0, op.Counts["path_choice_fallback"]);
            Assert.Equal(0, op.Counts["path_choice_fallback_hub"]);
        }

        // a fallback from the planes two meshes share (more than 256) keeps every plane up: here 140 stacked boxes (8 triangles per face, so planar components of at least 4) in each mesh, shifted
        // against each other, so 280 horizontal planes carry triangles of both meshes
        static DMesh3 Stack(int count, double dx)
        {
            var m = new DMesh3();
            for (int k = 0; k < count; ++k) {
                DMesh3 b = new GridBox3Generator() { Box = new Box3d(new Vector3d(dx + 0.5, 0.5, 2 * k + 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = 3 }.Generate().MakeDMesh();
                MeshEditor.Append(m, b);
            }
            return m;
        }

        // the hub flag is per Compute: one arrangement computed with a ratio that forces a hub fallback, then with the default ratio
        // (a shared-plane fallback), must not keep the first flag
        [Fact]
        public void HubFlag_IsResetBetweenComputes()
        {
            var inputs = new List<DMesh3> { Stack(140, 0), Stack(140, 0.5) };
            var arr = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true, LinearProxyCostRatio = 3 };
            arr.Compute();
            Assert.True(arr.PathChoiceFallbackHub);
            Assert.False(arr.UsedLinearCoplanarPairs);
            arr.LinearProxyCostRatio = ExactMeshArrangement.DefaultLinearProxyCostRatio;
            arr.Compute();
            Assert.True(arr.PathChoiceFallback);
            Assert.False(arr.PathChoiceFallbackHub);
            Assert.True(arr.UsedLinearCoplanarPairs);
        }

        [Fact]
        public void FallbackFromSharedPlanes_KeepsEveryPlaneUp()
        {
            var op = new ExactMeshBoolean(Stack(140, 0), Stack(140, 0.5), Ops.Union);
            Assert.True(op.Compute());
            Assert.Equal(1, op.Counts["path_choice_fallback"]);
            Assert.Equal(0, op.Counts["path_choice_fallback_hub"]);
            Assert.True(op.Arrangement.UsedLinearCoplanarPairs);
        }
    }
}
