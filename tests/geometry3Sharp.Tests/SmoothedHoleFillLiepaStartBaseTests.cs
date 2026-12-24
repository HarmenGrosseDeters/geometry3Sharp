using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2749: holes across an edge or a corner, where the fan of the first attempts folds or crosses the mesh at every edge length. Only members that the library had before
    // the change, so that these tests also run against that library, and fail there (SmoothedHoleFillLiepaStartTests has the details)
    public class SmoothedHoleFillLiepaStartBaseTests
    {
        internal static double MeanEdge(EdgeLoop loop) => loop.Edges.Average(e => loop.Mesh.GetEdgePoint(e, 0).Distance(loop.Mesh.GetEdgePoint(e, 1)));
        internal static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        // the first group is sound from Liepa's triangulation with the first, second and third edge length, the last three only as that triangulation itself
        [Theory]
        [InlineData(10)] [InlineData(1010)] [InlineData(1315)] [InlineData(44)] [InlineData(1060)] [InlineData(94)] [InlineData(2020)] [InlineData(4)] [InlineData(136)] [InlineData(1147)]
        public void InnerFill_WhereEveryFanFails_FillsTheHole(int seed)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
            var input = new DMesh3(m);
            var f = new SmoothedHoleFill(m, loop) { TargetEdgeLength = MeanEdge(loop), ConstrainToHoleInterior = true };
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            foreach (int t in input.TriangleIndices()) Assert.Equal(input.GetTriangle(t), m.GetTriangle(t));
            foreach (int v in input.VertexIndices()) Assert.Equal(input.GetVertex(v), m.GetVertex(v));
            Assert.Equal(m.TriangleIndices().Where(t => !input.IsTriangle(t)).OrderBy(t => t), f.FillTriangles.OrderBy(t => t));
            Assert.All(f.FillVertices, v => Assert.False(input.IsVertex(v)));
        }

        // these lost 0.13 to 0.66 of the cube of the diameter, because the inner fill was declined and the guard kept the first one
        [Theory]
        [InlineData(39)] [InlineData(349)] [InlineData(370)] [InlineData(1010)] [InlineData(1246)] [InlineData(1249)] [InlineData(1315)]
        public void DefaultFill_KeepsTheVolume_WhereEveryFanFails(int seed)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
            AxisAlignedBox3d box = loop.GetBounds();
            var fan = new DMesh3(m);        // (the volume with a plain cap: no triangle outside the hole changes)
            Assert.True(new LiepaHoleFill(fan, new MeshBoundaryLoops(fan).Loops.Single()).Apply());
            Assert.True(new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop) }.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.InRange((Volume(m) - Volume(fan)) / Math.Pow(box.DiagonalLength, 3), -0.05, 0.05);
        }

        // thin boxes: the trimming of the remeshed region leaves nothing (or less than what was remeshed), and the fill was reported as sound without a check of the rest
        [Theory]
        [InlineData(73)] [InlineData(190)] [InlineData(265)] [InlineData(303)] [InlineData(352)] [InlineData(1057)] [InlineData(1187)] [InlineData(2129)] [InlineData(2212)] [InlineData(2326)]
        public void DefaultFill_OfAThinPart_IsClean(int seed)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
            var f = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop) };
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.NotEmpty(f.FillTriangles);
            Assert.All(f.FillTriangles, t => Assert.True(m.IsTriangle(t)));
        }

        // without a remeshing after the smoothing, the smoothing moves vertices that input triangles outside the fill share: those triangles are judged, too
        [Theory]
        [InlineData(14, true)] [InlineData(17, true)] [InlineData(200, true)] [InlineData(197, false)]
        public void DefaultFill_WithoutTheSecondRemeshing_IsClean(int seed, bool neither)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
            Assert.True(new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop), RemeshAfterSmooth = false, RemeshBeforeSmooth = !neither }.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // the same with an offset: the inner fill has the offset, too
        [Theory]
        [InlineData(16, 0.05)] [InlineData(110, 0.05)] [InlineData(346, 0.001)] [InlineData(385, 0.05)]
        public void DefaultFill_WithAnOffset_OfAThinPart_IsClean(int seed, double offset)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
            var f = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop), OffsetDistance = offset, OffsetDirection = Vector3d.AxisZ };
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.NotEmpty(f.FillTriangles);
        }

        // a flat ellipsoid: the remeshed region vanishes and leaves a clean mesh without FillTriangles, off the surface (1 to 4 % of the volume was gone, less than the
        // volume guard sees). Clean is not enough here: a fill that nobody can judge is replaced by the inner one
        [Theory]
        [InlineData(6, 19, 3)] [InlineData(8, 8, 3)] [InlineData(10, 23, 8)]
        public void DefaultFill_WhoseRegionVanished_IsReplaced_AlsoWhereTheMeshIsClean(int edgeVertices, int seed, int removed)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = edgeVertices }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            foreach (int v in m.VertexIndices().ToList()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x, p.y, p.z * 0.05)); }
            double volume = Volume(m);
            int[] all = m.TriangleIndices().ToArray();
            var hole = new List<int> { all[new Random(seed).Next(all.Length)] };
            for (int i = 0; i < hole.Count && hole.Count < removed; ++i)
                foreach (int nb in m.TriTrianglesItr(hole[i])) if (hole.Count < removed && !hole.Contains(nb)) hole.Add(nb);
            foreach (int t in hole) m.RemoveTriangle(t, true, false);
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.Single();
            var f = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop) };
            Assert.True(f.Apply());
            Assert.NotEmpty(f.FillTriangles);
            Assert.True(f.ConstrainedFallbackUsed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.InRange(Volume(m) / volume, 0.998, 1.002);
        }
    }
}
