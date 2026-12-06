using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshRegionBoundaryLoopsApiTests
    {
        [Fact]
        public void SawInconsistentOrientation_AndIsConsistentlyOriented_TrackAndResetOnReuse()
        {
            DMesh3 mesh = new GriddedRectGenerator() { Width = 4, Height = 4, EdgeVertices = 5 }.Generate().MakeDMesh();
            int[] region = mesh.TriangleIndices().Where(t => {
                Vector3d c = mesh.GetTriCentroid(t);
                return Math.Abs(c.x) < 1.0 && Math.Abs(c.z) < 1.0;
            }).ToArray();

            var loops = new MeshRegionBoundaryLoops(mesh, region);
            Assert.False(loops.SawInconsistentOrientation);
            Assert.Single(loops.Loops);
            Assert.True(loops.IsConsistentlyOriented(loops[0]));

            var regionSet = new HashSet<int>(region);
            int flippedTri = loops[0].Edges.Select(e => {
                Index2i et = mesh.GetEdgeT(e);
                return regionSet.Contains(et.a) ? et.a : et.b;
            }).First();
            mesh.ReverseTriOrientation(flippedTri);

            Assert.True(loops.Compute());
            Assert.True(loops.SawInconsistentOrientation);
            Assert.Single(loops.Loops);
            Assert.False(loops.IsConsistentlyOriented(loops[0]));

            mesh.ReverseTriOrientation(flippedTri);
            Assert.True(loops.Compute());
            Assert.False(loops.SawInconsistentOrientation);
            Assert.True(loops.IsConsistentlyOriented(loops[0]));

            // Passing a loop containing an edge outside the region boundary must return false (not throw).
            EdgeLoop outerMeshLoop = new MeshBoundaryLoops(mesh)[0];
            Assert.False(loops.IsConsistentlyOriented(outerMeshLoop));
        }

        [Fact]
        public void TryProjectedTurnScore_RejectsEdgeParallelToRotatedNormal_AndCollinearTriangleNormalIsZero()
        {
            Vector3d n = new Vector3d(1, 1, 1).Normalized;
            Vector3d inPlane = new Vector3d(1, -1, 0).Normalized;
            Assert.False(MeshBoundaryLoops.TryProjectedTurnScore(inPlane, n, n, out _));
            Assert.False(MeshBoundaryLoops.TryProjectedTurnScore(n, inPlane, n, out _));
            Assert.False(MeshBoundaryLoops.TryProjectedTurnScore(inPlane, -n, n, out _));

            // Cardinal and antiparallel turn scores: antiparallel must score +2.0 (worst turn, > straight 0.0).
            Assert.True(MeshBoundaryLoops.TryProjectedTurnScore(Vector3d.AxisX, Vector3d.AxisX, Vector3d.AxisZ, out double para));
            Assert.Equal(0.0, para, 12);
            Assert.True(MeshBoundaryLoops.TryProjectedTurnScore(Vector3d.AxisX, -Vector3d.AxisX, Vector3d.AxisZ, out double anti));
            Assert.Equal(2.0, anti, 12);
            Assert.True(MeshBoundaryLoops.TryProjectedTurnScore(Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, out double ccw));
            Assert.Equal(1.0, ccw, 12);
            Assert.True(MeshBoundaryLoops.TryProjectedTurnScore(Vector3d.AxisX, -Vector3d.AxisY, Vector3d.AxisZ, out double cw));
            Assert.Equal(-1.0, cw, 12);

            // Rotated collinear triangle: 1-ulp rounding noise must not amplify into a bogus unit normal.
            var mesh = new DMesh3();
            Vector3d dir = new Vector3d(1, 2, 3).Normalized;
            int a = mesh.AppendVertex(Vector3d.Zero);
            int b = mesh.AppendVertex(dir);
            int c = mesh.AppendVertex(3.0 * dir);
            int tid = mesh.AppendTriangle(a, b, c);
            Assert.Equal(Vector3d.Zero, MeshBoundaryLoops.SafeTriUnitNormal(mesh, tid));
        }

        [Fact]
        public void ConsistentBowtieRegions_ReportConsistentOrientation()
        {
            DMesh3 grid = new GriddedRectGenerator() { Width = 6, Height = 6, EdgeVertices = 7 }.Generate().MakeDMesh();
            int[] touchingBlocks = grid.TriangleIndices().Where(t => {
                Vector3d c = grid.GetTriCentroid(t);
                bool b1 = c.x > -2 && c.x < 0 && c.z > -2 && c.z < 0;
                bool b2 = c.x > 0 && c.x < 2 && c.z > 0 && c.z < 2;
                return b1 || b2;
            }).ToArray();
            var blockLoops = new MeshRegionBoundaryLoops(grid, touchingBlocks);
            Assert.False(blockLoops.SawInconsistentOrientation);
            Assert.All(blockLoops.Loops, l => Assert.True(blockLoops.IsConsistentlyOriented(l)));

            DMesh3 checker = new GriddedRectGenerator() { Width = 4, Height = 4, EdgeVertices = 5 }.Generate().MakeDMesh();
            int[] checkerRegion = checker.TriangleIndices().Where(t => {
                Vector3d c = checker.GetTriCentroid(t);
                int ix = (int)Math.Floor(c.x + 2.0);
                int iz = (int)Math.Floor(c.z + 2.0);
                return ((ix + iz) & 1) == 0;
            }).ToArray();
            var checkerLoops = new MeshRegionBoundaryLoops(checker, checkerRegion);
            Assert.False(checkerLoops.SawInconsistentOrientation);
            Assert.All(checkerLoops.Loops, l => Assert.True(checkerLoops.IsConsistentlyOriented(l)));
        }
    }
}
