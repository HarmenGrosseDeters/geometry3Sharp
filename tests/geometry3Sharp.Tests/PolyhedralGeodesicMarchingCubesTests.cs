using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Marching cubes meshes with rows of needle triangles, on which runs did not finish in minutes (#3346, GEODESICS_PROOFS.md A.16). (In a file of its own: it compiles against the library before the change)
    public class PolyhedralGeodesicMarchingCubesTests
    {
        // Marching cubes on a plate with one or two plates standing on it. The faces lie next to a grid plane, so rows of needles run along them
        internal static DMesh3 Plates(int cells, double w0, double w1)
        {
            DMesh3 m = Box(1, 0.1, 0.6, Vector3d.Zero); MeshEditor.Append(m, Box(w0, 0.7, 0.6, new Vector3d(-0.4, 0.6, 0)));
            if (w1 > 0) MeshEditor.Append(m, Box(w1, 0.7, 0.6, new Vector3d(0.5, 0.6, 0)));
            double cell = m.CachedBounds.MaxDim / cells;
            var sd = new MeshSignedDistanceGrid(m, cell); sd.Compute();
            var mc = new MarchingCubes { Implicit = new DenseGridTrilinearImplicit(sd.Grid, sd.GridOrigin, sd.CellSize), Bounds = m.CachedBounds, CubeSize = cell, ParallelCompute = false };
            mc.Bounds.Expand(3 * cell); mc.Generate();
            var parts = new MeshConnectedComponents(mc.Mesh); parts.FindConnectedT();
            return new DMesh3(new DSubmesh3(mc.Mesh, parts.Components[parts.LargestByCount].Indices).SubMesh, true);
        }

        static DMesh3 Box(double x, double y, double z, Vector3d c) => new GridBox3Generator { Box = new Box3d(c, new Vector3d(x, y, z)), EdgeVertices = 2 }.Generate().MakeDMesh();

        public static IEnumerable<object[]> Cases() => new[] { new object[] { 16, 0.024, 0, 0 }, new object[] { 11, 0.108, 0.196, 13 }, new object[] { 25, 0.022, 0, 907 }, new object[] { 25, 0.03, 0, 628 } };

        internal static PolyhedralGeodesicDistance Limited(DMesh3 m) => new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 40L * m.VertexCount };

        // finishes with few windows, and every distance agrees with the proven one within the two stated errors
        [Theory]
        [MemberData(nameof(Cases))]
        public void MarchingCubesWithNeedleRows_Finishes(int cells, double w0, double w1, int source)
        {
            DMesh3 m = Plates(cells, w0, w1); var g = Limited(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { source }));
            var second = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, second.Compute(new[] { source })); Assert.True(second.Proven);
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - second.Distance[v]) <= g.MaxErrorBound + second.MaxErrorBound, $"vertex {v}: {g.Distance[v]:R}, proven {second.Distance[v]:R}, stated error {g.MaxErrorBound}");
            // (with what rejected windows took with them, #3626; before that at most 2e-6)
            Assert.True(g.MaxErrorBound <= 1e-5 * m.CachedBounds.MaxDim, $"stated error {g.MaxErrorBound}");
        }
    }
}
