using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshScalarSamplingGridTests
    {
        // N23: after a second Compute() without a narrow band, SDFGrid was still the grid of the first one
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SdfGrid_IsNullWhereTheLastComputeKeptNone(bool fullGrid)
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            var scalar = new MeshScalarSamplingGrid(mesh, 0.25, p => p.x);
            var winding = new MeshWindingNumberGrid(mesh, new DMeshAABBTree3(mesh, true), 0.25);
            scalar.Compute();
            winding.Compute();
            Assert.NotNull(scalar.SDFGrid);
            Assert.NotNull(winding.SDFGrid);
            scalar.CellSize = winding.CellSize = 0.5;
            if (fullGrid) {
                scalar.ComputeMode = MeshScalarSamplingGrid.ComputeModes.FullGrid;
                winding.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
            } else
                scalar.WantMeshSDFGrid = winding.WantMeshSDFGrid = false;
            scalar.Compute();
            winding.Compute();
            Assert.Null(scalar.SDFGrid);
            Assert.Null(winding.SDFGrid);
        }
    }
}
