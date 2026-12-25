using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class MeshWindingNumberGridTests
    {
        readonly ITestOutputHelper output;
        public MeshWindingNumberGridTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 Box(double min, double max)
        {
            var box = new Box3d((min + max) * 0.5 * Vector3d.One, (max - min) * 0.5 * Vector3d.One);
            return new TrivialBox3Generator { Box = box, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        // without the two triangles of the face towards -axis or +axis
        static DMesh3 OpenBox(double min, double max, int axis, int sign)
        {
            DMesh3 mesh = Box(min, max);
            foreach (int tid in mesh.TriangleIndices().ToArray()) {
                Vector3d n = mesh.GetTriNormal(tid);
                if (n[axis] * sign > 0.9)
                    mesh.RemoveTriangle(tid);
            }
            Assert.Equal(10, mesh.TriangleCount);
            return mesh;
        }

        static MeshWindingNumberGrid Grid(DMesh3 mesh, double cell, float iso, bool fast, bool full)
        {
            var grid = new MeshWindingNumberGrid(mesh, new DMeshAABBTree3(mesh, true), cell) {
                WindingIsoValue = iso, UseFastWindingNumber = fast,
                ComputeMode = full ? MeshWindingNumberGrid.ComputeModes.FullGrid : MeshWindingNumberGrid.ComputeModes.NarrowBand };
            grid.Compute();
            return grid;
        }

        // nodes on the other side of iso, and the evaluations spent
        int WrongSides(DMesh3 mesh, double cell, float iso, bool fast)
        {
            MeshWindingNumberGrid narrow = Grid(mesh, cell, iso, fast, false), full = Grid(mesh, cell, iso, fast, true);
            int wrong = 0;
            foreach (Vector3i i in full.Grid.Indices())
                if (Math.Sign(narrow.Grid[i] - iso) != Math.Sign(full.Grid[i] - iso))
                    wrong++;
            return wrong;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void NarrowBand_OpenMeshes_SameSideAsFullGrid(bool fast)
        {
            var random = new Random(11);
            int total = 0;
            for (int n = 0; n < 40; ++n) {
                DMesh3 mesh;
                if (n % 2 == 0) {
                    // a doubled box open to one side
                    mesh = OpenBox(0, 6, n / 2 % 3, n % 4 < 2 ? -1 : 1);
                    MeshEditor.Append(mesh, OpenBox(0.2, 5.8, n / 2 % 3, n % 4 < 2 ? -1 : 1));
                } else {
                    // a sphere with random triangles removed
                    mesh = new Sphere3Generator_NormalizedCube { Radius = 3, EdgeVertices = 6 }.Generate().MakeDMesh();
                    double keep = 0.4 + 0.6 * random.NextDouble();
                    foreach (int tid in mesh.TriangleIndices().ToArray())
                        if (mesh.GetTriCentroid(tid).z > 3 * (2 * keep - 1))
                            mesh.RemoveTriangle(tid);
                    MeshTransforms.Rotate(mesh, Vector3d.Zero,
                        Quaterniond.AxisAngleD(new Vector3d(random.NextDouble(), random.NextDouble(), 1).Normalized, 360 * random.NextDouble()));
                }
                foreach (float iso in new[] { 0.25f, 0.4f, 0.5f, 0.75f }) {
                    int wrong = WrongSides(mesh, 0.5, iso, fast);
                    if (wrong != 0)
                        output.WriteLine($"mesh {n} iso {iso}: {wrong}");
                    total += wrong;
                }
            }
            Assert.Equal(0, total);
        }

        // L15: the rows along x that start inside, in front of an opening towards -x, were filled with "outside"
        [Theory]
        [InlineData(0, -1)]
        [InlineData(0, 1)]
        [InlineData(1, -1)]
        [InlineData(1, 1)]
        [InlineData(2, -1)]
        [InlineData(2, 1)]
        public void Solidify_DoubledOpenBox_IsNotHollowedOut(int axis, int sign)
        {
            DMesh3 mesh = OpenBox(0, 6, axis, sign);
            MeshEditor.Append(mesh, OpenBox(0.2, 5.8, axis, sign));
            var solidify = new MeshWindingNumberSolidify(mesh) { CellSize = 0.25 };
            Assert.True(solidify.Compute(), solidify.ResultReason);
            DMesh3 result = solidify.Result;
            Assert.True(result.IsClosed());
            double volume = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
            output.WriteLine($"{axis} {sign}: {volume}");
            // (236 where the grid cuts off the bulge in front of the opening, as the adaptive path does not)
            Assert.InRange(volume, 245, 265);
        }

        static MeshWindingNumberSolidify Solidified(DMesh3 mesh, double cell, double iso)
        {
            var solidify = new MeshWindingNumberSolidify(mesh) { CellSize = cell, WindingIso = iso };
            Assert.True(solidify.Compute(), solidify.ResultReason);
            return solidify;
        }

        static DMesh3 DoubledOpenBox()
        {
            DMesh3 mesh = OpenBox(0, 6, 0, -1);
            MeshEditor.Append(mesh, OpenBox(0.2, 5.8, 0, -1));
            return mesh;
        }

        // at a tiny iso value the inside reaches far out of the opening: the padding stops at twice the longest side
        [Fact]
        public void Solidify_Padding_IsLimitedByTheSizeOfTheMesh()
        {
            AxisAlignedBox3d bounds = Solidified(OpenBox(0, 6, 0, -1), 0.25, 0.001).Result.CachedBounds;
            output.WriteLine($"{bounds}");
            Assert.InRange(bounds.Min.x, -13, -3);
            Assert.InRange(bounds.Max.y, 6, 19);
        }

        // for an iso value of 0 the outside is inside: no padding
        [Fact]
        public void Solidify_IsoZero_IsNotPadded()
        {
            Assert.InRange(Solidified(OpenBox(0, 6, 0, -1), 0.25, 0).Result.CachedBounds.Min.x, -1, 0);
        }

        // (the first grid has 64,000 nodes, the padded one 175,616)
        [Fact]
        public void Solidify_Padding_IsLimitedByTheNodeCount()
        {
            MeshWindingNumberSolidify.GridNodeLimitForTests = 100000;
            try {
                Assert.InRange(Solidified(DoubledOpenBox(), 0.25, 0.5).Result.CachedBounds.Min.x, -0.8, -0.5);
            } finally {
                MeshWindingNumberSolidify.GridNodeLimitForTests = 0;
            }
        }

        // the first grid, the look ahead on the coarse one and the padded grid; about 37,000 in all
        [Fact]
        public void Solidify_Padding_CountsAllEvaluations()
        {
            int evaluations = Solidified(DoubledOpenBox(), 0.25, 0.5).WindingEvaluations;
            output.WriteLine($"{evaluations}");
            Assert.InRange(evaluations, 33000, 40000);     // (varies a little with the thread schedule)
        }

        // the second run at half the cell has 8 times the nodes; on a padded grid that can be several GB
        [Theory]
        [InlineData(0, true)]       // the real limit: both boxes here are small
        [InlineData(100000, false)]
        public void Solidify_PaddedGrid_SecondRunOnlyBelowTheNodeLimit(long limit, bool retried)
        {
            MeshWindingNumberSolidify.PaddedRetryNodeLimitForTests = limit;
            MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = (mesh, attempt) => attempt == 0;
            try {
                // (an extent in [1, 2) runs on this instance, not on a scaled copy: what a run leaves behind stays in it)
                DMesh3 box = DoubledOpenBox();
                MeshTransforms.Scale(box, 0.25);
                var solidify = new MeshWindingNumberSolidify(box) { CellSize = 0.0625, WindingIso = 0.5 };
                Assert.Equal(retried, solidify.Compute());
                Assert.Equal(retried, solidify.RetriedOnSelfIntersections);
                Assert.Equal(retried ? "" : MeshWindingNumberSolidify.SelfIntersectingResult, solidify.ResultReason);
                Assert.Equal(retried, solidify.Result != null);
                // the same instance again, without a padded grid: no limit applies, neither to the nodes of the padded
                // run before (the adaptive path has no such grid) nor to those of the plain one
                MeshWindingNumberSolidify.PaddedRetryNodeLimitForTests = 1;
                solidify.Mesh = new Sphere3Generator_NormalizedCube { Radius = 0.75, EdgeVertices = 10 }.Generate().MakeDMesh();
                foreach (bool adaptive in new[] { true, false }) {
                    solidify.Adaptive = adaptive;
                    Assert.True(solidify.Compute(), solidify.ResultReason);
                    Assert.True(solidify.RetriedOnSelfIntersections);
                }
            } finally {
                MeshWindingNumberSolidify.PaddedRetryNodeLimitForTests = 0;
                MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = null;
            }
        }

        // rough winding numbers far from a closed mesh can pass a tiny iso value: a closed mesh is not padded
        [Fact]
        public void Solidify_ClosedMesh_IsNotPadded()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 20 }.Generate().MakeDMesh();
            int evaluations = Solidified(sphere, 0.05, 0.02).WindingEvaluations;
            output.WriteLine($"{evaluations}");
            Assert.InRange(evaluations, 1, 32000);
        }

        // a row start below the iso value is filled with 0, as before
        [Fact]
        public void NarrowBand_OpenMesh_RowStartOutsideStaysZero()
        {
            Assert.Equal(0f, Grid(OpenBox(0, 6, 0, -1), 0.25, 0.5f, false, false)[0, 0, 0]);
        }

        [Fact]
        public void NarrowBand_ClosedMesh_EvaluatesNoRowStarts()
        {
            DMesh3 closed = Box(0, 6);
            MeshWindingNumberGrid grid = Grid(closed, 0.25, 0.5f, false, false);
            output.WriteLine($"{grid.WindingEvaluations} of {grid.Grid.size}");
            Assert.Equal(0f, grid[0, grid.Grid.nj / 2, grid.Grid.nk / 2]);
            // 17199; evaluating the row starts of this closed mesh would add 112
            Assert.InRange(grid.WindingEvaluations, 16000, 17250);
        }
    }
}
