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
