using System;
using System.Collections.Generic;
using System.Linq;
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

        // ---- samples exactly at the iso value: MeshWindingNumberGrid follows the contour through them, this class stopped there ----

        const double Cell = 0.25;

        // the box [0,2] x [0,1] x [0,1] without its face at x = 2: its winding number is exactly 0.5 in the plane of the opening
        static DMesh3 OpenBox()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 0.5, 0.5), new Vector3d(1, 0.5, 0.5)) }.Generate().MakeDMesh();
            foreach (int tid in box.TriangleIndices().ToArray())
                if (box.GetTriNormal(tid).x > 0.9)
                    box.RemoveTriangle(tid);
            return box;
        }

        static MeshScalarSamplingGrid Sampled(DMesh3 mesh, Func<Vector3d, double> field, float iso, MeshScalarSamplingGrid.ComputeModes mode, double cell = Cell)
        {
            var grid = new MeshScalarSamplingGrid(mesh, cell, field) { IsoValue = iso, ComputeMode = mode };
            grid.Compute();
            return grid;
        }

        static int WrongSide(DenseGrid3f full, DenseGrid3f narrow, float iso, out int atIso)
        {
            Assert.Equal(full.Buffer.Length, narrow.Buffer.Length);
            int wrong = 0;
            atIso = 0;
            for (int i = 0; i < full.Buffer.Length; ++i) {
                float a = full.Buffer[i], b = narrow.Buffer[i];
                if (a == iso)
                    atIso++;
                if (a.CompareTo(iso) != b.CompareTo(iso))
                    wrong++;
            }
            return wrong;
        }

        public static IEnumerable<object[]> Fields()
        {
            DMeshAABBTree3 tree = new DMeshAABBTree3(OpenBox(), true);
            yield return new object[] { "winding number", (Func<Vector3d, double>)(p => tree.WindingNumber(p)), 0.5f };
            yield return new object[] { "plane through samples", (Func<Vector3d, double>)(p => p.x), 0.5f };
            yield return new object[] { "plane through samples, integer iso value", (Func<Vector3d, double>)(p => p.x), 1f };
            yield return new object[] { "two planes", (Func<Vector3d, double>)(p => Math.Min(p.x, p.y + 0.25)), 0.75f };
        }

        [Theory]
        [MemberData(nameof(Fields))]
        public void NarrowBand_SamplesExactlyAtTheIsoValue_SameSideAsFullGrid(string name, Func<Vector3d, double> field, float iso)
        {
            DMesh3 box = OpenBox();
            DenseGrid3f full = Sampled(box, field, iso, MeshScalarSamplingGrid.ComputeModes.FullGrid).Grid;
            DenseGrid3f narrow = Sampled(box, field, iso, MeshScalarSamplingGrid.ComputeModes.NarrowBand).Grid;
            int wrong = WrongSide(full, narrow, iso, out int atIso);
            Assert.True(atIso > 0, name);
            Assert.True(wrong == 0, name + ": " + wrong + " of " + full.Buffer.Length + " samples on the other side of the iso value");
        }

        // a field that is exactly at an integer iso value over a whole region is not followed through it, as in MeshWindingNumberGrid
        [Fact]
        public void NarrowBand_RegionAtAnIntegerIsoValue_IsNotComputedWhole()
        {
            int evaluations = 0;
            DMesh3 box = OpenBox();
            MeshTransforms.Scale(box, 4);
            DenseGrid3f narrow = Sampled(box, p => { System.Threading.Interlocked.Increment(ref evaluations); return 1; }, 1f, MeshScalarSamplingGrid.ComputeModes.NarrowBand).Grid;
            Assert.InRange(evaluations, 1, narrow.Buffer.Length / 2);
        }

        [Fact]
        public void NarrowBand_ScaledByAPowerOfTwo_SecondRunAndSerialRun_SameBits()
        {
            DMesh3 box = OpenBox();
            var tree = new DMeshAABBTree3(box, true);
            MeshScalarSamplingGrid grid = Sampled(box, tree.WindingNumber, 0.5f, MeshScalarSamplingGrid.ComputeModes.NarrowBand);
            float[] reference = (float[])grid.Grid.Buffer.Clone();
            grid.Compute();
            Assert.Equal(reference, grid.Grid.Buffer);

            int previous = gParallel.SerialOrderOnThisThread;
            foreach (int order in new[] { -1, 0, 7 }) {
                try {
                    gParallel.SerialOrderOnThisThread = order;
                    grid.Compute();
                } finally {
                    gParallel.SerialOrderOnThisThread = previous;
                }
                Assert.Equal(reference, grid.Grid.Buffer);
            }

            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(box, s);
                var movedTree = new DMeshAABBTree3(moved, true);
                DenseGrid3f narrow = Sampled(moved, movedTree.WindingNumber, 0.5f, MeshScalarSamplingGrid.ComputeModes.NarrowBand, s.ApplyLength(Cell)).Grid;
                if (s.IsExact)
                    Assert.Equal(reference, narrow.Buffer);
                DenseGrid3f full = Sampled(moved, movedTree.WindingNumber, 0.5f, MeshScalarSamplingGrid.ComputeModes.FullGrid, s.ApplyLength(Cell)).Grid;
                Assert.True(WrongSide(full, narrow, 0.5f, out int _) == 0, s.ToString());
            }
        }
    }
}
