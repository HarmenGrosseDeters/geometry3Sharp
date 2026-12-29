using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4680: files of loose triangles with two walls nearer to each other than 1 % of the median edge. The reading of the file that MeshRobustRepair compares its result with welded one wall onto the other,
    /// so a hollow space between them was filled without a mark
    /// </summary>
    public class MeshRobustRepairFlatSpacesTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, bool inward)
        {
            DMesh3 m = new DMesh3(new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
            if (inward) m.ReverseOrientation();
            return m;
        }

        // a cube of side 20 with a hollow space: all of it but a wall of that thickness, or a flat one of 10 x 10 and that height
        static DMesh3 Cube(string space, double size)
        {
            DMesh3 m = Box(Vector3d.Zero, 20 * Vector3d.One, false);
            MeshEditor.Append(m, space == "wall" ? Box(size * Vector3d.One, (20 - size) * Vector3d.One, true) : Box(new Vector3d(5, 5, 10), new Vector3d(15, 15, 10 + size), true));
            return m;
        }
        static double Volume(string space, double size) => space == "wall" ? 8000 - Math.Pow(20 - 2 * size, 3) : 8000 - 100 * size;

        // each triangle with corners of its own, moved by up to noise; without the triangles of missing
        static DMesh3 Loose(DMesh3 m, double noise = 0, params int[] missing)
        {
            var r = new Random(1);
            var loose = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                if (Array.IndexOf(missing, t) >= 0) continue;
                Vector3d p(int j) => m.GetTriVertex(t, j) + noise * new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
                loose.AppendTriangle(loose.AppendVertex(p(0)), loose.AppendVertex(p(1)), loose.AppendVertex(p(2)));
            }
            return loose;
        }

        static MeshRobustRepair Repaired(DMesh3 m)
        {
            var repair = new MeshRobustRepair(new DMesh3(m));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            return repair;
        }

        [Theory]
        [InlineData("wall", 0.0003)]
        [InlineData("wall", 0.03)]
        [InlineData("wall", 0.1)]
        [InlineData("wall", 0.2)]
        [InlineData("flat", 0.0001)]
        [InlineData("flat", 0.001)]
        [InlineData("flat", 0.02)]
        [InlineData("flat", 0.1)]
        public void TheSpaceStaysEmpty_InEveryFrame(string space, double size)
        {
            DMesh3 m = Loose(Cube(space, size));
            MeshRobustRepair plain = Repaired(m);
            Assert.Equal("", Invariance.Difference(plain.Mesh, Repaired(m).Mesh));
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair repair = Repaired(Invariance.Transformed(m, s));
                DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
                Assert.InRange(Invariance.Volume(back) - Volume(space, size), -0.1 * Math.Abs(8000 - Volume("flat", size)) - 2400 * s.Resolution(20), 0.1 * Math.Abs(8000 - Volume("flat", size)) + 2400 * s.Resolution(20));
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(plain.Mesh, back));
            }
        }

        [Theory]
        [InlineData("wall", 0.1, 1e-5, new int[0])]     // (corners that lie farther apart than rounding)
        [InlineData("wall", 0.1, 0, new[] { 0 })]
        [InlineData("wall", 0.1, 0, new[] { 13 })]
        [InlineData("flat", 0.02, 0, new[] { 13 })]
        public void TheSpaceStaysEmpty_WithNoiseOrATriangleMissing(string space, double size, double noise, int[] missing)
        {
            MeshRobustRepair repair = Repaired(Loose(Cube(space, size), noise, missing));
            Assert.Equal(Volume(space, size), Invariance.Volume(repair.Mesh), 1);
        }

        // corners apart by noise are still welded, up to a hundredth of the edges
        [Theory]
        [InlineData(1e-9)]
        [InlineData(1e-5)]
        [InlineData(1e-3)]
        [InlineData(0.05)]
        public void TheReading_ClosesALooseCube(double noise)
        {
            DMesh3 read = MeshRobustRepair.OrientedReference(Loose(Box(Vector3d.Zero, 20 * Vector3d.One, false), noise));
            Assert.True(read.IsClosed());
            Assert.Equal(8, read.VertexCount);
            Assert.Equal(12, read.TriangleCount);
        }
    }
}
