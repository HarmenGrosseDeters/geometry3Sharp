// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // The wall of a hollow space that lies partly in another solid (#4576): where it is buried both of its sides are solid,
    // so the direction of the wall is read from the rest of it.
    public class MeshRobustRepairBuriedHollowTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, int edgeVertices = 2)
        {
            return new GridBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = edgeVertices, NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        // a hollow box of 1 x 0.6 x 0.4 and a cube whose corner region covers the part of it at larger x and smaller y
        static DMesh3 HollowBoxAndCube(double wall, double side, Vector3d cubeCenter, int edgeVertices = 2)
        {
            Vector3d half = new Vector3d(0.5, 0.3, 0.2), w = wall * Vector3d.One;
            DMesh3 m = Box(-half, half, edgeVertices);
            DMesh3 inner = Box(-half + w, half - w, edgeVertices);
            inner.ReverseOrientation();
            MeshEditor.Append(m, inner);
            MeshEditor.Append(m, Box(cubeCenter - 0.5 * side * Vector3d.One, cubeCenter + 0.5 * side * Vector3d.One));
            return m;
        }

        // the cube covers all of the box beyond x = from: volume of the walls left of it and of the cube
        static DMesh3 CoveredFrom(double from, double wall, double side, int edgeVertices = 2)
        {
            return HollowBoxAndCube(wall, side, new Vector3d(from + 0.5 * side, 0.1, 0.05), edgeVertices);
        }
        static double CoveredVolume(double from, double wall, double side)
        {
            double all = (from + 0.5) * 0.6 * 0.4;
            double hollow = (from + 0.5 - wall) * (0.6 - 2 * wall) * (0.4 - 2 * wall);
            return side * side * side + all - hollow;
        }

        static double Winding(DMesh3 m, Vector3d p)
        {
            return new DMeshAABBTree3(m, true).WindingNumber(p);
        }

        [Theory]
        [InlineData(2.6, 0.001)]
        [InlineData(3.3, 0.001)]
        [InlineData(3.3, 0.002)]
        public void AHollowThatIsHalfBuriedInACube_StaysOpen(double side, double wall)
        {
            DMesh3 input = HollowBoxAndCube(wall, side, new Vector3d(0.37, -0.5 * side, 0.21));
            var p = new Vector3d(-0.3, 0.15, 0);
            Assert.Equal(0, Winding(input, p), 6);
            var r = new MeshRobustRepair(input);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(0, Winding(r.Mesh, p), 6);
            Assert.Equal(1, Winding(r.Mesh, new Vector3d(-0.3, -0.15, 0)), 6);
        }

        // 'from': where the cube begins. At -0.4 it buries about 9/10 of the walls, and the centres of nearly all of their triangles.
        [Theory]
        [InlineData(0.0, 0.001, 2, false)]
        [InlineData(-0.4, 0.001, 2, false)]
        [InlineData(-0.4, 0.002, 6, false)]
        [InlineData(-0.4, 0.002, 6, true)]
        [InlineData(-0.45, 0.0005, 2, false)]
        public void TheRestOfABuriedHollow_StaysOpen(double from, double wall, int edgeVertices, bool open)
        {
            const double Side = 3;
            DMesh3 input = CoveredFrom(from, wall, Side, edgeVertices);
            if (open)       // a triangle of the cube, on the side away from the box
                input.RemoveTriangle(input.TriangleIndices().OrderByDescending(t => input.GetTriCentroid(t).x).First());
            var r = new MeshRobustRepair(input);
            for (int run = 0; run < 2; ++run) {
                r.Mesh = new DMesh3(input);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.Equal(CoveredVolume(from, wall, Side), Invariance.Volume(r.Mesh), 6);
            }
        }

        // two large solids leave only one edge of the box free: the centre of every triangle of its walls is buried
        [Fact]
        public void AHollowWithOnlyAnEdgeFree_StaysOpen()
        {
            DMesh3 input = CoveredFrom(-0.3, 0.001, 3);
            MeshEditor.Append(input, Box(new Vector3d(-1.6, -0.2, -1.5), new Vector3d(1.4, 2.8, 1.5)));
            var p = new Vector3d(-0.4, -0.25, 0);
            Assert.Equal(0, Winding(input, p), 6);
            var r = new MeshRobustRepair(input);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(0, Winding(r.Mesh, p), 6);
            Assert.Equal(1, Winding(r.Mesh, new Vector3d(-0.4, -0.1, 0)), 6);
        }

        [Fact]
        public void EveryFrame_KeepsTheHollowOpen()
        {
            const double Side = 3, From = -0.35, Wall = 0.001;
            DMesh3 input = CoveredFrom(From, Wall, Side), first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim));
                Assert.True(r.Apply(), sim.Name + ": " + r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                double volume = Invariance.Volume(back);
                Assert.True(Math.Abs(volume - CoveredVolume(From, Wall, Side)) < 1e-4, sim.Name + ": " + volume);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        // 'inside': how much of a small box that the file has turned inward lies in a large solid. There the file has a
        // hollow (0 beside 1); outside it is a part that is only turned wrong (-1 beside 0), and the repaired part stays outward.
        [Theory]
        [InlineData(0.3)]
        [InlineData(0.5)]
        [InlineData(0.7)]
        public void APartOutsideTheSolidToo_IsNoHollow(double inside)
        {
            DMesh3 large = Box(-2 * Vector3d.One, 2 * Vector3d.One, 5);
            // a second solid buries a part of the small box, so that neither reading has more than half of its surface
            DMesh3 reference = new DMesh3(large);
            MeshEditor.Append(reference, Box(new Vector3d(2 - inside, -1, 0), new Vector3d(3, 1, 1)));
            var min = new Vector3d(2 - inside, -0.5, -0.5);
            DMesh3 small = Box(min, min + Vector3d.One, 6);
            DMesh3 turned = new DMesh3(small);
            turned.ReverseOrientation();
            MeshEditor.Append(reference, turned);
            DMesh3 oriented = MeshRobustRepair.OrientedByReference(small, reference);
            Assert.True(Invariance.Volume(oriented) > 0);
        }

        // An inner surface that faces outward like the solid around it is no hollow, wherever another solid covers it.
        [Fact]
        public void AnInnerSurfaceThatFacesOutward_IsNoHollow()
        {
            DMesh3 input = Box(-Vector3d.One, Vector3d.One);
            MeshEditor.Append(input, Box(-0.9 * Vector3d.One, 0.9 * Vector3d.One));
            MeshEditor.Append(input, Box(new Vector3d(-0.5, -3, -3), new Vector3d(5.5, 3, 3)));
            var r = new MeshRobustRepair(input);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(6 * 6 * 6 + 0.5 * 2 * 2, Invariance.Volume(r.Mesh), 6);
        }
    }
}
