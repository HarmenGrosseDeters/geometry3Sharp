using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// CountInsideOutCells beside triangles that cancel (#3775): each of them is a component of its own, and one ray for each made the count
    /// quadratic. The ones no other triangle comes near share one ray; the count stays what a ray for every component gives.
    /// </summary>
    public class ExactBooleanCancelledPatchTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, bool insideOut)
        {
            var box = new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(min, max)) }.Generate().MakeDMesh();
            if (insideOut)
                box.ReverseOrientation();
            return box;
        }

        // a sphere with every triangle stored once for each side
        static DMesh3 BothSides(double radius, Vector3d center)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 7, Radius = radius }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, center);
            var back = new DMesh3(sphere);
            back.ReverseOrientation();
            MeshEditor.Append(sphere, back);
            return sphere;
        }

        // an inside-out box (winding -1 in it), with doubled spheres in it (every triangle counts), outside of it (none counts)
        // and through one of its walls (the triangles in it count)
        static DMesh3 Model()
        {
            DMesh3 m = Box(new Vector3d(-2, -2, -2), new Vector3d(2, 2, 2), true);
            MeshEditor.Append(m, BothSides(0.5, new Vector3d(-0.7, 0, 0)));
            MeshEditor.Append(m, BothSides(0.5, new Vector3d(4, 0, 0)));
            MeshEditor.Append(m, BothSides(0.6, new Vector3d(2.1, 0.5, 0.3)));
            return m;
        }

        static (int cells, int perInput, int rays) Count(DMesh3 a, DMesh3 b, bool shared)
        {
            int rays = 0;
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                CountInsideOutCells = true, RefuseInsideOutInputs = false, NoCancelledPatches = shared == false, CountRayObserverForTests = ti => rays++ };
            Assert.True(op.Compute(), op.Error);
            return (op.InsideOutCells, op.InsideOutCellsOfInput[0], rays);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheSharedRaysGiveTheCountOfARayForEveryComponent(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Invariance.Transformed(Model(), s), b = Invariance.Transformed(Box(new Vector3d(8, 0, 0), new Vector3d(9, 1, 1), false), s);
            var each = Count(a, b, false);
            var shared = Count(a, b, true);
            Assert.Equal((each.cells, each.perInput), (shared.cells, shared.perInput));
            // (432 doubled triangles inside, and those of the sphere in the wall that lie inside)
            Assert.True(shared.cells > 433 && shared.cells < 433 + 864, "cells " + shared.cells);
            // (one for the box, one for each of the two spheres away from its walls, the rest at the wall)
            Assert.True(shared.rays < each.rays / 2, shared.rays + " rays of " + each.rays);
            Assert.Equal(shared, Count(a, b, true));
        }

        [Fact]
        public void DoubledSurfacesAwayFromEverythingTakeOneRayEach()
        {
            DMesh3 a = Box(new Vector3d(-2, -2, -2), new Vector3d(2, 2, 2), false);
            MeshEditor.Append(a, BothSides(0.5, Vector3d.Zero));
            var (cells, perInput, rays) = Count(a, Box(new Vector3d(8, 0, 0), new Vector3d(9, 1, 1), false), true);
            Assert.Equal((0, 0), (cells, perInput));
            Assert.Equal(3, rays);      // (the box, the doubled sphere once, the second input)
        }

        // on a wall, the two sides of a doubled triangle do not have the same winding number: no shared ray, not even for the pair
        [Fact]
        public void DoubledTrianglesOnAWallAreAskedOneByOne()
        {
            DMesh3 a = Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), true), skin = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.5, 0.5)), EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh();
            MeshEditor.Append(a, skin);
            MeshEditor.Append(a, Reversed(skin));
            SameCounts(a);
        }

        // a wall stored twice the same way round is no cancelled group: +1 outside of it, 1 - 2 = -1 in it
        [Fact]
        public void AWallStoredTwiceTheSameWayStillSeparates()
        {
            DMesh3 a = Box(new Vector3d(-2, -2, -2), new Vector3d(2, 2, 2), false);
            MeshEditor.Append(a, Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), true));
            MeshEditor.Append(a, Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), true));
            MeshEditor.Append(a, BothSides(0.4, new Vector3d(1, 0.1, 0.2)));
            SameCounts(a);
        }

        static DMesh3 Reversed(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(); return m; }

        static void SameCounts(DMesh3 a)
        {
            DMesh3 b = Box(new Vector3d(8, 0, 0), new Vector3d(9, 1, 1), false);
            var each = Count(a, b, false);
            var shared = Count(a, b, true);
            Assert.True(each.cells > 0 && each.cells < each.rays - 1);
            Assert.Equal((each.cells, each.perInput), (shared.cells, shared.perInput));
        }
    }
}
