using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.FractureA
{
    [Trait("BugHunt", "OpenContract")]
    public class FractureATests
    {
        static DMesh3 Box(double hx, double hy, double hz)
        {
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(hx, hy, hz)) };
            return gen.Generate().MakeDMesh();
        }

        // a solid stored with both sides, group 5 outside and 6 inside: one above its largest group is 7, not 6
        [Fact]
        public void DefaultInteriorGroup_IsAboveAllGroupsOfADoubledSolid()
        {
            DMesh3 solid = Box(.5, .5, .5);
            solid.EnableTriangleGroups();
            foreach (int tid in solid.TriangleIndices().ToList())
                solid.SetTriangleGroup(tid, 5);
            var back = new DMesh3(solid);
            back.ReverseOrientation();
            foreach (int tid in back.TriangleIndices().ToList())
                back.SetTriangleGroup(tid, 6);
            new MeshEditor(solid).AppendMesh(back);
            Assert.Equal(6, solid.TriangleIndices().Max(t => solid.GetTriangleGroup(t)));
            var f = new SolidFracture(solid, new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) });
            Assert.True(f.Compute(), f.Error);
            Assert.Equal(7, f.InteriorGroup);
        }
    }
}
