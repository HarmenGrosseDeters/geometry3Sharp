// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> FaceGroupOptimizer.FillEars at the corners of an open mesh and with negative group ids (#3930, wave R9) </summary>
    public class FaceGroupOptimizerTests
    {
        // open strip: triangle i has the neighbours i-1 and i+1
        static DMesh3 Strip(params int[] groups)
        {
            var mesh = new DMesh3(false, false, false, true);
            for (int i = 0; i < groups.Length + 2; ++i)
                mesh.AppendVertex(new Vector3d(i, (i % 2) * 2.0, 0));
            for (int i = 0; i < groups.Length; ++i)
                Assert.Equal(i, i % 2 == 0 ? mesh.AppendTriangle(i, i + 2, i + 1, groups[i]) : mesh.AppendTriangle(i, i + 1, i + 2, groups[i]));
            return mesh;
        }

        // triangle 0 with the neighbours 1, 2, 3 at its three edges
        static DMesh3 Star(int middle, params int[] groups)
        {
            var mesh = new DMesh3(false, false, false, true);
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 2, 0), new Vector3d(1, -2, 0), new Vector3d(3, 2, 0), new Vector3d(-1, 2, 0) })
                mesh.AppendVertex(p);
            mesh.AppendTriangle(0, 1, 2, middle);
            mesh.AppendTriangle(1, 0, 3, groups[0]);
            mesh.AppendTriangle(2, 1, 4, groups[1]);
            mesh.AppendTriangle(0, 2, 5, groups[2]);
            return mesh;
        }

        static int[] Groups(DMesh3 mesh) => mesh.TriangleIndices().Select(mesh.GetTriangleGroup).ToArray();

        [Fact]
        public void ATriangleWithTwoBoundaryEdges_GetsTheGroupOfItsOnlyNeighbour()
        {
            DMesh3 mesh = Strip(0, 1, 1, 1);
            Assert.Equal(1, new FaceGroupOptimizer(mesh).FillEars(false));
            Assert.Equal(new[] { 1, 1, 1, 1 }, Groups(mesh));

            // one of another group only without NoEarGroupSwaps
            mesh = Strip(2, 1, 1, 1);
            Assert.Equal(0, new FaceGroupOptimizer(mesh) { NoEarGroupSwaps = true }.FillEars(false));
            Assert.Equal(new[] { 2, 1, 1, 1 }, Groups(mesh));
            Assert.Equal(1, new FaceGroupOptimizer(mesh).FillEars(false));
            Assert.Equal(new[] { 1, 1, 1, 1 }, Groups(mesh));
        }

        [Fact]
        public void TwoNeighboursOfDifferentGroups_OrNoNeighbour_ChangeNothing()
        {
            DMesh3 mesh = Strip(1, 1, 0, 2, 2);
            Assert.Equal(0, new FaceGroupOptimizer(mesh).FillEars(true));
            Assert.Equal(new[] { 1, 1, 0, 2, 2 }, Groups(mesh));
            mesh = Strip(3);
            Assert.Equal(0, new FaceGroupOptimizer(mesh).FillEars(true));
            Assert.Equal(new[] { 3 }, Groups(mesh));
            mesh = Star(0, 1, 2, 3);
            Assert.Equal(0, new FaceGroupOptimizer(mesh) { GetEnumeratorF = () => new[] { 0 } }.FillEars(true));
        }

        [Fact]
        public void ANegativeGroup_IsAGroupLikeAnyOther()
        {
            // the middle triangle is an ear of the background -1 (the group of AppendTriangle without a group)
            DMesh3 mesh = Star(1, -1, -1, 1);
            var optimizer = new FaceGroupOptimizer(mesh) { BackgroundGroupID = -1, GetEnumeratorF = () => new[] { 0 } };
            Assert.Equal(1, optimizer.FillEars(false));
            Assert.Equal(-1, mesh.GetTriangleGroup(0));
            Assert.Equal(0, optimizer.FillEars(false));

            // a tiny hole
            mesh = Star(1, -1, -1, -1);
            optimizer = new FaceGroupOptimizer(mesh) { BackgroundGroupID = -1, GetEnumeratorF = () => new[] { 0 } };
            Assert.Equal(0, optimizer.FillEars(false));
            Assert.Equal(1, optimizer.FillEars(true));
        }

        [Fact]
        public void ShiftedGroupIds_GiveTheSameBorders_OnOpenAndClosedMeshes()
        {
            var random = new Random(10);
            for (int run = 0; run < 200; ++run) {
                DMesh3 a = run % 2 == 0
                    ? new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = random.Next(2, 9) }.Generate().MakeDMesh()
                    : new Sphere3Generator_NormalizedCube { EdgeVertices = random.Next(2, 5), NoSharedVertices = false }.Generate().MakeDMesh();
                a.EnableTriangleGroups(0);
                foreach (int t in a.TriangleIndices()) a.SetTriangleGroup(t, 10 + random.Next(3));
                int shift = 10 + random.Next(3);        // one of the groups becomes 0, the lower ones negative
                var b = new DMesh3(a);
                foreach (int t in b.TriangleIndices()) b.SetTriangleGroup(t, b.GetTriangleGroup(t) - shift);
                bool noSwaps = random.Next(2) == 0, tiny = random.Next(2) == 0;
                double border = Border(a);
                var first = new FaceGroupOptimizer(a) { BackgroundGroupID = 11, NoEarGroupSwaps = noSwaps };
                int filled = first.FillEars(tiny);
                Assert.Equal(filled, new FaceGroupOptimizer(b) { BackgroundGroupID = 11 - shift, NoEarGroupSwaps = noSwaps }.FillEars(tiny));
                Assert.Equal(Groups(a), Groups(b).Select(g => g + shift));
                Assert.True(Border(a) <= border - filled, "each filled ear shortens the border of the groups");

                // rounds of both steps come to an end, and another call finds nothing more
                first.LocalOptimize(true, true, tiny);
                Assert.False(first.LocalOptimize(true, true, tiny));
            }
        }

        // the number of edges between two groups
        static int Border(DMesh3 mesh) => mesh.EdgeIndices().Count(e => {
            Index2i t = mesh.GetEdgeT(e);
            return t.b != DMesh3.InvalidID && mesh.GetTriangleGroup(t.a) != mesh.GetTriangleGroup(t.b);
        });
    }
}
