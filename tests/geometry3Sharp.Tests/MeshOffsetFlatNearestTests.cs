using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshOffsetFlatNearestTests
    {
        // The offset reads the nearest triangle from a flat copy of its trees' boxes (#3369). Same mesh as with the tree walk, bit for bit.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Offset_UsesTheFlatCopy_AndGivesTheMeshOfTheTreeWalk(bool largerCells)
        {
            var box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.4)) };
            var input = new DMesh3(box.Generate().MakeDMesh());

            DMesh3 plain = Offset(input, largerCells, true, out List<DMeshAABBTree3> plainTrees);
            DMesh3 flat = Offset(input, largerCells, false, out List<DMeshAABBTree3> flatTrees);

            Assert.Equal(plain.TriangleCount, flat.TriangleCount);
            Assert.Equal(plain.VertexCount, flat.VertexCount);
            foreach (int tid in plain.TriangleIndices())
                Assert.Equal(plain.GetTriangle(tid), flat.GetTriangle(tid));
            foreach (int vid in plain.VertexIndices())
                Assert.Equal(plain.GetVertex(vid), flat.GetVertex(vid));      // (exact)
            Assert.True(flatTrees.Count >= 2);      // the input's tree and that of the check for missing surface
            Assert.All(plainTrees, t => Assert.Equal(0, t.FlatNearestBuildCount));
            Assert.All(flatTrees, t => Assert.True(t.UseFlatNearest));
            Assert.Equal(1, flatTrees[0].FlatNearestBuildCount);
            if (!largerCells)      // (the check of the larger cells' result asks too little here to pay for a copy)
                Assert.All(flatTrees, t => Assert.Equal(1, t.FlatNearestBuildCount));
        }

        static DMesh3 Offset(DMesh3 input, bool largerCells, bool plain, out List<DMeshAABBTree3> trees)
        {
            trees = new List<DMeshAABBTree3>();
            MeshOffset.PlainNearestForTests = plain;
            MeshOffset.NearestTreesForTests = trees;
            try {
                var offset = new MeshOffset(new DMesh3(input), 0.1) { LargerCells = largerCells };
                Assert.True(offset.Compute());
                Assert.True(offset.SurfaceComplete);
                return offset.Result;
            } finally {
                MeshOffset.PlainNearestForTests = false;
                MeshOffset.NearestTreesForTests = null;
            }
        }
    }
}
