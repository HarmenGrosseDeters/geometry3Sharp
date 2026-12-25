using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
{
    public class EdgeSelA_01_BitmapAfterMeshGrowth
    {
        class BitmapProbe : MeshEdgeSelection
        {
            public BitmapProbe(DMesh3 mesh) : base(mesh) { }
            public int BitmapLength { get { return Bitmap.Length; } }
        }

        // Promise: the sibling MeshFaceSelection.Bitmap says "mesh may have grown since the bitmap was allocated" and allocates a new
        // array then; MeshEdgeSelection.Bitmap is the same helper, one bit per edge id (new BitArray(Mesh.MaxEdgeID)).
        // Input: triangle (0,1,2), read Bitmap, append (0,2,3), read Bitmap again.
        // Exact: 3 edges, then edge (0,2) is shared and (2,3), (3,0) are new: MaxEdgeID = 3 + 2 = 5, so at least 5 bits.
        // The code returns the first array again: 3 bits (Bitmap[4] throws ArgumentOutOfRangeException).
        [Fact]
        public void BitmapCoversAllEdgeIds()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 1, 0));
            mesh.AppendVertex(new Vector3d(0, 1, 0));
            Assert.Equal(0, mesh.AppendTriangle(0, 1, 2));

            BitmapProbe sel = new BitmapProbe(mesh);
            Assert.Equal(3, sel.BitmapLength);

            Assert.Equal(1, mesh.AppendTriangle(0, 2, 3));
            Assert.Equal(5, mesh.MaxEdgeID);

            int actual = sel.BitmapLength;
            Assert.True(actual >= 5, "Bitmap length after the mesh grew: expected at least 5 (MaxEdgeID), actual " + actual);
        }
    }
}
