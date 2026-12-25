using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    public class VertSelA_01_FloodFillStopsAtOldSelection
    {
        // Promise (MeshVertexSelection.FloodFill): "Grow selection outwards from seed vertex, until it hits boundaries defined by vertex filter."
        // Input: strip of 4 triangles, 6 vertices, one component. FloodFill(0) limited to v <= 2, then FloodFill(0) without a filter on the same object.
        // Exact: without a filter there is no boundary, so the second fill reaches the whole component {0,1,2,3,4,5}:
        //   0 -> 1,2 (edges of T0), 2 -> 3,4 (edges of T1, T2), 4 -> 5 (edge of T3).
        // Expected from the code: {0,1,2}. Both neighbours of 0 are selected already and the fill skips selected vertices.
        // Contract disputable: MeshFaceSelection.FloodFill also stops at the old selection, and MeshFacesFromLoop relies on that.
        [Fact]
        public void SecondFillWithoutFilterReachesWholeComponent()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 1, 0));
            mesh.AppendVertex(new Vector3d(2, 0, 0));
            mesh.AppendVertex(new Vector3d(2, 1, 0));
            Assert.True(mesh.AppendTriangle(0, 2, 1) >= 0);
            Assert.True(mesh.AppendTriangle(2, 3, 1) >= 0);
            Assert.True(mesh.AppendTriangle(2, 4, 3) >= 0);
            Assert.True(mesh.AppendTriangle(4, 5, 3) >= 0);

            MeshVertexSelection selection = new MeshVertexSelection(mesh);
            selection.FloodFill(0, (vid) => vid <= 2);
            Assert.Equal(new int[] { 0, 1, 2 }, selection.OrderBy((vid) => vid).ToArray());

            selection.FloodFill(0);
            string actual = string.Join(",", selection.OrderBy((vid) => vid));
            Assert.True(actual == "0,1,2,3,4,5",
                "FloodFill(0) without a filter: expected 0,1,2,3,4,5, actual " + actual);
        }
    }
}
