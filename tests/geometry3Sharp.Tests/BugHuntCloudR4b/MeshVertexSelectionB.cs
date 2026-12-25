using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    public class VertSelB_01_FloodFillStopsAtOldSelection
    {
        // Promise (MeshVertexSelection.FloodFill): "Grow selection outwards from seed vertex, until it hits boundaries
        // defined by vertex filter."
        // Input: a strip of 5 triangles over the vertices 0..6 (i is joined to i+-1 and i+-2), vertices 1 and 2 are
        // selected, then FloodFill(0) without a filter.
        // Exact: there is no filter, so no boundary, and the strip is connected: all 7 vertices.
        // Expected from the code: {0,1,2}. The neighbours of 0 are 1 and 2; both are selected already, so the walk
        // does not go on from them.
        [Fact]
        public void FloodFill_PassesVerticesThatWereSelectedBefore()
        {
            DMesh3 mesh = new DMesh3();
            for (int i = 0; i < 7; ++i)
                mesh.AppendVertex(new Vector3d(0.5 * i, i % 2, 0));
            int[][] tris = {
                new int[] { 0, 1, 2 }, new int[] { 2, 1, 3 }, new int[] { 2, 3, 4 }, new int[] { 4, 3, 5 }, new int[] { 4, 5, 6 }
            };
            foreach (int[] t in tris)
                Assert.True(mesh.AppendTriangle(t[0], t[1], t[2]) >= 0, "test mesh: triangle not added");

            MeshVertexSelection selection = new MeshVertexSelection(mesh);
            selection.Select(new int[] { 1, 2 });
            selection.FloodFill(0);

            string actual = string.Join(",", selection.OrderBy(v => v));
            Assert.True(actual == "0,1,2,3,4,5,6",
                "FloodFill(0) without a filter on a connected mesh: expected 0,1,2,3,4,5,6, actual " + actual);
        }
    }
}
