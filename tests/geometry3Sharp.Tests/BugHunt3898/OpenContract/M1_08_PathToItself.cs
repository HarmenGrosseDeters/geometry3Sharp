using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M1_08_PathToItself
    {
        // XML doc of NavPathResult.Path: "the start, the corners (vertices of the mesh) and the end": a start and an end are always in it.
        [Fact]
        public void PathFromAPointToItself_HasAStartAndAnEnd()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 8), new Vector2d(0, 8) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            var nav = new NavMeshPath2d(new ConstrainedDelaunayMesh2().Compute(input).Mesh);
            NavPathResult res = nav.Find(new Vector2d(1, 2), new Vector2d(1, 2));
            Assert.True(res.Ok);
            Assert.Equal(0.0, res.Length);
            Assert.Equal(new[] { new Vector2d(1, 2), new Vector2d(1, 2) }, res.Path);
        }
    }
}
