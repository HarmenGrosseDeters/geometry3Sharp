using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.Confirmed.FractureA
{
    [Trait("BugHunt", "Confirmed")]
    public class FractureATests
    {
        static DMesh3 Box(double hx, double hy, double hz)
        {
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(hx, hy, hz)) };
            return gen.Generate().MakeDMesh();
        }

        // four seeds on a sphere about the centre: the centre is a corner of the break faces and a lattice point of the
        // noise. With this RoughnessSeed it moves 3.217 times Roughness * diagonal off the flat face x + y + z = 0
        [Fact]
        public void RoughFaces_StayWithinAboutTwiceTheRoughness()
        {
            DMesh3 box = Box(.5, .5, .5);
            var seeds = new[] { new Vector3d(3, 3, 3) / 8, new Vector3d(-3, -3, -3) / 8, new Vector3d(5, 1, -1) / 8, new Vector3d(-1, -5, 1) / 8 };
            var f = new SolidFracture(box, seeds) { MinPieceFraction = 0, Roughness = 0.001, RoughnessSize = 0.2, RoughnessSeed = 3262 };
            Assert.True(f.Compute(), f.Error);
            // the vertices that the pieces of the first two seeds share lie on the face between them
            var a = new HashSet<Vector3d>(f.Pieces.Single(p => p.SeedIndex == 0).Mesh.Vertices());
            List<Vector3d> face = f.Pieces.Single(p => p.SeedIndex == 1).Mesh.Vertices().Where(a.Contains).ToList();
            Assert.True(face.Count > 10);
            double off = face.Max(q => Math.Abs(q.x + q.y + q.z)) / Math.Sqrt(3);
            double amplitude = 0.001 * Math.Sqrt(3);
            Assert.True(off <= 2.5 * amplitude, "a break face is " + off / amplitude + " times the roughness off its plane");
        }
    }
}
