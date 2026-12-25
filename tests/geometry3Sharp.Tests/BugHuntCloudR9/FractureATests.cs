using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.FractureA
{
    public class FractureATests
    {
        static DMesh3 Box(double hx, double hy, double hz)
        {
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(hx, hy, hz)) };
            return gen.Generate().MakeDMesh();
        }

        // a box 1 x 1 x 10 is its own bounding box: about half of the evenly spread seeds are in its upper half.
        // The z coordinate is drawn from [Min.z, Min.z + Height], so all are in -5 .. -4
        [Fact]
        public void RandomSeeds_FillADeepBox()
        {
            List<Vector3d> seeds = SolidFracture.RandomSeeds(Box(.5, .5, 5), 200, 1);
            Assert.Equal(200, seeds.Count);
            Assert.InRange(seeds.Count(s => s.z > 0), 50, 150);
        }

        // two materials on one flat side, half a unit of area each. Rough breaks may move vertices within the flat side,
        // but the seam between the materials must stay: every surface triangle keeps the group of the solid's triangle
        [Fact]
        public void RoughBreak_KeepsTheAreaOfEachSurfaceGroup()
        {
            DMesh3 box = Box(.5, .5, .5);
            box.EnableTriangleGroups();
            int next = 1;
            foreach (int tid in box.TriangleIndices().ToList())
                box.SetTriangleGroup(tid, box.GetTriNormal(tid).z > 0.5 ? next++ : 3);
            Assert.Equal(3, next);
            double worst = 0;
            for (int noise = 0; noise < 4; ++noise) {
                var f = new SolidFracture(box, new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) }) {
                    Roughness = 0.04, RoughnessSize = 0.2, RoughnessSeed = noise };
                Assert.True(f.Compute(), f.Error);
                double first = 0;
                foreach (SolidFracture.Piece p in f.Pieces)
                    foreach (int tid in p.Mesh.TriangleIndices())
                        if (p.Mesh.GetTriangleGroup(tid) == 1)
                            first += p.Mesh.GetTriArea(tid);
                worst = Math.Max(worst, Math.Abs(first - 0.5));
            }
            Assert.True(worst < 1e-6, "area of group 1 is off by " + worst);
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
