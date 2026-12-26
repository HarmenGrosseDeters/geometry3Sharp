// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Rough break faces of SolidFracture: borders of surface groups, small solids, how far the faces move (#3930, wave R9) </summary>
    public class SolidFractureRoughTests
    {
        // the box [0,w] x [0,h] x [0,d]; the diagonal of the top runs from (0,0) to (w,h), triangles 0 and 1 are the top
        static DMesh3 BoxMesh(double w, double h, double d)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < 8; ++i)
                mesh.AppendVertex(new Vector3d((i & 1) * w, ((i >> 1) & 1) * h, (i >> 2) * d));
            int[] t = { 4,5,7, 4,7,6, 0,3,1, 0,2,3, 0,1,5, 0,5,4, 2,7,3, 2,6,7, 0,4,6, 0,6,2, 1,3,7, 1,7,5 };
            for (int k = 0; k < t.Length; k += 3)
                mesh.AppendTriangle(t[k], t[k + 1], t[k + 2]);
            return mesh;
        }

        static readonly Vector3d[] TwoSeeds = { new Vector3d(.25, .5, .5), new Vector3d(.75, .5, .5) };

        static SolidFracture Rough(DMesh3 solid, IReadOnlyList<Vector3d> seeds, int noise, double roughness = 0.04, double size = 0.4)
        {
            var f = new SolidFracture(solid, seeds) { Roughness = roughness, RoughnessSize = size, RoughnessSeed = noise };
            Assert.True(f.Compute(), f.Error);
            foreach (SolidFracture.Piece p in f.Pieces)
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Mesh) ?? "");
            return f;
        }

        // the vertices of the inner faces on the top z = height
        static List<Vector3d> Outline(SolidFracture f, double height)
        {
            var result = new HashSet<Vector3d>();
            foreach (SolidFracture.Piece p in f.Pieces)
                foreach (int tid in p.Mesh.TriangleIndices().Where(t => p.Mesh.GetTriangleGroup(t) == f.InteriorGroup))
                    for (int k = 0; k < 3; ++k) {
                        Vector3d v = p.Mesh.GetVertex(p.Mesh.GetTriangle(tid)[k]);
                        if (v.z >= height * (1 - 1e-9)) result.Add(v);
                    }
            return result.ToList();
        }

        [Fact]
        public void TheBorderOfTwoGroupsOnAFlatSide_StaysWhereItIs()
        {
            DMesh3 box = BoxMesh(1, 1, 1);
            box.EnableTriangleGroups(3);
            box.SetTriangleGroup(0, 1);
            box.SetTriangleGroup(1, 2);
            for (int noise = 1; noise <= 8; ++noise) {
                SolidFracture f = Rough(box, TwoSeeds, noise);
                double one = 0, two = 0;
                foreach (SolidFracture.Piece p in f.Pieces)
                    foreach (int tid in p.Mesh.TriangleIndices()) {
                        int g = p.Mesh.GetTriangleGroup(tid);
                        if (g != 1 && g != 2) continue;
                        if (g == 1) one += p.Mesh.GetTriArea(tid); else two += p.Mesh.GetTriArea(tid);
                        Vector3d c = p.Mesh.GetTriCentroid(tid);
                        Assert.True(g == 1 ? c.y < c.x : c.y > c.x, "group " + g + " at " + c);
                    }
                Assert.InRange(one, 0.5 - 1e-9, 0.5 + 1e-9);
                Assert.InRange(two, 0.5 - 1e-9, 0.5 + 1e-9);
                // the rest of the outline is as jagged as without groups
                Assert.True(Outline(f, 1).Max(v => Math.Abs(v.x - 0.5)) > 1e-3);
            }
        }

        [Fact]
        public void OneGroup_OrNone_GivesTheSameFaces()
        {
            DMesh3 plain = BoxMesh(1, 1, 1), grouped = BoxMesh(1, 1, 1);
            grouped.EnableTriangleGroups(3);
            Assert.Equal(Rough(plain, TwoSeeds, 1).Pieces.SelectMany(p => p.Mesh.Vertices()), Rough(grouped, TwoSeeds, 1).Pieces.SelectMany(p => p.Mesh.Vertices()));
        }

        // a cube of size 1, the top with a column of 64 small square cells at x = 0.5
        static DMesh3 CubeWithAFineColumn()
        {
            const int n = 64;
            var mesh = new DMesh3();
            double[] xs = { 0, 0.5, 0.5 + 1.0 / n, 1 };
            var top = new int[4, n + 1];
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j <= n; ++j)
                    top[i, j] = mesh.AppendVertex(new Vector3d(xs[i], j / (double)n, 1));
            int b00 = mesh.AppendVertex(new Vector3d(0, 0, 0)), b10 = mesh.AppendVertex(new Vector3d(1, 0, 0)),
                b11 = mesh.AppendVertex(new Vector3d(1, 1, 0)), b01 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < n; ++j) {
                    mesh.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    mesh.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                }
                mesh.AppendTriangle(b00, top[i + 1, 0], top[i, 0]);
                mesh.AppendTriangle(b11, top[i, n], top[i + 1, n]);
            }
            for (int j = 0; j < n; ++j) {
                mesh.AppendTriangle(b10, top[3, j + 1], top[3, j]);
                mesh.AppendTriangle(b01, top[0, j], top[0, j + 1]);
            }
            mesh.AppendTriangle(b00, b10, top[3, 0]);
            mesh.AppendTriangle(b10, b11, top[3, n]);
            mesh.AppendTriangle(b11, b01, top[0, n]);
            mesh.AppendTriangle(b01, b00, top[0, 0]);
            mesh.AppendTriangle(b00, b11, b10);
            mesh.AppendTriangle(b00, b01, b11);
            return mesh;
        }

        [Theory]
        [InlineData(-20)]        // a micrometre in metres
        [InlineData(-60)]
        [InlineData(20)]
        public void SmallAndLargeSolids_GiveTheSameBits(int exponent)
        {
            const double cut = 0.5 + 0.3 / 64;
            double scale = Math.Pow(2, exponent);
            DMesh3 cube = CubeWithAFineColumn(), scaled = CubeWithAFineColumn();
            MeshTransforms.Scale(scaled, scale);
            var seeds = new[] { new Vector3d(cut - .25, .5, .5), new Vector3d(cut + .25, .5, .5) };
            SolidFracture f = Rough(cube, seeds, 1), g = Rough(scaled, seeds.Select(s => s * scale).ToList(), 1);
            Assert.True(Outline(f, 1).Max(v => Math.Abs(v.x - cut)) > 1e-4);
            Assert.Equal(f.Pieces.SelectMany(p => p.Mesh.Vertices()).Select(v => v * scale), g.Pieces.SelectMany(p => p.Mesh.Vertices()));
            Assert.Equal(f.Pieces.SelectMany(p => p.Mesh.Triangles()), g.Pieces.SelectMany(p => p.Mesh.Triangles()));
        }

        [Fact]
        public void BreakFaces_LeaveTheirPlane_ByAtMostThreeAndAHalfTimesTheRoughness()
        {
            // four seeds on a sphere about the centre: the centre is a corner of the break faces and a lattice point of the noise.
            // With the first noise it moves 3.2 times Roughness * diagonal off the face x + y + z = 0
            var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(.5, .5, .5)) };
            DMesh3 box = gen.Generate().MakeDMesh();
            var seeds = new[] { new Vector3d(3, 3, 3) / 8, new Vector3d(-3, -3, -3) / 8, new Vector3d(5, 1, -1) / 8, new Vector3d(-1, -5, 1) / 8 };
            var all = new List<double>();
            foreach (int noise in new[] { 3262, 1, 2, 3 }) {
                var f = new SolidFracture(box, seeds) { MinPieceFraction = 0, Roughness = 0.001, RoughnessSize = 0.2, RoughnessSeed = noise };
                Assert.True(f.Compute(), f.Error);
                var a = new HashSet<Vector3d>(f.Pieces.Single(p => p.SeedIndex == 0).Mesh.Vertices());
                List<double> off = f.Pieces.Single(p => p.SeedIndex == 1).Mesh.Vertices().Where(a.Contains)
                    .Select(q => Math.Abs(q.x + q.y + q.z) / Math.Sqrt(3) / (0.001 * Math.Sqrt(3))).ToList();
                Assert.True(off.Count > 10);
                all.AddRange(off);
            }
            Assert.InRange(all.Max(), 3, 2 * Math.Sqrt(3));
            Assert.True(all.Count(x => x > 2) < 0.02 * all.Count, all.Count(x => x > 2) + " of " + all.Count);
        }
    }
}
