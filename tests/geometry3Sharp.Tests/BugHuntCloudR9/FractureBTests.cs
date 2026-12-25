using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.FractureB
{
    public class FractureBTests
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

        // "seeds spread evenly inside the solid": a bar 1 x 1 x 4 has half of its volume above z = 2, so about 100 of 200
        // seeds lie there (standard deviation 7)
        [Fact]
        public void RandomSeeds_FillABarThatIsLongInZ()
        {
            List<Vector3d> seeds = SolidFracture.RandomSeeds(BoxMesh(1, 1, 4), 200, 1);
            Assert.Equal(200, seeds.Count);
            Assert.InRange(seeds.Count(s => s.z > 2), 60, 140);
        }

        // "the solid's surface keeps its groups": the top of a unit cube has two groups along its diagonal, 1/2 each.
        // A break that crosses the border moves the border's vertex
        [Fact]
        public void RoughFaces_KeepTheBorderOfTwoGroupsOnAFlatSide()
        {
            DMesh3 box = BoxMesh(1, 1, 1);
            box.EnableTriangleGroups(3);
            box.SetTriangleGroup(0, 1);
            box.SetTriangleGroup(1, 2);
            var seeds = new[] { new Vector3d(.25, .5, .5), new Vector3d(.75, .5, .5) };
            foreach (int noise in new[] { 1, 2 }) {
                var f = new SolidFracture(box, seeds) { Roughness = 0.04, RoughnessSize = 0.4, RoughnessSeed = noise };
                Assert.True(f.Compute(), f.Error);
                double area = 0;
                foreach (SolidFracture.Piece p in f.Pieces) {
                    foreach (int tid in p.Mesh.TriangleIndices()) {
                        if (p.Mesh.GetTriangleGroup(tid) == 1)
                            area += p.Mesh.GetTriArea(tid);
                    }
                }
                Assert.InRange(area, 0.5 - 1e-6, 0.5 + 1e-6);
            }
        }

        // "how far the break faces leave the flat faces, as a fraction of the diagonal (at most about twice this)": also for a
        // cut across the axes, here the plane x + y + z = 1.5 of a unit cube
        [Fact]
        public void RoughFaces_StayWithinTwiceTheRoughness_OnAnObliqueCut()
        {
            DMesh3 box = BoxMesh(1, 1, 1);
            var seeds = new[] { new Vector3d(.3, .3, .3), new Vector3d(.7, .7, .7) };
            const double roughness = 0.002;
            double most = 0;
            foreach (int noise in new[] { 313, 324, 29 }) {
                var f = new SolidFracture(box, seeds) { Roughness = roughness, RoughnessSize = 0.2, RoughnessSeed = noise };
                Assert.True(f.Compute(), f.Error);
                DMesh3 m = f.Pieces[0].Mesh;
                foreach (int tid in m.TriangleIndices()) {
                    if (m.GetTriangleGroup(tid) != f.InteriorGroup)
                        continue;
                    Index3i t = m.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d v = m.GetVertex(t[k]);
                        most = Math.Max(most, Math.Abs(v.x + v.y + v.z - 1.5) / Math.Sqrt(3));
                    }
                }
            }
            Assert.InRange(most / (roughness * Math.Sqrt(3)), 0.5, 2.2);
        }

        // a cube of the given size, the top with a column of 64 square cells of size / 64 at x = size / 2
        static DMesh3 CubeWithAFineColumn(double size)
        {
            const int n = 64;
            var mesh = new DMesh3();
            double[] xs = { 0, 0.5, 0.5 + 1.0 / n, 1 };
            var top = new int[4, n + 1];
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j <= n; ++j)
                    top[i, j] = mesh.AppendVertex(new Vector3d(xs[i] * size, j * size / n, size));
            int b00 = mesh.AppendVertex(new Vector3d(0, 0, 0)), b10 = mesh.AppendVertex(new Vector3d(size, 0, 0)),
                b11 = mesh.AppendVertex(new Vector3d(size, size, 0)), b01 = mesh.AppendVertex(new Vector3d(0, size, 0));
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

        // how far the outline of the break on the top leaves the straight line, as a fraction of the size
        static double Jag(double size)
        {
            const double cut = 0.5 + 0.3 / 64;
            var seeds = new[] { new Vector3d(cut - .25, .5, .5) * size, new Vector3d(cut + .25, .5, .5) * size };
            var f = new SolidFracture(CubeWithAFineColumn(size), seeds) { Roughness = 0.04, RoughnessSize = 0.4, RoughnessSeed = 1 };
            Assert.True(f.Compute(), f.Error);
            DMesh3 m = f.Pieces[0].Mesh;
            double most = 0;
            foreach (int tid in m.TriangleIndices()) {
                if (m.GetTriangleGroup(tid) != f.InteriorGroup)
                    continue;
                Index3i t = m.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d v = m.GetVertex(t[k]);
                    if (v.z >= size * (1 - 1e-9))
                        most = Math.Max(most, Math.Abs(v.x / size - cut));
                }
            }
            return most;
        }

        // "the outline of a break gets jagged where the surface is flat", whatever the unit: the same cube at size 1 and 2^-20
        [Fact]
        public void RoughFaces_JagTheOutline_OfASmallSolidToo()
        {
            Assert.True(Jag(1) > 1e-4, "size 1");
            Assert.True(Jag(1.0 / (1 << 20)) > 1e-4, "size 2^-20");
        }
    }
}
