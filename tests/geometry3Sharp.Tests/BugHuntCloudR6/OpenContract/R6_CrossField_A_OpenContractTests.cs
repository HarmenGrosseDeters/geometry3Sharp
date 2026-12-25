using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_CrossField_A_OpenContractTests
    {
        // the flat square [0, n]^2, unit cells, each cut by the diagonal (i, j) - (i+1, j+1); vertex id j * (n + 1) + i, normal +z
        static void Grid(int n, out List<Vector3d> v, out List<Index3i> t)
        {
            v = new List<Vector3d>(); t = new List<Index3i>();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) v.Add(new Vector3d(i, j, 0));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    t.Add(new Index3i(a, a + 1, a + n + 2));
                    t.Add(new Index3i(a, a + n + 2, a + n + 1));
                }
        }

        static DMesh3 Build(List<Vector3d> v, List<Index3i> t)
        {
            var m = new DMesh3();
            foreach (Vector3d p in v) m.AppendVertex(p);
            foreach (Index3i x in t) Assert.True(m.AppendTriangle(x.a, x.b, x.c) >= 0, "premise: triangle " + x + " was not accepted");
            return m;
        }

        // the angle (degrees, 0 .. 45) between the cross at vertex v and the line of the tangent vector dir
        static double CrossAngle(CrossField cf, int v, Vector3d dir)
        {
            double best = 90;
            for (int k = 0; k < 4; ++k) {
                Vector3d d = cf.VertexDirection(v, k);
                best = Math.Min(best, Math.Atan2(d.Cross(dir).Length, d.Dot(dir)) * 180 / Math.PI);
            }
            return best;
        }

        static double WorstAngle(CrossField cf, Vector3d dir, out int at)
        {
            double worst = -1; at = -1;
            foreach (int v in cf.Mesh.VertexIndices()) {
                double a = CrossAngle(cf, v, dir);
                if (!(a <= worst)) { worst = a; at = v; }
            }
            return worst;
        }

        // Class comment: "On a closed surface the indices sum to the Euler characteristic (Poincare-Hopf)"; IndexSum: "chi on a closed surface".
        // Tetrahedron (0,0,0), (1,0,0), (0,1,0), (0,0,1): V - E + F = 4 - 6 + 4 = 2. Its area weighted vertex normals are -(1,1,1)/sqrt 3, x, y, z, so the
        // normal image of the slanted face is an octant (pi / 2) and that of the other three (4 pi - pi / 2) / 3 = 7 pi / 6 each. 7 pi / 6 is more
        // than pi: Wrap makes it -5 pi / 6 and each such face loses 4 units of 1/4. The code gives IndexSum 0.
        [Fact]
        public void IndexSum_OfAClosedTetrahedron_IsNotTheEulerCharacteristic()
        {
            var m = Build(new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) },
                new List<Index3i> { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2), new Index3i(1, 2, 3) });
            Assert.True(m.IsClosed(), "premise: closed");
            Assert.True(m.VertexCount - m.EdgeCount + m.TriangleCount == 2, "premise: chi = 2");
            var cf = new CrossField(m);
            Assert.True(cf.Compute() == CrossFieldStatus.Success, "premise: " + cf.Status + " " + cf.Error);
            Assert.True(cf.Converged, "premise: converged");
            Assert.True(Math.Abs(cf.IndexSum - 2) < 1e-9, "IndexSum is " + cf.IndexSum + ", the Euler characteristic is 2 (face indices "
                + cf.FaceIndex(0) + ", " + cf.FaceIndex(1) + ", " + cf.FaceIndex(2) + ", " + cf.FaceIndex(3) + ")");
        }

        // Class comment: "crease edges (AlignCreases, dihedral angle above CreaseAngleDegrees ...)". A flat square has no edge with a dihedral angle above 0. One
        // triangle (12, 6, 25) has zero area: 25 = (1.5, 1.5) lies on the diagonal from 6 = (1, 1) to 12 = (2, 2) (a T-junction filled with a sliver). Its
        // normal is zero, so MeshTopology sees dot = 0 < cos 30 and its three edges get the hard crease terms along the diagonal: the cross
        // there is turned by 45 degrees. Right: no crease, so the same axis-aligned field as with AlignCreases = false (energy 0).
        [Fact]
        public void AlignCreases_TreatsAZeroAreaTriangleOfAFlatSquareAsACrease()
        {
            List<Vector3d> v; List<Index3i> t;
            Grid(4, out v, out t);
            v.Add(new Vector3d(1.5, 1.5, 0));
            int at = t.FindIndex(x => x.a == 6 && x.b == 7 && x.c == 12);
            Assert.True(at >= 0, "premise: the triangle below the diagonal");
            t[at] = new Index3i(12, 25, 7);
            t.Add(new Index3i(25, 6, 7));
            t.Add(new Index3i(12, 6, 25));
            DMesh3 m = Build(v, t);
            Assert.True(m.VertexCount - m.EdgeCount + m.TriangleCount == 1, "premise: a disc");
            foreach (bool creases in new[] { false, true }) {
                var cf = new CrossField(m) { AlignCreases = creases, CreaseAngleDegrees = 30 };
                Assert.True(cf.Compute() == CrossFieldStatus.Success, "premise: " + cf.Status + " " + cf.Error);
                int w;
                double worst = WorstAngle(cf, Vector3d.AxisX, out w);
                string pre = creases ? "AlignCreases on a flat square: " : "premise (AlignCreases = false): ";
                Assert.True(worst < 5, pre + "the cross at vertex " + w + " is " + worst + " degrees off the axes, expected 0 (no crease in a plane)");
            }
        }
    }
}
