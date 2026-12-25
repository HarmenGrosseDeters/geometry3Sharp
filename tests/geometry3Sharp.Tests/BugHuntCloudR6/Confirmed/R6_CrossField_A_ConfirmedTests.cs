using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_CrossField_A_ConfirmedTests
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

        // A flat square with one edge of length zero: the interior vertex 7 = (2, 1) is split into 7 and 25 at the same position (25 has the triangles
        // above, 7 those below), joined by two zero area triangles. The boundary asks for axis directions and the surface is flat, so the constant
        // axis-aligned cross has energy 0 and meets every term: it is the minimizer, without singularities. (With 25 moved up by 1e-9 the
        // same formulas give exactly that field.) rho = theta_ji + pi - theta_ij has no edge angle at length zero (atan2 of zeros),
        // so the frames of 7 (E towards 1, at 225 degrees) and 25 (E towards 6, at 180 degrees) are identified although they differ by 45 degrees.
        [Fact]
        public void ZeroLengthEdge_TurnsTheFieldOfAFlatSquareBy45Degrees()
        {
            foreach (double h in new[] { 1e-6, 0.0 }) {
                List<Vector3d> v; List<Index3i> t;
                Grid(4, out v, out t);
                v.Add(new Vector3d(2, 1 + h, 0));
                for (int k = 0; k < t.Count; ++k) {
                    Index3i x = t[k];
                    if (x.a != 7 && x.b != 7 && x.c != 7) continue;
                    bool upper = true;
                    for (int c = 0; c < 3; ++c) if (x[c] != 7 && x[c] != 8 && x[c] != 13 && x[c] != 12 && x[c] != 6) upper = false;
                    if (!upper) continue;
                    for (int c = 0; c < 3; ++c) if (x[c] == 7) x[c] = 25;
                    t[k] = x;
                }
                t.Add(new Index3i(7, 8, 25)); t.Add(new Index3i(7, 25, 6));
                DMesh3 m = Build(v, t);
                Assert.True(m.VertexCount == 26 && m.TriangleCount == 34 && m.VertexCount - m.EdgeCount + m.TriangleCount == 1, "premise: a disc");
                var cf = new CrossField(m);
                Assert.True(cf.Compute() == CrossFieldStatus.Success, "premise: " + cf.Status + " " + cf.Error);
                int at;
                double worst = WorstAngle(cf, Vector3d.AxisX, out at);
                string pre = h > 0 ? "premise (edge of length 1e-6): " : "edge of length 0: ";
                Assert.True(worst < 5, pre + "the cross at vertex " + at + " is " + worst + " degrees off the axes of a flat square, expected 0");
                Assert.True(cf.SingularFaces.Count == 0, pre + cf.SingularFaces.Count + " singular faces on a flat square, expected 0");
            }
        }
    }
}
