using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_CrossField_ATests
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

        // Seed: "the result does not depend on it (up to Tolerance)"; class comment: "Without terms ... it is fixed by the average of z over each component", and
        // "a rotation or a translation the same up to rounding". A flat plate has K1 = K2 = 0, so CurvatureAlignment gives no term (weight s (K1 - K2)^2 a^2 M = 0).
        // Phase of the constant field: E_i is the edge to the lowest neighbour id, along the diagonal for i, j >= 1 (z = -1 for an axis-aligned
        // cross) and along an axis for the vertices with i = 0 or j = 0 (z = +1). Areas: 3 + 1/3 + 1/6 + 1/6 = 11/3 against 16 - 11/3 = 37/3, so the
        // average is positive for the cross along the diagonal. That is what the plate in the plane z = 0 gets. Rotated by 30 degrees about x the
        // curvature is rounding noise (3e-17), the weights are about 1e-33 but > 0, the component goes to the eigenproblem with soft terms, which
        // cannot see them and skips the average: the phase is the one of the random start vector (30 to 40 degrees off, another for each Seed).
        [Fact]
        public void CurvatureAlignment_OnARotatedFlatPlate_GivesADirectionThatDependsOnTheSeed()
        {
            foreach (bool rotated in new[] { false, true }) {
                double c = rotated ? Math.Cos(Math.PI / 6) : 1, s = rotated ? Math.Sin(Math.PI / 6) : 0;
                List<Vector3d> v; List<Index3i> t;
                Grid(4, out v, out t);
                for (int k = 0; k < v.Count; ++k) v[k] = new Vector3d(v[k].x, c * v[k].y, s * v[k].y);
                DMesh3 m = Build(v, t);
                Vector3d diagonal = new Vector3d(1, c, s);
                for (uint seed = 0; seed < 5; ++seed) {
                    var cf = new CrossField(m) { AlignBoundary = false, CurvatureAlignment = 1, Seed = seed };
                    Assert.True(cf.Compute() == CrossFieldStatus.Success, "premise: " + cf.Status + " " + cf.Error);
                    Assert.True(cf.Converged, "premise: converged");
                    int at;
                    double worst = WorstAngle(cf, diagonal, out at);
                    Assert.True(worst < 1, (rotated ? "plate rotated by 30 degrees" : "premise (plate in z = 0)") + ", Seed " + seed + ": the cross at vertex "
                        + at + " is " + worst + " degrees off the diagonal of the plate, expected 0");
                }
            }
        }
    }
}
