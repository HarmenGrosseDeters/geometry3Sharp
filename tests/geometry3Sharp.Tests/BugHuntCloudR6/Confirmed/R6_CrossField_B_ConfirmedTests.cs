using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_CrossField_B_ConfirmedTests
    {
        // the angle (degrees, 0 .. 45) between the line of b and the nearest of the four directions of the cross of a
        static double CrossAngleDeg(Vector3d a, Vector3d b)
        {
            double c = Math.Min(1.0, Math.Abs(a.Dot(b)) / (a.Length * b.Length));
            double th = Math.Acos(c) * 180.0 / Math.PI;
            return Math.Min(th, 90.0 - th);
        }

        // vertices of a flat 4 x 4 plate at the integer points (x, y, 0), id = 5 y + x
        static DMesh3 PlateVertices()
        {
            var m = new DMesh3();
            for (int y = 0; y <= 4; ++y)
                for (int x = 0; x <= 4; ++x) m.AppendVertex(new Vector3d(x, y, 0));
            return m;
        }

        // the two triangles (a, b, d), (a, d, c) of each cell, without those in skip
        static void PlateTriangles(DMesh3 m, params Index3i[] skip)
        {
            for (int y = 0; y < 4; ++y)
                for (int x = 0; x < 4; ++x) {
                    int a = 5 * y + x, b = a + 1, c = a + 5, d = a + 6;
                    foreach (Index3i t in new[] { new Index3i(a, b, d), new Index3i(a, d, c) }) {
                        bool drop = false;
                        foreach (Index3i s in skip) if (s.a == t.a && s.b == t.b && s.c == t.c) drop = true;
                        if (!drop) Assert.True(m.AppendTriangle(t.a, t.b, t.c) >= 0, "premise: triangle appended");
                    }
                }
        }

        // the largest angle between the cross and the x axis over all vertices
        static double WorstDeviation(CrossField cf, out int worstVid)
        {
            double worst = -1; worstVid = -1;
            foreach (int v in cf.Mesh.VertexIndices()) {
                double d = CrossAngleDeg(cf.VertexDirection(v), new Vector3d(1, 0, 0));
                if (d > worst) { worst = d; worstVid = v; }
            }
            return worst;
        }

        // Class comment: z_j = exp(4 i rho_ij) z_i is the parallel transport along the edge ij, and the field passes through degenerate triangles.
        // On a flat plate with sides along x and y the cross along the axes has energy 0 and meets every boundary term exactly, so it is
        // the minimum, whatever the triangulation. Edge (12, 13) is split at the position of vertex 12: the new edge (12, 25) has the
        // length 0. Its transport must be that between the two frames (E_12 along (-1,-1), E_25 along (0,-1): 45 degrees apart); the code
        // takes atan2(0, 0) = 0 for both edge angles, so rho = pi, exp(4 i pi) = 1, ie the field is turned by 45 degrees across it.
        [Fact]
        public void ZeroLengthEdge_OnAFlatPlate_TurnsTheFieldBy45Degrees()
        {
            DMesh3 m = PlateVertices();
            int k = m.AppendVertex(m.GetVertex(12));
            Assert.Equal(25, k);
            PlateTriangles(m, new Index3i(12, 13, 18), new Index3i(7, 13, 12));
            Assert.True(m.AppendTriangle(12, k, 18) >= 0); Assert.True(m.AppendTriangle(k, 13, 18) >= 0);
            Assert.True(m.AppendTriangle(13, k, 7) >= 0); Assert.True(m.AppendTriangle(k, 12, 7) >= 0);
            Assert.Equal(34, m.TriangleCount);

            // premise: the plate without the split has the field along the axes
            DMesh3 plain = PlateVertices(); PlateTriangles(plain);
            var cf0 = new CrossField(plain);
            Assert.Equal(CrossFieldStatus.Success, cf0.Compute());
            int wv;
            Assert.True(WorstDeviation(cf0, out wv) < 1e-3, "premise: the plain plate has the field along the axes");

            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            Assert.True(cf.Converged, "premise: converged");
            double worst = WorstDeviation(cf, out wv);
            Assert.True(worst < 1 && cf.SingularFaces.Count == 0, "flat plate with a zero length edge: the cross at vertex " + wv + " is " + worst
                + " degrees off the axes (exact 0), singular faces " + cf.SingularFaces.Count + " (exact 0), energy " + cf.Eigenvalue + " (exact 0)");
        }
    }
}
