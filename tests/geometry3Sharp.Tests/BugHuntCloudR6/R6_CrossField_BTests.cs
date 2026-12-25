using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_CrossField_BTests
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

        // AlignCreases: "align a cross direction with the crease edges (dihedral angle above CreaseAngleDegrees)". The plate is flat: no edge
        // has a dihedral angle, so AlignCreases must change nothing and the field is along the axes (energy 0, all boundary terms met).
        // One side of the diagonal (12, 18) is split at its middle (25) and the gap closed by the zero area triangle (18, 12, 25):
        // its normal is (0,0,0), the dot product 0 is below cos(30), so its three edges are taken for creases and pull the field to the diagonal.
        [Fact]
        public void ZeroAreaTriangle_InAFlatPlate_IsTakenForACrease()
        {
            DMesh3 m = PlateVertices();
            int k = m.AppendVertex(new Vector3d(2.5, 2.5, 0));
            Assert.Equal(25, k);
            PlateTriangles(m, new Index3i(12, 13, 18));
            Assert.True(m.AppendTriangle(12, 13, k) >= 0); Assert.True(m.AppendTriangle(k, 13, 18) >= 0);
            int flat = m.AppendTriangle(18, 12, k);
            Assert.True(flat >= 0);
            Assert.Equal(34, m.TriangleCount);
            foreach (int t in m.TriangleIndices())
                if (t != flat) Assert.True(m.GetTriNormal(t).z > 0.999, "premise: every triangle with an area faces up");

            int wv;
            var off = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, off.Compute());
            Assert.True(WorstDeviation(off, out wv) < 1e-3, "premise: without AlignCreases the field is along the axes");

            var cf = new CrossField(m) { AlignCreases = true, CreaseAngleDegrees = 30 };
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            double worst = WorstDeviation(cf, out wv);
            Assert.True(worst < 1 && cf.SingularFaces.Count == 0, "flat plate without any crease, AlignCreases: the cross at vertex " + wv + " is " + worst
                + " degrees off the axes (exact 0), singular faces " + cf.SingularFaces.Count + " (exact 0), energy " + cf.Eigenvalue + " (exact 0)");
        }

        // IndexSum: "the sum of the indices of all faces; chi on a closed surface"; a tetrahedron has chi = 4 - 6 + 4 = 2. The turning of the
        // transport around the four faces is 5.2360, 3.6652, 1.5708, 2.0944 (sum 4 pi = 2 pi chi); Wrap(sum rho) takes 2 pi off the
        // first two, which are above pi, and each of these faces loses a whole index 1: 2 - 2 = 0.
        [Fact]
        public void Tetrahedron_IndexSum_IsNotTheEulerCharacteristic()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(10, 0, 0));
            m.AppendVertex(new Vector3d(0, 10, 0)); m.AppendVertex(new Vector3d(0, 0, 10));
            Assert.True(m.AppendTriangle(0, 2, 1) >= 0); Assert.True(m.AppendTriangle(0, 1, 3) >= 0);
            Assert.True(m.AppendTriangle(1, 2, 3) >= 0); Assert.True(m.AppendTriangle(0, 3, 2) >= 0);
            Assert.True(m.IsClosed(), "premise: closed");
            Assert.Equal(2, m.VertexCount - m.EdgeCount + m.TriangleCount);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            Assert.True(cf.Converged, "premise: converged");
            Assert.True(Math.Abs(cf.IndexSum - 2) < 1e-9, "tetrahedron: IndexSum " + cf.IndexSum + ", the Euler characteristic is 2; face indices (units of 1/4) "
                + cf.FaceIndex(0) + ", " + cf.FaceIndex(1) + ", " + cf.FaceIndex(2) + ", " + cf.FaceIndex(3));
        }
    }
}
