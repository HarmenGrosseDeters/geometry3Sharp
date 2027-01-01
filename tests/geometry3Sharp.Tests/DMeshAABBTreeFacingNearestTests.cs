using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // DMeshAABBTree3.FindNearestFacingTriangle / HasFacingTriangle against the plain definition, and the work they save (#4634)
    public class DMeshAABBTreeFacingNearestTests
    {
        static Vector3d[] FaceNormals(DMesh3 mesh)
        {
            var normals = new Vector3d[mesh.MaxTriangleID];
            foreach (int t in mesh.TriangleIndices())
                normals[t] = mesh.GetTriNormal(t);
            return normals;
        }

        static int BruteForce(DMesh3 mesh, Vector3d p, Vector3d dir, Vector3d[] normals, double maxSqr, out double distSqr)
        {
            int best = DMesh3.InvalidID;
            double bestDot = 0;
            distSqr = double.MaxValue;
            foreach (int t in mesh.TriangleIndices()) {
                double d = MeshQueries.TriDistanceSqr(mesh, t, p), dot = normals[t].Dot(dir);
                if (!(dot > 0) || d > maxSqr)
                    continue;
                if (best == DMesh3.InvalidID || d < distSqr || (d == distSqr && dot > bestDot)) {      // (ascending IDs: the first of equals stays)
                    best = t;
                    distSqr = d;
                    bestDot = dot;
                }
            }
            return best;
        }

        // Triangles of all directions; a third of them again turned round, and again as they are, so that many are equally near. Shared corners give more ties
        static DMesh3 Soup(int seed, double scale, Vector3d offset)
        {
            var r = new Random(seed);
            var mesh = new DMesh3();
            Vector3d Next(double s) { return s * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5); }
            for (int i = 0; i < 400; ++i) {
                Vector3d c = Next(2);
                int a = mesh.AppendVertex(scale * (c + Next(0.3)) + offset), b = mesh.AppendVertex(scale * (c + Next(0.3)) + offset), d = mesh.AppendVertex(scale * (c + Next(0.3)) + offset);
                mesh.AppendTriangle(a, b, d);
                if (i % 3 == 0) {
                    Vector3d va = mesh.GetVertex(a), vb = mesh.GetVertex(b), vd = mesh.GetVertex(d);
                    mesh.AppendTriangle(mesh.AppendVertex(va), mesh.AppendVertex(vd), mesh.AppendVertex(vb));
                    mesh.AppendTriangle(mesh.AppendVertex(va), mesh.AppendVertex(vb), mesh.AppendVertex(vd));
                    mesh.AppendTriangle(a, mesh.AppendVertex(vb + scale * Next(0.3)), mesh.AppendVertex(vd + scale * Next(0.3)));
                }
            }
            return mesh;
        }

        [Theory]
        [InlineData(1.0, 0.0)]
        [InlineData(1.0, 1e6)]
        [InlineData(1.0 / 1073741824, 0.0)]
        [InlineData(1073741824.0, 0.0)]
        public void MatchesTheDefinition(double scale, double offset)
        {
            int found = 0, none = 0;
            for (int seed = 1; seed <= 4; ++seed) {
                DMesh3 mesh = Soup(seed, scale, new Vector3d(offset, -offset, 0));
                Vector3d[] normals = FaceNormals(mesh);
                var tree = new DMeshAABBTree3(mesh, true);
                double[] bounds = tree.BuildNormalBounds(normals);
                var r = new Random(100 + seed);
                for (int i = 0; i < 300; ++i) {
                    // free points, corners of the mesh (distance 0, many ties) and directions along an axis
                    Vector3d p = i % 3 == 0 ? mesh.GetVertex(r.Next(mesh.MaxVertexID))
                        : scale * 2.4 * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5) + new Vector3d(offset, -offset, 0);
                    Vector3d dir = i % 5 == 0 ? new Vector3d(0, 0, i % 2 == 0 ? 1 : -1)
                        : new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized;
                    double max = scale * (i % 4 == 0 ? 10 : 0.3 * r.NextDouble());
                    int expected = BruteForce(mesh, p, dir, normals, max * max, out double expectedSqr);
                    int tid = tree.FindNearestFacingTriangle(p, dir, normals, bounds, max * max, out double distSqr);
                    Assert.Equal(expected, tid);
                    Assert.Equal(expectedSqr, distSqr);
                    Assert.Equal(expected != DMesh3.InvalidID, tree.HasFacingTriangle(p, dir, normals, bounds, max * max));
                    if (expected == DMesh3.InvalidID) none++; else found++;
                }
            }
            Assert.True(found > 300 && none > 100, $"found {found}, none {none}");
        }

        // A tube of nu x 60 quads around the direction n; grow > 0 widens it towards the end z = 1, so all its normals lean away from the end
        static DMesh3 Tube(int nu, double grow, Quaterniond q)
        {
            var mesh = new DMesh3();
            const int nv = 60;
            for (int j = 0; j <= nv; ++j) {
                for (int i = 0; i < nu; ++i) {
                    double a = 2 * Math.PI * i / nu, z = (double)j / nv, rad = 0.5 + grow * z;
                    mesh.AppendVertex(q * new Vector3d(rad * Math.Cos(a), rad * Math.Sin(a), z));
                }
            }
            for (int j = 0; j < nv; ++j) {
                for (int i = 0; i < nu; ++i) {
                    int a = j * nu + i, b = j * nu + (i + 1) % nu;
                    mesh.AppendTriangle(a, b, b + nu);
                    mesh.AppendTriangle(a, b + nu, a + nu);
                }
            }
            return mesh;
        }

        // Points of a lid on a dense tube: thousands of triangles are nearly equally near. If none of them faces the lid the search must not test them one by one, and if
        // half of them do (by rounding, on the turned tube) it must stop at the nearest. Counted, not timed
        [Theory]
        [InlineData(0.05, false, 0)]
        [InlineData(0.0, true, 2500)]
        public void TestsFewTrianglesBesideADenseTube(double grow, bool turned, int maxTested)
        {
            Quaterniond q = turned ? new Quaterniond(new Vector3d(1, 2, 0.5).Normalized, 37) : Quaterniond.Identity;
            DMesh3 mesh = Tube(300, grow, q);
            Vector3d[] normals = FaceNormals(mesh);
            var tree = new DMeshAABBTree3(mesh, true);
            double[] bounds = tree.BuildNormalBounds(normals);
            Vector3d dir = q * Vector3d.AxisZ;
            for (int i = 0; i < 20; ++i) {
                double a = 0.7 * i, rad = 0.02 * i;
                Vector3d p = q * new Vector3d(rad * Math.Cos(a), rad * Math.Sin(a), 1.0);
                int expected = BruteForce(mesh, p, dir, normals, 1.0, out _);
                int tested = 0;
                tree.TriangleFilterF = t => { tested++; return true; };
                int tid = tree.FindNearestFacingTriangle(p, dir, normals, bounds, 1.0, out _);
                bool any = tree.HasFacingTriangle(p, dir, normals, bounds, 1.0);
                tree.TriangleFilterF = null;
                Assert.Equal(expected, tid);
                Assert.Equal(turned, any);
                // (near the axis all of the wall is equally near)
                Assert.True((maxTested > 0 && rad < 0.05) || tested <= maxTested, $"point {i}: {tested} of {mesh.TriangleCount} triangles tested");
            }
        }
    }
}
