using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_09_RowInFacePlane
    {
        // A closed box with outward faces, subdivided and rotated by 45 degrees about X, whose diagonal is 11 cells: rows of samples
        // lie in the planes of its long faces. A point with a larger x than every vertex is outside of the mesh, so its signed distance is
        // positive (InsideModes: "Parity count is basically mesh winding number", which is 0 there), at least the x distance.
        [Fact]
        public void SamplesBeyondTheMesh_ArePositive()
        {
            const double cell = 0.0625;
            DMesh3 mesh = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.3, 0.5, 0.5)), EdgeVertices = 4 }.Generate().MakeDMesh();
            double a = Math.PI / 4, c = Math.Cos(a), s = Math.Sin(a), half = 0.5 * (c + s), scale = 11 * cell / half;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = scale * mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(v.x, v.y * c - v.z * s, v.y * s + v.z * c));
            }
            Assert.True(mesh.IsClosed());
            var sdf = new CachingMeshSDF(mesh, cell, new DMeshAABBTree3(mesh, true));
            sdf.Initialize();

            double maxX = mesh.GetBounds().Max.x;
            int wrong = 0;
            string first = "";
            Vector3i n = sdf.Dimensions;
            for (int k = 0; k < n.z; ++k)
                for (int j = 0; j < n.y; ++j)
                    for (int i = 0; i < n.x; ++i) {
                        double x = sdf.GridOriginD.x + cell * i;
                        if (x <= maxX) continue;
                        float d = sdf.GetValue(new Vector3i(i, j, k));
                        if (d < x - maxX - 1e-5 && wrong++ == 0)
                            first = $"sample ({i}, {j}, {k}), {x - maxX:F4} beyond the mesh, has the value {d}";
                    }
            Assert.True(wrong == 0, $"{wrong} samples outside of the mesh are inside, eg {first}");
        }
    }
}
