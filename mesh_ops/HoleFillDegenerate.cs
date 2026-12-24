using System;
using g3;

namespace gs
{
    // The degenerate area of MeshRobustRepair.NotCleanReason (1e-12 of the squared diagonal of the bounds of the triangles), for the hole
    // fillers: a fill that reports success has no triangle below it where the loop has a triangulation without one (#3789)
    internal struct HoleFillDegenerate
    {
        readonly double scale, limit;

        HoleFillDegenerate(AxisAlignedBox3d box)
        {
            // (scale and limit as has_degenerate_triangles, so the two agree at every scale)
            scale = MeshRepairMetrics.unit_scale(box, -100, 100);
            double diag = (scale == 1) ? box.DiagonalLength : MeshRobustRepair.scaled_difference(box.Max, box.Min, scale).Length;
            limit = 1e-12 * diag * diag;
        }

        // the limit of the mesh as it is (a fill lies within the bounds of the loop and its surroundings, so filling does not move it in practice)
        public static HoleFillDegenerate Of(DMesh3 mesh)
        {
            return new HoleFillDegenerate(MeshRepairMetrics.TriangleBounds(mesh));
        }

        public bool Below(Vector3d a, Vector3d b, Vector3d c)
        {
            if (scale == 1)
                return MathUtil.Area(ref a, ref b, ref c) < limit;
            return 0.5 * MeshRobustRepair.scaled_difference(b, a, scale).Cross(MeshRobustRepair.scaled_difference(c, a, scale)).Length < limit;
        }

        // true if one of the triangles tris of mesh is below the limit
        public static bool Any(DMesh3 mesh, int[] tris)
        {
            if (tris == null || tris.Length == 0)
                return false;
            HoleFillDegenerate test = Of(mesh);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in tris) {
                if (mesh.IsTriangle(t) == false)
                    continue;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (test.Below(a, b, c))
                    return true;
            }
            return false;
        }
    }
}
