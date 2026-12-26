using System;
using g3;

namespace gs
{
    // The degenerate area of MeshRobustRepair.NotCleanReason (1e-12 of the squared diagonal of the bounds of the triangles), for the hole
    // fillers: a fill that reports success does not bring the first such triangle into a mesh (#3789). Where the mesh has some already (a
    // small part beside a far one, a detail of a large model: the limit follows the whole mesh), the fill is as it would be without this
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

        // true if one of the triangles judged of the fill is below the limit, and none of the triangles outside the fill is
        public static bool Spoils(DMesh3 mesh, int[] judged, int[] fill)
        {
            if (Any(mesh, judged) == false)
                return false;
            HoleFillDegenerate test = Of(mesh);
            var ours = new System.Collections.Generic.HashSet<int>(fill);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices()) {
                if (ours.Contains(t))
                    continue;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (test.Below(a, b, c))
                    return false;
            }
            return true;
        }

        public static bool Spoils(DMesh3 mesh, int[] fill)
        {
            return Spoils(mesh, fill, fill);
        }

        // true if one of the triangles tris of mesh is below the limit
        static bool Any(DMesh3 mesh, int[] tris)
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
