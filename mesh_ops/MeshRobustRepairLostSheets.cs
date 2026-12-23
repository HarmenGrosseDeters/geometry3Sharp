using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Do the open parts that a repair result lacks bound a solid that is missing in it (#1786)? One part by itself can be a loose sheet, which bounds nothing, and still be the wall of a box that the
    /// file stores as separate walls with gaps. So the whole input is asked, at points just beside the largest triangles of every lost part, on both sides. A point is solid in the input if more than the
    /// share Enclosed of the rays from it cross the input an odd number of times, whichever way its walls run. Or, for shells that lie in each other, where the rays are even: if more than that share
    /// of the rays hit anything and the winding number is above Enclosed in size (alone it says too little: it adds up beside a stack of sheets, and between walls that run in mixed directions). Beside a
    /// flat sheet half of the rays hit it. A deep bowl counts as a solid too: nobody knows which it is
    /// </summary>
    internal static class MeshRobustRepairLostSheets
    {
        /// <summary> between the 1/2 beside a sheet and the 1 in a closed solid </summary>
        internal const double Enclosed = 0.75;
        /// <summary> how far beside the triangle, a fraction of the diagonal of the part's box </summary>
        internal const double Beside = 1e-3;
        /// <summary> of each part, the largest first </summary>
        internal const int Triangles = 8;

        /// <summary> true if the input has solid beside a lost part where the result has none, and for a cancel </summary>
        internal static bool BoundASolid(DMesh3 input, DMesh3 result, IReadOnlyList<MeshRobustRepair.LostPart> parts, Func<bool> cancel)
        {
            var tree = new DMeshAABBTree3(input, true);
            Func<Vector3d, bool> kept = MeshRepairMetrics.SolidInside(result);
            Vector3d[] rays = MeshRobustRepairLoss.Directions();
            foreach (List<int> largest in lost(input, result, parts)) {
                double beside = Beside * diagonal(input, largest);
                var area = new Dictionary<int, double>();
                foreach (int t in largest)
                    area[t] = input.GetTriArea(t);
                largest.Sort((a, b) => area[a] != area[b] ? area[b].CompareTo(area[a]) : a.CompareTo(b));
                for (int k = 0; k < largest.Count && k < Triangles; ++k) {
                    if (cancel())
                        return true;
                    Vector3d c = input.GetTriCentroid(largest[k]), n = beside * input.GetTriNormal(largest[k]);
                    foreach (Vector3d p in new[] { c + n, c - n })
                        if (enclosed(tree, p, rays) && kept(p) == false)
                            return true;
                }
            }
            return false;
        }

        static bool enclosed(DMeshAABBTree3 tree, Vector3d p, Vector3d[] rays)
        {
            int odd = 0, hit = 0;
            foreach (Vector3d r in rays) {
                int n = tree.FindAllHitTriangles(new Ray3d(p, r));
                odd += n & 1;
                hit += n > 0 ? 1 : 0;
            }
            return odd > Enclosed * rays.Length || (hit > Enclosed * rays.Length && Math.Abs(tree.FastWindingNumber(p)) > Enclosed);
        }

        // the lost parts, and the pieces of the input that the check for lost parts does not judge because they have too few triangles, eg a wall of two: those that the result does not reach
        static List<List<int>> lost(DMesh3 input, DMesh3 result, IReadOnlyList<MeshRobustRepair.LostPart> parts)
        {
            var all = new List<List<int>>();
            var named = new HashSet<int>();
            foreach (MeshRobustRepair.LostPart part in parts) {
                all.Add(new List<int>(part.TriangleIds));
                named.UnionWith(part.TriangleIds);
            }
            var pieces = new MeshConnectedComponents(input);
            pieces.FindConnectedT();
            var tree = new DMeshAABBTree3(result, true);
            foreach (MeshConnectedComponents.Component piece in pieces.Components) {
                if (piece.Indices.Length >= MeshRobustRepairLostParts.MinTriangles || named.Contains(piece.Indices[0]))
                    continue;
                var ids = new List<int>(piece.Indices);
                double reach = MeshRobustRepairLostParts.PresentDistance * diagonal(input, ids), dsq;
                if (tree.FindNearestTriangle(input.GetTriCentroid(ids[0]), out dsq) == DMesh3.InvalidID || Math.Sqrt(dsq) >= reach)
                    all.Add(ids);
            }
            return all;
        }

        static double diagonal(DMesh3 input, List<int> triangles)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in triangles) {
                Index3i tv = input.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    box.Contain(input.GetVertex(tv[k]));
            }
            return box.DiagonalLength;
        }
    }
}
