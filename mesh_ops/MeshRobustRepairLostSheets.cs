using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Do the open parts that a repair result lacks bound a solid that is missing in it (#1786)? One part by itself can be a loose sheet, which bounds nothing, and still be the wall of a box that the
    /// file stores as separate walls with gaps. So the whole input is asked, at points just beside triangles of every lost piece, on both sides. A point is solid in the input if more than the
    /// share Enclosed of the rays from it cross the input an odd number of times, whichever way its walls run. Or, for shells that lie in each other, where the rays are even: if more than that share
    /// of the rays hit anything and the winding number is above Enclosed in size (alone it says too little: it adds up beside a stack of sheets, and between walls that run in mixed directions). Beside a
    /// flat sheet half of the rays hit it. A deep bowl counts as a solid too: nobody knows which it is. A lost part is a group of surfaces that lie close together, so each of its pieces is asked by
    /// itself, once with everything and once without the pieces more than Larger times its size (under a small box on a larger leaf half of the rays cross the leaf as well), and beside the largest triangles of a piece some of all sizes (a box that shares a corner with the leaf)
    /// </summary>
    internal static class MeshRobustRepairLostSheets
    {
        /// <summary> between the 1/2 beside a sheet and the 1 in a closed solid </summary>
        internal const double Enclosed = 0.75;
        /// <summary> how far beside the triangle, a fraction of the diagonal of the part's box </summary>
        internal const double Beside = 1e-3;
        /// <summary> of each piece the largest triangles, and at most this many of the others, evenly spread by size </summary>
        internal const int Largest = 8, Spread = 56;

        /// <summary> pieces so many times as large as the one that is asked are also left out once </summary>
        internal const double Larger = 2;

        /// <summary> true if the input has solid beside a lost part where the result has none, and for a cancel </summary>
        internal static bool BoundASolid(DMesh3 input, DMesh3 result, IReadOnlyList<MeshRobustRepair.LostPart> parts, Func<bool> cancel)
        {
            var tree = new DMeshAABBTree3(input, true);
            Func<Vector3d, bool> kept = MeshRepairMetrics.SolidInside(result);
            Vector3d[] rays = MeshRobustRepairLoss.Directions();
            int count;
            int[] pieceOf = MeshRobustRepairPartSamples.parts_by_position(input, out count);
            double[] size = sizes(input, pieceOf, count);
            var hits = new List<int>();
            // -1, or the piece whose larger ones do not count
            Func<Vector3d, int, bool> enclosed = (p, piece) => {
                int odd = 0, hit = 0;
                for (int i = 0; i < rays.Length; ++i) {
                    hits.Clear();
                    int n = tree.FindAllHitTriangles(new Ray3d(p, rays[i]), hits);
                    if (piece >= 0) {
                        n = 0;
                        foreach (int t in hits)
                            n += size[pieceOf[input.GetTriangle(t).a]] <= Larger * size[piece] ? 1 : 0;
                    }
                    odd += n & 1;
                    hit += n > 0 ? 1 : 0;
                    if (hit + rays.Length - 1 - i <= Enclosed * rays.Length)     // (odd is at most hit)
                        return false;
                }
                return odd > Enclosed * rays.Length || (piece < 0 && Math.Abs(tree.FastWindingNumber(p)) > Enclosed);
            };
            foreach (List<int> largest in pieces(input, pieceOf, lost(input, result, parts))) {
                int own = pieceOf[input.GetTriangle(largest[0]).a];
                double beside = Beside * diagonal(input, largest);
                var area = new Dictionary<int, double>();
                foreach (int t in largest)
                    area[t] = input.GetTriArea(t);
                largest.Sort((a, b) => area[a] != area[b] ? area[b].CompareTo(area[a]) : a.CompareTo(b));
                int step = 1 + Math.Max(0, largest.Count - Largest - 1) / Spread;
                for (int k = 0; k < largest.Count; k += k < Largest - 1 ? 1 : step) {
                    if (cancel())
                        return true;
                    Vector3d c = input.GetTriCentroid(largest[k]), n = beside * input.GetTriNormal(largest[k]);
                    foreach (Vector3d p in new[] { c + n, c - n })
                        if ((enclosed(p, -1) || enclosed(p, own)) && kept(p) == false)
                            return true;
                }
            }
            return false;
        }

        // each list split into what hangs together (corners at the same position are one)
        static IEnumerable<List<int>> pieces(DMesh3 input, int[] pieceOf, List<List<int>> parts)
        {
            foreach (List<int> part in parts) {
                var split = new Dictionary<int, List<int>>();
                var order = new List<List<int>>();
                foreach (int t in part) {
                    int piece = pieceOf[input.GetTriangle(t).a];
                    List<int> ids;
                    if (split.TryGetValue(piece, out ids) == false)
                        order.Add(split[piece] = ids = new List<int>());
                    ids.Add(t);
                }
                foreach (List<int> ids in order)
                    yield return ids;
            }
        }

        // per piece the diagonal of its box
        static double[] sizes(DMesh3 input, int[] pieceOf, int count)
        {
            var box = new AxisAlignedBox3d[count];
            for (int i = 0; i < count; ++i)
                box[i] = AxisAlignedBox3d.Empty;
            foreach (int t in input.TriangleIndices()) {
                Index3i tv = input.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    box[pieceOf[tv[k]]].Contain(input.GetVertex(tv[k]));
            }
            return Array.ConvertAll(box, b => b.DiagonalLength);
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
