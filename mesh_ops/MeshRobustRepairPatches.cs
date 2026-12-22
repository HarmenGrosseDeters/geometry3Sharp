using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The orientation of a triangle soup in which three or more triangles meet at some edges (MeshRobustRepair.WeldedOriented). Following the surface from triangle
    /// to triangle does not work there: which two of the triangles belong together is not known, and a wrong pair turns a whole piece.
    ///
    /// The surface of a solid has no border: of the triangles at an edge as many run one way as the other. So the input's own way round is the start, and patches
    /// (what hangs together over edges of two triangles that agree) are turned, the smallest first, as long as that shortens the border: the length of the
    /// edges, each times the surplus of one way. Patches that then agree are one patch in the next round. A patch is only turned if the border it saves is long for its
    /// area (AreaPerBorder): a large piece does not turn for a short seam, there the input's way is the better evidence.
    /// </summary>
    internal static class MeshRobustRepairPatches
    {
        const int MaxRounds = 100;
        // the area a patch may have per square of the border it saves. A triangle that is the wrong way round has at most 0.012, half a sphere 0.04
        const double AreaPerBorder = 0.25;

        /// <summary> turns triangles of tris (vertices of mesh, each triangle once); edges: how many of them each edge has (smaller vertex first) </summary>
        public static void Orient(DMesh3 mesh, List<Index3i> tris, Dictionary<Index2i, int> edges)
        {
            // the triangles at each edge, as 3 * triangle + its edge
            var ids = new Dictionary<Index2i, int>(edges.Count);
            var start = new int[edges.Count + 1];
            var length = new double[edges.Count];
            int ne = 0;
            double total = 0;
            foreach (var e in edges) {
                ids[e.Key] = ne;
                total += length[ne] = mesh.GetVertex(e.Key.a).Distance(mesh.GetVertex(e.Key.b));
                start[++ne] = e.Value;
            }
            for (int i = 0; i < ne; ++i)
                start[i + 1] += start[i];
            var on = new int[start[ne]];
            var edgeOf = new int[3 * tris.Count];
            var fill = new int[ne];
            var area = new double[tris.Count];
            for (int t = 0; t < tris.Count; ++t) {
                area[t] = MathUtil.Area(mesh.GetVertex(tris[t].a), mesh.GetVertex(tris[t].b), mesh.GetVertex(tris[t].c));
                for (int j = 0; j < 3; ++j) {
                    int e = ids[Edge(tris[t], j)];
                    edgeOf[3 * t + j] = e;
                    on[start[e] + fill[e]++] = 3 * t + j;
                }
            }
            var turned = new bool[tris.Count];
            Func<int, int> way = (k) => {
                int t = k / 3, j = k % 3;
                return (tris[t][j] < tris[t][(j + 1) % 3]) != turned[t] ? 1 : -1;
            };
            var surplus = new int[ne];
            for (int k = 0; k < edgeOf.Length; ++k)
                surplus[edgeOf[k]] += way(k);

            var patch = new int[tris.Count];
            var stack = new Stack<int>();
            for (int round = 0; round < MaxRounds; ++round) {
                for (int t = 0; t < patch.Length; ++t)
                    patch[t] = -1;
                var members = new List<List<int>>();
                var areas = new List<double>();
                var share = new List<Dictionary<int, int>>();      // (edge: the patch's own surplus there, for the edges that do not hold it together)
                for (int first = 0; first < tris.Count; ++first) {
                    if (patch[first] >= 0)
                        continue;
                    int p = members.Count;
                    var own = new List<int>();
                    var border = new Dictionary<int, int>();
                    double sum = 0;
                    patch[first] = p;
                    stack.Push(first);
                    while (stack.Count > 0) {
                        int t = stack.Pop();
                        own.Add(t);
                        sum += area[t];
                        for (int k = 3 * t; k < 3 * t + 3; ++k) {
                            int e = edgeOf[k], n = start[e + 1] - start[e];
                            if (n == 2 && surplus[e] == 0) {
                                int o = (on[start[e]] == k ? on[start[e] + 1] : on[start[e]]) / 3;
                                if (patch[o] < 0) {
                                    patch[o] = p;
                                    stack.Push(o);
                                }
                            } else if (n > 1) {
                                border.TryGetValue(e, out int s);
                                border[e] = s + way(k);
                            }
                        }
                    }
                    members.Add(own);
                    areas.Add(sum);
                    share.Add(border);
                }
                var order = new int[members.Count];
                for (int p = 0; p < order.Length; ++p)
                    order[p] = p;
                Array.Sort(order, (p, q) => areas[p] != areas[q] ? areas[p].CompareTo(areas[q]) : p.CompareTo(q));
                bool any = false;
                foreach (int p in order) {
                    double saved = 0;
                    foreach (var s in share[p])
                        saved += length[s.Key] * (Math.Abs(surplus[s.Key]) - Math.Abs(surplus[s.Key] - 2 * s.Value));
                    if (saved <= 1e-9 * total || areas[p] > AreaPerBorder * saved * saved)
                        continue;
                    foreach (var s in share[p])
                        surplus[s.Key] -= 2 * s.Value;
                    foreach (int t in members[p])
                        turned[t] = !turned[t];
                    any = true;
                }
                if (any == false)
                    break;
            }
            for (int t = 0; t < tris.Count; ++t)
                if (turned[t])
                    tris[t] = new Index3i(tris[t].a, tris[t].c, tris[t].b);
        }

        /// <summary> edge j of t, the smaller vertex first </summary>
        public static Index2i Edge(Index3i t, int j)
        {
            int a = t[j], b = t[(j + 1) % 3];
            return a < b ? new Index2i(a, b) : new Index2i(b, a);
        }
    }
}
