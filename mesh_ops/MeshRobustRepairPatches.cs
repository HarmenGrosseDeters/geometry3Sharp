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
        public static void Orient(DMesh3 mesh, List<Index3i> tris, Dictionary<Index2i, int> edges, Func<bool> cancelF = null, bool parallel = true)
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
            var members = new List<List<int>>();
            var areas = new List<double>();
            var share = new List<Dictionary<int, int>>();      // (edge: the patch's own surplus there, for the edges that do not hold it together)
            Action find = () => {
                members.Clear();
                areas.Clear();
                share.Clear();
                for (int t = 0; t < patch.Length; ++t)
                    patch[t] = -1;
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
            };
            Action<int> turn = (p) => {
                foreach (var s in share[p])
                    surplus[s.Key] -= 2 * s.Value;
                foreach (int t in members[p])
                    turned[t] = !turned[t];
            };
            Action shorten = () => {
                for (int round = 0; round < MaxRounds; ++round) {
                    find();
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
                        turn(p);
                        any = true;
                    }
                    if (any == false)
                        return;
                }
            };
            shorten();

            // turning either side of a seam closes it equally well, so the border does not say which of them is inside out. Nothing in a solid has the winding number -1: the
            // patches with -1 in front of them are turned together, and the border is made short again. It stays if it is no longer than before
            find();
            List<int> insideOut = inside_out(mesh, tris, turned, members, share, area, cancelF, parallel);
            if (insideOut.Count > 0) {
                double before = border(surplus, length);
                var turnedBefore = (bool[])turned.Clone();
                foreach (int p in insideOut)
                    turn(p);
                shorten();
                if (border(surplus, length) > before + 1e-9 * total)
                    turned = turnedBefore;
            }
            for (int t = 0; t < tris.Count; ++t)
                if (turned[t])
                    tris[t] = new Index3i(tris[t].a, tris[t].c, tris[t].b);
        }

        /// <summary>
        /// turns the components of m (triangle ids without gaps) that are open and inside out: a closed one is oriented by its volume, an open one has none that is sure. Together with the others
        /// the winding number says it
        /// </summary>
        public static int TurnOpenInsideOut(DMesh3 m, Func<bool> cancelF, bool parallel = true)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            if (comps.Count < 2)
                return 0;
            var tris = new List<Index3i>();
            var area = new double[m.MaxTriangleID];
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                tris.Add(m.GetTriangle(t));
                area[t] = m.GetTriArea(t);
            }
            var members = new List<List<int>>();
            var share = new List<Dictionary<int, int>>();
            foreach (var c in comps.Components) {
                members.Add(new List<int>(c.Indices));
                var open = new Dictionary<int, int>();
                foreach (int t in c.Indices)
                    if (m.IsBoundaryTriangle(t)) { open[t] = 1; break; }
                share.Add(open);
            }
            var turned = new bool[tris.Count];
            Func<List<int>, double> areaOf = (list) => {
                double sum = 0;
                foreach (int c in list)
                    foreach (int t in members[c])
                        sum += area[t];
                return sum;
            };
            Action<List<int>> turn = (list) => {
                foreach (int c in list)
                    foreach (int t in members[c])
                        turned[t] = !turned[t];
            };
            // (one that is turned can show another: as long as less is inside out)
            List<int> found = inside_out(m, tris, turned, members, share, area, cancelF, parallel);
            for (int round = 0; found.Count > 0 && round < MaxTurns; ++round) {
                turn(found);
                List<int> next = inside_out(m, tris, turned, members, share, area, cancelF, parallel);
                if (areaOf(next) >= areaOf(found)) {
                    turn(found);
                    break;
                }
                found = next;
            }
            int n = 0;
            for (int t = 0; t < tris.Count; ++t)
                if (turned[t]) {
                    m.ReverseTriOrientation(t);
                    ++n;
                }
            return n;
        }
        const int MaxTurns = 8;

        /// <summary>
        /// has the reading a region that is inside out (winding number below -1/2) and that result does not have, of more than maxShare of its solid (winding number not 0)? By points at random
        /// </summary>
        public static bool LacksInsideOut(DMesh3 reading, DMesh3 result, double maxShare)
        {
            const int Points = 1 << 14, Block = 256;
            if (reading.TriangleCount == 0)
                return false;
            var tree = new DMeshAABBTree3(reading, true);
            tree.FastWindingNumber(Vector3d.Zero);
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            solid(Vector3d.Zero);
            AxisAlignedBox3d box = reading.CachedBounds;
            var lacks = new int[Points / Block];
            var all = new int[Points / Block];
            gParallel.ForEach(Interval1i.Range(lacks.Length), (b) => {
                var rnd = new Random(1 + b);
                for (int i = 0; i < Block; ++i) {
                    Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    double w = tree.FastWindingFor(p, 0.5);
                    if (Math.Abs(w) <= 0.5)
                        continue;
                    all[b]++;
                    if (w < -0.5 && solid(p) == false)
                        lacks[b]++;
                }
            });
            int n = 0, m = 0;
            for (int b = 0; b < all.Length; ++b) {
                n += lacks[b];
                m += all[b];
            }
            return n > maxShare * m;
        }

        static double border(int[] surplus, double[] length)
        {
            double sum = 0;
            for (int e = 0; e < surplus.Length; ++e)
                sum += Math.Abs(surplus[e]) * length[e];
            return sum;
        }

        // the patches that are inside out: the surface as it is oriented now has the winding number -1 in front of most of the patch and 0 behind it. The wall of a hollow space is none,
        // it has 0 in front and the solid behind it. Only patches that meet others: whole components are oriented later, by their volume and nesting
        static List<int> inside_out(DMesh3 mesh, List<Index3i> tris, bool[] turned, List<List<int>> members, List<Dictionary<int, int>> share, double[] area,
            Func<bool> cancelF, bool parallel)
        {
            const int Samples = 64;
            var found = new List<int>();
            var m = new DMesh3(false, false, false);
            for (int t = 0; t < tris.Count; ++t) {
                Index3i q = turned[t] ? new Index3i(tris[t].a, tris[t].c, tris[t].b) : tris[t];
                m.AppendTriangle(m.AppendVertex(mesh.GetVertex(q.a)), m.AppendVertex(mesh.GetVertex(q.b)), m.AppendVertex(mesh.GetVertex(q.c)));
            }
            var tree = new DMeshAABBTree3(m, true);
            tree.FastWindingNumber(Vector3d.Zero);      // (built here: the queries below run in parallel)
            double off = 1e-5 * m.CachedBounds.DiagonalLength;
            var turn = new bool[members.Count];
            Action<int> judge = (p) => {
                if (share[p].Count == 0 || (cancelF != null && cancelF()))
                    return;
                double inside = 0, all = 0;
                int n = Math.Min(Samples, members[p].Count);
                for (int i = 0; i < n; ++i) {
                    int t = members[p][(int)((long)i * members[p].Count / n)];
                    Vector3d normal = m.GetTriNormal(t), c = m.GetTriCentroid(t);
                    if (normal.LengthSquared < 0.5)
                        continue;
                    all += area[t];
                    if (tree.FastWindingFor(c + off * normal, 0.5) < -0.5 && Math.Abs(tree.FastWindingFor(c - off * normal, 0.5)) < 0.5)
                        inside += area[t];
                }
                turn[p] = inside > 0.5 * all;
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(members.Count), judge);
            else
                gParallel.ForEach_Sequential(Interval1i.Range(members.Count), judge);
            for (int p = 0; p < turn.Length; ++p)
                if (turn[p])
                    found.Add(p);
            return found;
        }

        /// <summary> edge j of t, the smaller vertex first </summary>
        public static Index2i Edge(Index3i t, int j)
        {
            int a = t[j], b = t[(j + 1) % 3];
            return a < b ? new Index2i(a, b) : new Index2i(b, a);
        }
    }
}
