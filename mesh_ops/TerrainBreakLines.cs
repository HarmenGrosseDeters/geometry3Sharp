// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Break lines of a terrain mesh: edges where the surface bends by more than MinAngle, split into
    /// crests (convex, eg the top edge of a bench face, Boeschungsoberkante) and toes (concave, the foot
    /// of a face, Boeschungsunterkante), chained into polylines. Best effort: where a break line does not
    /// run along mesh edges (on TerrainDualContouring output where it only clips a cell), its bend is
    /// spread over several edges, so the lines are about a cell off and can have gaps (open pit test, 1 m
    /// cells: 85% of the crest length found). For safety lines use complete, surveyed break lines.
    /// </summary>
    public class TerrainBreakLines
    {
        public DMesh3 Terrain;
        /// <summary> minimum bend angle between the two triangles of an edge (degrees) </summary>
        public double MinAngle = 20;
        /// <summary>
        /// polylines shorter than this are dropped (small kinks along the other kind of break line, eg a
        /// slightly convex edge on a toe); 0 = 3 x the mean edge length
        /// </summary>
        public double MinLineLength = 0;
        /// <summary>
        /// end points of open polylines closer than this are joined (the break line runs through a triangle
        /// there, eg where it only clips a cell of TerrainDualContouring); 0 = 3 x the mean edge length.
        /// Joined parts are straight segments, so the position lists may contain points between vertices;
        /// CrestVertices / ToeVertices are not joined.
        /// </summary>
        public double GapClosingDistance = 0;

        // outputs: polylines as positions and as vertex ids (same order)
        public List<List<Vector3d>> Crests = new List<List<Vector3d>>(), Toes = new List<List<Vector3d>>();
        public List<List<int>> CrestVertices = new List<List<int>>(), ToeVertices = new List<List<int>>();

        public TerrainBreakLines(DMesh3 terrain)
        {
            Terrain = terrain;
        }

        public bool Compute()
        {
            Crests.Clear(); Toes.Clear(); CrestVertices.Clear(); ToeVertices.Clear();
            double cosMin = Math.Cos(MinAngle * MathUtil.Deg2Rad);
            var crestEdges = new List<int>();
            var toeEdges = new List<int>();
            // which way the (consistently oriented) mesh faces: up = above the terrain. The triangle normals
            // with this sign, not each flipped up on its own, so vertical walls and overhangs are classified
            // correctly
            double nz = 0;
            foreach (int tid in Terrain.TriangleIndices())
                nz += Terrain.GetTriNormal(tid).z * Terrain.GetTriArea(tid);
            double up = (nz < 0) ? -1 : 1;
            foreach (int eid in Terrain.EdgeIndices()) {
                Index2i et = Terrain.GetEdgeT(eid);
                if (et.b < 0) continue;
                Vector3d n0 = up * Terrain.GetTriNormal(et.a), n1 = up * Terrain.GetTriNormal(et.b);
                if (n0.Dot(n1) > cosMin) continue;
                // convex if the far corner of the second triangle is below the plane of the first (exact)
                Index2i ev = Terrain.GetEdgeV(eid);
                Index3i t0 = Terrain.GetTriangle(et.a), t1 = Terrain.GetTriangle(et.b);
                int opp = (t1.a != ev.a && t1.a != ev.b) ? t1.a : (t1.b != ev.a && t1.b != ev.b) ? t1.b : t1.c;
                int side = (int)up * ExactPredicates.Orient3d(Terrain.GetVertex(t0.a), Terrain.GetVertex(t0.b), Terrain.GetVertex(t0.c), Terrain.GetVertex(opp));
                if (side != 0)
                    (side < 0 ? crestEdges : toeEdges).Add(eid);
            }
            double minLen = MinLineLength;
            if (minLen <= 0) {
                double sum = 0; int n = 0;
                foreach (int eid in Terrain.EdgeIndices()) { Index2i ev = Terrain.GetEdgeV(eid); sum += Terrain.GetVertex(ev.a).Distance(Terrain.GetVertex(ev.b)); n++; }
                minLen = 3 * sum / Math.Max(1, n);
            }
            prune(crestEdges, minLen);
            prune(toeEdges, minLen);
            chain(crestEdges, Crests, CrestVertices);
            chain(toeEdges, Toes, ToeVertices);
            double gap = (GapClosingDistance > 0) ? GapClosingDistance : minLen;
            close_gaps(Crests, gap);
            close_gaps(Toes, gap);
            return true;
        }

        // Join the end points of open polylines closer than gap, the closest pair first (a pair of ends of
        // the same polyline closes it). Joining moves no point, so the candidate pairs are found once (hash
        // grid) and taken in order of distance while both ends are still free; then the joined polylines
        // are assembled. (Was quadratic per join, cubic overall: 105 s for 1500 lines of real crests.)
        internal static void close_gaps(List<List<Vector3d>> lines, double gap)
        {
            int n = lines.Count;
            Func<int, bool> open = (i) => lines[i].Count >= 2 && lines[i][0].Distance(lines[i][lines[i].Count - 1]) >= 1e-9;
            // end e of line e / 2: the first point if e is even, the last if odd
            Func<int, Vector3d> endPoint = (e) => { var l = lines[e / 2]; return (e % 2 == 0) ? l[0] : l[l.Count - 1]; };
            double cellSize = Math.Max(gap, 1e-12);
            Func<Vector3d, Vector3i> cellOf = (p) => new Vector3i(MathUtil.FloorToIntSaturating(p.x / cellSize), MathUtil.FloorToIntSaturating(p.y / cellSize), MathUtil.FloorToIntSaturating(p.z / cellSize));
            var cells = new Dictionary<Vector3i, List<int>>();
            for (int e = 0; e < 2 * n; ++e) {
                if (open(e / 2) == false) continue;
                Vector3i c = cellOf(endPoint(e));
                List<int> l;
                if (cells.TryGetValue(c, out l) == false) cells[c] = l = new List<int>();
                l.Add(e);
            }
            var pairs = new List<KeyValuePair<double, Index2i>>();
            for (int e = 0; e < 2 * n; ++e) {
                if (open(e / 2) == false) continue;
                Vector3d p = endPoint(e);
                Vector3i c = cellOf(p);
                for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx) {
                            List<int> l;
                            if (cells.TryGetValue(new Vector3i(c.x + dx, c.y + dy, c.z + dz), out l) == false) continue;
                            foreach (int f in l) {
                                if (f <= e) continue;
                                double d = p.Distance(endPoint(f));
                                if (d < gap) pairs.Add(new KeyValuePair<double, Index2i>(d, new Index2i(e, f)));
                            }
                        }
            }
            pairs.Sort((x, y) => {
                int c = x.Key.CompareTo(y.Key);
                if (c != 0) return c;
                c = x.Value.a.CompareTo(y.Value.a);
                return (c != 0) ? c : x.Value.b.CompareTo(y.Value.b);
            });
            var joined = new int[2 * n];
            for (int e = 0; e < 2 * n; ++e) joined[e] = -1;
            // union-find of the joined lines, to tell a join of two chains from closing one
            var parent = new int[n];
            for (int i = 0; i < n; ++i) parent[i] = i;
            Func<int, int> find = null;
            find = (i) => { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
            var closedChain = new bool[n];
            foreach (var kv in pairs) {
                int e = kv.Value.a, f = kv.Value.b;
                if (joined[e] >= 0 || joined[f] >= 0) continue;
                int re = find(e / 2), rf = find(f / 2);
                if (closedChain[re] || closedChain[rf]) continue;
                joined[e] = f; joined[f] = e;
                if (re == rf) closedChain[re] = true;       // the two free ends of one chain: a ring
                else parent[rf] = re;
            }
            // assemble: chains from a free end, then the rings
            var result = new List<List<Vector3d>>();
            var visited = new bool[n];
            Action<int, bool> walk = (startEnd, ring) => {
                var line = new List<Vector3d>();
                int e = startEnd;
                while (true) {
                    int i = e / 2;
                    visited[i] = true;
                    var l = lines[i];
                    if (e % 2 == 0) line.AddRange(l);
                    else for (int k = l.Count - 1; k >= 0; --k) line.Add(l[k]);
                    int exit = e ^ 1, next = joined[exit];
                    if (next < 0 || (ring && next == startEnd)) break;
                    e = next;
                }
                if (ring) line.Add(line[0]);
                result.Add(line);
            };
            for (int i = 0; i < n; ++i) {
                if (visited[i]) continue;
                if (open(i) == false) { visited[i] = true; result.Add(lines[i]); continue; }
                if (joined[2 * i] < 0) walk(2 * i, false);
                else if (joined[2 * i + 1] < 0) walk(2 * i + 1, false);
            }
            for (int i = 0; i < n; ++i)
                if (visited[i] == false) walk(2 * i, true);
            lines.Clear();
            lines.AddRange(result);
        }

        static long edge_key(int a, int b) { return (long)Math.Min(a, b) * int.MaxValue + Math.Max(a, b); }

        // remove short spurs (dead-end pieces shorter than minLen hanging off a line, eg small kinks next to
        // a break line) and short isolated pieces; repeated until nothing changes
        void prune(List<int> edges, double minLen)
        {
            var set = new HashSet<long>(EdgeKeyComparer.Instance);
            var adj = new Dictionary<int, HashSet<int>>();
            foreach (int eid in edges) {
                Index2i ev = Terrain.GetEdgeV(eid);
                set.Add(edge_key(ev.a, ev.b));
                if (!adj.ContainsKey(ev.a)) adj[ev.a] = new HashSet<int>();
                if (!adj.ContainsKey(ev.b)) adj[ev.b] = new HashSet<int>();
                adj[ev.a].Add(ev.b); adj[ev.b].Add(ev.a);
            }
            bool changed = true;
            while (changed) {
                changed = false;
                foreach (int start in new List<int>(adj.Keys)) {
                    if (adj.ContainsKey(start) == false || adj[start].Count != 1) continue;
                    // walk from the dead end to the next junction or end
                    var chainV = new List<int>() { start };
                    int prev = -1, cur = start;
                    double len = 0;
                    while (true) {
                        int next = -1;
                        foreach (int nb in adj[cur]) if (nb != prev) { next = nb; break; }
                        if (next < 0) break;
                        len += Terrain.GetVertex(cur).Distance(Terrain.GetVertex(next));
                        chainV.Add(next);
                        prev = cur; cur = next;
                        if (adj[cur].Count != 2) break;
                    }
                    bool spur = adj[cur].Count >= 3, isolated = adj[cur].Count == 1;
                    if ((spur || isolated) && len < minLen) {
                        for (int k = 1; k < chainV.Count; ++k) {
                            int a = chainV[k - 1], b = chainV[k];
                            adj[a].Remove(b); adj[b].Remove(a);
                            set.Remove(edge_key(a, b));
                        }
                        foreach (int v in chainV)
                            if (adj.ContainsKey(v) && adj[v].Count == 0) adj.Remove(v);
                        changed = true;
                    }
                }
            }
            edges.RemoveAll(eid => { Index2i ev = Terrain.GetEdgeV(eid); return set.Contains(edge_key(ev.a, ev.b)) == false; });
        }

        // polylines through the edges: open chains between vertices of degree != 2, then closed loops
        void chain(List<int> edges, List<List<Vector3d>> lines, List<List<int>> vertexLines)
        {
            var adj = new Dictionary<int, List<int>>();
            foreach (int eid in edges) {
                Index2i ev = Terrain.GetEdgeV(eid);
                if (!adj.ContainsKey(ev.a)) adj[ev.a] = new List<int>();
                if (!adj.ContainsKey(ev.b)) adj[ev.b] = new List<int>();
                adj[ev.a].Add(ev.b); adj[ev.b].Add(ev.a);
            }
            var used = new HashSet<long>(EdgeKeyComparer.Instance);
            Func<int, int, long> key = (a, b) => (long)Math.Min(a, b) * int.MaxValue + Math.Max(a, b);
            Action<int, int> walk = (start, first) => {
                var line = new List<int>() { start };
                int prev = start, cur = first;
                used.Add(key(start, first));
                while (true) {
                    line.Add(cur);
                    if (adj[cur].Count != 2 || cur == start) break;
                    int next = (adj[cur][0] == prev) ? adj[cur][1] : adj[cur][0];
                    if (used.Contains(key(cur, next))) break;
                    used.Add(key(cur, next));
                    prev = cur; cur = next;
                }
                vertexLines.Add(line);
                var pts = new List<Vector3d>(line.Count);
                foreach (int v in line) pts.Add(Terrain.GetVertex(v));
                lines.Add(pts);
            };
            foreach (var kv in adj)
                if (kv.Value.Count != 2)
                    foreach (int nb in kv.Value)
                        if (!used.Contains(key(kv.Key, nb))) walk(kv.Key, nb);
            foreach (var kv in adj)
                foreach (int nb in kv.Value)
                    if (!used.Contains(key(kv.Key, nb))) walk(kv.Key, nb);
        }
    }
}
