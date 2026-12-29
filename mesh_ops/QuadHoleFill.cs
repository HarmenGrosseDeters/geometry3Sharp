using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// The fallback of QuadRemesher for a closed input whose extracted faces do not close up (#2338, option A of
    /// docs/internal/design/QUAD_EXTRACTION_GUARANTEE.md, owner 2026-12-07). It runs only where the extraction and its repairs failed (the backstop
    /// of the closed guard), so a result that closes today is not touched. On the open polygon result:
    /// - A2: every hole (a loop of boundary edges: the loop of a dropped face) is split into faces of at most maxSides sides by chords inside
    ///   it (a diagonal of the loop projected on the plane of its Newell normal, exact orientation tests on the projected coordinates);
    /// - A3: a new face that faces away from the input surface (a folded face) is merged with the original face across one of its edges and the
    ///   merged loop is split again;
    /// - A4: a face that DPolyMesh.ToDMesh3 cannot triangulate without a cut on an edge of the mesh is split by a chord that is no edge.
    /// The result is used only if it is closed as polygons and as triangles, manifold, of the input's Euler characteristic and connected-component
    /// count, and every new face faces the input surface; otherwise null (the refusal stays). Termination and work: at most MaxHoles holes, MaxMerges A3 merges and
    /// MaxBlockedSplits A4 splits, so a bounded number of rounds, each O(F + n^3) for a hole of n, at most MaxHoleSides * maxSides (F the face count).
    /// </summary>
    internal static class QuadHoleFill
    {
        /// <summary> the A3 merges of one TryClose (each removes an original face) </summary>
        internal const int MaxMerges = 4;
        /// <summary> the largest area of a closed result over the input's area (the quads cut curved parts: 0.93 to 0.99 on the fuzzer's inputs) </summary>
        internal const double MaxAreaRatio = 1.1;
        /// <summary> the longest hole the fallback splits, in multiples of maxSides (8: 48 sides for quads up to hexagons; a dropped face of the
        /// extraction had 8 to 12 sides on the plate of #2338) </summary>
        internal const int MaxHoleSides = 8;
        /// <summary> the most holes the fallback fills (a result with more is a region the extraction lost, not a few dropped faces; the cap
        /// bounds the work: every round of the fill costs O(F)) </summary>
        internal const int MaxHoles = 64;
        /// <summary> the most A4 splits of blocked faces (each round builds and triangulates the mesh, O(F)) </summary>
        internal const int MaxBlockedSplits = 64;

        internal sealed class Faces
        {
            public List<int[]> List = new List<int[]>();
            public List<bool> Added = new List<bool>();
        }

        static long Key(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

        /// <summary> the closed polygon mesh, or null; added: the faces the fallback made </summary>
        internal static DPolyMesh TryClose(DPolyMesh r, DMesh3 surface, int maxSides, out int added) => TryClose(r, surface, maxSides, out added, out string _);

        /// <summary> as above; why: the reason it gave up (null on success); maxBlockedSplits: the cap of the A4 splits (tests) </summary>
        internal static DPolyMesh TryClose(DPolyMesh r, DMesh3 surface, int maxSides, out int added, out string why, int maxBlockedSplits = MaxBlockedSplits)
        {
            added = 0; why = "no result";
            if (r == null || r.FaceCount == 0 || maxSides < 3) return null;
            var faces = new Faces();
            int[] offs = r.FaceOffsets.ToArray(), idx = r.FaceIndices.ToArray();
            for (int f = 0; f < r.FaceCount; ++f) { faces.List.Add(idx.Skip(offs[f]).Take(offs[f + 1] - offs[f]).ToArray()); faces.Added.Add(false); }
            Func<int, Vector3d> pos = v => r.GetVertex(v);
            var tree = new DMeshAABBTree3(surface, true);
            Func<int[], bool> facing = loop => Facing(loop, pos, surface, tree);
            var edgeCount = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            foreach (int[] f in faces.List) for (int k = 0; k < f.Length; ++k) { long e = Key(f[k], f[(k + 1) % f.Length]); edgeCount[e] = edgeCount.TryGetValue(e, out int c) ? c + 1 : 1; }
            if (edgeCount.Values.Any(c => c > 2)) { why = "an edge has more than two faces"; return null; }
            List<int[]> first = Holes(faces.List);
            if (first == null) { why = "the hole edges do not form cycles"; return null; }
            if (first.Count > MaxHoles) { why = "too many holes: " + first.Count + ", above " + MaxHoles; return null; }
            // (the work budget: a round fills a hole or merges it with one original face, at most MaxMerges times; a merge can cut a hole that
            // passes a vertex twice into at most maxSides + 2 holes. So at most MaxHoles + MaxMerges * (maxSides + 3) rounds, each O(F))
            int budget = first.Count + MaxMerges * (maxSides + 3), merges = 0;
            // A2 and A3: the holes
            for (int round = 0; round <= budget; ++round) {
                List<int[]> holes = Holes(faces.List);
                if (holes == null) { why = "the hole edges do not form cycles after a merge"; return null; }
                if (holes.Count == 0) break;
                int[] hole = holes[0];
                // (a hole longer than MaxHoleSides times maxSides is a region the extraction lost, not a dropped face; the cap also bounds the
                // work of a split: O(n^3) per chord)
                if (hole.Length > MaxHoleSides * maxSides) { why = "a hole of " + hole.Length + " sides, above " + MaxHoleSides * maxSides; return null; }
                // A3 (before the split): a hole that faces away is merged with an original face across one of its edges
                if (!SplitInto(hole, pos, maxSides, EdgeSet(faces.List), facing, out List<int[]> pieces)) {
                    // (at most MaxMerges merges in all: a hole that needs more is not a dropped face but a region the extraction lost)
                    string what = hole.Length <= maxSides ? "a hole of " + hole.Length + " sides faces away" : "no split of a hole of " + hole.Length;
                    if (++merges > MaxMerges) { why = what + " after " + MaxMerges + " merges"; return null; }
                    if (!MergeWithNeighbour(faces, hole)) { why = what + ", and no neighbour to merge it with"; return null; }
                    continue;
                }
                foreach (int[] p in pieces) { faces.List.Add(p); faces.Added.Add(true); }
            }
            if (Holes(faces.List)?.Count != 0) { why = "holes left after the budget of " + budget + " rounds"; return null; }
            // A4: faces whose triangulation is blocked (every split adds a face of fewer sides; at most MaxBlockedSplits, each O(F))
            for (int round = 0; ; ++round) {
                DPolyMesh m = Build(r, faces.List);
                List<int> bad = BlockedFaces(m);
                if (bad.Count == 0) break;
                if (round == maxBlockedSplits) { why = "too many blocked faces: still " + bad.Count + " after " + maxBlockedSplits + " splits"; return null; }
                int f = bad[0];
                int[] loop = faces.List[f];
                HashSet<long> edges = EdgeSet(faces.List);
                if (loop.Length < 4 || !SplitInto(loop, pos, loop.Length - 1, edges, facing, out List<int[]> pieces, forceSplit: true)) { why = "blocked face not split"; return null; }
                faces.List.RemoveAt(f); faces.Added.RemoveAt(f);
                foreach (int[] p in pieces) { faces.List.Add(p); faces.Added.Add(true); }
            }
            DPolyMesh result = Build(r, faces.List);
#pragma warning disable G3EXP004
            if (QuadRemesher.OpenReason(result) != null) { why = "still open: " + QuadRemesher.OpenReason(result); return null; }
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(result);
            if (!pm.IsManifold || pm.MaxSides > maxSides) { why = "not manifold (edges " + pm.NonManifoldEdges + ", inconsistent " + pm.InconsistentEdges + ", vertices " + pm.NonManifoldVertices + ") or sides " + pm.MaxSides; return null; }
            // (the input's Euler characteristic of the vertices with triangles and its connected-component count, #2535)
            string topo = QuadRemesher.TopologyRefusal(result, surface, pm.EulerCharacteristic);
            if (topo != null) { why = topo; return null; }
            for (int f = 0; f < faces.List.Count; ++f) if (faces.Added[f] && !facing(faces.List[f])) { why = "a new face faces away"; return null; }
            // no double cover and nothing eaten by the merges: every vertex of the open result is still used, and the area is at most
            // MaxAreaRatio of the input's (a merge cascade that leaves a pillow of two faces over one region fails both)
            var usedBefore = new HashSet<int>(idx); var usedAfter = new HashSet<int>(faces.List.SelectMany(f => f));
            if (!usedBefore.IsSubsetOf(usedAfter)) { why = "the merges dropped vertices"; return null; }
            double area = 0, input = 0;
            DMesh3 tris = result.ToDMesh3(out int[] _);
            foreach (int t in tris.TriangleIndices()) area += tris.GetTriArea(t);
            foreach (int t in surface.TriangleIndices()) input += surface.GetTriArea(t);
            if (!(area <= MaxAreaRatio * input)) { why = "area " + (area / input).ToString("F3", System.Globalization.CultureInfo.InvariantCulture) + " of the input's"; return null; }
            double least = QuadRemesher.Coverage(result, surface, out double _);
            if (!(least >= QuadRemesher.MinOpenCoverage)) { why = "coverage " + least.ToString("F3", System.Globalization.CultureInfo.InvariantCulture); return null; }
#pragma warning restore G3EXP004
            added = faces.Added.Count(a => a); why = null;
            return result;
        }

        static DPolyMesh Build(DPolyMesh r, List<int[]> faces)
        {
            var m = new DPolyMesh();
            for (int v = 0; v < r.VertexCount; ++v) m.AppendVertex(r.GetVertex(v));
            foreach (int[] f in faces) m.AppendFace(f);
            return m;
        }

        static HashSet<long> EdgeSet(List<int[]> faces)
        {
            var s = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (int[] f in faces) for (int k = 0; k < f.Length; ++k) s.Add(Key(f[k], f[(k + 1) % f.Length]));
            return s;
        }

        /// <summary>
        /// the holes: loops of the directed edges that no face has, opposite to a boundary edge (so a hole filled as a face is oriented like its
        /// neighbours, its inside on the left). Where holes touch at a vertex (several hole edges leave it), a walk that comes back to a vertex of
        /// its loop cuts the part since then off as a hole of its own, so no hole passes a vertex twice. That makes the choice at such a vertex
        /// irrelevant: whichever way the walk leaves, the cycles between two visits of the vertex are fixed by the hole edges. null if an edge has
        /// more than two faces or the hole edges do not form cycles
        /// </summary>
        internal static List<int[]> Holes(List<int[]> faces)
        {
            var count = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            foreach (int[] f in faces)
                for (int k = 0; k < f.Length; ++k) { long u = Key(f[k], f[(k + 1) % f.Length]); count[u] = count.TryGetValue(u, out int c) ? c + 1 : 1; }
            if (count.Values.Any(c => c > 2)) return null;
            var outgoing = new SortedDictionary<int, List<int>>();
            foreach (int[] f in faces)
                for (int k = 0; k < f.Length; ++k) {
                    int a = f[k], b = f[(k + 1) % f.Length];
                    if (count[Key(a, b)] != 1) continue;
                    if (!outgoing.TryGetValue(b, out List<int> o)) outgoing[b] = o = new List<int>();
                    o.Add(a);                                                      // the hole runs b -> a
                }
            var holes = new List<int[]>();
            foreach (int start in outgoing.Keys.ToList()) {
                while (outgoing[start].Count > 0) {
                    var loop = new List<int>(); var at = new Dictionary<int, int>(); int v = start;
                    for (int guard = 0; ; ++guard) {
                        if (guard > count.Count) return null;
                        List<int> o = outgoing[v];
                        if (o.Count == 0) return null;
                        int w = o[0]; o.RemoveAt(0);
                        at[v] = loop.Count; loop.Add(v); v = w;
                        if (v == start) break;
                        if (!outgoing.ContainsKey(v)) return null;
                        // (back at a vertex of this loop: the part since then is a hole of its own, so that no hole passes a vertex twice)
                        if (at.TryGetValue(v, out int i)) {
                            holes.Add(loop.Skip(i).ToArray());
                            for (int k = i; k < loop.Count; ++k) at.Remove(loop[k]);
                            loop.RemoveRange(i, loop.Count - i);
                        }
                    }
                    holes.Add(loop.ToArray());
                }
            }
            return holes;
        }

        /// <summary> A3: the original face across the first edge of the hole that has one, merged into the hole (the face is removed) </summary>
        static bool MergeWithNeighbour(Faces faces, int[] hole)
        {
            for (int k = 0; k < hole.Length; ++k) {
                int a = hole[k], b = hole[(k + 1) % hole.Length];
                // the face with the directed edge b -> a (the hole runs a -> b)
                for (int f = 0; f < faces.List.Count; ++f) {
                    if (faces.Added[f]) continue;
                    int[] fv = faces.List[f]; int i = Array.IndexOf(fv, b);
                    if (i < 0 || fv[(i + 1) % fv.Length] != a) continue;
                    faces.List.RemoveAt(f); faces.Added.RemoveAt(f);
                    return true;
                }
            }
            return false;
        }

        /// <summary>
        /// A2: the loop split into faces of at most maxSides sides by chords that are diagonals of the projected loop and no edge of the mesh,
        /// each piece facing the surface; the most balanced chord first (then the shortest, then the first by index)
        /// </summary>
        static bool SplitInto(int[] loop, Func<int, Vector3d> pos, int maxSides, HashSet<long> edges, Func<int[], bool> facing, out List<int[]> pieces, bool forceSplit = false)
        {
            pieces = new List<int[]>();
            var work = new Stack<int[]>(); work.Push(loop);
            int guard = 0;
            while (work.Count > 0) {
                int[] l = work.Pop();
                if (l.Length < 3) return false;
                if (l.Length <= maxSides && !(forceSplit && l == loop)) {
                    if (!facing(l)) return false;
                    pieces.Add(l); continue;
                }
                if (++guard > 4 * loop.Length) return false;
                if (!BestChord(l, pos, edges, out int i, out int j) && !ShortestFacingChord(l, pos, edges, facing, out i, out j)) return false;
                edges.Add(Key(l[i], l[j]));
                work.Push(Sub(l, i, j)); work.Push(Sub(l, j, i));
            }
            return true;
        }

        static int[] Sub(int[] l, int i, int j)
        {
            var s = new List<int>();
            for (int k = i; ; k = (k + 1) % l.Length) { s.Add(l[k]); if (k == j) break; }
            return s.ToArray();
        }

        internal static bool BestChord(int[] l, Func<int, Vector3d> pos, HashSet<long> edges, out int bi, out int bj)
        {
            int n = l.Length; bi = bj = -1;
            Vector3d nw = Vector3d.Zero;
            Vector3d o = pos(l[0]);       // (relative to a vertex of the loop: the cross products stay small far from the origin)
            for (int k = 0; k < n; ++k) nw += (pos(l[k]) - o).Cross(pos(l[(k + 1) % n]) - o);
            if (!(nw.LengthSquared > 0)) return false;
            // (Normalize(0), not Normalized: nw scales with length squared, and Normalized zeroes a vector shorter than 2.2e-16)
            Vector3d e1 = (Math.Abs(nw.x) < Math.Abs(nw.y) ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0)).Cross(nw), unit = nw;
            e1.Normalize(0); unit.Normalize(0);
            Vector3d e2 = unit.Cross(e1);
            var p = new Vector2d[n];
            for (int k = 0; k < n; ++k) p[k] = new Vector2d(pos(l[k]).Dot(e1), pos(l[k]).Dot(e2));
            int bestBal = int.MaxValue; double bestLen = double.MaxValue;
            for (int i = 0; i < n; ++i)
                for (int j = i + 2; j < n; ++j) {
                    if (i == 0 && j == n - 1) continue;
                    int s1 = j - i + 1, s2 = n - (j - i) + 1, bal = Math.Max(s1, s2);
                    if (bal > bestBal) continue;
                    if (l[i] == l[j] || edges.Contains(Key(l[i], l[j]))) continue;
                    if (!Diagonal(p, i, j)) continue;
                    double len = (pos(l[i]) - pos(l[j])).Length;
                    if (bal < bestBal || len < bestLen) { bestBal = bal; bestLen = len; bi = i; bj = j; }
                }
            return bi >= 0;
        }

        // a loop that is not simple in the plane of its normal (a hole on a curved part): the shortest chord that is no edge and whose two parts
        // both face the surface (the checks of TryClose judge the result)
        static bool ShortestFacingChord(int[] l, Func<int, Vector3d> pos, HashSet<long> edges, Func<int[], bool> facing, out int bi, out int bj)
        {
            int n = l.Length; bi = bj = -1; double best = double.MaxValue;
            for (int i = 0; i < n; ++i)
                for (int j = i + 2; j < n; ++j) {
                    if ((i == 0 && j == n - 1) || l[i] == l[j] || edges.Contains(Key(l[i], l[j]))) continue;
                    double len = (pos(l[i]) - pos(l[j])).Length;
                    if (!(len < best) || !facing(Sub(l, i, j)) || !facing(Sub(l, j, i))) continue;
                    best = len; bi = i; bj = j;
                }
            return bi >= 0;
        }

        // the segment i-j is a diagonal of the counter-clockwise polygon p: inside the cone at i and at j, and it crosses no edge of p (exact
        // orientation tests on the coordinates)
        static bool Diagonal(Vector2d[] p, int i, int j)
        {
            int n = p.Length;
            if (!InCone(p, i, j) || !InCone(p, j, i)) return false;
            for (int k = 0; k < n; ++k) {
                int k1 = (k + 1) % n;
                if (k == i || k1 == i || k == j || k1 == j) continue;
                if (Cross(p[i], p[j], p[k], p[k1])) return false;
            }
            return true;
        }

        static int O(Vector2d a, Vector2d b, Vector2d c) => ExactPredicates.Orient2d(a, b, c);

        static bool InCone(Vector2d[] p, int i, int j)
        {
            int n = p.Length; Vector2d prev = p[(i - 1 + n) % n], cur = p[i], nxt = p[(i + 1) % n], q = p[j];
            if (O(prev, cur, nxt) > 0) return O(cur, q, prev) > 0 && O(q, cur, nxt) > 0;      // convex corner
            return !(O(cur, q, nxt) >= 0 && O(q, cur, prev) >= 0);                          // reflex corner
        }

        static bool Cross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = O(a, b, c), o2 = O(a, b, d), o3 = O(c, d, a), o4 = O(c, d, b);
            if (o1 * o2 < 0 && o3 * o4 < 0) return true;
            return (o1 == 0 && On(a, b, c)) || (o2 == 0 && On(a, b, d)) || (o3 == 0 && On(c, d, a)) || (o4 == 0 && On(c, d, b));
        }

        static bool On(Vector2d a, Vector2d b, Vector2d c) =>
            Math.Min(a.x, b.x) <= c.x && c.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= c.y && c.y <= Math.Max(a.y, b.y);

        // the face's Newell normal (relative to its first vertex) against the normal of the input triangle nearest to its centroid
        static bool Facing(int[] loop, Func<int, Vector3d> pos, DMesh3 surface, DMeshAABBTree3 tree)
        {
            Vector3d nw = Vector3d.Zero, c = Vector3d.Zero;
            Vector3d o = pos(loop[0]);
            for (int k = 0; k < loop.Length; ++k) { nw += (pos(loop[k]) - o).Cross(pos(loop[(k + 1) % loop.Length]) - o); c += pos(loop[k]); }
            c /= loop.Length;
            int tid = tree.FindNearestTriangle(c);
            return tid >= 0 && nw.Dot(surface.GetTriNormal(tid)) > 0;
        }

        // the faces that ToDMesh3 skips or cuts along an edge of the mesh (A4)
        static List<int> BlockedFaces(DPolyMesh m)
        {
            var skipped = new List<int>();
            DMesh3 t = m.ToDMesh3(out int[] map, skipped);
            var bad = new SortedSet<int>(skipped);
            int[] offs = m.FaceOffsets.ToArray(), idx = m.FaceIndices.ToArray();
            var edges = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int f = 0; f + 1 < offs.Length; ++f) for (int k = offs[f]; k < offs[f + 1]; ++k) edges.Add(Key(idx[k], idx[k + 1 < offs[f + 1] ? k + 1 : offs[f]]));
            for (int tid = 0; tid < map.Length; ++tid) {
                if (!t.IsTriangle(tid)) continue;
                int f = map[tid]; var own = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int k = offs[f]; k < offs[f + 1]; ++k) own.Add(Key(idx[k], idx[k + 1 < offs[f + 1] ? k + 1 : offs[f]]));
                Index3i tri = t.GetTriangle(tid);
                foreach (long e in new[] { Key(tri.a, tri.b), Key(tri.b, tri.c), Key(tri.c, tri.a) })
                    if (!own.Contains(e) && edges.Contains(e)) bad.Add(f);
            }
            return bad.ToList();
        }
    }
}
