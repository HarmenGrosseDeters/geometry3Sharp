using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// Internal switch for shared-wall bisector-cap cells with bit-exact wall cancellation (#2299, #2464).
        /// Enabled by default on qualifying closed DoubleSided meshes; setting to false forces the standard
        /// prism+wedge+corner path for A/B validation and benchmarking.
        /// </summary>
        internal bool BisectorCapsEnabled = true;

        /// <summary> (tests) bypasses the net-yield engagement gate so tiny border-transition regression domes can be exercised directly. </summary>
        internal bool BisectorCapsSkipYieldGate = false;

        /// <summary> Per-vertex umbrella valence cap bounding local polytope-clip work to O(1) per vertex (#2299). </summary>
        internal const int MaxBisectorVertexValence = 32;

        /// <summary> Number of interior core vertices whose corners were replaced by shared-wall bisector-cap cells in the last Compute(). </summary>
        internal int BisectorCapVertexCount;

        /// <summary> (tests) of the last Compute: core faces that got their prisms as well (<see cref="BisectorCapData.IsMixedBorderVert"/>) </summary>
        internal int BisectorBorderPrismCount;
        /// <summary> (tests) of the last Compute: edges between two core faces that got their wedge as well </summary>
        internal int BisectorBorderWedgeCount;

        /// <summary> (tests) number of emitted bisector cells that failed is_strictly_positive_polyhedron in the last Compute(). </summary>
        internal int BisectorNonPositiveCells;

        // Tagged convex polyhedron clipper (each face carries its source planeId, -1 for box walls, -1000 for internal bisectors).
        // Mirrors ConvexPolyhedron.Clip: tracks live vertices, classifies with 3-state side (-1/0/+1) so splits only occur
        // across strictly opposite signs (t in (0, 1)), chains exact unmatched reversed on-plane half-edges, and fails closed
        // on any malformed cap loop while distinguishing genuine empty intersection (LastClipAllOutside).
        sealed class TaggedCapPoly
        {
            public readonly List<Vector3d> Verts = new List<Vector3d>(24);
            public readonly List<(int planeId, List<int> loop)> Faces = new List<(int, List<int>)>(16);
            public bool LastClipAllOutside;

            public static TaggedCapPoly CreateBox(double B)
            {
                var p = new TaggedCapPoly();
                p.Verts.Add(new Vector3d(-B, -B, -B));
                p.Verts.Add(new Vector3d(+B, -B, -B));
                p.Verts.Add(new Vector3d(+B, +B, -B));
                p.Verts.Add(new Vector3d(-B, +B, -B));
                p.Verts.Add(new Vector3d(-B, -B, +B));
                p.Verts.Add(new Vector3d(+B, -B, +B));
                p.Verts.Add(new Vector3d(+B, +B, +B));
                p.Verts.Add(new Vector3d(-B, +B, +B));
                p.Faces.Add((-1, new List<int> { 0, 3, 2, 1 }));
                p.Faces.Add((-1, new List<int> { 4, 5, 6, 7 }));
                p.Faces.Add((-1, new List<int> { 0, 1, 5, 4 }));
                p.Faces.Add((-1, new List<int> { 2, 3, 7, 6 }));
                p.Faces.Add((-1, new List<int> { 0, 4, 7, 3 }));
                p.Faces.Add((-1, new List<int> { 1, 2, 6, 5 }));
                return p;
            }

            public bool Clip(Vector3d n, double rhs, int planeId, double eps)
            {
                int nv = Verts.Count;
                var dist = new double[nv];
                var side = new sbyte[nv]; // -1 inside, 0 on plane, +1 outside
                var used = new bool[nv];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi].loop;
                    for (int i = 0; i < face.Count; ++i)
                        used[face[i]] = true;
                }

                bool anyOutside = false, anyInside = false;
                for (int i = 0; i < nv; ++i) {
                    if (!used[i]) continue;
                    double d = n.Dot(Verts[i]) - rhs;
                    dist[i] = d;
                    if (d > eps) { side[i] = 1; anyOutside = true; }
                    else if (d < -eps) { side[i] = -1; anyInside = true; }
                    else { side[i] = 0; }
                }

                LastClipAllOutside = false;
                if (!anyOutside)
                    return true;
                if (!anyInside) {
                    Faces.Clear();
                    LastClipAllOutside = true;
                    return false;
                }

                var edgeSplit = new Dictionary<long, int>(PairKeys.Comparer);
                int GetCut(int u, int v)
                {
                    int a = u < v ? u : v;
                    int b = u < v ? v : u;
                    long key = ((long)a << 32) | (uint)b;
                    if (edgeSplit.TryGetValue(key, out int id)) return id;
                    double da = dist[a], db = dist[b];
                    double denom = da - db;
                    double t = denom != 0.0 ? da / denom : 0.5;
                    if (!(t >= 0.0 && t <= 1.0)) t = 0.5;
                    Vector3d p = Verts[a] + t * (Verts[b] - Verts[a]);
                    id = Verts.Count;
                    Verts.Add(p);
                    edgeSplit[key] = id;
                    return id;
                }

                var nextFaces = new List<(int, List<int>)>(Faces.Count + 1);
                var planeEdges = new HashSet<long>(PairKeys.Comparer);
                var planeEdgeList = new List<(int a, int b)>();

                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var (pid, face) = Faces[fi];
                    int m = face.Count;
                    var clipped = new List<int>(m + 1);
                    bool hasStrictlyInside = false;
                    for (int i = 0; i < m; ++i) {
                        int u = face[i];
                        int v = face[(i + 1) % m];
                        sbyte su = side[u];
                        sbyte sv = side[v];
                        if (su <= 0) {
                            clipped.Add(u);
                            if (su < 0) hasStrictlyInside = true;
                        }
                        if ((su < 0 && sv > 0) || (su > 0 && sv < 0)) {
                            clipped.Add(GetCut(u, v));
                        }
                    }

                    int write = 0;
                    for (int i = 0; i < clipped.Count; ++i) {
                        if (write == 0 || clipped[i] != clipped[write - 1])
                            clipped[write++] = clipped[i];
                    }
                    if (write > 1 && clipped[write - 1] == clipped[0])
                        write--;
                    if (write < clipped.Count)
                        clipped.RemoveRange(write, clipped.Count - write);

                    if (clipped.Count < 3 || !hasStrictlyInside)
                        continue;

                    nextFaces.Add((pid, clipped));
                    for (int i = 0; i < clipped.Count; ++i) {
                        int a = clipped[i];
                        int b = clipped[(i + 1) % clipped.Count];
                        bool aOn = a >= nv || side[a] == 0;
                        bool bOn = b >= nv || side[b] == 0;
                        if (aOn && bOn) {
                            long dk = ((long)a << 32) | (uint)b;
                            if (planeEdges.Add(dk))
                                planeEdgeList.Add((a, b));
                        }
                    }
                }

                var capNext = new Dictionary<int, int>();
                var capStarts = new List<int>();
                for (int i = 0; i < planeEdgeList.Count; ++i) {
                    int a = planeEdgeList[i].a;
                    int b = planeEdgeList[i].b;
                    long rev = ((long)b << 32) | (uint)a;
                    if (!planeEdges.Contains(rev)) {
                        if (capNext.ContainsKey(b)) {
                            Faces.Clear();
                            return false;
                        }
                        capNext[b] = a;
                        capStarts.Add(b);
                    }
                }

                if (capStarts.Count < 3) {
                    Faces.Clear();
                    return false;
                }

                capStarts.Sort();
                var usedCap = new HashSet<int>();
                int loopsAdded = 0;
                for (int i = 0; i < capStarts.Count; ++i) {
                    int start = capStarts[i];
                    if (usedCap.Contains(start)) continue;
                    var loop = new List<int>(capStarts.Count);
                    int cur = start;
                    int guard = capStarts.Count + 2;
                    while (guard-- > 0 && !usedCap.Contains(cur) && capNext.TryGetValue(cur, out int nxt)) {
                        usedCap.Add(cur);
                        loop.Add(cur);
                        cur = nxt;
                        if (cur == start) break;
                    }
                    if (cur != start || loop.Count < 3) {
                        Faces.Clear();
                        return false;
                    }
                    nextFaces.Add((planeId, loop));
                    loopsAdded++;
                }

                if (loopsAdded != 1 || nextFaces.Count < 4) {
                    Faces.Clear();
                    return false;
                }

                Faces.Clear();
                Faces.AddRange(nextFaces);
                return true;
            }
        }

        internal sealed class BisectorCapData
        {
            public readonly bool[] IsCapVert;           // vertex has valid pos/neg cap chains
            public readonly bool[] IsCoreFace;          // all 3 vertices of face are IsCapVert, cell validated, and coupled to an interior core vertex
            public readonly bool[] IsInteriorCoreVert;  // vertex is IsCapVert and ALL incident faces are IsCoreFace
            /// <summary> a vertex where the core region ends (cells for a part of its faces only) and that has convex and concave edges, see find_mixed_border_verts </summary>
            public readonly bool[] IsMixedBorderVert;
            public readonly Dictionary<int, List<Vector3d>>[] PosCaps;
            public readonly Dictionary<int, List<Vector3d>>[] NegCaps;
            public int InteriorCoreVertCount;

            public BisectorCapData(int nv, int nt, bool doPos, bool doNeg)
            {
                IsCapVert = new bool[nv];
                IsCoreFace = new bool[nt];
                IsInteriorCoreVert = new bool[nv];
                IsMixedBorderVert = new bool[nv];
                PosCaps = doPos ? new Dictionary<int, List<Vector3d>>[nv] : null;
                NegCaps = doNeg ? new Dictionary<int, List<Vector3d>>[nv] : null;
            }
        }

        static int lex_compare_vec(Vector3d a, Vector3d b)
        {
            if (a.x != b.x) return a.x < b.x ? -1 : 1;
            if (a.y != b.y) return a.y < b.y ? -1 : 1;
            if (a.z != b.z) return a.z < b.z ? -1 : 1;
            return 0;
        }

        static bool try_compute_symmetric_edge_miter(Vector3d n1, Vector3d n2, double d, double miterLimit, out Vector3d miterVec)
        {
            miterVec = Vector3d.Zero;
            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            if (!(sumLen > 1e-4) || !MathUtil.IsFinite(sumLen))
                return false;
            Vector3d u = sum / sumLen;
            bool swapped = lex_compare_vec(n2, n1) < 0;
            Vector3d m1 = swapped ? n2 : n1;
            double cosAlpha = MathUtil.Clamp(u.Dot(m1), 1e-15, 1.0);
            double miterRatio = 1.0 / cosAlpha;
            if (!(miterRatio <= miterLimit * (1.0 - 1e-5)))
                return false;
            miterVec = (d * miterRatio) * u;
            return MathUtil.IsFinite(miterVec.x) && MathUtil.IsFinite(miterVec.y) && MathUtil.IsFinite(miterVec.z);
        }

        /// <summary>
        /// Builds shared-wall bisector-cap vertex chains with bit-exact wall cancellation for closed DoubleSided
        /// meshes whose interior vertices do not trigger MiterLimit bevel clamping or endpoint-plane clipping (#2299, #2464).
        /// Only faces whose 3 vertices all have valid caps ("core faces") emit bisector cells (never extra standard
        /// prisms); any edge shared by two core faces cancels bit-for-bit and skips its edge wedge; any vertex
        /// surrounded purely by core faces skips its corner polyhedron. Non-core faces stay on the standard path.
        /// </summary>
        internal BisectorCapData build_bisector_caps(
            Vector3d[] workVerts, List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal, int[] patchId,
            Dictionary<long, List<HalfEdgeInc>> edgeInc, List<int>[] vertTris, List<List<int>>[] vertUmbrellas,
            Dictionary<long, int> vertTriToUmb, List<(int tri, int otherVert, int oppVert)>[] vertBoundaryEdges,
            double dWork, double miterLimit, bool doPos, bool doNeg)
        {
            int nv = workVerts.Length;
            int nt = tris.Count;
            var data = new BisectorCapData(nv, nt, doPos, doNeg);
            double B = 64.0;
            while (B < 8.0 * miterLimit) B *= 2.0;
            double maxNormR = miterLimit * (1.0 - 1e-5);

            // Step 1: Build cyclic umbrellas and evaluate each manifold interior vertex independently.
            for (int v = 0; v < nv; ++v) {
                if (is_cancelled()) return null;
                if (vertUmbrellas[v] == null || vertUmbrellas[v].Count != 1)
                    continue;
                if (vertBoundaryEdges != null && vertBoundaryEdges[v] != null && vertBoundaryEdges[v].Count > 0)
                    continue;
                var vTris = vertTris[v];
                if (vTris == null || vTris.Count < 3 || vTris.Count > MaxBisectorVertexValence)
                    continue;

                // Walk CCW cyclic fan around v: for face (v, w1, w2), next face shares (v, w2).
                var nextByW = new Dictionary<int, (int tri, int nextW)>(vTris.Count);
                bool fanOk = true;
                for (int i = 0; i < vTris.Count; ++i) {
                    int tid = vTris[i];
                    Index3i f = tris[tid];
                    int w1, w2;
                    if (f.a == v) { w1 = f.b; w2 = f.c; }
                    else if (f.b == v) { w1 = f.c; w2 = f.a; }
                    else { w1 = f.a; w2 = f.b; }
                    if (nextByW.ContainsKey(w1)) { fanOk = false; break; }
                    nextByW[w1] = (tid, w2);
                }
                if (!fanOk || nextByW.Count != vTris.Count)
                    continue;

                // Pick a geometry-canonical starting neighbor so cycW/cycF order is invariant under
                // vertex/triangle ID permutations and dictionary iteration order.
                Vector3d vPos = workVerts[v];
                int anyW = -1;
                foreach (var kv in nextByW) {
                    if (anyW < 0 || lex_compare_vec(workVerts[kv.Key], workVerts[anyW]) < 0)
                        anyW = kv.Key;
                }
                int k = vTris.Count;
                var cycF = new List<int>(k);
                var cycW = new List<int>(k);
                int cw = anyW;
                var seenW = new HashSet<int>();
                while (seenW.Add(cw) && nextByW.TryGetValue(cw, out var info)) {
                    cycW.Add(cw);
                    cycF.Add(info.tri);
                    cw = info.nextW;
                    if (cw == anyW) break;
                }
                if (cw != anyW || cycF.Count != k)
                    continue;

                // Verify every incident edge is strictly manifold, non-bevel-clamped, and not endpoint-clipped.
                var uniqueNormals = new List<Vector3d>(k);
                var uniquePatches = new List<int>(k);
                bool edgesOk = true;
                for (int i = 0; i < k; ++i) {
                    int w = cycW[i];
                    long eKey = edge_key(v, w);
                    if (!edgeInc.TryGetValue(eKey, out var inc) || inc.Count != 2) { edgesOk = false; break; }
                    var e0 = inc[0];
                    var e1 = inc[1];
                    if (!(e0.u == e1.v && e0.v == e1.u)) { edgesOk = false; break; }

                    int fPrev = cycF[(i - 1 + k) % k];
                    int fCurr = cycF[i];
                    Vector3d nCurr = faceNormal[fCurr];
                    int pCurr = patchId[fCurr];
                    bool dupN = false;
                    for (int j = 0; j < uniqueNormals.Count; ++j) {
                        if (is_same_offset_plane(uniquePatches[j], uniqueNormals[j], pCurr, nCurr)) { dupN = true; break; }
                    }
                    if (!dupN) {
                        uniqueNormals.Add(nCurr);
                        uniquePatches.Add(pCurr);
                    }

                    if (!is_same_offset_plane(patchId[fPrev], faceNormal[fPrev], patchId[fCurr], faceNormal[fCurr])) {
                        Vector3d nPrev = faceNormal[fPrev];
                        if (!try_compute_symmetric_edge_miter(nPrev, nCurr, dWork, miterLimit, out Vector3d miterVec)) {
                            edgesOk = false;
                            break;
                        }
                        int orient = manifold_edge_orient(vPos, workVerts[w], workVerts[cycW[(i + 1) % k]], workVerts[cycW[(i - 1 + k) % k]], nCurr, nPrev);
                        if (orient < 0 && doPos) {
                            var prof = new List<Vector3d>(4) { Vector3d.Zero, dWork * nCurr, miterVec, dWork * nPrev };
                            List<(Vector3d n, Vector3d origin, double offset, int patch)> cp = null;
                            collect_violated_endpoint_planes(v, fCurr, fPrev, vPos, workVerts[w], prof, nCurr, nPrev, dWork, +1.0, vertUmbrellas, vertTriToUmb, faceNormal, patchId, ref cp);
                            collect_violated_endpoint_planes(w, fCurr, fPrev, workVerts[w], vPos, prof, nCurr, nPrev, dWork, +1.0, vertUmbrellas, vertTriToUmb, faceNormal, patchId, ref cp);
                            if (cp != null) { edgesOk = false; break; }
                        } else if (orient > 0 && doNeg) {
                            var prof = new List<Vector3d>(4) { Vector3d.Zero, -dWork * nCurr, -miterVec, -dWork * nPrev };
                            List<(Vector3d n, Vector3d origin, double offset, int patch)> cp = null;
                            collect_violated_endpoint_planes(v, fCurr, fPrev, vPos, workVerts[w], prof, -nCurr, -nPrev, dWork, -1.0, vertUmbrellas, vertTriToUmb, faceNormal, patchId, ref cp);
                            collect_violated_endpoint_planes(w, fCurr, fPrev, workVerts[w], vPos, prof, -nCurr, -nPrev, dWork, -1.0, vertUmbrellas, vertTriToUmb, faceNormal, patchId, ref cp);
                            if (cp != null) { edgesOk = false; break; }
                        }
                    }
                }
                if (!edgesOk || uniqueNormals.Count < 3)
                    continue;

                uniqueNormals.Sort(lex_compare_vec);
                Vector3d normalSum = Vector3d.Zero;
                for (int i = 0; i < uniqueNormals.Count; ++i)
                    normalSum += uniqueNormals[i];

                // Require a strict smooth/moderate normal cone (n_i . nAvg > 0.7, ~45 deg half-angle):
                // skips sharp 90-degree box/polyhedron corners (preserving existing tiny-mesh polyhedra counts
                // and cell-graph gates) while covering 100% of smooth curved surface vertices.
                if (!try_strict_cone_axis(uniqueNormals, normalSum, out Vector3d nAvg))
                    continue;
                bool coneOk = true;
                for (int i = 0; i < uniqueNormals.Count; ++i) {
                    if (uniqueNormals[i].Dot(nAvg) <= 0.70) { coneOk = false; break; }
                }
                if (!coneOk)
                    continue;

                Dictionary<int, List<Vector3d>> pCap = null, nCap = null;
                if (doPos) {
                    pCap = build_vertex_distributive_cap(v, cycF, cycW, workVerts, faceNormal, patchId, dWork, +1.0, B, maxNormR);
                    if (pCap == null) continue;
                }
                if (doNeg) {
                    nCap = build_vertex_distributive_cap(v, cycF, cycW, workVerts, faceNormal, patchId, dWork, -1.0, B, maxNormR);
                    if (nCap == null) continue;
                }

                data.IsCapVert[v] = true;
                if (doPos) data.PosCaps[v] = pCap;
                if (doNeg) data.NegCaps[v] = nCap;
            }

            // Step 2: Validate every all-3-IsCapVert triangle independently (no cascading demotion across borders!).
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && is_cancelled()) return null;
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                if (!(data.IsCapVert[f.a] && data.IsCapVert[f.b] && data.IsCapVert[f.c]))
                    continue;

                bool ok = true;
                if (doPos && !validate_core_bisector_face(t, f, workVerts, faceNormal[t], data.PosCaps, isPos: true))
                    ok = false;
                if (ok && doNeg && !validate_core_bisector_face(t, f, workVerts, faceNormal[t], data.NegCaps, isPos: false))
                    ok = false;
                data.IsCoreFace[t] = ok;
            }

            // Step 2b: Keep every coplanar/flat patch all-or-nothing (all core or all border) in O(V + E) via BFS.
            // Inside a coplanar patch, an asymmetric cap chain can clamp an internal flat-edge split to a cap
            // endpoint off the perpendicular edge wall; two core faces share that wall bit-for-bit and cancel it,
            // whereas a core face meeting a standard prism across a flat edge would open a wedge void.
            var nonCorePatches = new HashSet<int>();
            for (int t = 0; t < nt; ++t) {
                if (faceValid[t] && !data.IsCoreFace[t])
                    nonCorePatches.Add(patchId[t]);
            }
            for (int t = 0; t < nt; ++t) {
                if (data.IsCoreFace[t] && nonCorePatches.Contains(patchId[t]))
                    data.IsCoreFace[t] = false;
            }
            var flatAdj = new List<int>[nt];
            var demoteQueue = new Queue<int>();
            int edgeCounter = 0;
            foreach (var kv in edgeInc) {
                if ((++edgeCounter & 255) == 0 && is_cancelled()) return null;
                var inc = kv.Value;
                if (inc.Count != 2) continue;
                int t0 = inc[0].tri, t1 = inc[1].tri;
                if (!(data.IsCoreFace[t0] || data.IsCoreFace[t1])) continue;
                bool isFlat = is_same_offset_plane(patchId[t0], faceNormal[t0], patchId[t1], faceNormal[t1])
                    || (inc[0].u == inc[1].v && inc[0].v == inc[1].u
                        && manifold_edge_orient(workVerts[inc[0].u], workVerts[inc[0].v], workVerts[inc[0].opp], workVerts[inc[1].opp], faceNormal[t0], faceNormal[t1]) == 0);
                if (!isFlat) continue;
                if (flatAdj[t0] == null) flatAdj[t0] = new List<int>(2);
                if (flatAdj[t1] == null) flatAdj[t1] = new List<int>(2);
                flatAdj[t0].Add(t1);
                flatAdj[t1].Add(t0);
                if (data.IsCoreFace[t0] && !data.IsCoreFace[t1]) {
                    data.IsCoreFace[t0] = false;
                    demoteQueue.Enqueue(t0);
                } else if (data.IsCoreFace[t1] && !data.IsCoreFace[t0]) {
                    data.IsCoreFace[t1] = false;
                    demoteQueue.Enqueue(t1);
                }
            }
            while (demoteQueue.Count > 0) {
                if (is_cancelled()) return null;
                int cur = demoteQueue.Dequeue();
                var adj = flatAdj[cur];
                if (adj == null) continue;
                for (int i = 0; i < adj.Count; ++i) {
                    int nb = adj[i];
                    if (data.IsCoreFace[nb]) {
                        data.IsCoreFace[nb] = false;
                        demoteQueue.Enqueue(nb);
                    }
                }
            }

            // Step 3: A vertex is an interior core vertex iff it has valid caps AND every incident valid face is a core face.
            int interiorCount = 0;
            for (int v = 0; v < nv; ++v) {
                if ((v & 255) == 0 && is_cancelled()) return null;
                if (!data.IsCapVert[v]) continue;
                var vTris = vertTris[v];
                bool allCore = true;
                for (int i = 0; i < vTris.Count; ++i) {
                    if (!data.IsCoreFace[vTris[i]]) { allCore = false; break; }
                }
                if (allCore) {
                    data.IsInteriorCoreVert[v] = true;
                    interiorCount++;
                }
            }
            if (interiorCount == 0)
                return null;

            // Step 3b: Count strictly-interior vs border-ring core faces for the Step 4 net-yield gate.
            int validFaces = 0;
            int strictCoreFaces = 0;
            int borderCoreFaces = 0;
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && is_cancelled()) return null;
                if (!faceValid[t]) continue;
                validFaces++;
                if (!data.IsCoreFace[t]) continue;
                Index3i f = tris[t];
                if (data.IsInteriorCoreVert[f.a] && data.IsInteriorCoreVert[f.b] && data.IsInteriorCoreVert[f.c])
                    strictCoreFaces++;
                else
                    borderCoreFaces++;
            }

            // Step 4: Net-yield engagement gate (#2464 Option C) — engage only when strictly-interior core faces
            // clearly outweigh border-ring transition overhead (at least 2:1 strictly-interior to border-ring faces
            // and at least 25% of valid faces strictly interior) so bisector caps never regress low-yield meshes.
            if (!BisectorCapsSkipYieldGate) {
                if (strictCoreFaces == 0 || (long)strictCoreFaces < 2L * borderCoreFaces || 4L * strictCoreFaces < (long)validFaces)
                    return null;
            }

            find_mixed_border_verts(data, workVerts, tris, faceNormal, patchId, edgeInc);
            data.InteriorCoreVertCount = interiorCount;
            return data;
        }

        /// <summary>
        /// (#2363) The cell of a face ends at the bisector planes to its neighbours around a vertex. Behind such a plane the cell of the neighbour goes on, but where the core region ends the
        /// neighbour can be an ordinary face, whose prism ends at its own edges. If the vertex has only convex edges on a side, the cells contain the prisms and wedges there. If it has only
        /// concave ones, the nearest plane of a point near the vertex is also its nearest face, so nothing is missing either. With both, the nearest plane can belong to a face that does not
        /// reach there, and a hole down to the vertex stayed open. The corner polyhedron of the vertex was missing too when only one of its convex edges lies outside the core region, since the
        /// edges between core faces had no wedge and were not counted. And quads whose two triangles are almost coplanar leave slits between a cell and the ordinary prism next to it. At these vertices the core faces and the edges between them get their prisms and wedges in addition to the cells, so every
        /// piece that an ordinary vertex has is there.
        /// </summary>
        static void find_mixed_border_verts(BisectorCapData data, Vector3d[] verts, List<Index3i> tris, Vector3d[] normal, int[] patchId, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            var border = new bool[verts.Length];
            for (int t = 0; t < tris.Count; ++t) {
                if (!data.IsCoreFace[t]) continue;
                for (int k = 0; k < 3; ++k)
                    if (!data.IsInteriorCoreVert[tris[t][k]]) border[tris[t][k]] = true;
            }
            var convex = new bool[verts.Length];
            var concave = new bool[verts.Length];
            foreach (var inc in edgeInc.Values) {
                if (inc.Count != 2) continue;       // (a vertex of a core face has manifold edges only)
                HalfEdgeInc e0 = inc[0], e1 = inc[1];
                if (!(border[e0.u] || border[e0.v]) || is_same_offset_plane(patchId[e0.tri], normal[e0.tri], patchId[e1.tri], normal[e1.tri])) continue;
                int o = manifold_edge_orient(verts[e0.u], verts[e0.v], verts[e0.opp], verts[e1.opp], normal[e0.tri], normal[e1.tri]);
                if (o == 0) continue;
                bool[] kind = o < 0 ? convex : concave;
                kind[e0.u] = true;
                kind[e0.v] = true;
            }
            for (int v = 0; v < verts.Length; ++v)
                data.IsMixedBorderVert[v] = border[v] && convex[v] && concave[v];
        }

        internal static Dictionary<int, List<Vector3d>> build_vertex_distributive_cap(
            int v, List<int> cycF, List<int> cycW, Vector3d[] verts, Vector3d[] fn, int[] patchId,
            double d, double rhs, double B, double maxNormR)
        {
            int k = cycF.Count;
            if (k < 3 || k > MaxBisectorVertexValence) return null;
            Vector3d vPos = verts[v];

            var edgeType = new int[k];
            for (int i = 0; i < k; ++i) {
                int fPrev = cycF[(i - 1 + k) % k];
                int fCurr = cycF[i];
                if (is_same_offset_plane(patchId[fPrev], fn[fPrev], patchId[fCurr], fn[fCurr])) {
                    edgeType[i] = 0;
                    continue;
                }
                int o = manifold_edge_orient(
                    vPos, verts[cycW[i]], verts[cycW[(i + 1) % k]], verts[cycW[(i - 1 + k) % k]],
                    fn[fCurr], fn[fPrev]);
                if (o < 0) edgeType[i] = +1;
                else if (o > 0) edgeType[i] = -1;
                else edgeType[i] = 0;
            }

            // Canonical starting non-flat edge for permutation invariance.
            int startEdge = -1;
            for (int i = 0; i < k; ++i) {
                if (edgeType[i] == 0) continue;
                if (startEdge < 0) { startEdge = i; continue; }
                int c1 = lex_compare_vec(fn[cycF[i]], fn[cycF[startEdge]]);
                if (c1 < 0 || (c1 == 0 && lex_compare_vec(fn[cycF[(i - 1 + k) % k]], fn[cycF[(startEdge - 1 + k) % k]]) < 0))
                    startEdge = i;
            }
            if (startEdge < 0) return null;

            var patchFaces = new List<List<int>>(k);
            var patchNormals = new List<Vector3d>(k);
            var patchEntryType = new List<int>(k);
            {
                int idx = startEdge;
                for (int step = 0; step < k; ) {
                    var pf = new List<int>(2) { idx };
                    int eType = edgeType[idx];
                    Vector3d pn = fn[cycF[idx]];
                    step++;
                    idx = (idx + 1) % k;
                    while (step < k && edgeType[idx] == 0) {
                        pf.Add(idx);
                        step++;
                        idx = (idx + 1) % k;
                    }
                    patchFaces.Add(pf);
                    patchNormals.Add(pn);
                    patchEntryType.Add(eType);
                }
            }
            int np = patchFaces.Count;
            if (np < 3) return null;

            int gStart = -1;
            for (int p = 0; p < np; ++p) {
                if (patchEntryType[p] == +1) { gStart = p; break; }
            }
            if (gStart < 0) return null;

            var groups = new List<List<int>>(np);
            {
                int p = gStart;
                for (int step = 0; step < np; ) {
                    var grp = new List<int>(2) { p };
                    step++;
                    p = (p + 1) % np;
                    while (step < np && patchEntryType[p] == -1) {
                        grp.Add(p);
                        step++;
                        p = (p + 1) % np;
                    }
                    groups.Add(grp);
                }
            }

            if (groups.Count < 2) return null;

            int prod = 1;
            for (int g = 0; g < groups.Count; ++g) {
                int gc = groups[g].Count;
                if (gc > 8) return null;
                prod *= gc;
                if (prod > 8) return null;
            }

            double clipEps = Math.Max(1e-11, 1e-13 * B);
            var patchSegs = new List<(Vector3d a, Vector3d b)>[np];
            var patchEntryPt = new Vector3d?[np];
            var patchExitPt = new Vector3d?[np];
            var patchEntryDir = new Vector3d[np];
            var patchExitDir = new Vector3d[np];
            for (int p = 0; p < np; ++p) {
                patchSegs[p] = new List<(Vector3d, Vector3d)>();
                int firstIdx = patchFaces[p][0];
                int lastIdx = patchFaces[p][patchFaces[p].Count - 1];
                if (!safe_normalize(verts[cycW[firstIdx]] - vPos, out patchEntryDir[p], out _)) return null;
                if (!safe_normalize(verts[cycW[(lastIdx + 1) % k]] - vPos, out patchExitDir[p], out _)) return null;
            }

            // Iterative mixed-radix enumeration over all <= 8 union-group choices (zero recursion depth).
            var choice = new int[groups.Count];
            for (int comb = 0; comb < prod; ++comb) {
                int rem = comb;
                for (int g = groups.Count - 1; g >= 0; --g) {
                    int gc = groups[g].Count;
                    choice[g] = groups[g][rem % gc];
                    rem /= gc;
                }

                var poly = TaggedCapPoly.CreateBox(B);
                bool empty = false;
                for (int c = 0; c < groups.Count; ++c) {
                    int p = choice[c];
                    if (!poly.Clip(patchNormals[p], rhs, p, clipEps)) {
                        if (!poly.LastClipAllOutside) return null;
                        empty = true;
                        break;
                    }
                }
                if (empty) continue;

                for (int c = 0; c < groups.Count && !empty; ++c) {
                    int p = choice[c];
                    var grp = groups[c];
                    for (int hi = 0; hi < grp.Count; ++hi) {
                        int h = grp[hi];
                        if (h == p) continue;
                        if (!safe_normalize(patchNormals[p] - patchNormals[h], out Vector3d bn, out _))
                            return null;
                        if (!poly.Clip(bn, 0.0, -1000, clipEps)) {
                            if (!poly.LastClipAllOutside) return null;
                            empty = true;
                            break;
                        }
                    }
                }
                if (empty) continue;

                // Classify only live vertices referenced by surviving faces; vertices not touching any
                // bounding-box face (planeId == -1) are true finite intersections regardless of B.
                int pvCount = poly.Verts.Count;
                var isLive = new bool[pvCount];
                var onBox = new bool[pvCount];
                for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                    var (pid, loop) = poly.Faces[fi];
                    for (int i = 0; i < loop.Count; ++i) {
                        int vi = loop[i];
                        isLive[vi] = true;
                        if (pid == -1) onBox[vi] = true;
                    }
                }

                var isReal = new bool[pvCount];
                for (int i = 0; i < pvCount; ++i) {
                    if (!isLive[i]) continue;
                    bool real = !onBox[i];
                    isReal[i] = real;
                    if (real && !(poly.Verts[i].Length <= maxNormR))
                        return null;
                }

                for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                    var (pid, loop) = poly.Faces[fi];
                    if (pid < 0 || loop.Count < 3) continue;
                    int m = loop.Count;
                    for (int i = 0; i < m; ++i) {
                        int a = loop[i], b = loop[(i + 1) % m];
                        if (isReal[a] && isReal[b]) {
                            patchSegs[pid].Add((poly.Verts[a], poly.Verts[b]));
                        } else if (!isReal[a] && isReal[b]) {
                            if (safe_normalize(poly.Verts[a] - poly.Verts[b], out Vector3d ray, out _)) {
                                double dExit = ray.Dot(patchExitDir[pid]);
                                double dEntry = ray.Dot(patchEntryDir[pid]);
                                if (dExit > 0.999 && dExit > dEntry) patchExitPt[pid] = poly.Verts[b];
                            }
                        } else if (isReal[a] && !isReal[b]) {
                            if (safe_normalize(poly.Verts[b] - poly.Verts[a], out Vector3d ray, out _)) {
                                double dEntry = ray.Dot(patchEntryDir[pid]);
                                double dExit = ray.Dot(patchExitDir[pid]);
                                if (dEntry > 0.999 && dEntry > dExit) patchEntryPt[pid] = poly.Verts[a];
                            }
                        }
                    }
                }
            }

            // Single shared welded pool per vertex v so adjacent faces and bisector splits share bit-identical coordinates.
            var weldNormPts = new List<Vector3d>(np * 2);
            var weldWorldPts = new List<Vector3d>(np * 2);
            const double weldTolSq = 1e-12; // 1e-6 in normalized offset coordinates
            int Weld(Vector3d p)
            {
                for (int i = 0; i < weldNormPts.Count; ++i) {
                    if (weldNormPts[i].DistanceSquared(p) <= weldTolSq)
                        return i;
                }
                weldNormPts.Add(p);
                weldWorldPts.Add(vPos + d * p);
                return weldNormPts.Count - 1;
            }

            // Phase A: Build welded cap chains for every patch around v.
            var patchChains = new List<int>[np];
            for (int p = 0; p < np; ++p) {
                if (!patchEntryPt[p].HasValue || !patchExitPt[p].HasValue)
                    return null;
                int idEntry = Weld(patchEntryPt[p].Value);
                int idExit = Weld(patchExitPt[p].Value);

                var edgeCount = new Dictionary<(int, int), int>();
                var segs = patchSegs[p];
                for (int i = 0; i < segs.Count; ++i) {
                    int ia = Weld(segs[i].a), ib = Weld(segs[i].b);
                    if (ia == ib) continue;
                    if (edgeCount.TryGetValue((ib, ia), out int opp) && opp > 0) {
                        edgeCount[(ib, ia)] = opp - 1;
                    } else {
                        edgeCount.TryGetValue((ia, ib), out int cnt);
                        edgeCount[(ia, ib)] = cnt + 1;
                    }
                }

                var nextMap = new Dictionary<int, int>(edgeCount.Count);
                foreach (var kv in edgeCount) {
                    if (kv.Value <= 0) continue;
                    if (kv.Value != 1 || nextMap.ContainsKey(kv.Key.Item1))
                        return null;
                    nextMap[kv.Key.Item1] = kv.Key.Item2;
                }

                var chainIds = new List<int>(nextMap.Count + 1) { idExit };
                int cur = idExit;
                var seen = new HashSet<int> { idExit };
                while (cur != idEntry) {
                    if (!nextMap.TryGetValue(cur, out int nxt) || !seen.Add(nxt))
                        return null;
                    chainIds.Add(nxt);
                    cur = nxt;
                }
                if (chainIds.Count - 1 != nextMap.Count)
                    return null;
                chainIds.Reverse();

                Vector3d pn = patchNormals[p];
                for (int i = 0; i < chainIds.Count; ++i) {
                    if (!(Math.Abs(pn.Dot(weldNormPts[chainIds[i]]) - rhs) <= 1e-4))
                        return null;
                }
                patchChains[p] = chainIds;
            }

            // Phase B: Split multi-face coplanar patches along their internal flat edges and record every
            // split vertex on the canonical undirected cap edge (lo, hi) so the opposite patch inserts the
            // exact same split vertex (eliminating T-junctions and ensuring 100% bit-identical cap cancellation).
            var edgeSplits = new Dictionary<(int, int), List<(double t, int id)>>();
            var patchCutIds = new List<int>[np];
            for (int p = 0; p < np; ++p) {
                var pf = patchFaces[p];
                var chain = patchChains[p];
                if (pf.Count <= 1 || chain.Count <= 1)
                    continue;

                Vector3d pn = patchNormals[p];
                int m = chain.Count;
                var cuts = new List<int>(pf.Count - 1);
                var sd = new double[m];
                int prevSeg = 0;
                double prevT = -1.0;

                for (int fi = 0; fi < pf.Count - 1; ++fi) {
                    int splitFaceIdx = pf[fi + 1];
                    if (!safe_normalize(verts[cycW[splitFaceIdx]] - vPos, out Vector3d eDir, out _)) return null;
                    if (!safe_normalize(pn.Cross(eDir), out Vector3d nWall, out _)) return null;

                    for (int s = 0; s < m; ++s)
                        sd[s] = nWall.Dot(weldNormPts[chain[s]]);

                    int cutSeg = -1;
                    double cutT = 0.0;
                    int cutId = -1;
                    if (sd[0] >= -1e-9) {
                        cutSeg = 0;
                        cutT = 0.0;
                        cutId = chain[0];
                    } else {
                        for (int s = 0; s < m; ++s) {
                            if (Math.Abs(sd[s]) <= 1e-9) {
                                cutSeg = s;
                                cutT = 0.0;
                                cutId = chain[s];
                                break;
                            }
                            if (s + 1 < m && sd[s] < 0.0 && sd[s + 1] > 0.0) {
                                int a = chain[s], b = chain[s + 1];
                                double tSeg = sd[s] / (sd[s] - sd[s + 1]);
                                int lo = a < b ? a : b;
                                int hi = a < b ? b : a;
                                double tCanon = a < b ? tSeg : 1.0 - tSeg;
                                Vector3d spN = weldNormPts[lo] + tCanon * (weldNormPts[hi] - weldNormPts[lo]);
                                if (weldNormPts[a].DistanceSquared(spN) <= weldTolSq) {
                                    cutSeg = s; cutT = 0.0; cutId = a;
                                } else if (weldNormPts[b].DistanceSquared(spN) <= weldTolSq) {
                                    cutSeg = s + 1; cutT = 0.0; cutId = b;
                                } else {
                                    var key = (lo, hi);
                                    if (!edgeSplits.TryGetValue(key, out var list)) {
                                        list = new List<(double, int)>(2);
                                        edgeSplits[key] = list;
                                    }
                                    int spId = -1;
                                    for (int ei = 0; ei < list.Count; ++ei) {
                                        if (weldNormPts[list[ei].id].DistanceSquared(spN) <= weldTolSq) {
                                            spId = list[ei].id;
                                            break;
                                        }
                                    }
                                    if (spId < 0) {
                                        spId = weldNormPts.Count;
                                        weldNormPts.Add(spN);
                                        weldWorldPts.Add(vPos + d * spN);
                                        list.Add((tCanon, spId));
                                    }
                                    cutSeg = s; cutT = tSeg; cutId = spId;
                                }
                                break;
                            }
                        }
                        if (cutId < 0 && sd[m - 1] <= 1e-9) {
                            cutSeg = m - 1;
                            cutT = 0.0;
                            cutId = chain[m - 1];
                        }
                    }
                    if (cutId < 0)
                        return null;
                    if (cutSeg < prevSeg || (cutSeg == prevSeg && cutT < prevT - 1e-12))
                        return null;
                    prevSeg = cutSeg;
                    prevT = cutT;
                    cuts.Add(cutId);
                }
                patchCutIds[p] = cuts;
            }

            // Phase C: Sort split vertices along each split cap edge in canonical parameter order.
            foreach (var kv in edgeSplits) {
                var list = kv.Value;
                if (list.Count > 1) {
                    list.Sort((x, y) => {
                        int c = x.t.CompareTo(y.t);
                        return c != 0 ? c : x.id.CompareTo(y.id);
                    });
                }
            }

            // Phase D: Expand every patch chain with all shared edge splits and slice multi-face patches.
            var res = new Dictionary<int, List<Vector3d>>(k);
            for (int p = 0; p < np; ++p) {
                var pf = patchFaces[p];
                var chain = patchChains[p];
                var expandedIds = new List<int>(chain.Count + 2) { chain[0] };
                for (int s = 0; s < chain.Count - 1; ++s) {
                    int a = chain[s], b = chain[s + 1];
                    int lo = a < b ? a : b;
                    int hi = a < b ? b : a;
                    if (edgeSplits.TryGetValue((lo, hi), out var list)) {
                        if (a < b) {
                            for (int ei = 0; ei < list.Count; ++ei)
                                expandedIds.Add(list[ei].id);
                        } else {
                            for (int ei = list.Count - 1; ei >= 0; --ei)
                                expandedIds.Add(list[ei].id);
                        }
                    }
                    expandedIds.Add(b);
                }

                if (pf.Count == 1) {
                    var wChain = new List<Vector3d>(expandedIds.Count);
                    for (int i = 0; i < expandedIds.Count; ++i)
                        wChain.Add(weldWorldPts[expandedIds[i]]);
                    res[cycF[pf[0]]] = wChain;
                } else if (chain.Count == 1) {
                    var pt = weldWorldPts[chain[0]];
                    for (int fi = 0; fi < pf.Count; ++fi)
                        res[cycF[pf[fi]]] = new List<Vector3d>(1) { pt };
                } else {
                    var cuts = patchCutIds[p];
                    int startIdx = 0;
                    for (int fi = 0; fi < pf.Count - 1; ++fi) {
                        int cutId = cuts[fi];
                        int cutIdx = -1;
                        for (int idx = startIdx; idx < expandedIds.Count; ++idx) {
                            if (expandedIds[idx] == cutId) { cutIdx = idx; break; }
                        }
                        if (cutIdx < 0)
                            return null;
                        var wChain = new List<Vector3d>(cutIdx - startIdx + 1);
                        for (int idx = startIdx; idx <= cutIdx; ++idx)
                            wChain.Add(weldWorldPts[expandedIds[idx]]);
                        res[cycF[pf[fi]]] = wChain;
                        startIdx = cutIdx;
                    }
                    var lastChain = new List<Vector3d>(expandedIds.Count - startIdx);
                    for (int idx = startIdx; idx < expandedIds.Count; ++idx)
                        lastChain.Add(weldWorldPts[expandedIds[idx]]);
                    res[cycF[pf[pf.Count - 1]]] = lastChain;
                }
            }
            return res;
        }

        static bool exact_pos_eq(Vector3d a, Vector3d b) =>
            a.x == b.x && a.y == b.y && a.z == b.z;

        static bool build_core_bisector_polygon(
            int t, Index3i f, Vector3d[] workVerts, Dictionary<int, List<Vector3d>>[] capArr,
            out List<Vector3d> polyPts,
            out List<Vector3d> cA, out List<Vector3d> cB, out List<Vector3d> cC)
        {
            polyPts = null;
            cA = capArr[f.a][t];
            cB = capArr[f.b][t];
            cC = capArr[f.c][t];

            // Guard against edge inversion (and underflow on tiny components) along all 3 edges.
            Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
            double abSq = (vb - va).LengthSquared;
            double bcSq = (vc - vb).LengthSquared;
            double caSq = (va - vc).LengthSquared;
            if (!(abSq > 0.0) || !(bcSq > 0.0) || !(caSq > 0.0)) return false;
            if (!((cB[cB.Count - 1] - cA[0]).Dot(vb - va) > 1e-6 * abSq)) return false;
            if (!((cC[cC.Count - 1] - cB[0]).Dot(vc - vb) > 1e-6 * bcSq)) return false;
            if (!((cA[cA.Count - 1] - cC[0]).Dot(va - vc) > 1e-6 * caSq)) return false;

            var pts = new List<Vector3d>(cA.Count + cB.Count + cC.Count);
            void AddPt(Vector3d p) { if (pts.Count == 0 || !exact_pos_eq(pts[pts.Count - 1], p)) pts.Add(p); }
            for (int i = cA.Count - 1; i >= 0; --i) AddPt(cA[i]);
            for (int i = cB.Count - 1; i >= 0; --i) AddPt(cB[i]);
            for (int i = cC.Count - 1; i >= 0; --i) AddPt(cC[i]);
            while (pts.Count > 1 && exact_pos_eq(pts[0], pts[pts.Count - 1]))
                pts.RemoveAt(pts.Count - 1);
            if (pts.Count < 3)
                return false;

            int minIdx = 0;
            for (int i = 1; i < pts.Count; ++i) {
                if (lex_compare_vec(pts[i], pts[minIdx]) < 0)
                    minIdx = i;
            }
            if (minIdx != 0) {
                var rot = new List<Vector3d>(pts.Count);
                for (int i = 0; i < pts.Count; ++i)
                    rot.Add(pts[(minIdx + i) % pts.Count]);
                pts = rot;
            }

            polyPts = pts;
            return true;
        }

        static bool validate_core_bisector_face(
            int t, Index3i f, Vector3d[] workVerts, Vector3d fn, Dictionary<int, List<Vector3d>>[] capArr, bool isPos)
        {
            if (!build_core_bisector_polygon(t, f, workVerts, capArr, out var polyPts, out _, out _, out _))
                return false;
            double origArea2 = (workVerts[f.b] - workVerts[f.a]).Cross(workVerts[f.c] - workVerts[f.a]).Length;
            if (!(origArea2 > 0.0)) return false;
            return try_ear_clip_simple_polygon(polyPts, fn, origArea2, out _);
        }

        static bool try_ear_clip_simple_polygon(List<Vector3d> pts, Vector3d normal, double origArea2, out List<(int, int, int)> trisOut)
        {
            trisOut = null;
            int n = pts.Count;
            if (n < 3 || !(origArea2 > 0.0)) return false;

            Vector3d refV = Math.Abs(normal.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            if (!safe_normalize(normal.Cross(refV), out Vector3d u, out _)) return false;
            if (!safe_normalize(normal.Cross(u), out Vector3d v, out _)) return false;
            var p2 = new Vector2d[n];
            Vector3d orig = pts[0];
            for (int i = 0; i < n; ++i) {
                Vector3d r = pts[i] - orig;
                p2[i] = new Vector2d(r.Dot(u), r.Dot(v));
            }

            static double Cross2(Vector2d a, Vector2d b, Vector2d c) =>
                (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);

            double signedArea2 = 0.0;
            for (int i = 0; i < n; ++i) {
                Vector2d a = p2[i], b = p2[(i + 1) % n];
                signedArea2 += a.x * b.y - a.y * b.x;
            }
            if (!(signedArea2 > 1e-6 * origArea2))
                return false;

            static bool SegsIntersect(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                double d1 = Cross2(a, b, c), d2 = Cross2(a, b, d);
                double d3 = Cross2(c, d, a), d4 = Cross2(c, d, b);
                return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
            }

            if (n > 3) {
                for (int i = 0; i < n; ++i) {
                    int i2 = (i + 1) % n;
                    for (int j = i + 2; j < n; ++j) {
                        int j2 = (j + 1) % n;
                        if (j2 == i) continue;
                        if (SegsIntersect(p2[i], p2[i2], p2[j], p2[j2]))
                            return false;
                    }
                }
            }

            trisOut = new List<(int, int, int)>(n - 2);
            if (n == 3) {
                if (!(Cross2(p2[0], p2[1], p2[2]) > 0)) return false;
                trisOut.Add((0, 1, 2));
                return true;
            }

            double inTriTol = -1e-14 * signedArea2;
            bool PointInTri(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
            {
                double c1 = Cross2(a, b, p), c2 = Cross2(b, c, p), c3 = Cross2(c, a, p);
                return c1 >= inTriTol && c2 >= inTriTol && c3 >= inTriTol;
            }

            var idx = new List<int>(n);
            for (int i = 0; i < n; ++i) idx.Add(i);

            while (idx.Count > 3) {
                int m = idx.Count;
                int bestEar = -1;
                double bestScore = -1.0;
                for (int i = 0; i < m; ++i) {
                    int ia = idx[(i - 1 + m) % m], ib = idx[i], ic = idx[(i + 1) % m];
                    double cr = Cross2(p2[ia], p2[ib], p2[ic]);
                    if (!(cr > 0)) continue;
                    bool contains = false;
                    for (int j = 0; j < m; ++j) {
                        int k = idx[j];
                        if (k == ia || k == ib || k == ic) continue;
                        if (PointInTri(p2[k], p2[ia], p2[ib], p2[ic])) { contains = true; break; }
                    }
                    if (contains) continue;
                    double d0 = p2[ia].Distance(p2[ib]), d1 = p2[ib].Distance(p2[ic]), d2 = p2[ic].Distance(p2[ia]);
                    double per = d0 + d1 + d2;
                    double score = per > 0 ? cr / (per * per) : 0;
                    if (score > bestScore) { bestScore = score; bestEar = i; }
                }
                if (bestEar < 0)
                    return false;
                int ea = idx[(bestEar - 1 + m) % m], eb = idx[bestEar], ec = idx[(bestEar + 1) % m];
                trisOut.Add((ea, eb, ec));
                idx.RemoveAt(bestEar);
            }
            if (!(Cross2(p2[idx[0]], p2[idx[1]], p2[idx[2]]) > 0))
                return false;
            trisOut.Add((idx[0], idx[1], idx[2]));
            return true;
        }

        bool emit_core_bisector_face_cell(
            DMesh3 dst, int t, Index3i f, Vector3d[] workVerts, Vector3d fn,
            Dictionary<int, List<Vector3d>>[] capArr, double dWork, bool isPos,
            ref bool nonPositivePolyhedron)
        {
            if (!build_core_bisector_polygon(t, f, workVerts, capArr, out var polyPts, out var cA, out var cB, out var cC))
                return false;
            double origArea2 = (workVerts[f.b] - workVerts[f.a]).Cross(workVerts[f.c] - workVerts[f.a]).Length;
            if (!try_ear_clip_simple_polygon(polyPts, fn, origArea2, out var earTris))
                return false;

            int firstTri = dst.MaxTriangleID;
            Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
            int ia = dst.AppendVertex(va), ib = dst.AppendVertex(vb), ic = dst.AppendVertex(vc);
            if (isPos) dst.AppendTriangle(ia, ic, ib);
            else       dst.AppendTriangle(ia, ib, ic);

            var pIds = new int[polyPts.Count];
            for (int i = 0; i < polyPts.Count; ++i)
                pIds[i] = dst.AppendVertex(polyPts[i]);
            for (int i = 0; i < earTris.Count; ++i) {
                var (e0, e1, e2) = earTris[i];
                if (isPos) dst.AppendTriangle(pIds[e0], pIds[e1], pIds[e2]);
                else       dst.AppendTriangle(pIds[e0], pIds[e2], pIds[e1]);
            }

            // 3 planar canonical bisector quads matching adjacent core faces bit-for-bit.
            void EmitQuad(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3, int id0, int id1)
            {
                int i0 = dst.AppendVertex(p0), i1 = dst.AppendVertex(p1), i2 = dst.AppendVertex(p2), i3 = dst.AppendVertex(p3);
                append_canonical_quad(dst, i0, i1, i2, i3, id0, id1);
            }
            if (isPos) {
                EmitQuad(va, vb, cB[cB.Count - 1], cA[0], f.a, f.b);
                EmitQuad(vb, vc, cC[cC.Count - 1], cB[0], f.b, f.c);
                EmitQuad(vc, va, cA[cA.Count - 1], cC[0], f.c, f.a);
            } else {
                EmitQuad(vb, va, cA[0], cB[cB.Count - 1], f.b, f.a);
                EmitQuad(vc, vb, cB[0], cC[cC.Count - 1], f.c, f.b);
                EmitQuad(va, vc, cC[0], cA[cA.Count - 1], f.a, f.c);
            }

            // Cap wall triangles at a, b, c (cancel bit-for-bit against cap neighbors in v's umbrella).
            void EmitCapWalls(Vector3d vBase, List<Vector3d> chain)
            {
                for (int s = 0; s < chain.Count - 1; ++s) {
                    if (exact_pos_eq(chain[s], chain[s + 1])) continue;
                    int iv = dst.AppendVertex(vBase), i0 = dst.AppendVertex(chain[s]), i1 = dst.AppendVertex(chain[s + 1]);
                    if (isPos) dst.AppendTriangle(iv, i0, i1);
                    else       dst.AppendTriangle(iv, i1, i0);
                }
            }
            EmitCapWalls(va, cA);
            EmitCapWalls(vb, cB);
            EmitCapWalls(vc, cC);

            Vector3d mid = ((va + vb + vc) * (1.0 / 3.0)) + ((isPos ? +0.5 : -0.5) * dWork) * fn;
            if (!is_strictly_positive_polyhedron(dst, firstTri, mid)) {
                nonPositivePolyhedron = true;
                BisectorNonPositiveCells++;
            }
            return true;
        }
    }
}
