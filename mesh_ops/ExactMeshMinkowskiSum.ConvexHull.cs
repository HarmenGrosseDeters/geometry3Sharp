// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;

namespace g3
{
    public sealed partial class ExactMeshMinkowskiSum
    {
        internal sealed class OperandData
        {
            public MinkowskiStatus ErrorStatus = MinkowskiStatus.Success;
            public string ErrorMessage;
            public Int3[] LocalVertices;
            public Index3i[] Triangles;
            public BigInteger Volume6;
        }

        internal sealed class ConvexHullResult
        {
            public Int3[] LocalVertices;
            public Index3i[] Triangles;
            public BigInteger Volume6;
            public HashSet<ExactPlaneKey> PlaneKeys;
        }

        internal struct CachedPoint
        {
            public Int3 Int;
            public Vector3d Double;
            public bool Exact53;
        }

        static CachedPoint MakeCachedPoint(Int3 p)
        {
            bool exact = ExactPoint3.BitLength(p.X) <= 53
                      && ExactPoint3.BitLength(p.Y) <= 53
                      && ExactPoint3.BitLength(p.Z) <= 53;
            Vector3d d = exact
                ? new Vector3d(
                    ExactPoint3.ToDoubleNearest(p.X),
                    ExactPoint3.ToDoubleNearest(p.Y),
                    ExactPoint3.ToDoubleNearest(p.Z))
                : Vector3d.Zero;
            return new CachedPoint { Int = p, Double = d, Exact53 = exact };
        }

        // Exact orientation sign: +1 if d is strictly outside CCW triangle (a, b, c), -1 strictly inside, 0 coplanar.
        int ExactOrient3d(in CachedPoint a, in CachedPoint b, in CachedPoint c, in CachedPoint d)
        {
            if (a.Exact53 && b.Exact53 && c.Exact53 && d.Exact53) {
                ExactOrient3dCalls++;
                return ExactPredicates.Orient3d(a.Double, b.Double, c.Double, d.Double);
            }
            BigIntOrient3dCalls++;
            return ExactPoint3.Det3(
                b.Int.X - a.Int.X, b.Int.Y - a.Int.Y, b.Int.Z - a.Int.Z,
                c.Int.X - a.Int.X, c.Int.Y - a.Int.Y, c.Int.Z - a.Int.Z,
                d.Int.X - a.Int.X, d.Int.Y - a.Int.Y, d.Int.Z - a.Int.Z).Sign;
        }

        static BigInteger ExactDet3(Int3 a, Int3 b, Int3 c, Int3 d)
        {
            return ExactPoint3.Det3(
                b.X - a.X, b.Y - a.Y, b.Z - a.Z,
                c.X - a.X, c.Y - a.Y, c.Z - a.Z,
                d.X - a.X, d.Y - a.Y, d.Z - a.Z);
        }

        static OperandData PrepareOperand(GridMesh gm, string name)
        {
            if (gm.Triangles.Length == 0) {
                return new OperandData {
                    ErrorStatus = MinkowskiStatus.InvalidInput,
                    ErrorMessage = name + " has only degenerate triangles"
                };
            }

            // Count directed half-edges on exact-position welded vertices.
            var edgeCounts = new Dictionary<long, Index2i>(EdgeKeyComparer.Instance);
            for (int i = 0; i < gm.Triangles.Length; ++i) {
                Index3i f = gm.Triangles[i];
                AddHalfEdge(edgeCounts, f.a, f.b);
                AddHalfEdge(edgeCounts, f.b, f.c);
                AddHalfEdge(edgeCounts, f.c, f.a);
            }
            foreach (var kv in edgeCounts) {
                Index2i c = kv.Value;
                if (((c.a + c.b) & 1) != 0) {
                    return new OperandData {
                        ErrorStatus = MinkowskiStatus.OpenInput,
                        ErrorMessage = name + " is not closed (has boundary edge)"
                    };
                }
                if (c.a != c.b) {
                    return new OperandData {
                        ErrorStatus = MinkowskiStatus.InconsistentOrientation,
                        ErrorMessage = name + " has inconsistent triangle orientation"
                    };
                }
            }

            BigInteger v6 = ComputeVolume6(gm.UniqueLocalVertices, gm.Triangles);
            if (v6.IsZero) {
                return new OperandData {
                    ErrorStatus = MinkowskiStatus.InvalidInput,
                    ErrorMessage = name + " has zero exact volume"
                };
            }
            if (v6.Sign < 0) {
                return new OperandData {
                    ErrorStatus = MinkowskiStatus.InconsistentOrientation,
                    ErrorMessage = name + " is inverted (negative exact volume)"
                };
            }

            return new OperandData {
                LocalVertices = gm.UniqueLocalVertices,
                Triangles = gm.Triangles,
                Volume6 = v6
            };
        }

        static void AddHalfEdge(Dictionary<long, Index2i> counts, int u, int v)
        {
            if (u == v) return;
            long key = ExactMeshArrangement.EdgeKey(u, v);
            counts.TryGetValue(key, out Index2i c);
            if (u < v) c.a++;
            else c.b++;
            counts[key] = c;
        }

        internal static Index3i RotateTriMin(Index3i f)
        {
            if (f.a <= f.b && f.a <= f.c) return f;
            if (f.b <= f.a && f.b <= f.c) return new Index3i(f.b, f.c, f.a);
            return new Index3i(f.c, f.a, f.b);
        }

        // Exact convexity check on a validated closed positive-volume operand:
        // (1) fast exact reflex-dihedral rejection (after cancelling exact opposite duplicates),
        // (2) exact 3D hull over used vertices,
        // (3) exact volume equality vol6(M) == vol6(H) and every non-degenerate face plane in H.PlaneKeys.
        bool IsExactlyConvex(OperandData op, out ConvexHullResult hull)
        {
            hull = null;
            if (op.Volume6.Sign <= 0)
                return false;

            // Cancel exact opposite duplicate triangles (same 3 vertices, reversed winding).
            var triBalance = new Dictionary<Index3i, int>(op.Triangles.Length);
            for (int i = 0; i < op.Triangles.Length; ++i) {
                Index3i f = op.Triangles[i];
                Index3i r = RotateTriMin(f);
                Index3i rev = RotateTriMin(new Index3i(f.a, f.c, f.b));
                if (triBalance.TryGetValue(rev, out int revCount) && revCount > 0) {
                    if (revCount == 1) triBalance.Remove(rev);
                    else triBalance[rev] = revCount - 1;
                } else {
                    triBalance.TryGetValue(r, out int curCount);
                    triBalance[r] = curCount + 1;
                }
            }

            if (triBalance.Count < 4)
                return false;

            var activeTris = new List<Index3i>(triBalance.Count);
            foreach (var kv in triBalance) {
                // Any duplicate identical-orientation face implies winding >= 2 or overlap -> not a simple convex boundary.
                if (kv.Value != 1)
                    return false;
                activeTris.Add(kv.Key);
            }

            // Build undirected edge -> pair of opposite half-edges (u -> v with third vertex opp).
            var cachedVerts = new CachedPoint[op.LocalVertices.Length];
            for (int i = 0; i < op.LocalVertices.Length; ++i)
                cachedVerts[i] = MakeCachedPoint(op.LocalVertices[i]);

            var edgeAdj = new Dictionary<long, (int fwdOpp, int revOpp, int count)>(EdgeKeyComparer.Instance);
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                if (!RecordDihedralEdge(edgeAdj, f.a, f.b, f.c) ||
                    !RecordDihedralEdge(edgeAdj, f.b, f.c, f.a) ||
                    !RecordDihedralEdge(edgeAdj, f.c, f.a, f.b))
                    return false;
            }

            foreach (var kv in edgeAdj) {
                var e = kv.Value;
                if (e.count != 2 || e.fwdOpp < 0 || e.revOpp < 0)
                    return false;
                int u = (int)(kv.Key >> 32);
                int v = (int)(kv.Key & 0xFFFFFFFFL);
                // Triangle (u, v, fwdOpp) is outward CCW; strictly reflex iff revOpp lies strictly outside its plane.
                if (ExactOrient3d(cachedVerts[u], cachedVerts[v], cachedVerts[e.fwdOpp], cachedVerts[e.revOpp]) > 0)
                    return false;
            }

            // Collect exact vertices referenced by remaining triangles.
            var used = new bool[op.LocalVertices.Length];
            var usedPts = new List<Int3>(op.LocalVertices.Length);
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                if (!used[f.a]) { used[f.a] = true; usedPts.Add(op.LocalVertices[f.a]); }
                if (!used[f.b]) { used[f.b] = true; usedPts.Add(op.LocalVertices[f.b]); }
                if (!used[f.c]) { used[f.c] = true; usedPts.Add(op.LocalVertices[f.c]); }
            }

            ConvexHullResult candidate = BuildExactConvexHull(usedPts, Cancellation);
            if (candidate == null || candidate.Volume6 != op.Volume6)
                return false;

            // Every non-degenerate face plane must lie on the convex hull boundary (rules out interior shells/slits).
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                Int3 a = op.LocalVertices[f.a];
                Int3 b = op.LocalVertices[f.b];
                Int3 c = op.LocalVertices[f.c];
                Int3 n = Int3.Cross(b - a, c - a);
                if (n.IsZero)
                    continue;
                ExactPlaneKey key = ExactPlaneKey.Create(n.X, n.Y, n.Z, Int3.Dot(n, a));
                if (!candidate.PlaneKeys.Contains(key))
                    return false;
            }

            hull = candidate;
            return true;
        }

        static bool RecordDihedralEdge(Dictionary<long, (int fwdOpp, int revOpp, int count)> adj, int u, int v, int opp)
        {
            long key = ExactMeshArrangement.EdgeKey(u, v);
            if (!adj.TryGetValue(key, out var e))
                e = (-1, -1, 0);
            if (e.count >= 2)
                return false;
            if (u < v) {
                if (e.fwdOpp >= 0) return false;
                e.fwdOpp = opp;
            } else {
                if (e.revOpp >= 0) return false;
                e.revOpp = opp;
            }
            e.count++;
            adj[key] = e;
            return true;
        }

        sealed class HullFace
        {
            public int Id;
            public int A, B, C;
            public int Twin0, Twin1, Twin2;       // neighbor face id across (A,B), (B,C), (C,A)
            public int TwinEdge0, TwinEdge1, TwinEdge2; // edge index (0,1,2) on neighbor face
            public bool Alive = true;
            public List<int> Outside = new List<int>();

            public int Vert(int e) => e == 0 ? A : (e == 1 ? B : C);
            public int Twin(int e) => e == 0 ? Twin0 : (e == 1 ? Twin1 : Twin2);
            public int TwinEdge(int e) => e == 0 ? TwinEdge0 : (e == 1 ? TwinEdge1 : TwinEdge2);

            public void SetTwin(int e, int fId, int fEdge)
            {
                if (e == 0) { Twin0 = fId; TwinEdge0 = fEdge; }
                else if (e == 1) { Twin1 = fId; TwinEdge1 = fEdge; }
                else { Twin2 = fId; TwinEdge2 = fEdge; }
            }
        }

        // Exact 3D Quickhull with conflict lists (Barber, Dobkin & Huhdanpaa 1996),
        // exact coplanar facet merging, collinear vertex removal, and canonical fan triangulation.
        internal ConvexHullResult BuildExactConvexHull(IReadOnlyList<Int3> inputPts, CancellationToken ct)
        {
            if (inputPts == null || inputPts.Count < 4)
                return null;

            // Deduplicate and sort lexicographically for complete input-order invariance.
            var sorted = new List<Int3>(inputPts.Count);
            for (int i = 0; i < inputPts.Count; ++i)
                sorted.Add(inputPts[i]);
            sorted.Sort();

            var ptsList = new List<CachedPoint>(sorted.Count);
            ptsList.Add(MakeCachedPoint(sorted[0]));
            for (int i = 1; i < sorted.Count; ++i) {
                if (!sorted[i].Equals(sorted[i - 1]))
                    ptsList.Add(MakeCachedPoint(sorted[i]));
            }
            if (ptsList.Count < 4)
                return null;

            CachedPoint[] pts = ptsList.ToArray();
            int n = pts.Length;

            // Select deterministic non-degenerate initial tetrahedron.
            int i0 = 0;
            int i1 = -1;
            BigInteger bestD2 = -BigInteger.One;
            for (int i = 1; i < n; ++i) {
                BigInteger d2 = (pts[i].Int - pts[i0].Int).LengthSquared;
                if (d2 > bestD2) { bestD2 = d2; i1 = i; }
            }
            if (i1 < 0 || bestD2.IsZero)
                return null;

            Int3 e01 = pts[i1].Int - pts[i0].Int;
            int i2 = -1;
            BigInteger bestArea2 = BigInteger.Zero;
            for (int i = 0; i < n; ++i) {
                if (i == i0 || i == i1) continue;
                BigInteger a2 = Int3.Cross(e01, pts[i].Int - pts[i0].Int).LengthSquared;
                if (a2 > bestArea2) { bestArea2 = a2; i2 = i; }
            }
            if (i2 < 0 || bestArea2.IsZero)
                return null;

            int i3 = -1;
            BigInteger bestVol = BigInteger.Zero;
            for (int i = 0; i < n; ++i) {
                if (i == i0 || i == i1 || i == i2) continue;
                BigInteger v = BigInteger.Abs(ExactDet3(pts[i0].Int, pts[i1].Int, pts[i2].Int, pts[i].Int));
                if (v > bestVol) { bestVol = v; i3 = i; }
            }
            if (i3 < 0 || bestVol.IsZero)
                return null;

            // Orient so Orient3d(i0, i1, i2, i3) < 0 (i3 strictly behind CCW outward face (i0, i1, i2)).
            if (ExactOrient3d(pts[i0], pts[i1], pts[i2], pts[i3]) > 0) {
                int tmp = i1; i1 = i2; i2 = tmp;
            }

            var faces = new List<HullFace>(n * 2);
            HullFace f0 = new HullFace { Id = 0, A = i0, B = i1, C = i2 };
            HullFace f1 = new HullFace { Id = 1, A = i0, B = i3, C = i1 };
            HullFace f2 = new HullFace { Id = 2, A = i1, B = i3, C = i2 };
            HullFace f3 = new HullFace { Id = 3, A = i2, B = i3, C = i0 };
            f0.SetTwin(0, 1, 2); f1.SetTwin(2, 0, 0);
            f0.SetTwin(1, 2, 2); f2.SetTwin(2, 0, 1);
            f0.SetTwin(2, 3, 2); f3.SetTwin(2, 0, 2);
            f1.SetTwin(0, 3, 1); f3.SetTwin(1, 1, 0);
            f1.SetTwin(1, 2, 0); f2.SetTwin(0, 1, 1);
            f2.SetTwin(1, 3, 0); f3.SetTwin(0, 2, 1);
            faces.Add(f0); faces.Add(f1); faces.Add(f2); faces.Add(f3);

            // Seed initial conflict lists.
            for (int pi = 0; pi < n; ++pi) {
                if (pi == i0 || pi == i1 || pi == i2 || pi == i3) continue;
                for (int fi = 0; fi < 4; ++fi) {
                    HullFace f = faces[fi];
                    if (ExactOrient3d(pts[f.A], pts[f.B], pts[f.C], pts[pi]) > 0) {
                        f.Outside.Add(pi);
                        break;
                    }
                }
            }

            var activeWithOutside = new Queue<int>();
            for (int fi = 0; fi < 4; ++fi) {
                if (faces[fi].Outside.Count > 0)
                    activeWithOutside.Enqueue(fi);
            }

            var bfsQueue = new Queue<int>();
            var visibleSet = new HashSet<int>();
            var visibleList = new List<int>();
            var horizonEdges = new List<(int u, int v, int twinFace, int twinEdge)>();
            var orphanPts = new List<int>();
            var orphanSeen = new HashSet<int>();

            while (activeWithOutside.Count > 0) {
                ct.ThrowIfCancellationRequested();
                int seedId = activeWithOutside.Dequeue();
                HullFace seed = faces[seedId];
                if (!seed.Alive || seed.Outside.Count == 0)
                    continue;

                // Pick farthest strictly-outside point by exact determinant (tie-break: lowest point index).
                int apex = -1;
                BigInteger maxDist = -BigInteger.One;
                for (int k = 0; k < seed.Outside.Count; ++k) {
                    int pi = seed.Outside[k];
                    BigInteger d = ExactDet3(pts[seed.A].Int, pts[seed.B].Int, pts[seed.C].Int, pts[pi].Int);
                    if (d.Sign <= 0) continue;
                    if (d > maxDist || (d == maxDist && pi < apex)) {
                        maxDist = d;
                        apex = pi;
                    }
                }
                if (apex < 0) {
                    seed.Outside.Clear();
                    continue;
                }

                // Flood-fill all faces strictly visible from apex.
                bfsQueue.Clear();
                visibleSet.Clear();
                visibleList.Clear();
                bfsQueue.Enqueue(seedId);
                visibleSet.Add(seedId);
                while (bfsQueue.Count > 0) {
                    int fid = bfsQueue.Dequeue();
                    HullFace f = faces[fid];
                    visibleList.Add(fid);
                    for (int e = 0; e < 3; ++e) {
                        int nid = f.Twin(e);
                        if (visibleSet.Contains(nid)) continue;
                        HullFace nf = faces[nid];
                        if (!nf.Alive) continue;
                        if (ExactOrient3d(pts[nf.A], pts[nf.B], pts[nf.C], pts[apex]) > 0) {
                            visibleSet.Add(nid);
                            bfsQueue.Enqueue(nid);
                        }
                    }
                }

                // Collect horizon edges (u, v) whose twin is not visible.
                horizonEdges.Clear();
                for (int k = 0; k < visibleList.Count; ++k) {
                    HullFace f = faces[visibleList[k]];
                    for (int e = 0; e < 3; ++e) {
                        int nid = f.Twin(e);
                        if (!visibleSet.Contains(nid)) {
                            int u = f.Vert(e);
                            int v = f.Vert((e + 1) % 3);
                            horizonEdges.Add((u, v, nid, f.TwinEdge(e)));
                        }
                    }
                }

                if (horizonEdges.Count < 3)
                    throw new InvalidOperationException("ExactConvexHull: horizon loop has fewer than 3 edges");

                // Chain horizon edges into a single simple closed directed loop.
                var nextEdgeMap = new Dictionary<int, int>(horizonEdges.Count);
                for (int k = 0; k < horizonEdges.Count; ++k) {
                    int u = horizonEdges[k].u;
                    if (nextEdgeMap.ContainsKey(u))
                        throw new InvalidOperationException("ExactConvexHull: non-simple horizon loop");
                    nextEdgeMap[u] = k;
                }

                // Start deterministically at the smallest vertex index on the horizon.
                int startIdx = 0;
                for (int k = 1; k < horizonEdges.Count; ++k) {
                    if (horizonEdges[k].u < horizonEdges[startIdx].u)
                        startIdx = k;
                }

                int m = horizonEdges.Count;
                var orderedHorizon = new (int u, int v, int twinFace, int twinEdge)[m];
                int curEdgeIdx = startIdx;
                for (int k = 0; k < m; ++k) {
                    var he = horizonEdges[curEdgeIdx];
                    orderedHorizon[k] = he;
                    if (!nextEdgeMap.TryGetValue(he.v, out curEdgeIdx))
                        throw new InvalidOperationException("ExactConvexHull: broken horizon loop");
                }
                if (curEdgeIdx != startIdx)
                    throw new InvalidOperationException("ExactConvexHull: horizon did not close into one cycle");

                // Gather orphaned conflict points and mark visible faces dead.
                orphanPts.Clear();
                orphanSeen.Clear();
                for (int k = 0; k < visibleList.Count; ++k) {
                    HullFace f = faces[visibleList[k]];
                    f.Alive = false;
                    for (int j = 0; j < f.Outside.Count; ++j) {
                        int pi = f.Outside[j];
                        if (pi != apex && orphanSeen.Add(pi))
                            orphanPts.Add(pi);
                    }
                    f.Outside.Clear();
                }
                orphanPts.Sort();

                // Build new cone faces (u, v, apex) and wire twin links cleanly.
                int baseFaceId = faces.Count;
                var newFaces = new HullFace[m];
                for (int k = 0; k < m; ++k) {
                    var he = orderedHorizon[k];
                    int fid = baseFaceId + k;
                    var nf = new HullFace { Id = fid, A = he.u, B = he.v, C = apex };
                    nf.SetTwin(0, he.twinFace, he.twinEdge);
                    faces[he.twinFace].SetTwin(he.twinEdge, fid, 0);
                    newFaces[k] = nf;
                    faces.Add(nf);
                }
                for (int k = 0; k < m; ++k) {
                    int prev = (k + m - 1) % m;
                    int next = (k + 1) % m;
                    // edge 1 is (v, apex) -> meets next face's edge 2 (apex, v)
                    // edge 2 is (apex, u) -> meets prev face's edge 1 (u, apex)
                    newFaces[k].SetTwin(1, newFaces[next].Id, 2);
                    newFaces[k].SetTwin(2, newFaces[prev].Id, 1);
                }

                // Reassign orphaned conflict points to the first strictly visible new cone face.
                for (int j = 0; j < orphanPts.Count; ++j) {
                    int pi = orphanPts[j];
                    for (int k = 0; k < m; ++k) {
                        HullFace nf = newFaces[k];
                        if (ExactOrient3d(pts[nf.A], pts[nf.B], pts[nf.C], pts[pi]) > 0) {
                            nf.Outside.Add(pi);
                            break;
                        }
                    }
                }
                for (int k = 0; k < m; ++k) {
                    if (newFaces[k].Outside.Count > 0)
                        activeWithOutside.Enqueue(newFaces[k].Id);
                }
            }

            return MergeCoplanarAndCanonicalize(pts, faces, ct);
        }

        // Group final hull faces by exact outward ExactPlaneKey, extract single convex CCW boundary loop,
        // drop exact collinear boundary vertices, rotate to lexicographic min Int3, and fan-triangulate.
        static ConvexHullResult MergeCoplanarAndCanonicalize(CachedPoint[] pts, List<HullFace> faces, CancellationToken ct)
        {
            var groups = new Dictionary<ExactPlaneKey, List<Index3i>>();
            for (int i = 0; i < faces.Count; ++i) {
                HullFace f = faces[i];
                if (!f.Alive) continue;
                Int3 a = pts[f.A].Int;
                Int3 b = pts[f.B].Int;
                Int3 c = pts[f.C].Int;
                Int3 n = Int3.Cross(b - a, c - a);
                if (n.IsZero) continue;
                ExactPlaneKey key = ExactPlaneKey.Create(n.X, n.Y, n.Z, Int3.Dot(n, a));
                if (!groups.TryGetValue(key, out List<Index3i> list)) {
                    list = new List<Index3i>();
                    groups[key] = list;
                }
                list.Add(new Index3i(f.A, f.B, f.C));
            }

            var usedVerts = new Dictionary<Int3, int>();
            var uniqueVerts = new List<Int3>();
            var rawTris = new List<(Int3 a, Int3 b, Int3 c)>();
            var planeKeys = new HashSet<ExactPlaneKey>();

            foreach (var kv in groups) {
                ct.ThrowIfCancellationRequested();
                ExactPlaneKey key = kv.Key;
                List<Index3i> gtris = kv.Value;
                planeKeys.Add(key);

                // Cancel interior directed edges within this coplanar facet.
                var directedEdges = new HashSet<long>(EdgeKeyComparer.Instance);
                for (int i = 0; i < gtris.Count; ++i) {
                    Index3i f = gtris[i];
                    AddOrCancelDirectedEdge(directedEdges, f.a, f.b);
                    AddOrCancelDirectedEdge(directedEdges, f.b, f.c);
                    AddOrCancelDirectedEdge(directedEdges, f.c, f.a);
                }

                var nextOf = new Dictionary<int, int>(directedEdges.Count);
                int firstU = int.MaxValue;
                foreach (long ek in directedEdges) {
                    int u = (int)(ek >> 32);
                    int v = (int)(ek & 0xFFFFFFFFL);
                    if (nextOf.ContainsKey(u))
                        throw new InvalidOperationException("ExactConvexHull: coplanar face boundary is not a simple loop");
                    nextOf[u] = v;
                    if (u < firstU) firstU = u;
                }
                if (nextOf.Count < 3)
                    throw new InvalidOperationException("ExactConvexHull: coplanar face boundary has fewer than 3 vertices");

                var loop = new List<Int3>(nextOf.Count);
                int cur = firstU;
                for (int k = 0; k < nextOf.Count; ++k) {
                    loop.Add(pts[cur].Int);
                    if (!nextOf.TryGetValue(cur, out cur))
                        throw new InvalidOperationException("ExactConvexHull: broken coplanar face loop");
                }
                if (cur != firstU)
                    throw new InvalidOperationException("ExactConvexHull: coplanar face boundary has multiple loops");

                // Drop exact collinear vertices along the convex loop.
                bool dropped;
                do {
                    dropped = false;
                    if (loop.Count <= 3) break;
                    var kept = new List<Int3>(loop.Count);
                    int count = loop.Count;
                    for (int i = 0; i < count; ++i) {
                        Int3 prev = loop[(i + count - 1) % count];
                        Int3 curr = loop[i];
                        Int3 next = loop[(i + 1) % count];
                        if (Int3.Cross(curr - prev, next - curr).IsZero) {
                            dropped = true;
                            continue;
                        }
                        kept.Add(curr);
                    }
                    if (kept.Count >= 3)
                        loop = kept;
                    else
                        dropped = false;
                } while (dropped);

                // Rotate loop to start at the lexicographically smallest Int3 vertex for canonical triangulation.
                int minIdx = 0;
                for (int i = 1; i < loop.Count; ++i) {
                    if (loop[i].CompareTo(loop[minIdx]) < 0)
                        minIdx = i;
                }

                Int3 v0 = loop[minIdx];
                for (int i = 1; i < loop.Count - 1; ++i) {
                    Int3 v1 = loop[(minIdx + i) % loop.Count];
                    Int3 v2 = loop[(minIdx + i + 1) % loop.Count];
                    rawTris.Add((v0, v1, v2));
                    if (!usedVerts.ContainsKey(v0)) { usedVerts[v0] = 0; uniqueVerts.Add(v0); }
                    if (!usedVerts.ContainsKey(v1)) { usedVerts[v1] = 0; uniqueVerts.Add(v1); }
                    if (!usedVerts.ContainsKey(v2)) { usedVerts[v2] = 0; uniqueVerts.Add(v2); }
                }
            }

            uniqueVerts.Sort();
            for (int i = 0; i < uniqueVerts.Count; ++i)
                usedVerts[uniqueVerts[i]] = i;

            var finalTris = new Index3i[rawTris.Count];
            for (int i = 0; i < rawTris.Count; ++i) {
                var rt = rawTris[i];
                finalTris[i] = RotateTriMin(new Index3i(usedVerts[rt.a], usedVerts[rt.b], usedVerts[rt.c]));
            }
            Array.Sort(finalTris, (x, y) => {
                int c = x.a.CompareTo(y.a);
                if (c != 0) return c;
                c = x.b.CompareTo(y.b);
                if (c != 0) return c;
                return x.c.CompareTo(y.c);
            });

            Int3[] finalVerts = uniqueVerts.ToArray();
            BigInteger vol6 = ComputeVolume6(finalVerts, finalTris);
            return new ConvexHullResult {
                LocalVertices = finalVerts,
                Triangles = finalTris,
                Volume6 = vol6,
                PlaneKeys = planeKeys
            };
        }

        // Directed edge key packed in two uint32 slots without swapping u and v.
        static long DirectedEdgeKey(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        static void AddOrCancelDirectedEdge(HashSet<long> edges, int u, int v)
        {
            long rev = DirectedEdgeKey(v, u);
            if (edges.Contains(rev))
                edges.Remove(rev);
            else
                edges.Add(DirectedEdgeKey(u, v));
        }
    }
}
