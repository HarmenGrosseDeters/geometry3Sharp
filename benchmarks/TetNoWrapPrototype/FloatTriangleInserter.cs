using System;
using System.Collections.Generic;
using g3;

namespace TetNoWrapPrototype
{
    /// <summary>
    /// Stage 4: Incremental float triangle insertion into AmbientTetMesh using exact predicates
    /// (ExactPredicates.Orient3d, ExactTriangleIntersection) for cut-tet discovery and positivity gating,
    /// already-present face fast path, strict positive-area 2D slice filtering (never slicing unrelated
    /// corner-touching tets with the triangle's infinite plane), V_delta logical snapping, coplanar 2D
    /// edge-crossing splits, conforming neighbor-edge inclusion, and TetSubdivisionTable's verified 63-mask subdivider.
    /// </summary>
    internal sealed class FloatTriangleInserter
    {
        public int AlreadyPresent { get; private set; }
        public int InsertedCount { get; private set; }
        public int SkippedDegenerate { get; private set; }
        public int PostponedCount { get; private set; }
        public int CoplanarSplits { get; private set; }
        public int RollbacksOrient { get; private set; }
        public int RollbacksSnapCap { get; private set; }

        readonly AmbientTetMesh mesh;
        int locateHint = -1;

        // Position lookup for fast already-a-face detection (input vertices already inserted in Delaunay3)
        readonly Dictionary<Vector3d, int> posToVert = new Dictionary<Vector3d, int>();

        // Reusable scratch buffers
        readonly HashSet<int> cutTets = new HashSet<int>();
        readonly Queue<int> bfs = new Queue<int>();
        readonly HashSet<int> visitedTets = new HashSet<int>();
        readonly Dictionary<int, int> vertSign = new Dictionary<int, int>();
        readonly Dictionary<int, double> vertDist = new Dictionary<int, double>();
        readonly Dictionary<(int, int), Vector3d> cutEdgePos = new Dictionary<(int, int), Vector3d>();
        readonly Dictionary<(int, int), int> cutEdgeVid = new Dictionary<(int, int), int>();
        readonly HashSet<int> subTetsSet = new HashSet<int>();
        readonly List<int> edgeTetsBuf = new List<int>(32);

        public FloatTriangleInserter(AmbientTetMesh mesh)
        {
            this.mesh = mesh;
            TetSubdivisionTable.EnsureInitialized();
            for (int v = 0; v < mesh.Pos.Count; ++v) {
                Vector3d key = mesh.Pos[v] + Vector3d.Zero;
                if (!posToVert.ContainsKey(key)) posToVert[key] = v;
            }
        }

        public List<int> InsertTriangles(
            DMesh3 surface,
            IReadOnlyList<int> triIds,
            double[] triEps,
            double epsZero,
            bool isRetryPass,
            Func<bool> cancelF = null,
            int maxTets = 2_000_000)
        {
            var postponed = new List<int>();
            for (int idx = 0; idx < triIds.Count; ++idx) {
                if ((idx & 63) == 0 && cancelF != null && cancelF()) break;
                if (mesh.AliveTetCount >= maxTets) {
                    for (int r = idx; r < triIds.Count; ++r) postponed.Add(triIds[r]);
                    break;
                }
                int tid = triIds[idx];
                Index3i tv = surface.GetTriangle(tid);
                Vector3d p0 = surface.GetVertex(tv.a);
                Vector3d p1 = surface.GetVertex(tv.b);
                Vector3d p2 = surface.GetVertex(tv.c);
                var tri = new Triangle3d(p0, p1, p2);
                if (ExactTriangleIntersection.IsDegenerate(ref tri)) {
                    SkippedDegenerate++;
                    continue;
                }
                // Fast path: if all 3 vertices already exist in AmbientTetMesh and form an existing tet face, tag and skip!
                if (try_tag_existing_face(p0, p1, p2)) {
                    AlreadyPresent++;
                    InsertedCount++;
                    continue;
                }
                double epsF = (triEps != null && tid < triEps.Length && triEps[tid] > 0) ? triEps[tid] : 1e-3;
                double delta = isRetryPass ? Math.Max(epsZero, 0.05 * epsF) : Math.Max(epsZero, 1e-3 * epsF);
                if (InsertOne(ref tri, epsF, delta, epsZero)) {
                    InsertedCount++;
                } else {
                    PostponedCount++;
                    postponed.Add(tid);
                }
            }
            return postponed;
        }

        bool try_tag_existing_face(Vector3d p0, Vector3d p1, Vector3d p2)
        {
            if (!posToVert.TryGetValue(p0 + Vector3d.Zero, out int v0) || mesh.VTets[v0].Count == 0) return false;
            if (!posToVert.TryGetValue(p1 + Vector3d.Zero, out int v1) || mesh.VTets[v1].Count == 0) return false;
            if (!posToVert.TryGetValue(p2 + Vector3d.Zero, out int v2) || mesh.VTets[v2].Count == 0) return false;
            if (v0 == v1 || v1 == v2 || v0 == v2) return false;

            List<int> star = mesh.VTets[v0];
            for (int i = 0; i < star.Count; ++i) {
                int tid = star[i];
                if (!mesh.Alive[tid]) continue;
                Index4i t = mesh.Tets[tid];
                bool has1 = (t.a == v1 || t.b == v1 || t.c == v1 || t.d == v1);
                if (!has1) continue;
                bool has2 = (t.a == v2 || t.b == v2 || t.c == v2 || t.d == v2);
                if (!has2) continue;
                // Find the face opposite the 4th vertex
                for (int f = 0; f < 4; ++f) {
                    int vf = t[f];
                    if (vf != v0 && vf != v1 && vf != v2) {
                        mesh.SetFaceTracked(tid, f);
                        locateHint = tid;
                        return true;
                    }
                }
            }
            return false;
        }

        public bool InsertOne(ref Triangle3d tri, double epsF, double delta, double epsZero)
        {
            Vector3d p0 = tri.V0, p1 = tri.V1, p2 = tri.V2;
            Vector3d rawN = (p1 - p0).Cross(p2 - p0);
            double nLen = rawN.Length;
            if (!(nLen > 0)) return true;
            Vector3d normal = rawN / nLen;
            int axisDrop = dominant_axis(normal);

            var triBox = new AxisAlignedBox3d(p0, p1);
            triBox.Contain(p2);
            triBox.Expand(Math.Max(delta * 4, 1e-7));

            // 1. Find ONLY alive tets that are genuinely cut by tri (strictly positive 2D slice overlap with tri,
            //    or coplanar with a strict 2D edge crossing) — NEVER slicing unrelated corner-touching tets!
            find_strict_cut_tets(ref tri, ref triBox, normal, axisDrop, delta, out bool anyCoplanar);
            if (cutTets.Count == 0 && !anyCoplanar) return true;

            // 2. Classify vertices of cutTets against plane(tri) with logical snapping tolerance delta
            vertSign.Clear();
            vertDist.Clear();
            foreach (int tid in cutTets) {
                Index4i t = mesh.Tets[tid];
                for (int i = 0; i < 4; ++i) {
                    int v = t[i];
                    if (vertSign.ContainsKey(v)) continue;
                    double sd = (mesh.Pos[v] - p0).Dot(normal);
                    vertDist[v] = sd;
                    vertSign[v] = Math.Abs(sd) <= delta ? 0 : (sd > 0 ? 1 : -1);
                }
            }

            // Fixed-point snap of edges whose plane intersection falls within delta of an endpoint (capped at 8 rounds)
            cutEdgePos.Clear();
            for (int round = 0; round < 8; ++round) {
                bool snappedAny = false;
                foreach (int tid in cutTets) {
                    Index4i t = mesh.Tets[tid];
                    for (int e = 0; e < 6; ++e) {
                        int u = t[TetSubdivisionTable.EdgeVerts[e, 0]];
                        int w = t[TetSubdivisionTable.EdgeVerts[e, 1]];
                        int su = vertSign[u], sw = vertSign[w];
                        if (su * sw >= 0) continue;
                        double du = vertDist[u], dw = vertDist[w];
                        double denom = du - dw;
                        if (denom == 0) continue;
                        double param = du / denom;
                        double len = (mesh.Pos[w] - mesh.Pos[u]).Length;
                        if (param * len <= delta) {
                            if (vertSign[u] != 0) { vertSign[u] = 0; snappedAny = true; }
                        } else if ((1.0 - param) * len <= delta) {
                            if (vertSign[w] != 0) { vertSign[w] = 0; snappedAny = true; }
                        }
                    }
                }
                if (!snappedAny) break;
                if (round == 7) {
                    RollbacksSnapCap++;
                    return false;
                }
            }

            // 3. Collect crossing edges ONLY from tets in cutTets whose plane slice overlaps tri
            foreach (int tid in cutTets) {
                Index4i t = mesh.Tets[tid];
                for (int e = 0; e < 6; ++e) {
                    int u = t[TetSubdivisionTable.EdgeVerts[e, 0]];
                    int w = t[TetSubdivisionTable.EdgeVerts[e, 1]];
                    int su = vertSign[u], sw = vertSign[w];
                    if (su * sw >= 0) continue;
                    var ek = AmbientTetMesh.EdgeKey(u, w);
                    if (cutEdgePos.ContainsKey(ek)) continue;
                    double du = vertDist[u], dw = vertDist[w];
                    double param = du / (du - dw);
                    if (!(param > 1e-12 && param < 1.0 - 1e-12)) continue;
                    Vector3d q = (1.0 - param) * mesh.Pos[u] + param * mesh.Pos[w];
                    cutEdgePos[ek] = q;
                }
            }

            // 4. Coplanar edge-crossing pass (handles coplanar overlapping faces AND open-boundary edges in-plane)
            foreach (int tid in cutTets) {
                Index4i t = mesh.Tets[tid];
                for (int e = 0; e < 6; ++e) {
                    int u = t[TetSubdivisionTable.EdgeVerts[e, 0]];
                    int w = t[TetSubdivisionTable.EdgeVerts[e, 1]];
                    if (vertSign[u] != 0 || vertSign[w] != 0) continue;
                    var ek = AmbientTetMesh.EdgeKey(u, w);
                    if (cutEdgePos.ContainsKey(ek)) continue;
                    if (try_coplanar_edge_cross(mesh.Pos[u], mesh.Pos[w], ref tri, axisDrop, delta, out Vector3d q)) {
                        cutEdgePos[ek] = q;
                        CoplanarSplits++;
                    }
                }
            }

            if (cutEdgePos.Count == 0) {
                tag_tracked_faces(cutTets, ref tri, normal, delta, epsF);
                return true;
            }

            // 5. Build conforming cavity subTetsSet = union of edge stars of every cut edge
            subTetsSet.Clear();
            foreach (var ek in cutEdgePos.Keys) {
                mesh.GetEdgeTets(ek.Item1, ek.Item2, edgeTetsBuf);
                for (int i = 0; i < edgeTetsBuf.Count; ++i)
                    subTetsSet.Add(edgeTetsBuf[i]);
            }

            // 6. Stage virtual vertex IDs and verify ExactPredicates.Orient3d > 0 on EVERY generated sub-tet!
            int baseVid = mesh.Pos.Count;
            var stagedPts = new List<Vector3d>(cutEdgePos.Count + 16);
            cutEdgeVid.Clear();
            foreach (var kv in cutEdgePos) {
                int vid = baseVid + stagedPts.Count;
                stagedPts.Add(kv.Value);
                cutEdgeVid[kv.Key] = vid;
            }

            Vector3d GetPos(int v) => v < baseVid ? mesh.Pos[v] : stagedPts[v - baseVid];

            var stagedNewTets = new List<Index4i>(subTetsSet.Count * 4);
            var stagedTracked = new List<byte>(subTetsSet.Count * 4);
            var stagedEdgeMids = new int[6];
            var stagedCenterVids = new List<int>();

            foreach (int tid in subTetsSet) {
                Index4i tv = mesh.Tets[tid];
                byte oldTracked = mesh.TrackedFaceMask[tid];
                for (int e = 0; e < 6; ++e) {
                    int u = tv[TetSubdivisionTable.EdgeVerts[e, 0]];
                    int w = tv[TetSubdivisionTable.EdgeVerts[e, 1]];
                    stagedEdgeMids[e] = cutEdgeVid.TryGetValue(AmbientTetMesh.EdgeKey(u, w), out int mv) ? mv : -1;
                }
                int db = TetSubdivisionTable.ComputeDiagBits(tv, stagedEdgeMids, out int mask);
                if (mask == 0) continue;
                TetSubdivisionTable.Entry entry = TetSubdivisionTable.Lookup(mask, db);

                int centerVid = -1;
                if (entry.UsesCenter) {
                    centerVid = baseVid + stagedPts.Count;
                    Vector3d c = 0.25 * (mesh.Pos[tv.a] + mesh.Pos[tv.b] + mesh.Pos[tv.c] + mesh.Pos[tv.d]);
                    stagedPts.Add(c);
                    stagedCenterVids.Add(centerVid);
                }

                int[] faceLocalBit = new int[4];
                if (oldTracked != 0) {
                    for (int f = 0; f < 4; ++f) {
                        int i0 = TetSubdivisionTable.FaceVerts[f, 0];
                        int i1 = TetSubdivisionTable.FaceVerts[f, 1];
                        int i2 = TetSubdivisionTable.FaceVerts[f, 2];
                        int b = (1 << i0) | (1 << i1) | (1 << i2);
                        for (int e = 0; e < 6; ++e) {
                            int eu = TetSubdivisionTable.EdgeVerts[e, 0], ew = TetSubdivisionTable.EdgeVerts[e, 1];
                            if (((b >> eu) & 1) != 0 && ((b >> ew) & 1) != 0) b |= (1 << (4 + e));
                        }
                        faceLocalBit[f] = b;
                    }
                }

                for (int s = 0; s < entry.SubTets.Length; ++s) {
                    Index4i lt = entry.SubTets[s];
                    int ga = map_local(lt.a, tv, stagedEdgeMids, centerVid);
                    int gb = map_local(lt.b, tv, stagedEdgeMids, centerVid);
                    int gc = map_local(lt.c, tv, stagedEdgeMids, centerVid);
                    int gd = map_local(lt.d, tv, stagedEdgeMids, centerVid);

                    if (ExactPredicates.Orient3d(GetPos(ga), GetPos(gb), GetPos(gc), GetPos(gd)) <= 0) {
                        RollbacksOrient++;
                        return false;
                    }

                    byte newTrack = 0;
                    if (oldTracked != 0) {
                        for (int sf = 0; sf < 4; ++sf) {
                            int la = lt[Delaunay3.FacetIndices[sf, 0]];
                            int lb = lt[Delaunay3.FacetIndices[sf, 1]];
                            int lc = lt[Delaunay3.FacetIndices[sf, 2]];
                            int subBit = (1 << la) | (1 << lb) | (1 << lc);
                            for (int of = 0; of < 4; ++of) {
                                if (((oldTracked >> of) & 1) == 0) continue;
                                if ((subBit & faceLocalBit[of]) == subBit) {
                                    newTrack |= (byte)(1 << sf);
                                    break;
                                }
                            }
                        }
                    }

                    stagedNewTets.Add(new Index4i(ga, gb, gc, gd));
                    stagedTracked.Add(newTrack);
                }
            }

            // 7. Commit vertices & tets atomically
            foreach (var kv in cutEdgePos) {
                byte bmask = (byte)(mesh.VertexBBoxMask[kv.Key.Item1] & mesh.VertexBBoxMask[kv.Key.Item2]);
                double tlen = 0.5 * (mesh.VertexTargetLen[kv.Key.Item1] + mesh.VertexTargetLen[kv.Key.Item2]);
                byte ebuck = Math.Max(mesh.VertexEpsBucket[kv.Key.Item1], mesh.VertexEpsBucket[kv.Key.Item2]);
                int nv = mesh.AddVertex(kv.Value, bmask, ebuck, tlen);
                Vector3d kpos = kv.Value + Vector3d.Zero;
                if (!posToVert.ContainsKey(kpos)) posToVert[kpos] = nv;
            }
            for (int i = 0; i < stagedCenterVids.Count; ++i) {
                int vid = stagedCenterVids[i];
                mesh.AddVertex(stagedPts[vid - baseVid], 0, 0, 0.05);
            }

            List<int> created = mesh.ReplaceRegion(subTetsSet, stagedNewTets, stagedTracked);
            if (created.Count > 0) locateHint = created[0];

            // 8. Tag newly created on-plane sub-faces covering 'tri'
            tag_tracked_faces(created, ref tri, normal, delta, epsF);
            return true;
        }

        static int map_local(int idx, Index4i tv, int[] mids, int centerVid)
        {
            if (idx < 4) return tv[idx];
            if (idx < 10) return mids[idx - 4];
            return centerVid;
        }

        void tag_tracked_faces(IEnumerable<int> tets, ref Triangle3d tri, Vector3d normal, double delta, double epsF)
        {
            double planeTol = Math.Max(delta * 4, 1e-6);
            double dist2Max = Math.Max(planeTol * planeTol * 4, 1e-10);
            foreach (int tid in tets) {
                if (!mesh.Alive[tid]) continue;
                for (int f = 0; f < 4; ++f) {
                    Index3i fv = mesh.FaceOf(tid, f);
                    Vector3d a = mesh.Pos[fv.a], b = mesh.Pos[fv.b], c = mesh.Pos[fv.c];
                    if (Math.Abs((a - tri.V0).Dot(normal)) > planeTol) continue;
                    if (Math.Abs((b - tri.V0).Dot(normal)) > planeTol) continue;
                    if (Math.Abs((c - tri.V0).Dot(normal)) > planeTol) continue;
                    Vector3d mid = (a + b + c) / 3.0;
                    if (DistPoint3Triangle3.DistanceSqr(ref mid, ref tri, out _, out _) <= dist2Max)
                        mesh.SetFaceTracked(tid, f);
                }
            }
        }

        /// <summary>
        /// BFS over all tets touching tri (for full connectivity across shared vertices/edges),
        /// but adds a tet to cutTets ONLY if:
        ///   (a) plane(tri) strictly separates its vertices AND the 2D convex slice (tet ∩ plane(tri))
        ///       has strictly positive 2D overlap area with tri, OR
        ///   (b) a face of tet lies on plane(tri) and has an edge strictly crossing an edge of tri in 2D.
        /// This eliminates 100% of spurious infinite-plane cuts on corner-touching tets!
        /// </summary>
        void find_strict_cut_tets(ref Triangle3d tri, ref AxisAlignedBox3d triBox, Vector3d normal, int drop, double delta, out bool anyCoplanar)
        {
            cutTets.Clear();
            bfs.Clear();
            visitedTets.Clear();
            anyCoplanar = false;

            // Precompute 2D CCW triangle vertices for clipping
            Vector2d t0 = proj2(tri.V0, drop), t1 = proj2(tri.V1, drop), t2 = proj2(tri.V2, drop);
            double triArea2 = cross2(t1 - t0, t2 - t0);
            if (triArea2 < 0) { var tmp = t1; t1 = t2; t2 = tmp; triArea2 = -triArea2; }
            if (!(triArea2 > 0)) return;
            double areaTol = 1e-12 * triArea2;

            // Seed BFS from vertices & centroid (and if vertex already exists in mesh, enqueue its whole star directly!)
            seed_point(tri.V0);
            seed_point(tri.V1);
            seed_point(tri.V2);
            seed_point((tri.V0 + tri.V1 + tri.V2) / 3.0);

            var poly = new List<Vector2d>(8);
            var clipBuf = new List<Vector2d>(12);
            Span<int> ss = stackalloc int[4];
            Span<double> dd = stackalloc double[4];

            while (bfs.Count > 0) {
                int tid = bfs.Dequeue();
                if (!tet_intersects_triangle(tid, ref tri)) continue;

                // Check whether tid is genuinely cut by tri (strict interior slice overlap or coplanar edge cross)
                Index4i tv = mesh.Tets[tid];
                double d0 = (mesh.Pos[tv.a] - tri.V0).Dot(normal);
                double d1 = (mesh.Pos[tv.b] - tri.V0).Dot(normal);
                double d2 = (mesh.Pos[tv.c] - tri.V0).Dot(normal);
                double d3 = (mesh.Pos[tv.d] - tri.V0).Dot(normal);
                int s0 = Math.Abs(d0) <= delta ? 0 : (d0 > 0 ? 1 : -1);
                int s1 = Math.Abs(d1) <= delta ? 0 : (d1 > 0 ? 1 : -1);
                int s2 = Math.Abs(d2) <= delta ? 0 : (d2 > 0 ? 1 : -1);
                int s3 = Math.Abs(d3) <= delta ? 0 : (d3 > 0 ? 1 : -1);

                bool hasPos = (s0 > 0 || s1 > 0 || s2 > 0 || s3 > 0);
                bool hasNeg = (s0 < 0 || s1 < 0 || s2 < 0 || s3 < 0);
                int zeros = (s0 == 0 ? 1 : 0) + (s1 == 0 ? 1 : 0) + (s2 == 0 ? 1 : 0) + (s3 == 0 ? 1 : 0);

                if (hasPos && hasNeg) {
                    // Build 2D convex slice polygon (tet ∩ plane(tri))
                    poly.Clear();
                    if (s0 == 0) poly.Add(proj2(mesh.Pos[tv.a], drop));
                    if (s1 == 0) poly.Add(proj2(mesh.Pos[tv.b], drop));
                    if (s2 == 0) poly.Add(proj2(mesh.Pos[tv.c], drop));
                    if (s3 == 0) poly.Add(proj2(mesh.Pos[tv.d], drop));
                    ss[0] = s0; ss[1] = s1; ss[2] = s2; ss[3] = s3;
                    dd[0] = d0; dd[1] = d1; dd[2] = d2; dd[3] = d3;
                    for (int e = 0; e < 6; ++e) {
                        int i = TetSubdivisionTable.EdgeVerts[e, 0], j = TetSubdivisionTable.EdgeVerts[e, 1];
                        if (ss[i] * ss[j] < 0) {
                            double param = dd[i] / (dd[i] - dd[j]);
                            Vector3d q = (1.0 - param) * mesh.Pos[tv[i]] + param * mesh.Pos[tv[j]];
                            poly.Add(proj2(q, drop));
                        }
                    }
                    if (poly.Count >= 3) {
                        order_convex_ccw(poly);
                        if (clip_polygon_area_against_tri(poly, t0, t1, t2, clipBuf) > areaTol)
                            cutTets.Add(tid);
                    }
                } else if (zeros >= 3) {
                    // Coplanar face on plane(tri): include if any coplanar edge crosses tri's edges or overlaps tri
                    anyCoplanar = true;
                    for (int e = 0; e < 6; ++e) {
                        int i = TetSubdivisionTable.EdgeVerts[e, 0], j = TetSubdivisionTable.EdgeVerts[e, 1];
                        int si = i == 0 ? s0 : (i == 1 ? s1 : (i == 2 ? s2 : s3));
                        int sj = j == 0 ? s0 : (j == 1 ? s1 : (j == 2 ? s2 : s3));
                        if (si == 0 && sj == 0 && try_coplanar_edge_cross(mesh.Pos[tv[i]], mesh.Pos[tv[j]], ref tri, drop, delta, out _)) {
                            cutTets.Add(tid);
                            break;
                        }
                    }
                }

                // Expand BFS along face neighbors AND vertex stars of vertices near triBox
                Index4i nb = mesh.Neigh[tid];
                for (int f = 0; f < 4; ++f) {
                    int n = nb[f];
                    if (n >= 0 && mesh.Alive[n] && !visitedTets.Contains(n) && tet_box_overlaps(n, ref triBox))
                        enqueue(n);
                }
                for (int i = 0; i < 4; ++i) {
                    int v = tv[i];
                    if (!triBox.Contains(mesh.Pos[v])) continue;
                    List<int> star = mesh.VTets[v];
                    for (int k = 0; k < star.Count; ++k) {
                        int n = star[k];
                        if (mesh.Alive[n] && !visitedTets.Contains(n) && tet_box_overlaps(n, ref triBox))
                            enqueue(n);
                    }
                }
            }
        }

        void seed_point(Vector3d p)
        {
            if (posToVert.TryGetValue(p + Vector3d.Zero, out int v) && mesh.VTets[v].Count > 0) {
                List<int> star = mesh.VTets[v];
                int added = 0;
                for (int i = 0; i < star.Count; ++i)
                    if (mesh.Alive[star[i]]) { locateHint = star[i]; enqueue(star[i]); added++; }
                if (added > 0) return;
            }
            int t = mesh.Locate(p, locateHint);
            if (t >= 0) { locateHint = t; enqueue(t); }
        }

        void enqueue(int tid)
        {
            if (visitedTets.Add(tid)) bfs.Enqueue(tid);
        }

        static double cross2(Vector2d a, Vector2d b) => a.x * b.y - a.y * b.x;

        static void order_convex_ccw(List<Vector2d> pts)
        {
            if (pts.Count <= 2) return;
            if (pts.Count == 3) {
                if (cross2(pts[1] - pts[0], pts[2] - pts[0]) < 0) {
                    var t = pts[1]; pts[1] = pts[2]; pts[2] = t;
                }
                return;
            }
            // 4 points (quad): sort around centroid by angle
            double cx = 0, cy = 0;
            for (int i = 0; i < pts.Count; ++i) { cx += pts[i].x; cy += pts[i].y; }
            cx /= pts.Count; cy /= pts.Count;
            pts.Sort((a, b) => Math.Atan2(a.y - cy, a.x - cx).CompareTo(Math.Atan2(b.y - cy, b.x - cx)));
        }

        static double clip_polygon_area_against_tri(List<Vector2d> poly, Vector2d t0, Vector2d t1, Vector2d t2, List<Vector2d> buf)
        {
            var cur = new List<Vector2d>(poly);
            clip_halfplane(cur, t0, t1, buf);
            if (cur.Count < 3) return 0;
            clip_halfplane(cur, t1, t2, buf);
            if (cur.Count < 3) return 0;
            clip_halfplane(cur, t2, t0, buf);
            if (cur.Count < 3) return 0;
            double area2 = 0;
            Vector2d o = cur[0];
            for (int i = 1; i + 1 < cur.Count; ++i)
                area2 += cross2(cur[i] - o, cur[i + 1] - o);
            return Math.Abs(area2);
        }

        static void clip_halfplane(List<Vector2d> poly, Vector2d a, Vector2d b, List<Vector2d> outPts)
        {
            outPts.Clear();
            Vector2d ab = b - a;
            int n = poly.Count;
            if (n == 0) return;
            Vector2d prev = poly[n - 1];
            double prevSide = cross2(ab, prev - a);
            for (int i = 0; i < n; ++i) {
                Vector2d curr = poly[i];
                double currSide = cross2(ab, curr - a);
                if (currSide >= 0) {
                    if (prevSide < 0) {
                        double t = prevSide / (prevSide - currSide);
                        outPts.Add(prev + t * (curr - prev));
                    }
                    outPts.Add(curr);
                } else if (prevSide > 0) {
                    double t = prevSide / (prevSide - currSide);
                    outPts.Add(prev + t * (curr - prev));
                }
                prev = curr;
                prevSide = currSide;
            }
            poly.Clear();
            poly.AddRange(outPts);
        }

        bool tet_box_overlaps(int tid, ref AxisAlignedBox3d box)
        {
            Index4i t = mesh.Tets[tid];
            Vector3d a = mesh.Pos[t.a], b = mesh.Pos[t.b], c = mesh.Pos[t.c], d = mesh.Pos[t.d];
            if (Math.Min(Math.Min(a.x, b.x), Math.Min(c.x, d.x)) > box.Max.x) return false;
            if (Math.Max(Math.Max(a.x, b.x), Math.Max(c.x, d.x)) < box.Min.x) return false;
            if (Math.Min(Math.Min(a.y, b.y), Math.Min(c.y, d.y)) > box.Max.y) return false;
            if (Math.Max(Math.Max(a.y, b.y), Math.Max(c.y, d.y)) < box.Min.y) return false;
            if (Math.Min(Math.Min(a.z, b.z), Math.Min(c.z, d.z)) > box.Max.z) return false;
            if (Math.Max(Math.Max(a.z, b.z), Math.Max(c.z, d.z)) < box.Min.z) return false;
            return true;
        }

        bool tet_intersects_triangle(int tid, ref Triangle3d tri)
        {
            Index4i t = mesh.Tets[tid];
            if (point_in_tet(tid, tri.V0) || point_in_tet(tid, tri.V1) || point_in_tet(tid, tri.V2))
                return true;
            for (int f = 0; f < 4; ++f) {
                var face = new Triangle3d(
                    mesh.Pos[t[Delaunay3.FacetIndices[f, 0]]],
                    mesh.Pos[t[Delaunay3.FacetIndices[f, 1]]],
                    mesh.Pos[t[Delaunay3.FacetIndices[f, 2]]]);
                if (ExactTriangleIntersection.Intersects(ref tri, ref face))
                    return true;
            }
            return false;
        }

        bool point_in_tet(int tid, Vector3d p)
        {
            Index4i t = mesh.Tets[tid];
            for (int f = 0; f < 4; ++f) {
                Vector3d a = mesh.Pos[t[Delaunay3.FacetIndices[f, 0]]];
                Vector3d b = mesh.Pos[t[Delaunay3.FacetIndices[f, 1]]];
                Vector3d c = mesh.Pos[t[Delaunay3.FacetIndices[f, 2]]];
                if (ExactPredicates.Orient3d(a, b, c, p) > 0) return false;
            }
            return true;
        }

        static int dominant_axis(Vector3d n)
        {
            double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
            return ax >= ay && ax >= az ? 0 : (ay >= az ? 1 : 2);
        }

        static Vector2d proj2(Vector3d p, int drop) =>
            drop == 0 ? new Vector2d(p.y, p.z) : (drop == 1 ? new Vector2d(p.x, p.z) : new Vector2d(p.x, p.y));

        static bool try_coplanar_edge_cross(Vector3d u, Vector3d w, ref Triangle3d tri, int drop, double delta, out Vector3d hit)
        {
            hit = Vector3d.Zero;
            Vector2d pu = proj2(u, drop), pw = proj2(w, drop);
            double bestParam = -1;
            Vector3d bestQ = Vector3d.Zero;
            double len = (w - u).Length;
            if (!(len > 4 * delta)) return false;

            for (int k = 0; k < 3; ++k) {
                Vector3d a3 = k == 0 ? tri.V0 : (k == 1 ? tri.V1 : tri.V2);
                Vector3d b3 = k == 0 ? tri.V1 : (k == 1 ? tri.V2 : tri.V0);
                Vector2d pa = proj2(a3, drop), pb = proj2(b3, drop);
                int o1 = ExactPredicates.Orient2d(pu, pw, pa);
                int o2 = ExactPredicates.Orient2d(pu, pw, pb);
                if (o1 * o2 >= 0) continue;
                int o3 = ExactPredicates.Orient2d(pa, pb, pu);
                int o4 = ExactPredicates.Orient2d(pa, pb, pw);
                if (o3 * o4 >= 0) continue;

                Vector2d d1 = pw - pu, d2 = pb - pa;
                double denom = d1.x * d2.y - d1.y * d2.x;
                if (Math.Abs(denom) < 1e-24) continue;
                Vector2d diff = pa - pu;
                double param = (diff.x * d2.y - diff.y * d2.x) / denom;
                if (param * len <= delta || (1.0 - param) * len <= delta) continue;
                if (bestParam < 0 || Math.Abs(param - 0.5) < Math.Abs(bestParam - 0.5)) {
                    bestParam = param;
                    bestQ = (1.0 - param) * u + param * w;
                }
            }
            if (bestParam > 0) { hit = bestQ; return true; }
            return false;
        }
    }
}
