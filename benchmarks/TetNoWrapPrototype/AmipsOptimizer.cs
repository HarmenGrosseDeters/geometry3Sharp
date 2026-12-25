using System;
using System.Collections.Generic;
using g3;
using gs;

namespace TetNoWrapPrototype
{
    /// <summary>
    /// Stage 5 / Stage 6B local ambient tet mesh optimizer (fTetWild principle, strict double coordinates with
    /// ExactPredicates.Orient3d > 0 on EVERY ambient tet at every atomic move):
    ///   - Dual mode:
    ///       InsideOnly = false (Stage 5A/5B): optimizes ambient tets globally before winding extraction
    ///       InsideOnly = true  (Stage 6B):    optimizes ONLY mesh.IsInside == true tets (and exact boundary
    ///                                         facets IsInside[t] != IsInside[nb]) while keeping outside ambient
    ///                                         tets strictly Orient3d > 0 as an exact embeddedness cushion!
    ///   - Operations:
    ///       1. CollapseInteriorPass        (zero envelope queries, authoritative !IsVertexOnTrackedSurface)
    ///       2. CollapseCoplanarTrackedPass (zero envelope queries, 0.000% volume drift on flat planes & creases)
    ///       3. CollapseSurfaceEnvelopePass (worst-first curved boundary collapse with 3D+2D link, no-foldover,
    ///                                       and certified TriangleDeviationBounds envelope check)
    ///       4. SwapBadPass                 (worst-first 2-3 face swap, Klincsek DP ring removal m=3..7,
    ///                                       and coupled 3D boundary edge flip with consistent normal & envelope check)
    ///       5. SplitBadLongEdgesPass       (high-aspect thin-wall long-edge subdivision)
    ///       6. SmoothVerticesPass          (worst-first 3D interior + strict tangent/crease surface smooth)
    /// </summary>
    internal sealed class AmipsOptimizer
    {
        readonly AmbientTetMesh mesh;
        readonly DMeshAABBTree3 envTree;
        readonly TriangleDeviationBounds envBounds;
        readonly TriangleDeviationBounds.QueryCache envCache;
        readonly double envEps;

        /// <summary>
        /// When true (Stage 6B, after ClassifyAndMakeManifold + SyncTrackedMasksFromInside):
        ///   - Quality metrics (worst dihedral, bad count, AMIPS sum) evaluate ONLY IsInside == true tets.
        ///   - Outside ambient tets still require ExactPredicates.Orient3d > 0 (guaranteeing embeddedness & zero self-intersection!).
        ///   - All edits maintain mesh.IsInside and TrackedFaceMask atomically.
        /// </summary>
        public bool InsideOnly { get; set; }

        /// <summary>
        /// Minimum vertex ID eligible for collapse/smooth (set to background vertex count during Stage 4
        /// so original input surface vertices are NEVER collapsed before all triangles are inserted).
        /// </summary>
        public int MinCollapseVertexId { get; set; }

        public int CollapsesInterior { get; private set; }
        public int CollapsesCoplanar { get; private set; }
        public int CollapsesSurface { get; private set; }
        public int SwapsEdge { get; private set; }
        public int SwapsSurfaceEdge { get; private set; }
        public int SwapsFace { get; private set; }
        public int Splits { get; private set; }
        public int Smooths { get; private set; }

        const double InvSqrt3 = 0.57735026918962576451;
        const double InvSqrt6 = 0.40824829046386301637;
        static readonly double TanCap89 = TetMeshQuality.TanCapSq(89.0);

        public AmipsOptimizer(AmbientTetMesh mesh, DMesh3 mWork, double envEps)
        {
            this.mesh = mesh;
            this.envEps = envEps;
            this.envTree = new DMeshAABBTree3(mWork, true);
            this.envBounds = new TriangleDeviationBounds(mWork) { PatchBound = true };
            this.envBounds.PrepareFlatRegions(envEps);
            this.envCache = new TriangleDeviationBounds.QueryCache(envTree, envEps);
        }

        public static double TetMinDihedral(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (ExactPredicates.Orient3d(a, b, c, d) <= 0) return -1.0;
            return TetMeshQuality.MinDihedralPositive(a, b, c, d, 89.0, TanCap89, out _);
        }

        public static double TetAmips(Vector3d v0, Vector3d v1, Vector3d v2, Vector3d v3)
        {
            if (ExactPredicates.Orient3d(v0, v1, v2, v3) <= 0) return double.PositiveInfinity;
            Vector3d e1 = v1 - v0, e2 = v2 - v0, e3 = v3 - v0;
            Vector3d j0 = e1;
            Vector3d j1 = (2.0 * InvSqrt3) * e2 - InvSqrt3 * e1;
            Vector3d j2 = 1.2247448713915890491 * e3 - InvSqrt6 * (e1 + e2);
            double det = j0.Cross(j1).Dot(j2);
            if (!(det > 1e-30)) return 1e30;
            double frob2 = j0.LengthSquared + j1.LengthSquared + j2.LengthSquared;
            double denom = Math.Pow(det, 2.0 / 3.0);
            if (!(denom > 0)) return 1e30;
            double e = frob2 / denom;
            return double.IsFinite(e) ? e : 1e30;
        }

        bool is_active_tet(int tid) => !InsideOnly || mesh.IsInside[tid];

        bool face_within_envelope(Vector3d a, Vector3d b, Vector3d c)
        {
            return envBounds.IsWithin(envTree, a, b, c, envEps, 10, envCache);
        }

        // =========================================================================
        // 1. Interior vertex edge collapse (zero envelope queries, authoritative surface guard)
        // =========================================================================
        public int CollapseInteriorPass(double maxLen, double targetDeg = 10.0, int maxOps = 50000, Func<bool> cancelF = null)
        {
            double maxLen2 = maxLen * maxLen;
            int nVerts = mesh.Pos.Count;
            var candidates = new List<(double worst, int v)>(Math.Min(nVerts, 65536));

            for (int u = MinCollapseVertexId; u < nVerts; ++u) {
                if ((u & 1023) == 0 && cancelF != null && cancelF()) break;
                if (mesh.VertexBBoxMask[u] != 0) continue;
                List<int> vt = mesh.VTets[u];
                if (vt.Count == 0) continue;
                if (mesh.IsVertexOnTrackedSurface(u)) continue;

                double worst = 180.0;
                bool hasActive = false;
                bool hasShort = false;
                Vector3d pu = mesh.Pos[u];
                for (int i = 0; i < vt.Count; ++i) {
                    int tid = vt[i];
                    if (!mesh.Alive[tid] || !is_active_tet(tid)) continue;
                    hasActive = true;
                    Index4i t = mesh.Tets[tid];
                    double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                    if (d < worst) worst = d;
                    if (!hasShort) {
                        for (int j = 0; j < 4; ++j) {
                            int w = t[j];
                            if (w != u && (mesh.Pos[w] - pu).LengthSquared <= maxLen2) { hasShort = true; break; }
                        }
                    }
                }
                if (hasActive && (worst < targetDeg || hasShort))
                    candidates.Add((worst, u));
            }

            // Worst slivers FIRST so 0.01 deg slivers are always attacked before hitting maxOps!
            candidates.Sort((a, b) => a.worst != b.worst ? a.worst.CompareTo(b.worst) : a.v.CompareTo(b.v));

            int done = 0;
            var starU = new HashSet<int>();
            var nbrs = new List<int>(32);

            for (int ci = 0; ci < candidates.Count && done < maxOps; ++ci) {
                if ((ci & 255) == 0 && cancelF != null && cancelF()) break;
                int u = candidates[ci].v;
                if (mesh.VertexBBoxMask[u] != 0 || mesh.VTets[u].Count == 0 || mesh.IsVertexOnTrackedSurface(u)) continue;

                nbrs.Clear();
                starU.Clear();
                double worstBefore = 180.0;
                int badBefore = 0;
                double amipsBefore = 0;
                bool hasActive = false;

                List<int> vt = mesh.VTets[u];
                for (int i = 0; i < vt.Count; ++i) {
                    int tid = vt[i];
                    if (!mesh.Alive[tid]) continue;
                    starU.Add(tid);
                    Index4i t = mesh.Tets[tid];
                    if (is_active_tet(tid)) {
                        hasActive = true;
                        double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                        if (d < worstBefore) worstBefore = d;
                        if (d < targetDeg) badBefore++;
                        amipsBefore += Math.Min(1e6, TetAmips(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]));
                    }
                    for (int j = 0; j < 4; ++j) {
                        int w = t[j];
                        if (w != u && !nbrs.Contains(w)) nbrs.Add(w);
                    }
                }
                if (!hasActive || starU.Count == 0) continue;

                Vector3d pu = mesh.Pos[u];
                nbrs.Sort((a, b) => (mesh.Pos[a] - pu).LengthSquared.CompareTo((mesh.Pos[b] - pu).LengthSquared));

                bool isBad = worstBefore < targetDeg;
                for (int k = 0; k < nbrs.Count; ++k) {
                    int v = nbrs[k];
                    double d2 = (mesh.Pos[v] - pu).LengthSquared;
                    bool isShort = d2 <= maxLen2;
                    if (!isBad && !isShort) break;
                    if (try_collapse_directed(u, v, starU, worstBefore, badBefore, amipsBefore, targetDeg, isShort, isSurface: false, coplanarOnly: false)) {
                        done++;
                        CollapsesInterior++;
                        break;
                    }
                }
            }
            return done;
        }

        // =========================================================================
        // 2. Coplanar / Crease-Exact Tracked-Surface Collapse (ZERO volume drift, ZERO envelope queries!)
        // =========================================================================
        public int CollapseCoplanarTrackedPass(double maxSurfLen, double targetDeg = 10.0, int maxOps = 50000, Func<bool> cancelF = null)
        {
            return collapse_surface_pass_impl(maxSurfLen, targetDeg, maxOps, coplanarOnly: true, allowAllEnvelope: false, cancelF);
        }

        // =========================================================================
        // 3. Envelope-Checked Surface Collapse (Phase A: feature-preserving; Phase B: full fTetWild sliver killer!)
        // =========================================================================
        public int CollapseSurfaceEnvelopePass(double maxSurfLen, double targetDeg = 10.0, int maxOps = 40000, Func<bool> cancelF = null, bool allowAllEnvelope = false)
        {
            return collapse_surface_pass_impl(maxSurfLen, targetDeg, maxOps, coplanarOnly: false, allowAllEnvelope: allowAllEnvelope, cancelF);
        }

        int collapse_surface_pass_impl(double maxSurfLen, double targetDeg, int maxOps, bool coplanarOnly, bool allowAllEnvelope, Func<bool> cancelF)
        {
            double maxSurfLen2 = maxSurfLen * maxSurfLen;
            int nVerts = mesh.Pos.Count;
            var candidates = new List<(double worst, int v)>(Math.Min(nVerts, 65536));

            for (int u = MinCollapseVertexId; u < nVerts; ++u) {
                if ((u & 1023) == 0 && cancelF != null && cancelF()) break;
                if (mesh.VertexBBoxMask[u] != 0 || mesh.VertexOnOpenBoundary[u]) continue;
                List<int> vt = mesh.VTets[u];
                if (vt.Count == 0 || !mesh.IsVertexOnTrackedSurface(u)) continue;

                double worst = 180.0;
                bool hasActive = false;
                bool hasShort = false;
                Vector3d pu = mesh.Pos[u];
                for (int i = 0; i < vt.Count; ++i) {
                    int tid = vt[i];
                    if (!mesh.Alive[tid] || !is_active_tet(tid)) continue;
                    hasActive = true;
                    Index4i t = mesh.Tets[tid];
                    double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                    if (d < worst) worst = d;
                    if (!allowAllEnvelope && !hasShort) {
                        for (int j = 0; j < 4; ++j) {
                            int w = t[j];
                            if (w != u && (mesh.Pos[w] - pu).LengthSquared <= maxSurfLen2) { hasShort = true; break; }
                        }
                    }
                }
                // In allowAllEnvelope (Phase B), ONLY touch vertices genuinely incident to a bad < targetDeg tet!
                if (hasActive && (worst < targetDeg || (!allowAllEnvelope && hasShort)))
                    candidates.Add((worst, u));
            }

            candidates.Sort((a, b) => a.worst != b.worst ? a.worst.CompareTo(b.worst) : a.v.CompareTo(b.v));

            int done = 0;
            var starU = new HashSet<int>();
            var surfNbrs = new List<int>(16);
            var uSurfFaces = new List<(int a, int b)>(16);

            for (int ci = 0; ci < candidates.Count && done < maxOps; ++ci) {
                if ((ci & 255) == 0 && cancelF != null && cancelF()) break;
                int u = candidates[ci].v;
                if (mesh.VertexBBoxMask[u] != 0 || mesh.VertexOnOpenBoundary[u]) continue;
                List<int> vt = mesh.VTets[u];
                if (vt.Count == 0) continue;

                starU.Clear();
                surfNbrs.Clear();
                uSurfFaces.Clear();
                double worstBefore = 180.0;
                int badBefore = 0;
                double amipsBefore = 0;
                bool hasActive = false;

                for (int i = 0; i < vt.Count; ++i) {
                    int tid = vt[i];
                    if (!mesh.Alive[tid]) continue;
                    starU.Add(tid);
                    Index4i t = mesh.Tets[tid];
                    if (is_active_tet(tid)) {
                        hasActive = true;
                        double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                        if (d < worstBefore) worstBefore = d;
                        if (d < targetDeg) badBefore++;
                        amipsBefore += Math.Min(1e6, TetAmips(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]));
                    }
                    byte tm = mesh.TrackedFaceMask[tid];
                    if (tm == 0) continue;
                    for (int f = 0; f < 4; ++f) {
                        if (((tm >> f) & 1) == 0 || t[f] == u) continue;
                        Index3i fv = mesh.FaceOf(tid, f);
                        int a = fv.a == u ? fv.b : (fv.b == u ? fv.c : fv.a);
                        int b = fv.a == u ? fv.c : (fv.b == u ? fv.a : fv.b);
                        if (!surfNbrs.Contains(a)) surfNbrs.Add(a);
                        if (!surfNbrs.Contains(b)) surfNbrs.Add(b);
                        var ek = a < b ? (a, b) : (b, a);
                        if (!uSurfFaces.Contains(ek)) uSurfFaces.Add(ek);
                    }
                }
                if (!hasActive || starU.Count == 0 || surfNbrs.Count == 0 || uSurfFaces.Count == 0) continue;
                if (allowAllEnvelope && worstBefore >= targetDeg) continue;

                Vector3d pu = mesh.Pos[u];
                int normalRank = 1;
                Vector3d n0 = Vector3d.Zero, n1 = Vector3d.Zero;
                if (!allowAllEnvelope) {
                    double normDotTol = coplanarOnly ? 0.9995 : 0.866;
                    normalRank = count_distinct_normals(pu, uSurfFaces, normDotTol, out n0, out n1);
                    if (normalRank == 0 || normalRank >= 3) continue;
                }

                surfNbrs.Sort((a, b) => (mesh.Pos[a] - pu).LengthSquared.CompareTo((mesh.Pos[b] - pu).LengthSquared));
                bool isBad = worstBefore < targetDeg;

                for (int k = 0; k < surfNbrs.Count; ++k) {
                    int v = surfNbrs[k];
                    Vector3d edgeVec = mesh.Pos[v] - pu;
                    double d2 = edgeVec.LengthSquared;
                    bool isShort = d2 <= maxSurfLen2;
                    if (!isBad && !isShort) break;
                    double edgeLen = Math.Sqrt(d2);
                    if (!(edgeLen > 0)) continue;
                    Vector3d dir = edgeVec / edgeLen;

                    if (coplanarOnly) {
                        if (normalRank == 1) {
                            if (Math.Abs(dir.Dot(n0)) > 1e-4 || Math.Abs(edgeVec.Dot(n0)) > 1e-9) continue;
                        } else {
                            if (Math.Abs(dir.Dot(n0)) > 1e-4 || Math.Abs(dir.Dot(n1)) > 1e-4) continue;
                            if (Math.Abs(edgeVec.Dot(n0)) > 1e-9 || Math.Abs(edgeVec.Dot(n1)) > 1e-9) continue;
                        }
                    } else if (!allowAllEnvelope) {
                        if (normalRank == 2) {
                            if (Math.Abs(dir.Dot(n0)) > 5e-3 || Math.Abs(dir.Dot(n1)) > 5e-3) continue;
                        }
                    }

                    bool isTiny = edgeLen <= 2.0 * envEps;
                    if (try_collapse_directed(u, v, starU, worstBefore, badBefore, amipsBefore, targetDeg, isShort, isSurface: true, coplanarOnly: coplanarOnly, allowAllEnvelope: allowAllEnvelope, isTinyEdge: isTiny)) {
                        done++;
                        if (coplanarOnly) CollapsesCoplanar++; else CollapsesSurface++;
                        break;
                    }
                }
            }
            return done;
        }

        bool try_collapse_directed(
            int u, int v,
            HashSet<int> starU,
            double worstBefore, int badBefore, double amipsBefore,
            double targetDeg, bool isShortEdge,
            bool isSurface, bool coplanarOnly,
            bool allowAllEnvelope = false, bool isTinyEdge = false)
        {
            if ((mesh.VertexBBoxMask[u] & ~mesh.VertexBBoxMask[v]) != 0) return false;

            var newTets = new List<Index4i>(starU.Count);
            var newTracked = new List<byte>(starU.Count);
            var newInside = new List<bool>(starU.Count);
            var movedTrackedFaces = isSurface ? new List<(int x, int y)>(16) : null;

            double worstAfter = 180.0;
            int badAfter = 0;
            double amipsAfter = 0;
            int activeAfter = 0;
            int deletedActive = 0;

            foreach (int tid in starU) {
                Index4i t = mesh.Tets[tid];
                bool isIn = mesh.IsInside[tid];
                bool active = !InsideOnly || isIn;
                if (t.a == v || t.b == v || t.c == v || t.d == v) {
                    if (active) deletedActive++;
                    continue;
                }
                Index4i nt = new Index4i(
                    t.a == u ? v : t.a,
                    t.b == u ? v : t.b,
                    t.c == u ? v : t.c,
                    t.d == u ? v : t.d);

                // HARD EMBEDDEDNESS INVARIANT: EVERY surviving ambient tet (inside OR outside!) must have Orient3d > 0!
                if (ExactPredicates.Orient3d(mesh.Pos[nt.a], mesh.Pos[nt.b], mesh.Pos[nt.c], mesh.Pos[nt.d]) <= 0)
                    return false;

                if (active) {
                    activeAfter++;
                    double dih = TetMeshQuality.MinDihedralPositive(mesh.Pos[nt.a], mesh.Pos[nt.b], mesh.Pos[nt.c], mesh.Pos[nt.d], 89.0, TanCap89, out _);
                    if (dih <= 0) return false;
                    if (dih < worstAfter) worstAfter = dih;
                    if (dih < targetDeg) badAfter++;
                    amipsAfter += Math.Min(1e6, TetAmips(mesh.Pos[nt.a], mesh.Pos[nt.b], mesh.Pos[nt.c], mesh.Pos[nt.d]));
                }

                byte tm = mesh.TrackedFaceMask[tid];
                newTets.Add(nt);
                newTracked.Add(tm);
                newInside.Add(isIn);

                if (isSurface && tm != 0) {
                    for (int f = 0; f < 4; ++f) {
                        if (((tm >> f) & 1) == 0 || t[f] == u) continue;
                        Index3i fv = mesh.FaceOf(tid, f);
                        int a = fv.a == u ? fv.b : (fv.b == u ? fv.c : fv.a);
                        int b = fv.a == u ? fv.c : (fv.b == u ? fv.a : fv.b);
                        movedTrackedFaces.Add(a < b ? (a, b) : (b, a));
                    }
                }
            }
            if (newTets.Count == 0) return false;
            if (InsideOnly && activeAfter == 0) return false;

            // Cascading sliver-removal acceptance rule (unconditionally terminates because AliveTetCount strictly decreases!):
            bool accepted = false;
            if (worstBefore < targetDeg) {
                if (worstAfter > worstBefore + 1e-5) accepted = true;
                else if (worstAfter >= worstBefore - 1e-6 && (badAfter < badBefore || (deletedActive > 0 && amipsAfter < amipsBefore * 0.9999)))
                    accepted = true;
                else if (allowAllEnvelope && isTinyEdge && worstBefore < 5.0 && deletedActive > 0 && worstAfter >= worstBefore - 1e-6)
                    accepted = true;
            } else if (isShortEdge && worstAfter >= targetDeg) {
                accepted = true;
            }
            if (!accepted) return false;

            // 2. Exact 3D link condition: Lk(u) ∩ Lk(v) == Lk(u, v)
            if (!link_3d_ok(u, v, starU)) return false;

            // 3. Exact 2D tracked-surface link + envelope check (Orient3d > 0 on all ambient tets guarantees embeddedness!)
            if (isSurface) {
                if (!tracked_surface_link_ok(u, v, starU)) return false;
                Vector3d pu = mesh.Pos[u], pv = mesh.Pos[v];
                double minCos = coplanarOnly ? 0.985 : 0.866;
                var checkedEdges = new HashSet<(int, int)>();
                for (int i = 0; i < movedTrackedFaces.Count; ++i) {
                    var e = movedTrackedFaces[i];
                    if (!checkedEdges.Add(e)) continue;
                    Vector3d pa = mesh.Pos[e.x], pb = mesh.Pos[e.y];
                    Vector3d nNew = (pa - pv).Cross(pb - pv);
                    double lNew = nNew.Length;
                    if (!(lNew > 1e-22)) return false;
                    if (!allowAllEnvelope) {
                        Vector3d nOld = (pa - pu).Cross(pb - pu);
                        double lOld = nOld.Length;
                        if (lOld > 1e-20 && nOld.Dot(nNew) < minCos * lOld * lNew)
                            return false;
                    }
                    if (!coplanarOnly && !face_within_envelope(pv, pa, pb))
                        return false;
                }
            }

            // 4. Commit atomically via ReplaceRegion
            mesh.ReplaceRegion(starU, newTets, newTracked, newInside);
            return true;
        }

        bool link_3d_ok(int u, int v, HashSet<int> starU)
        {
            var lkU_verts = new HashSet<int>();
            var lkU_edges = new HashSet<(int, int)>();
            var lkU_tris = new HashSet<(int, int, int)>();
            var lkUV_verts = new HashSet<int>();
            var lkUV_edges = new HashSet<(int, int)>();

            foreach (int tid in starU) {
                Index4i t = mesh.Tets[tid];
                int x = -1, y = -1, z = -1;
                for (int i = 0; i < 4; ++i) {
                    int w = t[i];
                    if (w == u) continue;
                    if (x < 0) x = w; else if (y < 0) y = w; else z = w;
                }
                if (x == v || y == v || z == v) {
                    int a = x == v ? y : x;
                    int b = x == v ? z : (y == v ? z : y);
                    lkUV_verts.Add(a); lkUV_verts.Add(b);
                    lkUV_edges.Add(AmbientTetMesh.EdgeKey(a, b));
                } else {
                    lkU_verts.Add(x); lkU_verts.Add(y); lkU_verts.Add(z);
                    lkU_edges.Add(AmbientTetMesh.EdgeKey(x, y));
                    lkU_edges.Add(AmbientTetMesh.EdgeKey(y, z));
                    lkU_edges.Add(AmbientTetMesh.EdgeKey(z, x));
                    lkU_tris.Add(sorted_triple(x, y, z));
                }
            }

            List<int> vtV = mesh.VTets[v];
            for (int k = 0; k < vtV.Count; ++k) {
                int tid = vtV[k];
                if (!mesh.Alive[tid] || starU.Contains(tid)) continue;
                Index4i t = mesh.Tets[tid];
                int x = -1, y = -1, z = -1;
                for (int i = 0; i < 4; ++i) {
                    int w = t[i];
                    if (w == v) continue;
                    if (x < 0) x = w; else if (y < 0) y = w; else z = w;
                }
                if (lkU_tris.Contains(sorted_triple(x, y, z))) return false;
                if (lkU_verts.Contains(x) && !lkUV_verts.Contains(x)) return false;
                if (lkU_verts.Contains(y) && !lkUV_verts.Contains(y)) return false;
                if (lkU_verts.Contains(z) && !lkUV_verts.Contains(z)) return false;
                var exy = AmbientTetMesh.EdgeKey(x, y);
                if (lkU_edges.Contains(exy) && !lkUV_edges.Contains(exy)) return false;
                var eyz = AmbientTetMesh.EdgeKey(y, z);
                if (lkU_edges.Contains(eyz) && !lkUV_edges.Contains(eyz)) return false;
                var ezx = AmbientTetMesh.EdgeKey(z, x);
                if (lkU_edges.Contains(ezx) && !lkUV_edges.Contains(ezx)) return false;
            }
            return true;
        }

        bool tracked_surface_link_ok(int u, int v, HashSet<int> starU)
        {
            var uSurfNbr = new HashSet<int>();
            var uvSurfOpp = new HashSet<int>();
            var uTrackedEdgesOpp = new HashSet<(int, int)>();

            foreach (int tid in starU) {
                byte tm = mesh.TrackedFaceMask[tid];
                if (tm == 0) continue;
                Index4i t = mesh.Tets[tid];
                for (int f = 0; f < 4; ++f) {
                    if (((tm >> f) & 1) == 0 || t[f] == u) continue;
                    Index3i fv = mesh.FaceOf(tid, f);
                    int a = fv.a == u ? fv.b : (fv.b == u ? fv.c : fv.a);
                    int b = fv.a == u ? fv.c : (fv.b == u ? fv.a : fv.b);
                    if (a == v) uvSurfOpp.Add(b);
                    else if (b == v) uvSurfOpp.Add(a);
                    else {
                        uSurfNbr.Add(a); uSurfNbr.Add(b);
                        uTrackedEdgesOpp.Add(AmbientTetMesh.EdgeKey(a, b));
                    }
                }
            }
            if (uvSurfOpp.Count == 0) return false;
            if (InsideOnly && uvSurfOpp.Count != 2) return false; // must be a manifold closed-boundary edge!

            List<int> vtV = mesh.VTets[v];
            for (int k = 0; k < vtV.Count; ++k) {
                int tid = vtV[k];
                if (!mesh.Alive[tid]) continue;
                byte tm = mesh.TrackedFaceMask[tid];
                if (tm == 0) continue;
                Index4i t = mesh.Tets[tid];
                for (int f = 0; f < 4; ++f) {
                    if (((tm >> f) & 1) == 0 || t[f] == v) continue;
                    Index3i fv = mesh.FaceOf(tid, f);
                    int a = fv.a == v ? fv.b : (fv.b == v ? fv.c : fv.a);
                    int b = fv.a == v ? fv.c : (fv.b == v ? fv.a : fv.b);
                    if (a == u || b == u) continue;
                    if (uTrackedEdgesOpp.Contains(AmbientTetMesh.EdgeKey(a, b))) return false;
                    if (uSurfNbr.Contains(a) && !uvSurfOpp.Contains(a)) return false;
                    if (uSurfNbr.Contains(b) && !uvSurfOpp.Contains(b)) return false;
                }
            }
            return true;
        }

        static (int, int, int) sorted_triple(int a, int b, int c)
        {
            if (a > b) { int t = a; a = b; b = t; }
            if (b > c) { int t = b; b = c; c = t; }
            if (a > b) { int t = a; a = b; b = t; }
            return (a, b, c);
        }

        // =========================================================================
        // 4. Worst-First Swap Pass (2-3 face swap, Klincsek DP ring removal m=3..7, coupled boundary edge flip)
        // =========================================================================
        public int SwapBadPass(double targetDeg = 10.0, int maxOps = 50000, Func<bool> cancelF = null, bool allowEnvelopeFlips = false)
        {
            int nTets = mesh.Tets.Count;
            var badTets = new List<(double dih, int tid)>(Math.Min(nTets, 65536));

            for (int tid = 0; tid < nTets; ++tid) {
                if ((tid & 2047) == 0 && cancelF != null && cancelF()) break;
                if (!mesh.Alive[tid] || !is_active_tet(tid)) continue;
                Index4i t = mesh.Tets[tid];
                if (!InsideOnly && (mesh.VertexBBoxMask[t.a] != 0 || mesh.VertexBBoxMask[t.b] != 0 ||
                    mesh.VertexBBoxMask[t.c] != 0 || mesh.VertexBBoxMask[t.d] != 0))
                    continue;
                double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                if (d < targetDeg) badTets.Add((d, tid));
            }
            badTets.Sort((a, b) => a.dih != b.dih ? a.dih.CompareTo(b.dih) : a.tid.CompareTo(b.tid));

            int done = 0;
            var ringTets = new List<int>(16);
            var ringVerts = new List<int>(16);

            for (int bi = 0; bi < badTets.Count && done < maxOps; ++bi) {
                if ((bi & 255) == 0 && cancelF != null && cancelF()) break;
                int tid = badTets[bi].tid;
                if (!mesh.Alive[tid] || !is_active_tet(tid)) continue;
                Index4i t = mesh.Tets[tid];
                double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                if (d >= targetDeg) continue;

                // 1. Try 2-3 face swaps on non-tracked interior faces of tid
                bool improved = false;
                byte tm = mesh.TrackedFaceMask[tid];
                for (int f = 0; f < 4; ++f) {
                    if (((tm >> f) & 1) != 0) continue;
                    int nb = mesh.Neigh[tid][f];
                    if (nb < 0 || !mesh.Alive[nb] || mesh.IsInside[nb] != mesh.IsInside[tid]) continue;
                    if (try_face_23_swap(tid, f, nb)) {
                        done++; SwapsFace++; improved = true; break;
                    }
                }
                if (improved) continue;

                // 2. Try edge removal (interior ring DP or coupled tracked-surface flip) on edges of tid
                for (int e = 0; e < 6; ++e) {
                    int u = t[TetSubdivisionTable.EdgeVerts[e, 0]];
                    int v = t[TetSubdivisionTable.EdgeVerts[e, 1]];
                    if ((mesh.VertexBBoxMask[u] & mesh.VertexBBoxMask[v]) != 0) continue;
                    if (!build_closed_edge_ring(u, v, ringTets, ringVerts) || ringVerts.Count < 3 || ringVerts.Count > 7)
                        continue;

                    int trackedCount = 0;
                    int idxC = -1, idxD = -1;
                    for (int k = 0; k < ringTets.Count; ++k) {
                        int rt = ringTets[k];
                        byte rtm = mesh.TrackedFaceMask[rt];
                        if (rtm == 0) continue;
                        Index4i rv = mesh.Tets[rt];
                        int rNext = ringVerts[(k + 1) % ringVerts.Count];
                        for (int rf = 0; rf < 4; ++rf) {
                            if (((rtm >> rf) & 1) == 0) continue;
                            if (rv[rf] == rNext) {
                                trackedCount++;
                                if (idxC < 0) idxC = k; else idxD = k;
                            }
                        }
                    }

                    if (trackedCount == 0) {
                        if (try_ring_edge_removal(u, v, ringTets, ringVerts, -1, -1, false)) {
                            done++; SwapsEdge++; break;
                        }
                    } else if (trackedCount == 2 && !mesh.VertexOnOpenBoundary[u] && !mesh.VertexOnOpenBoundary[v]) {
                        if (try_ring_edge_removal(u, v, ringTets, ringVerts, idxC, idxD, allowEnvelopeFlips)) {
                            done++; SwapsSurfaceEdge++; break;
                        }
                    }
                }
            }
            return done;
        }

        bool try_face_23_swap(int t1, int f1, int t2)
        {
            Index4i tv1 = mesh.Tets[t1], tv2 = mesh.Tets[t2];
            int d = tv1[f1];
            Index3i face = mesh.FaceOf(t1, f1);
            int a = face.a, b = face.b, c = face.c;
            int e = -1;
            for (int i = 0; i < 4; ++i)
                if (tv2[i] != a && tv2[i] != b && tv2[i] != c) { e = tv2[i]; break; }
            if (e < 0 || e == d) return false;

            var chk = new List<int>(8);
            mesh.GetEdgeTets(d, e, chk);
            if (chk.Count > 0) return false;

            double oldMin = Math.Min(
                TetMinDihedral(mesh.Pos[tv1.a], mesh.Pos[tv1.b], mesh.Pos[tv1.c], mesh.Pos[tv1.d]),
                TetMinDihedral(mesh.Pos[tv2.a], mesh.Pos[tv2.b], mesh.Pos[tv2.c], mesh.Pos[tv2.d]));

            var n0 = new Index4i(d, e, b, a);
            var n1 = new Index4i(d, e, c, b);
            var n2 = new Index4i(d, e, a, c);
            double q0 = TetMinDihedral(mesh.Pos[n0.a], mesh.Pos[n0.b], mesh.Pos[n0.c], mesh.Pos[n0.d]);
            if (q0 <= oldMin + 1e-4) return false;
            double q1 = TetMinDihedral(mesh.Pos[n1.a], mesh.Pos[n1.b], mesh.Pos[n1.c], mesh.Pos[n1.d]);
            if (q1 <= oldMin + 1e-4) return false;
            double q2 = TetMinDihedral(mesh.Pos[n2.a], mesh.Pos[n2.b], mesh.Pos[n2.c], mesh.Pos[n2.d]);
            if (q2 <= oldMin + 1e-4) return false;

            bool isIn = mesh.IsInside[t1];
            var oldSet = new HashSet<int> { t1, t2 };
            var newList = new List<Index4i> { n0, n1, n2 };
            var newMasks = new List<byte> { 0, 0, 0 };
            var newInside = new List<bool> { isIn, isIn, isIn };
            mesh.ReplaceRegion(oldSet, newList, newMasks, newInside);
            return true;
        }

        bool build_closed_edge_ring(int u, int v, List<int> ringTets, List<int> ringVerts)
        {
            ringTets.Clear();
            ringVerts.Clear();
            var incident = new List<int>(16);
            mesh.GetEdgeTets(u, v, incident);
            if (incident.Count < 3 || incident.Count > 7) return false;

            int curTet = incident[0];
            Index4i t0 = mesh.Tets[curTet];
            int rA = -1, rB = -1;
            for (int i = 0; i < 4; ++i) {
                int w = t0[i];
                if (w != u && w != v) { if (rA < 0) rA = w; else rB = w; }
            }
            if (ExactPredicates.Orient3d(mesh.Pos[u], mesh.Pos[v], mesh.Pos[rA], mesh.Pos[rB]) < 0) {
                int tmp = rA; rA = rB; rB = tmp;
            }
            ringTets.Add(curTet);
            ringVerts.Add(rA);
            int curVert = rB;

            for (int step = 1; step < incident.Count; ++step) {
                int nextTet = -1, nextVert = -1;
                for (int k = 0; k < incident.Count; ++k) {
                    int cand = incident[k];
                    if (cand == curTet) continue;
                    Index4i ct = mesh.Tets[cand];
                    if (ct.a == curVert || ct.b == curVert || ct.c == curVert || ct.d == curVert) {
                        int other = -1;
                        for (int j = 0; j < 4; ++j) {
                            int w = ct[j];
                            if (w != u && w != v && w != curVert) { other = w; break; }
                        }
                        if (other >= 0 && !ringTets.Contains(cand)) {
                            nextTet = cand; nextVert = other; break;
                        }
                    }
                }
                if (nextTet < 0) return false;
                ringTets.Add(nextTet);
                ringVerts.Add(curVert);
                curTet = nextTet;
                curVert = nextVert;
            }
            return curVert == rA;
        }

        bool try_ring_edge_removal(int u, int v, List<int> ringTets, List<int> ringVerts, int forcedC, int forcedD, bool allowEnvelopeFlips)
        {
            int m = ringVerts.Count;
            double oldMin = 180.0;
            bool anyActive = false;
            foreach (int rt in ringTets) {
                if (!is_active_tet(rt)) continue;
                anyActive = true;
                Index4i tv = mesh.Tets[rt];
                double d = TetMinDihedral(mesh.Pos[tv.a], mesh.Pos[tv.b], mesh.Pos[tv.c], mesh.Pos[tv.d]);
                if (d < oldMin) oldMin = d;
            }
            if (!anyActive) return false;

            List<(int a, int b, int c, bool isIn)> polyTris;
            if (forcedC < 0) {
                bool isIn = mesh.IsInside[ringTets[0]];
                var raw = solve_polygon_dp(u, v, ringVerts, oldMin + 1e-4, requireQuality: !InsideOnly || isIn);
                if (raw == null) return false;
                polyTris = new List<(int, int, int, bool)>(raw.Count);
                foreach (var tri in raw) polyTris.Add((tri.a, tri.b, tri.c, isIn));
            } else {
                int vc = ringVerts[forcedC], vd = ringVerts[forcedD];
                if (vc == vd) return false;
                if ((forcedC + 1) % m == forcedD || (forcedD + 1) % m == forcedC) return false;

                Vector3d nC = (mesh.Pos[v] - mesh.Pos[u]).Cross(mesh.Pos[vc] - mesh.Pos[u]);
                Vector3d nD = (mesh.Pos[vd] - mesh.Pos[u]).Cross(mesh.Pos[v] - mesh.Pos[u]);
                double lC = nC.Length, lD = nD.Length;
                Vector3d nNewU = (mesh.Pos[vc] - mesh.Pos[u]).Cross(mesh.Pos[vd] - mesh.Pos[u]);
                Vector3d nNewV = (mesh.Pos[vd] - mesh.Pos[v]).Cross(mesh.Pos[vc] - mesh.Pos[v]);
                double lNU = nNewU.Length, lNV = nNewV.Length;
                if (!(lNU > 1e-22 && lNV > 1e-22)) return false;

                bool strictFlat = lC > 1e-18 && lD > 1e-18 &&
                    nC.Dot(nD) > 0.999999 * lC * lD && nNewU.Dot(nC) > 0.999999 * lNU * lC;
                if (!allowEnvelopeFlips) {
                    if (!(lC > 1e-18 && lD > 1e-18) || nC.Dot(nD) < 0.94 * lC * lD) return false;
                    if (nNewU.Dot(nC) < 0.866 * lNU * lC || nNewV.Dot(nC) < 0.866 * lNV * lC) return false;
                }

                var chk = new List<int>(8);
                mesh.GetEdgeTets(vc, vd, chk);
                if (chk.Count > 0) return false;

                if (!strictFlat) {
                    if (!face_within_envelope(mesh.Pos[vc], mesh.Pos[vd], mesh.Pos[u])) return false;
                    if (!face_within_envelope(mesh.Pos[vc], mesh.Pos[vd], mesh.Pos[v])) return false;
                }

                // Partition ring into half1 [forcedC..forcedD] and half2 [forcedD..forcedC], preserving each side's IsInside!
                var half1 = new List<int>();
                for (int k = forcedC; ; k = (k + 1) % m) { half1.Add(ringVerts[k]); if (k == forcedD) break; }
                var half2 = new List<int>();
                for (int k = forcedD; ; k = (k + 1) % m) { half2.Add(ringVerts[k]); if (k == forcedC) break; }

                bool in1 = mesh.IsInside[ringTets[forcedC]];
                bool in2 = mesh.IsInside[ringTets[forcedD]];

                // In InsideOnly mode, outside half only needs Orient3d > 0 (floor = 0), while inside half must beat oldMin!
                var t1 = solve_polygon_dp(u, v, half1, (!InsideOnly || in1) ? (oldMin + 1e-4) : 0.0, requireQuality: !InsideOnly || in1);
                if (t1 == null) return false;
                var t2 = solve_polygon_dp(u, v, half2, (!InsideOnly || in2) ? (oldMin + 1e-4) : 0.0, requireQuality: !InsideOnly || in2);
                if (t2 == null) return false;

                polyTris = new List<(int, int, int, bool)>(t1.Count + t2.Count);
                foreach (var tri in t1) polyTris.Add((tri.a, tri.b, tri.c, in1));
                foreach (var tri in t2) polyTris.Add((tri.a, tri.b, tri.c, in2));
            }

            // Verify no newly introduced interior diagonal already exists in the mesh
            var ringEdgeCheck = new List<int>(8);
            foreach (var (a, b, c, _) in polyTris) {
                var edges = new[] { (a, b), (b, c), (c, a) };
                foreach (var (ea, eb) in edges) {
                    int ia = ringVerts.IndexOf(ea), ib = ringVerts.IndexOf(eb);
                    if ((ia + 1) % m == ib || (ib + 1) % m == ia) continue;
                    mesh.GetEdgeTets(ea, eb, ringEdgeCheck);
                    if (ringEdgeCheck.Count > 0) return false;
                }
            }

            var newTets = new List<Index4i>(polyTris.Count * 2);
            var newMasks = new List<byte>(polyTris.Count * 2);
            var newInside = new List<bool>(polyTris.Count * 2);
            int fvc = forcedC >= 0 ? ringVerts[forcedC] : -1;
            int fvd = forcedD >= 0 ? ringVerts[forcedD] : -1;

            foreach (var (a, b, c, isIn) in polyTris) {
                var tv = new Index4i(a, b, c, v);
                var tu = new Index4i(a, c, b, u);
                if (ExactPredicates.Orient3d(mesh.Pos[tv.a], mesh.Pos[tv.b], mesh.Pos[tv.c], mesh.Pos[tv.d]) <= 0)
                    tv = new Index4i(a, c, b, v);
                if (ExactPredicates.Orient3d(mesh.Pos[tu.a], mesh.Pos[tu.b], mesh.Pos[tu.c], mesh.Pos[tu.d]) <= 0)
                    tu = new Index4i(a, b, c, u);
                if (ExactPredicates.Orient3d(mesh.Pos[tv.a], mesh.Pos[tv.b], mesh.Pos[tv.c], mesh.Pos[tv.d]) <= 0) return false;
                if (ExactPredicates.Orient3d(mesh.Pos[tu.a], mesh.Pos[tu.b], mesh.Pos[tu.c], mesh.Pos[tu.d]) <= 0) return false;

                byte mv = 0, mu = 0;
                if (fvc >= 0) {
                    mv = face_bit_for(tv, fvc, fvd, v);
                    mu = face_bit_for(tu, fvc, fvd, u);
                }
                newTets.Add(tv); newMasks.Add(mv); newInside.Add(isIn);
                newTets.Add(tu); newMasks.Add(mu); newInside.Add(isIn);
            }

            mesh.ReplaceRegion(new HashSet<int>(ringTets), newTets, newMasks, newInside);
            return true;
        }

        static byte face_bit_for(Index4i t, int x, int y, int z)
        {
            for (int f = 0; f < 4; ++f) {
                int w = t[f];
                if (w != x && w != y && w != z) {
                    int hit = 0;
                    for (int j = 0; j < 4; ++j) {
                        if (j == f) continue;
                        if (t[j] == x || t[j] == y || t[j] == z) hit++;
                    }
                    if (hit == 3) return (byte)(1 << f);
                }
            }
            return 0;
        }

        List<(int a, int b, int c)> solve_polygon_dp(int u, int v, List<int> verts, double floorDeg, bool requireQuality)
        {
            int n = verts.Count;
            if (n < 3) return null;
            var best = new double[n, n];
            var split = new int[n, n];
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) best[i, j] = -1;
            for (int i = 0; i + 1 < n; ++i) best[i, i + 1] = 180.0;

            for (int len = 2; len < n; ++len) {
                for (int i = 0; i + len < n; ++i) {
                    int j = i + len;
                    double bestQ = -1;
                    int bestK = -1;
                    for (int k = i + 1; k < j; ++k) {
                        double left = best[i, k], right = best[k, j];
                        if (left <= floorDeg || right <= floorDeg) continue;
                        int a = verts[i], b = verts[k], c = verts[j];
                        double qv, qu;
                        if (requireQuality) {
                            qv = TetMinDihedral(mesh.Pos[a], mesh.Pos[b], mesh.Pos[c], mesh.Pos[v]);
                            if (qv <= floorDeg) continue;
                            qu = TetMinDihedral(mesh.Pos[a], mesh.Pos[c], mesh.Pos[b], mesh.Pos[u]);
                            if (qu <= floorDeg) continue;
                        } else {
                            if (ExactPredicates.Orient3d(mesh.Pos[a], mesh.Pos[b], mesh.Pos[c], mesh.Pos[v]) <= 0) continue;
                            if (ExactPredicates.Orient3d(mesh.Pos[a], mesh.Pos[c], mesh.Pos[b], mesh.Pos[u]) <= 0) continue;
                            qv = TetMeshQuality.MinDihedralPositive(mesh.Pos[a], mesh.Pos[b], mesh.Pos[c], mesh.Pos[v], 89.0, TanCap89, out _);
                            qu = TetMeshQuality.MinDihedralPositive(mesh.Pos[a], mesh.Pos[c], mesh.Pos[b], mesh.Pos[u], 89.0, TanCap89, out _);
                        }
                        double q = Math.Min(Math.Min(left, right), Math.Min(qv, qu));
                        if (q > bestQ) { bestQ = q; bestK = k; }
                    }
                    best[i, j] = bestQ;
                    split[i, j] = bestK;
                }
            }
            if (best[0, n - 1] <= floorDeg) return null;
            var res = new List<(int, int, int)>(n - 2);
            void Reconstruct(int i, int j)
            {
                if (j <= i + 1) return;
                int k = split[i, j];
                res.Add((verts[i], verts[k], verts[j]));
                Reconstruct(i, k);
                Reconstruct(k, j);
            }
            Reconstruct(0, n - 1);
            return res;
        }

        // =========================================================================
        // 5. High-Aspect Thin-Wall Long-Edge Split (targets thin plates like 1x1x0.003 & 1472695!)
        // =========================================================================
        public int SplitBadLongEdgesPass(double splitLen, double targetDeg = 10.0, int maxSplits = 4000, int maxTets = 200_000, Func<bool> cancelF = null)
        {
            double splitLen2 = splitLen * splitLen;
            var candEdges = new List<(double len2, int u, int v)>();
            var seenEdges = new HashSet<(int, int)>();

            int nTets = mesh.Tets.Count;
            for (int tid = 0; tid < nTets; ++tid) {
                if (!mesh.Alive[tid] || !is_active_tet(tid)) continue;
                Index4i t = mesh.Tets[tid];
                if (!InsideOnly && !mesh.VertexOnSurface[t.a] && !mesh.VertexOnSurface[t.b] && !mesh.VertexOnSurface[t.c] && !mesh.VertexOnSurface[t.d])
                    continue;
                if (mesh.VertexBBoxMask[t.a] != 0 || mesh.VertexBBoxMask[t.b] != 0 || mesh.VertexBBoxMask[t.c] != 0 || mesh.VertexBBoxMask[t.d] != 0)
                    continue;
                Vector3d p0 = mesh.Pos[t.a], p1 = mesh.Pos[t.b], p2 = mesh.Pos[t.c], p3 = mesh.Pos[t.d];
                double dih = TetMinDihedral(p0, p1, p2, p3);
                if (dih >= targetDeg) continue;

                // Only split edges that are genuinely much longer than the tet's shortest altitude (high aspect ratio!)
                double vol6 = Math.Abs((p1 - p0).Cross(p2 - p0).Dot(p3 - p0));
                double maxFaceArea2 = Math.Max(
                    Math.Max((p1 - p0).Cross(p2 - p0).Length, (p1 - p0).Cross(p3 - p0).Length),
                    Math.Max((p2 - p0).Cross(p3 - p0).Length, (p2 - p1).Cross(p3 - p1).Length));
                double minAlt = maxFaceArea2 > 1e-24 ? vol6 / maxFaceArea2 : 0;
                double minSplitForTet2 = Math.Max(splitLen2, (4.5 * minAlt) * (4.5 * minAlt));

                for (int e = 0; e < 6; ++e) {
                    int u = t[TetSubdivisionTable.EdgeVerts[e, 0]];
                    int v = t[TetSubdivisionTable.EdgeVerts[e, 1]];
                    double l2 = (mesh.Pos[v] - mesh.Pos[u]).LengthSquared;
                    if (l2 > minSplitForTet2) {
                        var ek = AmbientTetMesh.EdgeKey(u, v);
                        if (seenEdges.Add(ek)) candEdges.Add((l2, ek.Item1, ek.Item2));
                    }
                }
            }

            candEdges.Sort((a, b) => b.len2.CompareTo(a.len2));
            int done = 0;
            var edgeTets = new List<int>(32);

            for (int i = 0; i < candEdges.Count && done < maxSplits && mesh.AliveTetCount < maxTets; ++i) {
                if ((i & 63) == 0 && cancelF != null && cancelF()) break;
                int u = candEdges[i].u, v = candEdges[i].v;
                mesh.GetEdgeTets(u, v, edgeTets);
                if (edgeTets.Count == 0) continue;

                Vector3d mid = 0.5 * (mesh.Pos[u] + mesh.Pos[v]);
                bool ok = true;
                var newTets = new List<Index4i>(edgeTets.Count * 2);
                var newMasks = new List<byte>(edgeTets.Count * 2);
                var newInside = new List<bool>(edgeTets.Count * 2);
                bool midOnSurface = false;
                int newVid = mesh.Pos.Count;

                for (int k = 0; k < edgeTets.Count; ++k) {
                    int tid = edgeTets[k];
                    Index4i tv = mesh.Tets[tid];
                    byte oldMask = mesh.TrackedFaceMask[tid];
                    bool isIn = mesh.IsInside[tid];

                    Index4i tA = new Index4i(tv.a == v ? newVid : tv.a, tv.b == v ? newVid : tv.b, tv.c == v ? newVid : tv.c, tv.d == v ? newVid : tv.d);
                    Index4i tB = new Index4i(tv.a == u ? newVid : tv.a, tv.b == u ? newVid : tv.b, tv.c == u ? newVid : tv.c, tv.d == u ? newVid : tv.d);

                    Vector3d Pos(int w) => w == newVid ? mid : mesh.Pos[w];
                    if (ExactPredicates.Orient3d(Pos(tA.a), Pos(tA.b), Pos(tA.c), Pos(tA.d)) <= 0 ||
                        ExactPredicates.Orient3d(Pos(tB.a), Pos(tB.b), Pos(tB.c), Pos(tB.d)) <= 0) {
                        ok = false; break;
                    }

                    byte mA = 0, mB = 0;
                    for (int f = 0; f < 4; ++f) {
                        if (((oldMask >> f) & 1) == 0) continue;
                        if (tv[f] == u) { mB |= (byte)(1 << f); }
                        else if (tv[f] == v) { mA |= (byte)(1 << f); }
                        else { mA |= (byte)(1 << f); mB |= (byte)(1 << f); midOnSurface = true; }
                    }
                    newTets.Add(tA); newMasks.Add(mA); newInside.Add(isIn);
                    newTets.Add(tB); newMasks.Add(mB); newInside.Add(isIn);
                }
                if (!ok) continue;

                byte bmask = (byte)(mesh.VertexBBoxMask[u] & mesh.VertexBBoxMask[v]);
                int nv = mesh.AddVertex(mid, bmask, Math.Max(mesh.VertexEpsBucket[u], mesh.VertexEpsBucket[v]),
                    0.5 * (mesh.VertexTargetLen[u] + mesh.VertexTargetLen[v]));
                mesh.VertexOnSurface[nv] = midOnSurface;
                mesh.VertexOnOpenBoundary[nv] = mesh.VertexOnOpenBoundary[u] && mesh.VertexOnOpenBoundary[v];
                mesh.ReplaceRegion(new HashSet<int>(edgeTets), newTets, newMasks, newInside);
                done++;
                Splits++;
            }
            return done;
        }

        // =========================================================================
        // 6. Worst-First Vertex Smoothing (strict flat/crease + envelope-certified curved & Shewchuk altitude ascent!)
        // =========================================================================
        public int SmoothVerticesPass(double targetDeg = 10.0, int maxSmooths = 50000, Func<bool> cancelF = null, bool interiorOnly = false, bool allowFreeEnvelope3D = false)
        {
            int nVerts = mesh.Pos.Count;
            var candidates = new List<(double worst, int v)>(Math.Min(nVerts, 65536));

            for (int v = MinCollapseVertexId; v < nVerts; ++v) {
                if ((v & 1023) == 0 && cancelF != null && cancelF()) break;
                if (mesh.VertexBBoxMask[v] != 0 || mesh.VertexOnOpenBoundary[v]) continue;
                List<int> star = mesh.VTets[v];
                if (star.Count == 0) continue;
                if (interiorOnly && mesh.IsVertexOnTrackedSurface(v)) continue;
                double worst = 180.0;
                bool hasActive = false;
                for (int i = 0; i < star.Count; ++i) {
                    int tid = star[i];
                    if (!mesh.Alive[tid] || !is_active_tet(tid)) continue;
                    hasActive = true;
                    Index4i t = mesh.Tets[tid];
                    double d = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                    if (d < worst) worst = d;
                }
                if (hasActive && worst < targetDeg)
                    candidates.Add((worst, v));
            }
            candidates.Sort((a, b) => a.worst != b.worst ? a.worst.CompareTo(b.worst) : a.v.CompareTo(b.v));

            int done = 0;
            var nbrs = new List<int>(32);
            var surfFaces = new List<(int a, int b)>(16);

            for (int ci = 0; ci < candidates.Count && done < maxSmooths; ++ci) {
                if ((ci & 255) == 0 && cancelF != null && cancelF()) break;
                int v = candidates[ci].v;
                List<int> star = mesh.VTets[v];
                if (star.Count == 0) continue;

                bool isSurf = mesh.IsVertexOnTrackedSurface(v);
                if (interiorOnly && isSurf) continue;
                double worstBefore = 180.0;
                int worstTid = -1;
                double sumAmipsBefore = 0;
                nbrs.Clear();
                surfFaces.Clear();
                Vector3d centroid = Vector3d.Zero;
                bool hasActive = false;

                for (int i = 0; i < star.Count; ++i) {
                    int tid = star[i];
                    if (!mesh.Alive[tid]) continue;
                    Index4i t = mesh.Tets[tid];
                    if (is_active_tet(tid)) {
                        hasActive = true;
                        double dih = TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]);
                        if (dih < worstBefore) { worstBefore = dih; worstTid = tid; }
                        sumAmipsBefore += Math.Min(1e6, TetAmips(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]));
                        for (int j = 0; j < 4; ++j) {
                            int w = t[j];
                            if (w != v && !nbrs.Contains(w)) { nbrs.Add(w); centroid += mesh.Pos[w]; }
                        }
                    }
                    if (isSurf) {
                        byte tm = mesh.TrackedFaceMask[tid];
                        for (int f = 0; f < 4; ++f) {
                            if (((tm >> f) & 1) == 0 || t[f] == v) continue;
                            Index3i fv = mesh.FaceOf(tid, f);
                            int a = fv.a == v ? fv.b : (fv.b == v ? fv.c : fv.a);
                            int b = fv.a == v ? fv.c : (fv.b == v ? fv.a : fv.b);
                            var ek = a < b ? (a, b) : (b, a);
                            if (!surfFaces.Contains(ek)) surfFaces.Add(ek);
                        }
                    }
                }
                if (!hasActive || worstBefore >= targetDeg || nbrs.Count == 0) continue;
                centroid /= nbrs.Count;

                Vector3d p0 = mesh.Pos[v];
                Vector3d delta = centroid - p0;

                // Compute Shewchuk altitude-ascent direction (away from opposite face of worst sliver tet!)
                Vector3d altDir = Vector3d.Zero;
                if (worstTid >= 0) {
                    Index4i wt = mesh.Tets[worstTid];
                    int lf = wt.a == v ? 0 : (wt.b == v ? 1 : (wt.c == v ? 2 : 3));
                    Index3i opp = mesh.FaceOf(worstTid, lf);
                    Vector3d pa = mesh.Pos[opp.a], pb = mesh.Pos[opp.b], pc = mesh.Pos[opp.c];
                    Vector3d fn = (pb - pa).Cross(pc - pa);
                    double fl = fn.Length;
                    if (fl > 1e-20) {
                        fn /= fl;
                        if ((p0 - pa).Dot(fn) < 0) fn = -fn;
                        double scale = Math.Min(isSurf ? 0.8 * envEps : 0.35 * Math.Sqrt(fl), 0.35 * Math.Sqrt(fl));
                        altDir = scale * fn;
                    }
                }

                if (isSurf && surfFaces.Count > 0) {
                    Vector3d dirTan = project_to_surface_tangent(p0, delta, surfFaces, !allowFreeEnvelope3D, out bool strictFlat);
                    if (dirTan.LengthSquared > 1e-24 && try_smooth_dir(v, p0, dirTan, star, surfFaces, true, strictFlat, allowFreeEnvelope3D, worstBefore, sumAmipsBefore)) {
                        done++; Smooths++;
                    } else if (allowFreeEnvelope3D && delta.LengthSquared > 1e-24 &&
                               try_smooth_dir(v, p0, delta, star, surfFaces, true, false, true, worstBefore, sumAmipsBefore)) {
                        done++; Smooths++;
                    } else if (allowFreeEnvelope3D && altDir.LengthSquared > 1e-24 &&
                               try_smooth_dir(v, p0, altDir, star, surfFaces, true, false, true, worstBefore, sumAmipsBefore)) {
                        done++; Smooths++;
                    }
                } else if (!isSurf) {
                    if (delta.LengthSquared > 1e-24 && try_smooth_dir(v, p0, delta, star, surfFaces, false, false, false, worstBefore, sumAmipsBefore)) {
                        done++; Smooths++;
                    } else if (altDir.LengthSquared > 1e-24 && try_smooth_dir(v, p0, altDir, star, surfFaces, false, false, false, worstBefore, sumAmipsBefore)) {
                        done++; Smooths++;
                    }
                }
            }
            return done;
        }

        int count_distinct_normals(Vector3d p0, List<(int a, int b)> surfFaces, double dotTol, out Vector3d n0, out Vector3d n1)
        {
            n0 = Vector3d.Zero; n1 = Vector3d.Zero;
            var normals = new List<Vector3d>(4);
            for (int i = 0; i < surfFaces.Count; ++i) {
                Vector3d n = (mesh.Pos[surfFaces[i].a] - p0).Cross(mesh.Pos[surfFaces[i].b] - p0);
                double l = n.Length;
                if (!(l > 1e-18)) continue;
                n /= l;
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j)
                    if (Math.Abs(normals[j].Dot(n)) > dotTol) { dup = true; break; }
                if (!dup) {
                    normals.Add(n);
                    if (normals.Count >= 3) break;
                }
            }
            if (normals.Count >= 1) n0 = normals[0];
            if (normals.Count >= 2) n1 = normals[1];
            return normals.Count;
        }

        Vector3d project_to_surface_tangent(Vector3d p0, Vector3d delta, List<(int a, int b)> surfFaces, bool strictFlatOnly, out bool strictFlat)
        {
            strictFlat = false;
            int rankStrict = count_distinct_normals(p0, surfFaces, 0.9995, out Vector3d n0, out Vector3d n1);
            if (rankStrict == 0) return Vector3d.Zero;
            if (rankStrict == 1) {
                strictFlat = true;
                return delta - delta.Dot(n0) * n0;
            }
            if (rankStrict == 2) {
                Vector3d line = n0.Cross(n1);
                double ll = line.LengthSquared;
                if (ll > 1e-12) {
                    strictFlat = true;
                    return (delta.Dot(line) / ll) * line;
                }
            }
            if (strictFlatOnly) return Vector3d.Zero;

            int rankSmooth = count_distinct_normals(p0, surfFaces, 0.866, out Vector3d s0, out Vector3d s1);
            if (rankSmooth == 1) return delta - delta.Dot(s0) * s0;
            if (rankSmooth == 2) {
                Vector3d line = s0.Cross(s1);
                double ll = line.LengthSquared;
                if (ll > 1e-12) return (delta.Dot(line) / ll) * line;
            }
            return Vector3d.Zero;
        }

        bool try_smooth_dir(
            int v, Vector3d p0, Vector3d dir,
            List<int> star, List<(int a, int b)> surfFaces,
            bool isSurf, bool strictFlat, bool freeEnvelope,
            double worstBefore, double sumAmipsBefore)
        {
            double step = 0.5;
            for (int k = 0; k < 6; ++k, step *= 0.5) {
                Vector3d cand = p0 + step * dir;
                mesh.Pos[v] = cand;
                double worstAfter = 180.0;
                double sumAfter = 0;
                bool ok = true;
                for (int i = 0; i < star.Count; ++i) {
                    int tid = star[i];
                    if (!mesh.Alive[tid]) continue;
                    Index4i t = mesh.Tets[tid];
                    if (ExactPredicates.Orient3d(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]) <= 0) {
                        ok = false; break;
                    }
                    if (is_active_tet(tid)) {
                        double dih = TetMeshQuality.MinDihedralPositive(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d], 89.0, TanCap89, out _);
                        if (dih <= 0) { ok = false; break; }
                        if (dih < worstAfter) worstAfter = dih;
                        sumAfter += Math.Min(1e6, TetAmips(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]));
                    }
                }
                if (ok && (worstAfter > worstBefore + 1e-4 || (worstAfter >= worstBefore - 1e-6 && sumAfter < sumAmipsBefore * 0.999))) {
                    if (isSurf) {
                        for (int i = 0; i < surfFaces.Count; ++i) {
                            Vector3d pa = mesh.Pos[surfFaces[i].a], pb = mesh.Pos[surfFaces[i].b];
                            Vector3d nNew = (pa - cand).Cross(pb - cand);
                            double lNew = nNew.Length;
                            if (!(lNew > 1e-22)) { ok = false; break; }
                            if (!freeEnvelope) {
                                Vector3d nOld = (pa - p0).Cross(pb - p0);
                                double lOld = nOld.Length;
                                if (lOld > 1e-20 && nOld.Dot(nNew) < 0.95 * lOld * lNew) {
                                    ok = false; break;
                                }
                            }
                            if (!strictFlat && !face_within_envelope(cand, pa, pb)) {
                                ok = false; break;
                            }
                        }
                    }
                    if (ok) return true;
                }
                mesh.Pos[v] = p0;
            }
            return false;
        }
    }
}
