using System;
using System.Collections.Generic;
using g3;

namespace TetNoWrapPrototype
{
    /// <summary>
    /// Mutable 3D ambient tetrahedral mesh covering the padded bounding box.
    /// Hard invariant: every alive tet (a,b,c,d) satisfies ExactPredicates.Orient3d(pos[a],pos[b],pos[c],pos[d]) > 0,
    /// and face neighbors Neigh[4*t + f] are mutually consistent across every interior facet.
    /// </summary>
    internal sealed class AmbientTetMesh
    {
        public readonly List<Vector3d> Pos = new List<Vector3d>();
        public readonly List<Index4i> Tets = new List<Index4i>();
        public readonly List<bool> Alive = new List<bool>();
        // Neigh[t][f] = neighbor tet opposite local vertex f, or -1 on the outer box boundary
        public readonly List<Index4i> Neigh = new List<Index4i>();
        // TrackedFaceMask[t]: bit f = 1 iff face opposite local vertex f is a tracked input surface face
        public readonly List<byte> TrackedFaceMask = new List<byte>();
        // Optional per-tet inside/outside classification (set after Stage 6A winding + manifold extraction)
        public readonly List<bool> IsInside = new List<bool>();
        public readonly List<List<int>> VTets = new List<List<int>>();

        // Per-vertex metadata (used in Step 3 & Step 4)
        public readonly List<byte> VertexBBoxMask = new List<byte>();   // 6-bit mask: xmin=1,xmax=2,ymin=4,ymax=8,zmin=16,zmax=32
        public readonly List<byte> VertexEpsBucket = new List<byte>();  // power-of-2 bucket index (0 = eps_global)
        public readonly List<double> VertexTargetLen = new List<double>();
        public readonly List<bool> VertexOnSurface = new List<bool>();
        public readonly List<bool> VertexOnOpenBoundary = new List<bool>();

        public AxisAlignedBox3d Box;
        public int AliveTetCount { get; private set; }
        public int AliveVertexCount { get; private set; }

        public int AddVertex(Vector3d p, byte bboxMask = 0, byte epsBucket = 0, double targetLen = 0.05)
        {
            int id = Pos.Count;
            Pos.Add(p);
            VTets.Add(new List<int>(16));
            VertexBBoxMask.Add(bboxMask);
            VertexEpsBucket.Add(epsBucket);
            VertexTargetLen.Add(targetLen);
            VertexOnSurface.Add(false);
            VertexOnOpenBoundary.Add(false);
            AliveVertexCount++;
            return id;
        }

        public byte ComputeBBoxMask(Vector3d p, double tol = 1e-12)
        {
            byte m = 0;
            if (Math.Abs(p.x - Box.Min.x) <= tol) m |= 1;
            if (Math.Abs(p.x - Box.Max.x) <= tol) m |= 2;
            if (Math.Abs(p.y - Box.Min.y) <= tol) m |= 4;
            if (Math.Abs(p.y - Box.Max.y) <= tol) m |= 8;
            if (Math.Abs(p.z - Box.Min.z) <= tol) m |= 16;
            if (Math.Abs(p.z - Box.Max.z) <= tol) m |= 32;
            return m;
        }

        public static AmbientTetMesh FromDelaunay3(Delaunay3 dt, AxisAlignedBox3d box, double defaultTargetLen)
        {
            var mesh = new AmbientTetMesh { Box = box };
            for (int v = 0; v < dt.VertexCount; ++v) {
                Vector3d p = dt.GetVertex(v);
                mesh.AddVertex(p, mesh.ComputeBBoxMask(p), 0, defaultTargetLen);
            }

            var cellToTet = new Dictionary<int, int>();
            foreach (int c in dt.CellIndices()) {
                Index4i tv = dt.GetCell(c);
                int tid = mesh.Tets.Count;
                cellToTet[c] = tid;
                mesh.Tets.Add(tv);
                mesh.Alive.Add(true);
                mesh.Neigh.Add(new Index4i(-1, -1, -1, -1));
                mesh.TrackedFaceMask.Add(0);
                mesh.IsInside.Add(false);
                mesh.AliveTetCount++;
                mesh.VTets[tv.a].Add(tid);
                mesh.VTets[tv.b].Add(tid);
                mesh.VTets[tv.c].Add(tid);
                mesh.VTets[tv.d].Add(tid);
            }

            foreach (var kv in cellToTet) {
                int c = kv.Key, tid = kv.Value;
                var n = new Index4i(-1, -1, -1, -1);
                for (int f = 0; f < 4; ++f) {
                    int nb = dt.Neighbour(c, f);
                    n[f] = nb >= 0 && cellToTet.TryGetValue(nb, out int ntid) ? ntid : -1;
                }
                mesh.Neigh[tid] = n;
            }
            return mesh;
        }

        public static (int, int, int) CanonFace(int a, int b, int c)
        {
            if (a <= b && a <= c) return (a, b, c);
            if (b <= a && b <= c) return (b, c, a);
            return (c, a, b);
        }

        public static (int, int) EdgeKey(int a, int b) => a < b ? (a, b) : (b, a);

        public Index3i FaceOf(int tid, int f)
        {
            Index4i t = Tets[tid];
            return new Index3i(t[Delaunay3.FacetIndices[f, 0]], t[Delaunay3.FacetIndices[f, 1]], t[Delaunay3.FacetIndices[f, 2]]);
        }

        /// <summary>
        /// Point location by exact visibility walk across face neighbors starting from hint.
        /// Returns an alive tet containing (or touching) p, or -1 if p is outside the box.
        /// </summary>
        public int Locate(Vector3d p, int hint = -1)
        {
            int cur = (hint >= 0 && hint < Tets.Count && Alive[hint]) ? hint : find_any_alive();
            if (cur < 0) return -1;
            int maxSteps = Math.Min(Tets.Count + 16, 10000);
            var visited = new HashSet<int>();
            for (int step = 0; step < maxSteps; ++step) {
                Index4i t = Tets[cur];
                int next = -1;
                for (int f = 0; f < 4; ++f) {
                    Vector3d a = Pos[t[Delaunay3.FacetIndices[f, 0]]];
                    Vector3d b = Pos[t[Delaunay3.FacetIndices[f, 1]]];
                    Vector3d c = Pos[t[Delaunay3.FacetIndices[f, 2]]];
                    if (ExactPredicates.Orient3d(a, b, c, p) > 0) {
                        int nb = Neigh[cur][f];
                        if (nb >= 0 && Alive[nb] && !visited.Contains(nb)) { next = nb; break; }
                        if (nb < 0) return -1;
                    }
                }
                if (next < 0) {
                    // Verify truly inside/on cur (could be stuck on a visited cycle in non-Delaunay mesh)
                    bool inside = true;
                    for (int f = 0; f < 4; ++f) {
                        Vector3d a = Pos[t[Delaunay3.FacetIndices[f, 0]]];
                        Vector3d b = Pos[t[Delaunay3.FacetIndices[f, 1]]];
                        Vector3d c = Pos[t[Delaunay3.FacetIndices[f, 2]]];
                        if (ExactPredicates.Orient3d(a, b, c, p) > 0) { inside = false; break; }
                    }
                    if (inside) return cur;
                    break;
                }
                visited.Add(cur);
                cur = next;
            }
            // Exact fallback scan (only reached if non-Delaunay walk cycled)
            for (int tid = 0; tid < Tets.Count; ++tid) {
                if (!Alive[tid]) continue;
                Index4i t = Tets[tid];
                bool inside = true;
                for (int f = 0; f < 4; ++f) {
                    Vector3d a = Pos[t[Delaunay3.FacetIndices[f, 0]]];
                    Vector3d b = Pos[t[Delaunay3.FacetIndices[f, 1]]];
                    Vector3d c = Pos[t[Delaunay3.FacetIndices[f, 2]]];
                    if (ExactPredicates.Orient3d(a, b, c, p) > 0) { inside = false; break; }
                }
                if (inside) return tid;
            }
            return -1;
        }

        int find_any_alive()
        {
            for (int i = 0; i < Alive.Count; ++i) if (Alive[i]) return i;
            return -1;
        }

        /// <summary>
        /// Collect all alive tets incident to edge (u, v).
        /// </summary>
        public void GetEdgeTets(int u, int v, List<int> outTets)
        {
            outTets.Clear();
            List<int> list = VTets[u].Count <= VTets[v].Count ? VTets[u] : VTets[v];
            int other = VTets[u].Count <= VTets[v].Count ? v : u;
            for (int i = 0; i < list.Count; ++i) {
                int tid = list[i];
                if (!Alive[tid]) continue;
                Index4i t = Tets[tid];
                if (t.a == other || t.b == other || t.c == other || t.d == other)
                    outTets.Add(tid);
            }
        }

        /// <summary>
        /// Atomically replace a cavity of alive tets 'oldTets' with 'newTets' (already verified positive!),
        /// re-stitching all internal and boundary neighbor pointers and preserving tracked-face flags on
        /// surviving outer cavity facets plus any new tracked faces passed in 'newTracked'.
        /// </summary>
        public List<int> ReplaceRegion(
            HashSet<int> oldTets,
            List<Index4i> newTets,
            List<byte> newTrackedMasks,
            List<bool> newInside = null)
        {
            // 1. Record outer boundary neighbors of the cavity (keyed by the outward face as seen from the cavity)
            var outerNeighbor = new Dictionary<(int, int, int), (int nbTet, int nbFace, bool tracked)>();
            foreach (int tid in oldTets) {
                Index4i nb = Neigh[tid];
                byte tmask = TrackedFaceMask[tid];
                for (int f = 0; f < 4; ++f) {
                    int ntid = nb[f];
                    if (ntid >= 0 && oldTets.Contains(ntid)) continue;
                    Index3i face = FaceOf(tid, f);
                    var key = CanonFace(face.a, face.b, face.c);
                    int nbFace = -1;
                    bool tracked = ((tmask >> f) & 1) != 0;
                    if (ntid >= 0) {
                        Index4i nnb = Neigh[ntid];
                        for (int nf = 0; nf < 4; ++nf)
                            if (nnb[nf] == tid) { nbFace = nf; break; }
                    }
                    outerNeighbor[key] = (ntid, nbFace, tracked);
                }
            }

            // 2. Kill old tets and remove them from VTets
            foreach (int tid in oldTets) {
                Alive[tid] = false;
                AliveTetCount--;
                Index4i t = Tets[tid];
                remove_from_vtet(t.a, tid);
                remove_from_vtet(t.b, tid);
                remove_from_vtet(t.c, tid);
                remove_from_vtet(t.d, tid);
            }

            // 3. Allocate new tets and stitch faces
            var created = new List<int>(newTets.Count);
            var openFaces = new Dictionary<(int, int, int), (int tid, int f)>(newTets.Count * 2);

            for (int k = 0; k < newTets.Count; ++k) {
                Index4i tv = newTets[k];
                int tid = Tets.Count;
                Tets.Add(tv);
                Alive.Add(true);
                Neigh.Add(new Index4i(-1, -1, -1, -1));
                byte mask = newTrackedMasks != null ? newTrackedMasks[k] : (byte)0;
                TrackedFaceMask.Add(mask);
                IsInside.Add(newInside != null && newInside[k]);
                AliveTetCount++;
                created.Add(tid);

                VTets[tv.a].Add(tid);
                VTets[tv.b].Add(tid);
                VTets[tv.c].Add(tid);
                VTets[tv.d].Add(tid);

                for (int f = 0; f < 4; ++f) {
                    Index3i face = FaceOf(tid, f);
                    var key = CanonFace(face.a, face.b, face.c);
                    var rev = CanonFace(face.a, face.c, face.b);

                    if (openFaces.TryGetValue(rev, out var partner)) {
                        // Internal facet between two new tets
                        openFaces.Remove(rev);
                        Index4i nA = Neigh[tid]; nA[f] = partner.tid; Neigh[tid] = nA;
                        Index4i nB = Neigh[partner.tid]; nB[partner.f] = tid; Neigh[partner.tid] = nB;
                        // Synchronize tracked flag across both sides of the shared facet AND mark vertices on surface!
                        bool tr = (((TrackedFaceMask[tid] >> f) & 1) != 0) || (((TrackedFaceMask[partner.tid] >> partner.f) & 1) != 0);
                        if (tr) {
                            TrackedFaceMask[tid] = (byte)(TrackedFaceMask[tid] | (1 << f));
                            TrackedFaceMask[partner.tid] = (byte)(TrackedFaceMask[partner.tid] | (1 << partner.f));
                            VertexOnSurface[face.a] = true;
                            VertexOnSurface[face.b] = true;
                            VertexOnSurface[face.c] = true;
                        }
                    } else if (outerNeighbor.TryGetValue(key, out var ext)) {
                        // Boundary facet matching an external tet (or outer box boundary -1)
                        Index4i nA = Neigh[tid]; nA[f] = ext.nbTet; Neigh[tid] = nA;
                        if (ext.nbTet >= 0) {
                            Index4i nExt = Neigh[ext.nbTet];
                            nExt[ext.nbFace] = tid;
                            Neigh[ext.nbTet] = nExt;
                        }
                        bool tr = ext.tracked || (((TrackedFaceMask[tid] >> f) & 1) != 0);
                        if (tr) {
                            TrackedFaceMask[tid] = (byte)(TrackedFaceMask[tid] | (1 << f));
                            if (ext.nbTet >= 0)
                                TrackedFaceMask[ext.nbTet] = (byte)(TrackedFaceMask[ext.nbTet] | (1 << ext.nbFace));
                            VertexOnSurface[face.a] = true;
                            VertexOnSurface[face.b] = true;
                            VertexOnSurface[face.c] = true;
                        }
                    } else if ((VertexBBoxMask[face.a] & VertexBBoxMask[face.b] & VertexBBoxMask[face.c]) != 0) {
                        // Subdivided outer bounding-box face (external neighbor is -1)
                        Index4i nA = Neigh[tid]; nA[f] = -1; Neigh[tid] = nA;
                    } else {
                        openFaces[key] = (tid, f);
                    }
                }
            }

            if (openFaces.Count != 0) {
                var detail = string.Join(", ", openFaces.Keys);
                throw new InvalidOperationException($"ReplaceRegion left {openFaces.Count} unstitched faces: {detail}");
            }

            return created;
        }

        void remove_from_vtet(int v, int tid)
        {
            List<int> list = VTets[v];
            for (int i = list.Count - 1; i >= 0; --i) {
                if (list[i] == tid) {
                    list[i] = list[list.Count - 1];
                    list.RemoveAt(list.Count - 1);
                    return;
                }
            }
        }

        public void SetFaceTracked(int tid, int f)
        {
            TrackedFaceMask[tid] = (byte)(TrackedFaceMask[tid] | (1 << f));
            Index3i face = FaceOf(tid, f);
            VertexOnSurface[face.a] = true;
            VertexOnSurface[face.b] = true;
            VertexOnSurface[face.c] = true;
            int nb = Neigh[tid][f];
            if (nb >= 0 && Alive[nb]) {
                Index4i nnb = Neigh[nb];
                for (int nf = 0; nf < 4; ++nf)
                    if (nnb[nf] == tid) {
                        TrackedFaceMask[nb] = (byte)(TrackedFaceMask[nb] | (1 << nf));
                        break;
                    }
            }
        }

        /// <summary>
        /// Authoritative O(deg(v)) check whether vertex v belongs to ANY alive tracked surface face.
        /// Eliminates any risk of stale VertexOnSurface flags causing surface vertices to collapse/smooth off-surface!
        /// </summary>
        public bool IsVertexOnTrackedSurface(int v)
        {
            List<int> star = VTets[v];
            for (int i = 0; i < star.Count; ++i) {
                int tid = star[i];
                if (!Alive[tid]) continue;
                byte tm = TrackedFaceMask[tid];
                if (tm == 0) continue;
                Index4i t = Tets[tid];
                for (int f = 0; f < 4; ++f) {
                    if (((tm >> f) & 1) != 0 && t[f] != v) return true;
                }
            }
            return false;
        }

        /// <summary>
        /// Recompute TrackedFaceMask and VertexOnSurface directly from the exact solid boundary IsInside[t] != IsInside[nb].
        /// Used right after Stage 6A classification + make_manifold so Stage 6B optimizes ONLY the true extracted solid!
        /// </summary>
        public void SyncTrackedMasksFromInside()
        {
            for (int v = 0; v < VertexOnSurface.Count; ++v) VertexOnSurface[v] = false;
            for (int tid = 0; tid < Tets.Count; ++tid) {
                TrackedFaceMask[tid] = 0;
                if (!Alive[tid]) continue;
                bool inA = IsInside[tid];
                Index4i nb = Neigh[tid];
                byte mask = 0;
                for (int f = 0; f < 4; ++f) {
                    int n = nb[f];
                    bool inB = n >= 0 && Alive[n] && IsInside[n];
                    if (inA != inB) {
                        mask |= (byte)(1 << f);
                        Index3i fv = FaceOf(tid, f);
                        VertexOnSurface[fv.a] = true;
                        VertexOnSurface[fv.b] = true;
                        VertexOnSurface[fv.c] = true;
                    }
                }
                TrackedFaceMask[tid] = mask;
            }
        }

        /// <summary>
        /// Verify global invariants (used in self-tests and debug verification).
        /// </summary>
        public string CheckInvariants()
        {
            int count = 0;
            for (int tid = 0; tid < Tets.Count; ++tid) {
                if (!Alive[tid]) continue;
                count++;
                Index4i t = Tets[tid];
                if (ExactPredicates.Orient3d(Pos[t.a], Pos[t.b], Pos[t.c], Pos[t.d]) <= 0)
                    return $"Tet {tid} is not strictly positive";
                Index4i nb = Neigh[tid];
                for (int f = 0; f < 4; ++f) {
                    int n = nb[f];
                    if (n < 0) continue;
                    if (!Alive[n]) return $"Tet {tid} face {f} points to dead neighbor {n}";
                    Index3i fA = FaceOf(tid, f);
                    var revA = CanonFace(fA.a, fA.c, fA.b);
                    bool matched = false;
                    for (int nf = 0; nf < 4; ++nf) {
                        if (Neigh[n][nf] == tid) {
                            Index3i fB = FaceOf(n, nf);
                            if (CanonFace(fB.a, fB.b, fB.c) != revA)
                                return $"Tet {tid}/{n} shared face orientation mismatch";
                            matched = true;
                            break;
                        }
                    }
                    if (!matched) return $"Tet {tid} neighbor {n} does not point back";
                }
            }
            if (count != AliveTetCount) return $"AliveTetCount mismatch ({count} vs {AliveTetCount})";
            return null;
        }
    }
}
