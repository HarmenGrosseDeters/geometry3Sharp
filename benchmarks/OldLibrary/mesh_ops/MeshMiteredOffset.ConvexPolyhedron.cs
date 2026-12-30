// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the convex polyhedron that is cut by planes.
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// Indexed convex polyhedron with watertight Sutherland-Hodgman half-space clipping.
        /// Every edge cut is cached by canonical undirected vertex-index pair (min(u,v), max(u,v)), the cap
        /// face chains exact unmatched reversed half-edges, and EmitScaled verifies exact closed edge balance
        /// before appending to dst.
        /// </summary>
        internal sealed class ConvexPolyhedron
        {
            public readonly List<Vector3d> Verts;
            public List<List<int>> Faces;
            public List<byte> FaceKinds;
            /// <summary> after a Clip that returned false: every vertex was outside the plane (the polyhedron is empty), not a numerical failure of the cap loops </summary>
            public bool LastClipAllOutside;

            ConvexPolyhedron(List<Vector3d> verts, List<List<int>> faces, List<byte> faceKinds = null)
            {
                Verts = verts;
                Faces = faces;
                FaceKinds = faceKinds;
            }

            /// <summary> an independent copy without the face kinds </summary>
            public ConvexPolyhedron Copy()
            {
                var faces = new List<List<int>>(Faces.Count);
                for (int i = 0; i < Faces.Count; ++i)
                    faces.Add(new List<int>(Faces[i]));
                return new ConvexPolyhedron(new List<Vector3d>(Verts), faces);
            }

            public static ConvexPolyhedron CreateBox(double b, bool trackKinds = false, byte initialKind = 0)
            {
                var v = new List<Vector3d>(16) {
                    new Vector3d(-b, -b, -b), // 0
                    new Vector3d( b, -b, -b), // 1
                    new Vector3d( b,  b, -b), // 2
                    new Vector3d(-b,  b, -b), // 3
                    new Vector3d(-b, -b,  b), // 4
                    new Vector3d( b, -b,  b), // 5
                    new Vector3d( b,  b,  b), // 6
                    new Vector3d(-b,  b,  b)  // 7
                };
                var f = new List<List<int>>(12) {
                    new List<int> { 0, 3, 2, 1 }, // -z
                    new List<int> { 4, 5, 6, 7 }, // +z
                    new List<int> { 0, 1, 5, 4 }, // -y
                    new List<int> { 3, 7, 6, 2 }, // +y
                    new List<int> { 0, 4, 7, 3 }, // -x
                    new List<int> { 1, 2, 6, 5 }  // +x
                };
                List<byte> kinds = trackKinds ? new List<byte>(12) { initialKind, initialKind, initialKind, initialKind, initialKind, initialKind } : null;
                return new ConvexPolyhedron(v, f, kinds);
            }

            /// <summary>
            /// Builds an indexed closed convex prism directly in work coordinates along (pa -> pb), starting end caps
            /// at vertex 0 / k (matching unclipped emit_edge_wedge) and orienting side-quad starting vertices so fan
            /// triangulation from face[0] matches append_canonical_quad.
            /// </summary>
            public static ConvexPolyhedron CreateExtrudedPrism(Vector3d pa, Vector3d pb, List<Vector3d> profile,
                int idA, int idB, bool isNegSide)
            {
                int k = profile.Count;
                var ptsA = new Vector3d[k];
                var ptsB = new Vector3d[k];
                for (int i = 0; i < k; ++i) { ptsA[i] = pa + profile[i]; ptsB[i] = pb + profile[i]; }
                return CreateExtrudedPrism(ptsA, ptsB, idA, idB, isNegSide);
            }

            /// <summary> the extruded prism through the given end-cap polygons (the points at pa and at pb, each [0, face 1, ..., face 2]) </summary>
            public static ConvexPolyhedron CreateExtrudedPrism(Vector3d[] ptsA, Vector3d[] ptsB, int idA, int idB, bool isNegSide)
            {
                int k = ptsA.Length;
                var v = new List<Vector3d>(2 * k + 8);
                for (int i = 0; i < k; ++i) v.Add(ptsA[i]);
                for (int i = 0; i < k; ++i) v.Add(ptsB[i]);

                var f = new List<List<int>>(k + 2);
                // Start cap at pa (clockwise around +edgeDir => outward -edgeDir), starting at vertex 0 so
                // EmitScaled's fan from face[0] uses the exact same (0, i+1, i) diagonals as unclipped
                // emit_edge_wedge and capB (#2363 Cause 1: avoids crossing diagonals on ~0.5-ulp non-coplanar caps).
                var capA = new List<int>(k);
                capA.Add(0);
                for (int i = k - 1; i >= 1; --i) capA.Add(i);
                f.Add(capA);
                // End cap at pb (CCW around +edgeDir => outward +edgeDir)
                var capB = new List<int>(k);
                for (int i = 0; i < k; ++i) capB.Add(k + i);
                f.Add(capB);
                // Side quads (outward), rotated so fan from face[0] uses the exact canonical diagonal of append_canonical_quad:
                //   append_canonical_quad(a0, b0, b1, a1, aId, bId) uses diagonal (a0, b1) if aId < bId else (b0, a1).
                for (int i = 0; i < k; ++i) {
                    int j = (i + 1) % k;
                    if (i == 0 && isNegSide) {
                        // Matches append_canonical_quad(va[1], vb[1], vb[0], va[0], idA, idB)
                        f.Add(idA < idB ? new List<int> { 1, k + 1, k, 0 } : new List<int> { 0, 1, k + 1, k });
                    } else if (i == k - 1) {
                        if (isNegSide) {
                            // Matches append_canonical_quad(vb[k-1], va[k-1], va[0], vb[0], idB, idA)
                            f.Add(idB < idA ? new List<int> { 0, k, 2 * k - 1, k - 1 } : new List<int> { k - 1, 0, k, 2 * k - 1 });
                        } else {
                            // Matches append_canonical_quad(va[0], vb[0], vb[k-1], va[k-1], idA, idB)
                            f.Add(idA < idB ? new List<int> { 0, k, 2 * k - 1, k - 1 } : new List<int> { k, 2 * k - 1, k - 1, 0 });
                        }
                    } else {
                        // Matches append_canonical_quad(vb[i], va[i], va[j], vb[j], idB, idA)
                        f.Add(idB < idA ? new List<int> { k + i, i, j, k + j } : new List<int> { i, j, k + j, k + i });
                    }
                }
                return new ConvexPolyhedron(v, f);
            }

            public bool Clip(Vector3d n, double rhs, double eps, byte capKind = 0)
            {
                return Clip(n, Vector3d.Zero, rhs, eps, capKind);
            }

            /// <summary> <paramref name="lift"/> (optional, one value per vertex, linear over the polyhedron): added to the plane's offset at that vertex, which tilts the plane </summary>
            public bool Clip(Vector3d n, Vector3d planeOrigin, double planeOffset, double eps, byte capKind = 0, double[] lift = null)
            {
                int nv = Verts.Count;
                var dist = new double[nv];
                var side = new sbyte[nv]; // -1 inside, 0 on plane, +1 outside
                bool anyOutside = false, anyInside = false;
                bool hasOrigin = planeOrigin != Vector3d.Zero;
                double rhs = hasOrigin ? n.Dot(planeOrigin) + planeOffset : planeOffset;

                var used = new bool[nv];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    for (int i = 0; i < face.Count; ++i)
                        used[face[i]] = true;
                }
                for (int i = 0; i < nv; ++i) {
                    if (!used[i]) continue;
                    double d = hasOrigin ? n.Dot(Verts[i] - planeOrigin) - planeOffset : n.Dot(Verts[i]) - planeOffset;
                    if (lift != null) d -= lift[i];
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
                    if (FaceKinds != null) FaceKinds.Clear();
                    LastClipAllOutside = true;
                    return false;
                }

                var edgeSplit = new Dictionary<long, int>(PairKeys.Comparer);
                var nextFaces = new List<List<int>>(Faces.Count + 1);
                List<byte> nextFaceKinds = FaceKinds != null ? new List<byte>(Faces.Count + 1) : null;
                var planeEdges = new HashSet<long>(PairKeys.Comparer);
                var planeEdgeList = new List<(int a, int b)>();

                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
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
                            int mid = lift == null || (lift[u] == 0.0 && lift[v] == 0.0) ? get_or_create_split(u, v, n, rhs, dist, edgeSplit)
                                : get_or_create_split(u, v, Vector3d.Zero, 0.0, dist, edgeSplit);   // (off the unlifted plane: no coordinate of an axis-parallel plane to snap to)
                            clipped.Add(mid);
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

                    nextFaces.Add(clipped);
                    if (nextFaceKinds != null) nextFaceKinds.Add(FaceKinds[fi]);
                    for (int i = 0; i < clipped.Count; ++i) {
                        int a = clipped[i];
                        int b = clipped[(i + 1) % clipped.Count];
                        bool aOn = a >= nv || side[a] == 0;
                        bool bOn = b >= nv || side[b] == 0;
                        if (aOn && bOn) {
                            long dk = dir_edge_key(a, b);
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
                    if (!planeEdges.Contains(dir_edge_key(b, a))) {
                        if (capNext.ContainsKey(b)) {
                            Faces.Clear();
                            if (FaceKinds != null) FaceKinds.Clear();
                            return false;
                        }
                        capNext[b] = a;
                        capStarts.Add(b);
                    }
                }

                if (capStarts.Count < 3) {
                    Faces.Clear();
                    if (FaceKinds != null) FaceKinds.Clear();
                    return false;
                }

                capStarts.Sort();
                var usedCap = new HashSet<int>();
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
                        if (cur == start)
                            break;
                    }
                    if (cur != start || loop.Count < 3) {
                        Faces.Clear();
                        if (FaceKinds != null) FaceKinds.Clear();
                        return false;
                    }
                    nextFaces.Add(loop);
                    if (nextFaceKinds != null) nextFaceKinds.Add(capKind);
                }
                if (usedCap.Count != capStarts.Count) {
                    Faces.Clear();
                    if (FaceKinds != null) FaceKinds.Clear();
                    return false;
                }

                Faces = nextFaces;
                if (FaceKinds != null) FaceKinds = nextFaceKinds;
                return Faces.Count >= 4;
            }

            int get_or_create_split(int u, int v, Vector3d n, double rhs, double[] dist, Dictionary<long, int> edgeSplit)
            {
                int lo = u < v ? u : v;
                int hi = u < v ? v : u;
                long key = ((long)lo << 32) | (uint)hi;
                if (edgeSplit.TryGetValue(key, out int existing))
                    return existing;
                double dLo = dist[lo];
                double dHi = dist[hi];
                double denom = dLo - dHi;
                Vector3d p;
                if (Math.Abs(dLo) <= Math.Abs(dHi)) {
                    double t = denom != 0 ? MathUtil.Clamp(dLo / denom, 0.0, 1.0) : 0.5;
                    p = Verts[lo] + t * (Verts[hi] - Verts[lo]);
                } else {
                    double t = denom != 0 ? MathUtil.Clamp(-dHi / denom, 0.0, 1.0) : 0.5;
                    p = Verts[hi] + t * (Verts[lo] - Verts[hi]);
                }
                if (Math.Abs(n.x) == 1.0 && n.y == 0.0 && n.z == 0.0) p.x = rhs * n.x;
                else if (Math.Abs(n.y) == 1.0 && n.x == 0.0 && n.z == 0.0) p.y = rhs * n.y;
                else if (Math.Abs(n.z) == 1.0 && n.x == 0.0 && n.y == 0.0) p.z = rhs * n.z;
                int id = Verts.Count;
                Verts.Add(p);
                edgeSplit[key] = id;
                return id;
            }

            public List<int> CollectUsedVertexIndices()
            {
                var set = new HashSet<int>();
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    for (int i = 0; i < face.Count; ++i)
                        set.Add(face[i]);
                }
                var list = new List<int>(set);
                list.Sort();
                return list;
            }

            public bool EmitScaled(DMesh3 dst, Vector3d origin, double scale, double minVol6 = 1e-12)
            {
                bool ignored = false;
                return EmitScaled(dst, origin, scale, ref ignored, minVol6);
            }

            public bool EmitScaled(DMesh3 dst, Vector3d origin, double scale, ref bool nonPositivePolyhedron, double minVol6 = 1e-12, List<byte> outTriKinds = null)
            {
                return EmitScaled(dst, origin, scale, ref nonPositivePolyhedron, minVol6, outTriKinds, null, out _);
            }

            public bool EmitScaled(DMesh3 dst, Vector3d origin, double scale, ref bool nonPositivePolyhedron, double minVol6, List<byte> outTriKinds,
                CertifiedOctree dropOctree, out bool droppedByOctree)
            {
                droppedByOctree = false;
                if (Faces.Count < 4)
                    return false;

                var edgeBalance = new Dictionary<long, int>(Faces.Count * 4, PairKeys.Comparer);
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    for (int i = 0; i < face.Count; ++i) {
                        int a = face[i], b = face[(i + 1) % face.Count];
                        long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                        edgeBalance.TryGetValue(key, out int bal);
                        edgeBalance[key] = bal + (a < b ? 1 : -1);
                    }
                }
                foreach (var kv in edgeBalance) {
                    if (kv.Value != 0)
                        return false;
                }

                double vol6 = 0;
                Vector3d anchor = Verts[Faces[0][0]];
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    Vector3d a = Verts[face[0]] - anchor;
                    for (int i = 1; i < face.Count - 1; ++i)
                        vol6 += a.Cross(Verts[face[i]] - anchor).Dot(Verts[face[i + 1]] - anchor);
                }
                if (!(vol6 > minVol6))
                    return false;

                if (dropOctree != null && try_drop_convex_poly_by_octree(dropOctree, this, origin, scale)) {
                    droppedByOctree = true;
                    return true;
                }

                int firstTri = dst.MaxTriangleID;
                var vmap = new int[Verts.Count];
                for (int i = 0; i < vmap.Length; ++i) vmap[i] = -1;
                for (int fi = 0; fi < Faces.Count; ++fi) {
                    var face = Faces[fi];
                    byte fk = FaceKinds != null && fi < FaceKinds.Count ? FaceKinds[fi] : (byte)OffsetPrimitiveKind.CornerOuter;
                    int v0 = get_dst_vert(dst, vmap, face[0], origin, scale);
                    for (int i = 1; i < face.Count - 1; ++i) {
                        int v1 = get_dst_vert(dst, vmap, face[i], origin, scale);
                        int v2 = get_dst_vert(dst, vmap, face[i + 1], origin, scale);
                        // Two clipped faces that share >= 3 vertices can fan-triangulate across the same chord,
                        // hitting DMesh3.NonManifoldID; keep every triangle in the closed 2-cycle by falling back
                        // to fresh vertices (ExactMeshBoolean welds by exact position, #2355).
                        if (dst.AppendTriangle(v0, v1, v2) < 0)
                            append_raw_triangle(dst, dst.GetVertex(v0), dst.GetVertex(v1), dst.GetVertex(v2));
                        if (outTriKinds != null)
                            outTriKinds.Add(fk);
                    }
                }
                Vector3d vSum = Vector3d.Zero;
                int usedVerts = 0;
                for (int i = 0; i < vmap.Length; ++i) {
                    if (vmap[i] >= 0) {
                        vSum += dst.GetVertex(vmap[i]);
                        usedVerts++;
                    }
                }
                if (usedVerts < 4 || !is_strictly_positive_polyhedron(dst, firstTri, vSum / usedVerts))
                    nonPositivePolyhedron = true;
                return true;
            }

            int get_dst_vert(DMesh3 dst, int[] vmap, int idx, Vector3d origin, double scale)
            {
                if (vmap[idx] >= 0) return vmap[idx];
                int vid = dst.AppendVertex(scale == 1.0 && origin == Vector3d.Zero ? Verts[idx] : origin + scale * Verts[idx]);
                vmap[idx] = vid;
                return vid;
            }
        }
    }
}
