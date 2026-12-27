// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, mesh, order, scale and topology helpers.
    public partial class MeshMiteredOffset
    {
        static Vector3d canon_pos(Vector3d p)
        {
            return new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
        }

        static double max_abs(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static double max_abs_coord(AxisAlignedBox3d b)
        {
            return Math.Max(max_abs(b.Min), max_abs(b.Max));
        }

        static int extreme_world_shift(DMesh3 mesh)
        {
            double maxC = 0;
            foreach (int vid in mesh.VertexIndices())
                maxC = Math.Max(maxC, max_abs(mesh.GetVertex(vid)));
            if (!(maxC > 0) || !MathUtil.IsFinite(maxC))
                return 0;
            int e = pow2_exp(maxC);
            return Math.Abs(e) > 100 ? e : 0;
        }

        static bool scale_mesh_inplace(DMesh3 mesh, int exp)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = scale_vec(mesh.GetVertex(vid), exp);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return false;
                mesh.SetVertex(vid, p);
            }
            return true;
        }

        static Dictionary<int, int> build_point_ids(DMesh3 mesh)
        {
            var posToId = new Dictionary<Vector3d, int>(mesh.VertexCount);
            var vidToPid = new Dictionary<int, int>(mesh.VertexCount);
            int nextPid = 0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = canon_pos(mesh.GetVertex(vid));
                if (!posToId.TryGetValue(p, out int pid)) {
                    pid = nextPid++;
                    posToId[p] = pid;
                }
                vidToPid[vid] = pid;
            }
            return vidToPid;
        }

        static double safe_diag(AxisAlignedBox3d b)
        {
            double wx = b.Width, wy = b.Height, wz = b.Depth;
            double m = Math.Max(wx, Math.Max(wy, wz));
            if (!(m > 0) || !MathUtil.IsFinite(m))
                return 0.0;
            double rx = wx / m, ry = wy / m, rz = wz / m;
            return m * Math.Sqrt(rx * rx + ry * ry + rz * rz);
        }

        static void extract_welded_work_mesh(DMesh3 mesh, out Vector3d[] verts, out List<Index3i> tris)
        {
            var posToIdx = new Dictionary<Vector3d, int>(mesh.VertexCount);
            var vertList = new List<Vector3d>(mesh.VertexCount);
            tris = new List<Index3i>(mesh.TriangleCount);
            AxisAlignedBox3d dummy = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                    continue;
                if (a == b || b == c || c == a)
                    continue;
                int ia = map_vert_pos(a, posToIdx, vertList, ref dummy);
                int ib = map_vert_pos(b, posToIdx, vertList, ref dummy);
                int ic = map_vert_pos(c, posToIdx, vertList, ref dummy);
                if (ia != ib && ib != ic && ic != ia)
                    tris.Add(new Index3i(ia, ib, ic));
            }
            verts = vertList.ToArray();
        }

        /// <summary>
        /// Splits an input mesh into its winding-closed edge-connected components (kept as solid) and its open
        /// components (to be thickened by DoubleSided MeshMiteredOffset). A component that is closed once its flipped triangles
        /// agree is not open (unless ClosesByFoldingASheet): it goes to the closed part as given, and the boolean's Orientation decides about it. Welds by exact canonical position so
        /// unwelded STL soups separate cleanly.
        /// </summary>
        internal static void SplitClosedAndOpenComponents(DMesh3 input, out DMesh3 closedPart, out DMesh3 openPart)
        {
            SplitClosedAndOpenComponents(input, out closedPart, out openPart, out _);
        }

        /// <summary> the same; sheetsTwice counts the open components with a sheet that is stored twice (ClosesByFoldingASheet) </summary>
        internal static void SplitClosedAndOpenComponents(DMesh3 input, out DMesh3 closedPart, out DMesh3 openPart, out int sheetsTwice)
        {
            sheetsTwice = 0;
            closedPart = DMesh3.WithoutNormals();
            openPart = DMesh3.WithoutNormals();
            if (input == null || input.TriangleCount == 0)
                return;

            var posToIdx = new Dictionary<Vector3d, int>(input.VertexCount);
            var verts = new List<Vector3d>(input.VertexCount);
            var triVerts = new List<Index3i>(input.TriangleCount);
            var edgeTris = new Dictionary<long, List<int>>(PairKeys.Comparer);
            AxisAlignedBox3d dummy = AxisAlignedBox3d.Empty;

            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                Vector3d a = input.GetVertex(t.a), b = input.GetVertex(t.b), c = input.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite || a == b || b == c || c == a) {
                    append_raw_triangle(openPart, a, b, c);
                    continue;
                }
                int ia = map_vert_pos(a, posToIdx, verts, ref dummy);
                int ib = map_vert_pos(b, posToIdx, verts, ref dummy);
                int ic = map_vert_pos(c, posToIdx, verts, ref dummy);
                if (ia == ib || ib == ic || ic == ia) {
                    append_raw_triangle(openPart, a, b, c);
                    continue;
                }
                int idx = triVerts.Count;
                triVerts.Add(new Index3i(ia, ib, ic));
                add_edge_tri(edgeTris, ia, ib, idx);
                add_edge_tri(edgeTris, ib, ic, idx);
                add_edge_tri(edgeTris, ic, ia, idx);
            }

            int nt = triVerts.Count;
            if (nt == 0)
                return;

            var vertArr = verts.ToArray();
            var visited = new bool[nt];
            var queue = new Queue<int>();
            var comp = new List<int>();

            for (int seed = 0; seed < nt; ++seed) {
                if (visited[seed]) continue;
                comp.Clear();
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    Index3i f = triVerts[cur];
                    enqueue_edge_neighbors(edgeTris, f.a, f.b, visited, queue);
                    enqueue_edge_neighbors(edgeTris, f.b, f.c, visited, queue);
                    enqueue_edge_neighbors(edgeTris, f.c, f.a, visited, queue);
                }

                var compMesh = DMesh3.WithoutNormals();
                var localMap = new Dictionary<int, int>();
                for (int k = 0; k < comp.Count; ++k) {
                    Index3i f = triVerts[comp[k]];
                    int la = map_local_vert(compMesh, localMap, f.a, vertArr[f.a]);
                    int lb = map_local_vert(compMesh, localMap, f.b, vertArr[f.b]);
                    int lc = map_local_vert(compMesh, localMap, f.c, vertArr[f.c]);
                    if (compMesh.AppendTriangle(la, lb, lc) < 0)
                        append_raw_triangle(compMesh, vertArr[f.a], vertArr[f.b], vertArr[f.c]);
                }

                bool twice = ClosesByFoldingASheet(compMesh);
                sheetsTwice += twice ? 1 : 0;
                append_mesh_preserving_all(twice == false && ExactMeshBoolean.prepare_input(compMesh).Closed ? closedPart : openPart, compMesh);
            }
        }

        /// <summary>
        /// The mesh is open as given and closed once its triangles agree, but a part that is turned for that is flat: a sheet that is stored twice the same way round.
        /// It encloses nothing. Both copies would cancel once one is turned, and the sheet would be gone without a word
        /// </summary>
        internal static bool ClosesByFoldingASheet(DMesh3 mesh)
        {
            ExactMeshBoolean.PreparedInput p = ExactMeshBoolean.prepare_input(mesh, null, true);
            if (p.Closed == false || p.Input == mesh)
                return false;
            for (int c = 0; c + 1 < p.ComponentStart.Length; ++c) {
                Vector3d o = p.Input.GetVertex(p.Input.GetTriangle(p.ComponentTriangles[p.ComponentStart[c]]).a);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                double volume = 0, area = 0;
                bool turned = false;
                for (int k = p.ComponentStart[c]; k < p.ComponentStart[c + 1]; ++k) {
                    int t = p.ComponentTriangles[k];
                    turned |= p.Input.GetTriangle(t) != mesh.GetTriangle(t);
                    Vector3d x = Vector3d.Zero, y = Vector3d.Zero, z = Vector3d.Zero;
                    p.Input.GetTriVertices(t, ref x, ref y, ref z);
                    box.Contain(x);
                    box.Contain(y);
                    box.Contain(z);
                    volume += (x - o).Dot((y - o).Cross(z - o)) / 6;
                    area += (y - x).Cross(z - x).Length / 2;
                }
                // (the mean thickness is 2 volume / area; two copies with their own inner vertices, rounded to float, are up to about 1e-7 of the size apart)
                if (turned && Math.Abs(volume) <= FlatShare * area * box.DiagonalLength)
                    return true;
            }
            return false;
        }
        const double FlatShare = 1e-7;

        internal static DMesh3 CombinePreservingAll(DMesh3 a, DMesh3 b)
        {
            var res = DMesh3.WithoutNormals();
            if (a != null && a.TriangleCount > 0)
                append_mesh_preserving_all(res, a);
            if (b != null && b.TriangleCount > 0)
                append_mesh_preserving_all(res, b);
            return res;
        }

        static void add_edge_tri(Dictionary<long, List<int>> edgeTris, int u, int v, int tri)
        {
            long key = edge_key(u, v);
            if (!edgeTris.TryGetValue(key, out var list)) {
                list = new List<int>(2);
                edgeTris[key] = list;
            }
            list.Add(tri);
        }

        static void enqueue_edge_neighbors(Dictionary<long, List<int>> edgeTris, int u, int v, bool[] visited, Queue<int> queue)
        {
            if (!edgeTris.TryGetValue(edge_key(u, v), out var list))
                return;
            for (int i = 0; i < list.Count; ++i) {
                int nb = list[i];
                if (!visited[nb]) {
                    visited[nb] = true;
                    queue.Enqueue(nb);
                }
            }
        }

        static int map_local_vert(DMesh3 dst, Dictionary<int, int> map, int key, Vector3d pos)
        {
            if (!map.TryGetValue(key, out int id)) {
                id = dst.AppendVertex(pos);
                map[key] = id;
            }
            return id;
        }

        static void append_raw_triangle(DMesh3 dst, Vector3d a, Vector3d b, Vector3d c)
        {
            int va = dst.AppendVertex(a);
            int vb = dst.AppendVertex(b);
            int vc = dst.AppendVertex(c);
            dst.AppendTriangle(va, vb, vc);
        }

        static void append_mesh_preserving_all(DMesh3 dst, DMesh3 src)
        {
            var vmap = new Dictionary<int, int>(src.VertexCount);
            foreach (int vid in src.VertexIndices())
                vmap[vid] = dst.AppendVertex(src.GetVertex(vid));
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                if (dst.AppendTriangle(vmap[t.a], vmap[t.b], vmap[t.c]) < 0)
                    append_raw_triangle(dst, src.GetVertex(t.a), src.GetVertex(t.b), src.GetVertex(t.c));
            }
        }

        static void append_triangle_preserve_all(DMesh3 dst, Vector3d[] verts, Index3i f)
        {
            if (dst.AppendTriangle(f) >= 0)
                return;
            int a = dst.AppendVertex(verts[f.a]);
            int b = dst.AppendVertex(verts[f.b]);
            int c = dst.AppendVertex(verts[f.c]);
            dst.AppendTriangle(a, b, c);
        }

        static int map_vert_pos(Vector3d pos, Dictionary<Vector3d, int> posToIdx, List<Vector3d> verts, ref AxisAlignedBox3d box)
        {
            Vector3d key = canon_pos(pos);
            if (posToIdx.TryGetValue(key, out int idx))
                return idx;
            idx = verts.Count;
            posToIdx[key] = idx;
            verts.Add(key);
            box.Contain(key);
            return idx;
        }

        static long edge_key(int u, int v)
        {
            return u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
        }

        internal static void add_edge_inc(Dictionary<long, List<HalfEdgeInc>> edgeInc, int u, int v, int opp, int tri)
        {
            long key = edge_key(u, v);
            if (!edgeInc.TryGetValue(key, out var list)) {
                list = new List<HalfEdgeInc>(2);
                edgeInc[key] = list;
            }
            list.Add(new HalfEdgeInc { tri = tri, u = u, v = v, opp = opp });
        }

        static void add_boundary_edge(List<(int tri, int otherVert, int oppVert)>[] perVert, int v, int tri, int other, int opp)
        {
            if (perVert[v] == null) perVert[v] = new List<(int, int, int)>(2);
            perVert[v].Add((tri, other, opp));
        }

        static bool edges_are_winding_balanced(List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            for (int i = 0; i < edgeKeys.Count; ++i) {
                var inc = edgeInc[edgeKeys[i]];
                if (inc.Count == 0) continue;
                int u0 = inc[0].u < inc[0].v ? inc[0].u : inc[0].v;
                int v0 = inc[0].u < inc[0].v ? inc[0].v : inc[0].u;
                int balance = 0;
                for (int j = 0; j < inc.Count; ++j) {
                    if (inc[j].u == u0 && inc[j].v == v0) balance++;
                    else if (inc[j].u == v0 && inc[j].v == u0) balance--;
                }
                if (balance != 0)
                    return false;
            }
            return true;
        }

        static bool has_uncancelled_invalid_faces(List<Index3i> tris, bool[] faceValid)
        {
            // Check whether invalid triangles are purely exact opposite-winding canceling pairs on identical vertex triples;
            // any uncancelled invalid triangle in a winding-closed solid belongs to a broken crease or closed sliver shell
            // (even if sharing a bowtie vertex or non-manifold edge with a valid solid).
            var invalidTripleNet = new Dictionary<(int, int, int), int>();
            for (int t = 0; t < tris.Count; ++t) {
                if (faceValid[t]) continue;
                Index3i f = tris[t];
                int a = f.a, b = f.b, c = f.c;
                int sign = 1;
                if (a > b) { int tmp = a; a = b; b = tmp; sign = -sign; }
                if (b > c) { int tmp = b; b = c; c = tmp; sign = -sign; }
                if (a > b) { int tmp = a; a = b; b = tmp; sign = -sign; }
                var key = (a, b, c);
                invalidTripleNet.TryGetValue(key, out int cur);
                invalidTripleNet[key] = cur + sign;
            }
            foreach (var kv in invalidTripleNet) {
                if (kv.Value != 0)
                    return true;
            }
            return false;
        }

        static bool safe_normalize(Vector3d v, out Vector3d unit, out double len)
        {
            double maxC = max_abs(v);
            if (!(maxC > 0) || !MathUtil.IsFinite(maxC)) {
                unit = Vector3d.Zero;
                len = 0;
                return false;
            }
            int e = pow2_exp(maxC);
            Vector3d sv = scale_vec(v, -e);
            double slen = sv.Length;
            if (!(slen > 0) || !MathUtil.IsFinite(slen)) {
                unit = Vector3d.Zero;
                len = 0;
                return false;
            }
            unit = sv / slen;
            len = ExactPoint3.ScaleB(slen, e);
            return MathUtil.IsFinite(len) && len > 0;
        }

        /// <summary>
        /// Deterministically orients each manifold edge-connected component of valid triangles consistently so that
        /// DoubleSided thickening treats creases identically regardless of per-triangle winding flips or nearby slivers.
        /// </summary>
        static void orient_manifold_components_deterministically(List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal)
        {
            int nt = tris.Count;
            var edgeInc = new Dictionary<long, List<(int tri, int u, int v)>>(nt * 2, PairKeys.Comparer);
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                add_orient_edge(edgeInc, f.a, f.b, t);
                add_orient_edge(edgeInc, f.b, f.c, t);
                add_orient_edge(edgeInc, f.c, f.a, t);
            }

            var adj = new List<(int nb, bool sameDir)>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<(int, bool)>(3);
            var keys = new List<long>(edgeInc.Keys);
            keys.Sort();
            foreach (long key in keys) {
                var list = edgeInc[key];
                if (list.Count != 2) continue;
                var a = list[0];
                var b = list[1];
                bool sameDir = a.u == b.u && a.v == b.v;
                adj[a.tri].Add((b.tri, sameDir));
                adj[b.tri].Add((a.tri, sameDir));
            }

            var visited = new bool[nt];
            var flipped = new bool[nt];
            var queue = new Queue<int>();
            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || visited[seed]) continue;
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    bool curFlip = flipped[cur];
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i].nb;
                        if (visited[nb]) continue;
                        visited[nb] = true;
                        flipped[nb] = nbrs[i].sameDir ? !curFlip : curFlip;
                        queue.Enqueue(nb);
                    }
                }
            }

            for (int t = 0; t < nt; ++t) {
                if (flipped[t]) {
                    Index3i f = tris[t];
                    tris[t] = new Index3i(f.a, f.c, f.b);
                    faceNormal[t] = -faceNormal[t];
                }
            }
        }

        static void add_orient_edge(Dictionary<long, List<(int tri, int u, int v)>> map, int u, int v, int tri)
        {
            long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
            if (!map.TryGetValue(key, out var list)) {
                list = new List<(int, int, int)>(2);
                map[key] = list;
            }
            list.Add((tri, u, v));
        }

        // renumbers vertices by coordinates (ties by the old id) and sorts the triangles, each rotated to its lowest vertex, by coordinates
        static void canonicalize_input_order(ref Vector3d[] verts, ref List<Index3i> tris)
        {
            int nv = verts.Length;
            var order = new int[nv];
            for (int i = 0; i < nv; ++i) order[i] = i;
            var v0 = verts;
            Array.Sort(order, (x, y) => { int c = compare_points(v0[x], v0[y]); return c != 0 ? c : x.CompareTo(y); });
            var newId = new int[nv];
            var nverts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i) { newId[order[i]] = i; nverts[i] = verts[order[i]]; }
            var nt = new List<Index3i>(tris.Count);
            foreach (Index3i f in tris) nt.Add(rotate_to_lowest_vertex(nverts, new Index3i(newId[f.a], newId[f.b], newId[f.c])));
            nt.Sort((f, g) => { int c = f.a.CompareTo(g.a); if (c != 0) return c; c = f.b.CompareTo(g.b); return c != 0 ? c : f.c.CompareTo(g.c); });
            verts = nverts;
            tris = nt;
        }

        static int compare_points(Vector3d p, Vector3d q)
        {
            int c = p.x.CompareTo(q.x);
            if (c != 0) return c;
            c = p.y.CompareTo(q.y);
            return c != 0 ? c : p.z.CompareTo(q.z);
        }

        // the triangle with its vertices cyclically rotated (orientation kept) so that the lowest vertex, by coordinates, comes first
        static Index3i rotate_to_lowest_vertex(Vector3d[] verts, Index3i f)
        {
            if (compare_points(verts[f.b], verts[f.a]) < 0 && compare_points(verts[f.b], verts[f.c]) <= 0) return new Index3i(f.b, f.c, f.a);
            if (compare_points(verts[f.c], verts[f.a]) < 0 && compare_points(verts[f.c], verts[f.b]) < 0) return new Index3i(f.c, f.a, f.b);
            return f;
        }

        static int[] canonicalize_coplanar_normals(int nt, Vector3d[] verts, List<Index3i> tris,
            bool[] faceValid, Vector3d[] faceNormal,
            List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            var adj = new List<int>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<int>(3);

            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0];
                var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u)) continue;
                if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) > CoplanarDotThreshold) {
                    adj[e0.tri].Add(e1.tri);
                    adj[e1.tri].Add(e0.tri);
                }
            }

            var patchId = new int[nt];
            for (int t = 0; t < nt; ++t) patchId[t] = -1;
            int nextPatch = 0;
            var queue = new Queue<int>();
            var members = new List<int>();

            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || patchId[seed] >= 0) continue;
                int pid = nextPatch++;
                Vector3d seedNormal = faceNormal[seed];
                patchId[seed] = pid;
                members.Clear();
                queue.Clear();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    members.Add(cur);
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i];
                        if (patchId[nb] >= 0) continue;
                        if (seedNormal.Dot(faceNormal[nb]) > CoplanarDotThreshold) {
                            patchId[nb] = pid;
                            queue.Enqueue(nb);
                        }
                    }
                }
                if (members.Count > 1) {
                    members.Sort();
                    double maxPatchComp = 0;
                    for (int i = 0; i < members.Count; ++i) {
                        Index3i f = tris[members[i]];
                        maxPatchComp = Math.Max(maxPatchComp, Math.Max(max_abs(verts[f.b] - verts[f.a]), max_abs(verts[f.c] - verts[f.a])));
                    }
                    if (maxPatchComp > 0 && MathUtil.IsFinite(maxPatchComp)) {
                        int pExp = pow2_exp(maxPatchComp);
                        Vector3d weighted = Vector3d.Zero;
                        for (int i = 0; i < members.Count; ++i) {
                            Index3i f = tris[members[i]];
                            Vector3d se1 = scale_vec(verts[f.b] - verts[f.a], -pExp);
                            Vector3d se2 = scale_vec(verts[f.c] - verts[f.a], -pExp);
                            weighted += se1.Cross(se2);
                        }
                        double len = weighted.Length;
                        if (len > 0 && MathUtil.IsFinite(len)) {
                            Vector3d canon = weighted / len;
                            for (int i = 0; i < members.Count; ++i)
                                faceNormal[members[i]] = canon;
                        }
                    }
                }
            }
            turn_alike_across_one_sided_seams(nt, faceNormal, patchId, edgeKeys, edgeInc);
            return patchId;
        }

        // Two faces that run through their edge in the same direction are the seam of a one-sided open sheet (every other open sheet is oriented before). Where they are coplanar,
        // their normals are opposite up to rounding, and the two prisms then miss each other by an ulp: a slit down to the sheet (#3930). The patch of the second face takes the
        // exact opposite of the normal of the first, once per patch
        static void turn_alike_across_one_sided_seams(int nt, Vector3d[] faceNormal, int[] patchId, List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            HashSet<int> done = null;
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2 || !(inc[0].u == inc[1].u && inc[0].v == inc[1].v)) continue;
                int t0 = inc[0].tri, t1 = inc[1].tri;
                if (patchId[t0] < 0 || patchId[t1] < 0 || patchId[t0] == patchId[t1] || !(-faceNormal[t0].Dot(faceNormal[t1]) > CoplanarDotThreshold)) continue;
                if (done == null) done = new HashSet<int>();
                if (done.Contains(patchId[t1])) continue;
                done.Add(patchId[t0]);
                done.Add(patchId[t1]);
                Vector3d turned = -faceNormal[t0];
                for (int t = 0; t < nt; ++t)
                    if (patchId[t] == patchId[t1]) faceNormal[t] = turned;
            }
        }

        static double anchored_signed_volume(Vector3d[] verts, List<Index3i> tris)
        {
            int nv = verts.Length;
            var parent = new int[nv];
            for (int i = 0; i < nv; ++i) parent[i] = i;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = tris[i];
                dsu_union(parent, f.a, f.b);
                dsu_union(parent, f.b, f.c);
            }
            var compAnchor = new int[nv];
            for (int i = 0; i < nv; ++i) compAnchor[i] = -1;
            double sum = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = tris[i];
                int root = dsu_find(parent, f.a);
                if (compAnchor[root] < 0) compAnchor[root] = f.a;
                Vector3d o = verts[compAnchor[root]];
                Vector3d a = verts[f.a] - o;
                Vector3d b = verts[f.b] - o;
                Vector3d c = verts[f.c] - o;
                sum += a.Cross(b).Dot(c);
            }
            return sum / 6.0;
        }

        static int dsu_find(int[] parent, int x)
        {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }

        static void dsu_union(int[] parent, int a, int b)
        {
            int ra = dsu_find(parent, a), rb = dsu_find(parent, b);
            if (ra != rb) parent[rb] = ra;
        }

        static void append_canonical_quad(DMesh3 dst, int a0, int b0, int b1, int a1, int aId, int bId)
        {
            if (aId < bId) {
                dst.AppendTriangle(a0, b0, b1);
                dst.AppendTriangle(a0, b1, a1);
            } else {
                dst.AppendTriangle(a0, b0, a1);
                dst.AppendTriangle(b0, b1, a1);
            }
        }

        static bool is_strictly_positive_polyhedron(DMesh3 dst, int firstTriId, Vector3d interiorPoint)
        {
            for (int tid = firstTriId; tid < dst.MaxTriangleID; ++tid) {
                if (!dst.IsTriangle(tid)) continue;
                Index3i t = dst.GetTriangle(tid);
                if (ExactPredicates.Orient3d(dst.GetVertex(t.a), dst.GetVertex(t.b), dst.GetVertex(t.c), interiorPoint) >= 0)
                    return false;
            }
            return true;
        }

        static DMesh3 appended(DMesh3 a, DMesh3 b)
        {
            var both = new DMesh3(a);
            MeshEditor.Append(both, b);
            return both;
        }

        // (#3278) for each triangle whether its edge-connected part has an edge with an odd number of valid faces; null if no part has one. part: the part of each valid triangle
        static bool[] find_open_parts(int nv, List<Index3i> tris, bool[] faceValid, out int[] part)
        {
            int nt = tris.Count;
            part = new int[nt];
            for (int t = 0; t < nt; ++t) part[t] = t;
            var edges = new Dictionary<long, (int tri, int count)>(PairKeys.Comparer);
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                for (int k = 0; k < 3; ++k) {
                    long key = edge_key(tris[t][k], tris[t][(k + 1) % 3]);
                    if (edges.TryGetValue(key, out var e)) {
                        dsu_union(part, e.tri, t);
                        edges[key] = (e.tri, e.count + 1);
                    } else {
                        edges[key] = (t, 1);
                    }
                }
            }
            bool any = false;
            var openRoot = new bool[nt];
            foreach (var e in edges.Values)
                if ((e.count & 1) != 0) {
                    openRoot[dsu_find(part, e.tri)] = true;
                    any = true;
                }
            if (!any) return null;
            var open = new bool[nt];
            for (int t = 0; t < nt; ++t) {
                part[t] = dsu_find(part, t);
                open[t] = openRoot[part[t]];
            }
            return open;
        }

        // the mesh of the valid triangles of the closed parts (null if there are none), and the box of each such part
        static DMesh3 collect_solids(Vector3d[] verts, List<Index3i> tris, bool[] faceValid, bool[] openPart, int[] part, out List<Index3i> solidTris, out List<AxisAlignedBox3d> bounds)
        {
            solidTris = new List<Index3i>();
            bounds = new List<AxisAlignedBox3d>();
            var mesh = DMesh3.WithoutNormals();
            var map = new Dictionary<int, int>();
            var boxOf = new Dictionary<int, int>();
            for (int t = 0; t < tris.Count; ++t) {
                if (!faceValid[t] || openPart[t]) continue;
                Index3i f = tris[t];
                solidTris.Add(f);
                if (!boxOf.TryGetValue(part[t], out int bi)) {
                    boxOf[part[t]] = bi = bounds.Count;
                    bounds.Add(AxisAlignedBox3d.Empty);
                }
                AxisAlignedBox3d box = bounds[bi];
                var g = new Index3i();
                for (int k = 0; k < 3; ++k) {
                    if (!map.TryGetValue(f[k], out int m)) map[f[k]] = m = mesh.AppendVertex(verts[f[k]]);
                    g[k] = m;
                    box.Contain(verts[f[k]]);
                }
                bounds[bi] = box;
                if (mesh.AppendTriangle(g) < 0)
                    mesh.AppendTriangle(mesh.AppendVertex(verts[f.a]), mesh.AppendVertex(verts[f.b]), mesh.AppendVertex(verts[f.c]));
            }
            return solidTris.Count > 0 ? mesh : null;
        }

        // appends the polyhedra of the open parts; with bounds only those whose box meets one of these boxes (one that lies outside every solid changes nothing in the inner operand)
        static void append_open_polyhedra(DMesh3 dst, List<byte> dstKinds, DMesh3 src, List<byte> srcKinds, List<AxisAlignedBox3d> bounds)
        {
            bool[] take = null;
            int[] root = null;
            if (bounds != null) {
                root = new int[src.MaxVertexID];
                for (int v = 0; v < root.Length; ++v) root[v] = v;
                foreach (Index3i t in src.Triangles()) { dsu_union(root, t.a, t.b); dsu_union(root, t.b, t.c); }
                var box = new AxisAlignedBox3d[root.Length];
                for (int v = 0; v < box.Length; ++v) box[v] = AxisAlignedBox3d.Empty;
                for (int v = 0; v < root.Length; ++v) { root[v] = dsu_find(root, v); box[root[v]].Contain(src.GetVertex(v)); }
                take = new bool[root.Length];
                for (int v = 0; v < root.Length; ++v)
                    for (int b = 0; root[v] == v && b < bounds.Count && !take[v]; ++b)
                        take[v] = bounds[b].Intersects(box[v]);
            }
            var map = new int[src.MaxVertexID];
            for (int v = 0; v < map.Length; ++v)
                map[v] = take == null || take[root[v]] ? dst.AppendVertex(src.GetVertex(v)) : -1;
            for (int t = 0; t < src.MaxTriangleID; ++t) {
                Index3i f = src.GetTriangle(t);
                if (map[f.a] < 0) continue;
                dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
                if (dstKinds != null) dstKinds.Add(srcKinds[t]);
            }
        }

        static long dir_edge_key(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        /// <summary>
        /// Returns the bounding-box midpoint along <paramref name="axis"/> if and only if subtracting it
        /// from every vertex coordinate along that axis is IEEE-754 exact (Knuth TwoDiff residual == 0 with finite
        /// intermediates), else 0.0. Always returns the midpoint when Sterbenz's Lemma holds (e.g. UTM coordinates),
        /// preserves exact dyadic centerings, is strictly 2^k scale-equivariant, and guarantees |workVerts| &lt; 4.
        /// </summary>
        internal static double ExactOriginAxis(IReadOnlyList<Vector3d> verts, int axis, double min, double max)
        {
            double mid = 0.5 * min + 0.5 * max;
            if (!(Math.Abs(mid) >= MinNormalShift) || !MathUtil.IsFinite(mid))
                return 0.0;
            for (int i = 0; i < verts.Count; ++i) {
                double a = verts[i][axis];
                double s = a - mid;
                double bb = s - a;
                double err = (a - (s - bb)) + (-mid - bb);
                // Any overflow or NaN in s, bb, or err yields err = NaN or +/-Infinity, for which err != 0.0 is true.
                if (err != 0.0)
                    return 0.0;
            }
            return mid;
        }

        static bool unscale_mesh(DMesh3 mesh, Vector3d origin, int scaleExp)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = origin + scale_vec(mesh.GetVertex(vid), scaleExp);
                if (!p.IsFinite)
                    return false;
                mesh.SetVertex(vid, p);
            }
            return true;
        }

        static Vector3d scale_vec(Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static int pow2_exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0); // 2^54
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }
    }
}
