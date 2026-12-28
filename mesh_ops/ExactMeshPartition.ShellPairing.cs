using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // pairing of half-edges into shells, shell nesting and cavity checks
    public sealed partial class ExactMeshPartition
    {
        // (the ties of the radial order go by the index in matTris; audit_rounded_orientations builds matTris in the order of the complex's
        // triangles, which build_complex_output appends in the same order, so the ties fall as in ExtractMaterial, which goes by the
        // Complex triangle id; no sheet has the same material on both sides, so neither adds a triangle twice)
        /// <summary>
        /// #2205: pairs the half-edges of one material's triangles as ExtractMaterial does (opposite runs at a valence-2 edge, the exact
        /// radial order at a non-manifold edge), but in one pass: where the sheets around an edge do not alternate (they went past each other in
        /// the rounding) some stay without a partner, which ExtractMaterial joins to give a closed mesh. Joins paired triangles in
        /// <paramref name="triParent"/> (when given), and returns the union-find over the triangle corners (3 t + slot) joined across each paired edge: the classes at a vertex are its fans.
        /// </summary>
        static int[] pair_material_edges(Vector3d[] pos, List<Index3i> matTris, int[] triParent)
        {
            return pair_material_edges(pos, null, matTris, triParent);
        }

        // (the pairing at a non-manifold edge: the rounded complex pairs by the radial order of its double positions (pos), the exact complex
        // by that of the exact points (exactPoints, pair_nonmanifold_exact_edge); one of the two is given)
        static int[] pair_material_edges(Vector3d[] pos, ExactComplexFans exactPoints, List<Index3i> matTris, int[] triParent)
        {
            int nT = matTris.Count;
            var cornerParent = new int[3 * nT];
            for (int i = 0; i < cornerParent.Length; ++i) cornerParent[i] = i;
            ExactMeshEdgeGroups.GroupEdges(nT, (t) => matTris[t], out long[] edgeKeys, out int[] edgeTri);
            var groupList = new List<int>();
            var pairs = new List<Index2i>();
            for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                long key = edgeKeys[g0];
                g1 = g0 + 1;
                while (g1 < edgeKeys.Length && edgeKeys[g1] == key) g1++;
                int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                groupList.Clear();
                for (int g = g0; g < g1; ++g)
                    if (groupList.Count == 0 || groupList[groupList.Count - 1] != edgeTri[g])
                        groupList.Add(edgeTri[g]);

                pairs.Clear();
                if (groupList.Count == 2) {
                    int ta = groupList[0], tb = groupList[1];
                    if (tri_runs(matTris[ta], u, v) != tri_runs(matTris[tb], u, v))
                        pairs.Add(new Index2i(ta, tb));
                } else if (groupList.Count > 2) {
                    if (exactPoints != null)
                        pair_nonmanifold_exact_edge(exactPoints, matTris, groupList, u, v, pairs);
                    else
                        pair_nonmanifold_shell_edge(pos, matTris, groupList, u, v, null, pairs);
                }
                for (int pi = 0; pi < pairs.Count; ++pi) {
                    int ta = pairs[pi].a, tb = pairs[pi].b;
                    if (triParent != null) uf_union(triParent, ta, tb);
                    uf_union(cornerParent, slot_of(matTris[ta], ta, u), slot_of(matTris[tb], tb, u));
                    uf_union(cornerParent, slot_of(matTris[ta], ta, v), slot_of(matTris[tb], tb, v));
                }
            }
            return cornerParent;
        }

        // a side by its ends, whichever comes first
        static long side_key(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }

        /// <summary>#2205: the vertices of <paramref name="matTris"/> with more than one fan, ascending (null when there is none).</summary>
        static List<int> vertex_fans(List<Index3i> matTris, int[] cornerParent)
        {
            int nT = matTris.Count;
            var fan = new Dictionary<int, int>();
            List<int> multi = null;
            for (int corner = 0; corner < 3 * nT; ++corner) {
                int vtx = matTris[corner / 3][corner % 3], root = uf_find(cornerParent, corner);
                if (!fan.TryGetValue(vtx, out int first)) fan[vtx] = root;
                else if (first != root) add_sorted_unique(multi ?? (multi = new List<int>()), vtx);
            }
            return multi;
        }

        /// <summary>#2205: the fans of <paramref name="matTris"/> at <paramref name="vtx"/>, each as the sorted ids of the other vertices of its
        /// triangles there, in the order of their smallest corner.</summary>
        /// <param name="corners">the corners of the triangles at the vertex, ascending (corners_at)</param>
        /// <param name="triangles">gets one triangle of each fan</param>
        static List<int[]> fan_neighbours(IReadOnlyList<Index3i> matTris, int[] cornerParent, int vtx, List<int> corners, List<int> triangles = null)
        {
            var rootIdx = new Dictionary<int, int>();
            var lists = new List<List<int>>();
            foreach (int corner in corners) {
                Index3i tt = matTris[corner / 3];
                int root = uf_find(cornerParent, corner);
                if (!rootIdx.TryGetValue(root, out int fi)) {
                    fi = lists.Count;
                    rootIdx[root] = fi;
                    lists.Add(new List<int>());
                    if (triangles != null) triangles.Add(corner / 3);
                }
                if (tt.a != vtx) add_sorted_unique(lists[fi], tt.a);
                if (tt.b != vtx) add_sorted_unique(lists[fi], tt.b);
                if (tt.c != vtx) add_sorted_unique(lists[fi], tt.c);
            }
            var fans = new List<int[]>(lists.Count);
            for (int i = 0; i < lists.Count; ++i) fans.Add(lists[i].ToArray());
            return fans;
        }

        /// <summary> the corners (3 t + slot, ascending) of the triangles at each of the vertices given, in one pass over the triangles </summary>
        static Dictionary<int, List<int>> corners_at(IReadOnlyList<Index3i> matTris, List<int> vertices)
        {
            var corners = new Dictionary<int, List<int>>(vertices.Count);
            foreach (int vtx in vertices) corners[vtx] = new List<int>();
            for (int i = 0; i < matTris.Count; ++i) {
                Index3i t = matTris[i];
                for (int k = 0; k < 3; ++k) {
                    // (a triangle that has a vertex twice counts once there)
                    if ((k > 0 && t[k] == t.a) || (k == 2 && t.c == t.b)) continue;
                    if (corners.TryGetValue(t[k], out List<int> at)) at.Add(3 * i + k);
                }
            }
            return corners;
        }

        /// <summary> Cells of the exact complex that a repair would have lost: their materials and boxes. </summary>
        internal sealed class LostCells
        {
            public readonly List<int> Materials = new List<int>();
            public readonly List<AxisAlignedBox3d> Boxes = new List<AxisAlignedBox3d>();

            public void Add(int material, AxisAlignedBox3d box)
            {
                Materials.Add(material);
                Boxes.Add(box);
            }
        }

        /// <summary>
        /// #2205: the fans per vertex of each material in the exact complex of a rounding (the global triangles of its sheets at the
        /// exact points as doubles, with the global vertex ids that the rounded complex keeps), computed per material on demand.
        /// </summary>
        internal sealed class ExactComplexFans
        {
            readonly ExactMeshArrangement arr;
            readonly IReadOnlyList<int> pointIds;
            readonly ExactPoint3[] points;
            readonly IReadOnlyList<Index3i> tris;
            readonly IReadOnlyList<int> sheets;
            readonly List<Index2i> sheetKeys;
            readonly Dictionary<int, Dictionary<int, List<int[]>>> byMaterial = new Dictionary<int, Dictionary<int, List<int[]>>>();
            readonly Dictionary<int, Dictionary<int, List<int>>> shellsByMaterial = new Dictionary<int, Dictionary<int, List<int>>>();
            readonly Dictionary<int, Dictionary<long, int>> sidesByMaterial = new Dictionary<int, Dictionary<long, int>>();

            HashSet<int> exactVertices;

            /// <summary>
            /// The vertices merged into each surviving vertex by the rounding (Policy R2's and the coupled escalation's MergedVerts: survivor
            /// id -> every id merged into it, transitively; null entries for the others; the array is read when a pinch is judged, so the
            /// coupled state's array, updated in place, is always current). Null: no merges.
            /// </summary>
            internal List<int>[] Merged;

            /// <summary>
            /// The vertex of the exact complex that each new vertex of a contact taken apart stands for (SpotCollapse.TryPart); null: none. Merged lists it, and
            /// what was merged into it, for the new vertex too.
            /// </summary>
            internal Dictionary<int, int> CopyOf;

            /// <summary>
            /// Set by the last step for its second run, with all steps, so every other result stays as it is. IsExactPinch then also knows a fan by its cell
            /// (fan_of_cell), and a side that a material has more than twice counts as a contact (HasSide).
            /// </summary>
            internal bool AllSteps;

            /// <param name="arr">the arrangement whose points the global vertex ids name (pointIds[g]), so the radial order at a non-manifold
            /// edge is decided on exact points</param>
            /// <param name="tris">the triangles of the exact complex, in global vertex ids</param>
            internal ExactComplexFans(ExactMeshArrangement arr, IReadOnlyList<int> pointIds, IReadOnlyList<Index3i> tris, IReadOnlyList<int> sheets, List<Index2i> sheetKeys)
            {
                this.arr = arr; this.pointIds = pointIds; this.tris = tris; this.sheets = sheets; this.sheetKeys = sheetKeys;
            }

            /// <param name="points">the exact point of each global vertex id</param>
            internal ExactComplexFans(ExactPoint3[] points, IReadOnlyList<Index3i> tris, IReadOnlyList<int> sheets, List<Index2i> sheetKeys)
            {
                this.points = points; this.tris = tris; this.sheets = sheets; this.sheetKeys = sheetKeys;
            }

            /// <summary> the exact point of a global vertex id </summary>
            internal ExactPoint3 Point(int g) => points != null ? points[g] : arr.Exact(pointIds[g]);

            internal static ExactComplexFans OfSheets(ExactMeshArrangement arr, IReadOnlyList<int> pointIds, List<Index3i>[] sheetGlobalTris, List<Index2i> sheetKeys)
            {
                var tris = new List<Index3i>();
                var sheets = new List<int>();
                for (int s = 0; s < sheetGlobalTris.Length; ++s) {
                    if (sheetGlobalTris[s] == null) continue;
                    foreach (Index3i t in sheetGlobalTris[s]) { tris.Add(t); sheets.Add(s); }
                }
                return new ExactComplexFans(arr, pointIds, tris, sheets, sheetKeys);
            }

            /// <summary> the fans of a material at each of its vertices in the exact complex, as fan_neighbours gives them </summary>
            internal Dictionary<int, List<int[]>> Of(int material)
            {
                if (byMaterial.TryGetValue(material, out Dictionary<int, List<int[]>> fans))
                    return fans;
                List<Index3i> matTris = triangles_of(material);
                int[] cornerParent = pair_material_edges(null, this, matTris, null);
                var vertices = new List<int>();
                var seen = new HashSet<int>();
                foreach (Index3i t in matTris) {
                    if (seen.Add(t.a)) vertices.Add(t.a);
                    if (seen.Add(t.b)) vertices.Add(t.b);
                    if (seen.Add(t.c)) vertices.Add(t.c);
                }
                fans = new Dictionary<int, List<int[]>>(vertices.Count);
                Dictionary<int, List<int>> corners = corners_at(matTris, vertices);
                foreach (int vtx in vertices)
                    fans[vtx] = fan_neighbours(matTris, cornerParent, vtx, corners[vtx]);
                byMaterial[material] = fans;
                return fans;
            }

            /// <summary>
            /// Whether the exact complex has a side of so many triangles of the material, between the two vertices or ones that were merged into them. Two walls of a
            /// material that run along one side are a contact (#2205) that its fans do not show: they can hang together across the side.
            /// </summary>
            internal bool HasSide(int material, int u, int v, int triangles)
            {
                if (!sidesByMaterial.TryGetValue(material, out Dictionary<long, int> sides)) {
                    List<Index3i> matTris = triangles_of(material);
                    sidesByMaterial[material] = sides = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                    foreach (Index3i t in matTris)
                        for (int k = 0; k < 3; ++k) {
                            long key = side_key(t[k], t[(k + 1) % 3]);
                            sides.TryGetValue(key, out int n);
                            sides[key] = n + 1;
                        }
                }
                foreach (int a in class_of(u))
                    foreach (int b in class_of(v))
                        if (sides.TryGetValue(side_key(a, b), out int n) && n >= triangles) return true;
                return false;
            }

            /// <summary>
            /// The sides of the material in the rounded complex with more than two of its triangles that the exact complex does not have (HasSide). Triangles with the
            /// same corners, seen from both sides, do not count: a wall that fell onto another one is a defect of its own.
            /// </summary>
            /// <param name="matTris">the triangles of the material, seen from outside of it</param>
            internal List<Index2i> SidesMade(int material, List<Index3i> matTris)
            {
                var number = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                var made = new List<Index2i>();
                foreach (Index3i t in matTris)
                    for (int k = 0; k < 3; ++k) {
                        int a = t[k], b = t[(k + 1) % 3];
                        long key = side_key(a, b);
                        number.TryGetValue(key, out int n);
                        number[key] = n + 1;
                        if (n == 2) made.Add(new Index2i(Math.Min(a, b), Math.Max(a, b)));
                    }
                if (made.Count == 0) return made;
                // the third corners of the triangles at each of these sides: 1 for one that runs along the side, -1 for one that runs back; walls: what is left of them
                var corners = new Dictionary<long, Dictionary<int, int>>(EdgeKeyComparer.Instance);
                var walls = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                foreach (Index2i s in made) corners[side_key(s.a, s.b)] = new Dictionary<int, int>();
                foreach (Index3i t in matTris)
                    for (int k = 0; k < 3; ++k) {
                        int a = t[k], b = t[(k + 1) % 3], c = t[(k + 2) % 3];
                        if (!corners.TryGetValue(side_key(a, b), out Dictionary<int, int> third)) continue;
                        third.TryGetValue(c, out int n);
                        int now = n + (a < b ? 1 : -1);
                        third[c] = now;
                        walls.TryGetValue(side_key(a, b), out int left);
                        walls[side_key(a, b)] = left + Math.Abs(now) - Math.Abs(n);
                    }
                var contacts = new List<Index2i>();
                foreach (Index2i s in made) {
                    int n = walls[side_key(s.a, s.b)];
                    if (n > 2 && !HasSide(material, s.a, s.b, n)) contacts.Add(s);
                }
                return contacts;
            }

            /// <summary>
            /// The sides that SidesMade finds for the materials of the rounded complex, as the audit lists them: two walls of a material meet along each, and not in the
            /// exact complex. Only triangles at a side with four or more of them can have one.
            /// </summary>
            internal List<(int[] Vertices, bool Shell)> AllSidesMade(Index3i[] roundedTris, int[] roundedSheets, List<Index2i> roundedKeys)
            {
                ExactMeshEdgeGroups.GroupEdges(roundedTris.Length, (t) => roundedTris[t], out long[] edgeKeys, out int[] edgeTri);
                var at = new bool[roundedTris.Length];
                for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                    g1 = g0 + 1;
                    while (g1 < edgeKeys.Length && edgeKeys[g1] == edgeKeys[g0]) g1++;
                    if (g1 - g0 < 4) continue;
                    for (int g = g0; g < g1; ++g) at[edgeTri[g]] = true;
                }
                var near = new List<int>();
                for (int t = 0; t < at.Length; ++t)
                    if (at[t]) near.Add(t);
                var places = new List<(int[] Vertices, bool Shell)>();
                var materials = new List<int>();
                foreach (int t in near) {
                    add_sorted_unique(materials, roundedKeys[roundedSheets[t]].a);
                    add_sorted_unique(materials, roundedKeys[roundedSheets[t]].b);
                }
                foreach (int m in materials) {
                    if (m <= 0) continue;
                    var matTris = new List<Index3i>();
                    foreach (int i in near) {
                        Index3i t = roundedTris[i];
                        Index2i key = roundedKeys[roundedSheets[i]];
                        if (key.a == m) matTris.Add(t);
                        else if (key.b == m) matTris.Add(new Index3i(t.a, t.c, t.b));
                    }
                    foreach (Index2i side in SidesMade(m, matTris)) places.Add((new[] { side.a, side.b }, false));
                }
                return places;
            }

            // a vertex and those merged into it
            List<int> class_of(int v)
            {
                var members = new List<int> { v };
                if (Merged != null && v < Merged.Length && Merged[v] != null)
                    foreach (int u in Merged[v]) members.Add(u);
                return members;
            }

            // the triangles of a material, seen from outside of it
            List<Index3i> triangles_of(int material) { return triangles_of(material, tris, sheets, sheetKeys); }

            static List<Index3i> triangles_of(int material, IReadOnlyList<Index3i> tris, IReadOnlyList<int> sheets, List<Index2i> sheetKeys)
            {
                var matTris = new List<Index3i>();
                for (int i = 0; i < tris.Count; ++i) {
                    Index2i sk = sheetKeys[sheets[i]];
                    Index3i t = tris[i];
                    if (sk.a == material) matTris.Add(t);
                    if (sk.b == material) matTris.Add(new Index3i(t.a, t.c, t.b));
                }
                return matTris;
            }

            // the shells of a material in the exact complex, by number, that each of its vertices lies on
            Dictionary<int, List<int>> shells_at(int material)
            {
                if (shellsByMaterial.TryGetValue(material, out Dictionary<int, List<int>> shells))
                    return shells;
                List<Index3i> matTris = triangles_of(material);
                int[] parent = ExactComplexFans.shells(null, this, matTris);
                shells = new Dictionary<int, List<int>>();
                for (int i = 0; i < parent.Length; ++i)
                    for (int k = 0; k < 3; ++k) {
                        if (!shells.TryGetValue(matTris[i][k], out List<int> at)) shells[matTris[i][k]] = at = new List<int>();
                        add_sorted_unique(at, uf_find(parent, i));
                    }
                shellsByMaterial[material] = shells;
                return shells;
            }

            /// <summary>
            /// Adds the shell of the exact complex, as (material, number), that a rounded triangle of the material comes from: all of its vertices do. Nothing
            /// if there is more than one such shell.
            /// </summary>
            internal void AddShellOf(int material, Index3i rounded, List<Index2i> found)
            {
                List<int> common = shells_of(material, rounded);
                if (common == null || common.Count != 1) return;
                var shell = new Index2i(material, common[0]);
                if (!found.Contains(shell)) found.Add(shell);
            }

            /// <summary> The box of a shell of the exact complex, given as AddShellOf does. </summary>
            internal AxisAlignedBox3d BoxOfShell(Index2i shell, Vector3d[] exactPos)
            {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                Dictionary<int, List<int>> at = shells_at(shell.a);
                foreach (Index3i t in triangles_of(shell.a))
                    for (int k = 0; k < 3; ++k)
                        if (at[t[k]].BinarySearch(shell.b) >= 0) box.Contain(exactPos[t[k]]);
                return box;
            }

            /// <summary>
            /// Whether every cell of the exact complex, a hollow included (a cell of material 0), still has a shell of its own in the rounded complex, with at
            /// least half of the area of its outer shell in triangles that can come from it, and no rounded shell has a quarter of the walls of two cells in
            /// triangles that can only come from these: then the two were joined, though one of them may have another part that is large enough. A rounded
            /// shell with a quarter of the walls of one cell is not taken for another cell, nor one that has triangles only of others. Without a triangle
            /// that can only come from this cell it must not have more volume either than the cell can gain within the bounds of its vertices (bounds): a cell
            /// that is lost was thin, the part of another one it was merged into need not be. A cell that loses less than a quarter to another one counts as
            /// still there. It does not matter what step did it. A shell around something else inside a cell needs no other one: what it holds is a cell
            /// itself, and two of them become one where two solids come to touch.
            /// </summary>
            /// <param name="lost">the box of the first cell without a shell of its own, and its material; stays empty if two cells were joined</param>
            internal bool KeepsCells(Vector3d[] pos, Vector3d[] exactPos, double[] bounds, IReadOnlyList<Index3i> rounded, IReadOnlyList<int> roundedSheets, List<Index2i> roundedKeys,
                LostCells lost = null)
            {
                var materials = new List<int>();
                foreach (Index2i key in sheetKeys) {
                    if (key.a >= 0) add_sorted_unique(materials, key.a);
                    if (key.b >= 0) add_sorted_unique(materials, key.b);
                }
                foreach (int m in materials)
                    if (!keeps_cells(m, pos, exactPos, bounds, rounded, roundedSheets, roundedKeys, lost)) return false;
                return true;
            }

            bool keeps_cells(int m, Vector3d[] pos, Vector3d[] exactPos, double[] bounds, IReadOnlyList<Index3i> rounded, IReadOnlyList<int> roundedSheets, List<Index2i> roundedKeys,
                LostCells lost)
            {
                List<Index3i> exact = triangles_of(m, tris, sheets, sheetKeys);
                ShellsOf cells = shells_with_size(exact, shells(null, this, exact), exactPos, bounds, true);
                List<Index3i> now = triangles_of(m, rounded, roundedSheets, roundedKeys);
                int[] nowShell = shells(pos, null, now);
                ShellsOf nowCells = shells_with_size(now, nowShell, pos, bounds, false);
                var isCell = new HashSet<int>();
                foreach (int r in nowCells.Cells) isCell.Add(r);
                // the area of each rounded cell that can come from each exact one
                // (only: in triangles that can come from no other one, claimed: the rounded cells with such triangles; met: the rounded cells with an area)
                var claimed = new HashSet<int>();
                var met = new Dictionary<int, List<int>>();
                var from = new Dictionary<int, Dictionary<int, double>>();
                var only = new Dictionary<int, Dictionary<int, double>>();
                foreach (int s in cells.Cells) {
                    met[s] = new List<int>();
                    from[s] = new Dictionary<int, double>();
                    only[s] = new Dictionary<int, double>();
                }
                for (int i = 0; i < now.Count; ++i) {
                    int r = uf_find(nowShell, i);
                    if (!isCell.Contains(r)) continue;
                    List<int> common = shells_of(m, now[i]);
                    if (common == null) continue;
                    foreach (int s in common) {
                        if (!from.ContainsKey(s)) continue;
                        if (!from[s].TryGetValue(r, out double area)) met[s].Add(r);
                        from[s][r] = area + area_normal(pos, now[i]).Length;
                        if (common.Count > 1) continue;
                        claimed.Add(r);
                        only[s].TryGetValue(r, out area);
                        only[s][r] = area + area_normal(pos, now[i]).Length;
                    }
                }
                // the exact cell that a rounded one has a quarter of the walls of
                var mostly = new Dictionary<int, int>();
                foreach (int s in cells.Cells)
                    foreach (int r in met[s]) {
                        if (!only[s].TryGetValue(r, out double area) || 4 * area < cells.Size[s].Area2) continue;
                        if (mostly.ContainsKey(r)) return false;
                        mostly[r] = s;
                    }
                var candidates = new Dictionary<int, List<int>>();
                foreach (int s in cells.Cells) {
                    candidates[s] = new List<int>();
                    foreach (int r in met[s])
                        if (2 * from[s][r] >= cells.Size[s].Area2 && (!mostly.TryGetValue(r, out int o) || o == s)
                            && (only[s].ContainsKey(r) || (!claimed.Contains(r) && nowCells.Net(r).CanComeFrom(cells.Net(s)))))
                            candidates[s].Add(r);
                }
                // a rounded cell for each exact one, by augmenting paths
                var taken = new Dictionary<int, int>();
                foreach (int s in cells.Cells) {
                    if (take(s, candidates, taken, new HashSet<int>())) continue;
                    lost?.Add(m, cells.box_of(s));
                    return false;
                }
                return true;
            }

            // twice the area of shells, six times their volume, and the largest bound of their vertices
            internal struct CellSize
            {
                public double Area2, Volume6, Bound;

                public static CellSize Of(List<Index3i> shell, Vector3d[] pos, double[] bounds)
                {
                    var size = new CellSize();
                    Vector3d origin = pos[shell[0].a];
                    foreach (Index3i t in shell) {
                        Vector3d n = area_normal(pos, t);
                        size.Area2 += n.Length;
                        size.Volume6 += n.Dot(pos[t.a] - origin);
                        for (int k = 0; k < 3; ++k) size.Bound = MathUtil.MaxExact(size.Bound, bounds[t[k]]);
                    }
                    return size;
                }

                public void Add(CellSize o)
                {
                    Area2 += o.Area2;
                    Volume6 += o.Volume6;
                    Bound = MathUtil.MaxExact(Bound, o.Bound);
                }

                // whether a cell of the size s can become one of this size if no wall of it moves further than the bound. The volume it gains is at most the bound
                // times the area on the way; both areas together, and twice that, leave room for walls that grow
                public bool CanComeFrom(CellSize s)
                {
                    return Volume6 - s.Volume6 <= 6 * MathUtil.MaxExact(Bound, s.Bound) * (Area2 + s.Area2);
                }
            }

            // the shells of a material, by the number of one of their triangles; Cells: those around a cell of it, in their order. The others are around something else
            // inside a cell: their volume is negative
            internal class ShellsOf
            {
                public Vector3d[] Pos;
                public ExactComplexFans Exact;    // the complex whose points decide what lies in what; null: Pos
                public List<int> Cells = new List<int>(), Others = new List<int>();
                public Dictionary<int, List<Index3i>> Tris = new Dictionary<int, List<Index3i>>();
                public Dictionary<int, CellSize> Size = new Dictionary<int, CellSize>();
                Dictionary<int, CellSize> net;
                readonly Dictionary<int, ShellWalls> walls = new Dictionary<int, ShellWalls>();

                // the size of a cell without what it holds
                public CellSize Net(int s)
                {
                    if (net == null) {
                        net = new Dictionary<int, CellSize>();
                        var boxes = new Dictionary<int, AxisAlignedBox3d>();
                        foreach (int c in Cells) { net[c] = Size[c]; boxes[c] = box_of(c); }
                        foreach (int z in Others) {
                            // the innermost cell around it. Of two cells around it one lies in the other (their volumes can be the same double)
                            boxes[z] = box_of(z);
                            int around = -1;
                            foreach (int c in Cells)
                                if (is_inside(z, c, boxes) && (around < 0 || is_inside(c, around, boxes))) around = c;
                            if (around < 0) continue;
                            CellSize size = net[around];
                            size.Add(Size[z]);
                            net[around] = size;
                        }
                    }
                    return net[s];
                }

                // (rounding keeps the order of coordinates, so the boxes of the rounded points say nothing wrong about the exact ones)
                bool is_inside(int s, int c, Dictionary<int, AxisAlignedBox3d> boxes)
                {
                    if (!box_contains(boxes[c], boxes[s].Min) || !box_contains(boxes[c], boxes[s].Max)) return false;
                    if (!walls.TryGetValue(c, out ShellWalls of)) walls[c] = of = new ShellWalls(Pos, Tris[c]);
                    return Exact != null ? Exact.shell_is_inside(Tris[s], of, Pos) : shell_is_inside_other_exact(Pos, Tris[s], of, boxes[c]);
                }

                public AxisAlignedBox3d box_of(int s)
                {
                    AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                    foreach (Index3i t in Tris[s])
                        for (int k = 0; k < 3; ++k) box.Contain(Pos[t[k]]);
                    return box;
                }
            }

            // the shells of a material (matTris, shell), and their size at the points given; exact: the sign of their volume and what lies in what at the exact points
            // (pos: these rounded), else at pos
            internal ShellsOf shells_with_size(List<Index3i> matTris, int[] shell, Vector3d[] pos, double[] bounds, bool exact)
            {
                var of = new ShellsOf { Pos = pos, Exact = exact ? this : null };
                var all = new List<int>();
                for (int i = 0; i < matTris.Count; ++i) {
                    int s = uf_find(shell, i);
                    if (!of.Tris.TryGetValue(s, out List<Index3i> part)) { of.Tris[s] = part = new List<Index3i>(); all.Add(s); }
                    part.Add(matTris[i]);
                }
                foreach (int s in all) {
                    int sign = exact ? volume_sign(of.Tris[s]) : exact_volume_sign_of_tris(pos, of.Tris[s], out _);
                    (sign > 0 ? of.Cells : of.Others).Add(s);
                    of.Size[s] = CellSize.Of(of.Tris[s], pos, bounds);
                }
                return of;
            }

            // the sign of the volume in a shell of the exact complex
            int volume_sign(List<Index3i> shell)
            {
                var points = new Dictionary<int, ExactPoint3>();
                var used = new List<int>();
                foreach (Index3i t in shell)
                    for (int k = 0; k < 3; ++k) {
                        if (points.ContainsKey(t[k])) continue;
                        points[t[k]] = Point(t[k]);
                        used.Add(t[k]);
                    }
                return exact_shell_volume_sign(points, used, shell[0].a, shell, false);
            }

            // shell_is_inside_other_exact at the exact points (pos: these rounded). At the rounded ones a corner that is closer to a wall than the rounding can
            // lie on the other side of it
            internal bool shell_is_inside(List<Index3i> inner, ShellWalls outer, Vector3d[] pos)
            {
                foreach (Index3i t in inner)
                    for (int k = 0; k < 3; ++k) {
                        if (outer.Corners.Contains(t[k])) continue;
                        int parity = ray_parity(Point(t[k]), new AxisAlignedBox3d(pos[t[k]]), outer, pos);
                        if (parity >= 0) return parity == 1;
                    }
                // (shells that touch at all corners)
                foreach (Index3i t in inner) {
                    ExactPoint3 a = Point(t.a), b = Point(t.b), c = Point(t.c);
                    BigInteger wa = b.W * c.W, wb = a.W * c.W, wc = a.W * b.W;
                    ExactPoint3 centre = ExactPoint3.CreateUnreduced(
                        a.X * wa + b.X * wb + c.X * wc, a.Y * wa + b.Y * wb + c.Y * wc, a.Z * wa + b.Z * wb + c.Z * wc, 3 * a.W * wa);
                    int parity = ray_parity(centre, box_of(t, pos), outer, pos);
                    if (parity >= 0) return parity == 1;
                }
                return false;
            }

            // the number of walls of a closed shell in the direction (1, 0, 0) from p, modulo 2; about: a box with p rounded in it.
            // (rounding keeps the order of coordinates: the ray misses all walls whose rounded boxes lie beside about, or before it)
            // Where the ray meets an edge, all walls at it lie before p or all behind it, and there is an even number of them. So it does not matter on which side
            // of the edge the ray goes past, if they all get the same answer. p must not lie on the shell: it gives -1 for most points in a wall that is not
            // parallel to the ray, but not for all, and none in a parallel one. (In the exact complex a corner of one shell is on another one only if it is
            // a corner of that one too)
            int ray_parity(ExactPoint3 p, AxisAlignedBox3d about, ShellWalls shell, Vector3d[] pos)
            {
                int parity = 0;
                double low = about.Min.z, high = about.Max.z;
                foreach (int i in shell.AheadOf(about)) {
                    Index3i t = shell.Tris[i];
                    bool a = is_above(t.a, p, low, high, pos), b = is_above(t.b, p, low, high, pos), c = is_above(t.c, p, low, high, pos);
                    if (a == b && b == c) continue;
                    if ((a != b && edge_is_beside(t.a, t.b, b, p)) ^ (b != c && edge_is_beside(t.b, t.c, c, p)) ^ (c != a && edge_is_beside(t.c, t.a, a, p))) {
                        ExactPoint3 pa = Point(t.a), pb = Point(t.b), pc = Point(t.c);
                        int side = exact_orient3d(pa, pb, pc, p);
                        if (side == 0) return -1;
                        if (side != ExactLimbSigns.Orient2(pa, pb, pc, 1, 2)) parity ^= 1;
                    }
                }
                return parity;
            }

            // whether the vertex v is above p in z
            bool is_above(int v, ExactPoint3 p, double low, double high, Vector3d[] pos)
            {
                if (pos[v].z > high) return true;
                if (pos[v].z < low) return false;
                ExactPoint3 q = Point(v);
                return q.Z * p.W > p.Z * q.W;
            }

            // whether the edge u, v passes p at a larger y, seen along x (up: v is above p and u is not, else the other way round)
            bool edge_is_beside(int u, int v, bool up, ExactPoint3 p)
            {
                int side = ExactLimbSigns.Orient2(Point(u), Point(v), p, 1, 2);
                return up ? side > 0 : side < 0;
            }

            static bool take(int s, Dictionary<int, List<int>> candidates, Dictionary<int, int> taken, HashSet<int> seen)
            {
                foreach (int r in candidates[s]) {
                    if (!seen.Add(r)) continue;
                    if (!taken.TryGetValue(r, out int other) || take(other, candidates, taken, seen)) {
                        taken[r] = s;
                        return true;
                    }
                }
                return false;
            }

            static int[] shells(Vector3d[] pos, ExactComplexFans exact, List<Index3i> matTris)
            {
                var parent = new int[matTris.Count];
                for (int i = 0; i < parent.Length; ++i) parent[i] = i;
                pair_material_edges(pos, exact, matTris, parent);
                return parent;
            }

            // whether the exact complex has the vertex, or one that was merged into it, on any material
            bool is_exact_vertex(int v)
            {
                if (exactVertices == null) {
                    exactVertices = new HashSet<int>();
                    for (int i = 0; i < tris.Count; ++i)
                        for (int k = 0; k < 3; ++k) exactVertices.Add(tris[i][k]);
                }
                if (exactVertices.Contains(v)) return true;
                if (Merged != null && v < Merged.Length && Merged[v] != null)
                    foreach (int u in Merged[v])
                        if (exactVertices.Contains(u)) return true;
                return false;
            }

            // the shells of the exact complex that all vertices of a rounded triangle of the material can come from; null if its vertices say nothing
            List<int> shells_of(int material, Index3i rounded)
            {
                Dictionary<int, List<int>> shells = shells_at(material);
                List<int> common = null;
                for (int k = 0; k < 3; ++k) {
                    int v = rounded[k];
                    var at = new List<int>();
                    if (shells.TryGetValue(v, out List<int> of))
                        foreach (int s in of) add_sorted_unique(at, s);
                    if (Merged != null && v < Merged.Length && Merged[v] != null)
                        foreach (int u in Merged[v])
                            if (shells.TryGetValue(u, out of))
                                foreach (int s in of) add_sorted_unique(at, s);
                    // (a vertex that the rounding made says nothing; one that the exact complex has elsewhere only: the triangle is from none of them)
                    if (at.Count == 0 && !is_exact_vertex(v)) continue;
                    if (common == null) { common = at; continue; }
                    var both = new List<int>();
                    foreach (int s in common) if (at.Contains(s)) both.Add(s);
                    common = both;
                }
                return common;
            }

            /// <summary> the surviving vertex of each merged one (to be built again for each audit: the coupled state's array changes in place) </summary>
            internal Dictionary<int, int> MergedInto()
            {
                var into = new Dictionary<int, int>();
                if (Merged != null)
                    for (int keep = 0; keep < Merged.Length; ++keep)
                        if (Merged[keep] != null && (CopyOf == null || !CopyOf.ContainsKey(keep)))
                            foreach (int drop in Merged[keep]) into[drop] = keep;
                return into;
            }

            // the exact fan that alone has each vertex (mapped to its survivor, into) at an exact vertex; -1 for a vertex of two exact fans
            static Dictionary<int, int> owners(List<int[]> fansAt, Dictionary<int, int> into)
            {
                var owner = new Dictionary<int, int>();
                for (int j = 0; j < fansAt.Count; ++j)
                    foreach (int w in fansAt[j]) {
                        int sw = into.TryGetValue(w, out int k) ? k : w;
                        if (!owner.TryGetValue(sw, out int o)) owner[sw] = j;
                        else if (o != j) owner[sw] = -1;
                    }
                return owner;
            }

            /// <summary>
            /// The rounded fans of the material at the vertex (their other vertices, as fan_neighbours gives them) that the rounding parted: groups of indices
            /// of fans that come from one exact fan there, so they belong to one cell of the exact complex. Two fans do if each has a vertex that only
            /// this exact fan has, and not the same one (they can share an edge). Only fans of different pieces count.
            /// </summary>
            /// <param name="piece">the piece of the material that each fan is on</param>
            /// <param name="into">MergedInto</param>
            internal List<List<int>> PartedFans(int material, int vtx, List<int[]> fans, List<int> piece, Dictionary<int, int> into)
            {
                Dictionary<int, List<int[]>> exactByVertex = Of(material);
                var members = new List<int> { vtx };
                if (Merged != null && vtx < Merged.Length && Merged[vtx] != null)
                    foreach (int x in Merged[vtx]) members.Add(x);
                var parted = new List<List<int>>();
                foreach (int member in members) {
                    if (!exactByVertex.TryGetValue(member, out List<int[]> fansAt)) continue;
                    Dictionary<int, int> owner = owners(fansAt, into);
                    // the rounded fans with a vertex of each exact fan, and that vertex (-1: more than one)
                    var from = new List<Index2i>[fansAt.Count];
                    for (int i = 0; i < fans.Count; ++i)
                        foreach (int x in fans[i]) {
                            if (!owner.TryGetValue(x, out int o) || o < 0) continue;
                            List<Index2i> of = from[o] ?? (from[o] = new List<Index2i>());
                            if (of.Count > 0 && of[of.Count - 1].a == i) of[of.Count - 1] = new Index2i(i, -1);
                            else of.Add(new Index2i(i, x));
                        }
                    foreach (List<Index2i> of in from) {
                        if (of == null) continue;
                        // (those with a partner are all of one group: two of them without a link have the same single vertex, and then the partner of one
                        // is a partner of the other, or on its piece)
                        var group = new List<int>();
                        foreach (Index2i f in of)
                            foreach (Index2i g in of)
                                if (piece[f.a] != piece[g.a] && (f.b < 0 || f.b != g.b)) { group.Add(f.a); break; }
                        if (group.Count > 0) parted.Add(group);
                    }
                }
                return parted;
            }

            /// <summary>
            /// Whether the pinch of <paramref name="material"/> at <paramref name="vtx"/> of the rounded complex, with the fans
            /// <paramref name="roundedFans"/> (fan_neighbours), is one the exact complex has: for one exact vertex of vtx's merge class, every
            /// rounded fan comes from its own exact fan there. A rounded fan comes from an exact fan when it has a vertex that only that exact
            /// fan has there, and none that only another one has; the exact ids are mapped to their survivors (the rounding keeps the global
            /// ids of the vertices it does not merge; the Stage 1 repair moves or removes only vertices inside a sheet, and new vertices match
            /// nothing). A vertex of two exact fans (an edge pinch) credits neither; a rounded fan with only such vertices comes from an exact fan
            /// with the same vertices (cells of a grid that touch along several edges at one vertex), else from none, as one with vertices of
            /// two exact fans (glued together by the rounding). Two rounded fans from one exact fan, a rounded fan from
            /// none, or fans from two exact vertices that the rounding merged are a contact the rounding made (conservative: refused rather
            /// than called clean). With AllSteps a fan also comes from the only exact fan there of its cell (fan_of_cell).
            /// </summary>
            /// <param name="into">MergedInto, for several calls</param>
            internal bool IsExactPinch(int material, int vtx, List<int[]> roundedFans, Dictionary<int, int> into = null)
            {
                into = into ?? MergedInto();
                roundedFans = without_copies(roundedFans, into);
                Dictionary<int, List<int[]>> exactByVertex = Of(material);
                var classMembers = new List<int> { vtx };
                if (Merged != null && vtx < Merged.Length && Merged[vtx] != null)
                    for (int k = 0; k < Merged[vtx].Count; ++k) classMembers.Add(Merged[vtx][k]);
                // one exact vertex of the class must have all the contacts: fans of two different exact vertices that the rounding merged
                // were not in contact before (the merge made the pinch)
                foreach (int member in classMembers) {
                    if (!exactByVertex.TryGetValue(member, out List<int[]> fansAt)) continue;
                    Dictionary<int, int> owner = owners(fansAt, into);
                    var used = new bool[fansAt.Count];
                    bool all = true;
                    List<int[]> unowned = null;
                    for (int i = 0; i < roundedFans.Count && all; ++i) {
                        int from = -1;
                        foreach (int x in roundedFans[i]) {
                            if (!owner.TryGetValue(x, out int o) || o < 0) continue;
                            if (from < 0) from = o;
                            else if (from != o) { from = -1; break; }
                        }
                        // a fan with an exclusive vertex can come from one exact fan only (one with those of two: no exact fan has its vertices, below)
                        if (from < 0) (unowned ?? (unowned = new List<int[]>())).Add(roundedFans[i]);
                        else if (used[from]) all = false;
                        else used[from] = true;
                    }
                    // a fan without an exclusive vertex: from an exact fan with the same vertices (equal ones are interchangeable, so the first free one)
                    for (int i = 0; unowned != null && i < unowned.Count && all; ++i) {
                        int from = 0;
                        while (from < fansAt.Count && (used[from] || !same_vertices(unowned[i], fansAt[from], into))) ++from;
                        if (from == fansAt.Count) from = fan_of_cell(material, vtx, unowned[i], fansAt, owner);
                        if (from < 0 || used[from]) all = false;
                        else used[from] = true;
                    }
                    if (all)
                        return true;
                }
                return false;
            }

            // the fans with the vertex that each copy stands for in its place
            List<int[]> without_copies(List<int[]> fans, Dictionary<int, int> into)
            {
                if (CopyOf == null) return fans;
                var all = new List<int[]>(fans.Count);
                foreach (int[] fan in fans) {
                    var now = new List<int>(fan.Length);
                    foreach (int x in fan)
                        add_sorted_unique(now, !CopyOf.TryGetValue(x, out int v) ? x : into.TryGetValue(v, out int k) ? k : v);
                    all.Add(now.ToArray());
                }
                return all;
            }

            // The exact fan at a vertex that a rounded fan without a vertex of its own there comes from, known by its cell; -1: none for certain. The repair of a
            // sheet can replace the one vertex that only this fan had, by an edge flip or a collapse next to the contact. The fan then has another vertex of the
            // exact complex that lies on one shell of the material alone, and all of its vertices from there lie on this shell. Of the exact fans at the vertex
            // exactly one may be on it. Nothing may have been merged into the vertex: a fan of the same cell could have come from there. And a vertex that was merged
            // into one of the fan's counts like it: the fan can come from the cell of either.
            int fan_of_cell(int material, int vtx, int[] rounded, List<int[]> fansAt, Dictionary<int, int> owner)
            {
                if (!AllSteps || (Merged != null && vtx < Merged.Length && Merged[vtx] != null)) return -1;
                Dictionary<int, List<int>> at = shells_at(material);
                int shell = -1;
                foreach (int x in rounded)
                    if (at.TryGetValue(x, out List<int> on) && on.Count == 1) shell = on[0];
                if (shell < 0) return -1;
                foreach (int x in rounded) {
                    // (one with a vertex that only another fan has: glued together)
                    if (owner.TryGetValue(x, out int o) && o >= 0) return -1;
                    foreach (int u in class_of(x))
                        if (at.TryGetValue(u, out List<int> on) && on.BinarySearch(shell) < 0) return -1;
                }
                int from = -1;
                for (int j = 0; j < fansAt.Count; ++j) {
                    bool all = true;
                    foreach (int w in fansAt[j]) all &= at[w].BinarySearch(shell) >= 0;
                    if (!all) continue;
                    if (from >= 0) return -1;
                    from = j;
                }
                return from;
            }

            // whether the vertices of an exact fan, each replaced by the one it was merged into, are those of a rounded fan (sorted, as fan_neighbours gives them)
            static bool same_vertices(int[] rounded, int[] exact, Dictionary<int, int> into)
            {
                var mapped = new List<int>(exact.Length);
                foreach (int w in exact)
                    add_sorted_unique(mapped, into.TryGetValue(w, out int k) ? k : w);
                if (mapped.Count != rounded.Length) return false;
                for (int i = 0; i < rounded.Length; ++i)
                    if (mapped[i] != rounded[i]) return false;
                return true;
            }
        }

        /// <summary>
        /// #2203: sorts the correctly nested cavity shells of one material (nested in an odd number of its shells, of the expected
        /// negative exact volume) by what ExtractMaterial and MeshRobustRepair.NotCleanReason make of them.
        /// - touching: the cavity shares a vertex of the complex with a shell that contains it. The extraction splits that vertex into
        ///   two at one position, a contact ("self-intersections"). The exact partition is valid there, as at an edge contact (which the
        ///   radial pairing joins into one shell, so it never gets here) and at a pinch between cells: the #2205 decision of the owner
        ///   keeps such exact contacts as valid output. They are returned for thin-cell absorption only. Decided on the vertex ids, so exactly.
        /// - unclean: the other cavities when the floating-point nesting test of NotCleanReason
        ///   (MeshPostRepairCleanup.FindInvertedComponents: interior samples and winding numbers) cannot see them nested, as one thinner
        ///   than the ulp of its coordinates ("inside-out components"). The test runs once per material, on all its shells, separated where
        ///   they touch each other or themselves (build_manifold, as ExtractMaterial but in one pass; it nests a touching cavity, also a sub-ulp one), so no
        ///   tolerance of its own enters. It answers for the material, not per shell: when it
        ///   fires, every non-touching cavity is returned, and also when the separated copy is not closed (refused rather than called clean).
        /// Both lists are in ascending shell order.
        /// </summary>
        internal static void cavities_not_clean_after_extraction(Vector3d[] pos, List<List<Index3i>> shells, List<(int Shell, List<int> Enclosers)> cavities,
            out List<int> unclean, out List<int> touchingShells)
        {
            unclean = new List<int>();
            touchingShells = new List<int>();
            var isTouching = new bool[shells.Count];
            int remaining = 0;
            for (int ci = 0; ci < cavities.Count; ++ci) {
                var cav = cavities[ci];
                var cavityVerts = new HashSet<int>();
                foreach (Index3i t in shells[cav.Shell]) {
                    cavityVerts.Add(t.a); cavityVerts.Add(t.b); cavityVerts.Add(t.c);
                }
                bool touches = false;
                foreach (int o in cav.Enclosers) {
                    foreach (Index3i t in shells[o])
                        if (cavityVerts.Contains(t.a) || cavityVerts.Contains(t.b) || cavityVerts.Contains(t.c)) {
                            touches = true;
                            break;
                        }
                    if (touches) break;
                }
                if (touches) {
                    isTouching[cav.Shell] = true;
                    touchingShells.Add(cav.Shell);
                } else
                    remaining++;
            }
            if (remaining == 0)
                return;
            // all shells of the material, separated where they touch as ExtractMaterial separates them, in the order of the shell list (deterministic)
            var corners = new NTMesh3();
            var map = new Dictionary<int, int>();
            var tris = new List<Index3i>();
            for (int k = 0; k < shells.Count; ++k)
                foreach (Index3i t in shells[k])
                    tris.Add(new Index3i(shell_corner(corners, map, pos, t.a), shell_corner(corners, map, pos, t.b), shell_corner(corners, map, pos, t.c)));
            // (one pass: sheets that do not alternate around an edge went past each other in the rounding. The copy then stays open and is reported)
            DMesh3 mesh = build_manifold(corners, tris, onePass: true);
            bool fires = !mesh.IsClosed() || (gs.MeshRobustRepair.FindDefects(mesh, false) & gs.MeshRobustRepair.Defects.InsideOutComponents) != 0;
            if (!fires)
                return;
            for (int ci = 0; ci < cavities.Count; ++ci)
                if (!isTouching[cavities[ci].Shell])
                    unclean.Add(cavities[ci].Shell);
        }

        static int shell_corner(NTMesh3 corners, Dictionary<int, int> map, Vector3d[] pos, int v)
        {
            if (!map.TryGetValue(v, out int id)) {
                id = corners.AppendVertex(pos[v]);
                map[v] = id;
            }
            return id;
        }

        static int exact_volume_sign_of_tris(Vector3d[] pos, List<Index3i> tris, out AxisAlignedBox3d box)
        {
            box = AxisAlignedBox3d.Empty;
            int nT = tris.Count;
            if (nT == 0) return 0;

            var localMap = new Dictionary<int, int>(nT);
            var localVerts = new List<Vector3d>(nT);
            var corners = new int[3 * nT];
            for (int i = 0; i < nT; ++i) {
                Index3i t = tris[i];
                for (int k = 0; k < 3; ++k) {
                    int gv = k == 0 ? t.a : (k == 1 ? t.b : t.c);
                    int lv;
                    if (!localMap.TryGetValue(gv, out lv)) {
                        lv = localVerts.Count;
                        localMap[gv] = lv;
                        Vector3d p = pos[gv];
                        localVerts.Add(p);
                        box.Contain(p);
                    }
                    corners[3 * i + k] = lv;
                }
            }
            var xyz = new double[3 * localVerts.Count];
            for (int i = 0; i < localVerts.Count; ++i) {
                Vector3d p = localVerts[i];
                xyz[3 * i] = p.x;
                xyz[3 * i + 1] = p.y;
                xyz[3 * i + 2] = p.z;
            }
            return ExactPredicates.VolumeSign(xyz, corners);
        }

        // Exact nesting test: tests whether closed shell inner lies strictly inside closed shell outer using
        // ExactRayTriangle.RayHitPerturbedDirection from a vertex of inner that is not one of outer, or the exact barycentre of a triangle of inner.
        internal static bool shell_is_inside_other_exact(Vector3d[] pos, List<Index3i> inner, ShellWalls outer, AxisAlignedBox3d outerBox)
        {
            // First try a vertex of inner not in outer; fallback to triangle centroids if all vertices of inner touch outer.
            var seen = new HashSet<int>();
            for (int i = 0; i < inner.Count; ++i) {
                Index3i t = inner[i];
                for (int k = 0; k < 3; ++k) {
                    int gv = k == 0 ? t.a : (k == 1 ? t.b : t.c);
                    if (!seen.Add(gv) || outer.Corners.Contains(gv)) continue;
                    Vector3d p = pos[gv];
                    if (!box_contains(outerBox, p))
                        return false;
                    int parity;
                    if (try_exact_ray_parity(pos, p, outer, out parity))
                        return (parity & 1) == 1;
                }
            }
            // (cells that touch at all their corners. The barycentre is taken exactly: rounded to doubles it can lie on the other side of a surface
            // that is closer than the rounding)
            for (int i = 0; i < inner.Count; ++i) {
                int parity;
                if (try_exact_barycentre_ray_parity(pos, inner[i], outer, out parity))
                    return (parity & 1) == 1;
            }
            // no triangle of inner has its barycentre off outer's surface (inner lies on outer): not strictly inside
            return false;
        }

        /// <summary>
        /// The triangles of a closed shell or a material, for many questions whether something lies inside: what all of them need is made once.
        /// </summary>
        internal sealed class ShellWalls
        {
            // building the tree takes about as long as this many scans of all triangles
            const int ScansBeforeTree = 100;

            readonly Vector3d[] pos;
            public readonly List<Index3i> Tris;
            readonly List<int> ahead = new List<int>();
            HashSet<int> corners;
            TriangleBoxTree tree;
            int scans;

            internal bool HasTree => tree != null;

            public ShellWalls(Vector3d[] pos, List<Index3i> tris)
            {
                this.pos = pos;
                Tris = tris;
            }

            public HashSet<int> Corners {
                get {
                    if (corners == null) {
                        corners = new HashSet<int>();
                        foreach (Index3i t in Tris)
                            for (int k = 0; k < 3; ++k) corners.Add(t[k]);
                    }
                    return corners;
                }
            }

            /// <summary>
            /// The triangles (indices into Tris) whose boxes meet about, or lie behind it seen along x: a ray in the direction (1, 0, 0) from a point in about misses
            /// all others. The list is used again by the next call.
            /// </summary>
            public List<int> AheadOf(AxisAlignedBox3d about)
            {
                ahead.Clear();
                if (tree == null && scans++ == ScansBeforeTree) tree = build_tri_tree(pos, Tris.ToArray());
                if (tree != null) {
                    about.Max.x = double.PositiveInfinity;
                    tree.Query(about, ahead);
                    return ahead;
                }
                for (int i = 0; i < Tris.Count; ++i) {
                    Vector3d a = pos[Tris[i].a], b = pos[Tris[i].b], c = pos[Tris[i].c];
                    if (!((a.y < about.Min.y && b.y < about.Min.y && c.y < about.Min.y) || (a.y > about.Max.y && b.y > about.Max.y && c.y > about.Max.y)
                            || (a.z < about.Min.z && b.z < about.Min.z && c.z < about.Min.z) || (a.z > about.Max.z && b.z > about.Max.z && c.z > about.Max.z)
                            || (a.x < about.Min.x && b.x < about.Min.x && c.x < about.Min.x)))
                        ahead.Add(i);
                }
                return ahead;
            }
        }

        static AxisAlignedBox3d box_of(Index3i t, Vector3d[] pos)
        {
            var box = new AxisAlignedBox3d(pos[t.a]);
            box.Contain(pos[t.b]);
            box.Contain(pos[t.c]);
            return box;
        }

        static bool try_exact_ray_parity(Vector3d[] pos, Vector3d origin, ShellWalls shell, out int hits)
        {
            Vector3d dir = new Vector3d(1, 0, 0);
            hits = 0;
            foreach (int i in shell.AheadOf(new AxisAlignedBox3d(origin))) {
                Index3i t = shell.Tris[i];
                int r = ExactRayTriangle.RayHitPerturbedDirection(origin, dir, pos[t.a], pos[t.b], pos[t.c]);
                if (r == ExactRayTriangle.AtOrigin)
                    return false;
                if (r == ExactRayTriangle.Ahead)
                    hits++;
            }
            return true;
        }

        // ---- pairing of the sheets that meet at a non-manifold edge, by their exact angular order around it. One routine for the rounded complex (the
        // parts of ExtractMaterial and of ToleranceBandBoolean, the audit) and for the exact points of the unrounded one: they differ only in the signs

        // The sheets around an edge pu -> pv, each given by the third corner of its triangle: on doubles, or (ExactOpp given) on exact points
        struct EdgeSheets
        {
            public Vector3d Pu, Pv;
            public Vector3d[] Opp;
            public ExactPoint3 ExactPu, ExactPv;
            public ExactPoint3[] ExactOpp;

            // sign(((pv - pu) x (opp[i] - pu)) . (opp[j] - pu)): positive if sheet j lies less than half a turn after sheet i, counterclockwise around pu -> pv
            public int Turn(int i, int j)
            {
                return ExactOpp != null ? exact_orient3d(ExactPu, ExactPv, ExactOpp[i], ExactOpp[j]) : ExactPredicates.Orient3d(Pu, Pv, Opp[i], Opp[j]);
            }

            // the orientation of pu, pv, opp[i] seen along an axis, 0 if they are collinear there (the sign convention per axis cancels where two are compared)
            public int SideAlongAxis(int i, int axis)
            {
                return ExactOpp != null ? exact_orient_axis(ExactPu, ExactPv, ExactOpp[i], axis)
                    : ExactPredicates.Orient2d(drop_axis(Pu, axis), drop_axis(Pv, axis), drop_axis(Opp[i], axis));
            }

            static Vector2d drop_axis(Vector3d p, int axis)
            {
                if (axis == 0) return new Vector2d(p.y, p.z);
                if (axis == 1) return new Vector2d(p.z, p.x);
                return new Vector2d(p.x, p.y);
            }
        }

        // the corner of t that is neither u nor v
        static int opposite(Index3i t, int u, int v) { return t.a ^ t.b ^ t.c ^ u ^ v; }

        // pair_sheets on rounded coordinates, those of the vertices of complex or of pos; the edge is directed by its coordinates, not by its ids
        static void pair_sheets_on_doubles(NTMesh3 complex, Vector3d[] pos, List<Index3i> tris, List<int> list, int u, int v, List<Index2i> outPairs, bool onePass)
        {
            Vector3d pu = complex != null ? complex.GetVertex(u) : pos[u], pv = complex != null ? complex.GetVertex(v) : pos[v];
            if (compare_vec(pu, pv) > 0) {
                int tmp = u; u = v; v = tmp;
                Vector3d tv = pu; pu = pv; pv = tv;
            }
            var sheets = new EdgeSheets { Pu = pu, Pv = pv, Opp = new Vector3d[list.Count] };
            for (int i = 0; i < list.Count; ++i) {
                int o = opposite(tris[list[i]], u, v);
                sheets.Opp[i] = complex != null ? complex.GetVertex(o) : pos[o];
            }
            pair_sheets(ref sheets, tris, list, u, v, outPairs, onePass);
        }

        /// <summary>
        /// Sorts the triangles <paramref name="list"/> around the edge u -> v and adds to <paramref name="outPairs"/> each one that runs u -> v with the one
        /// before it, if that runs v -> u. Without <paramref name="onePass"/> the triangles that are left are paired in the same way until none can be.
        /// </summary>
        static void pair_sheets(ref EdgeSheets sheets, List<Index3i> tris, List<int> list, int u, int v, List<Index2i> outPairs, bool onePass)
        {
            int n = list.Count;
            int[] ord = radial_sheet_order(ref sheets, list);
            for (int left = n, before = n + 1; left < before && left > 1 && !(onePass && before == n); ) {
                before = left;
                var used = new bool[left];
                for (int k = 0; k < left; ++k) {
                    int prev = (k - 1 + left) % left;
                    int ta = list[ord[k]], tb = list[ord[prev]];
                    if (tri_runs(tris[ta], u, v) && !tri_runs(tris[tb], u, v)) {
                        outPairs.Add(new Index2i(ta, tb));
                        used[k] = true; used[prev] = true;
                    }
                }
                left = 0;
                for (int k = 0; k < before; ++k)
                    if (!used[k]) ord[left++] = ord[k];
            }
        }

        // The sheets in counterclockwise order around pu -> pv; sheets at one angle go by their triangle ids
        static int[] radial_sheet_order(ref EdgeSheets sheets, List<int> list)
        {
            int n = list.Count;

            // the reference is the first sheet that is not collinear with the edge, with an axis along which that shows
            int refIdx = 0, projAxis = 2, refSide = 0;
            for (int ri = 0; ri < n && refSide == 0; ++ri) {
                for (int ax = 0; ax < 3; ++ax) {
                    int s = sheets.SideAlongAxis(ri, ax);
                    if (s != 0) { refIdx = ri; projAxis = ax; refSide = s; break; }
                }
            }

            // half-plane class relative to the reference: 0 the same half-plane, 1 less than half a turn after it, 2 opposite, 3 more than half a turn
            var half = new int[n];
            for (int i = 0; i < n; ++i) {
                if (i == refIdx) { half[i] = 0; continue; }
                int o = sheets.Turn(refIdx, i);
                if (o > 0) half[i] = 1;
                else if (o < 0) half[i] = 3;
                else half[i] = (sheets.SideAlongAxis(i, projAxis) * refSide >= 0) ? 0 : 2;      // coplanar with the reference
            }

            // the order is total (sheets at one angle go by their ids), so every way of sorting gives the same one
            var ord = new int[n];
            for (int i = 0; i < n; ++i) {
                int lo = 0, hi = i;
                while (lo < hi) {
                    int mid = (lo + hi) / 2;
                    if (comes_before(ref sheets, list, half, i, ord[mid])) hi = mid; else lo = mid + 1;
                }
                for (int k = i; k > lo; --k) ord[k] = ord[k - 1];
                ord[lo] = i;
            }
            return ord;
        }

        static bool comes_before(ref EdgeSheets sheets, List<int> list, int[] half, int a, int b)
        {
            if (half[a] != half[b]) return half[a] < half[b];
            if ((half[a] & 1) == 1) {
                int o = sheets.Turn(a, b);
                if (o != 0) return o > 0;
            }
            return list[a] < list[b];
        }

        // Pairs the sheets around an edge on the rounded coordinates, once, and joins the paired triangles in triParent (if given)
        internal static void pair_nonmanifold_shell_edge(Vector3d[] pos, List<Index3i> tris, List<int> list, int u, int v, int[] triParent, List<Index2i> pairsOut = null)
        {
            if (pairsOut == null)
                pairsOut = new List<Index2i>(list.Count / 2);
            int first = pairsOut.Count;
            pair_sheets_on_doubles(null, pos, tris, list, u, v, pairsOut, onePass: true);
            for (int i = first; triParent != null && i < pairsOut.Count; ++i)
                uf_union(triParent, pairsOut[i].a, pairsOut[i].b);
        }

        /// <summary>
        /// #2205: the pairing of <see cref="pair_nonmanifold_shell_edge"/> at a non-manifold edge of the exact complex, decided on the exact points
        /// (homogeneous 4 x 4 determinants; along an axis the one with the fourth point pu + e_axis). The edge is directed by ascending global id and ties go by the triangle order, so the pairing depends only on the
        /// exact geometry and the ids.
        /// </summary>
        internal static void pair_nonmanifold_exact_edge(ExactComplexFans exact, List<Index3i> tris, List<int> list, int u, int v, List<Index2i> pairsOut)
        {
            if (u > v) { int tmp = u; u = v; v = tmp; }
            var sheets = new EdgeSheets { ExactPu = exact.Point(u), ExactPv = exact.Point(v), ExactOpp = new ExactPoint3[list.Count] };
            for (int i = 0; i < list.Count; ++i)
                sheets.ExactOpp[i] = exact.Point(opposite(tris[list[i]], u, v));
            pair_sheets(ref sheets, tris, list, u, v, pairsOut, onePass: true);
        }

        // ExactPredicates.Orient3d(a, b, c, d) = sign(((b - a) x (c - a)) . (d - a)) of exact points: the homogeneous Det4 of the rows a, b,
        // c, d is -((b - a) x (c - a)) . (d - a) times the (positive) weights
        internal static int exact_orient3d(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 d)
        {
            return -ExactLimbSigns.Det4(a, b, c, d);
        }

        // the orientation of a, b, c seen along the axis: exact_orient3d(a, b, c, a + e_axis)
        static int exact_orient_axis(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, int axis)
        {
            ExactPoint3 d = ExactPoint3.CreateUnreduced(
                axis == 0 ? a.X + a.W : a.X, axis == 1 ? a.Y + a.W : a.Y, axis == 2 ? a.Z + a.W : a.Z, a.W);
            return exact_orient3d(a, b, c, d);
        }

        static bool shares_all_three(Index3i a, Index3i b)
        {
            int a0, a1, a2, b0, b1, b2;
            sort3(a.a, a.b, a.c, out a0, out a1, out a2);
            sort3(b.a, b.b, b.c, out b0, out b1, out b2);
            return a0 == b0 && a1 == b1 && a2 == b2;
        }

        static int compare_sheet_key(Index2i a, Index2i b)
        {
            int c = a.a.CompareTo(b.a);
            return c != 0 ? c : a.b.CompareTo(b.b);
        }
    }
}
