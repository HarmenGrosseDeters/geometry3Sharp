using System;
using System.Collections.Generic;

namespace g3
{
    // the last step of the rounding, for a complex that still has defects: tiny places where several walls meet, and flat layers (#3982)
    public sealed partial class ExactMeshPartition
    {
        // the rounds over the defects left; a round without a step ends it
        const int MaxSpotRounds = 8;
        // more vertices than this in the ball: no tiny place, and the checks would take long
        const int MaxSpotVertices = 256;

        // the pairs of triangles that all rounds together may compare: a constant, and more for each triangle. Scenes that came out clean needed up to 224,000
        // pairs (321 triangles); where hundreds of defects lie in one place without a cure, the search ends here
        const long MaxSpotPairs = 4000000, MaxSpotPairsPerTriangle = 1000;

        // how many contacts (pinches) a step may make for each other defect that it removes, less one: a contact has a step of its own (TryCut)
        const int SpotDefectWeight = 4;

        // a layer up to so many units in the last digit thick may go to a neighbour, as in AbsorbThinCells
        const int MaxFlatUlps = 4;

        TinySpots lastSpots;

        /// <summary>
        /// A rounded complex with defects, and the last steps for them, in rounds with an audit of the whole complex after each: layers that the rounding made
        /// flat go to a neighbour (fill_flat_pieces, TryCut), tiny places where several walls meet are drawn together (SpotCollapse).
        /// </summary>
        internal sealed class TinySpots
        {
            public ExactMeshPartition Owner;
            public Vector3d[] Pos, OrigPos;
            public int[] VComp;
            public double[] CompMaxAbs, CompDiag, SheetFloor;
            public ExactComplexFans Fans;
            public Index3i[] Tris;
            public int[] Sheets;
            public TriangleProvenance[] Prov;
            public List<Index2i> SheetKeys;
            public List<int> Degenerate;
            public List<Index2i> Crossing;
            public List<SharedThreeHit> Double;
            public List<(int[] Vertices, bool Shell)> Places;
            public int Steps, FilledPieces, TouchingCavities;
            // how far the pieces that went to a neighbour moved the walls at each vertex
            internal double[] Shift;
            // the pairs of triangles compared, and how many may be (0: from the number of triangles)
            internal long Pairs, MaxPairs;

            /// <summary> Whether the complex passes all audits after the steps; the lists above are its lists then. The arrays given are not written to. </summary>
            public bool TryClean()
            {
                SheetKeys = new List<Index2i>(SheetKeys);
                Fans.Merged = Fans.Merged != null ? (List<int>[])Fans.Merged.Clone() : new List<int>[Pos.Length];
                Tris = (Index3i[])Tris.Clone();
                Sheets = (int[])Sheets.Clone();
                Prov = Prov != null ? (TriangleProvenance[])Prov.Clone() : null;
                Shift = new double[Pos.Length];
                if (MaxPairs == 0) MaxPairs = MaxSpotPairs + MaxSpotPairsPerTriangle * Tris.Length;
                for (int round = 0; round < MaxSpotRounds; ++round) {
                    int filled = fill_flat_pieces();
                    var spots = new SpotCollapse {
                        Owner = Owner, Pos = Pos, OrigPos = OrigPos, VComp = VComp, CompMaxAbs = CompMaxAbs, CompDiag = CompDiag,
                        Tris = Tris, Sheets = Sheets, Prov = Prov, SheetKeys = SheetKeys, Merged = Fans.Merged, Fans = Fans, Shift = Shift, Pairs = Pairs
                    };
                    spots.Prepare();
                    draw_all(spots);
                    Pairs = spots.Pairs;
                    if (spots.Steps + filled == 0 || is_cancelled()) return false;

                    Steps += spots.Steps;
                    FilledPieces += filled;
                    spots.Compact(out Tris, out Sheets, out Prov);
                    if (Audit())
                        return Fans.KeepsCells(Pos, OrigPos, Tris, Sheets, SheetKeys)
                            && audit_cross_material_nesting(Pos, Tris, Sheets, SheetKeys)
                            && (SheetFloor == null || !below_area_floor(Pos, Tris, Sheets, VComp, CompDiag, floors_of_added_sheets(SheetFloor, SheetKeys)));
                }
                return false;
            }

            /// <summary> Lists the defects of the complex. True if there are none. </summary>
            internal bool Audit()
            {
                audit_global(Pos, Tris, Sheets, SheetKeys, VComp, CompDiag, out Degenerate, out Crossing, out Double);
                Places = new List<(int[] Vertices, bool Shell)>();
                audit_rounded_orientations(Pos, Tris, Sheets, SheetKeys, Fans, out List<int> inverted, out List<AxisAlignedBox3d> shells,
                    out _, out List<AxisAlignedBox3d> touching, out List<AxisAlignedBox3d> pinches, Places);
                TouchingCavities = touching.Count;
                return Degenerate.Count + Crossing.Count + Double.Count + shells.Count + pinches.Count == 0;
            }

            // A piece of a material that the rounding cut off from the rest of it and that has no thickness: often its two sides have different triangles, so
            // they do not cancel. It goes to the material with which it has the largest wall, without moving a vertex: that wall goes, and the
            // others become walls of that material, so all boundaries stay closed. The triangles that go get sheet -1. A whole cell of the exact partition
            // stays: the piece and another one must come from one fan of the exact complex at their contact.
            int fill_flat_pieces()
            {
                var materials = new List<int>();
                foreach (Index2i key in SheetKeys) {
                    add_sorted_unique(materials, key.a);
                    add_sorted_unique(materials, key.b);
                }
                Dictionary<int, int> into = Fans.MergedInto();
                int filled = 0;
                foreach (int m in materials) {
                    if (m < 0) continue;
                    // the triangles of material m, seen from outside of it
                    var ids = new List<int>();
                    var matTris = new List<Index3i>();
                    for (int i = 0; i < Tris.Length; ++i) {
                        if (Sheets[i] < 0) continue;      // (gone with a piece of an earlier material)
                        Index2i key = SheetKeys[Sheets[i]];
                        if (key.a != m && key.b != m) continue;
                        ids.Add(i);
                        matTris.Add(key.a == m ? Tris[i] : new Index3i(Tris[i].a, Tris[i].c, Tris[i].b));
                    }
                    var parent = new int[ids.Count];
                    for (int i = 0; i < parent.Length; ++i) parent[i] = i;
                    int[] corners = pair_material_edges(Pos, matTris, parent);
                    List<int> contacts = vertex_fans(matTris, corners);
                    if (contacts == null) continue;
                    if (is_cancelled()) return filled;

                    var pieces = new Dictionary<int, List<int>>();
                    for (int i = 0; i < parent.Length; ++i) {
                        int r = uf_find(parent, i);
                        if (!pieces.TryGetValue(r, out List<int> piece)) pieces[r] = piece = new List<int>();
                        piece.Add(i);
                    }
                    if (pieces.Count < 2) continue;
                    // the pieces that the rounding cut off, joined with the others of the same exact cell
                    var cut = new List<int>();
                    var cell = new int[parent.Length];
                    for (int i = 0; i < cell.Length; ++i) cell[i] = i;
                    Dictionary<int, List<int>> at = corners_at(matTris, contacts);
                    foreach (int contact in contacts) {
                        List<int[]> fans = fan_neighbours(matTris, corners, contact, at[contact]);
                        // (in the order of the fans)
                        var fanPiece = new List<int>();
                        var fanRoots = new List<int>();
                        foreach (int c in at[contact]) {
                            if (fanRoots.Contains(uf_find(corners, c))) continue;
                            fanRoots.Add(uf_find(corners, c));
                            fanPiece.Add(uf_find(parent, c / 3));
                        }
                        for (int i = 0; i < fans.Count; ++i)
                            for (int j = 0; j < fans.Count; ++j)
                                if (fanPiece[i] != fanPiece[j] && Fans.FromOneFan(m, contact, fans[i], fans[j], into)) {
                                    add_sorted_unique(cut, fanPiece[i]);
                                    uf_union(cell, fanPiece[i], fanPiece[j]);
                                }
                    }
                    // (the piece of each cell with the largest area stays, whatever it looks like)
                    var stays = new Dictionary<int, int>();
                    var most = new Dictionary<int, double>();
                    foreach (int r in cut) {
                        double area = 0;
                        foreach (int i in pieces[r]) area += area_normal(Pos, matTris[i]).Length;
                        int c = uf_find(cell, r);
                        if (stays.ContainsKey(c) && !(area > most[c])) continue;
                        stays[c] = r;
                        most[c] = area;
                    }
                    foreach (int r in cut) {
                        List<Index3i> piece = pieces[r].ConvertAll(i => matTris[i]);
                        if (stays[uf_find(cell, r)] == r || !is_closed(piece) || !is_thin(piece, OrigPos, VComp, CompMaxAbs)
                            || !Owner.is_flat(piece, Pos, OrigPos, VComp, CompMaxAbs, CompDiag, Fans.Merged, Shift, out _, out double extent)) continue;
                        fill(pieces[r], ids, matTris, m);
                        add_shift(Shift, piece, extent);
                        ++filled;
                    }
                }
                return filled;
            }

            // whether every edge of the triangles runs as often one way as the other
            static bool is_closed(List<Index3i> piece)
            {
                var runs = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                int open = 0;
                foreach (Index3i t in piece)
                    for (int k = 0; k < 3; ++k) {
                        int a = t[k], b = t[(k + 1) % 3];
                        long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                        runs.TryGetValue(key, out int n);
                        if (n == 0) ++open;
                        n += a < b ? 1 : -1;
                        if (n == 0) --open;
                        runs[key] = n;
                    }
                return open == 0;
            }

            // gives a piece of material m to the material with the largest wall to it
            void fill(List<int> piece, List<int> ids, List<Index3i> matTris, int m)
            {
                var others = new List<int>();
                foreach (int i in piece) add_sorted_unique(others, other_side(ids[i], m));
                int to = others[0];
                double most = -1;
                foreach (int o in others) {
                    double area = 0;
                    foreach (int i in piece)
                        if (other_side(ids[i], m) == o)
                            area += area_normal(Pos, matTris[i]).Length;
                    if (area > most) { most = area; to = o; }
                }
                foreach (int i in piece) {
                    int t = ids[i], o = other_side(t, m);
                    if (o == to) Sheets[t] = -1;
                    else set_wall(Tris, Sheets, Prov, SheetKeys, t, matTris[i], to, o);
                }
            }

            int other_side(int t, int m)
            {
                Index2i key = SheetKeys[Sheets[t]];
                return key.a == m ? key.b : key.a;
            }

            void draw_all(SpotCollapse spots)
            {
                var seeds = new List<(int[] Vertices, bool Shell)>();
                foreach (int t in Degenerate) seeds.Add((new[] { Tris[t].a, Tris[t].b, Tris[t].c }, false));
                foreach (SharedThreeHit hit in Double) seeds.Add((new[] { hit.A, hit.B, hit.C }, false));
                foreach (Index2i pair in Crossing) {
                    Index3i a = Tris[pair.a], b = Tris[pair.b];
                    seeds.Add((new[] { a.a, a.b, a.c, b.a, b.b, b.c }, false));
                }
                // (from here on: a material may touch itself at the first vertex, and a cut there is tried first. At the seeds above a cut
                // first can leave the crossing: SolidFractureTests.SeedsOnACircle_ThroughTheTipOfACavity_AreMovedWhereNeeded)
                int places = seeds.Count;
                foreach (var place in Places) seeds.Add(place);
                for (int i = 0; i < seeds.Count; ++i) {
                    if (is_over(spots)) return;
                    if (i < places || !spots.TryCut(seeds[i].Vertices[0])) spots.TryDraw(seeds[i].Vertices, seeds[i].Shell);
                }
            }

            bool is_over(SpotCollapse spots)
            {
                return spots.Pairs > MaxPairs || is_cancelled();
            }

            bool is_cancelled() { return Owner.Cancellation.IsCancellationRequested; }
        }

        // whether the triangles lie between two parallel planes (normal: theirs, extent: their distance, in the rounded complex) so close that the walls
        // there, moved onto each other, are still within the displacement bound of every vertex. shift: how far such steps moved the walls at a vertex before
        internal bool is_flat(List<Index3i> piece, Vector3d[] pos, Vector3d[] origPos, int[] vComp, double[] compMaxAbs, double[] compDiag, List<int>[] merged, double[] shift,
            out Vector3d normal, out double extent)
        {
            normal = Vector3d.Zero;
            extent = 0;
            double largest = 0;
            foreach (Index3i t in piece) {
                Vector3d n = area_normal(pos, t);
                if (n.LengthSquared > largest) { largest = n.LengthSquared; normal = n; }
            }
            // (triangles without area only)
            if (!(largest > 0)) return false;
            normal *= 1 / Math.Sqrt(largest);
            Vector3d origin = pos[piece[0].a];
            double low = 0, high = 0, before = 0;
            foreach (Index3i t in piece)
                for (int k = 0; k < 3; ++k) {
                    double h = normal.Dot(pos[t[k]] - origin);
                    low = MathUtil.MinExact(low, h);
                    high = MathUtil.MaxExact(high, h);
                    before = MathUtil.MaxExact(before, shift[t[k]]);
                }
            extent = high - low;
            foreach (Index3i t in piece)
                for (int k = 0; k < 3; ++k)
                    if (!(moved(t[k], pos[t[k]], origPos, merged) + before + extent <= vert_d2_bound(t[k], vComp, compMaxAbs, compDiag))) return false;
            return true;
        }

        // how far a vertex at a place, or one of those merged into it, is from its exact place
        static double moved(int v, Vector3d at, Vector3d[] origPos, List<int>[] merged)
        {
            double d = at.Distance(origPos[v]);
            if (merged[v] != null)
                foreach (int u in merged[v]) d = MathUtil.MaxExact(d, at.Distance(origPos[u]));
            return d;
        }

        // whether a closed piece is, at the exact places of its vertices, at most 4 ulp thick on average (twice the volume over the area): what the rounding
        // pressed flat can be a real layer. The ulp is that of the largest coordinate of the component. AbsorbThinCells, which takes whole cells, takes the
        // cell's own one and a certified bound; here the exact places are rounded to doubles, which can be 1.5 ulp off, and no cell goes (KeepsCells)
        internal static bool is_thin(List<Index3i> piece, Vector3d[] origPos, int[] vComp, double[] compMaxAbs)
        {
            Vector3d origin = origPos[piece[0].a];
            double volume6 = 0, area2 = 0, maxAbs = 0;
            foreach (Index3i t in piece) {
                volume6 += (origPos[t.a] - origin).Dot((origPos[t.b] - origin).Cross(origPos[t.c] - origin));
                area2 += area_normal(origPos, t).Length;
                maxAbs = MathUtil.MaxExact(maxAbs, compMaxAbs[vComp[t.a]]);
            }
            // 2 * (volume6 / 6) / (area2 / 2)
            return area2 > 0 && Math.Abs(volume6) * 2 <= 3 * MaxFlatUlps * ulp_exact(maxAbs) * area2;
        }

        // twice the area of a triangle along its normal
        static Vector3d area_normal(Vector3d[] pos, Index3i t)
        {
            return (pos[t.b] - pos[t.a]).Cross(pos[t.c] - pos[t.a]);
        }

        // the walls of the piece moved by its extent, on top of what they moved before
        internal static void add_shift(double[] shift, List<Index3i> piece, double extent)
        {
            double most = 0;
            foreach (Index3i t in piece)
                for (int k = 0; k < 3; ++k) most = MathUtil.MaxExact(most, shift[t[k]]);
            foreach (Index3i t in piece)
                for (int k = 0; k < 3; ++k) shift[t[k]] = most + extent;
        }

        // makes triangle t the wall between two materials, given with its normal away from the material behind it
        // (a wall names the larger material first, with the normal away from it)
        static void set_wall(Index3i[] tris, int[] sheets, TriangleProvenance[] prov, List<Index2i> sheetKeys, int t, Index3i seen, int behind, int before)
        {
            if (behind < before) seen = new Index3i(seen.a, seen.c, seen.b);
            if (!tri_runs(tris[t], seen.a, seen.b)) {
                tris[t] = seen;
                if (prov != null) prov[t].Reversed = !prov[t].Reversed;
            }
            sheets[t] = sheet_of(sheetKeys, Math.Max(behind, before), Math.Min(behind, before));
        }

        // the sheet between two materials, the larger one first; a new one if there is none
        static int sheet_of(List<Index2i> sheetKeys, int larger, int smaller)
        {
            var wall = new Index2i(larger, smaller);
            int sheet = sheetKeys.IndexOf(wall);
            if (sheet >= 0) return sheet;
            sheetKeys.Add(wall);
            return sheetKeys.Count - 1;
        }

        // sheetFloor (area_floor_diags) for the walls that SpotCollapse added: the largest one of the walls of their two materials
        internal static double[] floors_of_added_sheets(double[] sheetFloor, List<Index2i> sheetKeys)
        {
            var floors = new double[sheetKeys.Count];
            for (int s = 0; s < floors.Length; ++s) {
                if (s < sheetFloor.Length) { floors[s] = sheetFloor[s]; continue; }
                Index2i key = sheetKeys[s];
                for (int o = 0; o < sheetFloor.Length; ++o)
                    if (borders(sheetKeys[o], key.a) || (key.b > 0 && borders(sheetKeys[o], key.b)))
                        floors[s] = MathUtil.MaxExact(floors[s], sheetFloor[o]);
            }
            return floors;
        }

        static bool borders(Index2i sheet, int material) { return sheet.a == material || sheet.b == material; }

        /// <summary>
        /// The defects that Policy R2 leaves are mostly triangles, or whole small cells, whose corners all lie where several walls meet, and walls that fell
        /// onto each other. No edge there can go alone (the link condition of a wall fails). This step draws all vertices in a ball together into one of them:
        /// triangles that lose a corner go, and of the triangles with the same three corners only their net wall stays (net_wall). The boundary of every
        /// material is mapped as a cycle, so it stays closed whatever the ball holds. The ball grows from the size of the defect to the displacement bound of
        /// the rounding (within_orig_bounds). A step is kept if there are fewer defects around it than before: degenerate triangles, crossings, double
        /// triangles, and pinches that the exact complex does not have (#2205), and if no cell or hollow of the exact complex goes with it (loses_shell):
        /// that is AbsorbThinCells. The audits of the whole complex follow as before.
        /// </summary>
        internal sealed class SpotCollapse
        {
            public ExactMeshPartition Owner;
            public Vector3d[] Pos, OrigPos;
            public int[] VComp;
            public double[] CompMaxAbs, CompDiag;
            public Index3i[] Tris;
            public int[] Sheets;
            public TriangleProvenance[] Prov;
            public List<Index2i> SheetKeys;
            public List<int>[] Merged;
            public ExactComplexFans Fans;
            public double[] Shift;
            public int Steps;
            // the pairs of triangles compared so far
            public long Pairs;

            // the step under way (begin)
            List<int> stepTris;
            readonly List<int> around = new List<int>();
            List<Index3i> oldTris;
            List<int> oldSheets;
            List<TriangleProvenance> oldProv;
            List<List<int>> oldLists;
            List<Index2i> oldShells;
            int oldSize, oldKeys;
            double diag;
            // the balls that did not help since the last step that did
            readonly List<List<int>> failed = new List<List<int>>();

            bool[] dead;
            List<int>[] vertTris;
            TriangleBoxTree tree;   // without the caps of TryCut: a step that hits one shows in the next audit
            int size;               // the triangles in use, dead ones too (the arrays can be longer)
            readonly List<int> query = new List<int>();
            readonly PairOrder blockers = new PairOrder();
            readonly List<Index3i> nearIdx = new List<Index3i>();
            readonly List<Triangle3d> nearTri = new List<Triangle3d>(), incTri = new List<Triangle3d>();
            readonly List<AxisAlignedBox3d> nearBox = new List<AxisAlignedBox3d>(), incBox = new List<AxisAlignedBox3d>();
            readonly List<bool> incDegenerate = new List<bool>();

            public void Prepare()
            {
                dead = new bool[Tris.Length];
                vertTris = build_vert_tris(Pos.Length, Tris);
                for (int i = 0; i < dead.Length; ++i) {
                    if (Sheets[i] >= 0) continue;
                    dead[i] = true;
                    for (int k = 0; k < 3; ++k) vertTris[Tris[i][k]].Remove(i);
                }
                size = Tris.Length;
                // (padded by the displacement bound, so it holds for every step)
                tree = Owner.build_padded_tri_tree(Pos, OrigPos, VComp, CompMaxAbs, CompDiag, Tris);
            }

            /// <summary> the triangles left, for the audits of the whole complex </summary>
            public void Compact(out Index3i[] tris, out int[] sheets, out TriangleProvenance[] prov)
            {
                int n = 0;
                for (int i = 0; i < size; ++i) if (!dead[i]) ++n;
                tris = new Index3i[n];
                sheets = new int[n];
                prov = Prov != null ? new TriangleProvenance[n] : null;
                n = 0;
                for (int i = 0; i < size; ++i) {
                    if (dead[i]) continue;
                    tris[n] = Tris[i];
                    sheets[n] = Sheets[i];
                    if (prov != null) prov[n] = Prov[i];
                    ++n;
                }
            }

            /// <summary> Draws the place of a defect together, with the smallest ball that helps. </summary>
            /// <param name="seed">the vertices of the defect</param>
            /// <param name="shell">the defect is a small shell with these vertices that is turned over, eg a part that the rounding cut off: a step that removes it is kept if it makes nothing worse</param>
            public bool TryDraw(int[] seed, bool shell)
            {
                int center = closest_vertex(seed, out double radius);
                if (center < 0) return false;
                double bound = Owner.vert_d2_bound(center, VComp, CompMaxAbs, CompDiag);
                double least = ulp_exact(CompMaxAbs[VComp[center]]);
                int before = 1;
                for (; radius <= bound; radius = radius < least ? least : 2 * radius) {
                    List<int> ball = vertices_in_ball(center, radius);
                    if (ball.Count == before) continue;
                    if (ball.Count > MaxSpotVertices) return false;
                    before = ball.Count;
                    // (the defects of one place have mostly the same balls)
                    if (!shell && has_failed(ball)) continue;
                    if (!try_ball(ball, shell ? seed : null, out bool tooFar)) {
                        if (tooFar) return false;
                        if (!shell) failed.Add(ball);
                        continue;
                    }
                    ++Steps;
                    return true;
                }
                return false;
            }

            /// <summary>
            /// At a contact of a material with itself that the rounding made: cuts the material at the ring around one of its fans there, if that fan is flat
            /// (is_flat), and gives the part that is cut off, which has no thickness, to a neighbour. The cut is a cap over the ring. No vertex moves.
            /// </summary>
            public bool TryCut(int v)
            {
                if (!is_live(v)) return false;
                var materials = new List<int>();
                foreach (int t in vertTris[v]) {
                    add_sorted_unique(materials, SheetKeys[Sheets[t]].a);
                    add_sorted_unique(materials, SheetKeys[Sheets[t]].b);
                }
                foreach (int m in materials) {
                    if (m < 0) continue;
                    var ids = new List<int>();
                    var matTris = new List<Index3i>();
                    foreach (int t in vertTris[v]) {
                        Index2i key = SheetKeys[Sheets[t]];
                        if (key.a != m && key.b != m) continue;
                        ids.Add(t);
                        // (seen from outside of the material, v first)
                        Index3i s = key.a == m ? Tris[t] : new Index3i(Tris[t].a, Tris[t].c, Tris[t].b);
                        matTris.Add(s.a == v ? s : s.b == v ? new Index3i(s.b, s.c, s.a) : new Index3i(s.c, s.a, s.b));
                    }
                    int[] corners = pair_material_edges(Pos, matTris, null);
                    var fans = new Dictionary<int, List<int>>();
                    var roots = new List<int>();
                    for (int i = 0; i < matTris.Count; ++i) {
                        int r = uf_find(corners, 3 * i);
                        if (!fans.TryGetValue(r, out List<int> fan)) { fans[r] = fan = new List<int>(); roots.Add(r); }
                        fan.Add(i);
                    }
                    if (roots.Count < 2) continue;
                    foreach (int r in roots)
                        if (try_cut(m, fans[r].ConvertAll(k => ids[k]), fans[r].ConvertAll(k => matTris[k]))) {
                            ++Steps;
                            return true;
                        }
                }
                return false;
            }

            bool has_failed(List<int> ball)
            {
                foreach (List<int> other in failed) {
                    if (other.Count != ball.Count) continue;
                    int i = 0;
                    while (i < ball.Count && other[i] == ball[i]) ++i;
                    if (i == ball.Count) return true;
                }
                return false;
            }

            // fan: triangles of material m around a vertex, seen: the same from outside of m, the vertex first
            bool try_cut(int m, List<int> fan, List<Index3i> seen)
            {
                if (!Owner.is_flat(seen, Pos, OrigPos, VComp, CompMaxAbs, CompDiag, Merged, Shift, out Vector3d normal, out double extent)) return false;
                var ring = new List<int> { seen[0].b };
                while (ring.Count < seen.Count) {
                    int next = -1;
                    foreach (Index3i s in seen) if (s.b == ring[ring.Count - 1]) next = next < 0 ? s.c : -2;
                    if (next < 0 || ring.Count == MaxSpotVertices || ring.Contains(next)) return false;
                    ring.Add(next);
                }
                if (!seen.Exists(s => s.b == ring[ring.Count - 1] && s.c == ring[0])) return false;

                // the neighbour: the cap takes the place of its walls, so these must look the way the cap does
                double cap = 0;
                foreach (Index3i s in seen) cap += normal.Dot(area_normal(Pos, s));
                var others = new List<int>();
                foreach (int t in fan) add_sorted_unique(others, other_side(t, m));
                int to = -1, like = -1;
                double most = 0;
                foreach (int o in others) {
                    double area = 0, largest = 0;
                    int at = -1;
                    for (int i = 0; i < fan.Count; ++i) {
                        if (other_side(fan[i], m) != o) continue;
                        double a = normal.Dot(area_normal(Pos, seen[i]));
                        if (cap < 0) a = -a;
                        area += a;
                        if (a > largest) { largest = a; at = fan[i]; }
                    }
                    if (at >= 0 && area > most) { most = area; to = o; like = at; }
                }
                if (to < 0) return false;
                List<Index3i> caps = cover(ring, cap < 0 ? -normal : normal);
                if (caps == null) return false;
                // (the part that goes: the fan, closed by the cap. The sum starts at the vertex of the fan, so the volume is the one over the cap, and its sign,
                // from the side that the cap is seen from, does not count)
                var part = new List<Index3i>();
                foreach (Index3i s in seen) part.Add(s);
                foreach (Index3i c in caps) part.Add(c);
                if (!is_thin(part, OrigPos, VComp, CompMaxAbs)) return false;

                // (with the triangles that a cap would lie on)
                var inc = new List<int>();
                foreach (int t in fan) add_sorted_unique(inc, t);
                foreach (int u in ring)
                    foreach (int t in vertTris[u])
                        if (caps.Exists(c => same_corners(c, Tris[t]))) add_sorted_unique(inc, t);
                int limit = begin(inc);

                Index3i likeSeen = seen[fan.IndexOf(like)];
                bool likeRuns = tri_runs(Tris[like], likeSeen.a, likeSeen.b);
                TriangleProvenance likeProv = Prov != null ? Prov[like] : TriangleProvenance.None;
                int n = size;
                resize(n + caps.Count);
                var left = new List<int>();
                foreach (int t in inc) if (!fan.Contains(t)) left.Add(t);
                for (int i = 0; i < fan.Count; ++i) {
                    int o = other_side(fan[i], m);
                    if (o == to) continue;
                    set_wall(Tris, Sheets, Prov, SheetKeys, fan[i], seen[i], to, o);
                    left.Add(fan[i]);
                }
                for (int i = 0; i < caps.Count; ++i) {
                    // (set_wall turns the origin with the corners)
                    Tris[n + i] = likeRuns ? caps[i] : new Index3i(caps[i].a, caps[i].c, caps[i].b);
                    if (Prov != null) Prov[n + i] = likeProv;
                    set_wall(Tris, Sheets, Prov, SheetKeys, n + i, caps[i], m, to);
                    left.Add(n + i);
                }
                left = net_walls(left);
                relink(left);
                if (better(left, limit)) {
                    commit(left);
                    add_shift(Shift, seen, extent);
                    return true;
                }
                rollback();
                return false;
            }

            int other_side(int t, int m)
            {
                Index2i key = SheetKeys[Sheets[t]];
                return key.a == m ? key.b : key.a;
            }

            static bool same_corners(Index3i s, Index3i t)
            {
                sort3(s.a, s.b, s.c, out int a, out int b, out int c);
                sort3(t.a, t.b, t.c, out int d, out int e, out int f);
                return a == d && b == e && c == f;
            }

            // triangles over a flat ring, by cutting off one corner after the other; null if the ring is no simple polygon seen along the normal
            List<Index3i> cover(List<int> ring, Vector3d normal)
            {
                ring = new List<int>(ring);
                var caps = new List<Index3i>();
                while (ring.Count > 2) {
                    int n = ring.Count, ear = -1;
                    for (int i = 0; i < n && ear < 0; ++i) {
                        int a = ring[(i + n - 1) % n], b = ring[i], c = ring[(i + 1) % n];
                        if (!(side(a, b, c, normal) > 0)) continue;
                        ear = i;
                        foreach (int u in ring)
                            if (u != a && u != b && u != c && side(a, b, u, normal) >= 0 && side(b, c, u, normal) >= 0 && side(c, a, u, normal) >= 0)
                                ear = -1;
                    }
                    if (ear < 0) return null;
                    caps.Add(new Index3i(ring[(ear + n - 1) % n], ring[ear], ring[(ear + 1) % n]));
                    ring.RemoveAt(ear);
                }
                return caps;
            }

            double side(int a, int b, int c, Vector3d normal)
            {
                return normal.Dot(area_normal(Pos, new Index3i(a, b, c)));
            }

            // the vertex of the seed that has another one nearest to it, and that distance (for one vertex: the nearest of its triangles)
            int closest_vertex(int[] seed, out double distance)
            {
                int center = -1;
                double best = double.MaxValue;
                for (int i = 0; i < seed.Length; ++i) {
                    if (!is_live(seed[i])) continue;
                    if (seed.Length == 1) {
                        foreach (int t in vertTris[seed[i]])
                            for (int k = 0; k < 3; ++k)
                                nearer(seed[i], Tris[t][k], ref best, ref center);
                    }
                    for (int j = i + 1; j < seed.Length; ++j)
                        if (is_live(seed[j])) nearer(seed[i], seed[j], ref best, ref center);
                }
                distance = center < 0 ? 0 : Math.Sqrt(best);
                return center;
            }

            void nearer(int v, int w, ref double best, ref int center)
            {
                if (v == w) return;
                double d = (Pos[v] - Pos[w]).LengthSquared;
                if (d < best) { best = d; center = v; }
            }

            bool is_live(int v) { return vertTris[v] != null && vertTris[v].Count > 0; }

            void find_near(AxisAlignedBox3d box)
            {
                query.Clear();
                tree.Query(box, query);
            }

            List<int> vertices_in_ball(int center, double radius)
            {
                var ball = new List<int>();
                find_near(expand_box(new AxisAlignedBox3d(Pos[center]), radius));
                double r2 = radius * radius;
                for (int q = 0; q < query.Count; ++q) {
                    if (dead[query[q]]) continue;
                    Index3i t = Tris[query[q]];
                    for (int k = 0; k < 3; ++k)
                        if (t[k] == center || (Pos[t[k]] - Pos[center]).LengthSquared <= r2)
                            add_sorted_unique(ball, t[k]);
                }
                return ball;
            }

            bool try_ball(List<int> ball, int[] shell, out bool tooFar)
            {
                // the vertex that stays: the one with the most walls (the junctions keep their place)
                int keep = -1, most = 0;
                var inc = new List<int>();
                for (int i = 0; i < ball.Count; ++i) {
                    var walls = new List<int>();
                    foreach (int t in vertTris[ball[i]]) {
                        add_sorted_unique(walls, Sheets[t]);
                        add_sorted_unique(inc, t);
                    }
                    if (walls.Count > most) { most = walls.Count; keep = ball[i]; }
                }
                tooFar = false;
                for (int i = 0; i < ball.Count && !tooFar; ++i)
                    tooFar = !Owner.within_orig_bounds(ball[i], Pos[keep], OrigPos, VComp, CompMaxAbs, CompDiag, Merged)
                        || (Shift[ball[i]] > 0 && !(moved(ball[i], Pos[keep], OrigPos, Merged) + Shift[ball[i]] <= Owner.vert_d2_bound(ball[i], VComp, CompMaxAbs, CompDiag)));
                if (tooFar) return false;

                int had = begin(inc);
                int limit = shell != null ? had + 1 : had;
                if (limit == 0) return false;

                var left = new List<int>(inc.Count);
                foreach (int ti in inc) {
                    Index3i t = Tris[ti];
                    for (int k = 0; k < 3; ++k)
                        if (ball.BinarySearch(t[k]) >= 0) t[k] = keep;
                    Tris[ti] = t;
                    if (t.a != t.b && t.b != t.c && t.c != t.a) left.Add(ti);
                }
                left = net_walls(left);
                var oldMerged = new List<int>[ball.Count];
                var into = new List<int>();
                for (int i = 0; i < ball.Count; ++i) {
                    oldMerged[i] = Merged[ball[i]];
                    if (ball[i] != keep) into.Add(ball[i]);
                    if (oldMerged[i] != null)
                        foreach (int u in oldMerged[i]) into.Add(u);
                    Merged[ball[i]] = null;
                }
                Merged[keep] = into.Count > 0 ? into : null;
                relink(left);
                if ((shell == null || !shell_left(shell)) && better(left, limit)) {
                    commit(left);
                    foreach (int v in ball) Shift[keep] = MathUtil.MaxExact(Shift[keep], Shift[v]);
                    return true;
                }
                rollback();
                for (int i = 0; i < ball.Count; ++i) Merged[ball[i]] = oldMerged[i];
                return false;
            }

            // --- a step on the triangles inc: begin, change them (or add some at the end), relink, then commit or rollback

            // keeps the state before the step; the defects there are now
            int begin(List<int> inc)
            {
                stepTris = inc;
                around.Clear();
                diag = 0;
                foreach (int t in inc)
                    for (int k = 0; k < 3; ++k) {
                        add_sorted_unique(around, Tris[t][k]);
                        diag = MathUtil.MaxExact(diag, CompDiag[VComp[Tris[t][k]]]);
                    }
                oldTris = inc.ConvertAll(t => Tris[t]);
                oldSheets = inc.ConvertAll(t => Sheets[t]);
                oldProv = Prov != null ? inc.ConvertAll(t => Prov[t]) : null;
                oldLists = around.ConvertAll(v => vertTris[v]);
                oldSize = size;
                oldKeys = SheetKeys.Count;
                oldShells = new List<Index2i>();
                foreach (int t in inc) add_shells(t, oldShells);
                collect_near(inc);
                return SpotDefectWeight * count(inc, int.MaxValue) + pinches(around, int.MaxValue);
            }

            // the triangle lists of the vertices around, with the triangles left of the step
            void relink(List<int> left)
            {
                for (int i = 0; i < around.Count; ++i)
                    // (the triangles that are not in the step stay)
                    vertTris[around[i]] = oldLists[i].FindAll(t => stepTris.BinarySearch(t) < 0);
                foreach (int t in left)
                    for (int k = 0; k < 3; ++k) add_sorted_unique(vertTris[Tris[t][k]], t);
            }

            bool better(List<int> left, int limit)
            {
                int has = SpotDefectWeight * count(left, (limit + SpotDefectWeight - 1) / SpotDefectWeight);
                return has < limit && has + pinches(around, limit - has) < limit && !loses_shell(left);
            }

            // whether a shell of the exact complex, of a cell or a hollow, had triangles in the step and has none left anywhere
            bool loses_shell(List<int> left)
            {
                var now = new List<Index2i>();
                foreach (int t in left) add_shells(t, now);
                if (has_all(now, oldShells)) return false;
                for (int t = 0; t < oldSize; ++t)
                    if (!dead[t] && stepTris.BinarySearch(t) < 0) add_shells(t, now);
                return !has_all(now, oldShells);
            }

            static bool has_all(List<Index2i> shells, List<Index2i> all)
            {
                foreach (Index2i s in all) if (!shells.Contains(s)) return false;
                return true;
            }

            void add_shells(int t, List<Index2i> found)
            {
                Index2i key = SheetKeys[Sheets[t]];
                Fans.AddShellOf(key.a, Tris[t], found);
                Fans.AddShellOf(key.b, Tris[t], found);
            }

            void commit(List<int> left)
            {
                failed.Clear();
                foreach (int t in stepTris) dead[t] = left.BinarySearch(t) < 0;
                for (int t = oldSize; t < size; ++t) dead[t] = left.BinarySearch(t) < 0;
            }

            void rollback()
            {
                size = oldSize;
                for (int i = 0; i < stepTris.Count; ++i) {
                    Tris[stepTris[i]] = oldTris[i];
                    Sheets[stepTris[i]] = oldSheets[i];
                    if (Prov != null) Prov[stepTris[i]] = oldProv[i];
                }
                SheetKeys.RemoveRange(oldKeys, SheetKeys.Count - oldKeys);
                for (int i = 0; i < around.Count; ++i) vertTris[around[i]] = oldLists[i];
            }

            void resize(int n)
            {
                size = n;
                if (n <= Tris.Length) return;
                n += n / 4;
                Array.Resize(ref Tris, n);
                Array.Resize(ref Sheets, n);
                if (Prov != null) Array.Resize(ref Prov, n);
                Array.Resize(ref dead, n);
            }

            // whether more than one vertex of a shell is still there
            bool shell_left(int[] shell)
            {
                int n = 0;
                for (int i = 0; i < shell.Length; ++i) if (is_live(shell[i])) ++n;
                return n > 1;
            }

            // the triangles near inc that are not in it (inc only moves within the padding of the tree)
            void collect_near(List<int> inc)
            {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in inc)
                    for (int k = 0; k < 3; ++k) box.Contain(Pos[Tris[t][k]]);
                find_near(box);
                query.Sort();
                nearIdx.Clear(); nearTri.Clear(); nearBox.Clear();
                for (int q = 0; q < query.Count; ++q) {
                    if (dead[query[q]] || inc.BinarySearch(query[q]) >= 0) continue;
                    Index3i t = Tris[query[q]];
                    var tri = new Triangle3d(Pos[t.a], Pos[t.b], Pos[t.c]);
                    if (ExactTriangleIntersection.IsDegenerate(ref tri)) continue;
                    var b = new AxisAlignedBox3d(tri.V0);
                    b.Contain(tri.V1);
                    b.Contain(tri.V2);
                    nearIdx.Add(t); nearTri.Add(tri); nearBox.Add(b);
                }
            }

            int count(List<int> inc, int abortAt)
            {
                Pairs += (long)inc.Count * (inc.Count + nearIdx.Count);
                blockers.Reset(inc.Count, inc.Count + nearIdx.Count);
                return count_local_defects(inc, Pos, Tris, nearIdx, nearTri, nearBox, incTri, incBox, incDegenerate, diag, abortAt, blockers);
            }

            // the materials that touch themselves at one of the vertices, each counted there, where the exact complex does not (#2205)
            int pinches(List<int> vertices, int abortAt)
            {
                int n = 0;
                Dictionary<int, int> into = null;
                var materials = new List<int>();
                var matTris = new List<Index3i>();
                foreach (int v in vertices) {
                    if (!is_live(v)) continue;
                    materials.Clear();
                    foreach (int t in vertTris[v]) {
                        Index2i key = SheetKeys[Sheets[t]];
                        if (key.a > 0) add_sorted_unique(materials, key.a);
                        if (key.b > 0) add_sorted_unique(materials, key.b);
                    }
                    foreach (int m in materials) {
                        matTris.Clear();
                        foreach (int ti in vertTris[v]) {
                            Index2i key = SheetKeys[Sheets[ti]];
                            Index3i t = Tris[ti];
                            if (key.a == m) matTris.Add(t);
                            if (key.b == m) matTris.Add(new Index3i(t.a, t.c, t.b));
                        }
                        // (every triangle at an edge from v is in the list, so the fans at v are those of the whole material)
                        var corners = new List<int>();
                        for (int c = 0; c < 3 * matTris.Count; ++c)
                            if (matTris[c / 3][c % 3] == v) corners.Add(c);
                        List<int[]> fans = fan_neighbours(matTris, pair_material_edges(Pos, matTris, null), v, corners);
                        if (fans.Count < 2) continue;
                        if (into == null) into = Fans.MergedInto();
                        if (!Fans.IsExactPinch(m, v, fans, into) && ++n >= abortAt) return n;
                    }
                }
                return n;
            }

            // of the triangles with the same three corners only the wall between the two outer materials stays, or none if they are the same; the triangles
            // stay as they are (a double wall, a defect) if other walls must lie between them
            List<int> net_walls(List<int> tris)
            {
                var entries = new TriTripleEntry[tris.Count];
                for (int i = 0; i < entries.Length; ++i) {
                    Index3i t = Tris[tris[i]];
                    sort3(t.a, t.b, t.c, out int a, out int b, out int c);
                    entries[i] = new TriTripleEntry { A = a, B = b, C = c, TriIdx = tris[i] };
                }
                Array.Sort(entries);
                var left = new List<int>(tris.Count);
                for (int i = 0, j; i < entries.Length; i = j) {
                    for (j = i + 1; j < entries.Length && entries[j].A == entries[i].A && entries[j].B == entries[i].B && entries[j].C == entries[i].C; ) ++j;
                    if (j - i == 1 || !net_wall(entries, i, j, out int stays)) {
                        for (int k = i; k < j; ++k) left.Add(entries[k].TriIdx);
                    } else if (stays >= 0)
                        left.Add(stays);
                }
                left.Sort();
                return left;
            }

            bool net_wall(TriTripleEntry[] entries, int from, int to, out int stays)
            {
                // how often each material is behind the triangle (seen along A, B, C) minus how often it is before it
                stays = -1;
                int u = entries[from].A, v = entries[from].B;
                var materials = new List<int>();
                for (int k = from; k < to; ++k) {
                    add_sorted_unique(materials, SheetKeys[Sheets[entries[k].TriIdx]].a);
                    add_sorted_unique(materials, SheetKeys[Sheets[entries[k].TriIdx]].b);
                }
                int back = -1, front = -1;
                foreach (int m in materials) {
                    int net = 0;
                    for (int k = from; k < to; ++k) {
                        Index2i key = SheetKeys[Sheets[entries[k].TriIdx]];
                        int side = key.a == m ? 1 : key.b == m ? -1 : 0;
                        net += tri_runs(Tris[entries[k].TriIdx], u, v) ? side : -side;
                    }
                    if (net == 0) continue;
                    if (net == 1 && back < 0) back = m;
                    else if (net == -1 && front < 0) front = m;
                    else return false;
                }
                if (back < 0) return true;

                // (one of them looks the way the net wall must: going through them from its larger to its smaller material, one goes down)
                bool runs = back > front;
                for (int k = from; k < to && stays < 0; ++k)
                    if (tri_runs(Tris[entries[k].TriIdx], u, v) == runs) stays = entries[k].TriIdx;
                Sheets[stays] = sheet_of(SheetKeys, Math.Max(back, front), Math.Min(back, front));
                return true;
            }
        }
    }
}
