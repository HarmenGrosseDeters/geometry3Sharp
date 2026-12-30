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

        // a layer up to so many units in the last digit thick may go to a neighbour (is_thin)
        const int MaxFlatUlps = 4;

        TinySpots lastSpots;

        /// <summary>
        /// A rounded complex with defects, and the last steps for them, in rounds with an audit of the whole complex after each: layers that the rounding made
        /// flat go to a neighbour (fill_flat_pieces, TryCut), triangles without area go into their longest side (TrySplit), small cells that the repair of a
        /// sheet turned over get their exact places back (TryRestore), tiny places where several walls meet are drawn together (SpotCollapse).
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
            List<int>[] Merged;     // (of a state)
            // the cells of the exact complex that TryClean refused to lose (their materials and boxes), though a step or the result would have been clean
            // without them
            public readonly LostCells Lost = new LostCells();
            // how far the pieces that went to a neighbour moved the walls at each vertex
            internal double[] Shift;
            // the pairs of triangles compared, and how many may be (0: from the number of triangles)
            internal long Pairs, MaxPairs;

            // whether the complex given passes all audits, and only has contacts along a side that the rounding made (#4397); Places are these sides (AllSidesMade)
            public bool OnlySides;

            // whether the steps under way are all there are, not only the ones that draw places together
            bool more;
            internal bool WithoutMoreStepsForTest;

            /// <summary>
            /// Whether the complex passes all audits after the steps; the lists above are its lists then. The arrays given are not written to. First only the steps
            /// that draw places together; if they do not do it, all steps, from the start. Only those see a contact along a side that the rounding made, so they also run
            /// where the first steps leave one (#4397); if they do not end clean, the result of the first ones stands.
            /// </summary>
            public bool TryClean()
            {
                TinySpots start = state();
                first = null;
                if (!OnlySides) {
                    bool drawn = try_steps();
                    if (drawn && Fans.AllSidesMade(Tris, Sheets, SheetKeys).Count == 0) return true;
                    if (is_cancelled() || WithoutMoreStepsForTest) return drawn;
                    if (drawn) first = state();
                    set_state(start);
                }
                more = true;
                Fans.AllSteps = true;
                bool clean = try_steps();
                Fans.AllSteps = false;
                return clean || BackToFirst();
            }

            // the state that the first steps left, if it was clean and all steps ran after them
            TinySpots first;

            /// <summary> Goes back to the clean result of the first steps, once. False if there is none. </summary>
            public bool BackToFirst()
            {
                if (first == null) return false;
                set_state(first);
                first = null;
                return true;
            }

            // what the steps change
            internal TinySpots state()
            {
                return new TinySpots {
                    Pos = Pos, OrigPos = OrigPos, VComp = VComp, SheetKeys = SheetKeys, Tris = Tris, Sheets = Sheets, Prov = Prov,
                    Degenerate = Degenerate, Crossing = Crossing, Double = Double, Places = Places,
                    Steps = Steps, FilledPieces = FilledPieces, TouchingCavities = TouchingCavities, Merged = Fans.Merged
                };
            }

            internal void set_state(TinySpots s)
            {
                Pos = s.Pos; OrigPos = s.OrigPos; VComp = s.VComp;
                SheetKeys = s.SheetKeys; Tris = s.Tris; Sheets = s.Sheets; Prov = s.Prov;
                Degenerate = s.Degenerate; Crossing = s.Crossing; Double = s.Double; Places = s.Places;
                Steps = s.Steps; FilledPieces = s.FilledPieces; TouchingCavities = s.TouchingCavities;
                Pairs = 0;
                Fans.Merged = s.Merged;
            }

            bool try_steps()
            {
                Pos = (Vector3d[])Pos.Clone();
                SheetKeys = new List<Index2i>(SheetKeys);
                Fans.Merged = Fans.Merged != null ? (List<int>[])Fans.Merged.Clone() : new List<int>[Pos.Length];
                Tris = (Index3i[])Tris.Clone();
                Sheets = (int[])Sheets.Clone();
                Prov = Prov != null ? (TriangleProvenance[])Prov.Clone() : null;
                Shift = new double[Pos.Length];
                Fans.CopyOf = null;
                if (MaxPairs == 0) MaxPairs = MaxSpotPairs + MaxSpotPairsPerTriangle * Tris.Length;
                if (more && !OnlySides && Audit()) return keeps_all();
                for (int round = 0; round < MaxSpotRounds; ++round) {
                    int filled = fill_flat_pieces();
                    var spots = new SpotCollapse {
                        Owner = Owner, Pos = Pos, OrigPos = OrigPos, VComp = VComp, CompMaxAbs = CompMaxAbs, CompDiag = CompDiag,
                        Tris = Tris, Sheets = Sheets, Prov = Prov, SheetKeys = SheetKeys, Merged = Fans.Merged, Fans = Fans, Shift = Shift, Pairs = Pairs, MaxPairs = MaxPairs
                    };
                    spots.Prepare();
                    draw_all(spots);
                    Pairs = spots.Pairs;
                    Pos = spots.Pos;
                    OrigPos = spots.OrigPos;
                    VComp = spots.VComp;
                    Shift = spots.Shift;
                    if (is_cancelled()) return false;
                    if (spots.Steps + filled == 0) {
                        if (more) add_lost(spots);
                        return false;
                    }

                    Steps += spots.Steps;
                    FilledPieces += filled;
                    spots.Compact(out Tris, out Sheets, out Prov);
                    if (Audit()) return keeps_all();
                }
                return false;
            }

            // the checks that no list says anything about: no cell is lost, each lies where it did, no wall is below the floor of its area
            bool keeps_all()
            {
                return Fans.KeepsCells(Pos, OrigPos, bounds_of_vertices(), Tris, Sheets, SheetKeys, Lost)
                    && audit_cross_material_nesting(Pos, Tris, Sheets, SheetKeys)
                    && (SheetFloor == null || !below_area_floor(Pos, Tris, Sheets, VComp, CompDiag, floors_of_added_sheets(SheetFloor, SheetKeys)));
            }

            // the cells that steps were refused for, and what lies on both sides of the shells that are turned over still
            internal void add_lost(SpotCollapse spots)
            {
                foreach (Index2i shell in spots.Kept) Lost.Add(shell.a, Fans.BoxOfShell(shell, OrigPos));
                foreach (var place in Places) {
                    if (!place.Shell) continue;
                    var corners = new HashSet<int>();
                    AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                    foreach (int v in place.Vertices) {
                        corners.Add(v);
                        box.Contain(OrigPos[v]);
                    }
                    var materials = new List<int>();
                    for (int t = 0; t < Tris.Length; ++t) {
                        if (!corners.Contains(Tris[t].a) || !corners.Contains(Tris[t].b) || !corners.Contains(Tris[t].c)) continue;
                        add_sorted_unique(materials, SheetKeys[Sheets[t]].a);
                        add_sorted_unique(materials, SheetKeys[Sheets[t]].b);
                    }
                    foreach (int m in materials) if (m >= 0) Lost.Add(m, box);
                }
            }

            // how far each vertex may be from its exact place
            internal double[] bounds_of_vertices()
            {
                var bounds = new double[Pos.Length];
                for (int v = 0; v < bounds.Length; ++v) bounds[v] = Owner.vert_d2_bound(v, VComp, CompMaxAbs, CompDiag);
                return bounds;
            }

            /// <summary> Lists the defects of the complex. True if there are none. </summary>
            internal bool Audit()
            {
                audit_global(Pos, Tris, Sheets, SheetKeys, VComp, CompDiag, Owner.crossingMemory, out Degenerate, out Crossing, out Double);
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
                        if (is_cancelled()) return filled;
                        var fanPiece = new List<int>();
                        List<int[]> fans = fan_neighbours(matTris, corners, contact, at[contact], fanPiece);
                        for (int i = 0; i < fanPiece.Count; ++i) fanPiece[i] = uf_find(parent, fanPiece[i]);
                        foreach (List<int> group in Fans.PartedFans(m, contact, fans, fanPiece, into))
                            foreach (int i in group) {
                                add_sorted_unique(cut, fanPiece[i]);
                                uf_union(cell, fanPiece[group[0]], fanPiece[i]);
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
                            || !Owner.is_flat(piece, Pos, OrigPos, VComp, CompMaxAbs, CompDiag, Fans.Merged, Shift, more, out _, out double extent)) continue;
                        fill(pieces[r], ids, matTris, m);
                        if (more) carry(Shift, corners_of(piece), extent, Pos, OrigPos, Fans.Merged);
                        else add_shift(Shift, piece, extent);
                        ++filled;
                    }
                }
                return filled;
            }

            // whether every edge of the triangles runs as often one way as the other
            internal static bool is_closed(List<Index3i> piece)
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
                var gone = new bool[seeds.Count];
                // (no vertex is lost by these)
                for (int i = 0; i < Degenerate.Count && more; ++i) {
                    if (spots.IsOver()) return;
                    gone[i] = spots.TrySplit(new Index3i(seeds[i].Vertices[0], seeds[i].Vertices[1], seeds[i].Vertices[2]));
                }
                for (int i = 0; i < seeds.Count; ++i) {
                    if (spots.IsOver()) return;
                    int[] v = seeds[i].Vertices;
                    if (gone[i] || (i >= places && spots.TryCut(v[0]))) continue;
                    if (more && helps(spots, v, seeds[i].Shell, i >= places)) continue;
                    spots.TryDraw(v, seeds[i].Shell);
                }
            }

            // the steps that lose no vertex, for a shell, a contact, walls with the same corners or a crossing
            static bool helps(SpotCollapse spots, int[] v, bool shell, bool contact)
            {
                if (shell) return spots.TryRestore(v) || spots.TryTurn(v);
                if (contact) return v.Length == 2 ? spots.TryPartSide(v[0], v[1]) : spots.TryPart(v[0]);
                if (v.Length == 3) return spots.TryNet(new Index3i(v[0], v[1], v[2]));
                Index3i one = new Index3i(v[0], v[1], v[2]), two = new Index3i(v[3], v[4], v[5]);
                return spots.TryJoin(one, two) || spots.TryFlip(one, two);
            }

            bool is_cancelled() { return Owner.last_step_cancelled(); }
        }

        // whether the triangles lie between two parallel planes (normal: theirs, extent: their distance, in the rounded complex) so close that the walls
        // there, moved onto each other, are still within the displacement bound of every vertex. shift: how far such steps moved the walls at a vertex before
        internal bool is_flat(List<Index3i> piece, Vector3d[] pos, Vector3d[] origPos, int[] vComp, double[] compMaxAbs, double[] compDiag, List<int>[] merged, double[] shift, bool allSteps,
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
                    before = MathUtil.MaxExact(before, allSteps ? way(t[k], pos[t[k]], pos, origPos, merged, shift, true) : shift[t[k]]);
                }
            extent = high - low;
            foreach (Index3i t in piece)
                for (int k = 0; k < 3; ++k)
                    // (with all steps, before is the way of the walls in all)
                    if (!((allSteps ? before : moved(t[k], pos[t[k]], origPos, merged) + before) + extent <= vert_d2_bound(t[k], vComp, compMaxAbs, compDiag))) return false;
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

        // How far the walls at a vertex would be from their exact places with the vertex at the place to. In the first run, whose results stay as they are, shift is
        // added to the way of the vertex. With all steps a shift above 0 is the way of the walls themselves, with the vertex where it is now (carry)
        internal static double way(int v, Vector3d to, Vector3d[] pos, Vector3d[] origPos, List<int>[] merged, double[] shift, bool allSteps)
        {
            double d = moved(v, to, origPos, merged);
            if (!allSteps) return d + shift[v];
            return shift[v] > 0 ? MathUtil.MaxExact(d, shift[v] + pos[v].Distance(to)) : d;
        }

        // With all steps: walls with these corners went onto each other, up to height away. At each corner the one that is left stands for the others too, which went as
        // far as at the farthest corner, and by the height
        internal static void carry(double[] shift, List<int> wall, double height, Vector3d[] pos, Vector3d[] origPos, List<int>[] merged)
        {
            double most = 0;
            foreach (int v in wall) most = MathUtil.MaxExact(most, way(v, pos[v], pos, origPos, merged, shift, true));
            foreach (int v in wall) shift[v] = most + height;
        }

        static List<int> corners_of(List<Index3i> piece)
        {
            var corners = new List<int>();
            foreach (Index3i t in piece)
                for (int k = 0; k < 3; ++k) add_sorted_unique(corners, t[k]);
            return corners;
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
            public long Pairs, MaxPairs = long.MaxValue;

            /// <summary> whether as many pairs were compared as all rounds may, or the token is cancelled: the steps under way end </summary>
            public bool IsOver() { return Pairs > MaxPairs || Owner.is_coupled_cancelled(); }

            // the step under way (begin)
            List<int> stepTris;
            readonly List<int> around = new List<int>();
            List<Index3i> oldTris;
            List<int> oldSheets;
            internal List<TriangleProvenance> oldProv;
            List<List<int>> oldLists;
            List<Index2i> oldShells;
            int oldSize, oldKeys;
            double diag;
            // the balls that did not help since the last step that did
            readonly List<List<int>> failed = new List<List<int>>();

            bool[] dead;
            internal List<int>[] vertTris;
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
                    foreach (int v in ball) if (is_copy(v)) return false;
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
                foreach (int m in materials_at(v)) {
                    if (m < 0) continue;
                    List<List<int>> fans = fans_at(v, m, out List<List<Index3i>> seen);
                    if (fans.Count < 2) continue;
                    for (int i = 0; i < fans.Count; ++i)
                        if (try_cut(m, fans[i], seen[i])) {
                            ++Steps;
                            return true;
                        }
                }
                return false;
            }

            List<int> materials_at(int v)
            {
                var materials = new List<int>();
                foreach (int t in vertTris[v]) {
                    add_sorted_unique(materials, SheetKeys[Sheets[t]].a);
                    add_sorted_unique(materials, SheetKeys[Sheets[t]].b);
                }
                return materials;
            }

            // the shells of the exact complex, as (material, number), that a step was refused for
            public readonly List<Index2i> Kept = new List<Index2i>();

            /// <summary>
            /// A triangle without area (a cap: one corner lies on the opposite side) goes: that side is flipped, the corner moves off it, or it is led
            /// through the corner (try_lead). In a row of them on one
            /// line this gives a shorter one, so as many defects as before are good enough.
            /// </summary>
            public bool TrySplit(Index3i thin)
            {
                if (!is_live(thin.a) || !is_live(thin.b) || !is_live(thin.c)) return false;
                int a = thin.a, b = thin.b, c = thin.c;
                double longest = (Pos[b] - Pos[a]).LengthSquared;
                for (int k = 1; k < 3; ++k) {
                    double l = (Pos[thin[(k + 1) % 3]] - Pos[thin[k]]).LengthSquared;
                    if (l > longest) { longest = l; a = thin[k]; b = thin[(k + 1) % 3]; c = thin[(k + 2) % 3]; }
                }
                bool found = false;
                foreach (int t in vertTris[a]) found |= same_corners(Tris[t], thin);
                // (else an earlier step took it)
                if (!found || !(longest > 0)) return false;
                double height = area_normal(Pos, thin).Length / Math.Sqrt(longest);
                return try_flip_cap(a, b, c, height) || try_move_off(a, b, c) || try_lead(a, b, c, height, 1);
            }

            /// <summary> Walls with the same corners become the wall between the materials behind and in front of them, or none. </summary>
            public bool TryNet(Index3i wall)
            {
                if (!is_live(wall.a) || !is_live(wall.b) || !is_live(wall.c)) return false;
                var inc = new List<int>();
                foreach (int t in vertTris[wall.a])
                    if (same_corners(Tris[t], wall)) add_sorted_unique(inc, t);
                if (inc.Count < 2) return false;
                int limit = begin(inc);
                List<int> left = net_walls(inc);
                relink(left);
                if (!better(left, limit)) {
                    rollback();
                    return false;
                }
                commit(left);
                ++Steps;
                return true;
            }

            /// <summary>
            /// Two triangles cross because a corner of one lies so close to a side of the other, or to its inside, that the rounding put it on the wrong side of
            /// it: that side is led through the corner (try_lead), or the triangle is split there. The closest places come first.
            /// </summary>
            public bool TryJoin(Index3i s, Index3i t)
            {
                foreach (int v in new[] { s.a, s.b, s.c, t.a, t.b, t.c }) if (!is_live(v)) return false;
                var places = new List<JoinPlace>();
                for (int side = 0; side < 2; ++side) {
                    Index3i of = side == 0 ? s : t, to = side == 0 ? t : s;
                    for (int k = 0; k < 3; ++k) {
                        int c = of[k];
                        if (has_corner(to, c)) continue;
                        for (int j = 0; j < 3; ++j) add_place(places, distance_to_side(to[j], to[(j + 1) % 3], c), to[j], to[(j + 1) % 3], -1, c);
                        add_place(places, distance_to_inside(to, c), to.a, to.b, to.c, c);
                    }
                }
                foreach (JoinPlace p in places)
                    if (p.C < 0 ? try_lead(p.A, p.B, p.Corner, p.Height) : try_split_inside(new Index3i(p.A, p.B, p.C), p.Corner, p.Height)) return true;
                return false;
            }

            // (sorted by the height, equal ones in the order in which they come)
            static void add_place(List<JoinPlace> places, double height, int a, int b, int c, int corner)
            {
                var place = new JoinPlace { Height = height, A = a, B = b, C = c, Corner = corner };
                int i = places.Count;
                places.Add(place);
                for (; i > 0 && places[i - 1].Height > height; --i) places[i] = places[i - 1];
                places[i] = place;
            }

            // a side (A, B; C: -1) or a triangle, and the corner of another triangle that lies this close to it
            struct JoinPlace
            {
                public double Height;
                public int A, B, C, Corner;
            }

            // the distance of a vertex to a side whose ends are both further away; infinite if the closest place is an end
            double distance_to_side(int a, int b, int c)
            {
                Vector3d along = Pos[b] - Pos[a], from = Pos[c] - Pos[a];
                double l2 = along.LengthSquared, at = from.Dot(along);
                return at > 0 && at < l2 ? along.Cross(from).Length / Math.Sqrt(l2) : double.PositiveInfinity;
            }

            // the distance of a vertex to the plane of a triangle; infinite if it is not over its inside
            double distance_to_inside(Index3i t, int c)
            {
                Vector3d n = area_normal(Pos, t);
                double l = n.Length;
                if (!(l > 0)) return double.PositiveInfinity;
                for (int k = 0; k < 3; ++k)
                    if (!(side(t[k], t[(k + 1) % 3], c, n) > 0)) return double.PositiveInfinity;
                return Math.Abs(n.Dot(Pos[c] - Pos[t.a])) / l;
            }

            // Moves a vertex if that leaves fewer defects than before (worse: than before and this many)
            bool try_move(int v, Vector3d to, int worse)
            {
                if (!(way_to(v, to) <= Owner.vert_d2_bound(v, VComp, CompMaxAbs, CompDiag))) return false;
                var inc = new List<int>();
                foreach (int t in vertTris[v]) add_sorted_unique(inc, t);
                Vector3d from = Pos[v];
                int limit = begin(inc) + worse;
                Pos[v] = to;
                if (!better(inc, limit)) {
                    Pos[v] = from;
                    rollback();
                    return false;
                }
                if (Fans.AllSteps && Shift[v] > 0) Shift[v] += from.Distance(to);
                commit(inc);
                ++Steps;
                return true;
            }

            // Moves the corner c of a cap off its side a-b, square to it, towards one of the other vertices around the corner or away from it: two layers that
            // touch along the side then have room for a corner of one of them.
            internal bool try_move_off(int a, int b, int c)
            {
                Vector3d along = Pos[b] - Pos[a];
                along = along * (1 / along.Length);
                var ends = new List<int>();
                foreach (int t in vertTris[c])
                    for (int k = 0; k < 3; ++k) if (Tris[t][k] != c && Tris[t][k] != a && Tris[t][k] != b) add_sorted_unique(ends, Tris[t][k]);
                double bound = Owner.vert_d2_bound(c, VComp, CompMaxAbs, CompDiag);
                foreach (int power in PartSteps)
                    for (int i = 0; i < ends.Count && i < MaxPartSides; ++i) {
                        Vector3d way = Pos[ends[i]] - Pos[c];
                        way = way - along * along.Dot(way);
                        double l = way.Length;
                        if (!(l > 0)) continue;
                        way = way * (ExactMeshBoolean.ldexp_exact(bound, -power) / l);
                        if (IsOver()) return false;
                        if (try_move(c, Pos[c] + way, 0) || try_move(c, Pos[c] - way, 0)) return true;
                    }
                return false;
            }

            // Flips the long side a-b of the cap with the corner c, with each triangle of its sheet that has the side the other way round. Where two layers have
            // the side in common, this leaves the other one as it is.
            bool try_flip_cap(int a, int b, int c, double height)
            {
                foreach (int t in vertTris[c]) {
                    if (corner_after(Tris[t], a, b) != c && corner_after(Tris[t], b, a) != c) continue;
                    // (from to to: as the side runs in the cap)
                    int from = corner_after(Tris[t], a, b) == c ? a : b, to = from == a ? b : a;
                    foreach (int o in vertTris[from]) {
                        int d = corner_after(Tris[o], to, from);
                        if (d < 0 || d == c || Sheets[o] != Sheets[t]) continue;
                        if (try_flip(t, o, new Index3i(c, d, to), new Index3i(d, c, from), height)) return true;
                    }
                }
                return false;
            }

            // Leads the side a, b through the vertex c, at a distance of height from it: every triangle at the side is split at c (one that has c goes), so the
            // boundary of each material runs through c and stays closed, whatever number of walls meets there. No vertex moves; the walls there move by the height
            // at most.
            bool try_lead(int a, int b, int c, double height, int worse = 0)
            {
                var hosts = new List<int>();
                var parts = new List<Index3i>();
                foreach (int t in vertTris[a]) {
                    if (!has_corner(Tris[t], b)) continue;
                    add_sorted_unique(hosts, t);
                }
                foreach (int t in hosts) {
                    bool goes = has_corner(Tris[t], c);
                    parts.Add(goes ? new Index3i(0, 0, 0) : with_corner(Tris[t], a, c));
                    parts.Add(goes ? new Index3i(0, 0, 0) : with_corner(Tris[t], b, c));
                }
                return try_split(hosts, parts, 2, c, way_led(new[] { a, b }, height), worse);
            }

            bool try_split_inside(Index3i host, int c, double height)
            {
                var hosts = new List<int>();
                var parts = new List<Index3i>();
                foreach (int t in vertTris[host.a])
                    if (same_corners(Tris[t], host)) add_sorted_unique(hosts, t);
                foreach (int t in hosts)
                    for (int k = 0; k < 3; ++k) parts.Add(with_corner(Tris[t], Tris[t][k], c));
                return try_split(hosts, parts, 3, c, way_led(new[] { host.a, host.b, host.c }, height));
            }

            // How far a wall is from its exact place at a corner that it is led through, height away from its side or triangle with these corners: at the most as far
            // as at the farthest of them, and the height. At any other point of the wall it is as far as its corners say, by the weights of the point, so at the corners
            // that it had before nothing changes
            double way_led(int[] of, double height)
            {
                double most = 0;
                foreach (int v in of) most = MathUtil.MaxExact(most, way_to(v, Pos[v]));
                return most + height;
            }

            // replaces each of the triangles hosts by its parts (each a number of them, one after the other; (0, 0, 0): none) with the vertex c; led: how far the
            // wall is from its exact place there (way_led)
            bool try_split(List<int> hosts, List<Index3i> parts, int each, int c, double led, int worse = 0)
            {
                if (hosts.Count == 0) return false;
                // (with the triangles that a part would lie on)
                var inc = new List<int>();
                foreach (int t in hosts) add_sorted_unique(inc, t);
                if (!is_within(c, led)) return false;
                foreach (int t in vertTris[c])
                    foreach (Index3i p in parts)
                        if (p.a != p.b && same_corners(p, Tris[t])) { add_sorted_unique(inc, t); break; }

                int limit = begin(inc, c) + worse, n = size;
                resize(n + (each - 1) * hosts.Count);
                var left = new List<int>();
                var added = new List<int>();
                foreach (int t in inc) if (hosts.BinarySearch(t) < 0) left.Add(t);
                for (int i = 0; i < hosts.Count; ++i) {
                    int t = hosts[i];
                    if (parts[each * i].a == parts[each * i].b) continue;
                    for (int k = 0; k < each; ++k) {
                        int to = k == 0 ? t : n++;
                        Tris[to] = parts[each * i + k];
                        Sheets[to] = Sheets[t];
                        if (Prov != null) Prov[to] = Prov[t];
                        if (k == 0) add_sorted_unique(left, t); else added.Add(to);
                    }
                }
                size = n;
                foreach (int t in added) left.Add(t);
                left = net_walls(left);
                relink(left);
                if (!better(left, limit)) {
                    rollback();
                    return false;
                }
                Shift[c] = MathUtil.MaxExact(Shift[c], led);
                commit(left);
                ++Steps;
                return true;
            }

            /// <summary>
            /// Two layers with nearly the same place have different triangles: the repair flipped edges of one of them, and the flat triangles cross. An edge of the
            /// two triangles is flipped if that leaves fewer defects. No vertex moves; a wall moves by the distance of the two diagonals at most.
            /// </summary>
            public bool TryFlip(Index3i s, Index3i t)
            {
                foreach (Index3i tri in new[] { s, t }) {
                    if (!is_live(tri.a)) return false;
                    foreach (int id in vertTris[tri.a])
                        for (int k = 0; k < 3 && same_corners(Tris[id], tri); ++k)
                            if (try_flip_side(id, Tris[id][k], Tris[id][(k + 1) % 3], Tris[id][(k + 2) % 3])) return true;
                }
                return false;
            }

            // flips the side a-b of the triangle t, whose third corner is c, with a triangle of the same sheet that has this side the other way round
            bool try_flip_side(int t, int a, int b, int c)
            {
                foreach (int o in vertTris[b]) {
                    int d = corner_after(Tris[o], b, a);
                    if (d < 0 || d == c || Sheets[o] != Sheets[t] || !has_crossing_diagonals(a, b, c, d, out double height)) continue;
                    if (try_flip(t, o, new Index3i(c, d, b), new Index3i(d, c, a), height)) return true;
                }
                return false;
            }

            // the third corner of a triangle that has the side from a to b, else -1
            static int corner_after(Index3i t, int a, int b)
            {
                for (int k = 0; k < 3; ++k) if (t[k] == a && t[(k + 1) % 3] == b) return t[(k + 2) % 3];
                return -1;
            }

            // whether the sides a-b and c-d, seen along their common normal, cross at their insides; height: their distance along it
            bool has_crossing_diagonals(int a, int b, int c, int d, out double height)
            {
                Vector3d n = (Pos[b] - Pos[a]).Cross(Pos[d] - Pos[c]);
                double l = n.Length;
                height = 0;
                if (!(l > 0)) return false;
                height = Math.Abs(n.Dot(Pos[c] - Pos[a])) / l;
                return side(a, b, c, n) * side(a, b, d, n) < 0 && side(c, d, a, n) * side(c, d, b, n) < 0;
            }

            // t and o become newT and newO, if that leaves fewer defects. Both have the new side a-b, and c in one and in the other are the ends of the old one;
            // height: how far the wall moves where the two cross. It is led through the ends of the new side there (way_led)
            bool try_flip(int t, int o, Index3i newT, Index3i newO, double height)
            {
                double led = way_led(new[] { newT.c, newO.c }, height);
                if (!is_within(newT.a, led) || !is_within(newT.b, led)) return false;
                var inc = new List<int> { t };
                add_sorted_unique(inc, o);
                // (with the triangles that a new one would lie on)
                foreach (Index3i n in new[] { newT, newO })
                    foreach (int id in vertTris[n.a])
                        if (same_corners(n, Tris[id])) add_sorted_unique(inc, id);
                int limit = begin(inc);
                Tris[t] = newT;
                Tris[o] = newO;
                var left = new List<int>();
                foreach (int id in inc) left.Add(id);
                left = net_walls(left);
                relink(left);
                if (!better(left, limit)) {
                    rollback();
                    return false;
                }
                Shift[newT.a] = MathUtil.MaxExact(Shift[newT.a], led);
                Shift[newT.b] = MathUtil.MaxExact(Shift[newT.b], led);
                commit(left);
                ++Steps;
                return true;
            }

            double way_to(int v, Vector3d to) { return way(v, to, Pos, OrigPos, Merged, Shift, Fans.AllSteps); }

            bool is_within(int v, double way)
            {
                return way <= Owner.vert_d2_bound(v, VComp, CompMaxAbs, CompDiag);
            }


            static bool has_corner(Index3i t, int v) { return t.a == v || t.b == v || t.c == v; }

            static Index3i with_corner(Index3i t, int old, int now)
            {
                return new Index3i(t.a == old ? now : t.a, t.b == old ? now : t.b, t.c == old ? now : t.c);
            }

            /// <summary>
            /// A tetrahedron that the repair turned over, and that its exact places do not turn back without a new defect: one of its corners goes to the other
            /// side of the opposite face, as far as it was on this one or less.
            /// </summary>
            public bool TryTurn(int[] shell)
            {
                if (shell.Length != 4) return false;
                foreach (int v in shell) if (!is_live(v)) return false;
                for (int i = 0; i < 4; ++i) {
                    int v = shell[i], a = shell[(i + 1) % 4];
                    Vector3d n = area_normal(Pos, new Index3i(a, shell[(i + 2) % 4], shell[(i + 3) % 4]));
                    double l = n.Length;
                    if (!(l > 0)) continue;
                    n = n * (1 / l);
                    double h = n.Dot(Pos[v] - Pos[a]);
                    foreach (int power in TurnSteps) {
                        Vector3d to = Pos[v] - n * (h + ExactMeshBoolean.ldexp_exact(h, -power));
                        if (try_move(v, to, 1)) return true;
                    }
                }
                return false;
            }

            static readonly int[] TurnSteps = { 0, 4, 8 };

            /// <summary>
            /// The rounding made a material touch itself at the vertex v: one of the parts there gets a vertex of its own, at the exact place of a vertex that was
            /// merged into v, or a small way off. Where the part has a side in common with other walls, a small triangle between the two vertices closes
            /// the gap, so the boundary of every material stays closed. Of more than two parts one goes at a time, one in each round: a contact of more parts than
            /// there are rounds for stays.
            /// </summary>
            public bool TryPart(int v)
            {
                if (!is_live(v) || is_copy(v)) return false;
                foreach (int m in materials_at(v)) {
                    if (m <= 0) continue;
                    List<List<int>> fans = fans_at(v, m, out _);
                    if (fans.Count < 2 || fans.Count > MaxParts) continue;
                    int copy = add_vertex(v);
                    // (first the exact places, for any part)
                    foreach (bool exact in new[] { true, false })
                        foreach (List<int> fan in fans) {
                            List<Vector3d> places = exact ? places_lost(v) : places_beside(v, fan);
                            if (places.Count == 0) continue;
                            List<int> gaps = gaps_beside(v, fan, out List<Index2i> gapKeys);
                            foreach (Vector3d place in places) {
                                if (IsOver()) { take_vertex_back(); return false; }
                                if (try_part(v, copy, fan, gaps, gapKeys, place, fans.Count > 2 ? 1 : 0)) return true;
                            }
                        }
                    take_vertex_back();
                }
                return false;
            }

            /// <summary>
            /// The rounding made a material touch itself along the side a-b: one of the walls there, two triangles of one sheet, gets a corner of its own in the middle
            /// of the side, a small way off. The boundary of both materials of the wall runs through it then and stays closed. The steps do not count such contacts (a
            /// step may make one on the way), so this one may leave the material touching itself at both ends of the side: TryPart comes after it.
            /// </summary>
            public bool TryPartSide(int a, int b)
            {
                var one = new List<int>();
                var other = new List<int>();
                foreach (int t in vertTris[a]) {
                    if (corner_after(Tris[t], a, b) >= 0) add_sorted_unique(one, t);
                    if (corner_after(Tris[t], b, a) >= 0) add_sorted_unique(other, t);
                }
                // (no contact is left: a step before took it apart)
                if (one.Count + other.Count < 4) return false;
                Vector3d middle = (Pos[a] + Pos[b]) * 0.5;
                int v = append_vertex(middle, (OrigPos[a] + OrigPos[b]) * 0.5, a);
                double bound = Owner.vert_d2_bound(v, VComp, CompMaxAbs, CompDiag);
                foreach (int power in PartSteps)
                    foreach (int s in one)
                        foreach (int t in other) {
                            if (Sheets[s] != Sheets[t]) continue;
                            Vector3d n = area_normal(Pos, Tris[s]) + area_normal(Pos, Tris[t]);
                            double l = n.Length;
                            if (!(l > 0)) continue;
                            double step = ExactMeshBoolean.ldexp_exact(bound, -power);
                            var hosts = new List<int> { Math.Min(s, t), Math.Max(s, t) };
                            var parts = new List<Index3i>();
                            foreach (int h in hosts) { parts.Add(with_corner(Tris[h], a, v)); parts.Add(with_corner(Tris[h], b, v)); }
                            foreach (double way in new[] { step / l, -step / l }) {
                                if (IsOver()) { take_vertex_back(); return false; }
                                Pos[v] = middle + n * way;
                                if (try_split(hosts, parts, 2, v, way_led(new[] { a, b }, step), 3)) return true;
                            }
                        }
                take_vertex_back();
                return false;
            }

            bool is_copy(int v) { return Fans.CopyOf != null && Fans.CopyOf.ContainsKey(v); }

            // the triangles of the material at the vertex, fan by fan; seen: all of them, from outside of the material and with v first
            List<List<int>> fans_at(int v, int m, out List<List<Index3i>> seen)
            {
                var ids = new List<int>();
                var matTris = new List<Index3i>();
                foreach (int t in vertTris[v]) {
                    Index2i key = SheetKeys[Sheets[t]];
                    if (key.a != m && key.b != m) continue;
                    ids.Add(t);
                    Index3i s = key.a == m ? Tris[t] : new Index3i(Tris[t].a, Tris[t].c, Tris[t].b);
                    matTris.Add(s.a == v ? s : s.b == v ? new Index3i(s.b, s.c, s.a) : new Index3i(s.c, s.a, s.b));
                }
                int[] corners = pair_material_edges(Pos, matTris, null);
                var number = new Dictionary<int, int>();
                var fans = new List<List<int>>();
                seen = new List<List<Index3i>>();
                for (int i = 0; i < matTris.Count; ++i) {
                    int r = uf_find(corners, 3 * i);
                    if (!number.TryGetValue(r, out int n)) {
                        number[r] = n = fans.Count;
                        fans.Add(new List<int>());
                        seen.Add(new List<Index3i>());
                    }
                    fans[n].Add(ids[i]);
                    seen[n].Add(matTris[i]);
                }
                return fans;
            }

            // The triangles (v, the new vertex, w) that close the gap beside each side v-w of the part: these w; keys: the materials behind and in front of
            // them
            List<int> gaps_beside(int v, List<int> part, out List<Index2i> keys)
            {
                var gaps = new List<int>();
                keys = new List<Index2i>();
                var ends = new List<int>();
                foreach (int t in part)
                    for (int k = 0; k < 3; ++k) if (Tris[t][k] != v) add_sorted_unique(ends, Tris[t][k]);
                foreach (int w in ends) {
                    // how often the boundary of each material in the part runs from v to w, less how often it runs back
                    var materials = new List<int>();
                    var runs = new List<int>();
                    foreach (int t in part) {
                        if (!has_corner(Tris[t], w)) continue;
                        int run = corner_after(Tris[t], v, w) >= 0 ? 1 : -1;
                        Index2i key = SheetKeys[Sheets[t]];
                        count_run(materials, runs, key.a, run);
                        count_run(materials, runs, key.b, -run);
                    }
                    // (each wall counts once for and once against, so the sum is 0). The part's sides are v'-w after the step and the others v-w: with (v, v', w) the
                    // boundary of the material behind it runs from v' to w and from w to v
                    for (int i = 0; i < runs.Count; ++i)
                        for (int j = 0; j < runs.Count && runs[i] < 0; ++j)
                            for (; runs[i] < 0 && runs[j] > 0; ++runs[i], --runs[j]) {
                                gaps.Add(w);
                                keys.Add(new Index2i(materials[i], materials[j]));
                            }
                }
                return gaps;
            }

            static void count_run(List<int> materials, List<int> runs, int m, int run)
            {
                int i = materials.IndexOf(m);
                if (i < 0) { i = materials.Count; materials.Add(m); runs.Add(0); }
                runs[i] += run;
            }

            // where the new vertex may be: the exact places of the vertices merged into v
            List<Vector3d> places_lost(int v)
            {
                var places = new List<Vector3d>();
                if (Merged[v] != null)
                    foreach (int u in Merged[v]) places.Add(OrigPos[u]);
                return places;
            }

            // or a step into the part, off its walls or along one of its sides
            internal List<Vector3d> places_beside(int v, List<int> part)
            {
                var places = new List<Vector3d>();
                Vector3d inside = Vector3d.Zero, normal = Vector3d.Zero;
                var sides = new List<Vector3d>();
                var ends = new List<int>();
                double shortest = double.PositiveInfinity;
                foreach (int t in part) {
                    normal += area_normal(Pos, Tris[t]);
                    for (int k = 0; k < 3; ++k) if (Tris[t][k] != v) add_sorted_unique(ends, Tris[t][k]);
                }
                foreach (int w in ends) {
                    Vector3d way = Pos[w] - Pos[v];
                    double l = way.Length;
                    if (!(l > 0)) return places;
                    shortest = MathUtil.MinExact(shortest, l);
                    inside += way * (1 / l);
                    if (sides.Count < MaxPartSides) sides.Add(way * (1 / l));
                }
                double n = normal.Length, s = inside.Length;
                var ways = new List<Vector3d>();
                if (s > 0) ways.Add(inside * (1 / s));
                if (n > 0) { ways.Add(normal * (1 / n)); ways.Add(normal * (-1 / n)); }
                foreach (Vector3d side in sides) ways.Add(side);
                double bound = Owner.vert_d2_bound(v, VComp, CompMaxAbs, CompDiag);
                foreach (int power in PartSteps) {
                    double step = ExactMeshBoolean.ldexp_exact(bound, -power);
                    if (!(4 * step < shortest)) continue;
                    foreach (Vector3d way in ways) places.Add(Pos[v] + way * step);
                }
                return places;
            }

            const int MaxPartSides = 8, MaxParts = MaxSpotRounds + 1;
            static readonly int[] PartSteps = { 4, 8, 12, 16, 20 };

            // gives the part at v the vertex copy at the place, if that leaves fewer defects (worse: up to this many more)
            bool try_part(int v, int copy, List<int> part, List<int> gaps, List<Index2i> gapKeys, Vector3d place, int worse)
            {
                // (the copy stands for v and all that was merged into it, so its way is that of v)
                if (!(way_to(v, place) <= Owner.vert_d2_bound(copy, VComp, CompMaxAbs, CompDiag))) return false;
                Pos[copy] = place;
                var inc = new List<int>(vertTris[v].Count);
                foreach (int t in vertTris[v]) add_sorted_unique(inc, t);
                int limit = begin(inc, copy) + worse;
                int n = size;
                resize(n + gaps.Count);
                foreach (int t in part) Tris[t] = with_corner(Tris[t], v, copy);
                var left = new List<int>();
                foreach (int t in inc) left.Add(t);
                for (int i = 0; i < gaps.Count; ++i) {
                    int to = n + i;
                    Tris[to] = new Index3i(v, copy, gaps[i]);
                    // (renew_source finds the face at the side)
                    if (Prov != null) Prov[to] = Prov[part[0]];
                    set_wall(Tris, Sheets, Prov, SheetKeys, to, Tris[to], gapKeys[i].a, gapKeys[i].b);
                    left.Add(to);
                }
                left = net_walls(left);
                relink(left);
                if (!better(left, limit)) {
                    rollback();
                    return false;
                }
                if (Fans.AllSteps && Shift[v] > 0) Shift[copy] = Shift[v] + Pos[v].Distance(place);
                commit(left);
                ++Steps;
                return true;
            }

            // a new vertex that stands for v
            int add_vertex(int v)
            {
                int n = append_vertex(Pos[v], OrigPos[v], v);
                Shift[n] = Shift[v];
                Merged[n] = new List<int> { v };
                if (Merged[v] != null) foreach (int u in Merged[v]) Merged[n].Add(u);
                if (Fans.CopyOf == null) Fans.CopyOf = new Dictionary<int, int>();
                Fans.CopyOf[n] = v;
                return n;
            }

            // a new vertex in the component of like
            int append_vertex(Vector3d pos, Vector3d orig, int like)
            {
                int n = Pos.Length;
                Array.Resize(ref Pos, n + 1);
                Array.Resize(ref OrigPos, n + 1);
                Array.Resize(ref VComp, n + 1);
                Array.Resize(ref Shift, n + 1);
                Array.Resize(ref vertTris, n + 1);
                Array.Resize(ref Merged, n + 1);
                Pos[n] = pos;
                OrigPos[n] = orig;
                VComp[n] = VComp[like];
                vertTris[n] = new List<int>();
                Fans.Merged = Merged;
                return n;
            }

            void take_vertex_back()
            {
                int n = Pos.Length - 1;
                Array.Resize(ref Pos, n);
                Array.Resize(ref OrigPos, n);
                Array.Resize(ref VComp, n);
                Array.Resize(ref Shift, n);
                Array.Resize(ref vertTris, n);
                Array.Resize(ref Merged, n);
                Fans.Merged = Merged;
                if (Fans.CopyOf != null) Fans.CopyOf.Remove(n);
            }

            /// <summary>
            /// The repair of a sheet moves its vertices and does not see the cell behind: a small cell can be turned over then. If its exact places, rounded, give
            /// the cell its own side back and nothing gets worse, its vertices go back to them.
            /// </summary>
            public bool TryRestore(int[] shell)
            {
                var back = new List<int>();
                var inc = new List<int>();
                foreach (int v in shell) {
                    if (!is_live(v)) return false;
                    foreach (int t in vertTris[v]) add_sorted_unique(inc, t);
                    if (Merged[v] == null && Shift[v] == 0 && (Pos[v].x != OrigPos[v].x || Pos[v].y != OrigPos[v].y || Pos[v].z != OrigPos[v].z)) back.Add(v);
                }
                if (back.Count == 0) return false;
                var piece = new List<Index3i>();
                foreach (int t in inc) {
                    int own = 0;
                    foreach (int v in shell)
                        if (has_corner(Tris[t], v)) ++own;
                    if (own == 3) piece.Add(Tris[t]);
                }
                if (!TinySpots.is_closed(piece)) return false;

                int before = exact_volume_sign_of_tris(Pos, piece, out _);
                int limit = begin(inc) + 1;
                var places = new Vector3d[back.Count];
                for (int i = 0; i < places.Length; ++i) {
                    places[i] = Pos[back[i]];
                    Pos[back[i]] = OrigPos[back[i]];
                }
                int after = exact_volume_sign_of_tris(Pos, piece, out _);
                if (after != 0 && after != before && better(inc, limit)) {
                    commit(inc);
                    ++Steps;
                    return true;
                }
                for (int i = 0; i < places.Length; ++i) Pos[back[i]] = places[i];
                rollback();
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
                if (!Owner.is_flat(seen, Pos, OrigPos, VComp, CompMaxAbs, CompDiag, Merged, Shift, Fans.AllSteps, out Vector3d normal, out double extent)) return false;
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
                    if (Fans.AllSteps) carry(Shift, corners_of(seen), extent, Pos, OrigPos, Merged);
                    else add_shift(Shift, seen, extent);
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
                        || (Shift[ball[i]] > 0 && !(way_to(ball[i], Pos[keep]) <= Owner.vert_d2_bound(ball[i], VComp, CompMaxAbs, CompDiag)));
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
                    foreach (int v in ball)
                        Shift[keep] = MathUtil.MaxExact(Shift[keep], Fans.AllSteps && Shift[v] > 0 ? Shift[v] + Pos[v].Distance(Pos[keep]) : Shift[v]);
                    return true;
                }
                rollback();
                for (int i = 0; i < ball.Count; ++i) Merged[ball[i]] = oldMerged[i];
                return false;
            }

            // --- a step on the triangles inc: begin, change them (or add some at the end), relink, then commit or rollback

            // keeps the state before the step; the defects there are now
            // with a corner that the step gives to triangles, though none of inc has it
            int begin(List<int> inc, int corner)
            {
                given = corner;
                int had = begin(inc);
                given = -1;
                return had;
            }

            int given = -1;

            int begin(List<int> inc)
            {
                stepTris = inc;
                around.Clear();
                if (given >= 0) around.Add(given);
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
                if (has_all(now, oldShells)) return false;
                foreach (Index2i shell in oldShells)
                    if (!now.Contains(shell) && !Kept.Contains(shell)) Kept.Add(shell);
                return true;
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
                if (Prov != null && Fans.AllSteps)
                    foreach (int t in left) renew_source(t);
            }

            // A triangle that a step made from others can lie on the face of another one of them: at a flip the two new ones share out what both covered. If it is
            // farther from the face that it is said to come from than its corners can have moved, it gets the closest face of the step.
            internal void renew_source(int t)
            {
                double bound = 0;
                for (int k = 0; k < 3; ++k) bound = MathUtil.MaxExact(bound, Owner.vert_d2_bound(Tris[t][k], VComp, CompMaxAbs, CompDiag));
                // (only what is certain counts: a face that is hardly wider than the rounding of its corners has no certain plane)
                double least = distance_to_source(Prov[t], Tris[t], out _, out double noise) - noise;
                if (!(least > bound)) return;
                foreach (TriangleProvenance source in oldProv) {
                    double d = distance_to_source(source, Tris[t], out bool reversed, out noise) + noise;
                    if (!(d < least)) continue;
                    least = d;
                    Prov[t] = new TriangleProvenance { MeshIndex = source.MeshIndex, SourceTriangle = source.SourceTriangle, Reversed = reversed };
                }
            }

            // how far the corners of the triangle are from the plane of a face of an input, and whether it is turned the other way; infinite without a face.
            // noise: how much the rounding of the plane's normal can make of it
            internal double distance_to_source(TriangleProvenance source, Index3i t, out bool reversed, out double noise)
            {
                reversed = false;
                noise = 0;
                if (source.MeshIndex < 0) return double.PositiveInfinity;
                DMesh3 mesh = Owner.Inputs[source.MeshIndex];
                Index3i f = mesh.GetTriangle(source.SourceTriangle);
                Vector3d a = mesh.GetVertex(f.a), ab = mesh.GetVertex(f.b) - a, ac = mesh.GetVertex(f.c) - a, n = ab.Cross(ac);
                reversed = n.Dot(area_normal(Pos, t)) < 0;
                double most = 0, away = 0;
                for (int k = 0; k < 3; ++k) {
                    most = MathUtil.MaxExact(most, Math.Abs(n.Dot(Pos[t[k]] - a)));
                    away = MathUtil.MaxExact(away, a.Distance(Pos[t[k]]));
                }
                double l = n.Length;
                if (!(l > 0)) return double.PositiveInfinity;
                // (each difference of two corners is off by an ulp of the largest coordinate at most, and the products by as much of their size)
                noise = 4 * ulp_exact(MathUtil.MaxExact(max_abs(a), MathUtil.MaxExact(max_abs(mesh.GetVertex(f.b)), max_abs(mesh.GetVertex(f.c))))) * (ab.Length + ac.Length) / l * away;
                return most / l;
            }

            static double max_abs(Vector3d v) { return MathUtil.MaxExact(Math.Abs(v.x), MathUtil.MaxExact(Math.Abs(v.y), Math.Abs(v.z))); }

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
            internal int pinches(List<int> vertices, int abortAt)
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
                        List<int[]> fans = fan_neighbours(matTris, pair_material_edges(Pos, matTris, null), v, corners_at(matTris, new List<int> { v })[v]);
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
