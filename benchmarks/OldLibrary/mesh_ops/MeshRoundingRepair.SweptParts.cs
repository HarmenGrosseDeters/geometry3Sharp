using System;
using System.Collections.Generic;

namespace g3
{
    // An edit that jumps over a separate part (#3463, docs/internal/design/SAFE_ROUNDING.md section 9.4). The pair test sees the mesh before and after an edit,
    // not on the way: where a whole small part lies in the space the surface sweeps, no two triangles meet before or after, but the part has changed
    // from outside to inside (or back), and the result overlaps itself. Such an edit is refused. So is one that takes a part which crosses the surface to the
    // wrong side of it, whether the surface moves or the part.
    public partial class MeshRoundingRepair
    {
        // the edits refused because they would jump over a separate part
        internal int PartJumpsRefused;

        // for tests: Apply without the check on this thread
        [ThreadStatic] internal static bool AllowPartJumpsOnThisThread;

        // for tests: Apply on this thread asks for the side of a part anew for each of its corners
        [ThreadStatic] internal static bool AskPartsAnewOnThisThread;

        readonly List<int> sweptNear = new List<int>();
        readonly HashSet<int> removedNow = new HashSet<int>();

        // the boxes of the components at the start and their diagonals, and the components in ascending order of the diagonal
        List<AxisAlignedBox3d> partBox;
        double[] partDiagonal;
        int[] partsBySize;
        // so many of the smallest components are looked at one by one before the triangles near an edit are (a matter of speed only)
        const int PartsLookedAt = 64;

        // set with the components (component_scales)
        void measure_parts(List<AxisAlignedBox3d> boxes)
        {
            partBox = boxes;
            partSign = null;
            stayed.Clear();
            tooLarge.Clear();       // (ShapeTimestamp is that of a mesh, and this may be another one)
            tooLargeAt = -1;
            liesOn.Clear();
            partDiagonal = new double[boxes.Count];
            partsBySize = new int[boxes.Count];
            for (int c = 0; c < boxes.Count; ++c) {
                partDiagonal[c] = boxes[c].DiagonalLength;
                partsBySize[c] = c;
            }
            var keys = (double[])partDiagonal.Clone();
            Array.Sort(keys, partsBySize);
        }

        // can a component other than the two given ones be near the box and not larger than the length, going by the boxes at the start?
        bool may_have_part_near(AxisAlignedBox3d region, double largest, int part1, int part2)
        {
            region.Expand(maxLength);
            for (int i = 0; i < partsBySize.Length; ++i) {
                int c = partsBySize[i];
                if (partDiagonal[c] > largest)
                    return false;
                if (i == PartsLookedAt)
                    return true;
                if (c != part1 && c != part2 && partBox[c].Intersects(region))
                    return true;
            }
            return false;
        }

        // a proposal that moves more than two vertices at once, of any components (moves_to_wrong_side): the vertices with their new positions; else null
        Dictionary<int, Vector3d> movedMany;

        bool is_moved(int v) { return v == movedV || v == movedV2 || (movedMany != null && movedMany.ContainsKey(v)); }

        Vector3d pos_after(int v)
        {
            Vector3d p;
            return movedMany != null && movedMany.TryGetValue(v, out p) ? p : pos(v);
        }

        Triangle3d triangle_after(Index3i t) { return new Triangle3d(pos_after(t.a), pos_after(t.b), pos_after(t.c)); }

        // for a step that moves several vertices at once and does not go through improves: would the move take the surface over a separate part, or a part
        // to the wrong side? (tris: the triangles at the vertices. The mesh is not changed)
        internal bool moves_to_wrong_side(Dictionary<int, Vector3d> at, IEnumerable<int> tris)
        {
            if (AllowPartJumpsOnThisThread || at.Count == 0)
                return false;
            begin_edit();
            foreach (int t in tris) {
                removed.Add(t);
                added.Add(Mesh.GetTriangle(t));
            }
            movedMany = at;
            bool wrong = jumps_over_part() || part_moves_in();
            movedMany = null;
            begin_edit();
            if (wrong)
                PartJumpsRefused++;
            return wrong;
        }

        // a part that has a corner on each side of the surface crosses it, so an edit that takes it to one side removes a crossing of the edited triangles
        // (Script: improves_core has not counted them)
        bool a_crossing_may_go() { return Script != null || movedMany != null || cacheOldI > 0; }

        // the proposed edit (removed, added, with the moved corners in place) sweeps over a whole other component of the mesh, or over the last corner of one
        // that was on the right side of the surface.
        // The removed and the added triangles have the same border, so together they bound the swept space: a point is swept if its winding number in
        // (added - removed) is not 0, which is by how much the edit changes the winding number of the surface there. A part that is
        // removed in the end anyway may be jumped over (goes_anyway)
        bool jumps_over_part()
        {
            // (the components are those of the start: an edit never joins two)
            if (maxLengthC.Length < 2)
                return false;
            removedNow.Clear();
            removedNow.UnionWith(removed);
            partsNotIn.Clear();     // (part_moves_in, which is asked next for the same edit, uses them too)
            int part1 = componentOf[Mesh.GetTriangle(removed[0]).a], part2 = movedV2 >= 0 ? componentOf[movedV2] : part1;
            AxisAlignedBox3d swept = AxisAlignedBox3d.Empty;
            for (int i = 0; i < removed.Count; ++i) {
                Index3i t = Mesh.GetTriangle(removed[i]);
                swept.Contain(Mesh.GetVertex(t.a)); swept.Contain(Mesh.GetVertex(t.b)); swept.Contain(Mesh.GetVertex(t.c));
            }
            if (movedV >= 0) swept.Contain(movedPos);
            if (movedV2 >= 0) swept.Contain(movedPos2);
            HashSet<int> movedParts = null;
            if (movedMany != null) {
                movedParts = new HashSet<int>();
                foreach (KeyValuePair<int, Vector3d> m in movedMany) {
                    swept.Contain(m.Value);
                    movedParts.Add(componentOf[m.Key]);
                }
            }
            // (a part that is swept as a whole is not larger than the swept space; its box at the start: each corner has moved by the bound at most)
            bool crossing = a_crossing_may_go();
            double largest = crossing ? double.MaxValue : swept.DiagonalLength + 2 * maxLength;
            if (may_have_part_near(swept, largest, part1, part2) == false)
                return false;
            near_stored(swept);
            Triangle3d[] before = null, after = null;
            HashSet<int> seen = null;
            foreach (int x in new List<int>(sweptNear)) {
                Index3i u = Mesh.GetTriangle(x);
                int c = componentOf[u.a];
                if (c == part1 || c == part2 || partDiagonal[c] > largest || (movedParts != null && movedParts.Contains(c)))
                    continue;
                for (int k = 0; k < 3; ++k) {
                    int v = u[k];
                    Vector3d p = Mesh.GetVertex(v);
                    if (swept.Contains(p) == false || (seen != null && seen.Contains(v)))
                        continue;
                    if (before == null) {
                        if (swept_space_is_bounded() == false)
                            return false;
                        before = new Triangle3d[removed.Count];
                        for (int i = 0; i < before.Length; ++i) {
                            Index3i t = Mesh.GetTriangle(removed[i]);
                            before[i] = new Triangle3d(Mesh.GetVertex(t.a), Mesh.GetVertex(t.b), Mesh.GetVertex(t.c));
                        }
                        after = new Triangle3d[added.Count];
                        for (int i = 0; i < after.Length; ++i)
                            after[i] = triangle_after(added[i]);
                        seen = new HashSet<int>();
                    }
                    seen.Add(v);
                    int change;
                    Swept s = is_swept(p, before, after, out change);
                    if (s == Swept.No)
                        continue;
                    if (all_swept(v, swept, before, after))
                        return true;
                    // (raised, the number is wrong for a solid part, lowered for a hollow space)
                    if (crossing && s != Swept.StaysOn && (change == 0 || (change > 0) == (part_sign(c) > 0)) && leaves_right_side(v))
                        return true;
                }
            }
            return false;
        }

        // StaysOn: p may lie on the surface both before and after the edit; Yes with the change 0: before or after it
        enum Swept { No, Yes, StaysOn }

        static Swept is_swept(Vector3d p, Triangle3d[] before, Triangle3d[] after, out int change)
        {
            int n0, n1;
            change = 0;
            bool off0 = UpwardCrossings(p, before, out n0), off1 = UpwardCrossings(p, after, out n1);
            if (off0 == false || off1 == false)
                return off0 || off1 ? Swept.Yes : Swept.StaysOn;
            change = n1 - n0;
            return change != 0 ? Swept.Yes : Swept.No;
        }

        // the part of v is swept as a whole. (A corner on the surface, where the part touches it, decides nothing: the other corners do)
        bool all_swept(int v, AxisAlignedBox3d swept, Triangle3d[] before, Triangle3d[] after)
        {
            List<int> part = part_within(v, swept);
            if (part == null)
                return false;
            bool known = false;
            foreach (int u in part) {
                int change;
                if (is_swept(Mesh.GetVertex(u), before, after, out change) == Swept.No)
                    return false;
                known |= change != 0;
            }
            return known && goes_anyway(triangles_of(part)) == false;
        }

        // the vertices of the part of v, or null if it reaches out of the box
        List<int> part_within(int v, AxisAlignedBox3d region)
        {
            var part = new List<int> { v };
            var mine = new HashSet<int> { v };
            for (int i = 0; i < part.Count; ++i)
                foreach (int w in Mesh.VtxVerticesItr(part[i])) {
                    if (region.Contains(Mesh.GetVertex(w)) == false)
                        return null;
                    if (mine.Add(w))
                        part.Add(w);
                }
            return part;
        }

        int[] triangles_of(List<int> part)
        {
            var tris = new List<int>();
            foreach (int v in part)
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (Mesh.GetTriangle(t).a == v)
                        tris.Add(t);
            return tris.ToArray();
        }

        // a closed part that remove_tiny_components removes whatever the edits to come do: it was below the resolution before the edits, which removes it if
        // an edit has touched it or will, or its volume is numerically zero, which removes it if none does. (Zero now alone is not enough: a later edit can
        // give it a volume again)
        bool goes_anyway(int[] tris)
        {
            var comp = new List<int>(tris);
            Before start = before_of(comp);
            if (start == null || start.Exact == false || start.BelowResolution == false)
                return false;
            bool edited = false;
            double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
            Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(tris[0]).a);
            foreach (int t in tris) {
                Index3i te = Mesh.GetTriEdges(t), tv = Mesh.GetTriangle(t);
                if (Mesh.IsBoundaryEdge(te.a) || Mesh.IsBoundaryEdge(te.b) || Mesh.IsBoundaryEdge(te.c))
                    return false;
                edited |= touched.Contains(tv.a) || touched.Contains(tv.b) || touched.Contains(tv.c);
                Vector3d a = Mesh.GetVertex(tv.a), b = Mesh.GetVertex(tv.b), c = Mesh.GetVertex(tv.c);
                sum += 0.5 * (b - a).Cross(c - a).Length;
                volume += (a - o).Dot((b - o).Cross(c - o)) / 6;
                tripleNorms += (a - o).Length * (b - o).Length * (c - o).Length;
                largest = Math.Max(largest, Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)));
            }
            return edited || numerically_zero_volume(Mesh, comp, volume, sum, largest, tripleNorms);
        }

        // the counterpart where the part itself moves: the edit moves or removes the last corner of a part that was on the right side of the rest of the mesh
        bool part_moves_in()
        {
            if (maxLengthC.Length < 2 || a_crossing_may_go() == false)
                return false;
            AxisAlignedBox3d region = AxisAlignedBox3d.Empty;
            var corners = new List<int>();
            for (int i = 0; i < removed.Count; ++i) {
                Index3i t = Mesh.GetTriangle(removed[i]);
                for (int k = 0; k < 3; ++k) {
                    region.Contain(Mesh.GetVertex(t[k]));
                    if (corners.Contains(t[k]) == false && (movedMany != null || is_moved(t[k]) || is_removed(t[k])))
                        corners.Add(t[k]);
                }
            }
            if (corners.Count == 0)
                return false;
            if (movedV >= 0) region.Contain(movedPos);
            if (movedV2 >= 0) region.Contain(movedPos2);
            if (movedMany != null)
                foreach (Vector3d p in movedMany.Values)
                    region.Contain(p);
            if (movedMany == null && may_have_part_near(region, double.MaxValue, componentOf[corners[0]], componentOf[corners[0]]) == false)
                return false;
            near_stored(region);
            var others = new List<int>(sweptNear);
            foreach (int v in corners) {
                int c = componentOf[v];
                // (a corner changes the side only where the rest meets the way it goes; that of a removed vertex is the edge to the kept one, if there is one)
                AxisAlignedBox3d way = region;
                if (is_moved(v) || (v == vanishing && movedV >= 0)) {
                    way = new AxisAlignedBox3d(Mesh.GetVertex(v));
                    way.Contain(v == vanishing ? movedPos : pos_after(v));
                }
                // (several vertices: the rest may move over the corner, too)
                bool meets = movedMany != null;
                for (int i = 0; i < others.Count && meets == false; ++i) {
                    Index3i t = Mesh.GetTriangle(others[i]);
                    if (componentOf[t.a] == c)
                        continue;
                    var b = new AxisAlignedBox3d(Mesh.GetVertex(t.a));
                    b.Contain(Mesh.GetVertex(t.b)); b.Contain(Mesh.GetVertex(t.c));
                    // (AxisAlignedBox3d.Intersects leaves out boxes that only touch, as those of a flat triangle and a corner that ends on it)
                    meets = b.Min.x <= way.Max.x && way.Min.x <= b.Max.x && b.Min.y <= way.Max.y && way.Min.y <= b.Max.y && b.Min.z <= way.Max.z && way.Min.z <= b.Max.z;
                }
                if (meets && leaves_right_side(v))
                    return true;
            }
            return false;
        }

        // the edit removes all triangles of the vertex
        bool is_removed(int v)
        {
            for (int i = 0; i < added.Count; ++i)
                if (added[i].a == v || added[i].b == v || added[i].c == v)
                    return false;
            foreach (int t in Mesh.VtxTrianglesItr(v))
                if (removedNow.Contains(t) == false)
                    return false;
            return true;
        }

        // so many corners of a part are looked at in no_corner_stays (a matter of speed: the search ends at the first corner on the right side, which a part
        // of that size has unless all of it lies within the rounding of the surface); a larger part is not judged
        const int CornersLookedAt = 1000;

        // before the edit the corner v is on the right side of the rest or on the surface, after it no corner of its part is on the right side.
        // The right side: outside of the rest (its winding number is 0 or less) for a solid part, inside (1 or more) for a hollow space
        bool leaves_right_side(int v)
        {
            int c = componentOf[v], n, sign = part_sign(c);
            // (an open part has no side)
            if (sign == 0 || (winding_of_rest(Mesh.GetVertex(v), c, false, out n) && (sign > 0 ? n > 0 : n <= 0)))
                return false;
            return no_corner_stays(v, c, sign > 0);
        }

        // 1 for a solid component, -1 for a hollow space, 0 for an open one or one without a volume: as it is when the first of them is asked for (a thin
        // part can be inside out for a while during the edits)
        int[] partSign;
        int part_sign(int c)
        {
            if (partSign == null) {
                partSign = new int[partBox.Count];
                var tris = new List<int>[partSign.Length];
                foreach (int t in Mesh.TriangleIndices()) {
                    int k = componentOf[Mesh.GetTriangle(t).a];
                    (tris[k] ?? (tris[k] = new List<int>())).Add(t);
                }
                for (int k = 0; k < tris.Length; ++k)
                    if (tris[k] != null && is_closed(tris[k]))
                        partSign[k] = gs.MeshPostRepairCleanup.volume_sign(Mesh, tris[k].ToArray());
            }
            return partSign[c];
        }

        // the vertices of the parts that no_corner_stays has said no for, in the proposed edit: the answer is that of the part, not of the vertex asked for
        readonly HashSet<int> partsNotIn = new HashSet<int>();
        // by component: the corner that was on the right side the last time. It is looked at first, as it mostly is again (the answer does not depend on the order)
        readonly Dictionary<int, int> stayed = new Dictionary<int, int>();

        // after the edit no corner of the part of v (of the component c) is on the right side of the rest
        bool no_corner_stays(int v, int c, bool solid)
        {
            if (partsNotIn.Contains(v) && AskPartsAnewOnThisThread == false)
                return false;
            // (the size first: a part that is too large is not judged, and finding its corners is nothing beside their rays. With the rays first, edits
            // beside a large part that lies on the wrong side took thousands of them each, which no limit counts, #2359)
            List<int> part = part_of_at_most(v, CornersLookedAt);
            if (part == null)
                return false;
            // (part keeps its order, which goes_anyway sums by)
            int first = AskPartsAnewOnThisThread == false && stayed.TryGetValue(c, out int last) ? Math.Max(0, part.IndexOf(last)) : 0;
            bool known = false, stays = false;
            for (int i = 0; i < part.Count && stays == false; ++i) {
                int u = part[i == 0 ? first : i <= first ? i - 1 : i];
                if (corner_stays(u, c, solid, ref known)) {
                    stayed[c] = u;
                    stays = true;
                }
            }
            if (stays == false && known && goes_anyway(triangles_of(part)) == false)
                return true;
            partsNotIn.UnionWith(part);
            return false;
        }

        // the corner u, which the edit keeps, is on the right side of the rest, or the middle of one of its triangles where the corner tells nothing. known: it tells something
        bool corner_stays(int u, int c, bool solid, ref bool known)
        {
            if (is_removed(u))
                return false;
            ++CornersJudged;
            if (winding_of_rest(pos_after(u), c, true, out int n) == false)
                return a_triangle_stays(u, c, solid);
            known = true;
            return solid ? n <= 0 : n > 0;
        }

        // for tests: the corners that no_corner_stays has cast rays for
        internal long CornersJudged;
        // for tests: the points that the triangles above were looked for
        internal long PartRays;

        // vertices of parts that part_of_at_most has found to be too large. The answer is that of the part and holds until the mesh is edited. The same
        // large part is asked for with nearly every proposed edit beside it, and each time its first vertices were counted again (#4338)
        readonly HashSet<int> tooLarge = new HashSet<int>();
        int tooLargeAt = -1;
        // for tests: the vertices that part_of_at_most has counted
        internal long PartVerticesCounted;

        // the vertices connected to v, or null if they are more than most
        List<int> part_of_at_most(int v, int most)
        {
            if (tooLargeAt != Mesh.ShapeTimestamp) {
                tooLarge.Clear();
                tooLargeAt = Mesh.ShapeTimestamp;
            }
            bool remember = AskPartsAnewOnThisThread == false;
            if (remember && tooLarge.Contains(v))
                return null;
            var part = new List<int> { v };
            var mine = new HashSet<int> { v };
            for (int i = 0; i < part.Count; ++i)
                foreach (int w in Mesh.VtxVerticesItr(part[i]))
                    if (mine.Add(w)) {
                        if (part.Count == most) {
                            PartVerticesCounted += part.Count;
                            if (remember)
                                tooLarge.UnionWith(part);
                            return null;
                        }
                        part.Add(w);
                    }
            PartVerticesCounted += part.Count;
            return part;
        }

        // the corner u lies on the rest after the edit and tells nothing: is the middle of one of its triangles on the right side? (Parts that touch along
        // edges and faces have most of their corners there)
        bool a_triangle_stays(int u, int c, bool solid)
        {
            foreach (int t in Mesh.VtxTrianglesItr(u))
                if (removedNow.Contains(t) == false && middle_stays(Mesh.GetTriangle(t), c, solid))
                    return true;
            for (int i = 0; i < added.Count; ++i)
                if ((added[i].a == u || added[i].b == u || added[i].c == u) && middle_stays(added[i], c, solid))
                    return true;
            return false;
        }

        bool middle_stays(Index3i t, int c, bool solid)
        {
            int n;
            return winding_of_rest((pos_after(t.a) + pos_after(t.b) + pos_after(t.c)) / 3, c, true, out n) && (solid ? n <= 0 : n > 0);
        }

        // by point: a triangle that winding_of_rest could not tell its side of
        readonly Dictionary<Vector3d, int> liesOn = new Dictionary<Vector3d, int>();

        // the winding number of all components but c at p, before or after the edit. False if p may lie on one of their triangles
        bool winding_of_rest(Vector3d p, int c, bool afterEdit, out int winding)
        {
            winding = 0;
            // (the triangle that said so the last time: one is enough. Parts stored twice have all their corners on the rest)
            if (AskPartsAnewOnThisThread == false && liesOn.TryGetValue(p, out int on) && Mesh.IsTriangle(on) && (afterEdit == false || removedNow.Contains(on) == false)) {
                Index3i tv = Mesh.GetTriangle(on);
                int notCounted = 0;
                if (componentOf[tv.a] != c && AddCrossing(p, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c), ref notCounted) == false)
                    return false;
            }
            var above = new AxisAlignedBox3d(p);
            above.Max.z = double.MaxValue;
            ++PartRays;
            near_stored(above);
            foreach (int t in sweptNear) {
                Index3i tv = Mesh.GetTriangle(t);
                if (componentOf[tv.a] != c && (afterEdit == false || removedNow.Contains(t) == false)
                    && AddCrossing(p, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c), ref winding) == false) {
                    liesOn[p] = t;
                    return false;
                }
            }
            for (int i = 0; afterEdit && i < added.Count; ++i)
                if (componentOf[added[i].a] != c && AddCrossing(p, pos_after(added[i].a), pos_after(added[i].b), pos_after(added[i].c), ref winding) == false)
                    return false;
            return true;
        }

        bool is_closed(List<int> tris)
        {
            foreach (int t in tris) {
                Index3i te = Mesh.GetTriEdges(t);
                if (Mesh.IsBoundaryEdge(te.a) || Mesh.IsBoundaryEdge(te.b) || Mesh.IsBoundaryEdge(te.c))
                    return false;
            }
            return true;
        }

        // sweptNear: the triangles near the box. (near reads the stored positions: it may build its tree anew)
        void near_stored(AxisAlignedBox3d region)
        {
            int saveV = movedV, saveV2 = movedV2;
            movedV = movedV2 = -1;
            near(region, sweptNear);
            movedV = saveV; movedV2 = saveV2;
        }

        // the removed and the added triangles have the same border, by position (not so for an edit at the rim of an open sheet: nothing is enclosed there)
        bool swept_space_is_bounded()
        {
            // (a tuple: the default hash of a KeyValuePair reads its first position only, and all edges at it would collide)
            var edges = new Dictionary<(Vector3d, Vector3d), int>();
            void count(Vector3d a, Vector3d b, int sign)
            {
                int c = compare_positions(a, b);
                if (c == 0)
                    return;
                var k = c < 0 ? (a, b) : (b, a);
                int n;
                edges.TryGetValue(k, out n);
                edges[k] = n + (c < 0 ? sign : -sign);
            }
            for (int i = 0; i < removed.Count; ++i) {
                Index3i t = Mesh.GetTriangle(removed[i]);
                for (int k = 0; k < 3; ++k)
                    count(key(Mesh.GetVertex(t[k])), key(Mesh.GetVertex(t[(k + 1) % 3])), -1);
            }
            for (int i = 0; i < added.Count; ++i) {
                Triangle3d t = triangle_after(added[i]);
                count(key(t.V0), key(t.V1), 1); count(key(t.V1), key(t.V2), 1); count(key(t.V2), key(t.V0), 1);
            }
            foreach (int n in edges.Values)
                if (n != 0)
                    return false;
            return true;
        }

        /// <summary>
        /// the winding number of the triangles at p, if they bound a space: how often the ray from p in the direction +z leaves it minus how often it
        /// enters it. Exact: the ray is moved sideways symbolically (half-open rule), so that it meets no edge. False if p may lie on a triangle
        /// </summary>
        internal static bool UpwardCrossings(Vector3d p, Triangle3d[] triangles, out int crossings)
        {
            crossings = 0;
            for (int i = 0; i < triangles.Length; ++i)
                if (AddCrossing(p, triangles[i].V0, triangles[i].V1, triangles[i].V2, ref crossings) == false)
                    return false;
            return true;
        }

        // UpwardCrossings for one triangle
        static bool AddCrossing(Vector3d p, Vector3d a, Vector3d b, Vector3d c, ref int crossings)
        {
            if (p.z > Math.Max(a.z, Math.Max(b.z, c.z)) || p.x < Math.Min(a.x, Math.Min(b.x, c.x)) || p.x > Math.Max(a.x, Math.Max(b.x, c.x))
                || p.y < Math.Min(a.y, Math.Min(b.y, c.y)) || p.y > Math.Max(a.y, Math.Max(b.y, c.y)))
                return true;
            // (the side of the plane first: also a vertical or degenerate triangle can hold p)
            int side = ExactPredicates.Orient3d(a, b, c, p);
            if (side == 0 && p.z >= Math.Min(a.z, Math.Min(b.z, c.z)))
                return false;
            int cover = EdgePassing(p, a, b) + EdgePassing(p, b, c) + EdgePassing(p, c, a);
            // (seen from above counterclockwise: the normal points up; Orient3d is negative for p below such a triangle)
            if (cover > 0 && side < 0) crossings++;
            else if (cover < 0 && side > 0) crossings--;
            return true;
        }

        // the edge a -> b seen from above passes the ray from p in the direction +x upwards (1), downwards (-1) or not (0). An edge and its reverse
        // cancel, also where p lies on it
        static int EdgePassing(Vector3d p, Vector3d a, Vector3d b)
        {
            bool up = a.y <= p.y && p.y < b.y, down = b.y <= p.y && p.y < a.y;
            if (up == false && down == false)
                return 0;
            double o = ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(p.x, p.y));
            return up && o > 0 ? 1 : down && o < 0 ? -1 : 0;
        }
    }
}
