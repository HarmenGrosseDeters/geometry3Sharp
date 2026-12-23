using System;
using System.Collections.Generic;

namespace g3
{
    // An edit that jumps over a separate part (#3463, docs/design/SAFE_ROUNDING.md section 9.4). The pair test sees the mesh before and after an edit,
    // not on the way: where a whole small part lies in the space the surface sweeps, no two triangles meet before or after, but the part has changed
    // from outside to inside (or back), and the result overlaps itself. Such an edit is refused.
    public partial class MeshRoundingRepair
    {
        // the edits refused because they would jump over a separate part
        internal int PartJumpsRefused;

        // for tests: Apply without the check on this thread
        [ThreadStatic] internal static bool AllowPartJumpsOnThisThread;

        readonly List<int> sweptNear = new List<int>();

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
        bool may_have_small_part_near(AxisAlignedBox3d region, double largest, int part1, int part2)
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

        // the proposed edit (removed, added, with the moved corners in place) sweeps over a whole other component of the mesh.
        // The removed and the added triangles have the same border, so together they bound the swept space: a point is swept if its winding number in
        // (added - removed) is not 0, which is by how much the edit changes the winding number of the surface there. A part with a corner that is not
        // swept is not jumped over: it meets the surface before or after the edit, or it is not reached at all. Where it met the surface before (the
        // rounding made them cross) and no longer does, the edit must have moved the surface to the right side of it. A part that is
        // removed in the end anyway may be jumped over (goes_anyway)
        bool jumps_over_part()
        {
            // (the components are those of the start: an edit never joins two)
            if (maxLengthC.Length < 2)
                return false;
            int part1 = componentOf[Mesh.GetTriangle(removed[0]).a], part2 = movedV2 >= 0 ? componentOf[movedV2] : part1;
            AxisAlignedBox3d swept = AxisAlignedBox3d.Empty;
            for (int i = 0; i < removed.Count; ++i) {
                Index3i t = Mesh.GetTriangle(removed[i]);
                swept.Contain(Mesh.GetVertex(t.a)); swept.Contain(Mesh.GetVertex(t.b)); swept.Contain(Mesh.GetVertex(t.c));
            }
            if (movedV >= 0) swept.Contain(movedPos);
            if (movedV2 >= 0) swept.Contain(movedPos2);
            // (a part that crosses the surface may reach out of the box a little)
            AxisAlignedBox3d around = swept;
            around.Expand(swept.DiagonalLength);
            // (a component is small enough only if its box at the start is: each corner has moved by the bound at most)
            double largest = around.DiagonalLength + 2 * maxLength;
            if (may_have_small_part_near(swept, largest, part1, part2) == false)
                return false;
            near_stored(swept);
            HashSet<int> seen = null;
            Triangle3d[] before = null, after = null;
            foreach (int x in new List<int>(sweptNear)) {
                Index3i u = Mesh.GetTriangle(x);
                int c = componentOf[u.a];
                if (c == part1 || c == part2 || partDiagonal[c] > largest || (seen != null && seen.Contains(u.a)))
                    continue;
                // (nearly every triangle near an edit is of a part that reaches farther: no exact test is made for it)
                if (around.Contains(Mesh.GetVertex(u.a)) == false || around.Contains(Mesh.GetVertex(u.b)) == false || around.Contains(Mesh.GetVertex(u.c)) == false)
                    continue;
                if (seen == null)
                    seen = new HashSet<int>();
                List<int> part = part_within(u.a, around, seen);
                if (part == null)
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
                        after[i] = triangle(added[i]);
                }
                // how much the edit changes the winding number at the corners of the part
                bool all = true;
                int change = 0;
                foreach (int v in part) {
                    int n0, n1;
                    Vector3d p = Mesh.GetVertex(v);
                    if (swept.Contains(p) == false) {
                        all = false;
                        continue;
                    }
                    // (a corner on the surface, where the part touches it, decides nothing: the other corners do)
                    if (UpwardCrossings(p, after, out n1) == false || UpwardCrossings(p, before, out n0) == false)
                        continue;
                    if (n1 == n0) all = false;
                    else change = n1 - n0;
                }
                if (change == 0)
                    continue;
                int[] tris = triangles_of(part);
                if (goes_anyway(tris))
                    continue;
                if (all || ends_on_wrong_side(part, tris, change, after))
                    return true;
            }
            return false;
        }

        // the vertices of the part of v, or null if it reaches out of the box. All visited are added to seen: a part that
        // reaches one of an earlier part is that part, which was judged or reached out
        List<int> part_within(int v, AxisAlignedBox3d region, HashSet<int> seen)
        {
            var part = new List<int> { v };
            var mine = new HashSet<int> { v };
            bool within = true;
            for (int i = 0; i < part.Count && within; ++i)
                foreach (int w in Mesh.VtxVerticesItr(part[i])) {
                    if (seen.Contains(w) || region.Contains(Mesh.GetVertex(w)) == false) {
                        within = false;
                        break;
                    }
                    if (mine.Add(w))
                        part.Add(w);
                }
            seen.UnionWith(mine);
            return within ? part : null;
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

        // some corners of the part are swept, with the given change of the winding number, others not: it met the surface before. True if it no longer
        // does and is where it does not belong: a solid part inside the rest (the edit has raised the winding number there, to 1 or more), or a hollow space
        // outside of it (lowered, to 0 or less)
        bool ends_on_wrong_side(List<int> part, int[] tris, int change, Triangle3d[] after)
        {
            // (an open part has no side)
            foreach (int t in tris) {
                Index3i te = Mesh.GetTriEdges(t);
                if (Mesh.IsBoundaryEdge(te.a) || Mesh.IsBoundaryEdge(te.b) || Mesh.IsBoundaryEdge(te.c))
                    return false;
            }
            int sign = gs.MeshPostRepairCleanup.volume_sign(Mesh, tris);
            if (sign * change <= 0)
                return false;
            // the winding number of the rest after the edit: all triangles above the part
            var above = AxisAlignedBox3d.Empty;
            foreach (int v in part)
                above.Contain(Mesh.GetVertex(v));
            above.Max.z = double.MaxValue;
            var skip = new HashSet<int>(removed);
            skip.UnionWith(tris);
            near_stored(above);
            var rest = new List<Triangle3d>(after);
            foreach (int t in sweptNear) {
                if (skip.Contains(t))
                    continue;
                Index3i tv = Mesh.GetTriangle(t);
                rest.Add(new Triangle3d(Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));
            }
            Triangle3d[] surface = rest.ToArray();
            bool known = false;
            int winding = 0;
            foreach (int v in part) {
                int n;
                if (UpwardCrossings(Mesh.GetVertex(v), surface, out n) == false)
                    continue;
                if (known && n != winding)
                    return false;
                winding = n;
                known = true;
            }
            return known && (sign > 0 ? winding > 0 : winding <= 0);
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
            var edges = new Dictionary<KeyValuePair<Vector3d, Vector3d>, int>();
            void count(Vector3d a, Vector3d b, int sign)
            {
                int c = compare_positions(a, b);
                if (c == 0)
                    return;
                var k = c < 0 ? new KeyValuePair<Vector3d, Vector3d>(a, b) : new KeyValuePair<Vector3d, Vector3d>(b, a);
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
                Triangle3d t = triangle(added[i]);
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
            for (int i = 0; i < triangles.Length; ++i) {
                Vector3d a = triangles[i].V0, b = triangles[i].V1, c = triangles[i].V2;
                if (p.z > Math.Max(a.z, Math.Max(b.z, c.z)) || p.x < Math.Min(a.x, Math.Min(b.x, c.x)) || p.x > Math.Max(a.x, Math.Max(b.x, c.x))
                    || p.y < Math.Min(a.y, Math.Min(b.y, c.y)) || p.y > Math.Max(a.y, Math.Max(b.y, c.y)))
                    continue;
                // (the side of the plane first: also a vertical or degenerate triangle can hold p)
                int side = ExactPredicates.Orient3d(a, b, c, p);
                if (side == 0 && p.z >= Math.Min(a.z, Math.Min(b.z, c.z)))
                    return false;
                int cover = EdgePassing(p, a, b) + EdgePassing(p, b, c) + EdgePassing(p, c, a);
                // (seen from above counterclockwise: the normal points up; Orient3d is negative for p below such a triangle)
                if (cover > 0 && side < 0) crossings++;
                else if (cover < 0 && side > 0) crossings--;
            }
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
