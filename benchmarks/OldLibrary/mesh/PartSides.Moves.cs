using System;
using System.Collections.Generic;

namespace g3
{
    // Many vertices move at once (smoothing, projection; #3730) and no triangle crosses another one at the end: did the surface S of one part move past another
    // part? A vertex q of that part tells, by the winding number of S around it before (S and q at their old places) and after.
    //
    // First S moves and q waits. The winding number changes by the sum of the winding numbers around q of the prisms the triangles of S sweep: the new triangle, the
    // old one reversed and three sides, which neighbours share and which cancel. Only a prism whose box holds q counts, and its new triangle is not farther from
    // q than the longest move. Then q moves, and every triangle of the new S it goes through counts. So the triangles near q decide, exactly.
    internal sealed partial class PartSides
    {
        readonly List<int> moveNear = new List<int>();
        Action<int> moveCandidate;
        // per other part near the probe: the change of its winding number
        readonly List<Index2i> moveChange = new List<Index2i>();
        // triangles that changed it, and whether the way of the probe did
        readonly List<int> moveBy = new List<int>();
        bool moveByProbe;

        /// <summary>
        /// The parts that another part moved past since the positions oldPos (by vertex id): calls revert for vertices whose moves did it. moved: does the vertex have another
        /// place than in oldPos; longest: at least the longest move in x, y and z; triangles: the current ones. The number of these parts
        /// </summary>
        public int FindPassed(Vector3d[] oldPos, Func<int, bool> moved, Vector3d longest, TriangleHashGrid triangles, Action<int> revert)
        {
            if (moveCandidate == null) moveCandidate = moveNear.Add;
            int found = 0;
            for (int p = 0; p < partProbe.Length; ++p) {
                if (partProbe[p] < 0)
                    continue;
                Index3i t = mesh.GetTriangle(partProbe[p]);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int k = 0; k < 3; ++k) {
                    box.Contain(oldPos[t[k]]);
                    box.Contain(mesh.GetVertex(t[k]));
                }
                box.Min -= longest; box.Max += longest;
                moveNear.Clear();
                triangles.Query(box, moveCandidate);
                bool probeMoves = moved(t.a) || moved(t.b) || moved(t.c);
                int n = 0;
                for (int i = 0; i < moveNear.Count; ++i) {
                    int tid = moveNear[i];
                    if (partOfTri[tid] == p)
                        continue;
                    Index3i u = mesh.GetTriangle(tid);
                    if (probeMoves || moved(u.a) || moved(u.b) || moved(u.c))
                        moveNear[n++] = tid;
                }
                moveNear.RemoveRange(n, moveNear.Count - n);
                if (n == 0)
                    continue;
                moveBy.Clear();
                moveByProbe = false;
                if (probe_passed(p, t, oldPos, moved) == false)
                    continue;
                bool any = false;
                void back(int v) { if (moved(v)) { revert(v); any = true; } }
                foreach (int tid in moveBy) {
                    Index3i u = mesh.GetTriangle(tid);
                    back(u.a); back(u.b); back(u.c);
                }
                if (moveByProbe) { back(t.a); back(t.b); back(t.c); }
                if (any)
                    found++;
            }
            return found;
        }

        // the vertices of the probe agree, unless the part touches another one (a vertex on it says nothing) or crosses it (not judged)
        bool probe_passed(int part, Index3i t, Vector3d[] oldPos, Func<int, bool> moved)
        {
            bool any = false;
            for (int k = 0; k < 3; ++k) {
                Vector3d q0 = oldPos[t[k]], q1 = mesh.GetVertex(t[k]);
                if (vertex_passed(part, q0, q1, oldPos, moved)) {
                    if (touches_near(ref q0, ref q1, oldPos) == false)
                        any = true;
                } else if (touches_near(ref q0, ref q1, oldPos) == false)
                    return false;
            }
            return any;
        }

        bool touches_near(ref Vector3d q0, ref Vector3d q1, Vector3d[] oldPos)
        {
            foreach (int tid in moveNear) {
                Index3i u = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(u.a), b = mesh.GetVertex(u.b), c = mesh.GetVertex(u.c);
                if (ShellNesting.IsOnTriangle(ref a, ref b, ref c, ref q1) || ShellNesting.IsOnTriangle(ref oldPos[u.a], ref oldPos[u.b], ref oldPos[u.c], ref q0))
                    return true;
            }
            return false;
        }

        bool vertex_passed(int part, Vector3d q0, Vector3d q1, Vector3d[] oldPos, Func<int, bool> moved)
        {
            moveChange.Clear();
            bool exact = true;
            foreach (int tid in moveNear) {
                Index3i u = mesh.GetTriangle(tid);
                int change = 0;
                if (moved(u.a) || moved(u.b) || moved(u.c)) {
                    change = PrismWinding(u, oldPos, mesh, ref q0);
                    if (change != 0)
                        moveBy.Add(tid);
                }
                if (q0 != q1 && exact) {
                    int through = SegmentCrossing(mesh.GetVertex(u.a), mesh.GetVertex(u.b), mesh.GetVertex(u.c), ref q0, ref q1, out bool sure);
                    exact &= sure;
                    moveByProbe |= through != 0;
                    change += through;
                }
                add_change(partOfTri[tid], change);
            }
            if (exact == false) {
                // (the way goes through an edge or along a triangle: the winding numbers at both ends, from all triangles of the new surface)
                moveByProbe = true;
                moveChange.Clear();
                foreach (int tid in moveNear)
                    if (moved(mesh.GetTriangle(tid).a) || moved(mesh.GetTriangle(tid).b) || moved(mesh.GetTriangle(tid).c))
                        add_change(partOfTri[tid], PrismWinding(mesh.GetTriangle(tid), oldPos, mesh, ref q0));
                foreach (int tid in mesh.TriangleIndices()) {
                    if (partOfTri[tid] == part)
                        continue;
                    Index3i u = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(u.a), b = mesh.GetVertex(u.b), c = mesh.GetVertex(u.c);
                    add_change(partOfTri[tid], ShellNesting.RayCrossing(ref a, ref b, ref c, ref q1) - ShellNesting.RayCrossing(ref a, ref b, ref c, ref q0));
                }
            }
            foreach (Index2i c in moveChange)
                if (c.b != 0)
                    return true;
            return false;
        }

        void add_change(int part, int change)
        {
            if (change == 0)
                return;
            for (int i = 0; i < moveChange.Count; ++i)
                if (moveChange[i].a == part) {
                    moveChange[i] = new Index2i(part, moveChange[i].b + change);
                    return;
                }
            moveChange.Add(new Index2i(part, change));
        }

        /// <summary>
        /// The winding number around q of the closed surface that triangle t sweeps from the positions oldPos to those in the mesh. For q on it that of a point moved as
        /// in ShellNesting.RayCrossing, so that the sum over a closed surface is right in any case
        /// </summary>
        internal static int PrismWinding(Index3i t, Vector3d[] oldPos, DMesh3 mesh, ref Vector3d q)
        {
            Vector3d a0 = oldPos[t.a], b0 = oldPos[t.b], c0 = oldPos[t.c], a1 = mesh.GetVertex(t.a), b1 = mesh.GetVertex(t.b), c1 = mesh.GetVertex(t.c);
            for (int k = 0; k < 3; ++k) {
                double lo = Math.Min(Math.Min(Math.Min(a0[k], b0[k]), c0[k]), Math.Min(Math.Min(a1[k], b1[k]), c1[k]));
                double hi = Math.Max(Math.Max(Math.Max(a0[k], b0[k]), c0[k]), Math.Max(Math.Max(a1[k], b1[k]), c1[k]));
                if (q[k] < lo || q[k] > hi)
                    return 0;
            }
            return ShellNesting.RayCrossing(ref a1, ref b1, ref c1, ref q) - ShellNesting.RayCrossing(ref a0, ref b0, ref c0, ref q)
                + side(t.a, t.b, ref a0, ref b0, ref a1, ref b1, ref q) + side(t.b, t.c, ref b0, ref c0, ref b1, ref c1, ref q) + side(t.c, t.a, ref c0, ref a0, ref c1, ref a1, ref q);
        }

        // the side of a prism over the edge from u to v: two triangles, cut the same way for the neighbour, which has the edge from v to u
        static int side(int u, int v, ref Vector3d u0, ref Vector3d v0, ref Vector3d u1, ref Vector3d v1, ref Vector3d q)
        {
            return u < v ? ShellNesting.RayCrossing(ref u0, ref v0, ref v1, ref q) + ShellNesting.RayCrossing(ref u0, ref v1, ref u1, ref q)
                         : ShellNesting.RayCrossing(ref u0, ref v0, ref u1, ref q) + ShellNesting.RayCrossing(ref v0, ref v1, ref u1, ref q);
        }

        /// <summary>
        /// The change of the winding number of a surface on the way from q0 to q1 by its triangle a b c: 1 or -1 if the way goes through it. sure: false if it meets an edge
        /// or lies in the plane, then the value says nothing
        /// </summary>
        internal static int SegmentCrossing(Vector3d a, Vector3d b, Vector3d c, ref Vector3d q0, ref Vector3d q1, out bool sure)
        {
            sure = true;
            for (int k = 0; k < 3; ++k)
                if (Math.Max(q0[k], q1[k]) < Math.Min(a[k], Math.Min(b[k], c[k])) || Math.Min(q0[k], q1[k]) > Math.Max(a[k], Math.Max(b[k], c[k])))
                    return 0;
            int o0 = ExactPredicates.Orient3d(a, b, c, q0), o1 = ExactPredicates.Orient3d(a, b, c, q1);
            if (o0 * o1 > 0)
                return 0;
            int ab = ExactPredicates.Orient3d(q0, q1, a, b), bc = ExactPredicates.Orient3d(q0, q1, b, c), ca = ExactPredicates.Orient3d(q0, q1, c, a);
            if (Math.Min(ab, Math.Min(bc, ca)) < 0 && Math.Max(ab, Math.Max(bc, ca)) > 0)
                return 0;
            if (o0 == 0 || o1 == 0 || ab == 0 || bc == 0 || ca == 0) {
                sure = false;
                return 0;
            }
            return -o1;     // (Orient3d is negative behind the triangle, on the inside)
        }
    }
}
