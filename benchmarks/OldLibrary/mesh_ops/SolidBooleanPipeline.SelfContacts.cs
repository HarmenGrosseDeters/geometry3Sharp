using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// The step of SeparateSelfContacts with its guard: report holds the final check of the mesh as it is. The moves are made
        /// (SeparateSelfContactsOf), the final check is made again if a vertex moved, and if the result is worse than before
        /// (WorseThan) all moves are put back and the final check of before is restored (SelfContactMovesRevertedAsWorse)
        /// </summary>
        internal static void SeparateSelfContactsChecked(DMesh3 result, double delta, SolidBooleanReport report, CancellationToken cancel)
        {
            var checkedBefore = new SolidBooleanReport();
            checkedBefore.SetFinalCheck(report);
            var movedFrom = new Dictionary<int, Vector3d>();
            SeparateSelfContactsOf(result, delta, report, cancel, movedFrom);
            if (cancel.IsCancellationRequested || report.SelfContactVerticesMoved == 0)
                return;
            FinalCheck(result, report);
            if (WorseThan(report, checkedBefore)) {
                // (the moves made the result worse: the tolerance test of NotCleanReason finds what the exact tests of the step do not)
                foreach (var kv in movedFrom)
                    result.SetVertex(kv.Key, kv.Value);
                report.SetFinalCheck(checkedBefore);
                report.SelfContactMovesRevertedAsWorse = true;
                report.SelfContactVerticesMoved = 0;
                report.SelfContactMaxMove = 0;
                report.SelfContactsLeft = report.SelfContactsFound;
            }
        }

        // the positions where two or more vertices of one solid lie (a solid: an outer shell with the cavities inside it,
        // ComponentSolids; so a cavity that touches its outer shell or another cavity of it counts): per position the vertices
        // of the solids that occur there more than once
        internal static List<List<int>> SelfContacts(DMesh3 mesh)
        {
            var byPos = new Dictionary<Vector3d, List<int>>();
            foreach (int v in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(v) == 0)
                    continue;
                Vector3d p = mesh.GetVertex(v);
                var key = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);      // (+0.0: -0 and 0 are one position)
                List<int> list;
                if (!byPos.TryGetValue(key, out list))
                    byPos[key] = list = new List<int>();
                list.Add(v);
            }
            var result = new List<List<int>>();
            ComponentSolids cs = null;
            foreach (List<int> vs in byPos.Values) {
                if (vs.Count < 2)
                    continue;
                if (cs == null)
                    cs = ComponentSolids.Of(mesh);       // (only a mesh with a position of two vertices needs the solids)
                var self = new List<int>();
                foreach (int v in vs) {
                    int n = 0;
                    foreach (int w in vs)
                        if (cs.SolidOfVertex(w) == cs.SolidOfVertex(v))
                            n++;
                    if (n > 1)
                        self.Add(v);
                }
                if (self.Count > 0)
                    result.Add(self);
            }
            return result;
        }

        /// <summary>
        /// Moves every vertex of a self-contact (SelfContacts) into its own part of the solid: back into its own fan (the
        /// area-weighted direction to the centroids of its triangles), by delta, at most a quarter of its shortest edge; a vertex
        /// whose move would be at or below 16 units in the last place of its largest coordinate stays. A move is put back if a
        /// triangle of the vertex then crosses another triangle beyond what they share (vertices at one position count as one,
        /// so a touch at another contact is allowed; CrossingTriangles, exact), is degenerate, or turned over. Putting back
        /// repeats until a check finds nothing left to put back: every round puts back at least one move, so this ends, and
        /// the state left is the one the last round checked. The counts go to the report (SelfContacts*)
        /// </summary>
        internal static void SeparateSelfContactsOf(DMesh3 mesh, double delta, SolidBooleanReport report, CancellationToken cancel = default(CancellationToken), Dictionary<int, Vector3d> movedFrom = null)
        {
            List<List<int>> contacts = SelfContacts(mesh);
            report.SelfContactsFound = report.SelfContactsLeft = contacts.Count;
            report.SelfContactVerticesMoved = report.SelfContactVerticesSkipped = 0;
            report.SelfContactMovesUndoneCrossing = report.SelfContactMovesUndoneFlipped = 0;
            report.SelfContactMaxMove = 0;
            if (contacts.Count == 0)
                return;
            var old = new Dictionary<int, Vector3d>();          // moved vertex -> its position before
            var oldNormal = new Dictionary<int, BigInteger[]>();    // triangle at a moved vertex -> its normal before (exact, scaled)
            var target = new List<KeyValuePair<int, Vector3d>>();       // (every move is taken from the mesh before any of them, so the order of the vertices does not matter)
            double largestStep = 0;
            foreach (List<int> vs in contacts)
                foreach (int v in vs) {
                    // the direction: back into the own fan of the vertex, along the area-weighted direction to the centroids of
                    // its triangles (along its own surface, away from the other sheet; a normal would be unreliable where thin
                    // layers fold back on themselves)
                    Vector3d p = mesh.GetVertex(v);
                    double shortest = double.MaxValue;
                    foreach (int w in mesh.VtxVerticesItr(v))
                        shortest = Math.Min(shortest, p.Distance(mesh.GetVertex(w)));
                    // (in units of the shortest edge, so that the sum neither under- nor overflows at tiny or huge coordinates, and is
                    // the same bit for bit under scaling by 2^k)
                    Vector3d n = Vector3d.Zero;
                    if (shortest > 0 && shortest < double.MaxValue)
                        foreach (int t in mesh.VtxTrianglesItr(v)) {
                            Index3i tv = mesh.GetTriangle(t);
                            Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                            n += (((a + b + c) / 3 - p) / shortest) * (0.5 * ((b - a) / shortest).Cross((c - a) / shortest).Length);
                        }
                    double largest = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                    double len = n.Length;
                    double step = Math.Min(delta, 0.25 * shortest);
                    if (!(len > 0) || !(step > 16 * largest * 2.220446049250313e-16)) {
                        report.SelfContactVerticesSkipped++;
                        continue;
                    }
                    foreach (int t in mesh.VtxTrianglesItr(v))
                        if (!oldNormal.ContainsKey(t))
                            oldNormal[t] = ExactNormal(mesh, t);
                    old[v] = p;
                    target.Add(new KeyValuePair<int, Vector3d>(v, p + n * (step / len)));
                    largestStep = Math.Max(largestStep, step);
                }
            foreach (var kv in target)
                mesh.SetVertex(kv.Key, kv.Value);
            if (old.Count > 0) {
                // one tree over a copy of the moved mesh (same ids; a tree over the mesh itself refuses queries once a move is
                // put back): a triangle stays within largestStep of its box there whatever is put back, so the queries grow
                // their boxes by twice that and read the current coordinates from the mesh
                var tree = new DMeshAABBTree3(new DMesh3(mesh, false, MeshComponents.None), true);
                double pad = TreePad(largestStep);
                // (every round puts back at least one move and checks all that remain: quadratic in the moved vertices in the worst case,
                // linear in practice, where one round puts back what there is. Kept so: a state that is not checked is never returned)
                while (old.Count > 0) {
                    if (cancel.IsCancellationRequested) {
                        // (a state that was not checked is not kept: every move still standing is put back)
                        foreach (var kv in old)
                            mesh.SetVertex(kv.Key, kv.Value);
                        old.Clear();
                        break;
                    }
                    var undoX = new HashSet<int>();
                    var undoF = new HashSet<int>();
                    foreach (int t in CrossingTriangles(mesh, old.Keys, tree, pad)) {
                        Index3i tv = mesh.GetTriangle(t);
                        for (int j = 0; j < 3; ++j)
                            if (old.ContainsKey(tv[j]))
                                undoX.Add(tv[j]);
                    }
                    foreach (var kv in oldNormal)
                        if (DotSign(ExactNormal(mesh, kv.Key), kv.Value) <= 0) {
                            Index3i tv = mesh.GetTriangle(kv.Key);
                            for (int j = 0; j < 3; ++j)
                                if (old.ContainsKey(tv[j]) && !undoX.Contains(tv[j]))
                                    undoF.Add(tv[j]);
                        }
                    if (undoX.Count == 0 && undoF.Count == 0)
                        break;
                    report.SelfContactMovesUndoneCrossing += undoX.Count;
                    report.SelfContactMovesUndoneFlipped += undoF.Count;
                    undoX.UnionWith(undoF);
                    foreach (int v in undoX) {
                        mesh.SetVertex(v, old[v]);
                        old.Remove(v);
                    }
                }
            }
            report.SelfContactVerticesMoved = old.Count;
            if (movedFrom != null)
                foreach (var kv in old)
                    movedFrom[kv.Key] = kv.Value;
            foreach (var kv in old)
                report.SelfContactMaxMove = Math.Max(report.SelfContactMaxMove, mesh.GetVertex(kv.Key).Distance(kv.Value));
            report.SelfContactsLeft = SelfContacts(mesh).Count;
        }

        // the coordinate as an integer, times 2^1074 (exact: a double is an integer times 2^-1074)
        static BigInteger Scaled(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            long m = bits & 0xFFFFFFFFFFFFFL;
            if (e > 0)
                m |= 1L << 52;
            BigInteger r = new BigInteger(m) << (e > 0 ? e - 1 : 0);
            return bits < 0 ? -r : r;
        }

        // the exact normal (the cross product of two edges, times 2^2148) of a triangle: no rounding, no tolerance, no under- or overflow
        internal static BigInteger[] ExactNormal(DMesh3 mesh, int t)
        {
            Index3i tv = mesh.GetTriangle(t);
            Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
            BigInteger e1x = Scaled(b.x) - Scaled(a.x), e1y = Scaled(b.y) - Scaled(a.y), e1z = Scaled(b.z) - Scaled(a.z);
            BigInteger e2x = Scaled(c.x) - Scaled(a.x), e2y = Scaled(c.y) - Scaled(a.y), e2z = Scaled(c.z) - Scaled(a.z);
            return new[] { e1y * e2z - e1z * e2y, e1z * e2x - e1x * e2z, e1x * e2y - e1y * e2x };
        }

        internal static int DotSign(BigInteger[] u, BigInteger[] v)
        {
            return (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]).Sign;
        }

        // is the check of a result worse than that of before: a lower kind (clean before contacts only before another defect), or in the
        // same kind another reason (a new class of defect), more positions with contacts, or more triangles that cross another
        // (-1: not counted, more than the cap)
        internal static bool WorseThan(SolidBooleanReport after, SolidBooleanReport before)
        {
            int ra = after.Clean ? 2 : after.OnlyContacts ? 1 : 0, rb = before.Clean ? 2 : before.OnlyContacts ? 1 : 0;
            if (ra != rb)
                return ra < rb;
            if (after.NotCleanReason != before.NotCleanReason || after.ContactsResult > before.ContactsResult)
                return true;
            int ca = after.SelfIntersectingTriangles < 0 ? int.MaxValue : after.SelfIntersectingTriangles;
            int cb = before.SelfIntersectingTriangles < 0 ? int.MaxValue : before.SelfIntersectingTriangles;
            return ca > cb;
        }

        // how far the boxes of the stale tree of SeparateSelfContactsOf are grown: a triangle is within largestStep of its box there
        // whatever is put back, and so is the one that is checked
        internal static double TreePad(double largestStep) { return 2 * largestStep; }

        /// <summary>
        /// The triangles at the given vertices that cross another triangle of the mesh beyond what they share, where vertices
        /// at one position count as one (so a touch at a contact, a position with several vertices, is not a crossing, but a
        /// triangle that passes through another one is; ExactTriangleIntersection.IntersectsBeyondShared, exact), or that are
        /// degenerate, or that share a position with a degenerate triangle (conservative, kept from before #1551, when
        /// IntersectsBeyondShared needed non-degenerate triangles there; it decides them exactly now). tree: a tree over the mesh whose triangles have moved at most pad / 2 since it was
        /// built (null: one is built). Not used by the pipeline: the reference of CrossingTrianglesOfAll (its tests compare the two)
        /// </summary>
        internal static HashSet<int> CrossingTriangles(DMesh3 mesh, IEnumerable<int> vertices, DMeshAABBTree3 tree = null, double pad = 0)
        {
            var canon = new Dictionary<Vector3d, int>();
            Func<int, int> id = (v) => {
                Vector3d p = mesh.GetVertex(v);
                var key = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                int c;
                if (!canon.TryGetValue(key, out c))
                    canon[key] = c = v;
                return c;
            };
            if (tree == null)
                tree = new DMeshAABBTree3(mesh, true);
            var mine = new HashSet<int>();
            foreach (int v in vertices)
                foreach (int t in mesh.VtxTrianglesItr(v))
                    mine.Add(t);
            var crossing = new HashSet<int>();
            foreach (int t in mine) {
                var A = new Triangle3d();
                mesh.GetTriVertices(t, ref A.V0, ref A.V1, ref A.V2);
                if (ExactTriangleIntersection.IsDegenerate(ref A)) {
                    crossing.Add(t);
                    continue;
                }
                Index3i ta = mesh.GetTriangle(t);
                var ia = new Index3i(id(ta.a), id(ta.b), id(ta.c));
                var box = new AxisAlignedBox3d(A.V0);
                box.Contain(A.V1); box.Contain(A.V2);
                box.Expand(pad);
                bool hit = false;
                var trav = new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => !hit && b.Intersects(box),
                    NextTriangleF = (u) => {
                        if (hit || u == t)
                            return;
                        var B = new Triangle3d();
                        mesh.GetTriVertices(u, ref B.V0, ref B.V1, ref B.V2);
                        Index3i tb = mesh.GetTriangle(u);
                        var ib = new Index3i(id(tb.a), id(tb.b), id(tb.c));
                        bool shares = ia.a == ib.a || ia.a == ib.b || ia.a == ib.c || ia.b == ib.a || ia.b == ib.b || ia.b == ib.c || ia.c == ib.a || ia.c == ib.b || ia.c == ib.c;
                        if (shares && ExactTriangleIntersection.IsDegenerate(ref B))
                            hit = true;     // (conservative, kept from before #1551: IntersectsBeyondShared decides degenerate neighbours exactly now)
                        else if (ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B))
                            hit = true;
                    }
                };
                tree.DoTraversal(trav);
                if (hit)
                    crossing.Add(t);
            }
            return crossing;
        }

        // a normal positive power of two: its stored significand bits are all zero (a subnormal power of two has one of them
        // set, and the only positive value with a zero exponent field and no significand bit is 0, excluded)
        static bool IsPowerOfTwo(double g)
        {
            if (!(g > 0) || double.IsInfinity(g))
                return false;
            return (BitConverter.DoubleToInt64Bits(g) & 0xFFFFFFFFFFFFFL) == 0;
        }

        // a copy of m with every coordinate at the nearest multiple of the power of two g (ties to even; exact: x / g and
        // the product are exact, and the coordinate is unchanged where it is already a multiple, eg where |x| / g >= 2^52);
        // a non-finite coordinate is left as it is (the boolean refuses it). moved: the vertices whose position changed (a
        // negative zero written as zero is not a move)
        internal static DMesh3 Snapped(DMesh3 m, double g, out int moved)
        {
            var c = new DMesh3(m);
            moved = 0;
            foreach (int v in c.VertexIndices()) {
                Vector3d p = c.GetVertex(v);
                var q = new Vector3d(snap(p.x, g), snap(p.y, g), snap(p.z, g));
                if (bits(q.x) != bits(p.x) || bits(q.y) != bits(p.y) || bits(q.z) != bits(p.z))
                    c.SetVertex(v, q);
                if (!same(q.x, p.x) || !same(q.y, p.y) || !same(q.z, p.z))
                    moved++;
            }
            return c;
        }

        // InputGrid's snap of input i; adds i to Report.InputsUsedUnsnapped where the snap makes triangle pairs intersect or touch
        // that did not (#1805). Called once per input, in order; then unsnapIfFolded
        DMesh3 snapInputToGrid(int i, out int moved)
        {
            DMesh3 c = Snapped(Inputs[i], InputGrid, out moved);
            if (moved > 0 && MeshRepairMetrics.HasNewSelfIntersections(Inputs[i], c, Cancellation))
                Report.InputsUsedUnsnapped.Add(i);
            return c;
        }

        // where the snap of an input folds triangles, every input is used as given (a snapped tool next to an unsnapped first input
        // would be off the first input's faces by up to half a cell, which the grid is meant to avoid): the inputs, no vertex moved,
        // and the grid of the run is 0
        List<DMesh3> unsnapIfFolded(List<DMesh3> snapped)
        {
            if (Report.InputsUsedUnsnapped.Count == 0)
                return snapped;
            Report.InputsUsedUnsnapped.Clear();
            for (int i = 0; i < Inputs.Count; ++i)
                Report.InputsUsedUnsnapped.Add(i);
            Report.InputSnappedVertices = 0;
            grid = 0;       // (the run is the one without InputGrid: an extended sheet is not snapped, the strip check and the tolerance of Verification see no grid)
            return Inputs;
        }

        static long bits(double x) { return BitConverter.DoubleToInt64Bits(x); }

        // the same position along one axis: equal values (0 and -0 too), or both NaN
        static bool same(double a, double b) { return a == b || (double.IsNaN(a) && double.IsNaN(b)); }

        static double snap(double x, double g)
        {
            if (double.IsNaN(x) || double.IsInfinity(x))
                return x;
            double s = x / g;
            if (double.IsInfinity(s))       // (a grid so fine that the quotient overflows: x is a multiple of it)
                return x;
            double r = Math.Round(s) * g;
            if (double.IsInfinity(r))       // (a grid so coarse that the nearest multiple overflows: the other neighbour, towards zero)
                r = Math.Truncate(s) * g;
            return r == 0 ? 0 : r;          // (no negative zero: -0.4 g, -0 and 0.4 g snap to the same point)
        }
    }
}
