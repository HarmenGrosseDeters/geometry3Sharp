using System;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        // Status Success with an empty result (ThinInputs TreatAsEmpty)
        bool emptyResult(string detail, Stopwatch total)
        {
            Result = DMesh3.WithoutNormals();
            if (PreserveTriangleGroups)
                Result.EnableTriangleGroups(0);
            ResultProvenance = TrackFaceProvenance ? new TriangleProvenance[0] : null;
            Sources = TrackSources ? new SourceMap.Builder(0).Build(0) : null;
            Status = PipelineStatus.Success;
            BooleanStatus = ExactMeshBoolean.BooleanStatus.NotComputed;
            Report.StopReason = SolidBooleanStopReason.EmptyResult;
            Report.StopDetail = detail;
            Report.NotCleanReason = MeshRobustRepair.NotCleanReason(Result);
            Report.TotalMilliseconds = total.ElapsedMilliseconds;
            return true;
        }

        /// <summary>
        /// the signed volume (relative to the centre of the bounding box, so that it is exact enough far from the origin and,
        /// for an open mesh, an estimate independent of where the mesh lies) and the area of a mesh
        /// </summary>
        internal static void MeasureInput(DMesh3 m, out double volume, out double area)
        {
            Vector3d o = m.TriangleCount > 0 ? m.GetBounds().Center : Vector3d.Zero;
            double v6 = 0, a2 = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d p = m.GetVertex(tv.a), q = m.GetVertex(tv.b), r = m.GetVertex(tv.c);
                v6 += (p - o).Dot((q - o).Cross(r - o));
                a2 += (q - p).Cross(r - p).Length;
            }
            volume = v6 / 6;
            area = a2 / 2;
        }

        // the strict rounding refused the result only for components thinner than its bound
        internal static bool OnlyThinComponents(MeshRoundingRepair r)
        {
            return r != null && r.Mesh != null && r.ScaleDisparity > 0 && r.RemainingIntersections == 0 && r.RemainingDegenerate == 0
                && r.RemainingFalseContacts == 0 && r.crossed_left() == 0 && !r.ScaleNotFinite && !r.OutsideRange && r.RemovedResolvable == 0;
        }

        /// <summary>
        /// the bound of DropThinInsideOut, relative to the extent of the component: the default ExactMeshBoolean.RoundingMaxDisplacement
        /// (fixed: a RoundingMaxDisplacement set in ConfigureBoolean does not change it)
        /// </summary>
        internal const double InsideOutThinBound = 1e-5;

        /// <summary>
        /// the extent of a component: the largest distance from its first vertex (the lowest vertex index among its
        /// triangles) to its other vertices, between half its diameter and its diameter. Unlike the box diagonal it does not depend on
        /// the orientation: it scales exactly with 2^k and moves only by rounding under a rotation or a translation
        /// </summary>
        static double ComponentExtent(DMesh3 mesh, int[] ct)
        {
            int first = int.MaxValue;
            foreach (int t in ct) {
                Index3i tv = mesh.GetTriangle(t);
                first = Math.Min(first, Math.Min(tv.a, Math.Min(tv.b, tv.c)));
            }
            Vector3d o = mesh.GetVertex(first);
            double d2 = 0;
            foreach (int t in ct) {
                Index3i tv = mesh.GetTriangle(t);
                d2 = Math.Max(d2, Math.Max((mesh.GetVertex(tv.a) - o).LengthSquared, Math.Max((mesh.GetVertex(tv.b) - o).LengthSquared, (mesh.GetVertex(tv.c) - o).LengthSquared)));
            }
            return Math.Sqrt(d2);
        }

        /// <summary>
        /// The inputs (given) with the thin inside-out components of the solid ones dropped, each listed in dropped. A
        /// candidate is a component (by edges) of a solid input that has no boundary edge, is consistently oriented (the two
        /// triangles of every edge run along it in opposite directions), has an exactly negative volume (ExactPredicates.VolumeSign)
        /// and 2 |Volume| / Area below InsideOutThinBound times the extent of the component itself (the magnitude in doubles,
        /// first; the sign exact). The rule is the shape of a residue (two nearly coincident sheets, thin by their own
        /// extent) and depends on no other component or input: a plate 10 x 10 x 0.01 (1e-3 of its extent) is not one wherever it lies. It is dropped where the rest of its input (every triangle that is no candidate: the input is winding-closed,
        /// so this is also exact for shells closed only by position, or split into several components) has a winding number of
        /// 0 or less at one of its vertices (exact, ShellIndex.ExactWinding; a vertex on or within the touch distance of the rest
        /// is skipped): it lies outside the solid there. A cavity (every vertex inside the rest) stays, and so does a candidate
        /// no vertex decides; a candidate that crosses the rest with every vertex inside it stays too. An input that would lose all
        /// of its triangles is kept as it is. Returns given itself when nothing is dropped, else a new list with copies of the
        /// changed inputs (the others are the same objects). Volumes are taken relative to a vertex of each component, in a fixed
        /// order: a scale by 2^k scales every value exactly. Then the same for the parts joined by the positions of their corners: a leftover stored several times, or as loose triangles, has open edges and is no component. (Such a part of a winding-closed
        /// input is winding-closed itself)
        /// </summary>
        internal static List<DMesh3> DropThinInsideOut(List<DMesh3> given, bool[] solid, List<SolidBooleanDroppedComponent> dropped)
        {
            List<DMesh3> rest = dropThinInsideOut(given, solid, dropped, false);
            // (a mesh without an open edge has no leftover but its components)
            return dropThinInsideOut(rest, solid.Select((s, i) => s && !rest[i].IsClosed()).ToArray(), dropped, true);
        }

        static List<DMesh3> dropThinInsideOut(List<DMesh3> given, bool[] solid, List<SolidBooleanDroppedComponent> dropped, bool byPosition)
        {
            int n = given.Count;
            var tris = new int[n][][];
            var vol = new double[n][];
            var area = new double[n][];
            var boxes = new AxisAlignedBox3d[n][];
            var extents = new double[n][];
            for (int i = 0; i < n; ++i) {
                if (!solid[i] || given[i].TriangleCount == 0)
                    continue;
                DMesh3 mesh = given[i];
                int[][] parts = byPosition ? ResultCheck.Parts(mesh, ResultCheck.Weld(mesh)).ConvertAll(p => p.ToArray()).ToArray() : componentsOf(mesh);
                int m = parts.Length;
                tris[i] = new int[m][];
                vol[i] = new double[m];
                area[i] = new double[m];
                boxes[i] = new AxisAlignedBox3d[m];
                extents[i] = new double[m];
                for (int c = 0; c < m; ++c) {
                    int[] ct = parts[c];
                    tris[i][c] = ct;
                    Vector3d o = mesh.GetVertex(mesh.GetTriangle(ct[0]).a);
                    double v6 = 0, a2 = 0;
                    var box = AxisAlignedBox3d.Empty;
                    foreach (int t in ct) {
                        Index3i tv = mesh.GetTriangle(t);
                        Vector3d p = mesh.GetVertex(tv.a), q = mesh.GetVertex(tv.b), r = mesh.GetVertex(tv.c);
                        box.Contain(p); box.Contain(q); box.Contain(r);
                        v6 += (p - o).Dot((q - o).Cross(r - o));
                        a2 += (q - p).Cross(r - p).Length;
                    }
                    vol[i][c] = v6 / 6;
                    area[i][c] = a2 / 2;
                    boxes[i][c] = box;
                    extents[i][c] = ComponentExtent(mesh, ct);
                }
            }
            List<DMesh3> result = given;
            for (int i = 0; i < n; ++i) {
                if (tris[i] == null)
                    continue;
                DMesh3 mesh = given[i];
                int m = tris[i].Length;
                var candidates = new List<int>();
                int candidateTriangles = 0;
                for (int c = 0; c < m; ++c) {
                    // (the cheap test first, thin by the doubles; then, for the few that pass, closed and consistent by the edges and the
                    // exact sign of the volume: the sign is decided exactly, the doubles only bound the magnitude)
                    if (!(2 * Math.Abs(vol[i][c]) < InsideOutThinBound * extents[i][c] * area[i][c]))
                        continue;
                    if (!(byPosition || closed_and_consistent(mesh, tris[i][c])) || MeshPostRepairCleanup.volume_sign(mesh, tris[i][c]) >= 0)
                        continue;
                    candidates.Add(c);
                    candidateTriangles += tris[i][c].Length;
                }
                // (never all of an input: then it is used as it is, and the boolean decides as before)
                if (candidates.Count == 0 || candidateTriangles == mesh.TriangleCount)
                    continue;
                // the rest of the input: one index for all candidates of the input
                var isCandidate = new bool[m];
                foreach (int c in candidates)
                    isCandidate[c] = true;
                var restTris = new List<int>(mesh.TriangleCount - candidateTriangles);
                var restBox = AxisAlignedBox3d.Empty;
                for (int c = 0; c < m; ++c) {
                    if (isCandidate[c])
                        continue;
                    restTris.AddRange(tris[i][c]);
                    restBox.Contain(boxes[i][c]);
                }
                var rest = new ShellIndex(mesh, restTris.ToArray(), restBox);
                var drop = new List<int>();
                foreach (int c in candidates)
                    if (rest.AnyVertexOutside(mesh, tris[i][c]))
                        drop.Add(c);
                if (drop.Count == 0)
                    continue;
                var copy = new DMesh3(mesh);
                foreach (int c in drop) {
                    foreach (int t in tris[i][c])
                        copy.RemoveTriangle(t, true, false);
                    dropped.Add(new SolidBooleanDroppedComponent {
                        Input = i, Triangles = tris[i][c].Length, Volume = vol[i][c], Area = area[i][c],
                        Thickness = 2 * Math.Abs(vol[i][c]) / area[i][c], Bound = InsideOutThinBound * extents[i][c], Extent = extents[i][c], Center = boxes[i][c].Center
                    });
                }
                if (result == given)
                    result = new List<DMesh3>(given);
                result[i] = copy;
            }
            return result;
        }

        static int[][] componentsOf(DMesh3 mesh)
        {
            var cc = new MeshConnectedComponents(mesh);
            cc.FindConnectedT();
            var parts = new int[cc.Count][];
            for (int c = 0; c < parts.Length; ++c)
                parts[c] = cc.Components[c].Indices;
            return parts;
        }

        // every edge of the triangles tris has two triangles that run along it in opposite directions: closed and consistently
        // oriented by the edges. (A guard: the input is winding-closed, so a component that is closed by its edges but not
        // consistent would need another component to balance it at the same positions; no test input reaches it)
        static bool closed_and_consistent(DMesh3 mesh, int[] tris)
        {
            foreach (int t in tris)
                for (int j = 0; j < 3; ++j)
                    if (!consistent_edge(mesh, mesh.GetTriEdge(t, j)))
                        return false;
            return true;
        }

        // an edge with two triangles that run along it in opposite directions (a boundary edge is not)
        static bool consistent_edge(DMesh3 mesh, int eid)
        {
            Index4i ev = mesh.GetEdge(eid);
            if (ev.d == DMesh3.InvalidID)
                return false;
            return runs_along(mesh.GetTriangle(ev.c), ev.a, ev.b) != runs_along(mesh.GetTriangle(ev.d), ev.a, ev.b);
        }

        // does triangle t have the directed edge a -> b
        static bool runs_along(Index3i t, int a, int b)
        {
            return (t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b);
        }

        /// <summary>
        /// Removes from mesh every solid (an outer shell, positive volume, with the cavities, negative volume, inside it)
        /// whose 2 Volume / Area is below minThickness, and returns them. A cavity belongs to the smallest outer shell whose
        /// box contains the cavity's box and that contains the cavity (ShellIndex.Contains: exact, by a vertex of the cavity); a cavity
        /// in no outer shell (not a valid solid) is left alone, and so is a solid with a shell that has boundary edges (closed
        /// only by position). Whole components are removed, so a closed mesh stays closed. Volumes are taken relative to a
        /// vertex of each component (exact enough far from the origin).
        /// </summary>
        internal static List<SolidBooleanThinSolid> RemoveThinSolids(DMesh3 mesh, double minThickness)
        {
            var removed = new List<SolidBooleanThinSolid>();
            if (mesh.TriangleCount == 0)
                return removed;
            ComponentSolids cs = ComponentSolids.Of(mesh);
            int n = cs.Count;
            double[] vol = cs.Volume, area = cs.Area;
            bool[] open = cs.Open;
            AxisAlignedBox3d[] boxes = cs.Box;
            int[][] tris = cs.Triangles;
            int[] owner = cs.Owner;
            var remove = new HashSet<int>();
            for (int o = 0; o < n; ++o) {
                if (!(vol[o] > 0))
                    continue;
                double v = 0, a = 0;
                int count = 0, shells = 0;
                bool anyOpen = false;
                for (int c = 0; c < n; ++c)
                    if (owner[c] == o) {
                        v += vol[c];
                        a += area[c];
                        count += tris[c].Length;
                        shells++;
                        anyOpen |= open[c];
                    }
                // (a solid with a shell that is open by its edges, closed only by position, is left: its removal could leave holes)
                double thickness = a > 0 ? 2 * v / a : 0;
                if (anyOpen || thickness >= minThickness)
                    continue;
                removed.Add(new SolidBooleanThinSolid { Triangles = count, Shells = shells, Volume = v, Area = a, Thickness = thickness, Center = boxes[o].Center });
                for (int c = 0; c < n; ++c)
                    if (owner[c] == o)
                        remove.Add(c);
            }
            foreach (int c in remove)
                foreach (int t in tris[c])
                    mesh.RemoveTriangle(t, true, false);
            return removed;
        }

        /// <summary>
        /// The connected components of a mesh (by edges) with their triangles, volume, area, box, whether they have a boundary
        /// edge, and the solid they belong to: an outer shell (positive volume) is its own solid; a cavity belongs to the smallest
        /// outer shell that contains it, decided exactly (ShellIndex.Contains; Owner -1: in no outer shell). Volumes are taken
        /// relative to a vertex of each component (exact enough far from the origin).
        /// </summary>
        internal sealed class ComponentSolids
        {
            public int Count;
            public int[][] Triangles;
            public double[] Volume, Area;
            public bool[] Open;
            public AxisAlignedBox3d[] Box;
            public int[] Owner;
            /// <summary>
            /// the component of each vertex (-1 for a vertex of no triangle); a vertex shared by two components that are not connected by
            /// an edge (a bowtie) names the last one (such a result is flagged by the final check anyway)
            /// </summary>
            public int[] ComponentOfVertex;

            public static ComponentSolids Of(DMesh3 mesh)
            {
                var cc = new MeshConnectedComponents(mesh);
                cc.FindConnectedT();
                int n = cc.Count;
                var r = new ComponentSolids() {
                    Count = n, Triangles = new int[n][], Volume = new double[n], Area = new double[n], Open = new bool[n],
                    Box = new AxisAlignedBox3d[n], Owner = new int[n], ComponentOfVertex = new int[mesh.MaxVertexID] };
                for (int v = 0; v < r.ComponentOfVertex.Length; ++v)
                    r.ComponentOfVertex[v] = -1;
                for (int c = 0; c < n; ++c) {
                    int[] tris = r.Triangles[c] = cc.Components[c].Indices;
                    // (the volume relative to a vertex of the component: far from the origin the terms of absolute coordinates
                    // cancel, and the sign of a thin shell could be noise)
                    Vector3d o = mesh.GetVertex(mesh.GetTriangle(tris[0]).a);
                    double v6 = 0, a2 = 0;
                    r.Box[c] = AxisAlignedBox3d.Empty;
                    foreach (int t in tris) {
                        Index3i tv = mesh.GetTriangle(t);
                        r.ComponentOfVertex[tv.a] = r.ComponentOfVertex[tv.b] = r.ComponentOfVertex[tv.c] = c;
                        Vector3d p = mesh.GetVertex(tv.a), q = mesh.GetVertex(tv.b), w = mesh.GetVertex(tv.c);
                        r.Box[c].Contain(p); r.Box[c].Contain(q); r.Box[c].Contain(w);
                        Vector3d pa = p - o, qa = q - o, wa = w - o;
                        v6 += pa.Dot(qa.Cross(wa));
                        a2 += (q - p).Cross(w - p).Length;
                        for (int j = 0; j < 3 && !r.Open[c]; ++j)
                            r.Open[c] = mesh.IsBoundaryEdge(mesh.GetTriEdge(t, j));
                    }
                    r.Volume[c] = v6 / 6;
                    r.Area[c] = a2 / 2;
                }
                // the solid of each component: an outer shell is its own; a cavity goes to the smallest outer shell that contains
                // it, decided exactly (ShellIndex.Contains). A cavity and another shell share at most points where they touch, so the
                // cavity is inside or outside the shell as a whole: one point of the cavity that is not on the shell decides (the
                // probes are the cavity's vertices, exact points of the cavity)
                var shellIndex = new Dictionary<int, ShellIndex>();
                for (int c = 0; c < n; ++c) {
                    r.Owner[c] = r.Volume[c] > 0 ? c : -1;
                    if (r.Volume[c] > 0)
                        continue;
                    for (int o = 0; o < n; ++o) {
                        if (!(r.Volume[o] > 0) || (r.Owner[c] >= 0 && r.Volume[o] >= r.Volume[r.Owner[c]]) || !ShellIndex.BoxHolds(r.Box[o], r.Box[c]))
                            continue;
                        ShellIndex index;
                        if (!shellIndex.TryGetValue(o, out index))
                            shellIndex[o] = index = new ShellIndex(mesh, r.Triangles[o], r.Box[o]);
                        if (index.Contains(mesh, r.Triangles[c]))
                            r.Owner[c] = o;
                    }
                }
                return r;
            }

            /// <summary> the solid of the component of vertex v: its owner, or the component itself if it has none (-1: no triangle) </summary>
            public int SolidOfVertex(int v)
            {
                int c = ComponentOfVertex[v];
                return c < 0 ? -1 : Owner[c] >= 0 ? Owner[c] : c;
            }
        }

        bool isSheet(int i)
        {
            return (autoSheet != null && autoSheet[i]) || statedSheet(i);
        }

        bool statedSheet(int i)
        {
            return InputRoles != null && i < InputRoles.Count && InputRoles[i] == ExactMeshBoolean.InputRole.Sheet;
        }

        /// <summary> a closed shell (some triangles of a mesh) as a sub-mesh with its AABB tree, for exact containment tests </summary>
        internal sealed class ShellIndex
        {
            /// <summary>
            /// Does the closed shell (triangles tris of mesh, box its box) contain the cavity (triangles cavity of mesh)? See
            /// ShellIndex.Contains
            /// </summary>
            internal static bool Contains(DMesh3 mesh, int[] tris, AxisAlignedBox3d box, int[] cavity)
            {
                return new ShellIndex(mesh, tris, box).Contains(mesh, cavity);
            }

            /// <summary>
            /// Signed crossings of the segment p-q with the triangles tris of mesh (exact orientations; +1 where it leaves the
            /// back side of a triangle, -1 where it enters it), for p on no triangle. degenerate: the segment passes through an
            /// edge or a vertex of a triangle, or ends on or lies in the plane of one it touches; the count is then not a winding
            /// number
            /// </summary>
            internal static int CrossingsAlong(DMesh3 mesh, int[] tris, Vector3d p, Vector3d q, out bool degenerate)
            {
                int w = 0;
                degenerate = false;
                foreach (int t in tris) {
                    var tri = new Triangle3d();
                    mesh.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                    Vector3d a = tri.V0, b = tri.V1, c = tri.V2;
                    int op = ExactPredicates.Orient3d(a, b, c, p), oq = ExactPredicates.Orient3d(a, b, c, q);
                    if (op == 0 || oq == 0) {
                        // the segment ends on the plane of the triangle, or lies in it (p is not on the triangle itself, and a
                        // segment that starts in the plane and ends off it meets the triangle at most at p): it is not a clean
                        // crossing if it meets the triangle at its end or along the plane
                        if (oq == 0 && ExactTriangleIntersection.SegmentIntersectsTriangle(p, q, ref tri)) {
                            degenerate = true;
                            return w;
                        }
                        continue;
                    }
                    if (op == oq)
                        continue;
                    int s1 = ExactPredicates.Orient3d(p, q, a, b), s2 = ExactPredicates.Orient3d(p, q, b, c), s3 = ExactPredicates.Orient3d(p, q, c, a);
                    bool pos = s1 > 0 || s2 > 0 || s3 > 0, neg = s1 < 0 || s2 < 0 || s3 < 0;
                    if (pos && neg)
                        continue;           // the line passes beside the triangle
                    if (s1 == 0 || s2 == 0 || s3 == 0) {
                        degenerate = true;  // through an edge or a vertex
                        return w;
                    }
                    w += op > 0 ? -1 : 1;     // (Orient3d is positive on the side the normal points to: from behind the triangle, inside, out)
                }
                return w;
            }

            /// <summary> the winding number of the closed shell (triangles tris of mesh, box its box) at p; see ShellIndex.ExactWinding </summary>
            internal static bool ExactWinding(DMesh3 mesh, int[] tris, AxisAlignedBox3d box, Vector3d p, out int winding, Func<int, Vector3d> jitter = null)
            {
                return new ShellIndex(mesh, tris, box).ExactWinding(p, out winding, jitter);
            }

            /// <summary>
            /// the distance below which a point counts as on a shell with this box: 256 units of the rounding of the largest
            /// coordinate M of the box (eps = 2^-52, so 256 eps M). A shell and a cavity that were moved or rotated in double
            /// precision by the same transform (the same input doubles give the same output doubles, so the corners they share stay
            /// shared; only a cavity vertex inside a wall triangle can come apart from it) end up apart by at most about
            /// sqrt(3) (e_wall + e_cavity), where one coordinate of a rotation y = R x + t has an error of at most about
            /// gamma3 sum |R_ij x_j| + u |y|, about 3 eps M, with u = eps / 2: so some 10 eps M, and 256 eps M is about 25 times
            /// that. It is not a bound for every history: a chain whose intermediate coordinates are much larger than M (a
            /// translation by 1e8 and back), single-precision or text-rounded coordinates, or two shells moved by different
            /// transforms can be apart by more. Then the touching vertices are not skipped, and a vertex that is on the wrong side
            /// of its wall by rounding decides: the failure is a wrong owner, not only an unowned cavity. A probe within this
            /// distance of the shell is skipped, never decided, so the tolerance cannot turn an exact decision around, it
            /// can only leave a cavity unowned (every probe within it: a wall thinner than 256 eps M)
            /// </summary>
            internal static double Touch(AxisAlignedBox3d box)
            {
                double magnitude = 0;
                for (int k = 0; k < 3; ++k)
                    magnitude = Math.Max(magnitude, Math.Max(Math.Abs(box.Min[k]), Math.Abs(box.Max[k])));
                return 256 * 2.220446049250313e-16 * magnitude;
            }

            /// <summary>
            /// does the box of a shell hold the box of a cavity, up to Touch: a cavity that touches the shell from inside has a box
            /// that sticks out of the shell's by the rounding of a moved or rotated coordinate
            /// </summary>
            internal static bool BoxHolds(AxisAlignedBox3d shellBox, AxisAlignedBox3d cavityBox)
            {
                shellBox.Expand(Touch(shellBox));
                return shellBox.Contains(cavityBox);
            }

            readonly DMesh3 shell;
            readonly DMeshAABBTree3 tree;
            readonly AxisAlignedBox3d box;
            readonly double touch;

            public ShellIndex(DMesh3 mesh, int[] tris, AxisAlignedBox3d box)
            {
                shell = new DSubmesh3(mesh, tris).SubMesh;
                tree = new DMeshAABBTree3(shell, true);
                this.box = box;
                touch = Touch(box);
            }

            // does p lie on the shell, or within the rounding of its coordinates of it?
            bool touches(Vector3d p)
            {
                double distance;
                return tree.FindNearestTriangleByClosestPoint(p, out distance) != DMesh3.InvalidID && distance <= touch;
            }

            // the triangles of the shell whose boxes meet the box q (the tree's boxes are supersets of the triangles' bounds, padded by
            // ComputeBoxPadding, so no triangle that meets q is missed)
            int[] near(AxisAlignedBox3d q)
            {
                var list = new List<int>();
                var trav = new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => b.Intersects(q),
                    NextTriangleF = (t) => list.Add(t)
                };
                tree.DoTraversal(trav);
                return list.ToArray();
            }

            /// <summary>
            /// Is the cavity (triangles cavity of mesh, a closed shell that does not cross this one) inside this shell (a positive
            /// winding number)? A cavity and this shell share at most points where they touch, so the cavity is inside or outside as
            /// a whole and one point of it that is not on this shell decides. The probes are the cavity's vertices in the order of
            /// their index (the input doubles, points of the cavity: the winding number at each is exact); a vertex outside the box
            /// is outside. A vertex on the shell, or within a few hundred units of rounding of it (touch), is skipped: a mesh that
            /// was moved or rotated has the touching faces of the two shells apart by that much, and which side a vertex falls on
            /// is noise. Only if every vertex touches the shell, the centroids of the cavity's triangles follow (the largest
            /// triangle first, ties by index; one outside the box or touching the shell is skipped): a centroid is a rounded point,
            /// so this fallback is not exact. False if no probe decides
            /// </summary>
            public bool Contains(DMesh3 mesh, int[] cavity)
            {
                var set = new HashSet<int>();
                foreach (int t in cavity) {
                    Index3i tv = mesh.GetTriangle(t);
                    set.Add(tv.a); set.Add(tv.b); set.Add(tv.c);
                }
                int[] vertices = new int[set.Count];
                set.CopyTo(vertices);
                Array.Sort(vertices);
                int w;
                foreach (int v in vertices) {
                    Vector3d p = mesh.GetVertex(v);
                    if (!touches(p) && ExactWinding(p, out w))
                        return w > 0;
                }
                var area = new Dictionary<int, double>();
                foreach (int t in cavity)
                    area[t] = mesh.GetTriArea(t);
                int[] byArea = (int[])cavity.Clone();
                Array.Sort(byArea, (x, y) => { int c = area[y].CompareTo(area[x]); return c != 0 ? c : x.CompareTo(y); });
                foreach (int t in byArea) {
                    Vector3d p = mesh.GetTriCentroid(t);
                    if (!box.Contains(p) || touches(p))
                        continue;
                    if (ExactWinding(p, out w))
                        return w > 0;
                }
                return false;
            }

            /// <summary>
            /// Is the winding number of this shell 0 or less at a vertex of the triangles comp of mesh (in the order of their index;
            /// a vertex outside the box is outside; one on the shell or within the touch distance of it is skipped)? False if every
            /// vertex that decides is inside, or none decides (DropThinInsideOut)
            /// </summary>
            internal bool AnyVertexOutside(DMesh3 mesh, int[] comp)
            {
                var set = new HashSet<int>();
                foreach (int t in comp) {
                    Index3i tv = mesh.GetTriangle(t);
                    set.Add(tv.a); set.Add(tv.b); set.Add(tv.c);
                }
                int[] vertices = new int[set.Count];
                set.CopyTo(vertices);
                Array.Sort(vertices);
                int w;
                foreach (int v in vertices) {
                    Vector3d p = mesh.GetVertex(v);
                    if (!touches(p) && ExactWinding(p, out w) && w <= 0)
                        return true;
                }
                return false;
            }

            /// <summary>
            /// The winding number of the shell at p, exactly: false if p lies on the shell (exact orientation and point in the
            /// closed triangle), or if no direction avoided every edge and vertex (not expected). The count is taken along a
            /// segment from p to just beyond the nearest face of the shell's box (its direction jittered by a fixed seed, and
            /// another direction if the segment passes through an edge or a vertex), so only the triangles near it are tested.
            /// jitter (for tests): the jitter of attempt i instead of the seeded one
            /// </summary>
            public bool ExactWinding(Vector3d p, out int winding, Func<int, Vector3d> jitter = null)
            {
                winding = 0;
                if (!box.Contains(p))
                    return true;
                foreach (int t in near(new AxisAlignedBox3d(p))) {
                    var tri = new Triangle3d();
                    shell.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                    if (ExactPredicates.Orient3d(tri.V0, tri.V1, tri.V2, p) == 0 && ExactTriangleIntersection.SegmentIntersectsTriangle(p, p, ref tri))
                        return false;
                }
                // the nearest face of the box: its axis and side
                int axis = 0, side = 1;
                double best = double.MaxValue;
                for (int k = 0; k < 3; ++k) {
                    double lo = p[k] - box.Min[k], hi = box.Max[k] - p[k];
                    if (lo < best) { best = lo; axis = k; side = -1; }
                    if (hi < best) { best = hi; axis = k; side = 1; }
                }
                // (at least the touch distance: a box much smaller than the rounding of its coordinates, far from the origin, would
                // otherwise round the end of the segment back into it)
                double margin = Math.Max(1e-3 * box.DiagonalLength, touch) + 1e-300;
                var rng = new Random(20261119);
                for (int attempt = 0; attempt < 64; ++attempt) {
                    var dir = jitter != null ? jitter(attempt) : new Vector3d(0.25 * (rng.NextDouble() - 0.5), 0.25 * (rng.NextDouble() - 0.5), 0.25 * (rng.NextDouble() - 0.5));
                    dir[axis] = side;
                    dir = dir.Normalized;
                    // long enough to leave the box beyond the nearest face (and a bit more), whatever the jitter
                    double reach = (best + margin) / Math.Abs(dir[axis]) + margin;
                    Vector3d q = p + dir * reach;
                    if (box.Contains(q))
                        continue;
                    var seg = new AxisAlignedBox3d(p);
                    seg.Contain(q);
                    bool degenerate;
                    int w = CrossingsAlong(shell, near(seg), p, q, out degenerate);
                    if (!degenerate) {
                        winding = w;
                        return true;
                    }
                }
                return false;
            }
        }

        // The advice of the InsideOutInput refusal, per input with inside-out components (active[k]: the pipeline's index of the
        // boolean's input k). Orientation = ByNesting derives the enclosed solid only for an embedded input: one whose own
        // arrangement has self-intersecting pairs keeps its given orientation (ExactMeshBoolean.OrientationModes.ByNesting), so for
        // it the advice names the self-intersections, and a repaired copy as what the repair produced. ByNesting is recommended
        // where it was not tried, with the self-intersections as its condition when the boolean found some
        internal static string InsideOutAdvice(ExactMeshBoolean op, List<int> active, List<SolidBooleanInputRepair> repaired, int startIndex = 0)
        {
            int[] cells = op.InsideOutCellsOfInput, pairs = op.NestingSelfIntersectingPairsOfInput;
            var parts = new List<string>();
            bool nestingCanHelp = false;
            for (int k = startIndex; cells != null && k < cells.Length; ++k) {
                if (cells[k] == 0)
                    continue;
                int i = k < active.Count ? active[k] : k;
                SolidBooleanInputRepair r = repaired.Find(x => x.Index == i);
                if (op.Orientation != ExactMeshBoolean.OrientationModes.ByNesting || pairs == null || pairs[k] <= 0) {
                    nestingCanHelp = true;
                    if (r != null)
                        parts.Add("input " + i + " is the closed copy that the input repair " + r.Method + " produced from the open input");
                    continue;
                }
                parts.Add("input " + i + (r != null ? " (the closed copy that the input repair " + r.Method + " produced from the open input)" : "") +
                    " self-intersects (" + pairs[k] + " pairs of its triangles meet beyond a common edge or vertex), so Orientation = ByNesting cannot orient it " +
                    "(its given orientation stays) and " + cells[k] + " of its components are inside-out at least in part; fix the self-intersections" +
                    (r != null ? " (close the input before the boolean)" : ""));
            }
            if (nestingCanHelp || parts.Count == 0) {
                string nesting = op.Orientation == ExactMeshBoolean.OrientationModes.ByNesting ? "orient them" :
                    "orient them (Orientation = ByNesting derives the enclosed solid" +
                    (op.SelfIntersectingPairs > 0 ? " of an input without self-intersections; the inputs have " + op.SelfIntersectingPairs + " self-intersecting pairs" : "") + ")";
                parts.Add(nesting);
            }
            return string.Join("; ", parts) + " or set AllowInsideOutInputs";
        }

        /// <summary>
        /// whether the result of a successful run gets a self-intersection certificate: only a result that passed the final check without
        /// any defect (Report.Clean: no self-intersection, contact, open edge), and not an empty one. Contacts alone do not decide it (a result
        /// can be unclean with no contacts: a crossing, an open edge)
        /// </summary>
        internal static bool Certifiable(SolidBooleanReport report, DMesh3 result)
        {
            return report != null && result != null && report.Clean && result.TriangleCount > 0;
        }
    }
}
