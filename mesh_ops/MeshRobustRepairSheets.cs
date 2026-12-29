// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: open sheets before the repair stage (flat sheets left out, curved sheets capped)
namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// input without the flat open sheets that cross a solid of it (#2010). The input's solid of the volume checks is where the
        /// generalized winding number exceeds 0.5. An open sheet adds up to about +-0.5 next to it, so two crossing flat sheets, oriented
        /// alike, read as a solid in the wedge between them: the unit box with two crossing sheets through its top read IoU 0.94 against
        /// that reading, in every frame, so the exact resolve's box was refused, and the solidify grid, which depends on the frame, was
        /// taken. Such a sheet has no solid: its capped pseudo-solid is dropped before the resolve's union (DropThinComponents), so it adds
        /// none to the reference either. A component is left out if all three hold:
        /// - it is flat: open, with a capped volume that is numerically zero (CappedZeroVolume; the components that do not qualify in
        ///   ProvenancePositions);
        /// - it crosses a solid: one of its vertices is clearly inside the other components and one clearly outside (their winding number
        ///   above 0.75 and below 0.25, the flat components all left out). The faces of a polygon soup, with gaps between them or meeting
        ///   at T-junctions, and the flat caps of a coin cross no solid, and a solid made of them keeps its reference (review of #2010);
        /// - it is not a face of a solid: fewer than half of its boundary vertices lie on another component (within a hundredth of the
        ///   shortest edge of positive length at the vertex, the weld scale of OrientedReference), eg not a coin's cap where the coin
        ///   passes through a box. Two crossing sheets share only the ends of their crossing line.
        /// input itself if nothing is left out, and if the components that are not flat have no triangle (then there is no solid either way).
        /// (DropThinComponents needs no "face of a solid" exception: it removes closed components of numerically zero volume of the
        /// resolve's input, the repair stage's caps, and keeps any with a vertex at an exclusive position of a qualifying input component;
        /// a face of a soup is open, and a soup solid that the repair stage closes has a real volume)
        /// </summary>
        internal static DMesh3 WithoutFlatSheets(DMesh3 input)
        {
            bool open = false;
            foreach (int eid in input.BoundaryEdgeIndices()) {
                open = true;
                break;
            }
            if (open == false)
                return input;
            var comps = new MeshConnectedComponents(input);
            comps.FindConnectedT();
            var cap = new CapBuffers();
            List<int> flat = null;
            int flatTriangles = 0;
            for (int c = 0; c < comps.Count; ++c) {
                int[] tris = comps.Components[c].Indices;
                if (CappedZeroVolume(input, tris, cap)) {
                    (flat = flat ?? new List<int>()).Add(c);
                    flatTriangles += tris.Length;
                }
            }
            if (flat == null || flatTriangles == input.TriangleCount)
                return input;
            // the other components and their winding number
            var solid = new DMesh3(input);
            foreach (int c in flat)
                foreach (int t in comps.Components[c].Indices)
                    solid.RemoveTriangle(t, false);
            var solidTree = new DMeshAABBTree3(solid, true);
            int[] componentOf = new int[input.MaxTriangleID];
            for (int k = 0; k < comps.Count; ++k)
                foreach (int t in comps.Components[k].Indices)
                    componentOf[t] = k;
            // (the two conditions are pure functions of the component, so their order does not change the set left out, and the order is a
            // question of cost. A winding number of the solid is a sum over all its triangles on a soup (direct sum) and over its boundary
            // edges on an open mesh, 0.6 ms at 167,000 triangles; a closed solid costs a single ray, one with a few holes a few edges. With
            // many flat components (one query per vertex of each) against such a solid, the face-of-a-solid test goes first, a
            // nearest-triangle query per boundary vertex: the unwelded soup of a solid has thousands of flat components, each a face of the
            // solid, which it spares the winding numbers; and the winding numbers of a position are kept, a soup repeats every position
            // at each triangle that has it. It costs the tree over the input, about 0.25 microseconds a triangle, and a winding number
            // about 15 nanoseconds a unit of its size w (the triangles, or the boundary edges of the winding cache), so it is chosen where
            // flat components * w >= 16 * input triangles; the cache is built by the first query anyway. Otherwise the order and the
            // lazy tree are as before)
            ExactWindingCache winding = solidTree.GetExactWindingCache();
            long windingSize = winding.UseDirectSum ? winding.TriangleCount : winding.BoundaryCount;
            bool faceFirst = flat.Count * windingSize >= 16L * input.TriangleCount;
            DMeshAABBTree3 tree = null;
            // (with that many queries the two caches of the fast sum pay: 538 s to 10 s on a file of 181,000 loose triangles. Its answers are those of the full sum)
            var solidWinding = new SolidBooleanPipeline.ResultCheck.WindingNumber(solidTree, faceFirst ? SolidBooleanPipeline.ResultCheck.WindingNumber.FastTerms : int.MaxValue);
            var windingAt = faceFirst ? new Dictionary<(long, long, long), int>() : null;
            List<int> leaveOut = null;
            foreach (int c in flat) {
                int[] tris = comps.Components[c].Indices;
                if (faceFirst) {
                    tree = tree ?? new DMeshAABBTree3(input, true);
                    if (bounds_other_components(input, tris, c, componentOf, tree))
                        continue;
                    if (crosses_solid(input, tris, solidWinding, windingAt) == false)
                        continue;
                } else {
                    if (crosses_solid(input, tris, solidWinding, null) == false)
                        continue;
                    tree = tree ?? new DMeshAABBTree3(input, true);
                    if (bounds_other_components(input, tris, c, componentOf, tree))
                        continue;
                }
                (leaveOut = leaveOut ?? new List<int>()).AddRange(tris);
            }
            if (leaveOut == null)
                return input;
            var m = new DMesh3(input);
            foreach (int t in leaveOut)
                m.RemoveTriangle(t, false);
            return m;
        }

        // test hook: the winding numbers WithoutFlatSheets evaluated on this thread (one per distinct position of a flat component not spared by
        // the face-of-a-solid condition)
        [ThreadStatic] internal static long WindingQueriesOfFlatSheets;

        // whether the component tris has a vertex inside solid (winding number above 0.75) and one outside (below 0.25); the
        // side of a position is kept in windingAt, if given
        static bool crosses_solid(DMesh3 input, int[] tris, SolidBooleanPipeline.ResultCheck.WindingNumber solid, Dictionary<(long, long, long), int> windingAt)
        {
            bool inside = false, outside = false;
            var seen = new HashSet<int>();
            foreach (int t in tris) {
                Index3i tv = input.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    if (seen.Add(tv[k]) == false)
                        continue;
                    Vector3d p = input.GetVertex(tv[k]);
                    // (by the bits of the coordinates: -0 and +0 are two positions here; no cache: each position is queried)
                    var key = (BitConverter.DoubleToInt64Bits(p.x), BitConverter.DoubleToInt64Bits(p.y), BitConverter.DoubleToInt64Bits(p.z));
                    int side;
                    if (windingAt == null || windingAt.TryGetValue(key, out side) == false) {
                        ++WindingQueriesOfFlatSheets;
                        side = solid.Side(p, 0.25, 0.75);
                        if (windingAt != null)
                            windingAt[key] = side;
                    }
                    inside |= side > 0;
                    outside |= side < 0;
                    if (inside && outside)
                        return true;
                }
            }
            return false;
        }

        // whether vertex v of mesh lies on a triangle that tree's filter lets through: closer than a hundredth of the shortest edge of positive
        // length at v (the weld scale of OrientedReference; no such edge: no). Shared by WithoutFlatSheets (#2010) and CapCurvedSheets (#2011)
        static bool on_filtered_triangle(DMesh3 mesh, int v, DMeshAABBTree3 tree)
        {
            Vector3d p = mesh.GetVertex(v);
            double shortest = double.PositiveInfinity;
            foreach (int w in mesh.VtxVerticesItr(v)) {
                double d = p.Distance(mesh.GetVertex(w));
                if (d > 0)
                    shortest = Math.Min(shortest, d);
            }
            double tol = 0.01 * shortest;
            return tol > 0 && tol < double.PositiveInfinity && tree.FindNearestTriangle(p, tol) != DMesh3.InvalidID;
        }

        // whether at least half of the boundary vertices of the component tris (number c in componentOf) lie on a triangle of another
        // component: closer than a hundredth of the shortest edge of positive length at the vertex (none: not on another component)
        static bool bounds_other_components(DMesh3 input, int[] tris, int c, int[] componentOf, DMeshAABBTree3 tree)
        {
            var boundary = new HashSet<int>();
            foreach (int t in tris) {
                Index3i tv = input.GetTriangle(t), te = input.GetTriEdges(t);
                for (int k = 0; k < 3; ++k)
                    if (input.IsBoundaryEdge(te[k])) {
                        boundary.Add(tv[k]);
                        boundary.Add(tv[(k + 1) % 3]);
                    }
            }
            int on = 0;
            tree.TriangleFilterF = t => componentOf[t] != c;
            try {
                foreach (int v in boundary)
                    if (on_filtered_triangle(input, v, tree))
                        ++on;
            } finally {
                tree.TriangleFilterF = null;
            }
            return 2 * on >= boundary.Count;
        }

        // the buffers of CappedZeroVolume, reused across the components of one ProvenancePositions
        internal sealed class CapBuffers
        {
            internal readonly List<long> Edges = new List<long>();       // directed boundary edges (from << 32 | to), sorted
            internal readonly List<bool> Used = new List<bool>();
            internal readonly List<CanonicalTriangle> Triangles = new List<CanonicalTriangle>();
            internal readonly List<int> Corners = new List<int>();
            internal readonly List<int> LoopVertices = new List<int>();   // the loops of BoundaryLoops, one after the other
            internal readonly List<int> LoopStarts = new List<int>();     // where each starts in LoopVertices, then LoopVertices.Count
        }

        // a triangle rotated to start at its smallest vertex id (a, b, c in its own orientation); ordered by its sorted vertex-id triple,
        // then by b (the two orientations of one vertex set), so the order of a component's triangles depends on their vertex ids only
        internal struct CanonicalTriangle
        {
            internal int A, B, C;
            internal CanonicalTriangle(Index3i tv)
            {
                int k = tv.a <= tv.b && tv.a <= tv.c ? 0 : (tv.b <= tv.c ? 1 : 2);
                A = tv[k]; B = tv[(k + 1) % 3]; C = tv[(k + 2) % 3];
            }
            internal static readonly Comparison<CanonicalTriangle> Order = (x, y) => {
                int c = x.A.CompareTo(y.A);
                if (c != 0) return c;
                c = Math.Min(x.B, x.C).CompareTo(Math.Min(y.B, y.C));
                if (c != 0) return c;
                c = Math.Max(x.B, x.C).CompareTo(Math.Max(y.B, y.C));
                return c != 0 ? c : x.B.CompareTo(y.B);
            };
        }

        /// <summary> (tests) the curved open sheets the last Apply() capped before the repair stage (CapCurvedSheets), and those whose cap was refused </summary>
        internal int CurvedSheetsCapped { get; private set; }
        internal int CurvedSheetCapsRefused { get; private set; }

        /// <summary>
        /// #2011: caps the qualifying curved open sheets of mesh before the repair stage, in place (the caps stay in Mesh also where Apply()
        /// is false or cancelled, as the repair stage's own changes do); returns how many. The repair stage's hole fill
        /// (MinimalHoleFill, MeshAutoRepair) chooses its triangulation by floating-point comparisons against absolute tolerances, so on a
        /// non-planar loop with near ties (a half-cylinder sheet) it chose a different fill in each frame, a thin lens hugging the sheet, and
        /// the resolve kept frame-dependent pieces of it. Here a component is capped if it is open, qualifies (its capped volume is not
        /// numerically zero, CappedZeroVolume: a flat sheet is left to DropThinComponents), its boundary closes into consistently oriented
        /// loops (BoundaryLoops, canonical), and it crosses the solid of the closed components (a vertex with their winding number above
        /// 0.75 and one below 0.25: the resolve unions its cap with them). An open part on its own (an open sphere, a bowl, a cube without a
        /// face) keeps the repair stage's fill, as before, and so do a component whose loops all have 3 vertices (the repair stage fills
        /// such a loop with its triangle: nothing to choose), a component with a boundary vertex on another open component (a patch of a solid
        /// stored apart, eg two hemispheres or a tube and its end disks, which the repair stage welds), and every component with RepairF or
        /// ConfigureRepair (the caller's repair stage or its settings). Limits: the centroid and the exact checks read the rounded
        /// coordinates of the frame, so a cap that nearly touches the sheet can be taken in one rotated frame and refused in another (the
        /// 2^k scales give the same decision bit for bit); a sheet whose vertices all lie outside the solid is not capped, even where its
        /// triangles pass through it. The cap of a loop of 3 is its triangle, of a longer loop the fan from its centroid (a
        /// new vertex, the mean of the loop's vertices in loop order), (c, v[i+1], v[i]): against the boundary's direction, oriented as the
        /// component. The choice depends on the vertex ids only, so it is the same in every frame (the 2^k scales bit for bit). A cap is
        /// taken only if it is valid, exactly: no cap triangle degenerate (ExactTriangleIntersection.IsDegenerate) and no intersection
        /// beyond shared vertices and edges among the component's triangles and its caps (the exact test of
        /// MeshRepairMetrics.HasSelfIntersections); otherwise (eg a C-shaped loop, whose fan folds over itself) the component stays open,
        /// as before, and is counted in refused. Components that do not qualify, closed ones and those without such loops are not touched
        /// </summary>
        internal static int CapCurvedSheets(DMesh3 mesh, out int refused)
        {
            return CapCurvedSheets(mesh, out refused, out _);
        }

        // largestArea: the area of the largest of the lids (one for each sheet), 0 if there is none
        static int CapCurvedSheets(DMesh3 mesh, out int refused, out double largestArea)
        {
            refused = 0;
            largestArea = 0;
            bool open = false;
            foreach (int eid in mesh.BoundaryEdgeIndices()) {
                open = true;
                break;
            }
            if (open == false)
                return 0;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var b = new CapBuffers();
            var plans = new List<CapPlan>();
            SolidBooleanPipeline.ResultCheck.WindingNumber solidWinding = null;
            DMeshAABBTree3 meshTree = null;
            int[] componentOf = null;
            bool[] openComponent = null;
            for (int c = 0; c < comps.Count; ++c) {
                int[] tris = comps.Components[c].Indices;
                if (CappedZeroVolume(mesh, tris, b) || BoundaryLoops(mesh, tris, b) == false || only_triangle_loops(b))
                    continue;
                // (only a sheet that crosses the solid of the closed components: the resolve unions its cap with them)
                if (solidWinding == null) {
                    var solid = DMesh3.WithoutNormals();
                    var map = new Dictionary<int, int>();
                    Func<int, int> id = v => {
                        if (map.TryGetValue(v, out int w) == false)
                            map[v] = w = solid.AppendVertex(mesh.GetVertex(v));
                        return w;
                    };
                    for (int k = 0; k < comps.Count; ++k)
                        if (closed_component(mesh, comps.Components[k].Indices))
                            foreach (int t in comps.Components[k].Indices) {
                                Index3i tv = mesh.GetTriangle(t);
                                solid.AppendTriangle(id(tv.a), id(tv.b), id(tv.c));
                            }
                    if (solid.TriangleCount == 0)
                        return 0;
                    // (closed parts: one ray for each query)
                    solidWinding = new SolidBooleanPipeline.ResultCheck.WindingNumber(solid, int.MaxValue);
                }
                if (crosses_solid(mesh, tris, solidWinding, null) == false)
                    continue;
                // (a boundary vertex on another open component: a patch of a solid stored apart (two hemispheres, a tube and its end disks),
                // which the repair stage's weld and crack repair join; the cap would close it on its own)
                if (componentOf == null) {
                    componentOf = new int[mesh.MaxTriangleID];
                    openComponent = new bool[comps.Count];
                    for (int k = 0; k < comps.Count; ++k) {
                        openComponent[k] = closed_component(mesh, comps.Components[k].Indices) == false;
                        foreach (int t in comps.Components[k].Indices)
                            componentOf[t] = k;
                    }
                    meshTree = new DMeshAABBTree3(mesh, true);
                }
                if (boundary_touches_other(mesh, tris, c, componentOf, openComponent, meshTree))
                    continue;
                // (CappedZeroVolume false and loops: open, consistently oriented, a capped volume that is not numerically zero)
                CapPlan plan = cap_plan(mesh, b);
                if (cap_valid(mesh, tris, plan))
                    plans.Add(plan);
                else
                    ++refused;
            }
            int capped = 0;
            foreach (CapPlan plan in plans) {
                var ids = new int[plan.Centroids.Count];
                for (int k = 0; k < ids.Length; ++k)
                    ids[k] = mesh.AppendVertex(plan.Centroids[k]);
                double area = 0;
                foreach (Index3i t in plan.Triangles) {
                    // (cap_valid appended the same triangles to a copy of the component; the mesh refuses one only at an edge with two
                    // triangles already, and the cap's edges are the component's boundary edges, which no other component shares, and edges
                    // at the new centroids: unreachable)
                    int tid = mesh.AppendTriangle(plan.Id(t.a, ids), plan.Id(t.b, ids), plan.Id(t.c, ids));
                    if (tid < 0)
                        throw new InvalidOperationException("MeshRobustRepair.CapCurvedSheets: a valid cap was refused by the mesh");
                    area += mesh.GetTriArea(tid);
                }
                largestArea = Math.Max(largestArea, area);
                ++capped;
            }
            return capped;
        }

        // whether a boundary vertex of the component tris (number c in componentOf) lies on a triangle of another open component, or on a
        // triangle of its own component that is not incident to it (an unwelded seam): closer than a hundredth of the shortest edge of
        // positive length at the vertex (the weld scale of OrientedReference). (A closed component is a solid of its own: a sheet that
        // touches it is no patch of it)
        static bool boundary_touches_other(DMesh3 mesh, int[] tris, int c, int[] componentOf, bool[] open, DMeshAABBTree3 tree)
        {
            int current = -1;
            // (another open component, or a triangle of this one that is not incident to the vertex: an unwelded seam, eg the columns u = 0
            // and u = 1 of a UV sphere a rounding apart, which the repair stage's weld joins)
            tree.TriangleFilterF = t => {
                if (componentOf[t] != c)
                    return open[componentOf[t]];
                Index3i tv = mesh.GetTriangle(t);
                return tv.a != current && tv.b != current && tv.c != current;
            };
            try {
                var seen = new HashSet<int>();
                foreach (int t in tris) {
                    Index3i tv = mesh.GetTriangle(t), te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        if (mesh.IsBoundaryEdge(te[k]) == false)
                            continue;
                        foreach (int v in new[] { tv[k], tv[(k + 1) % 3] }) {
                            if (seen.Add(v) == false)
                                continue;
                            current = v;
                            if (on_filtered_triangle(mesh, v, tree))
                                return true;
                        }
                    }
                }
                return false;
            } finally {
                tree.TriangleFilterF = null;
            }
        }

        // every loop of b has 3 vertices: the repair stage fills each with that triangle, nothing to choose
        static bool only_triangle_loops(CapBuffers b)
        {
            for (int l = 0; l + 1 < b.LoopStarts.Count; ++l)
                if (b.LoopStarts[l + 1] - b.LoopStarts[l] != 3)
                    return false;
            return true;
        }

        static bool closed_component(DMesh3 mesh, int[] tris)
        {
            foreach (int t in tris) {
                Index3i te = mesh.GetTriEdges(t);
                if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c))
                    return false;
            }
            return true;
        }


        // the cap triangles of one component: vertex ids of the mesh, and -1 - k for its k-th centroid
        sealed class CapPlan
        {
            internal readonly List<Vector3d> Centroids = new List<Vector3d>();
            internal readonly List<Index3i> Triangles = new List<Index3i>();
            internal int Id(int v, int[] centroidIds) => v >= 0 ? v : centroidIds[-1 - v];
            internal Vector3d Position(DMesh3 mesh, int v) => v >= 0 ? mesh.GetVertex(v) : Centroids[-1 - v];
        }

        // the caps of the loops in b (BoundaryLoops): a loop of 3 its triangle, a longer one the fan from its centroid
        static CapPlan cap_plan(DMesh3 mesh, CapBuffers b)
        {
            var plan = new CapPlan();
            List<int> loops = b.LoopVertices;
            for (int l = 0; l + 1 < b.LoopStarts.Count; ++l) {
                int first = b.LoopStarts[l], end = b.LoopStarts[l + 1], n = end - first;
                if (n == 3) {
                    plan.Triangles.Add(new Index3i(loops[first], loops[first + 2], loops[first + 1]));
                    continue;
                }
                var sum = Vector3d.Zero;
                for (int i = first; i < end; ++i)
                    sum += mesh.GetVertex(loops[i]);
                plan.Centroids.Add(sum / n);
                int c = -plan.Centroids.Count;
                for (int i = 0; i < n; ++i)
                    plan.Triangles.Add(new Index3i(c, loops[first + (i + 1) % n], loops[first + i]));
            }
            return plan;
        }

        // the caps valid (exact): no cap triangle and no triangle of the component degenerate, and no intersection beyond shared vertices
        // and edges among the component's triangles and the caps (also none within the component: a self-intersecting sheet is not capped)
        static bool cap_valid(DMesh3 mesh, int[] tris, CapPlan plan)
        {
            var test = DMesh3.WithoutNormals();
            var map = new Dictionary<int, int>();
            Func<int, int> id = v => {
                if (map.TryGetValue(v, out int w) == false)
                    map[v] = w = test.AppendVertex(plan.Position(mesh, v));
                return w;
            };
            foreach (Index3i t in plan.Triangles) {
                var T = new Triangle3d(plan.Position(mesh, t.a), plan.Position(mesh, t.b), plan.Position(mesh, t.c));
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    return false;
            }
            foreach (int t in tris) {
                Index3i tv = mesh.GetTriangle(t);
                // (a degenerate triangle of the sheet: the exact test skips it, so a cap through it would not be seen)
                var S = new Triangle3d(mesh.GetVertex(tv.a), mesh.GetVertex(tv.b), mesh.GetVertex(tv.c));
                if (ExactTriangleIntersection.IsDegenerate(ref S))
                    return false;
                if (test.AppendTriangle(id(tv.a), id(tv.b), id(tv.c)) < 0)
                    return false;
            }
            foreach (Index3i t in plan.Triangles)
                if (test.AppendTriangle(id(t.a), id(t.b), id(t.c)) < 0)
                    return false;
            return MeshRepairMetrics.HasSelfIntersections(test) == false;
        }

        /// <summary>
        /// The boundary loops of the open component tris of input, canonical (CappedZeroVolume): its edges with one triangle, directed as
        /// that triangle has them, sorted by (start, end) vertex id; a loop starts at the smallest unused start and follows the edge from the
        /// current vertex with the smallest end vertex id. Into b.LoopVertices, loop l from b.LoopStarts[l] to b.LoopStarts[l + 1] (exclusive,
        /// its first vertex not repeated). false (no loops) for a closed component, for an interior edge that its two triangles use in the
        /// same direction (inconsistently oriented), and for a boundary that does not close into loops (an open span)
        /// </summary>
        internal static bool BoundaryLoops(DMesh3 input, int[] tris, CapBuffers b)
        {
            List<long> edges = b.Edges;
            edges.Clear();
            b.LoopVertices.Clear();
            b.LoopStarts.Clear();
            foreach (int t in tris) {
                Index3i tv = input.GetTriangle(t), te = input.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    int from = tv[k], to = tv[(k + 1) % 3];
                    if (input.IsBoundaryEdge(te[k])) {
                        edges.Add(((long)from << 32) | (uint)to);
                    } else {
                        // an interior edge: its other triangle must use it from to to from
                        Index2i et = input.GetEdgeT(te[k]);
                        Index3i ov = input.GetTriangle(et.a == t ? et.b : et.a);
                        if ((ov.a == from && ov.b == to) || (ov.b == from && ov.c == to) || (ov.c == from && ov.a == to))
                            return false;   // (inconsistently oriented)
                    }
                }
            }
            if (edges.Count == 0)
                return false;
            edges.Sort();
            List<bool> used = b.Used;
            used.Clear();
            for (int i = 0; i < edges.Count; ++i)
                used.Add(false);
            List<int> loops = b.LoopVertices;
            int next = 0;
            while (true) {
                while (next < edges.Count && used[next])
                    ++next;
                if (next == edges.Count)
                    break;
                // a loop: from the smallest unused start, each step the unused edge of the current vertex with the smallest end
                b.LoopStarts.Add(loops.Count);
                int start = (int)(edges[next] >> 32), cur = (int)(uint)edges[next];
                used[next] = true;
                loops.Add(start);
                while (cur != start) {
                    int e = first_unused_from(edges, used, cur);
                    if (e < 0)
                        return false;       // (an open span: the boundary does not close)
                    used[e] = true;
                    loops.Add(cur);
                    cur = (int)(uint)edges[e];
                }
            }
            b.LoopStarts.Add(loops.Count);
            return true;
        }

        /// <summary>
        /// Whether the open component tris of input has a numerically zero volume (MeshRoundingRepair.numerically_zero_volume, the rule of
        /// #1067) once its boundary loops are capped; false for a closed component (it is not capped and qualifies whatever its volume), for
        /// one whose boundary does not close into loops, and for one with an interior edge whose two triangles use it in the same direction
        /// (inconsistently oriented: the capped surface would not be closed, its volume would depend on the reference point): those qualify,
        /// kept, the conservative side. Canonical (reviews of #2000): the decision, and the floating-point sums it starts from, depend on the
        /// triangles and their vertex ids only, not on the order of the triangles. The boundary is the component's own (a bowtie vertex
        /// shared with another component does not lead into it): its edges with one triangle, directed as that triangle has them, sorted by
        /// (start, end) vertex id. A loop starts at the smallest unused start and follows the edge from the current vertex with the smallest
        /// end vertex id; it starts at its smallest vertex. Its cap is the fan from its first vertex v0, (v0, v[i+1], v[i]), against the
        /// boundary's direction, so the capped surface is oriented as the component. The cap is only a volume sum: a fan triangle along an
        /// existing edge of the component is not refused. The sums run over the component's triangles in their canonical order
        /// (CanonicalTriangle), then the caps in loop order, relative to the component's smallest vertex id.
        /// </summary>
        internal static bool CappedZeroVolume(DMesh3 input, int[] tris, CapBuffers buffers = null)
        {
            var b = buffers ?? new CapBuffers();
            if (BoundaryLoops(input, tris, b) == false)
                return false;       // (closed, inconsistently oriented, or an open span: the component qualifies)
            List<CanonicalTriangle> sorted = b.Triangles;
            sorted.Clear();
            foreach (int t in tris)
                sorted.Add(new CanonicalTriangle(input.GetTriangle(t)));
            sorted.Sort(CanonicalTriangle.Order);
            List<int> corners = b.Corners;
            corners.Clear();
            foreach (CanonicalTriangle ct in sorted) {
                corners.Add(ct.A); corners.Add(ct.B); corners.Add(ct.C);
            }
            List<int> loops = b.LoopVertices;
            for (int l = 0; l + 1 < b.LoopStarts.Count; ++l) {
                int first = b.LoopStarts[l], end = b.LoopStarts[l + 1];
                for (int i = first + 1; i + 1 < end; ++i) {
                    corners.Add(loops[first]); corners.Add(loops[i + 1]); corners.Add(loops[i]);
                }
            }
            int count = corners.Count / 3;
            // (corners[0]: the first canonical triangle starts at the component's smallest vertex id)
            Vector3d o = input.GetVertex(corners[0]);
            double area = 0, volume = 0, tripleNorms = 0, largest = 0;
            for (int k = 0; k < count; ++k) {
                Vector3d pa = input.GetVertex(corners[3 * k]), pb = input.GetVertex(corners[3 * k + 1]), pc = input.GetVertex(corners[3 * k + 2]);
                area += 0.5 * (pb - pa).Cross(pc - pa).Length;
                volume += (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
            }
            return MeshRoundingRepair.numerically_zero_volume(count, () => {
                var index = new Dictionary<int, int>();
                var xyz = new List<double>();
                var ids = new int[corners.Count];
                for (int k = 0; k < corners.Count; ++k) {
                    if (index.TryGetValue(corners[k], out int id) == false) {
                        index[corners[k]] = id = xyz.Count / 3;
                        Vector3d p = input.GetVertex(corners[k]);
                        xyz.Add(p.x); xyz.Add(p.y); xyz.Add(p.z);
                    }
                    ids[k] = id;
                }
                return (xyz.ToArray(), ids);
            }, volume, area, largest, tripleNorms);
        }

        // the first unused edge in edges (sorted by start, then end) that starts at v: the one with the smallest end; -1 if none
        static int first_unused_from(List<long> edges, List<bool> used, int v)
        {
            long key = (long)v << 32;
            int lo = 0, hi = edges.Count;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (edges[mid] < key) lo = mid + 1; else hi = mid;
            }
            for (int i = lo; i < edges.Count && (edges[i] >> 32) == v; ++i)
                if (used[i] == false)
                    return i;
            return -1;
        }
    }
}
