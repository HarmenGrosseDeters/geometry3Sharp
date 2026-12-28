// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        // an input mesh as Compute prepares it: whether its coordinates are finite, and (if they are) the mesh it works on
        // (oriented consistently where needed, see oriented), whether that one is closed in the winding number sense,
        // and how many triangles were flipped. Computed once for the first mesh of IntersectEach / DifferenceEach and
        // handed to each boolean (PreparedFirst), so that every boolean does exactly what a separate one does.
        internal sealed class PreparedInput
        {
            public DMesh3 Source, Input;
            public bool Finite, Closed;
            public int Reoriented;
            // of Reoriented, the triangles of components that are closed by themselves (oriented)
            public int ReorientedInClosed;
            // the components of a closed input (triangles connected across edges with two triangles, by vertex position): the
            // triangle ids of component c are ComponentTriangles[ComponentStart[c] .. ComponentStart[c + 1]), in the order of a
            // traversal from the component's lowest id; null for an open input (InsideOutCells counts closed inputs only) and without CountInsideOutCells
            public int[] ComponentTriangles, ComponentStart;
            // a sheet: why it is not an oriented manifold surface, and a triangle of it
            public SheetRefusal Refusal;
            public int RefusalTriangle = -1;
            public string RefusalText;
        }

        // a sheet is used as given: finite coordinates, and an oriented manifold surface by position (every edge used once, or twice in
        // opposite directions; a free edge is the sheet's rim). Never reoriented or repaired: the orientation is the caller's statement
        [MethodImpl(JitHints.Optimize)]
        internal static PreparedInput prepare_sheet(DMesh3 mesh)
        {
            var p = new PreparedInput() { Source = mesh, Input = mesh, Finite = true, Closed = false };
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (finite(v.x) == false || finite(v.y) == false || finite(v.z) == false) {
                    p.Finite = false;
                    return p;
                }
            }
            int[] pos = weld_vertices(mesh);
            int cap = 3 * mesh.TriangleCount, m = 0;
            var keys = new long[cap];
            var items = new long[cap];      // 2 (3 t + k) + 1 if the edge runs from the smaller welded vertex to the larger
            foreach (int t in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(t);
                int[] w = { pos[f.a], pos[f.b], pos[f.c] };
                for (int k = 0; k < 3; ++k) {
                    int u = w[k], v = w[(k + 1) % 3];
                    if (u == v)
                        continue;
                    keys[m] = ExactMeshArrangement.EdgeKey(u, v);
                    items[m] = 2L * (3L * t + k) + (u < v ? 1 : 0);
                    ++m;
                }
            }
            Array.Resize(ref keys, m);
            Array.Resize(ref items, m);
            Array.Sort(keys, items);
            long nonManifold = long.MaxValue, inconsistent = long.MaxValue;
            for (int g0 = 0, g1; g0 < m; g0 = g1) {
                g1 = g0 + 1;
                while (g1 < m && keys[g1] == keys[g0]) g1++;
                long lowest = long.MaxValue;
                for (int g = g0; g < g1; ++g)
                    lowest = Math.Min(lowest, items[g] / 2 / 3);
                if (g1 - g0 > 2)
                    nonManifold = Math.Min(nonManifold, lowest);
                else if (g1 - g0 == 2 && (items[g0] & 1) == (items[g0 + 1] & 1))
                    inconsistent = Math.Min(inconsistent, lowest);
            }
            if (nonManifold != long.MaxValue) {
                p.Refusal = SheetRefusal.NotSurface;
                p.RefusalTriangle = (int)nonManifold;
                p.RefusalText = "an edge is used by more than two triangles, eg at triangle " + nonManifold;
            } else if (inconsistent != long.MaxValue) {
                p.Refusal = SheetRefusal.OrientationInconsistent;
                p.RefusalTriangle = (int)inconsistent;
                p.RefusalText = "two triangles run through an edge in the same direction, eg at triangle " + inconsistent;
            }
            return p;
        }

        internal static PreparedInput prepare_input(DMesh3 mesh, NestingContext nest = null, bool components = false)
        {
            var p = new PreparedInput() { Source = mesh, Finite = all_finite(mesh) };
            if (p.Finite == false)
                return p;
            p.Input = mesh;
            int[] pos = null;       // (the vertices welded by position, computed when needed and shared)
            p.Closed = windingClosed(mesh, ref pos);
            // (ByNesting: also a closed input goes through oriented, which decides by nesting if every edge has an even number of
            // triangles; a winding-closed input always does, as the directions at an edge cancel only in pairs, so no closed input
            // falls back to the area rule here)
            if (p.Closed == false || nest != null) {
                if (pos == null)
                    pos = weld_vertices(mesh);
                DMesh3 o = oriented(mesh, pos, out p.Reoriented, out p.ReorientedInClosed, nest);
                if (o != mesh) {
                    p.Input = o;
                    p.Closed = windingClosed(o, ref pos);
                }
            }
            if (p.Closed && components) {
                if (pos == null)
                    pos = weld_vertices(p.Input);
                edge_components(p.Input, EdgeTable.Build(p.Input, pos), out p.ComponentTriangles, out p.ComponentStart);
            }
            return p;
        }

        // The signed volume of the triangles of one component is certainly negative (as oriented).
        //
        // The volume is v6 / 6 with v6 = sum over the n triangles of the triple product (a - o) . ((b - o) x (c - o)), o a vertex of
        // the component (so that the terms are small far from the origin). It is computed in doubles; the sign is only used if
        // it is certain, by this bound on the rounding. u = 2^-53. Write x = a - o, y = b - o, z = c - o, and T = |x| |y| |z|
        // (Euclidean norms). Each coordinate of a difference has a relative error of at most u. A component of the cross
        // product y x z is a difference of two products, with a relative error of at most 3u on each (the two input
        // errors and the rounding of the product) and u for the subtraction, so its error is at most about 5u (|y_i z_j| + |y_j z_i|)
        // <= 5u |y| |z| (Cauchy-Schwarz), and the error of the vector at most 5 sqrt(3) u |y| |z| < 9u |y| |z|. The dot product with x
        // adds this error times |x| (<= 9u T), the rounding of x's own components (<= u T) and of three products and two
        // sums (<= 5u |x| |w| <= 5u T, with |w| <= |y| |z| up to the same error): at most 15u T for one term, so |term error| <= 32u T
        // holds with a margin of 2 (second-order terms included). The sum of n terms adds at most (n - 1) u times the sum of
        // the absolute terms, which is at most the sum of the T (Hadamard: |term| <= T). So |v6 computed - v6 true| <= (32 + n) u S,
        // S = the sum of the T. The sign is certain, and negative, if v6 < -(32 + n) u S. Below that the component is not refused:
        // its volume is zero within the rounding of its own size (a flat component, or a solid thinner than about (32 + n) u of
        // its extent), so it is used as given, by the winding rule, exactly as a mesh that is not embedded is used otherwise.
        // That is safe: such a solid has no volume to speak of in the result, and a flat one has none at all. S is computed in
        // doubles too; its relative error (a few u) is far inside the margin of 2. The count n and S are for the component,
        // not for the mesh.
        //
        // The underflow term (#1347). The relative bound assumes no product underflows. Where the differences are near 2^-358
        // the triple products are subnormal (and S = |x| |y| |z| rounds to 0, so the bound did too: every v6 < 0 was
        // "certainly negative"). A subnormal product has an absolute rounding error of at most 2^-1075 (half the spacing eps =
        // 2^-1074); the six products of the cross product err by at most 2^-1074 in each of its components, which the dot
        // product multiplies by |x_i| (|x|_1 in all), and its three products add 3 * 2^-1075: at most eps (|x|_1 + 1.5) for
        // one term (the sums of subnormals are exact, the differences of doubles too where subnormal). The term used is
        // ExactPredicates.UnderflowUnit = 256 eps = 2^-1066 times (|x|_1 + 1) per triangle, as VolumeSumWithBound, which is at
        // least eps (|x|_1 + 1.5) (256 (|x|_1 + 1) >= |x|_1 + 1.5 for every |x|_1 >= 0). It is also at least the relative
        // bound where S underflows: S below 2^-1022 means (32 + n) u S < (32 + n) 2^-1075 <= 256 n 2^-1074. The two parts are
        // added (two non-negative bounds of independent error sources) and the sum rounds once more, far inside the margin of
        // 2 of the relative part. In the normal range (|x|_1 + 1) 2^-1066 is below u S unless S < about 2^-1010: nothing
        // changes there. A component that small is not refused: its volume is zero within the rounding of its own size.
        // scale: a power of two for the coordinates (exact), where the volume of the component could leave the range of a double
        internal static bool negative_volume(DMesh3 mesh, List<int> component, double scale = 1)
        {
            return negative_scaled_volume(mesh, component, 1);
        }

        // the same, scale: a power of two for the coordinates (exact), where the volume of the component could leave the range of a double
        static bool negative_scaled_volume(DMesh3 mesh, List<int> component, double scale)
        {
            Vector3d o = mesh.GetVertex(mesh.GetTriangle(component[0]).a);
            double v6 = 0, norms = 0, under = 0;
            foreach (int t in component) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                Vector3d x = (a - o) * scale, y = (b - o) * scale, z = (c - o) * scale;
                v6 += x.Dot(y.Cross(z));
                norms += x.Length * y.Length * z.Length;
                under += Math.Abs(x.x) + Math.Abs(x.y) + Math.Abs(x.z) + 1;
            }
            return v6 < -((32.0 + component.Count) * 1.1102230246251565e-16 * norms + ExactPredicates.UnderflowUnit * under);
        }

        // every coordinate of the mesh is finite (per coordinate: the sum of finite coordinates can overflow)
        static bool all_finite(DMesh3 mesh)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (finite(v.x) == false || finite(v.y) == false || finite(v.z) == false)
                    return false;
            }
            return true;
        }

        // the components of a mesh (orientation does not matter): triangles connected across edges with exactly two triangles
        // (by welded vertices), the same components as oriented finds; each is listed from its lowest triangle id in the order
        // of a breadth-first traversal
        [MethodImpl(JitHints.Optimize)]
        static void edge_components(DMesh3 mesh, EdgeTable edges, out int[] triangles, out int[] start)
        {
            Index3i[] wtri = edges.Welded;
            int[] nbr = edges.Neighbour;
            triangles = new int[mesh.TriangleCount];
            var starts = new List<int>();
            var seen = new bool[mesh.MaxTriangleID];
            int count = 0;
            foreach (int root in mesh.TriangleIndices()) {
                if (seen[root])
                    continue;
                starts.Add(count);
                int from = count;
                seen[root] = true;
                triangles[count++] = root;
                for (int head = from; head < count; ++head) {
                    int t = triangles[head];
                    Index3i f = wtri[t];
                    for (int k = 0; k < 3; ++k) {
                        if (f[k] == f[(k + 1) % 3])
                            continue;
                        int o = nbr[3 * t + k];
                        if (o < 0 || o == t || seen[o])
                            continue;
                        seen[o] = true;
                        triangles[count++] = o;
                    }
                }
            }
            starts.Add(count);
            start = starts.ToArray();
        }

        // ByNesting of one input (a mesh that is closed modulo 2 is oriented by the parity of crossings, see
        // OrientationModes.ByNesting): the input as Compute uses it, or the status that refuses it with the reason in error
        // (Cancelled, SelfIntersectingInconsistent, InconsistentOrientation); Success also for an input that is not closed
        // modulo 2 (oriented by area, as without nesting)
        [MethodImpl(JitHints.Optimize)]
        BooleanStatus nest_input(DMesh3 mesh, int m, ref PreparedInput prepared, out string error)
        {
            error = null;
            var nest = new NestingContext(this, mesh);
            PreparedInput p = prepare_input(mesh, nest, CountInsideOutCells);
            if (nest.Stopped)
                return BooleanStatus.Cancelled;
            if (NestingSelfIntersectingPairsOfInput != null)
                NestingSelfIntersectingPairsOfInput[m] = nest.Tested ? nest.SelfIntersectingPairs : -1;
            if (nest.Inconsistent > 0) {
                error = "input mesh " + input_number(m) + " is closed modulo 2 but not embedded (" + nest.SelfIntersectingPairs + " pairs of its triangles meet beyond a common edge or vertex: " +
                    "self-intersections or coincident faces), and " + nest.Inconsistent + " of its triangles disagree with the orientation of the rest of their component: " +
                    "the orientation cannot be derived by nesting there (fix the intersections or the orientation)";
                return BooleanStatus.SelfIntersectingInconsistent;
            }
            if (nest.NegativeVolume > 0) {
                error = "input mesh " + input_number(m) + " is closed modulo 2 but not embedded (" + nest.SelfIntersectingPairs + " pairs of its triangles meet beyond a common edge or vertex), and " +
                    nest.NegativeVolume + " of its components enclose a negative volume as given: inside-out solids, or the walls of cavities; which of the two is not decided " +
                    "by nesting in a mesh that is not embedded (fix the intersections, or orient the components)";
                return BooleanStatus.InconsistentOrientation;
            }
            if (nest.Unorientable > 0) {
                error = "input mesh " + input_number(m) + " is closed modulo 2 and embedded, but " + nest.Unorientable + " of its components cannot be oriented consistently";
                return BooleanStatus.InconsistentOrientation;
            }
            prepared = p;
            return BooleanStatus.Success;
        }

        // the mesh oriented by nesting on its own, as Orientation = ByNesting uses it for an input (a copy where a triangle is turned); the mesh as given where that refuses it or is cancelled
        internal static DMesh3 OrientedByNesting(DMesh3 mesh, System.Threading.CancellationToken cancellation)
        {
            var one = new ExactMeshBoolean(new List<DMesh3> { mesh }, Operations.Union) { Cancellation = cancellation };
            var p = new PreparedInput();
            return one.nest_input(mesh, 0, ref p, out _) == BooleanStatus.Success && p.Input != null ? p.Input : mesh;
        }

        // The orientation of the components of one input by nesting (nest_input): its own one-mesh arrangement tells whether it is
        // embedded, and its box tree and front_crossings give, per component, one exact ray.
        //
        // Claim. Let M be closed modulo 2 (every edge, by position, has an even number of triangles) and embedded (no two
        // triangles meet except in a common edge or vertex; SelfIntersectingPairs of the arrangement is 0: it counts, exactly,
        // the pairs of triangles that meet beyond the corners they share, coincident faces and a vertex on another triangle
        // included). The complement of M falls into cells; the number n(p) of triangles a ray from a point p off M crosses,
        // taken mod 2, depends only on p: two rays differ by a closed mod-2 chain (the mod-2 sum of the two segments and an arc
        // at infinity) whose intersection number with the mod-2 cycle M is 0. Two cells that share a triangle have different
        // parity, as the triangle is crossed once. So the two sides of every triangle have different parity (also at an edge
        // with 2k triangles, whose wedges alternate), and orienting every triangle so that its front faces the even side gives
        // winding number n(p) mod 2 in {0, 1} (winding-closed). The parity is constant along a component, whose triangles
        // are joined across edges with exactly two triangles (the two sides of the edge are the same two cells), so one
        // triangle decides its component; the sign of the crossings is not used, only their parity (signed and unsigned counts
        // have the same parity). The ray starts at the centroid of the triangle t, which lies in no other triangle (embedded)
        // and is skipped itself, into the side that t's normal faces; a ray through an edge or vertex of another triangle (or in
        // its plane) is replaced by another one (front_crossings). If M is not embedded, the sides of a triangle crossed by
        // another alternate within it, no orientation of it is right, and nothing is derived (SelfIntersectingInconsistent where
        // the orientation is inconsistent, else the given orientation stays).
        internal sealed class NestingContext
        {
            readonly ExactMeshBoolean owner;
            readonly DMesh3 mesh;
            ExactMeshBoolean one;               // the instance whose arrangement is the one-mesh arrangement of mesh
            int[] triangleOf;                   // per triangle id of mesh: its index in that arrangement
            bool begun;
            /// <summary> the one-mesh arrangement was computed (the mesh is closed modulo 2); Embedded and SelfIntersectingPairs are meaningful only then </summary>
            public bool Tested => begun && !Stopped;
            /// <summary> the arrangement of the mesh has no pair of triangles that meet beyond a common edge or vertex </summary>
            public bool Embedded;
            /// <summary> cancelled while the arrangement was computed </summary>
            public bool Stopped;
            public int SelfIntersectingPairs;
            /// <summary> triangles of components of a mesh that is not embedded that disagree with their component's orientation </summary>
            public int Inconsistent;
            /// <summary> components of an embedded mesh that cannot be oriented consistently (a Moebius-like strip whose rim lies on edges with four triangles; not constructed in a test) </summary>
            public int Unorientable;
            /// <summary> components of a mesh that is not embedded, oriented consistently as given, that enclose a negative volume (an inside-out solid or the wall of a cavity: not decided there) </summary>
            public int NegativeVolume;

            public NestingContext(ExactMeshBoolean owner, DMesh3 mesh)
            {
                this.owner = owner;
                this.mesh = mesh;
            }

            // the one-mesh arrangement (not triangulated: nothing is split where the mesh is embedded, and where it is not, the
            // mesh is refused or keeps its orientation), once
            public void Begin()
            {
                if (begun)
                    return;
                begun = true;
                one = new ExactMeshBoolean(new List<DMesh3> { mesh }, Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    Seed = owner.Seed, DisableFilters = owner.DisableFilters, CandidateBatchSize = owner.CandidateBatchSize,
                    FixedWidthPoints = owner.FixedWidthPoints, LocalTriangulationFilters = owner.LocalTriangulationFilters,
                    ArrangementHashSalt = owner.ArrangementHashSalt, ArrangementSingleShard = owner.ArrangementSingleShard,
                    ArrangementPreDecideCoplanar = owner.ArrangementPreDecideCoplanar,
                    ArrangementLinearCoplanarPairs = owner.ArrangementLinearCoplanarPairs, ArrangementLinearProxyCostRatio = owner.ArrangementLinearProxyCostRatio,
                    ArrangementParallelProxySelfJoin = owner.ArrangementParallelProxySelfJoin, Cancellation = owner.Cancellation };
                ExactMeshArrangement a = one.new_arrangement(one.Meshes);
                a.TriangulateMeshes = new[] { false };
                a.Compute();
                if (a.Stopped == ExactMeshArrangement.StopReason.Cancelled) {
                    Stopped = true;
                    return;
                }
                one.arr = a;
                SelfIntersectingPairs = a.SelfIntersectingPairs;
                Embedded = a.SelfIntersectingPairs == 0;
                if (Embedded) {
                    triangleOf = new int[mesh.MaxTriangleID];
                    for (int t = 0; t < triangleOf.Length; ++t)
                        triangleOf[t] = -1;
                    foreach (int ti in a.MeshTriangles[0])
                        triangleOf[a.Triangles[ti].Tid] = ti;
                }
            }

            // whether the component, oriented as propagated (flipT: the triangles that are flipped relative to the component's
            // first triangle, which is not), is flipped as a whole so that the fronts face the even side: the parity of the
            // crossings in front of one triangle t as given is P; its front as propagated is that side if t is not flipped,
            // the other side (parity P + 1) if it is; it has to face an even side
            public bool Invert(List<int> component, bool[] flipT)
            {
                foreach (int t in component) {
                    int ti = triangleOf[t];
                    if (one.arr.Triangles[ti].Degenerate)       // (no area: no side; the next one)
                        continue;
                    bool odd = (one.front_of_triangle(0, ti) & 1) != 0;
                    return odd != flipT[t];
                }
                return false;
            }
        }

        // The winding number of mesh m just in front of its input triangle ti (on the side its normal points to): the signed
        // crossings of a segment from the triangle's centroid to a far point on that side with the mesh's other triangles
        // (front_crossings, exact; a ray through an edge or vertex is replaced). Not for a degenerate triangle
        [MethodImpl(JitHints.Optimize)]
        int front_of_triangle(int m, int ti)
        {
            ExactMeshArrangement.InputTriangle u = arr.Triangles[ti];
            Index3i c = u.Corners;
            var ot = new ExactMeshArrangement.OutputTriangle() { Mesh = m, Source = ti, A = c.a, B = c.b, C = c.c };
            return front_of_triangle(m, ti, centroid_point(ot, true));
        }

        // the same at another point p in the interior of the triangle
        int front_of_triangle(int m, int ti, ExactPoint3 p)
        {
            ExactMeshArrangement.InputTriangle u = arr.Triangles[ti];
            var center = new Center(p);
            center.Input = arr.ToInputVector(p);
            var rng = new FarRng(unchecked(Seed + 1000003 * u.Tid + 7919 * m + 1));
            int far;
            return front_crossings(-1, m, arr.Trees[m], rng, null, center, true, null, out far, 0, ti);
        }

        // InsideOutCells: per component of each closed input, the winding number of the input in front of one of its triangles
        // with an area; the component is inside-out where that is negative, odd or even (see InsideOutCells; a solid stored twice
        // inside out has -2 there, #4035). Before the box trees of the arrangement are released.
        // The triangle is chosen by its geometry (#1464): the one with the smallest corner by ComparePoints, of those the one
        // whose next corners are smallest. In front of the triangles of a component that intersects itself the winding number
        // need not be the same, and the first triangle by id, as before, made the count, and with it the status of
        // SolidBooleanPipeline, depend on the order of the input's triangles
        [MethodImpl(JitHints.Optimize)]
        int count_inside_out(PreparedInput[] prepared)
        {
            int count = 0;
            InsideOutCellsOfInput = new int[prepared.Length];
            bool[] seen = null;
            for (int m = 0; m < prepared.Length; ++m) {
                PreparedInput p = prepared[m];
                if (p.ComponentStart == null)
                    continue;
                var triangleOf = new int[p.Input.MaxTriangleID];
                foreach (int ti in arr.MeshTriangles[m])
                    triangleOf[arr.Triangles[ti].Tid] = ti;
                if (seen == null)
                    seen = new bool[arr.PointCount];
                // (#3775) the triangles of cancelled groups that share one ray, and the winding number that ray found
                int[] patch = p.ComponentStart.Length - 1 >= CancelledPatchMinComponents && NoCancelledPatches == false ? cancelled_patches(m) : null;
                Dictionary<int, int> patchChi = patch == null ? null : new Dictionary<int, int>();
                for (int c = 0; c + 1 < p.ComponentStart.Length; ++c) {
                    if (Cancellation.IsCancellationRequested)
                        return count;
                    int chosen = inside_out_triangle(p, c, triangleOf, seen, true);
                    if (chosen < 0)
                        chosen = inside_out_triangle(p, c, triangleOf, seen, false);
                    if (chosen < 0)
                        continue;
                    int chi;
                    int shared = patch == null ? -1 : patch[chosen];
                    if (shared < 0 || patchChi.TryGetValue(shared, out chi) == false) {
                        try {
                            CountRayObserverForTests?.Invoke(chosen);
                            chi = front_of_triangle(m, chosen);
                        } catch (InvalidOperationException) {
                            // (no ray found in 200 attempts: the report must not fail the boolean, but it must not hide the component
                            // either; InsideOutUndecided)
                            InsideOutUndecided++;
                            continue;
                        }
                        if (shared >= 0)
                            patchChi[shared] = chi;
                    }
                    if (chi < 0) {
                        count++;
                        InsideOutCellsOfInput[m]++;
                    }
                }
            }
            return count;
        }

        // below this number of components each casts its own ray: finding the groups costs more than it saves
        internal const int CancelledPatchMinComponents = 32;
        // for tests: count_inside_out casts a ray for every component, as before #3775
        internal bool NoCancelledPatches;

        // Per triangle of arr: the patch of mesh m it lies in, or -1; null if the mesh has none (#3775). A group is the
        // triangles of the mesh with the same three corners; it is cancelled where their signed weights add up to 0, so that
        // it adds nothing to any winding number off its own triangle. R, the other triangles with an area, is then closed and
        // has the winding numbers of the mesh. A cancelled group is free if every triangle of R is proven to have no point of it
        // (its box, or a separating axis: TriangleSeparatingAxes). Free groups with a common corner are one patch: the way from
        // centroid to corner to centroid stays on their two triangles,
        // away from R, so the winding number is the same all along it and one ray answers for every triangle of the patch
        // (front_crossings skips every triangle whose plane holds the ray's start, so the group itself is not counted)
        [MethodImpl(JitHints.Optimize)]
        int[] cancelled_patches(int m)
        {
            List<int> tris = arr.MeshTriangles[m];
            var group = new Dictionary<Index3i, int>(tris.Count);
            var keys = new List<Index3i>();
            var net = new List<long>();
            var groupOf = new int[tris.Count];
            for (int k = 0; k < tris.Count; ++k) {
                ExactMeshArrangement.InputTriangle u = arr.Triangles[tris[k]];
                groupOf[k] = -1;
                if (u.Degenerate)
                    continue;
                Index3i c = u.Corners;
                int a = arr.Canonical(c.a), b = arr.Canonical(c.b), d = arr.Canonical(c.c), sign = 1, t;
                if (a > b) { t = a; a = b; b = t; sign = -sign; }
                if (b > d) { t = b; b = d; d = t; sign = -sign; }
                if (a > b) { t = a; a = b; b = t; sign = -sign; }
                var key = new Index3i(a, b, d);
                if (group.TryGetValue(key, out int g) == false) {
                    group.Add(key, g = net.Count);
                    keys.Add(key);
                    net.Add(0);
                }
                net[g] += sign * arr.WeightOf(tris[k]);
                groupOf[k] = g;
            }
            var free = new bool[net.Count];
            bool any = false;
            for (int g = 0; g < free.Length; ++g)
                any |= free[g] = net[g] == 0;
            if (any == false)
                return null;
            // a triangle of R takes freedom from every group that it is not proven apart from (the box first, then a separating axis)
            // (a tree of the cancelled triangles alone: in that of the mesh each triangle of R would also meet its box neighbours in R,
            // quadratic for long triangles on tilted faces)
            var hits = new List<int>();
            var cancelled = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            for (int k = 0; k < tris.Count; ++k) {
                if (groupOf[k] >= 0 && net[groupOf[k]] == 0) {
                    cancelled.Add(k);
                    boxes.Add(arr.InputBox(tris[k]));
                }
            }
            double[] axes = new double[TriangleSeparatingAxes.Stride], axesOfHit = new double[TriangleSeparatingAxes.Stride];
            var tree = new TriangleBoxTree(boxes);
            for (int k = 0; k < tris.Count; ++k) {
                if (groupOf[k] < 0 || net[groupOf[k]] == 0)
                    continue;
                hits.Clear();
                tree.Query(arr.InputBox(tris[k]), hits);
                ExactMeshArrangement.InputTriangle r = arr.Triangles[tris[k]];
                TriangleSeparatingAxes.Compute(r.V0, r.V1, r.V2, axes, 0);
                foreach (int i in hits) {
                    int h = cancelled[i], g = groupOf[h];
                    if (free[g] == false)
                        continue;
                    ExactMeshArrangement.InputTriangle u = arr.Triangles[tris[h]];
                    if (TriangleSeparatingAxes.Apart(axes, 0, u.V0, u.V1, u.V2))
                        continue;
                    TriangleSeparatingAxes.Compute(u.V0, u.V1, u.V2, axesOfHit, 0);
                    free[g] = TriangleSeparatingAxes.Apart(axesOfHit, 0, r.V0, r.V1, r.V2);
                }
            }
            // union of the free groups over their corners
            var parent = new int[net.Count];
            for (int g = 0; g < parent.Length; ++g)
                parent[g] = g;
            var atPoint = new Dictionary<int, int>();
            for (int g = 0; g < keys.Count; ++g) {
                if (free[g] == false)
                    continue;
                for (int j = 0; j < 3; ++j) {
                    if (atPoint.TryGetValue(keys[g][j], out int other))
                        parent[find_patch(parent, g)] = find_patch(parent, other);
                    else
                        atPoint.Add(keys[g][j], g);
                }
            }
            var patch = new int[arr.Triangles.Count];
            for (int i = 0; i < patch.Length; ++i)
                patch[i] = -1;
            for (int k = 0; k < tris.Count; ++k)
                if (groupOf[k] >= 0 && free[groupOf[k]])
                    patch[tris[k]] = find_patch(parent, groupOf[k]);
            return patch;
        }

        static int find_patch(int[] parent, int g)
        {
            while (parent[g] != g)
                g = parent[g] = parent[parent[g]];
            return g;
        }

        // A height below a tenth of the longest edge: a triangle without area that closes a T-junction gets a width by rounding where the solid is turned, a thousandth of its length and more where its
        // coordinates come from a file, and its front can then be on either side, so it says nothing about the solid. A wide bound costs nothing: where all are thin, all are asked. In doubles: this
        // only chooses the triangle that is asked, the answer is exact. The smallest corner comes first, so that the order of the corners doesn't matter
        const double ThinTriangleHeight = 0.1;
        bool thin_triangle(int ti)
        {
            Index3i c = arr.Triangles[ti].Corners;
            int first = arr.ComparePoints(c.b, c.a) < 0 ? (arr.ComparePoints(c.c, c.b) < 0 ? 2 : 1) : (arr.ComparePoints(c.c, c.a) < 0 ? 2 : 0);
            Vector3d o = arr.PointToVector(c[first]), u = arr.PointToVector(c[(first + 1) % 3]) - o, v = arr.PointToVector(c[(first + 2) % 3]) - o;
            double bound = u.Cross(v).Length / ThinTriangleHeight;
            return bound < u.LengthSquared || bound < v.LengthSquared || bound < (u - v).LengthSquared;
        }

        // the triangle of component c of a prepared input that count_inside_out reads (an index into arr.Triangles), or -1 if
        // every triangle of the component is degenerate (wide: or thin): first the smallest corner of its triangles with an area (each point
        // compared once: seen), then, of the triangles at that point, the one whose corners after it, in their order, are smallest
        [MethodImpl(JitHints.Optimize)]
        int inside_out_triangle(PreparedInput p, int c, int[] triangleOf, bool[] seen, bool wide)
        {
            int least = -1;
            for (int k = p.ComponentStart[c]; k < p.ComponentStart[c + 1]; ++k) {
                ExactMeshArrangement.InputTriangle u = arr.Triangles[triangleOf[p.ComponentTriangles[k]]];
                if (u.Degenerate)
                    continue;
                for (int j = 0; j < 3; ++j) {
                    int q = arr.Canonical(u.Corners[j]);
                    if (seen[q])
                        continue;
                    if (least < 0 || arr.ComparePoints(q, least) < 0) {
                        // (only asked here: few triangles have a corner smaller than all before)
                        if (wide && thin_triangle(triangleOf[p.ComponentTriangles[k]]))
                            break;
                        least = q;
                    }
                    seen[q] = true;
                }
            }
            int chosen = -1, second = -1, third = -1;
            for (int k = p.ComponentStart[c]; k < p.ComponentStart[c + 1]; ++k) {
                int ti = triangleOf[p.ComponentTriangles[k]];
                ExactMeshArrangement.InputTriangle u = arr.Triangles[ti];
                if (u.Degenerate)
                    continue;
                int a = arr.Canonical(u.Corners[0]), b = arr.Canonical(u.Corners[1]), d = arr.Canonical(u.Corners[2]);
                // (the marks of this component are cleared for the next one)
                seen[a] = seen[b] = seen[d] = false;
                int s, t;
                if (a == least) { s = b; t = d; }
                else if (b == least) { s = d; t = a; }
                else if (d == least) { s = a; t = b; }
                else continue;
                if (wide && thin_triangle(ti))
                    continue;
                int cmp = chosen < 0 ? -1 : arr.ComparePoints(s, second);
                if (cmp == 0)
                    cmp = arr.ComparePoints(t, third);
                if (cmp < 0) {
                    chosen = ti;
                    second = s;
                    third = t;
                }
            }
            return chosen;
        }

        // the inputs with one side of the parts that they store with both sides (ReadOneSide); the same list if there are none
        List<DMesh3> read_one_side(List<DMesh3> inputs, bool[] sheet)
        {
            List<DMesh3> read = null;
            List<gs.SolidBooleanDoubledInput> doubled = null;
            for (int m = 0; m < inputs.Count; ++m) {
                if (sheet != null && sheet[m])
                    continue;
                gs.DoubledPartsReading reading = m == 0 && FirstReading != null && FirstReading.Given == inputs[0] ? FirstReading : new gs.DoubledPartsReading(inputs[m], true, m);
                if (reading.Doubled == null)
                    continue;
                (doubled ?? (doubled = new List<gs.SolidBooleanDoubledInput>())).Add(reading.Doubled);
                if (reading.Mesh != inputs[m])
                    (read ?? (read = new List<DMesh3>(inputs)))[m] = reading.Mesh;
            }
            DoubledInputs = doubled;
            return read ?? inputs;
        }

        // prepare_input of every mesh (the first one from PreparedFirst where given); the meshes are independent and only
        // read, so they are prepared in parallel, each result into its own slot
        [MethodImpl(JitHints.Optimize)]
        internal PreparedInput[] prepare_inputs(List<DMesh3> inputs, bool[] sheet = null)
        {
            var prepared = new PreparedInput[inputs.Count];
            PreparedInput first = PreparedFirst;
            Action<int> observer = PrepareObserverForTests;
            gParallel.ForRange(inputs.Count, (m) => {
                if (observer is not null)
                    observer(m);
                // (a sheet is used as given, never oriented by nesting)
                if (sheet != null && sheet[m]) {
                    prepared[m] = prepare_sheet(inputs[m]);
                    return;
                }
                // (a shared first mesh prepared without components is prepared again when the count is asked for)
                // (ByNesting prepares each input in nest_input: here only the finiteness check)
                if (Orientation == OrientationModes.ByNesting) {
                    prepared[m] = new PreparedInput() { Source = inputs[m], Input = inputs[m], Finite = all_finite(inputs[m]) };
                    return;
                }
                // (never reoriented: the weights belong to the triangles as given)
                if (m == 0 && TriangleWeights != null) {
                    prepared[m] = new PreparedInput() { Source = inputs[m], Input = inputs[m], Finite = all_finite(inputs[m]) };
                    if (prepared[m].Finite)
                        prepared[m].Closed = IsWindingClosed(inputs[m], TriangleWeights);
                    return;
                }
                bool shared = m == 0 && first != null && first.Source == inputs[0] && (CountInsideOutCells == false || first.Closed == false || first.ComponentStart != null);
                prepared[m] = shared ? first : prepare_input(inputs[m], null, CountInsideOutCells);
            });
            return prepared;
        }

        // tests: called with the index of each input as its preparation starts (on the thread that prepares it)
        internal Action<int> PrepareObserverForTests;

        // for IntersectEach / DifferenceEach: the prepared first mesh, used by Compute when the first input is its Source
        internal PreparedInput PreparedFirst;
        // IntersectEach / DifferenceEach: the reading of the first mesh (read_one_side), once for all
        internal gs.DoubledPartsReading FirstReading;

        static bool finite(double x)
        {
            return double.IsNaN(x) == false && double.IsInfinity(x) == false;
        }

        [MethodImpl(JitHints.Optimize)]
        bool fail(BooleanStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }

        // the roles of the inputs of this Compute (null: no sheet)
        bool[] sheetRole;
        string SheetError;

        bool refuse_sheet(SheetRefusal reason, string text)
        {
            SheetReason = reason;
            SheetError = text;
            Result = null;
            return fail(BooleanStatus.SheetRefused, text);
        }

        // the text of Status OpenInput: the open inputs by index, and the ways to state what an open input is
        // #1587: the Error of Status OpenInput where an open mesh's generalized winding number is undecided (antipodalUnresolved)
        string unresolved_error()
        {
            const string text = "ExactMeshBoolean: the generalized winding number of an open input is undecided at {0} evaluations (Counts[\"antipodal_unresolved\"]): the piece's centroid lies within the rounding error of a boundary edge of the open mesh, or no ray gave a value whose error bound decides the threshold 1/2. Such a piece is not classified as outside; close the open mesh, or keep the other meshes away from its boundary edges";
            return string.Format(System.Globalization.CultureInfo.InvariantCulture, text, new object[] { antipodalUnresolved });
        }

        string open_input_error()
        {
            var open = new List<string>();
            for (int m = 0; m < ExactWinding.Length; ++m)
                if (ExactWinding[m] == false && (sheetRole == null || sheetRole[m] == false))
                    open.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0}", new object[] { input_number(m) }));
            return (open.Count == 1 ? "input mesh " : "input meshes ") + string.Join(", ", open) + (open.Count == 1 ? " is" : " are") +
                " not closed (every edge used equally often in both directions). An open cutting surface used as the tool of a Difference: give it the role Sheet (Roles). " +
                "A mesh that is meant as a solid: repair it, or set AllowOpenMeshes for the generalized winding number rule (the solid is where it is above 1/2; see OpenInputsWithoutEffect)";
        }

        // some input is open and classified by generalized winding numbers (not a solid, not a sheet)
        bool any_generalized()
        {
            for (int m = 0; m < ExactWinding.Length; ++m)
                if (ExactWinding[m] == false && (sheetRole == null || sheetRole[m] == false))
                    return true;
            return false;
        }

        // Compute stopped by Cancellation: no result
        bool cancelled()
        {
            Result = null;
            ResultProvenance = null;
            Sources = null;
            TracedSurfaceCarried = TracedSurfaceReplayed = 0;
            TracedSurfaceCarriedPerMesh = null;
            safeSurfaceEdges = null;
            AntipodalEarlyExits = 0;
            OpenRegionCulled = 0;
            OpenRegionCullEvaluations = 0;
            R1FallbackTriggered = false;
            antipodalPrepared = false;
            r1CulledBy = null;
            return fail(BooleanStatus.Cancelled, "cancelled");
        }


        /// <summary>
        /// The boundary of the solid of a mesh (where its winding number is positive): self-intersections,
        /// nested shells and duplicated faces are resolved exactly, the result with SafeRounding (the default). A repair of one
        /// mesh: an open mesh is taken (AllowOpenMeshes is set here; its solid is where the generalized winding number is above 1/2,
        /// and the result is then generally open). Returns null if Compute() fails.
        /// The result is not guaranteed to be clean: where the rounding to doubles cannot remove a defect within its bound, it
        /// stays, and this method does not say so. To know, use Resolve(mesh, out run) and read
        /// run.RoundingClean, or use an instance with StrictRounding.
        /// </summary>
        public static DMesh3 Resolve(DMesh3 mesh)
        {
            return Resolve(mesh, true);
        }

        /// <summary>
        /// as Resolve(mesh), and hands out the run that made the result: run.RoundingClean says whether the rounding to doubles
        /// left self-intersections or degenerate triangles (false: run.Rounding.NotCleanReason names them), and where null is
        /// returned run.Error says why. RoundingClean does not ask whether the result is closed or has any triangle (an open
        /// mesh gives an open result, a box turned inside out an empty one): MeshRobustRepair.NotCleanReason(result) checks that
        /// </summary>
        public static DMesh3 Resolve(DMesh3 mesh, out ExactMeshBoolean run)
        {
            run = resolve_operation(mesh, true);
            return run.Compute() ? run.Result : null;
        }

        // (a repair of one mesh: an inconsistently oriented one is oriented by area, as before #1210)
        static ExactMeshBoolean resolve_operation(DMesh3 mesh, bool safeRounding)
        {
            return new ExactMeshBoolean(mesh, DMesh3.WithoutNormals(), Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false, SafeRounding = safeRounding, Orientation = OrientationModes.AreaMajority, AllowOpenMeshes = true };
        }

        /// <summary> as Resolve(mesh), with SafeRounding of the result if safeRounding </summary>
        [MethodImpl(JitHints.Optimize)]
        public static DMesh3 Resolve(DMesh3 mesh, bool safeRounding)
        {
            ExactMeshBoolean op = resolve_operation(mesh, safeRounding);
            return op.Compute() ? op.Result : null;
        }


        /// <summary>
        /// Every edge is used equally often in both directions (by vertex position, so unwelded copies of a
        /// vertex count as the same). Then the winding number is an integer, the same along every ray.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public static bool IsWindingClosed(DMesh3 mesh)
        {
            int[] pos = null;
            return windingClosed(mesh, ref pos);
        }

        /// <summary> IsWindingClosed where triangle t counts weights[t] times (null: once) </summary>
        internal static bool IsWindingClosed(DMesh3 mesh, int[] weights)
        {
            return weights == null ? IsWindingClosed(mesh) : EdgeTable.Build(mesh, weld_vertices(mesh), weights).Balanced;
        }

        // IsWindingClosed; pos: the vertices welded by position (weld_vertices), computed here if null (for a mesh with
        // the same vertex ids it can be handed on, eg to the copy with flipped triangles)
        [MethodImpl(JitHints.Optimize)]
        static bool windingClosed(DMesh3 mesh, ref int[] pos)
        {
            // fast path: every edge of the mesh has two triangles that run through it in opposite directions
            // (then the edges are also balanced by position, merging vertices keeps the sums)
            bool byIds = true;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) { byIds = false; break; }
                Index2i ev = mesh.GetEdgeV(eid);
                if (runs(mesh.GetTriangle(et.a), ev.a, ev.b) == runs(mesh.GetTriangle(et.b), ev.a, ev.b)) { byIds = false; break; }
            }
            if (byIds)
                return true;
            if (pos == null)
                pos = weld_vertices(mesh);
            return EdgeTable.Build(mesh, pos).Balanced;
        }

        // the vertices welded by exact position (-0 as 0; a NaN coordinate is equal to nothing), numbered in the order of
        // VertexIndices by their first vertex: open addressing over the coordinate bits
        [MethodImpl(JitHints.Optimize)]
        static int[] weld_vertices(DMesh3 mesh)
        {
            int maxV = mesh.MaxVertexID;
            var pos = new int[maxV];
            var xs = new double[maxV]; var ys = new double[maxV]; var zs = new double[maxV];
            int cap = 16;
            while (cap < 2 * mesh.VertexCount)
                cap <<= 1;
            int mask = cap - 1;
            var table = new int[cap];       // vertex id + 1; 0: empty
            int next = 0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                double x = v.x == 0 ? 0 : v.x, y = v.y == 0 ? 0 : v.y, z = v.z == 0 ? 0 : v.z;
                xs[vid] = x; ys[vid] = y; zs[vid] = z;
                ulong h = mix(BitConverter.DoubleToInt64Bits(x));
                h = mix(h ^ (ulong)BitConverter.DoubleToInt64Bits(y));
                h = mix(h ^ (ulong)BitConverter.DoubleToInt64Bits(z));
                int j = (int)(h & (ulong)mask);
                while (true) {
                    int e = table[j];
                    if (e == 0) {
                        table[j] = vid + 1;
                        pos[vid] = next++;
                        break;
                    }
                    int o = e - 1;
                    if (xs[o] == x && ys[o] == y && zs[o] == z) {
                        pos[vid] = pos[o];
                        break;
                    }
                    j = (j + 1) & mask;
                }
            }
            return pos;
        }

        static ulong mix(long x) { return mix((ulong)x); }
        static ulong mix(ulong x)
        {
            x += 0x9E3779B97F4A7C15UL;
            x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9UL;
            x = (x ^ (x >> 27)) * 0x94D049BB133111EBUL;
            return x ^ (x >> 31);
        }
    }
}
