// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // The parts, through holes and hollow spaces of the tets against those of the input's solid, also where faces of the input cross (#2964). There the shells of the input say nothing about its solid:
    // two crossing bodies are one part, and a bar through a ring closes no hole. The solid comes from an exact boolean
    public sealed partial class TetMeshFidelity
    {
        /// <summary> how many pieces a solid has, how many holes go through them, and how many hollow spaces they enclose </summary>
        public struct ShapeCounts
        {
            public int Parts, ThroughHoles, Hollows;
            public override string ToString() { return Parts + " parts, " + ThroughHoles + " through holes, " + Hollows + " hollow spaces"; }
        }
        /// <summary>
        /// do the tets have the parts, through holes and hollow spaces of the input's solid (where the winding number is not 0). The same as Topology for an input of one shell whose faces do not cross; where they do, for several shells, or where
        /// Topology is NotComparable for another reason, both are counted on the solid that an exact boolean gives (InputShape, ResultShape). NotComparable: not checked, or it could not be (ShapeNote says why).
        /// Not counted: pieces and hollow spaces smaller than 1 % of the input's diagonal, pieces thinner than 0.01 % of it, hollow spaces thinner than 0.2 %. Parts that touch (closer than 0.01 %) may be joined,
        /// but none of them, and no body of the input, may be missing: more than half of each is in the tets or within 0.2 % of the diagonal of them (asked at 64 places of each)
        /// </summary>
        public TopologyResult SolidTopology { get; private set; }
        /// <summary> the counts behind SolidTopology for the solid of the input and for the tets; null if nothing was counted (one shell whose faces do not cross, or it could not be checked) </summary>
        public ShapeCounts? InputShape { get; private set; }
        public ShapeCounts? ResultShape { get; private set; }
        /// <summary> why SolidTopology is NotComparable, or what differs; null for Same </summary>
        public string ShapeNote { get; private set; }

        /// <summary>
        /// the largest distance between the surfaces themselves, not only at their vertices as SurfaceDistance: an upper bound, at most 0.05 % of the input's diagonal too large. For a closed input both ways, between
        /// the boundary of the tets and the surface of its solid; for an open one from the input to the tets only, as the tets also close its openings. Faces inside the input do not count, nor do those in
        /// slits narrower than 0.01 % of the diagonal (judged at up to 15 points of a triangle, which is cut up to a 16th of its size where only a part of it counts); a single sheet inside an open input can count.
        /// NaN until MeasureWholeDistance ran (MeshTetrahedralization.MeasureDistance)
        /// </summary>
        public double WholeSurfaceDistance { get; private set; } = double.NaN;
        const double WholeDistanceGap = 1e-4; internal const int WholeDistanceSubdivisions = 2000000, ExposedCuts = 4; const double PointsApart = 3e-3, NearDistance = 5e-4;

        /// <summary> sets WholeSurfaceDistance </summary>
        /// <param name="result"> the tets </param>
        /// <param name="input"> the mesh they were made from </param>
        /// <param name="hollowsFilled"> hollow spaces of the input are meant to be filled: their surface does not count </param>
        public void MeasureWholeDistance(TetMesh3 result, DMesh3 input, bool hollowsFilled = false) { MeasureWholeDistance(result, input, hollowsFilled, new TetInputStructures(), null); }
        // false: cancelled. limit (of the diagonal; 0: none): only whether the distance is above it matters. Which faces count is then asked only where the answer depends on it, so a value up to the limit may count
        // faces inside the input or in slits (it is an upper bound all the same), and one above it is the same as without limit, within its tolerance
        internal bool MeasureWholeDistance(TetMesh3 result, DMesh3 input, bool hollowsFilled, TetInputStructures shared, Func<bool> cancel, double limit = 0)
        {
            if (result == null) throw new ArgumentNullException(nameof(result));
            if (input == null) throw new ArgumentNullException(nameof(input));
            WholeSurfaceDistance = double.NaN; DMesh3 boundary = result.ToSurfaceMesh();
            if (input.TriangleCount == 0 || boundary.TriangleCount == 0) return true;
            // one body whose faces do not cross is its own solid. No solid of a closed input (the boolean failed): the input as given, whose inner faces can only make the distance larger
            DMesh3 surface = input; var parts = new MeshConnectedComponents(input); parts.FindConnectedT(); bool closed = input.IsClosed();
            if (parts.Count > 1 || !closed || crosses(input)) {
                if (!shared.Solid(input, cancel, out DMesh3 solid, out _)) return false;
                if (solid != null) { surface = solid; closed = true; }
            }
            if (hollowsFilled && closed) surface = without_hollows(surface);
            double size = input.GetBounds().DiagonalLength, known = 0, allowed = limit * size;
            DMeshAABBTree3 tets = new DMeshAABBTree3(boundary, autoBuild: true), own = ReferenceEquals(surface, input) ? shared.Tree(input) : new DMeshAABBTree3(surface, autoBuild: true);
            MeshHausdorffDistance measure(DMesh3 from, DMesh3 to, DMeshAABBTree3 tree)
            {
                var d = new MeshHausdorffDistance(from, to) { SpatialB = tree, Symmetric = false, Tolerance = WholeDistanceGap * size, PatchBound = true, MaxSubdivisions = WholeDistanceSubdivisions };
                if (cancel != null) d.CancelF = cancel;
                return d.Compute() || cancel == null || !cancel() ? d : null;
            }
            MeshHausdorffDistance way;
            if (closed) { if ((way = measure(boundary, surface, own)) == null) return false; known = way.UpperBound; }
            if ((way = measure(surface, boundary, tets)) == null) return false;
            // the pieces are asked one by one only where the farthest point does not count, and makes a difference to the distance at the vertices
            if (way.UpperBound <= Math.Max(allowed, SurfaceDistance + NearDistance * size)) known = Math.Max(known, way.UpperBound);
            else if (way.UpperBound > known) {
                bool parity = surface.IsClosed(); double gap = ThinPart * size;
                if (counts(way.WorstPoint, surface, parity, own, gap)) known = way.UpperBound;
                else {
                    known = Math.Max(known, allowed);
                    DMesh3 far = exposed_farther_than(ref known, surface, parity, own, tets, gap, PointsApart * size, cancel);
                    if (far == null || far.TriangleCount > 0 && (way = measure(far, boundary, tets)) == null) return false;
                    if (far.TriangleCount > 0) known = Math.Max(known, way.UpperBound);
                }
            }
            WholeSurfaceDistance = known; return true;
        }
        // a ball of the diameter gap that touches the surface at q's foot, radius away, fits outside the solid (the parity is the faster test, but only a closed surface has one)
        static bool fits(Vector3d q, bool closed, DMeshAABBTree3 own, double radius) { return (own.FindNearestTriangle(q, out double d2) == DMesh3.InvalidID || d2 >= 0.81 * radius * radius) && !(closed ? own.IsInside(q) : Math.Abs(own.FastWindingNumber(q)) >= 0.5); }
        // the point of the surface at p, or right beside it, lies neither inside the solid nor in a slit narrower than gap
        static bool counts(Vector3d p, DMesh3 surface, bool closed, DMeshAABBTree3 own, double gap)
        {
            int t = own.FindNearestTriangle(p, out _); if (t == DMesh3.InvalidID) return false;
            Vector3d a = Vector3d.Zero, b = a, c = a; surface.GetTriVertices(t, ref a, ref b, ref c); Vector3d n = (b - a).Cross(c - a), m = (a + b + c) / 3 - p; double l = n.Length, k = m.Length; if (!(l > 0)) return false;
            n *= 0.5 * gap / l; if (k > gap) m *= gap / k;
            return fits(p + m + n, closed, own, 0.5 * gap) || fits(p + m - n, closed, own, 0.5 * gap);
        }
        struct Piece { public Vector3d a, b, c, n; public double distance, most; public int order; }
        const int PiecesAtOnce = 256;
        // the pieces of the surface with a point farther than known from the tets, without those inside the solid or in slits narrower than gap: a piece (a triangle, cut into four up to ExposedCuts times where only a
        // part of it is exposed) is left out if no ball of the diameter gap fits outside the solid at any of its points asked (apart from each other), on either side. least: raised to the distance of the farthest one that counts. null: cancelled
        internal static DMesh3 exposed_farther_than(ref double least, DMesh3 surface, bool closed, DMeshAABBTree3 own, DMeshAABBTree3 tets, double gap, double apart, Func<bool> cancel)
        {
            double radius = 0.5 * gap, known = least; var result = DMesh3.WithoutNormals(); var pieces = new List<Piece>(surface.TriangleCount);
            double distance(Vector3d p) { return tets.FindNearestTriangle(p, out double d2) != DMesh3.InvalidID ? Math.Sqrt(d2) : double.PositiveInfinity; }
            // the pieces that may be farther than known, the farthest first: once a point that counts is found, only pieces that can be farther are asked
            List<Piece> measured(List<Piece> all)
            {
                Piece[] x = all.ToArray(); double limit = known;
                gParallel.ForEach(Interval1i.Range(x.Length), k => {
                    Vector3d m = (x[k].a + x[k].b + x[k].c) / 3; x[k].order = k; x[k].distance = distance(m);
                    x[k].most = x[k].distance + Math.Max(m.Distance(x[k].a), Math.Max(m.Distance(x[k].b), m.Distance(x[k].c)));
                });
                var some = new List<Piece>(); foreach (Piece y in x) if (y.most > limit) some.Add(y);
                some.Sort((y, z) => y.distance != z.distance ? z.distance.CompareTo(y.distance) : y.order.CompareTo(z.order)); return some;
            }
            // how many of the points asked count: 0 none (or the piece is not farther than limit), 1 some, 2 all; the first of them found is farther away
            int ask(Piece x, double limit, bool cut, out double farther)
            {
                farther = 0; if (x.most <= limit) return 0;
                // (a closer bound from the middles of its four quarters, each half as large, is cheaper than asking whether it counts)
                Vector3d m = (x.a + x.b + x.c) / 3; if (Math.Max(x.distance, Math.Max(distance(0.5 * (m + x.a)), Math.Max(distance(0.5 * (m + x.b)), distance(0.5 * (m + x.c))))) + 0.5 * (x.most - x.distance) <= limit) return 0;
                int N = (int)Math.Ceiling(Math.Min(4, Math.Max(1, (x.most - x.distance) / apart))), shown = 0, points = 0, all = (N + 1) * (N + 2) / 2 + 1;
                for (int i = 0; i < all && (shown == 0 || shown == points && cut); ++i) {
                    Vector3d p = m; if (i > 0) { int u = 0, v = i - 1; while (v > N - u) { v -= N - u + 1; ++u; } p = 0.1 * m + 0.9 * (u * x.a + v * x.b + (N - u - v) * x.c) / N; }
                    ++points; if (x.n != Vector3d.Zero && !fits(p + x.n, closed, own, radius) && !fits(p - x.n, closed, own, radius)) continue;
                    if (shown++ == 0) farther = i == 0 ? x.distance : distance(p);
                }
                return shown == 0 ? 0 : shown == points && points == all || !cut ? 2 : 1;
            }
            Vector3d v0 = Vector3d.Zero, v1 = v0, v2 = v0;
            foreach (int t in surface.TriangleIndices()) {
                surface.GetTriVertices(t, ref v0, ref v1, ref v2); Vector3d n = (v1 - v0).Cross(v2 - v0); double l = n.Length;
                pieces.Add(new Piece() { a = v0, b = v1, c = v2, n = l > 0 ? n * (radius / l) : Vector3d.Zero });
            }
            for (int cuts = ExposedCuts; pieces.Count > 0; --cuts) {
                pieces = measured(pieces); var next = new List<Piece>(); var counts = new int[PiecesAtOnce]; var farther = new double[PiecesAtOnce];
                // (a fixed number at once, with the limit known before them: the result does not depend on the number of threads)
                for (int from = 0; from < pieces.Count; from += PiecesAtOnce) {
                    if (cancel != null && cancel()) return null;
                    double limit = known; int count = Math.Min(PiecesAtOnce, pieces.Count - from), first = from; bool cut = cuts > 0; List<Piece> now = pieces;
                    gParallel.ForEach(Interval1i.Range(count), k => counts[k] = ask(now[first + k], limit, cut, out farther[k]));
                    for (int k = 0; k < count; ++k) {
                        Piece x = now[first + k]; known = Math.Max(known, farther[k]);
                        if (counts[k] == 2) result.AppendTriangle(result.AppendVertex(x.a), result.AppendVertex(x.b), result.AppendVertex(x.c));
                        if (counts[k] != 1) continue;
                        Vector3d ab = 0.5 * (x.a + x.b), bc = 0.5 * (x.b + x.c), ca = 0.5 * (x.c + x.a);
                        next.Add(new Piece() { a = ab, b = bc, c = ca, n = x.n }); next.Add(new Piece() { a = x.a, b = ab, c = ca, n = x.n });
                        next.Add(new Piece() { a = ab, b = x.b, c = bc, n = x.n }); next.Add(new Piece() { a = ca, b = bc, c = x.c, n = x.n });
                    }
                }
                pieces = next;
            }
            least = known; return result;
        }
        static DMesh3 without_hollows(DMesh3 m)
        {
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); var keep = new List<int>(); int n = 0;
            foreach (MeshConnectedComponents.Component c in parts) if (measure_shell(m, c.Indices).Volume >= 0) { keep.AddRange(c.Indices); ++n; }
            return n == parts.Count || n == 0 ? m : new DSubmesh3(m, keep).SubMesh;
        }

        internal const double SmallShell = 0.01, ThinPart = 1e-4, ThinHollow = 2e-3;

        /// <summary> sets SolidTopology, InputShape, ResultShape and ShapeNote, after Judge(result, input) </summary>
        /// <param name="result"> the tets, as given to Judge </param>
        /// <param name="input"> the mesh they were made from, as given to Judge </param>
        /// <param name="hollowsFilled"> hollow spaces of the input are meant to be filled: they are not compared </param>
        public void CompareSolid(TetMesh3 result, DMesh3 input, bool hollowsFilled = false) { CompareSolid(result, input, hollowsFilled, new TetInputStructures(), null); }
        // false: cancelled
        internal bool CompareSolid(TetMesh3 result, DMesh3 input, bool hollowsFilled, TetInputStructures shared, Func<bool> cancel)
        {
            if (result == null) throw new ArgumentNullException(nameof(result));
            if (input == null) throw new ArgumentNullException(nameof(input));
            SolidTopology = TopologyResult.NotComparable; InputShape = ResultShape = null; ShapeNote = null; InputShells = ResultShells = null;
            bool unknown(string why) { ShapeNote = why; return true; }
            DMesh3 boundary = result.ToSurfaceMesh();
            if (input.TriangleCount == 0 || boundary.TriangleCount == 0) return unknown("there is nothing to compare");
            // (Topology can be Same by chance where faces cross: the numbers of shells and holes are then those of no solid)
            // (nor does it tell several shells apart: a lost body beside a hollow space, or that space filled, can give the same sums)
            if (Topology != TopologyResult.NotComparable && one_shell(input) && !crosses(input)) { SolidTopology = Topology; if (Topology == TopologyResult.Different) ShapeNote = "other parts or through holes than the input"; return true; }
            if (boundary.TriangleCount != result.BoundaryTriangles.Count || !boundary.IsClosed()) return unknown("the boundary of the tets is not a manifold");
            if (cancel != null && cancel()) return false;
            if (!shared.Solid(input, cancel, out DMesh3 solid, out string why_not)) return false;
            if (solid == null) return unknown(why_not);
            double size = input.GetBounds().DiagonalLength;
            Shells want = count_shells(solid, size), got = count_shells(boundary, size);
            InputShape = want.Counted(); ResultShape = got.Counted(); InputShells = want; ResultShells = got;
            // where the solid touches itself, both readings are right: parts that touch are one or several
            int joinable = touching_parts(solid, ThinPart * size); bool touches = joinable > 0 || touches_itself(solid);
            // (the numbers alone do not say which part is missing: two that touch may be joined, and a third one lost looks the same)
            if (!missing_shell(input, solid, boundary, size, !hollowsFilled, cancel, out string missing)) return false;
            var differs = new List<string>();
            if (got.Parts < want.Parts - joinable || got.Parts > want.Parts + want.ThinParts) differs.Add(got.Parts + " parts instead of " + want.Parts);
            if (!hollowsFilled && (got.Hollows < want.Hollows || got.Hollows > want.Hollows + want.ThinHollows)) differs.Add(got.Hollows + " hollow spaces instead of " + want.Hollows);
            if (missing != null && differs.Count == 0) differs.Add(missing);
            bool holes = got.Holes == want.Holes || hollowsFilled && got.Holes == want.Holes - want.HollowHoles; string other = got.Holes + " through holes instead of " + want.Holes;
            if (!holes && !touches) differs.Add(other);
            if (missing != null) { SolidTopology = TopologyResult.Different; ShapeNote = string.Join(", ", differs); return true; }
            if (differs.Count > 0) {
                // faces that nearly coincide leave slits of no width between crossing bodies, and each is a hole of the exact solid (#2964, 112530: 43 holes, 27 to 31 if its surface moves by 0.01 %).
                // In the same way bodies that lie on each other are one part or several, and a hollow space that only such a slit opens is one or none
                Shells least = want, most = want; least.Parts -= joinable;
                // (a move by 0.01 % joins only bodies nearer to each other than twice that, and takes none that is not nearly as thin: more lost ones than that need no further solids, which cost most of the time)
                bool lost = got.Parts < least.Parts && got.Parts < count_shells(solid, size, NearlyThin).Parts - touching_parts(solid, 2.1 * ThinPart * size, true);
                if (!lost && !counts_if_moved(input, size, cancel, ref least, ref most)) return false;
                // (where the solid touches itself, contacts can open a hollow space of the input, whatever way the surface moves)
                int opened = touches ? Math.Max(0, count_shells(input, size).Hollows - want.Hollows) : 0;
                if (!lost && got.Holes >= least.Holes && got.Holes <= most.Holes && got.Parts >= least.Parts && got.Parts <= most.Parts + most.ThinParts
                    && (hollowsFilled || got.Hollows >= least.Hollows && got.Hollows <= most.Hollows + most.ThinHollows + opened))
                    return unknown(differs.Count == 1 && !holes && !touches ? "the input has " + range(least.Holes, most.Holes) + " through holes if its surface moves by 0.01 % of the diagonal, the tets have " + got.Holes
                        : "the input has " + range(least.Parts, most.Parts) + " parts, " + range(least.Holes, most.Holes) + " through holes and " + range(least.Hollows, most.Hollows)
                        + " hollow spaces if its surface moves by 0.01 % of the diagonal, the tets have " + ResultShape);
                SolidTopology = TopologyResult.Different; ShapeNote = string.Join(", ", differs); return true;
            }
            // (each further place where parts touch is a hole or none)
            if (!holes) return unknown("parts of the input touch each other or themselves, which can explain " + other);
            SolidTopology = TopologyResult.Same; return true;
        }

        static string range(int least, int most) { return least == most ? least.ToString() : least + " to " + most; }
        static bool one_shell(DMesh3 m) { var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); return parts.Count == 1; }

        // the least and the most parts, hollow spaces and through holes of the solid if every vertex of the input moves along its normal, outward or inward, by 0.001 or 0.01 % of the diagonal. false: cancelled
        internal static bool counts_if_moved(DMesh3 input, double size, Func<bool> cancel, ref Shells least, ref Shells most)
        {
            // (without gaps in the numbers: the moved copies have none, and their vertices are set by these numbers, #4549)
            DMesh3 closed = welded(input); if (!closed.IsCompact) closed = new DMesh3(closed, true);
            double[] ways = { 0.1 * ThinPart, -0.1 * ThinPart, ThinPart, -ThinPart }; Shells? of(double by, Func<bool> stop, out bool stopped)
            {
                var moved = new DMesh3(closed, true); Vector3d a = Vector3d.Zero, b = a, c = a;
                foreach (int v in closed.VertexIndices()) {
                    Vector3d n = Vector3d.Zero;
                    foreach (int t in closed.VtxTrianglesItr(v)) { closed.GetTriVertices(t, ref a, ref b, ref c); n += (b - a).Cross(c - a); }
                    double l = n.Length; if (l > 0) moved.SetVertex(v, closed.GetVertex(v) + by * size / l * n);
                }
                stopped = !SolidOf(moved, stop, out DMesh3 solid, out _); if (stopped || solid == null) return null;
                return count_shells(solid, size);
            }
            // the four solids have nothing to do with each other: on several cores side by side
            var beside = new List<SideWork<Shells?>>(); bool several = !gParallel.SerialOnThisThread && Environment.ProcessorCount > 1 && few_enough_beside(closed.TriangleCount);
            try {
                if (several) foreach (double by in ways) beside.Add(new SideWork<Shells?>(stop => of(by, stop, out _)));
                for (int i = 0; i < ways.Length; ++i) {
                    Shells? one; if (several) { if (!beside[i].Wait(cancel, out one)) return false; } else { one = of(ways[i], cancel, out bool stopped); if (stopped) return false; }
                    if (one == null) continue; Shells its = one.Value;
                    least.Parts = Math.Min(least.Parts, its.Parts); least.Hollows = Math.Min(least.Hollows, its.Hollows); least.Holes = Math.Min(least.Holes, its.Holes);
                    most.Parts = Math.Max(most.Parts, its.Parts); most.Hollows = Math.Max(most.Hollows, its.Hollows); most.Holes = Math.Max(most.Holes, its.Holes);
                    most.ThinParts = Math.Max(most.ThinParts, its.ThinParts); most.ThinHollows = Math.Max(most.ThinHollows, its.ThinHollows);
                }
                return true;
            }
            finally { foreach (var w in beside) w.Stop(); }
        }
        // four solids at once need about 2.5 times the memory of one: 2.3 GB instead of 0.9 GB for 400,000 triangles. Larger inputs than this take one after the other
        internal static bool few_enough_beside(int triangles) { return triangles <= 100000; }
        internal static DMesh3 welded(DMesh3 input)
        {
            if (input.IsClosed()) return input;
            var m = new DMesh3(input, true); new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply(); return new DMesh3(m, true);
        }

        // the solid of a closed input, each body with its front outside: where the winding number is above 0, and where it is below (bodies stored inside out). null and why: open, or the boolean failed
        internal static bool SolidOf(DMesh3 input, Func<bool> cancel, out DMesh3 solid, out string why)
        {
            solid = null; why = null; DMesh3 closed = welded(input);
            if (!closed.IsClosed()) { why = "the input is open"; return true; }
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(closed) > 0) {
                closed = MeshEnvelopeTetrahedralization.OrientClosedShells(closed, out _, out string refused);
                if (refused != null) { why = refused; return true; }
            }
            var op = new ExactMeshBoolean(closed, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority, AllowOpenMeshes = true, WindingPredicate = w => w[0] != 0 };
            if (!ComputeCancellable(op, cancel, out bool done)) return false;
            DMesh3 both = done ? op.Result : null;
            if (both == null) why = "the crossing faces of the input could not be resolved";
            else if (both.TriangleCount == 0) why = "the input encloses nothing";
            else if (!both.IsClosed()) why = "the solid of the input is not closed";
            else solid = both;
            return true;
        }

        // (what CompareSolid counted, with the thin ones that it leaves out; null: not counted)
        internal Shells? InputShells, ResultShells;
        internal struct Shells
        {
            public int Parts, Hollows, ThinParts, ThinHollows, Holes, HollowHoles;
            public ShapeCounts Counted() { return new ShapeCounts { Parts = Parts, ThroughHoles = Holes, Hollows = Hollows }; }
        }
        // outer and inner shells and the holes through them (1 - Euler number / 2). The solid of an exact boolean can have slivers of rounding, and a wrap closes narrow hollow spaces: these are counted apart
        // (margin > 1: thin already if that much thicker than the limit)
        internal static Shells count_shells(DMesh3 m, double diagonal, double margin = 1)
        {
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); var n = new Shells(); double unit = unit_for(diagonal); diagonal *= unit;
            foreach (MeshConnectedComponents.Component c in parts) {
                (double volume, double area, double size) = measure_shell(m, c.Indices, unit);
                bool thin = is_thin(volume, area, size, diagonal, margin);
                if (volume > 0) { if (thin) n.ThinParts++; else n.Parts++; } else if (volume < 0) { if (thin) n.ThinHollows++; else n.Hollows++; }
                if (thin || volume == 0) continue;
                int holes = 1 - euler_number(m, c.Indices) / 2; n.Holes += holes; if (volume < 0) n.HollowHoles += holes;
            }
            return n;
        }
        const int PlacesPerShell = 64; const double NearlyThin = 4;
        // a part of the solid or a body of the input that the tets do not have, or a hollow space that they fill; null: none. Bodies that touch or cross are one part of the solid, so each shell of the input is asked too. A body is
        // there if more than half of it is in the tets or nearer to them than ThinHollow (a wall as thin as the tolerance may move by its own thickness), a hollow space if more than half of it is outside of them or as near.
        // Asked at PlacesPerShell places: from points spread evenly over the shell, somewhere on the way through the material (or the space) to the next wall. Each counts as much as that way is long, but no more than the shell is thick, 6 * volume / area (else one place on the rim of a sheet, whose way is as long as the sheet, outvotes all those on its faces). Shells that are thin,
        // or would be if the surface moved by 0.01 %, are not asked. false: cancelled
        internal static bool missing_shell(DMesh3 input, DMesh3 solid, DMesh3 boundary, double diagonal, bool hollows, Func<bool> cancel, out string missing)
        {
            missing = null; double unit = unit_for(diagonal), near = ThinHollow * diagonal, lift = 1e-3 * ThinPart * diagonal; var asked = new List<(DMesh3 Mesh, int[] Triangles, bool Body)>(); int shells = 0;
            foreach (DMesh3 m in new[] { solid, welded(input) }) {
                var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); shells = Math.Max(shells, parts.Count);
                if (parts.Count > 1) foreach (MeshConnectedComponents.Component c in parts) {
                    (double volume, double area, double size) = measure_shell(m, c.Indices, unit); if (volume == 0 || is_thin(volume, area, size, unit * diagonal, NearlyThin)) continue;
                    // (a shell of the input can be inside out as a whole: what it encloses is a body if the solid is there)
                    if (volume > 0 || m != solid) asked.Add((m, c.Indices, true)); else if (hollows) asked.Add((m, c.Indices, false));
                }
            }
            if (asked.Count == 0 || shells < 2) return true;
            var walls = new DMeshAABBTree3(solid, autoBuild: true); var tets = new DMeshAABBTree3(boundary, autoBuild: true); var there = new bool[asked.Count];
            gParallel.ForEach(Interval1i.Range(asked.Count), k => {
                if (cancel != null && cancel()) return;
                (DMesh3 m, int[] triangles, bool body) = asked[k]; Vector3d a = Vector3d.Zero, b = a, c = a; double all = 0, area = 0, found = 0, sum = 0; int done = 0; 
                (double volume, double extent, _) = measure_shell(m, triangles, unit); bool given = m != solid, turned = !body || given && volume < 0; double longest = 6 * Math.Abs(volume) / extent / unit; DMesh3 shell = given ? new DSubmesh3(m, triangles).SubMesh : solid; DMeshAABBTree3 own = given ? new DMeshAABBTree3(shell, autoBuild: true) : walls;
                foreach (int t in triangles) { m.GetTriVertices(t, ref a, ref b, ref c); all += (unit * (b - a)).Cross(unit * (c - a)).Length; }
                foreach (int t in triangles) {
                    m.GetTriVertices(t, ref a, ref b, ref c); Vector3d n = (unit * (b - a)).Cross(unit * (c - a)); double l = n.Length; area += l;
                    for (; done < PlacesPerShell && (done + 0.5) * all <= area * PlacesPerShell; ++done) {
                        // (a sequence that spreads the places over a triangle, also over a large one, and along the ways: their middles alone would lie in a few planes, where another body can run through)
                        double u = (0.5 + 0.8191725133961645 * done) % 1, v = (0.5 + 0.6710436067037893 * done) % 1, w = (0.5 + 0.5497004779019703 * done) % 1; if (u + v > 1) { u = 1 - u; v = 1 - v; }
                        Vector3d into = (turned ? 1 / l : -1 / l) * n, from = a + u * (b - a) + v * (c - a) + lift * into; var ray = new Ray3d(from, into, true);
                        int hit = own.FindNearestHitTriangle(ray); if (hit == DMesh3.InvalidID) continue;
                        double way = MeshQueries.TriangleIntersection(shell, hit, ray).RayParameter; Vector3d place = from + w * way * into; way = Math.Min(way, longest);
                        // (what a shell of the input encloses is no body where another one makes it hollow)
                        if (given && !walls.IsInside(place)) continue;
                        sum += way; if (tets.IsInside(place) == body || tets.FindNearestTriangle(place, out _, near) != DMesh3.InvalidID) found += way;
                    }
                }
                there[k] = !(found <= 0.5 * sum) || sum == 0;
            });
            if (cancel != null && cancel()) return false;
            int lost = 0, given_lost = 0, filled = 0; for (int k = 0; k < asked.Count; ++k) if (!there[k]) { if (!asked[k].Body) ++filled; else if (asked[k].Mesh == solid) ++lost; else ++given_lost; }
            // (reads on after "the tets have")
            var what = new List<string>(); if (lost > 0) what.Add("lost " + lost + (lost == 1 ? " part" : " parts") + " of the input"); else if (given_lost > 0) what.Add("lost " + given_lost + (given_lost == 1 ? " body" : " bodies") + " of the input");
            if (filled > 0) what.Add("filled " + filled + (filled == 1 ? " hollow space" : " hollow spaces") + " of the input");
            if (what.Count > 0) missing = string.Join(", ", what);
            return true;
        }
        static bool is_thin(double volume, double area, double size, double diagonal, double margin) { return size < (margin > 1 ? SmallShell + margin * ThinPart : SmallShell) * diagonal || 2 * Math.Abs(volume) < margin * (volume > 0 ? ThinPart : ThinHollow) * diagonal * area; }
        static (double Volume, double Area, double Diagonal) measure_shell(DMesh3 m, int[] triangles, double unit = 1)
        {
            double six = 0, two = 0; var box = AxisAlignedBox3d.Empty; Vector3d o = m.GetVertex(m.GetTriangle(triangles[0]).a), p = o, q = o, r = o, from = unit == 1 ? o : Vector3d.Zero;       // (relative to a vertex: far from the origin the products cancel)
            foreach (int t in triangles) { m.GetTriVertices(t, ref p, ref q, ref r); if (unit != 1) { p = unit * (p - o); q = unit * (q - o); r = unit * (r - o); } six += (p - from).Dot((q - from).Cross(r - from)); two += (q - p).Cross(r - p).Length; box.Contain(p); box.Contain(q); box.Contain(r); }
            return (six / 6, two / 2, box.DiagonalLength);
        }
        // vertices at equal positions, or one vertex with several fans
        static bool touches_itself(DMesh3 m)
        {
            var at = new HashSet<Vector3d>();
            foreach (int v in m.VertexIndices()) if (m.GetVtxTriangleCount(v) > 0 && (!at.Add(m.GetVertex(v) + Vector3d.Zero) || m.IsBowtieVertex(v))) return true;
            return false;
        }
        // how many parts fewer there are if those closer than within count as one: bodies that lie on each other keep their own shells in an exact solid (contact on a face, or a gap of rounding), and
        // a tet mesh that joins them is right as well
        // (hollows: the walls of hollow spaces count as parts too: a body can lie on such a wall, far from the outside)
        internal static int touching_parts(DMesh3 m, double within, bool hollows = false)
        {
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); if (parts.Count < 2) return 0;
            var up = new int[parts.Count]; var boxes = new AxisAlignedBox3d[parts.Count]; var trees = new DMeshAABBTree3[parts.Count]; var outer = new bool[parts.Count];
            int root(int i) { while (up[i] != i) i = up[i] = up[up[i]]; return i; }
            for (int i = 0; i < parts.Count; ++i) {
                up[i] = i; outer[i] = hollows || measure_shell(m, parts[i].Indices).Volume > 0; boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in parts[i].Indices) boxes[i].Contain(m.GetTriBounds(t));
                boxes[i].Expand(within);
            }
            var order = new List<int>(); for (int i = 0; i < parts.Count; ++i) if (outer[i]) order.Add(i);
            order.Sort((x, y) => boxes[x].Min.x != boxes[y].Min.x ? boxes[x].Min.x.CompareTo(boxes[y].Min.x) : x.CompareTo(y));
            var pairs = new List<Index2i>(); var used = new SortedSet<int>();
            for (int i = 0; i < order.Count; ++i) for (int j = i + 1; j < order.Count && boxes[order[j]].Min.x <= boxes[order[i]].Max.x; ++j)
                if (boxes[order[i]].Intersects(boxes[order[j]])) { pairs.Add(new Index2i(order[i], order[j])); used.Add(order[i]); used.Add(order[j]); }
            gParallel.ForEach(new List<int>(used), i => trees[i] = new DMeshAABBTree3(new DSubmesh3(m, parts[i].Indices).SubMesh, autoBuild: true));
            var near = new bool[pairs.Count];
            gParallel.ForEach(Interval1i.Range(pairs.Count), k => { trees[pairs[k].a].FindNearestTriangles(trees[pairs[k].b], null, out double d, 2 * within); near[k] = d <= within; });       // (none: 2 * within)
            int joined = 0;
            for (int k = 0; k < pairs.Count; ++k) if (near[k]) { int a = root(pairs[k].a), b = root(pairs[k].b); if (a != b) { up[a] = b; ++joined; } }
            return joined;
        }
    }
}
