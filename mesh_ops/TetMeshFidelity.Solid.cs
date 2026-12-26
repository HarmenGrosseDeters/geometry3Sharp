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
        /// do the tets have the parts, through holes and hollow spaces of the input's solid (where the winding number is not 0). The same as Topology for an input whose faces do not cross; where they do, or where
        /// Topology is NotComparable for another reason, both are counted on the solid that an exact boolean gives (InputShape, ResultShape). NotComparable: not checked, or it could not be (ShapeNote says why).
        /// Not counted: pieces and hollow spaces smaller than 1 % of the input's diagonal, pieces thinner than 0.01 % of it, hollow spaces thinner than 0.2 %. Parts that touch (closer than 0.01 %) may be joined
        /// </summary>
        public TopologyResult SolidTopology { get; private set; }
        /// <summary> the counts behind SolidTopology for the solid of the input and for the tets; null if nothing was counted (the input's faces do not cross, or it could not be checked) </summary>
        public ShapeCounts? InputShape { get; private set; }
        public ShapeCounts? ResultShape { get; private set; }
        /// <summary> why SolidTopology is NotComparable, or what differs; null for Same </summary>
        public string ShapeNote { get; private set; }

        /// <summary>
        /// the largest distance between the surfaces themselves, not only at their vertices as SurfaceDistance: an upper bound, at most 0.01 % of the input's diagonal too large. For a closed input both ways, between
        /// the boundary of the tets and the surface of its solid (faces inside it do not count); for an open one from the input to the tets only, as the tets also close its openings.
        /// NaN until MeasureWholeDistance ran (MeshTetrahedralization.MeasureDistance)
        /// </summary>
        public double WholeSurfaceDistance { get; private set; } = double.NaN;
        const double WholeDistanceGap = 1e-4; internal const int WholeDistanceSubdivisions = 2000000;

        /// <summary> sets WholeSurfaceDistance </summary>
        /// <param name="result"> the tets </param>
        /// <param name="input"> the mesh they were made from </param>
        /// <param name="hollowsFilled"> hollow spaces of the input are meant to be filled: their surface does not count </param>
        public void MeasureWholeDistance(TetMesh3 result, DMesh3 input, bool hollowsFilled = false) { MeasureWholeDistance(result, input, hollowsFilled, new TetInputStructures(), null); }
        // false: cancelled
        internal bool MeasureWholeDistance(TetMesh3 result, DMesh3 input, bool hollowsFilled, TetInputStructures shared, Func<bool> cancel)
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
            var d = new MeshHausdorffDistance(surface, boundary) { Symmetric = closed, Tolerance = WholeDistanceGap * input.GetBounds().DiagonalLength, PatchBound = true, MaxSubdivisions = WholeDistanceSubdivisions };
            if (cancel != null) d.CancelF = cancel;
            if (!d.Compute() && cancel != null && cancel()) return false;
            WholeSurfaceDistance = d.UpperBound; return true;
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
            SolidTopology = TopologyResult.NotComparable; InputShape = ResultShape = null; ShapeNote = null;
            bool unknown(string why) { ShapeNote = why; return true; }
            DMesh3 boundary = result.ToSurfaceMesh();
            if (input.TriangleCount == 0 || boundary.TriangleCount == 0) return unknown("there is nothing to compare");
            // (Topology can be Same by chance where faces cross: the numbers of shells and holes are then those of no solid)
            if (Topology != TopologyResult.NotComparable && !crosses(input)) { SolidTopology = Topology; if (Topology == TopologyResult.Different) ShapeNote = "other parts or through holes than the input"; return true; }
            if (boundary.TriangleCount != result.BoundaryTriangles.Count || !boundary.IsClosed()) return unknown("the boundary of the tets is not a manifold");
            if (cancel != null && cancel()) return false;
            if (!shared.Solid(input, cancel, out DMesh3 solid, out string why_not)) return false;
            if (solid == null) return unknown(why_not);
            double size = input.GetBounds().DiagonalLength;
            Shells want = count_shells(solid, size), got = count_shells(boundary, size);
            InputShape = want.Counted(); ResultShape = got.Counted();
            // where the solid touches itself, both readings are right: parts that touch are one or several, and a hollow space that touches the outside is one or none
            int joinable = touching_parts(solid, ThinPart * size), apart = 0, opened = 0; bool touches = joinable > 0 || touches_itself(solid);
            if (touches) { Shells raw = count_shells(input, size); apart = Math.Max(0, raw.Parts - want.Parts); opened = Math.Max(0, raw.Hollows - want.Hollows); }
            var differs = new List<string>();
            if (got.Parts < want.Parts - joinable || got.Parts > want.Parts + want.ThinParts + apart) differs.Add(got.Parts + " parts instead of " + want.Parts);
            if (!hollowsFilled && (got.Hollows < want.Hollows || got.Hollows > want.Hollows + want.ThinHollows + opened)) differs.Add(got.Hollows + " hollow spaces instead of " + want.Hollows);
            bool holes = got.Holes == want.Holes || hollowsFilled && got.Holes == want.Holes - want.HollowHoles; string other = got.Holes + " through holes instead of " + want.Holes;
            if (!holes && !touches) {
                // faces that nearly coincide leave slits of no width between crossing bodies, and each is a hole of the exact solid (#2964, 112530: 43 holes, 27 to 31 if its surface moves by 0.01 %)
                if (differs.Count == 0) {
                    if (!holes_if_moved(input, size, want.Holes, cancel, out int least, out int most)) return false;
                    if (got.Holes >= least && got.Holes <= most)
                        return unknown("the input has " + least + " to " + most + " through holes if its surface moves by 0.01 % of the diagonal, the tets have " + got.Holes);
                }
                differs.Add(other);
            }
            if (differs.Count > 0) { SolidTopology = TopologyResult.Different; ShapeNote = string.Join(", ", differs); return true; }
            // (each further place where parts touch is a hole or none)
            if (!holes) return unknown("parts of the input touch each other or themselves, which can explain " + other);
            SolidTopology = TopologyResult.Same; return true;
        }

        // the least and the most through holes of the solid if every vertex of the input moves along its normal, outward or inward, by 0.001 or 0.01 % of the diagonal. false: cancelled
        internal static bool holes_if_moved(DMesh3 input, double size, int as_given, Func<bool> cancel, out int least, out int most)
        {
            least = most = as_given; DMesh3 closed = welded(input);
            foreach (double by in new[] { 0.1 * ThinPart, -0.1 * ThinPart, ThinPart, -ThinPart }) {
                var moved = new DMesh3(closed, true); Vector3d a = Vector3d.Zero, b = a, c = a;
                foreach (int v in closed.VertexIndices()) {
                    Vector3d n = Vector3d.Zero;
                    foreach (int t in closed.VtxTrianglesItr(v)) { closed.GetTriVertices(t, ref a, ref b, ref c); n += (b - a).Cross(c - a); }
                    double l = n.Length; if (l > 0) moved.SetVertex(v, closed.GetVertex(v) + by * size / l * n);
                }
                if (!SolidOf(moved, cancel, out DMesh3 solid, out _)) return false;
                if (solid == null) continue;
                int holes = count_shells(solid, size).Holes; least = Math.Min(least, holes); most = Math.Max(most, holes);
            }
            return true;
        }
        static DMesh3 welded(DMesh3 input)
        {
            if (input.IsClosed()) return input;
            var m = new DMesh3(input, true); new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply(); return new DMesh3(m, true);
        }

        // the solid of a closed input, each body with its front outside: where the winding number is above 0, and where it is below (bodies stored inside out). null and why: open, or the boolean failed
        internal static bool SolidOf(DMesh3 input, Func<bool> cancel, out DMesh3 solid, out string why)
        {
            solid = null; why = null; DMesh3 closed = welded(input);
            if (!closed.IsClosed()) { why = "the input is open"; return true; }
            var both = new DMesh3();
            for (int side = 0; side < 2; ++side) {
                var turned = new DMesh3(closed, true); if (side == 1) turned.ReverseOrientation();
                if (!ResolveCancellable(turned, cancel, out DMesh3 part)) return false;
                if (part == null) { why = "the crossing faces of the input could not be resolved"; return true; }
                if (part.TriangleCount > 0) MeshEditor.Append(both, part);
            }
            if (both.TriangleCount == 0) why = "the input encloses nothing";
            else if (!both.IsClosed()) why = "the solid of the input is not closed";
            else solid = both;
            return true;
        }

        internal struct Shells
        {
            public int Parts, Hollows, ThinParts, ThinHollows, Holes, HollowHoles;
            public ShapeCounts Counted() { return new ShapeCounts { Parts = Parts, ThroughHoles = Holes, Hollows = Hollows }; }
        }
        // outer and inner shells and the holes through them (1 - Euler number / 2). The solid of an exact boolean can have slivers of rounding, and a wrap closes narrow hollow spaces: these are counted apart
        internal static Shells count_shells(DMesh3 m, double diagonal)
        {
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); var n = new Shells();
            foreach (MeshConnectedComponents.Component c in parts) {
                (double volume, double area, double size) = measure_shell(m, c.Indices);
                bool thin = size < SmallShell * diagonal || 2 * Math.Abs(volume) < (volume > 0 ? ThinPart : ThinHollow) * diagonal * area;
                if (volume > 0) { if (thin) n.ThinParts++; else n.Parts++; } else if (volume < 0) { if (thin) n.ThinHollows++; else n.Hollows++; }
                if (thin || volume == 0) continue;
                int holes = 1 - euler_number(m, c.Indices) / 2; n.Holes += holes; if (volume < 0) n.HollowHoles += holes;
            }
            return n;
        }
        static (double Volume, double Area, double Diagonal) measure_shell(DMesh3 m, int[] triangles)
        {
            double six = 0, two = 0; var box = AxisAlignedBox3d.Empty; Vector3d o = m.GetVertex(m.GetTriangle(triangles[0]).a), p = o, q = o, r = o;       // (relative to a vertex: far from the origin the products cancel)
            foreach (int t in triangles) { m.GetTriVertices(t, ref p, ref q, ref r); six += (p - o).Dot((q - o).Cross(r - o)); two += (q - p).Cross(r - p).Length; box.Contain(p); box.Contain(q); box.Contain(r); }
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
        internal static int touching_parts(DMesh3 m, double within)
        {
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT(); if (parts.Count < 2) return 0;
            var up = new int[parts.Count]; var boxes = new AxisAlignedBox3d[parts.Count]; var trees = new DMeshAABBTree3[parts.Count]; var outer = new bool[parts.Count];
            int root(int i) { while (up[i] != i) i = up[i] = up[up[i]]; return i; }
            for (int i = 0; i < parts.Count; ++i) {
                up[i] = i; outer[i] = measure_shell(m, parts[i].Indices).Volume > 0; boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in parts[i].Indices) boxes[i].Contain(m.GetTriBounds(t));
                boxes[i].Expand(within);
            }
            DMeshAABBTree3 tree(int i) { return trees[i] = trees[i] ?? new DMeshAABBTree3(new DSubmesh3(m, parts[i].Indices).SubMesh, autoBuild: true); }
            var order = new List<int>(); for (int i = 0; i < parts.Count; ++i) if (outer[i]) order.Add(i);
            order.Sort((x, y) => boxes[x].Min.x != boxes[y].Min.x ? boxes[x].Min.x.CompareTo(boxes[y].Min.x) : x.CompareTo(y));
            int joined = 0;
            for (int i = 0; i < order.Count; ++i) for (int j = i + 1; j < order.Count && boxes[order[j]].Min.x <= boxes[order[i]].Max.x; ++j) {
                int p = order[i], q = order[j], a = root(p), b = root(q);
                if (a == b || !boxes[p].Intersects(boxes[q])) continue;
                tree(p).FindNearestTriangles(tree(q), null, out double d, 2 * within);       // (none: 2 * within)
                if (d <= within) { up[a] = b; ++joined; }
            }
            return joined;
        }
    }
}
