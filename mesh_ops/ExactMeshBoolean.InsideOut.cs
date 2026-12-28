using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // RefuseInsideOutInputs (#4452): a closed part that is stored inside out has the winding number -1 where its solid should be, so it encloses nothing and the result
    // lacks it. The classification has the winding number of every closed input in front of and behind every piece, so what such a part changes is known without another query:
    // the pieces whose decision is another one with the absolute values of the negative numbers. Only where there are some, the parts of the input are looked at
    public partial class ExactMeshBoolean
    {
        /// <summary>
        /// true (default): refuse (BooleanStatus.InsideOutInput) an operation whose result would lack the solid of an inside-out part of a closed input, eg a mesh with all
        /// triangles turned: Union and Difference lose it, an Intersection is empty. Error names the input and the two ways out: turn the part (DMesh3.ReverseOrientation) or use
        /// gs.SolidBooleanPipeline, which repairs such inputs. Refused only where the part changes the result by more than the rounding may (RoundingMaxDisplacement): not for a part
        /// that lies elsewhere, eg outside the other solid of an Intersection. Not refused: the wall of a hollow, a surface that crosses itself but encloses a positive volume, open
        /// inputs (AllowOpenMeshes), and any operation with a WindingPredicate, which reads the winding numbers itself. A turned part that lies for the most part in another part of
        /// its own input is read as the wall of a hollow, also where that hollow opens to the outside. false: the inputs as given, without this question. The cost is that of
        /// comparing numbers that the boolean has (docs/guides/booleans-and-imprint.md)
        /// </summary>
        public bool RefuseInsideOutInputs = true;

        // written by the classification where it asks: per closed input, whether a negative winding number of it decides about a piece; the input triangles of those pieces and the
        // pieces' centroids; and the region where the result is another one with the absolute values, as the signed volumes where it would be added (2 m) and taken away (2 m + 1), and
        // the area of its boundary and the sum of the squares of the longest edges of its triangles
        sealed class InsideOutEffect
        {
            public bool[] OfInput;
            // the inputs that change a piece by themselves, and the pairs (m nm + k) that have a negative number at the same piece
            public bool[] Alone;
            public HashSet<long> Together = new HashSet<long>(EdgeKeyComparer.Instance);
            public bool[] Source;
            // the points of the pieces, and what changes in front of and behind a piece per input; measured (measure_inside_out_effect) only if an input has a part
            // that may be inside out
            public List<Index3i> Pieces = new List<Index3i>();
            public List<Change> Changes = new List<Change>();
            public bool Measured;
            public List<Vector3d>[] Places;
            public double[] Volume, Area, Reach;
            public Vector3d Origin;
            public double Scale;
            // (of the refusal: what is thin; of the input asked last, inside_out_parts, the thin inside-out parts and their volume)
            public double Limit, ThinVolume;
            public int ThinParts;
        }
        InsideOutEffect insideOutEffect;

        struct Change
        {
            public int Piece, Mesh, Front, Back;
        }

        InsideOutEffect new_inside_out_effect(int inputs)
        {
            // (coordinates relative to the first input that is not empty and in units of a power of two near its size, so that 2^k times larger inputs give the same numbers)
            int first = 0;
            while (first + 1 < inputs && arr.Meshes[first].VertexCount == 0)
                ++first;
            AxisAlignedBox3d box = input_bounds(first);
            double size = box.Diagonal.Length;
            return new InsideOutEffect {
                OfInput = new bool[inputs], Source = new bool[arr.Triangles.Count], Places = new List<Vector3d>[inputs], Volume = new double[2 * inputs], Area = new double[inputs], Reach = new double[inputs],
                Origin = box.Center, Scale = size > 0 && finite(size) ? ldexp_exact(1.0, -ilogb_pos(size)) : 1
            };
        }

        // a piece on the boundary of the region where the result changes: by front and back of it per input in negative (-1, 0, 1: outside instead of inside, the same, inside instead of
        // outside; 0 where the number of that input is not negative on that side, so that the region of each input is closed)
        void add_inside_out_effect(ExactMeshArrangement.OutputTriangle t, List<int> stack, int[] front, int[] back, List<int> negative, bool[] alone)
        {
            InsideOutEffect e = insideOutEffect ?? (insideOutEffect = new_inside_out_effect(arr.Meshes.Count));
            e.Alone = alone;
            e.Pieces.Add(new Index3i(t.A, t.B, t.C));
            foreach (int m in negative) {
                if (front[m] == 0 && back[m] == 0)
                    continue;
                e.OfInput[m] = true;
                foreach (int k in negative)
                    if (k != m && ((front[m] != 0 && front[k] != 0) || (back[m] != 0 && back[k] != 0)))
                        e.Together.Add((long)m * e.OfInput.Length + k);
                e.Changes.Add(new Change { Piece = e.Pieces.Count - 1, Mesh = m, Front = front[m], Back = back[m] });
                if (t.Mesh == m)
                    e.Source[t.Source] = true;
                if (stack != null)
                    foreach (int ti in stack)
                        if (arr.Triangles[ti].Mesh == m)
                            e.Source[ti] = true;
            }
        }

        // the volume and area of the regions, and the places. The points are rounded once each, in parallel: that is most of the work where an input crosses itself in many places
        void measure_inside_out_effect()
        {
            InsideOutEffect e = insideOutEffect;
            if (e.Measured)
                return;
            e.Measured = true;
            var at = new int[arr.PointCount];       // (1 + the index in used)
            var used = new List<int>();
            foreach (Index3i t in e.Pieces)
                for (int j = 0; j < 3; ++j)
                    if (at[t[j]] == 0) {
                        used.Add(t[j]);
                        at[t[j]] = used.Count;
                    }
            Vector3d[] points = arr.PointsToVectors(used);
            foreach (Change change in e.Changes) {
                int m = change.Mesh, front = change.Front, back = change.Back;
                Index3i t = e.Pieces[change.Piece];
                Vector3d a = (points[at[t.a] - 1] - e.Origin) * e.Scale, b = (points[at[t.b] - 1] - e.Origin) * e.Scale, c = (points[at[t.c] - 1] - e.Origin) * e.Scale;
                (e.Places[m] ?? (e.Places[m] = new List<Vector3d>())).Add((a + b + c) / 3);
                if (front == back)
                    continue;
                // (by the edges: with the three corners the rounding would not get smaller with the triangle, and a region of the size of a last digit would seem thick)
                Vector3d normal = (b - a).Cross(c - a);
                double volume = a.Dot(normal) / 6;
                e.Volume[2 * m] += volume * ((back > 0 ? 1 : 0) - (front > 0 ? 1 : 0));
                e.Volume[2 * m + 1] += volume * ((back < 0 ? 1 : 0) - (front < 0 ? 1 : 0));
                e.Area[m] += normal.Length / 2;
                e.Reach[m] += MathUtil.MaxExact((b - a).LengthSquared, MathUtil.MaxExact((c - a).LengthSquared, (c - b).LengthSquared));
            }
        }

        // the refusal: the closed inputs with an inside-out part that changes the result, or null
        string inside_out_refusal(PreparedInput[] prepared)
        {
            InsideOutEffect e = insideOutEffect;
            if (e == null)
                return null;
            double size = 0, far = 0;
            for (int m = 0; m < prepared.Length; ++m) {
                if (arr.Meshes[m].VertexCount == 0)
                    continue;
                AxisAlignedBox3d box = input_bounds(m);
                double diagonal = box.Diagonal.Length * e.Scale, corner = MathUtil.MaxExact(max_abs_vec(box.Min), max_abs_vec(box.Max)) * e.Scale;
                size = MathUtil.MaxExact(size, diagonal);
                far = MathUtil.MaxExact(far, corner);
            }
            // (resolution, 2^-50 of the largest coordinate: rounding moves a point by up to sqrt(3) 2^-53 of it, the two sides of a part together by twice that, and as much again)
            e.Limit = RoundingMaxDisplacement * size;
            double resolution = 8.8817841970012523e-16 * far;
            var partsOf = new int[prepared.Length];
            for (int m = 0; m < prepared.Length; ++m) {
                if (e.OfInput[m] == false)
                    continue;
                // (the cheap question first: a model that crosses itself has a negative number in its folds, but mostly no part with a negative volume)
                DMesh3 mesh = prepared[m].Input;
                List<List<int>> closed = closed_parts(mesh);
                var turned = new bool[closed.Count];
                bool any = false;
                for (int i = 0; i < closed.Count; ++i)
                    any |= turned[i] = negative_scaled_volume(mesh, closed[i], e.Scale);
                if (any == false)
                    continue;
                measure_inside_out_effect();
                // (a region thinner than the rounding may move the surface, and small beside the solids of the input, is no loss to speak of: a residue of an earlier operation, or
                // two faces that touch but for the last digits)
                double changed = Math.Abs(e.Volume[2 * m]) + Math.Abs(e.Volume[2 * m + 1]);
                // (thinner than the coordinates resolve: which way round such a part is, is rounding. The rounding of the volume of a needle grows with
                // the square of its length, not with its area: two edges that touch but for the last digits)
                if (2 * changed <= resolution * (e.Area[m] + e.Reach[m]))
                    continue;
                double solid;
                int parts = inside_out_parts(mesh, m, closed, turned, out solid);
                if (parts > 0 && (is_thin(changed, e.Area[m]) == false || changed > 1e-3 * solid))
                    partsOf[m] = parts;
            }
            // (what counts is the change by the inputs that have such parts: the wall of a hollow of one input that sticks out into a turned part of another has a negative number too)
            var named = new List<string>();
            for (int m = 0; m < prepared.Length; ++m) {
                int parts = partsOf[m];
                bool counts = parts > 0 && e.Alone[m];
                for (int k = 0; k < prepared.Length && parts > 0 && counts == false; ++k)
                    counts = partsOf[k] > 0 && e.Together.Contains((long)m * e.OfInput.Length + k);
                if (counts)
                    named.Add("input mesh " + input_number(m) + " is stored inside out (" + (parts == 1 ? "a closed part of it encloses" : parts + " closed parts of it enclose") + " a negative volume)");
            }
            if (named.Count == 0)
                return null;
            return string.Join("; ", named) + ", so the result would lack that solid. Turn it (DMesh3.ReverseOrientation for a whole mesh) or use SolidBooleanPipeline, which repairs such inputs" +
                " (RefuseInsideOutInputs = false takes the inputs as given)";
        }

        // the inside-out parts of the closed input m: of its parts (closed_parts), those with a certainly negative volume (turned) that are inside out (is_inside_out) and have a piece
        // of the changed region or enclose a place of it (the solid of the other input that lies within a turned one). solid: the sum of the absolute volumes of the parts
        [MethodImpl(JitHints.Optimize)]
        int inside_out_parts(DMesh3 mesh, int m, List<List<int>> closed, bool[] turned, out double solid)
        {
            InsideOutEffect e = insideOutEffect;
            var triangleOf = new int[mesh.MaxTriangleID];
            foreach (int ti in arr.MeshTriangles[m])
                triangleOf[arr.Triangles[ti].Tid] = ti;
            int count = 0;
            solid = 0;
            e.ThinParts = 0;
            e.ThinVolume = 0;
            var size = new Vector2d[closed.Count];
            for (int i = 0; i < closed.Count; ++i) {
                size[i] = scaled_volume_and_area(mesh, closed[i]);
                solid += size[i].x;
            }
            leave_out_crumbs(mesh, m, closed, turned, size, solid);
            for (int i = 0; i < closed.Count; ++i) {
                if (turned[i] == false || changes_by_part(mesh, m, closed[i], triangleOf) == false)
                    continue;
                ++count;
                if (is_thin(size[i].x, size[i].y)) {
                    e.ThinParts++;
                    e.ThinVolume += size[i].x;
                }
            }
            // (thin parts, as thin as the rounding may move the surface: together small beside the solids of the input, they are no loss to speak of)
            return e.ThinVolume > 1e-3 * solid ? count : count - e.ThinParts;
        }

        // (the absolute volume)
        Vector2d scaled_volume_and_area(DMesh3 mesh, List<int> part)
        {
            Vector3d o = mesh.GetVertex(mesh.GetTriangle(part[0]).a);
            double volume = 0, area = 0, scale = insideOutEffect.Scale;
            foreach (int t in part) {
                Index3i f = mesh.GetTriangle(t);
                Vector3d a = (mesh.GetVertex(f.a) - o) * scale, b = (mesh.GetVertex(f.b) - o) * scale, c = (mesh.GetVertex(f.c) - o) * scale;
                volume += a.Dot(b.Cross(c)) / 6;
                area += (b - a).Cross(c - a).Length / 2;
            }
            return new Vector2d(Math.Abs(volume), area);
        }

        bool changes_by_part(DMesh3 mesh, int m, List<int> part, int[] triangleOf)
        {
            bool there = false;
            for (int k = 0; k < part.Count && there == false; ++k)
                there = insideOutEffect.Source[triangleOf[part[k]]];
            // (the cheap question first: a model can have thousands of hollows)
            List<Vector3d> places = there ? null : places_in_box(mesh, m, part);
            return (places == null || places.Count > 0) && is_inside_out(mesh, m, part, triangleOf) && (places == null || encloses_one(mesh, part, places));
        }

        // the edges looked up for the crumbs, for tests: one pass over the mesh, however many crumbs there are
        internal long CrumbEdgesAsked;

        // A crumb of a few triangles that hangs on the surface by an edge, as files from scanners and modellers have them, is no solid that anyone would miss: turned is reset for the parts
        // below a millionth of the volume and a 256th of the length of the input that have an edge, by position, in common with a triangle that is of none of these parts, or with such a crumb
        [MethodImpl(JitHints.Optimize)]
        void leave_out_crumbs(DMesh3 mesh, int m, List<List<int>> closed, bool[] turned, Vector2d[] size, double solid)
        {
            double scale = insideOutEffect.Scale, length = input_bounds(m).Diagonal.Length * scale / 256;
            CrumbEdgesAsked = 0;
            List<int> small = null;
            for (int i = 0; i < closed.Count; ++i) {
                if (turned[i] == false || size[i].x > 1e-6 * solid)
                    continue;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in closed[i]) {
                    Index3i f = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j)
                        box.Contain(mesh.GetVertex(f[j]) * scale);
                }
                if (box.Diagonal.Length <= length)
                    (small ?? (small = new List<int>())).Add(i);
            }
            if (small == null)
                return;
            int[] welded = weld_vertices(mesh);
            var own = new bool[mesh.MaxTriangleID];
            // (the crumbs that share an edge are one group, by the first crumb with that edge)
            int[] group = ExactMeshEdgeGroups.NewForest(small.Count);
            var hangs = new bool[small.Count];
            var at = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int k = 0; k < small.Count; ++k)
                foreach (int t in closed[small[k]]) {
                    own[t] = true;
                    Index3i f = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j) {
                        int a = welded[f[j]], b = welded[f[(j + 1) % 3]], other;
                        if (a == b)
                            continue;
                        ++CrumbEdgesAsked;
                        long key = ExactMeshArrangement.EdgeKey(a, b);
                        if (at.TryGetValue(key, out other))
                            group[find_root(group, k)] = find_root(group, other);
                        else
                            at[key] = k;
                    }
                }
            for (int t = 0; t < own.Length; ++t) {
                if (own[t] || mesh.IsTriangle(t) == false)
                    continue;
                Index3i f = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    int a = welded[f[j]], b = welded[f[(j + 1) % 3]], crumb;
                    if (a == b)
                        continue;
                    ++CrumbEdgesAsked;
                    if (at.TryGetValue(ExactMeshArrangement.EdgeKey(a, b), out crumb))
                        hangs[crumb] = true;
                }
            }
            for (int k = 0; k < small.Count; ++k)
                if (hangs[k])
                    hangs[find_root(group, k)] = true;
            for (int k = 0; k < small.Count; ++k)
                if (hangs[find_root(group, k)])
                    turned[small[k]] = false;
        }

        bool is_thin(double volume, double area)
        {
            return 2 * volume <= insideOutEffect.Limit * area;
        }

        // Is a closed part of input m with a negative volume stored inside out: in front of most of its surface the winding number of the input is negative. The wall of a hollow has
        // a negative volume too, but the solid around it gives 0 there; where the hollow opens to the outside, as a pocket whose wall sticks out of the solid, it has -1 in front of
        // what sticks out. Asked by an exact ray at 64 places, spread evenly over the area in the order of the triangles. (Not taken from the classification: for a piece that a
        // triangle left out by the early-out cull crosses, it has the number of one of its sides only)
        bool is_inside_out(DMesh3 mesh, int m, List<int> part, int[] triangleOf)
        {
            const int places = 64;
            double scale = insideOutEffect.Scale, sum = 0;
            var upTo = new double[part.Count];      // (the area up to and with the k-th triangle)
            for (int k = 0; k < part.Count; ++k) {
                Index3i f = mesh.GetTriangle(part[k]);
                Vector3d a = mesh.GetVertex(f.a);
                if (arr.Triangles[triangleOf[part[k]]].Degenerate == false)
                    sum += ((mesh.GetVertex(f.b) - a) * scale).Cross((mesh.GetVertex(f.c) - a) * scale).Length;
                upTo[k] = sum;
            }
            // (the places in an order that covers the whole area evenly from the start, so that a clear answer is known after a quarter of them)
            int negative = 0;
            for (int asked = 1; asked <= places; ++asked) {
                int place = 0;
                for (int bit = 1, i = asked - 1; bit < places; bit <<= 1, i >>= 1)
                    place = 2 * place + (i & 1);
                double at = (place + 0.5) / places * sum;
                int low = 0, high = part.Count - 1;     // (the first triangle with upTo > at)
                while (low < high) {
                    int middle = (low + high) / 2;
                    if (upTo[middle] > at)
                        high = middle;
                    else
                        low = middle + 1;
                }
                if (upTo[low] > at && is_negative_in_front(m, triangleOf[part[low]], place))
                    ++negative;
                if (asked == places / 4 && (negative <= 2 || negative >= asked - 2))
                    return negative > 2;
            }
            return 2 * negative > places;
        }

        // the winding number of input m in front of its triangle ti, at one of the places that a sequence of low discrepancy (steps of 0.754 and 0.570) spreads over a triangle
        bool is_negative_in_front(int m, int ti, int place)
        {
            int u = (193 * place + 128) & 255, v = (146 * place + 128) & 255;
            if (u + v > 255) {
                u = 255 - u;
                v = 255 - v;
            }
            Index3i t = arr.Triangles[ti].Corners;
            ExactPoint3 a = arr.Exact(t.a), b = arr.Exact(t.b), c = arr.Exact(t.c);
            BigInteger wa = (256 - u - v) * b.W * c.W, wb = (u + 1) * a.W * c.W, wc = (v + 1) * a.W * b.W;
            ExactPoint3 p = ExactPoint3.Create(a.X * wa + b.X * wb + c.X * wc, a.Y * wa + b.Y * wb + c.Y * wc, a.Z * wa + b.Z * wb + c.Z * wc, 258 * a.W * b.W * c.W);
            try {
                return front_of_triangle(m, ti, p) < 0;
            } catch (InvalidOperationException) {
                return true;        // (no ray found in 200 attempts, not expected: a part of negative volume that may be inside out is not passed over)
            }
        }

        // the places of the changed region of input m in the box of a part
        List<Vector3d> places_in_box(DMesh3 mesh, int m, List<int> part)
        {
            InsideOutEffect e = insideOutEffect;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in part) {
                Index3i f = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j)
                    box.Contain((mesh.GetVertex(f[j]) - e.Origin) * e.Scale);
            }
            var within = new List<Vector3d>();
            foreach (Vector3d place in e.Places[m])
                if (place.x >= box.Min.x && place.x <= box.Max.x && place.y >= box.Min.y && place.y <= box.Max.y && place.z >= box.Min.z && place.z <= box.Max.z)
                    within.Add(place);
            return within;
        }

        // does the closed part enclose one of up to 64 of the places
        bool encloses_one(DMesh3 mesh, List<int> part, List<Vector3d> within)
        {
            InsideOutEffect e = insideOutEffect;
            var corners = new Vector3d[3 * part.Count];
            for (int k = 0; k < part.Count; ++k) {
                Index3i f = mesh.GetTriangle(part[k]);
                for (int j = 0; j < 3; ++j)
                    corners[3 * k + j] = (mesh.GetVertex(f[j]) - e.Origin) * e.Scale;
            }
            int step = 1 + within.Count / 64;
            for (int i = 0; i < within.Count; i += step) {
                Vector3d p = within[i];
                double angle = 0;
                for (int k = 0; k < corners.Length; k += 3)
                    angle += MathUtil.TriSolidAngle(corners[k], corners[k + 1], corners[k + 2], ref p);
                if (angle < -2 * Math.PI)
                    return true;
            }
            return false;
        }

        // The triangles of a closed mesh by its closed parts: the components of the mesh that are closed by their own vertices (so a turned box that touches a larger one along an edge is
        // a part of its own); the others, closed by position only, joined across the edges by position that have two triangles, and what is not closed by that across the other edges
        static List<List<int>> closed_parts(DMesh3 mesh)
        {
            var parts = new List<List<int>>();
            var done = new bool[mesh.MaxTriangleID];
            var open = new bool[mesh.MaxTriangleID];
            bool anyOpen = false;
            for (int root = 0; root < done.Length; ++root) {
                if (done[root] || mesh.IsTriangle(root) == false)
                    continue;
                done[root] = true;
                var part = new List<int> { root };
                bool closed = true;
                for (int k = 0; k < part.Count; ++k) {
                    Index3i near = mesh.GetTriNeighbourTris(part[k]);
                    for (int j = 0; j < 3; ++j) {
                        if (near[j] == DMesh3.InvalidID)
                            closed = false;
                        else if (done[near[j]] == false) {
                            done[near[j]] = true;
                            part.Add(near[j]);
                        }
                    }
                }
                if (closed)
                    parts.Add(part);
                else {
                    anyOpen = true;
                    foreach (int t in part)
                        open[t] = true;
                }
            }
            if (anyOpen)
                join_open_parts(mesh, open, parts);
            return parts;
        }

        static void join_open_parts(DMesh3 mesh, bool[] open, List<List<int>> parts)
        {
            EdgeTable edges = EdgeTable.Build(mesh, weld_vertices(mesh));
            int[] triangles, start;
            edge_components(mesh, edges, out triangles, out start);
            int n = start.Length - 1;
            int[] parent = ExactMeshEdgeGroups.NewForest(n);
            var at = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int c = 0; c < n; ++c) {
                // (two solids that touch along an edge are two parts: one of them can be turned)
                if (is_closed(edges, triangles, start[c], start[c + 1]))
                    continue;
                for (int k = start[c]; k < start[c + 1]; ++k) {
                    if (open[triangles[k]] == false)
                        continue;
                    Index3i w = edges.Welded[triangles[k]];
                    for (int j = 0; j < 3; ++j) {
                        if (w[j] == w[(j + 1) % 3] || edges.Neighbour[3 * triangles[k] + j] >= 0)
                            continue;
                        long key = ExactMeshArrangement.EdgeKey(w[j], w[(j + 1) % 3]);
                        int other;
                        if (at.TryGetValue(key, out other))
                            parent[find_root(parent, c)] = find_root(parent, other);
                        else
                            at[key] = c;
                    }
                }
            }
            var index = new int[n];
            for (int c = 0; c < n; ++c)
                index[c] = -1;
            for (int c = 0; c < n; ++c)
                for (int k = start[c]; k < start[c + 1]; ++k) {
                    if (open[triangles[k]] == false)
                        continue;
                    int r = find_root(parent, c);
                    if (index[r] < 0) {
                        index[r] = parts.Count;
                        parts.Add(new List<int>());
                    }
                    parts[index[r]].Add(triangles[k]);
                }
        }

        // do the triangles [from, to) run each edge as often one way as the other (asked only for the edges without a neighbour)
        static bool is_closed(EdgeTable edges, int[] triangles, int from, int to)
        {
            Dictionary<long, int> balance = null;
            int unequal = 0;
            for (int k = from; k < to; ++k) {
                Index3i w = edges.Welded[triangles[k]];
                for (int j = 0; j < 3; ++j) {
                    int a = w[j], b = w[(j + 1) % 3];
                    if (a == b || edges.Neighbour[3 * triangles[k] + j] >= 0)
                        continue;
                    if (balance == null)
                        balance = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                    long key = ExactMeshArrangement.EdgeKey(a, b);
                    int count;
                    balance.TryGetValue(key, out count);
                    int now = count + (a < b ? 1 : -1);
                    unequal += (now != 0 ? 1 : 0) - (count != 0 ? 1 : 0);
                    balance[key] = now;
                }
            }
            return unequal == 0;
        }
    }
}
