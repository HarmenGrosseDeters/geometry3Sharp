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
        // the area of its boundary
        sealed class InsideOutEffect
        {
            public bool[] OfInput;
            public bool[] Source;
            public List<Vector3d>[] Places;
            public double[] Volume, Area;
            public Vector3d Origin;
            public double Scale;
            public double Limit, Resolution;        // (the refusal's: what is thin, and what the coordinates resolve)
            public int ThinParts;                   // (of the input asked last, inside_out_parts)
            public double ThinVolume;
        }
        InsideOutEffect insideOutEffect;

        InsideOutEffect new_inside_out_effect(int inputs)
        {
            // (coordinates relative to the first input that is not empty and in units of a power of two near its size, so that 2^k times larger inputs give the same numbers)
            int first = 0;
            while (first + 1 < inputs && arr.Meshes[first].VertexCount == 0)
                ++first;
            AxisAlignedBox3d box = input_bounds(first);
            double size = box.Diagonal.Length;
            return new InsideOutEffect {
                OfInput = new bool[inputs], Source = new bool[arr.Triangles.Count], Places = new List<Vector3d>[inputs], Volume = new double[2 * inputs], Area = new double[inputs],
                Origin = box.Center, Scale = size > 0 && finite(size) ? ldexp_exact(1.0, -ilogb_pos(size)) : 1
            };
        }

        // a piece on the boundary of the region where the result changes: by front and back (-1, 0, 1: outside instead of inside, the same, inside instead of outside), for the inputs in negative
        void add_inside_out_effect(ExactMeshArrangement.OutputTriangle t, List<int> stack, int front, int back, List<int> negative)
        {
            InsideOutEffect e = insideOutEffect ?? (insideOutEffect = new_inside_out_effect(arr.Meshes.Count));
            Vector3d a = (arr.PointToVector(t.A) - e.Origin) * e.Scale, b = (arr.PointToVector(t.B) - e.Origin) * e.Scale, c = (arr.PointToVector(t.C) - e.Origin) * e.Scale;
            double volume = a.Dot(b.Cross(c)) / 6, area = (b - a).Cross(c - a).Length / 2;
            foreach (int m in negative) {
                e.OfInput[m] = true;
                e.Volume[2 * m] += volume * ((back > 0 ? 1 : 0) - (front > 0 ? 1 : 0));
                e.Volume[2 * m + 1] += volume * ((back < 0 ? 1 : 0) - (front < 0 ? 1 : 0));
                e.Area[m] += area;
                (e.Places[m] ?? (e.Places[m] = new List<Vector3d>())).Add((a + b + c) / 3);
            }
            if (negative.Contains(t.Mesh))
                e.Source[t.Source] = true;
            if (stack != null)
                foreach (int ti in stack)
                    if (negative.Contains(arr.Triangles[ti].Mesh))
                        e.Source[ti] = true;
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
            e.Resolution = 8.8817841970012523e-16 * far;
            var named = new List<string>();
            for (int m = 0; m < prepared.Length; ++m) {
                if (e.OfInput[m] == false)
                    continue;
                // (a region thinner than the rounding may move the surface, and small beside the solids of the input, is no loss to speak of: a residue of an earlier operation, or
                // two faces that touch but for the last digits)
                double changed = Math.Abs(e.Volume[2 * m]) + Math.Abs(e.Volume[2 * m + 1]);
                // (thinner than the coordinates resolve: which way round such a part is, is rounding)
                if (2 * changed <= e.Resolution * e.Area[m])
                    continue;
                double solid;
                int parts = inside_out_parts(prepared[m].Input, m, out solid);
                if (parts > 0 && (is_thin(changed, e.Area[m]) == false || changed > 1e-3 * solid))
                    named.Add("input mesh " + input_number(m) + " is stored inside out (" + (parts == 1 ? "a closed part of it encloses" : parts + " closed parts of it enclose") + " a negative volume)");
            }
            if (named.Count == 0)
                return null;
            return string.Join("; ", named) + ", so the result would lack that solid. Turn it (DMesh3.ReverseOrientation for a whole mesh) or use SolidBooleanPipeline, which repairs such inputs" +
                " (RefuseInsideOutInputs = false takes the inputs as given)";
        }

        // the inside-out parts of the closed input m: the parts (joined across edges by position) with a certainly negative volume that are inside out (is_inside_out) and have a piece
        // of the changed region or enclose a place of it (the solid of the other input that lies within a turned one). solid: the sum of the absolute volumes of the parts
        [MethodImpl(JitHints.Optimize)]
        int inside_out_parts(DMesh3 mesh, int m, out double solid)
        {
            InsideOutEffect e = insideOutEffect;
            var triangleOf = new int[mesh.MaxTriangleID];
            foreach (int ti in arr.MeshTriangles[m])
                triangleOf[arr.Triangles[ti].Tid] = ti;
            EdgeTable edges = EdgeTable.Build(mesh, weld_vertices(mesh));
            int count = 0;
            solid = 0;
            e.ThinParts = 0;
            e.ThinVolume = 0;
            foreach (List<int> part in closed_parts(mesh, edges)) {
                solid += scaled_volume_and_area(mesh, part).x;
                if (changes_by_part(mesh, m, part, triangleOf) || own_part_turned(mesh, m, part, triangleOf))
                    ++count;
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
            if (negative_volume(mesh, part, insideOutEffect.Scale) == false)
                return false;
            bool there = false;
            for (int k = 0; k < part.Count && there == false; ++k)
                there = insideOutEffect.Source[triangleOf[part[k]]];
            // (thinner than the coordinates resolve: which way round such a part is, is rounding)
            Vector2d size = scaled_volume_and_area(mesh, part);
            if (2 * size.x <= insideOutEffect.Resolution * size.y || (there || encloses_a_place(mesh, m, part)) == false || is_inside_out(mesh, m, part, triangleOf) == false)
                return false;
            if (is_thin(size.x, size.y)) {
                insideOutEffect.ThinParts++;
                insideOutEffect.ThinVolume += size.x;
            }
            return true;
        }

        bool is_thin(double volume, double area)
        {
            return 2 * volume <= insideOutEffect.Limit * area || area <= insideOutEffect.Limit * insideOutEffect.Limit;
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
            int negative = 0, next = 0;
            for (int k = 0; k < part.Count; ++k)
                for (; next < places && (next + 0.5) / places * sum < upTo[k]; ++next) {
                    if (is_negative_in_front(m, triangleOf[part[k]], next))
                        ++negative;
                    if (2 * negative > places || 2 * (next + 1 - negative) >= places)
                        return 2 * negative > places;
                }
            return false;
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

        // does the closed part, that has no piece of the changed region itself, enclose it at one of up to 64 of its places
        bool encloses_a_place(DMesh3 mesh, int m, List<int> part)
        {
            InsideOutEffect e = insideOutEffect;
            var corners = new Vector3d[3 * part.Count];
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int k = 0; k < part.Count; ++k) {
                Index3i f = mesh.GetTriangle(part[k]);
                for (int j = 0; j < 3; ++j) {
                    corners[3 * k + j] = (mesh.GetVertex(f[j]) - e.Origin) * e.Scale;
                    box.Contain(corners[3 * k + j]);
                }
            }
            var within = new List<Vector3d>();
            foreach (Vector3d place in e.Places[m])
                if (place.x >= box.Min.x && place.x <= box.Max.x && place.y >= box.Min.y && place.y <= box.Max.y && place.z >= box.Min.z && place.z <= box.Max.z)
                    within.Add(place);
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

        // The triangles of a closed mesh by parts that are closed by themselves: joined across edges with two triangles; those that end at an edge with more (solids that touch there,
        // or stored several times) joined across these edges too
        static List<List<int>> closed_parts(DMesh3 mesh, EdgeTable edges)
        {
            int[] triangles, start;
            edge_components(mesh, edges, out triangles, out start);
            int n = start.Length - 1;
            int[] parent = ExactMeshEdgeGroups.NewForest(n);
            var at = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int c = 0; c < n; ++c)
                for (int k = start[c]; k < start[c + 1]; ++k) {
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
            var parts = new List<List<int>>();
            var index = new int[n];
            for (int c = 0; c < n; ++c)
                index[c] = -1;
            for (int c = 0; c < n; ++c) {
                int r = find_root(parent, c);
                if (index[r] < 0) {
                    index[r] = parts.Count;
                    parts.Add(new List<int>());
                }
                for (int k = start[c]; k < start[c + 1]; ++k)
                    parts[index[r]].Add(triangles[k]);
            }
            return parts;
        }

        // Of a part that is joined at an edge with more than two triangles: is one of its solids turned, one that is closed by its own vertices (a turned box that touches a larger one along an
        // edge: together their volume is positive)
        bool own_part_turned(DMesh3 mesh, int m, List<int> joined, int[] triangleOf)
        {
            var done = new HashSet<int>();
            foreach (int root in joined) {
                if (done.Add(root) == false)
                    continue;
                var part = new List<int> { root };
                bool closed = true;
                for (int k = 0; k < part.Count; ++k) {
                    Index3i near = mesh.GetTriNeighbourTris(part[k]);
                    for (int j = 0; j < 3; ++j) {
                        if (near[j] == DMesh3.InvalidID)
                            closed = false;
                        else if (done.Add(near[j]))
                            part.Add(near[j]);
                    }
                }
                if (closed && part.Count < joined.Count && changes_by_part(mesh, m, part, triangleOf))
                    return true;
            }
            return false;
        }
    }
}
