using System;
using System.Collections.Generic;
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
        /// inputs (AllowOpenMeshes), and any operation with a WindingPredicate, which reads the winding numbers itself. A turned part that overlaps another part of its own input
        /// is refused by what it encloses outside of that part; within it, it is read as the wall of a hollow. false: the inputs as given, without this question. The cost is that of
        /// comparing numbers that the boolean has (docs/guides/booleans-and-imprint.md)
        /// </summary>
        public bool RefuseInsideOutInputs = true;

        // written by the classification where it asks: per closed input, whether a negative winding number of it decides about a piece; the input triangles of those pieces; and
        // the region where the result is another one with the absolute values, as the signed volumes where it would be added (2 m) and taken away (2 m + 1), and the area of its boundary
        sealed class InsideOutEffect
        {
            public bool[] OfInput;
            public bool[] Source;
            public double[] Volume, Area;
            public Vector3d Origin;
            public double Scale;
        }
        InsideOutEffect insideOutEffect;

        InsideOutEffect new_inside_out_effect(int inputs)
        {
            // (coordinates relative to the first input and in units of a power of two near its size, so that 2^k times larger inputs give the same numbers)
            AxisAlignedBox3d box = input_bounds(0);
            double size = box.Diagonal.Length;
            return new InsideOutEffect {
                OfInput = new bool[inputs], Source = new bool[arr.Triangles.Count], Volume = new double[2 * inputs], Area = new double[inputs],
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
            double size = 0;
            for (int m = 0; m < prepared.Length; ++m) {
                double diagonal = input_bounds(m).Diagonal.Length * e.Scale;
                size = diagonal > size ? diagonal : size;
            }
            double limit = RoundingMaxDisplacement * size;
            var named = new List<string>();
            for (int m = 0; m < prepared.Length; ++m) {
                if (e.OfInput[m] == false)
                    continue;
                // (a region thinner than the rounding may move the surface, and small beside the solids of the input, is no loss to speak of: a residue of an earlier operation, or
                // two faces that touch but for the last digits)
                double changed = Math.Abs(e.Volume[2 * m]) + Math.Abs(e.Volume[2 * m + 1]);
                bool thin = 2 * changed <= limit * e.Area[m] || e.Area[m] <= limit * limit;
                double solid;
                int parts = inside_out_parts(prepared[m].Input, m, out solid);
                if (parts > 0 && (thin == false || changed > 1e-3 * solid))
                    named.Add("input mesh " + input_number(m) + " is stored inside out (" + (parts == 1 ? "a closed part of it encloses" : parts + " closed parts of it enclose") + " a negative volume)");
            }
            if (named.Count == 0)
                return null;
            return string.Join("; ", named) + ", so the result would lack that solid. Turn it (DMesh3.ReverseOrientation for a whole mesh) or use SolidBooleanPipeline, which repairs such inputs" +
                " (RefuseInsideOutInputs = false takes the inputs as given)";
        }

        // the inside-out parts of the closed input m: the parts (joined across edges by position) with a certainly negative volume that have a piece of the changed region or, where
        // the region has no piece of the input itself (left out by the early-out cull), a negative winding number in front of a triangle, which the wall of a hollow does not have.
        // solid: the sum of the absolute volumes of the parts
        [MethodImpl(JitHints.Optimize)]
        int inside_out_parts(DMesh3 mesh, int m, out double solid)
        {
            InsideOutEffect e = insideOutEffect;
            var triangleOf = new int[mesh.MaxTriangleID];
            bool own = false;
            foreach (int ti in arr.MeshTriangles[m]) {
                triangleOf[arr.Triangles[ti].Tid] = ti;
                own |= e.Source[ti];
            }
            EdgeTable edges = EdgeTable.Build(mesh, weld_vertices(mesh));
            int count = 0;
            solid = 0;
            foreach (List<int> part in closed_parts(mesh, edges)) {
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(part[0]).a);
                double volume = 0;
                bool seen = false;
                int some = -1;
                foreach (int t in part) {
                    Index3i f = mesh.GetTriangle(t);
                    Vector3d a = (mesh.GetVertex(f.a) - o) * e.Scale, b = (mesh.GetVertex(f.b) - o) * e.Scale, c = (mesh.GetVertex(f.c) - o) * e.Scale;
                    volume += a.Dot(b.Cross(c)) / 6;
                    int ti = triangleOf[t];
                    seen |= e.Source[ti];
                    if (some < 0 && arr.Triangles[ti].Degenerate == false)
                        some = ti;
                }
                solid += Math.Abs(volume);
                if (own && seen == false)
                    continue;
                if (own && negative_volume(mesh, part) == false && own_part_turned(mesh, part, triangleOf) == false)
                    continue;
                if (own == false && (some < 0 || negative_volume(mesh, part) == false || is_negative_in_front(m, some) == false))
                    continue;
                ++count;
            }
            return count;
        }

        bool is_negative_in_front(int m, int ti)
        {
            try {
                return front_of_triangle(m, ti) < 0;
            } catch (InvalidOperationException) {
                return true;        // (no ray found in 200 attempts, not expected: a part of negative volume that may be inside out is not passed over)
            }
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
        bool own_part_turned(DMesh3 mesh, List<int> joined, int[] triangleOf)
        {
            var done = new HashSet<int>();
            foreach (int root in joined) {
                if (done.Add(root) == false)
                    continue;
                var part = new List<int> { root };
                bool closed = true, seen = false;
                for (int k = 0; k < part.Count; ++k) {
                    seen |= insideOutEffect.Source[triangleOf[part[k]]];
                    Index3i near = mesh.GetTriNeighbourTris(part[k]);
                    for (int j = 0; j < 3; ++j) {
                        if (near[j] == DMesh3.InvalidID)
                            closed = false;
                        else if (done.Add(near[j]))
                            part.Add(near[j]);
                    }
                }
                if (closed && seen && part.Count < joined.Count && negative_volume(mesh, part))
                    return true;
            }
            return false;
        }
    }
}
