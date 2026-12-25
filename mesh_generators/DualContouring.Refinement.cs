// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // local refinement: node values, imposed signs, edge and face decisions, the edges of a cell
    public partial class DualContouring
    {
        // is the coarse cell (coarse grid coordinates) refined
        bool is_refined(Vector3i coarseCell) { return refined != null && refined.Contains(node_key(coarseCell)); }

        double node_value(Vector3i n)
        {
            if (sparse == false)
                return grid_value(n.x + NI * (n.y + NJ * n.z));
            if (NodeValuesAreStored && F == 1)
                return store_value(NodeValueF(n));
            long key = node_key(n);
            double value;
            if (sparseValues.TryGetValue(key, out value) == false) {
                value = (F == 1) ? store_value(NodeValueF(n)) : mixed_node_value(n);
                sparseValues[key] = value;
            }
            return value;
        }

        // The value of a sparse node as it is kept. What a float holds, as before (the value rounded to a float: the output of an ordinary
        // field does not change by a bit); a finite value outside the normal floats (below 2^-126, or above 2^127, where it was a subnormal
        // float or clamped to 1.7e38: the surface of c f for c = 2^-100 gone, or its values merged) is rounded to the same 24 bit mantissa at
        // its own exponent, so that the value of 2^k f is 2^k times the value of f for every k. An infinite value is clamped to the largest
        // float / 2 as before (far away, outside the domain: only its sign counts); NaN stays NaN (MathUtil.Clamp keeps it).
        internal static double store_value(double f)
        {
            if (double.IsNaN(f) || double.IsInfinity(f))
                return (float)MathUtil.Clamp(f, -float.MaxValue / 2, float.MaxValue / 2);
            double a = Math.Abs(f);
            if (a >= 1.1754943508222875E-38 && a < 1.7014118346046923E+38)
                return (float)f;
            if (a == 0)
                return (float)f;
            int e = exponent_of(f);
            return ExactPoint3.ScaleB((float)ExactPoint3.ScaleB(f, -e), e);
        }

        // with refinement: coarse nodes from NodeValueF; fine nodes on faces / edges between refined and
        // unrefined cells from the edge / face decisions; all others from FineNodeValueF
        double mixed_node_value(Vector3i n)
        {
            int nDiv = 0, freeAxis = -1, divAxis = -1;
            for (int a = 0; a < 3; ++a) {
                if (fmod(n[a], F) == 0) { nDiv++; divAxis = a; } else freeAxis = a;
            }
            if (nDiv == 3)
                return store_value(NodeValueF(n / F));
            if (nDiv == 2) {
                // on the coarse edge along freeAxis
                Vector3i E = fdiv(n, F);
                if (is_interface_edge(E, freeAxis))
                    return edge_decision(E, freeAxis).Values[fmod(n[freeAxis], F)];
            } else if (nDiv == 1) {
                // on the coarse face normal to divAxis, between the coarse cells P and P - e_divAxis
                Vector3i P = fdiv(n, F);
                Vector3i below = P; below[divAxis] -= 1;
                if (is_refined(P) != is_refined(below)) {
                    int fu = (divAxis + 1) % 3, fv = (divAxis + 2) % 3;
                    return face_decision(P, divAxis).Values[fmod(n[fu], F) + (F + 1) * fmod(n[fv], F)];
                }
            }
            return real_fine_value(n);
        }
        // the value as the caller's function gives it, not rounded (sparse mode)
        double given_node_value(Vector3i n)
        {
            if (F == 1) return NodeValueF(n);
            return (fmod(n.x, F) == 0 && fmod(n.y, F) == 0 && fmod(n.z, F) == 0) ? NodeValueF(n / F) : FineNodeValueF(n);
        }
        double real_fine_value(Vector3i n) { return store_value(FineNodeValueF(n)); }
        double unpropagated_fine_value(Vector3i n) { return (UnpropagatedFineNodeValueF != null) ? store_value(UnpropagatedFineNodeValueF(n)) : real_fine_value(n); }

        double unpropagated_node_value(Vector3i n)
        {
            if (sparse == false || (UnpropagatedNodeValueF == null && UnpropagatedFineNodeValueF == null))
                return node_value(n);
            if (F == 1)
                return (UnpropagatedNodeValueF != null) ? store_value(UnpropagatedNodeValueF(n)) : node_value(n);
            int nDiv = 0, freeAxis = -1, divAxis = -1;
            for (int a = 0; a < 3; ++a) {
                if (fmod(n[a], F) == 0) { nDiv++; divAxis = a; } else freeAxis = a;
            }
            if (nDiv == 3)
                return (UnpropagatedNodeValueF != null) ? store_value(UnpropagatedNodeValueF(n / F)) : node_value(n);
            if (nDiv == 2) {
                Vector3i E = fdiv(n, F);
                if (is_interface_edge(E, freeAxis)) {
                    EdgeDecision ed = edge_decision(E, freeAxis);
                    if (ed.Imposed)
                        return ed.Values[fmod(n[freeAxis], F)];
                    return unpropagated_fine_value(n);
                }
            } else if (nDiv == 1) {
                Vector3i P = fdiv(n, F);
                Vector3i below = P; below[divAxis] -= 1;
                if (is_refined(P) != is_refined(below)) {
                    FaceDecision fd = face_decision(P, divAxis);
                    if (fd.Imposed) {
                        int fu = (divAxis + 1) % 3, fv = (divAxis + 2) % 3;
                        return fd.Values[fmod(n[fu], F) + (F + 1) * fmod(n[fv], F)];
                    }
                    return unpropagated_fine_value(n);
                }
            }
            return unpropagated_fine_value(n);
        }

        // the 4 coarse cells around the coarse edge from coarse node E along axis
        bool is_interface_edge(Vector3i E, int axis)
        {
            int nRefined = 0;
            for (int q = 0; q < 4; ++q)
                if (is_refined(coarse_edge_cell(E, axis, q))) nRefined++;
            return nRefined > 0 && nRefined < 4;
        }
        static Vector3i coarse_edge_cell(Vector3i E, int axis, int q)
        {
            Vector3i c = E;
            c[(axis + 1) % 3] += edge_du[q]; c[(axis + 2) % 3] += edge_dv[q];
            return c;
        }
        bool is_subdivided_edge(Vector3i E, int axis)
        {
            for (int q = 0; q < 4; ++q)
                if (is_refined(coarse_edge_cell(E, axis, q))) return true;
            return false;
        }


        // Signs of the fine nodes along a coarse edge between refined and unrefined cells (F + 1 nodes, the
        // ends are the coarse nodes): the real ones if they change sign exactly as often as the coarse edge
        // does (0 or 1 times), otherwise one change at the first real one.
        class EdgeDecision
        {
            public double[] Values;
            public bool[] Inside;
            public Vector3i E;
            public int Axis;
            public bool Imposed;
        }
        ConcurrentDictionary<EdgeKey, EdgeDecision> edgeDecisions;

        EdgeDecision edge_decision(Vector3i E, int axis)
        {
            EdgeKey key = new EdgeKey() { Node = node_key(E), Code = axis };
            EdgeDecision d;
            if (edgeDecisions.TryGetValue(key, out d))
                return d;
            d = new EdgeDecision() { Values = new double[F + 1], Inside = new bool[F + 1], E = E, Axis = axis };
            Vector3i n0 = F * E;
            for (int i = 0; i <= F; ++i) {
                Vector3i n = n0 + axis_vec(axis, i);
                d.Values[i] = (i == 0 || i == F) ? node_value(n) : real_fine_value(n);
                d.Inside[i] = is_inside(d.Values[i]);
            }
            bool s0 = d.Inside[0], sF = d.Inside[F];
            int changes = 0, first = -1;
            for (int i = 1; i <= F; ++i) {
                if (d.Inside[i] != d.Inside[i - 1]) changes++;
                if (first < 0 && d.Inside[i] != s0) first = i;
            }
            if (changes != (s0 != sF ? 1 : 0)) {
                if (UnpropagatedNodeValueF != null || UnpropagatedFineNodeValueF != null) {
                    for (int i = 0; i <= F; ++i) {
                        Vector3i n = n0 + axis_vec(axis, i);
                        refresh_decision_value(d.Values, d.Inside, i, (i == 0 || i == F) ? unpropagated_node_value(n) : unpropagated_fine_value(n));
                    }
                }
                double step = impose_step(d.Values);
                for (int i = 1; i < F; ++i)
                    set_sign(d.Values, d.Inside, i, (s0 == sF || i < first) ? s0 : sF, step);
                d.Imposed = true;
            }
            return edgeDecisions.GetOrAdd(key, d);
        }

        void refresh_decision_value(double[] values, bool[] inside, int index, double exactValue)
        {
            if (is_inside(exactValue) == inside[index])
                values[index] = exactValue;
        }

        ConcurrentDictionary<long, Vector3i> imposedCells;
        void add_imposed_cell(Vector3i c)
        {
            if (is_refined(c) == false)
                imposedCells[node_key(c)] = c;
        }

        internal void set_sign(double[] values, bool[] inside, int i, bool sign, double step)
        {
            if (inside[i] == sign)
                return;
            inside[i] = sign;
            // a value just on the requested side (only used for interpolating the crossing point)
            bool below = sign == InsideIsLess;
            double v = below ? IsoValue - step : IsoValue + step;
            // (a step below the spacing of the iso value, or 0 for subnormal values, gives the iso value itself, which is on neither side)
            if (below ? !(v < IsoValue) : !(v > IsoValue))
                v = next_double(IsoValue, !below);
            values[i] = v;
        }

        // the next double above (up) or below x, for finite x
        static double next_double(double x, bool up)
        {
            if (x == 0) return up ? double.Epsilon : -double.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(x);
            return BitConverter.Int64BitsToDouble((x > 0) == up ? bits + 1 : bits - 1);
        }

        // The distance from the iso value of an imposed value: 1e-3 of the size of the values the decision has, the largest distance of a
        // finite one (an absolute 1e-3 was larger than every value of c f for c below 1e-3, and smaller than the field's steps above 1e3: the
        // crossing of an imposed edge went to its end or to its middle depending on the scale of the field)
        internal double impose_step(double[] values)
        {
            double m = 0;
            foreach (double v in values) {
                double d = Math.Abs(v - IsoValue);
                if (d > m && !double.IsInfinity(d)) m = d;
            }
            return 1e-3 * (m > 0 ? m : 1.0);
        }


        // Signs of the fine nodes on a coarse face between a refined and an unrefined cell ((F + 1)^2 nodes,
        // the border from the edge decisions): the real ones if the fine face is topologically equivalent to
        // the coarse face, otherwise imposed (inside nodes only along the border, see impose). Equivalent
        // means: each connected component of the fine nodes (inside nodes connected along fine edges, outside
        // nodes also across the diagonal of ambiguous fine faces, as in cell_patches) contains a coarse
        // corner, and two corners are in the same fine component iff they are in the same coarse one. As every
        // component reaches the border, where the signs change once per coarse sign change, the fine contour
        // curves on the face then correspond one to one to the coarse ones. Corner[node] is a coarse corner
        // (cu + 2 cv) in the fine component of each node.
        class FaceDecision
        {
            public double[] Values;
            public bool[] Inside;
            public int[] Corner;
            public Vector3i P;
            public int Axis;
            public bool Imposed;
        }
        ConcurrentDictionary<EdgeKey, FaceDecision> faceDecisions;

        FaceDecision face_decision(Vector3i P, int axis)
        {
            EdgeKey key = new EdgeKey() { Node = node_key(P), Code = axis };
            FaceDecision d;
            if (faceDecisions.TryGetValue(key, out d))
                return d;
            int fu = (axis + 1) % 3, fv = (axis + 2) % 3, N = F + 1;
            d = new FaceDecision() { Values = new double[N * N], Inside = new bool[N * N], Corner = new int[N * N], P = P, Axis = axis };
            EdgeDecision e0 = edge_decision(P, fu), e1 = edge_decision(P + axis_vec(fv, 1), fu);
            EdgeDecision e2 = edge_decision(P, fv), e3 = edge_decision(P + axis_vec(fu, 1), fv);
            for (int i = 0; i <= F; ++i) {
                d.Values[i] = e0.Values[i]; d.Values[i + N * F] = e1.Values[i];
                d.Values[N * i] = e2.Values[i]; d.Values[F + N * i] = e3.Values[i];
                d.Inside[i] = e0.Inside[i]; d.Inside[i + N * F] = e1.Inside[i];
                d.Inside[N * i] = e2.Inside[i]; d.Inside[F + N * i] = e3.Inside[i];
            }
            Vector3i n0 = F * P;
            for (int j = 1; j < F; ++j)
                for (int i = 1; i < F; ++i) {
                    int k = i + N * j;
                    d.Values[k] = real_fine_value(n0 + axis_vec(fu, i) + axis_vec(fv, j));
                    d.Inside[k] = is_inside(d.Values[k]);
                }

            int[] corners = { 0, F, N * F, F + N * F };     // (cu, cv) = (0,0), (1,0), (0,1), (1,1)
            bool[] cs = new bool[4];
            for (int c = 0; c < 4; ++c) cs[c] = d.Inside[corners[c]];
            int[] cp = { 0, 1, 2, 3 };
            if (cs[0] == cs[1]) union(cp, 0, 1);
            if (cs[2] == cs[3]) union(cp, 2, 3);
            if (cs[0] == cs[2]) union(cp, 0, 2);
            if (cs[1] == cs[3]) union(cp, 1, 3);
            if (cs[0] == cs[3] && cs[1] == cs[2] && cs[0] != cs[1]) {
                if (cs[0]) union(cp, 1, 2); else union(cp, 0, 3);
            }

            int[] parent = label_face(d.Inside, N);
            bool equivalent = true;
            for (int a = 0; a < 4 && equivalent; ++a)
                for (int b = a + 1; b < 4 && equivalent; ++b)
                    if ((find(parent, corners[a]) == find(parent, corners[b])) != (find(cp, a) == find(cp, b)))
                        equivalent = false;
            if (equivalent) {
                var cornerRoots = new HashSet<int>();
                for (int c = 0; c < 4; ++c) cornerRoots.Add(find(parent, corners[c]));
                for (int k = 0; k < N * N && equivalent; ++k)
                    if (cornerRoots.Contains(find(parent, k)) == false)
                        equivalent = false;
            }
            if (equivalent == false) {
                if (UnpropagatedNodeValueF != null || UnpropagatedFineNodeValueF != null) {
                    for (int i = 0; i <= F; ++i) {
                        if (!e0.Imposed) refresh_decision_value(d.Values, d.Inside, i, (i == 0 || i == F) ? unpropagated_node_value(n0 + axis_vec(fu, i)) : unpropagated_fine_value(n0 + axis_vec(fu, i)));
                        if (!e1.Imposed) refresh_decision_value(d.Values, d.Inside, i + N * F, (i == 0 || i == F) ? unpropagated_node_value(n0 + axis_vec(fv, F) + axis_vec(fu, i)) : unpropagated_fine_value(n0 + axis_vec(fv, F) + axis_vec(fu, i)));
                        if (!e2.Imposed) refresh_decision_value(d.Values, d.Inside, N * i, (i == 0 || i == F) ? unpropagated_node_value(n0 + axis_vec(fv, i)) : unpropagated_fine_value(n0 + axis_vec(fv, i)));
                        if (!e3.Imposed) refresh_decision_value(d.Values, d.Inside, F + N * i, (i == 0 || i == F) ? unpropagated_node_value(n0 + axis_vec(fu, F) + axis_vec(fv, i)) : unpropagated_fine_value(n0 + axis_vec(fu, F) + axis_vec(fv, i)));
                    }
                    for (int j = 1; j < F; ++j)
                        for (int i = 1; i < F; ++i)
                            refresh_decision_value(d.Values, d.Inside, i + N * j, unpropagated_fine_value(n0 + axis_vec(fu, i) + axis_vec(fv, j)));
                }
                // interior nodes outside, unless the whole coarse face is inside: the inside components are
                // then the runs along the border around the inside corners, the outside one component
                bool allInside = cs[0] && cs[1] && cs[2] && cs[3];
                double step = impose_step(d.Values);
                for (int j = 1; j < F; ++j)
                    for (int i = 1; i < F; ++i)
                        set_sign(d.Values, d.Inside, i + N * j, allInside, step);
                parent = label_face(d.Inside, N);
                d.Imposed = true;
            }
            int[] rootCorner = new int[N * N];
            for (int k = 0; k < N * N; ++k) rootCorner[k] = -1;
            for (int c = 3; c >= 0; --c) rootCorner[find(parent, corners[c])] = c;
            for (int k = 0; k < N * N; ++k)
                d.Corner[k] = rootCorner[find(parent, k)];
            return faceDecisions.GetOrAdd(key, d);
        }

        // components of the fine nodes of a face (see face_decision)
        static int[] label_face(bool[] inside, int N)
        {
            int[] parent = new int[N * N];
            for (int k = 0; k < N * N; ++k) parent[k] = k;
            for (int j = 0; j < N; ++j) {
                for (int i = 0; i < N; ++i) {
                    int k = i + N * j;
                    if (i + 1 < N && inside[k] == inside[k + 1]) union(parent, k, k + 1);
                    if (j + 1 < N && inside[k] == inside[k + N]) union(parent, k, k + N);
                    if (i + 1 < N && j + 1 < N) {
                        int a = k, b = k + 1, c = k + 1 + N, dd = k + N;
                        if (inside[a] == inside[c] && inside[b] == inside[dd] && inside[a] != inside[b]) {
                            if (inside[a]) union(parent, b, dd); else union(parent, a, c);
                        }
                    }
                }
            }
            return parent;
        }

        // patch key (as in cell_patches) of a fine crossing inside a face of the coarse cell
        int face_crossing_key(Cell cell, GridEdge e, int[] parent)
        {
            Vector3i a = e.Start, b = e.End(F);
            bool aInside = is_inside(node_value(a));
            Vector3i nin = aInside ? a : b, nout = aInside ? b : a;
            Vector3i rel = e.Start - cell.Min;
            int u = (e.Axis + 1) % 3, v = (e.Axis + 2) % 3;
            int axis = (fmod(rel[u], F) == 0) ? u : v;
            Vector3i P = cell.Min / F;
            P[axis] += rel[axis] / F;
            FaceDecision d = face_decision(P, axis);
            int fu = (axis + 1) % 3, fv = (axis + 2) % 3, N = F + 1;
            Vector3i n0 = F * P;
            int cin = d.Corner[(nin[fu] - n0[fu]) + N * (nin[fv] - n0[fv])];
            int cout = d.Corner[(nout[fu] - n0[fu]) + N * (nout[fv] - n0[fv])];
            if (cin < 0 || cout < 0)
                return -1;
            return find(parent, face_corner_local(P, axis, cin, cell)) * 8 + find(parent, face_corner_local(P, axis, cout, cell));
        }
        // local corner index (x + 2y + 4z) in the cell of face corner c (cu + 2 cv) of the face at P normal to axis
        int face_corner_local(Vector3i P, int axis, int c, Cell cell)
        {
            Vector3i corner = P;
            corner[(axis + 1) % 3] += c & 1;
            corner[(axis + 2) % 3] += c >> 1;
            Vector3i l = corner - cell.Min / F;
            return l.x + 2 * l.y + 4 * l.z;
        }


        // does cell (i,j,k) exist: dense mode inside the grid, sparse mode always
        bool cell_exists(Vector3i c) {
            if (sparse)
                return true;
            return c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x < NI - 1 && c.y < NJ - 1 && c.z < NK - 1;
        }

        // the edges a cell owns for the crossing search: its 12 edges; with refinement, the edges of a coarse
        // cell along refined cells are split into fine edges, and its faces shared with refined cells add the
        // fine edges inside them
        void cell_edges(Cell cell, List<GridEdge> edges)
        {
            edges.Clear();
            int s = cell_size(cell);
            for (int le = 0; le < 12; ++le) {
                Index2i ce = cube_edge_corners[le];
                Vector3i a = cell.Min + s * local_offset(ce.a);
                int axis = le / 4;
                if (cell.Coarse == false)
                    edges.Add(new GridEdge(a, axis, false));
                else if (F == 1 || is_subdivided_edge(a / F, axis) == false)
                    edges.Add(new GridEdge(a, axis, true));
                else
                    for (int t = 0; t < F; ++t)
                        edges.Add(new GridEdge(a + axis_vec(axis, t), axis, false));
            }
            if (cell.Coarse == false || F == 1)
                return;
            Vector3i C = cell.Min / F;
            for (int axis = 0; axis < 3; ++axis) {
                for (int side = 0; side < 2; ++side) {
                    Vector3i nb = C; nb[axis] += side == 0 ? -1 : 1;
                    if (is_refined(nb) == false)
                        continue;
                    Vector3i fmin = cell.Min + axis_vec(axis, side * F);
                    int fu = (axis + 1) % 3, fv = (axis + 2) % 3;
                    for (int j = 1; j < F; ++j) {
                        for (int t = 0; t < F; ++t) {
                            edges.Add(new GridEdge(fmin + axis_vec(fv, j) + axis_vec(fu, t), fu, false));
                            edges.Add(new GridEdge(fmin + axis_vec(fu, j) + axis_vec(fv, t), fv, false));
                        }
                    }
                }
            }
        }
    }
}
