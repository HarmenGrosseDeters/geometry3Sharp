// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // the surface patches of a cell
    public partial class DualContouring
    {
        // Group the crossing edges of a cell into surface patches. Inside corners are connected along cube
        // edges, outside corners along cube edges and across ambiguous faces (diagonal sign pattern), which
        // is the standard face rule and only depends on the face, so neighbouring cells agree. A patch is
        // a pair (inside component, outside component), keys[g] = root(inside) * 8 + root(outside). Returns
        // the patch count; groups[le] is the patch of local edge le, or -1 if it has no crossing.
        int cell_patches(Cell cell, int[] edgeCrossing, CellScratch scratch, out int[] groups)
        {
            bool[] inside = scratch.Inside;
            int[] parent = scratch.Parent;
            List<int> keys = scratch.Keys;
            keys.Clear();
            int s = cell_size(cell);
            for (int lc = 0; lc < 8; ++lc) {
                inside[lc] = is_inside(node_value(cell.Min + s * local_offset(lc)));
                parent[lc] = lc;
            }
            for (int le = 0; le < 12; ++le) {
                Index2i ce = cube_edge_corners[le];
                if (inside[ce.a] == inside[ce.b])
                    union(parent, ce.a, ce.b);
            }
            for (int f = 0; f < 6; ++f) {
                Index4i fc = cube_faces[f];
                if (inside[fc.a] == inside[fc.c] && inside[fc.b] == inside[fc.d] && inside[fc.a] != inside[fc.b]) {
                    if (inside[fc.a]) union(parent, fc.b, fc.d);
                    else union(parent, fc.a, fc.c);
                }
            }
            groups = new int[12];
            for (int le = 0; le < 12; ++le) {
                groups[le] = -1;
                if (edgeCrossing[le] < 0)
                    continue;
                Index2i ce = cube_edge_corners[le];
                int cin = inside[ce.a] ? ce.a : ce.b, cout = inside[ce.a] ? ce.b : ce.a;
                int key = find(parent, cin) * 8 + find(parent, cout);
                int g = keys.IndexOf(key);
                if (g < 0) {
                    g = keys.Count;
                    keys.Add(key);
                }
                groups[le] = g;
            }
            return keys.Count;
        }
        // the buffers one thread reuses from cell to cell (they held a fifth of the allocations of a large contour, #3201)
        sealed class CellScratch
        {
            public readonly SymmetricEigenSolver Solver = new SymmetricEigenSolver(3, 64);      // (Solve resets its state)
            public readonly bool[] Inside = new bool[8];
            public readonly int[] Parent = new int[8];
            public readonly List<int> Keys = new List<int>(4), Edges = new List<int>(12);
        }

        static int find(int[] parent, int i) {
            while (parent[i] != i)
                i = parent[i] = parent[parent[i]];
            return i;
        }
        static void union(int[] parent, int a, int b) {
            parent[find(parent, a)] = find(parent, b);
        }
    }
}
