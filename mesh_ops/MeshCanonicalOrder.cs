// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// A copy of a mesh with a numbering that depends only on its geometry: compact ids, vertices in lexicographic (x, y, z) order
    /// (ties by the old id), triangles rotated to start at their smallest id (orientation kept) and sorted by their ids. Two meshes that
    /// differ only in vertex or triangle ids give the same copy bit for bit (when no two vertices share a position). Used where an
    /// algorithm is chaotic in the id order (the alpha wrap's carving) and the result must not depend on it (#2442).
    /// </summary>
    internal static class MeshCanonicalOrder
    {
        internal static DMesh3 Copy(DMesh3 mesh)
        {
            var compact = new DMesh3(mesh, true);
            int nv = compact.VertexCount;
            var verts = new int[nv];
            for (int i = 0; i < nv; ++i) verts[i] = i;
            Array.Sort(verts, (u, v) => {
                Vector3d a = compact.GetVertex(u), b = compact.GetVertex(v);
                int c = (a.x + 0.0).CompareTo(b.x + 0.0);           // + 0.0: -0 and +0 are one coordinate
                if (c != 0) return c;
                c = (a.y + 0.0).CompareTo(b.y + 0.0);
                if (c != 0) return c;
                c = (a.z + 0.0).CompareTo(b.z + 0.0);
                return c != 0 ? c : u.CompareTo(v);
            });
            var remap = new int[nv];
            var ordered = new DMesh3();
            for (int i = 0; i < nv; ++i)
                remap[verts[i]] = ordered.AppendVertex(compact.GetVertex(verts[i]));
            var tris = new List<Index3i>(compact.TriangleCount);
            foreach (int t in compact.TriangleIndices()) {
                Index3i tv = compact.GetTriangle(t);
                int a = remap[tv.a], b = remap[tv.b], c = remap[tv.c];
                // rotate so that the smallest id comes first (the orientation is kept)
                if (b < a && b <= c) tris.Add(new Index3i(b, c, a));
                else if (c < a && c < b) tris.Add(new Index3i(c, a, b));
                else tris.Add(new Index3i(a, b, c));
            }
            tris.Sort((x, y) => {
                int c = x.a.CompareTo(y.a);
                if (c != 0) return c;
                c = x.b.CompareTo(y.b);
                return c != 0 ? c : x.c.CompareTo(y.c);
            });
            foreach (var item in tris)
                ordered.AppendTriangle(item);
            return ordered;
        }
    }
}
