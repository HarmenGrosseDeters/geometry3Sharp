using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The order of the triangles around the edges where solids touch. Such an edge is there twice or more (vertices of
    /// equal position), and around it the inside and the outside alternate. Two sheets that cross in the edge itself meet
    /// nowhere else, so no test of pairs of triangles finds them (#3379); their order does. Exact (Orient3d of the doubles).
    /// </summary>
    public static class ContactEdgeOrder
    {
        /// <summary> the number of edges (by position) of a closed mesh around which the winding number takes more than two neighbouring values </summary>
        public static int WrongEdges(DMesh3 mesh)
        {
            var edges = new Dictionary<(Vector3d, Vector3d), List<(int Direction, Vector3d Far)>>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    Vector3d a = mesh.GetVertex(f[j]), b = mesh.GetVertex(f[(j + 1) % 3]);
                    int direction = Less(a, b) ? 1 : -1;
                    var key = direction > 0 ? (a, b) : (b, a);
                    if (!edges.TryGetValue(key, out var list)) edges[key] = list = new List<(int, Vector3d)>();
                    list.Add((direction, mesh.GetVertex(f[(j + 2) % 3])));
                }
            }
            return edges.Count(e => e.Value.Count > 2 && !Alternates(e.Key.Item1, e.Key.Item2, e.Value));
        }

        static bool Alternates(Vector3d a, Vector3d b, List<(int Direction, Vector3d Far)> around)
        {
            Vector3d first = around[0].Far;
            // 0: the half-plane of the first triangle, 1: the half turn after it, 2: opposite, 3: the half turn back
            int Part(Vector3d p)
            {
                int side = Math.Sign(ExactPredicates.Orient3d(a, b, first, p));
                return side != 0 ? (side > 0 ? 1 : 3) : SameSide(a, b, first, p) ? 0 : 2;
            }
            int Compare(Vector3d p, Vector3d q)
            {
                int x = Part(p), y = Part(q);
                return x != y ? x.CompareTo(y) : x % 2 == 0 ? 0 : -Math.Sign(ExactPredicates.Orient3d(a, b, p, q));
            }
            List<(int Direction, Vector3d Far)> sorted = around.ToList();
            sorted.Sort((p, q) => Compare(p.Far, q.Far));
            // the winding number between the triangles, up to a constant; triangles in one half-plane count together
            int winding = 0, low = int.MaxValue, high = int.MinValue;
            for (int i = 0; i < sorted.Count;) {
                int j = i;
                for (; j < sorted.Count && Compare(sorted[i].Far, sorted[j].Far) == 0; ++j) winding += sorted[j].Direction;
                low = Math.Min(low, winding);
                high = Math.Max(high, winding);
                i = j;
            }
            return high - low <= 1;
        }

        // p and q in one plane with the edge a b: on the same side of its line (in the projection where the triangle a b q is not flat)
        static bool SameSide(Vector3d a, Vector3d b, Vector3d p, Vector3d q)
        {
            for (int k = 0; k < 3; ++k) {
                Vector2d Drop(Vector3d v) => k == 0 ? v.yz : k == 1 ? v.xz : v.xy;
                int s = Math.Sign(ExactPredicates.Orient2d(Drop(a), Drop(b), Drop(p))), t = Math.Sign(ExactPredicates.Orient2d(Drop(a), Drop(b), Drop(q)));
                if (s != 0 && t != 0) return s == t;
            }
            return true;
        }

        static bool Less(Vector3d a, Vector3d b) => a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;
    }
}
