using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// What a part of the input is that a refused repair lost (MeshRobustRepair.LostParts, #3499): open surface, a closed solid or a hollow space. Corners at equal
    /// positions are joined first (files that store every face with corners of its own have boundary edges everywhere). Runs only after a refusal, on the input as given.
    /// </summary>
    internal sealed class MeshRobustRepairLostPartKind
    {
        internal enum Kind { Open, Closed, Hollow }

        /// <summary> a closed part whose corners lie within this fraction of its diagonal of one plane, or that encloses less than this fraction of area x diagonal, is a sheet stored in two layers: open </summary>
        internal const double FlatTolerance = 1e-9;
        /// <summary> how far from the surface the winding number is read, a fraction of the part's diagonal </summary>
        internal const double ProbeDistance = 1e-5;
        /// <summary> and at least this fraction of the coordinates there (64 ulps); a part for which that is more than a hundredth of its diagonal is too small for its coordinates to tell </summary>
        internal const double ProbeResolution = 1.0 / (1L << 46);

        readonly DMesh3 mesh;
        DMeshAABBTree3 tree;        // (of the whole input, built for the first closed part)

        public MeshRobustRepairLostPartKind(DMesh3 given)
        {
            mesh = given;
        }

        /// <summary> the kind of the part of these triangles (ids that the mesh does not have, eg of caps, are left out) </summary>
        public Kind Of(List<int> triangles, double diagonal)
        {
            var corner = new Dictionary<Vector3d, int>();
            Func<int, int> id = (v) => {
                Vector3d p = mesh.GetVertex(v);
                p = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);      // (-0 and 0 are one position)
                int k;
                if (corner.TryGetValue(p, out k) == false)
                    corner[p] = k = corner.Count;
                return k;
            };
            // per joined edge: its triangles, and those that run from the smaller to the larger corner minus the others
            var edges = new Dictionary<Index2i, Index2i>();
            int largest = -1;
            double largestArea = 0, area = 0;
            foreach (int t in triangles) {
                if (mesh.IsTriangle(t) == false)
                    continue;
                Index3i tv = mesh.GetTriangle(t);
                var c = new Index3i(id(tv.a), id(tv.b), id(tv.c));
                for (int k = 0; k < 3; ++k) {
                    int a = c[k], b = c[(k + 1) % 3];
                    if (a == b)
                        continue;
                    var key = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    Index2i n;
                    edges.TryGetValue(key, out n);
                    edges[key] = new Index2i(n.a + 1, n.b + (a < b ? 1 : -1));
                }
                double at = mesh.GetTriArea(t);
                area += at;
                if (at > largestArea) {
                    largestArea = at;
                    largest = t;
                }
            }
            if (largest < 0)
                return Kind.Open;
            bool oriented = true;
            foreach (Index2i n in edges.Values) {
                if (n.a % 2 != 0)
                    return Kind.Open;
                oriented &= n.b == 0;
            }
            // closed: a sheet in two layers, or a body
            Vector3d o = mesh.GetTriCentroid(largest), normal = mesh.GetTriNormal(largest);
            double height = 0, volume = 0;
            foreach (int t in triangles) {
                if (mesh.IsTriangle(t) == false)
                    continue;
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a) - o, b = mesh.GetVertex(tv.b) - o, c = mesh.GetVertex(tv.c) - o;
                height = Math.Max(height, Math.Max(Math.Abs(a.Dot(normal)), Math.Max(Math.Abs(b.Dot(normal)), Math.Abs(c.Dot(normal)))));
                volume += a.Dot(b.Cross(c)) / 6;
            }
            if (height <= FlatTolerance * diagonal || (oriented && Math.Abs(volume) <= FlatTolerance * area * diagonal))
                return Kind.Open;
            if (oriented == false)
                return Kind.Closed;     // (no side to tell inside from outside)
            // a hollow space: no solid of the whole input inside the part. A wall changes the winding number by one, so there is solid around it (whichever way the
            // part or the solid is turned)
            double probe = Math.Max(ProbeDistance * diagonal, ProbeResolution * o.MaxAbs);
            if (probe > 0.01 * diagonal)
                return Kind.Closed;
            if (tree == null)
                tree = new DMeshAABBTree3(mesh, true);
            Vector3d inward = (volume > 0 ? -probe : probe) * normal;
            return Math.Abs(tree.FastWindingNumber(o + inward)) < 0.5 ? Kind.Hollow : Kind.Closed;
        }
    }
}
