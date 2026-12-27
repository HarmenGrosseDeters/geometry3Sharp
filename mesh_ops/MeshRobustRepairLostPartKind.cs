using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// What a part of the input is that a refused repair lost (MeshRobustRepair.LostParts): open surface, a closed solid or a hollow space. Corners at equal
    /// positions are joined first (files that store every face with corners of its own have boundary edges everywhere). Runs only after a refusal, on the input as given.
    /// </summary>
    internal sealed class MeshRobustRepairLostPartKind
    {
        internal enum Kind { Open, Closed, Hollow }

        /// <summary> a closed part whose corners lie within this fraction of its diagonal of one plane is a sheet stored in two layers: open </summary>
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
            var edges = new Dictionary<Index2i, int>();         // (joined edge, its triangles)
            int largest = -1;
            double largestArea = 0;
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
                    int n;
                    edges.TryGetValue(key, out n);
                    edges[key] = n + 1;
                }
                double at = mesh.GetTriArea(t);
                if (at > largestArea) {
                    largestArea = at;
                    largest = t;
                }
            }
            if (largest < 0)
                return Kind.Open;
            foreach (int n in edges.Values)
                if (n % 2 != 0)
                    return Kind.Open;
            // closed: a flat sheet in two layers, or a body, or a curved sheet in two layers
            Vector3d o = mesh.GetTriCentroid(largest), normal = mesh.GetTriNormal(largest);
            double height = 0;
            var own = DMesh3.WithoutNormals();
            foreach (int t in triangles) {
                if (mesh.IsTriangle(t) == false)
                    continue;
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                height = Math.Max(height, Math.Max(Math.Abs((a - o).Dot(normal)), Math.Max(Math.Abs((b - o).Dot(normal)), Math.Abs((c - o).Dot(normal)))));
                int v = own.AppendVertex(a);
                own.AppendVertex(b);
                own.AppendVertex(c);
                own.AppendTriangle(v, v + 1, v + 2);
            }
            if (height <= FlatTolerance * diagonal)
                return Kind.Open;
            double probe = Math.Max(ProbeDistance * diagonal, ProbeResolution * o.MaxAbs);
            if (probe > 0.01 * diagonal)
                return Kind.Closed;
            // the side of its largest triangle on which the part alone has solid. None: it encloses nothing. Whole input without solid there: the wall of a
            // hollow space. The part's own winding number tells the side, not its orientation: its pieces can be turned opposite ways
            if (tree == null)
                tree = new DMeshAABBTree3(mesh, true);
            var ownTree = new DMeshAABBTree3(own, true);
            Kind kind = Kind.Open;
            foreach (double side in new[] { -probe, probe }) {
                Vector3d p = o + side * normal;
                if (Math.Abs(ownTree.FastWindingNumber(p)) < 0.5)
                    continue;
                if (Math.Abs(tree.FastWindingNumber(p)) < 0.5)
                    return Kind.Hollow;
                kind = Kind.Closed;
            }
            return kind;
        }
    }
}
