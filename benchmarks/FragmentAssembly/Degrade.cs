using System;
using System.Collections.Generic;
using g3;

namespace FragmentAssembly
{
    /// <summary>Turns an exact piece into a "found" one: own triangulation, worn edges, noise, random pose.</summary>
    static class Degrade
    {
        public static double EdgeLength = 0.015;

        /// <param name="scale">diagonal of the whole object; h, sigma and wear are in this unit</param>
        /// <returns>the new mesh in its random pose, and the motion that puts it back</returns>
        public static (DMesh3 mesh, Rigid home) Apply(DMesh3 piece, double scale, double sigma, double wear, Rng rng)
        {
            var mesh = new DMesh3();
            var map = new Dictionary<int, int>();
            var order = new List<int>(piece.TriangleIndices());
            for (int i = order.Count - 1; i > 0; --i) {
                int j = (int)(rng.Next() * (i + 1));
                (order[i], order[j]) = (order[j], order[i]);
            }
            foreach (int tid in order) {
                Index3i t = piece.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    if (!map.ContainsKey(t[k]))
                        map[t[k]] = mesh.AppendVertex(piece.GetVertex(t[k]));
                mesh.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }

            double h = scale * EdgeLength * (0.8 + 0.4 * rng.Next());
            var target = new DMesh3(mesh);
            var remesher = new Remesher(mesh);
            remesher.SetTargetEdgeLength(h);
            remesher.SmoothSpeedT = 0.5;
            remesher.SetProjectionTarget(new MeshProjectionTarget(target, new DMeshAABBTree3(target, true)));
            for (int i = 0; i < 25; ++i)
                remesher.BasicRemeshPass();
            mesh = new DMesh3(mesh, true);

            if (wear > 0)
                Wear(mesh, target, wear * scale, h);
            if (sigma > 0) {
                var normals = new Dictionary<int, Vector3d>();
                foreach (int v in mesh.VertexIndices())
                    normals[v] = MeshNormals.QuickCompute(mesh, v);
                foreach (var kv in normals)
                    mesh.SetVertex(kv.Key, mesh.GetVertex(kv.Key) + kv.Value * (sigma * scale * rng.Gauss()));
            }

            Rigid pose = rng.Pose(3 * scale);
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, pose.Map(mesh.GetVertex(v)));
            return (mesh, pose.Inverse());
        }

        // Laplacian smoothing of the band within "radius" of the sharp edges of the exact piece
        static void Wear(DMesh3 mesh, DMesh3 exact, double radius, double h)
        {
            var sharp = new List<Segment3d>();
            foreach (int eid in exact.EdgeIndices()) {
                Index2i t = exact.GetEdgeT(eid);
                if (t.b != DMesh3.InvalidID && exact.GetTriNormal(t.a).Dot(exact.GetTriNormal(t.b)) < 0.87) {
                    Index2i v = exact.GetEdgeV(eid);
                    sharp.Add(new Segment3d(exact.GetVertex(v.a), exact.GetVertex(v.b)));
                }
            }
            var band = new List<int>();
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                foreach (var s in sharp)
                    if (s.DistanceSquared(p) < radius * radius) { band.Add(v); break; }
            }
            int iterations = (int)Math.Ceiling(radius * radius / (h * h));
            var next = new Vector3d[band.Count];
            for (int it = 0; it < iterations; ++it) {
                for (int i = 0; i < band.Count; ++i) {
                    Vector3d sum = Vector3d.Zero;
                    int n = 0;
                    foreach (int o in mesh.VtxVerticesItr(band[i])) { sum += mesh.GetVertex(o); ++n; }
                    next[i] = sum / n;
                }
                for (int i = 0; i < band.Count; ++i)
                    mesh.SetVertex(band[i], next[i]);
            }
        }
    }
}
