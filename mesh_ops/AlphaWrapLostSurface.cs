using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// How much of the surface of an input that one can see from outside a wrap closed over (MeshAlphaWrap.LostSurfaceShare). Points spread evenly over the area of the input; one is seen if a straight way
    /// out exists along one of a fixed set of directions, and lost if it is seen and farther than reach from the result.
    /// </summary>
    internal static class AlphaWrapLostSurface
    {
        internal const int Samples = 40000, NearStride = 32;
        internal static int Directions = 256, MaxFar = 2000;
        const int Chunk = 1024;

        /// <summary> per sample: 0 hidden, 1 seen, 2 seen in more directions only; and the distance to the result, MaxValue beyond reach </summary>
        internal static bool Sample(DMesh3 input, DMesh3 result, double reach, double lostFrom, WorkerTeam team, Func<bool> cancel, out byte[] seen, out double[] distance, out int[] weight)
        {
            seen = new byte[0]; distance = new double[0]; weight = new int[0];
            int n = input.TriangleCount;
            var ids = new int[n];
            var upTo = new double[n];
            double total = 0;
            int at = 0;
            foreach (int t in input.TriangleIndices()) {
                double a = input.GetTriArea(t);
                if (a > 0) total += a;
                ids[at] = t; upTo[at++] = total;
            }
            if (!(total > 0) || double.IsInfinity(total)) return true;
            double step = 1e-6 * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            var points = new Vector3d[Samples];
            int k = 0;
            for (int i = 0; i < Samples; ++i) {
                double target = (i + 0.5) / Samples * total;
                while (k + 1 < n && upTo[k] < target) ++k;
                // (the plane-filling sequence of the plastic number: even also over many small triangles)
                double u = Math.Sqrt(frac(0.5 + i * 0.7548776662466927)), v = frac(0.5 + i * 0.5698402909980532);
                Vector3d a = input.GetTriVertex(ids[k], 0), b = input.GetTriVertex(ids[k], 1), c = input.GetTriVertex(ids[k], 2);
                points[i] = (1 - u) * a + u * (1 - v) * b + u * v * c;
            }
            var resultTree = new DMeshAABBTree3(result, true);
            var d = new double[Samples];
            const int batches = (Samples + Chunk - 1) / Chunk;
            AlphaWrapVertexRounds.Run(team, batches, batch => {
                if (cancel()) return;
                int end = Math.Min(Samples, (batch + 1) * Chunk);
                for (int i = batch * Chunk; i < end; ++i) {
                    int near = resultTree.FindNearestTriangle(points[i], reach);
                    d[i] = near == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(MeshQueries.TriDistanceSqr(result, near, points[i]));
                }
            });
            if (cancel()) return false;
            // (which ones can be seen is the slow question for surface hidden inside: some of the samples stand for the others)
            int far = 0;
            foreach (double x in d) if (x > lostFrom) ++far;
            int farStride = (far + MaxFar - 1) / MaxFar, atFar = 0, atNear = 0;
            var asked = new List<int>();
            var w = new int[Samples];
            for (int i = 0; i < Samples; ++i) {
                int stride = d[i] > lostFrom ? farStride : NearStride;
                if ((d[i] > lostFrom ? atFar++ : atNear++) % stride != 0) continue;
                w[i] = stride;
                asked.Add(i);
            }
            var inputTree = new DMeshAABBTree3(input, true);
            Vector3d[] directions = sphere(Directions);
            var s = new byte[Samples];
            var blocks = new System.Threading.ThreadLocal<int[]>(() => new int[Directions]);
            const int part = 64;
            AlphaWrapVertexRounds.Run(team, (asked.Count + part - 1) / part, batch => {
                if (cancel()) return;
                int end = Math.Min(asked.Count, (batch + 1) * part);
                for (int k2 = batch * part; k2 < end; ++k2)
                    if (sees(input, inputTree, points[asked[k2]], step, directions, blocks.Value)) s[asked[k2]] = 1;
            });
            if (cancel()) return false;
            seen = s; distance = d; weight = w;
            return true;
        }

        static double frac(double x) { return x - Math.Floor(x); }

        // (a triangle that blocked this direction before is asked first: it mostly blocks the next point too. Any hit blocks, so the answer does not depend on it)
        static bool sees(DMesh3 mesh, DMeshAABBTree3 tree, Vector3d p, double step, Vector3d[] directions, int[] block)
        {
            for (int k = 0; k < directions.Length; ++k) {
                var ray = new Ray3d(p + step * directions[k], directions[k], true);
                if (block[k] > 0) {
                    Vector3d a = mesh.GetTriVertex(block[k] - 1, 0), b = mesh.GetTriVertex(block[k] - 1, 1), c = mesh.GetTriVertex(block[k] - 1, 2);
                    if (IntrRay3Triangle3.Intersects(ref ray, ref a, ref b, ref c, out _)) continue;
                }
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID) return true;
                block[k] = hit + 1;
            }
            return false;
        }

        // directions spread evenly over the sphere (Fibonacci lattice)
        static Vector3d[] sphere(int count)
        {
            var directions = new Vector3d[count];
            for (int i = 0; i < count; ++i) {
                int k = i * 157 % count;       // (far apart one after the other)
                double z = 1 - (2 * k + 1.0) / count, r = Math.Sqrt(1 - z * z), a = k * Math.PI * (3 - Math.Sqrt(5));
                directions[i] = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
            }
            return directions;
        }
    }
}
