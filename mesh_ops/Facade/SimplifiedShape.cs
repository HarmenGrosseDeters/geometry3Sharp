#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;
using gs;

namespace g3
{
    /// <summary>
    /// The hint that a simplified mesh has lost the shape of its input (#4686): a quick look at points of both meshes. Each distance is one at a real place, so the largest of them is
    /// never more than the true largest distance, and the hint is never given for a result that is closer than it says. It can miss a small spot
    /// </summary>
    internal static class SimplifiedShape
    {
        /// <summary> the hint is given above this share of the diagonal of the input's box </summary>
        internal const double WarnAbove = 0.02;
        /// <summary> the most points of a kind (vertices, triangle centres, edge middles) that are measured on each mesh </summary>
        internal const int MostPoints = 2000;

        /// <summary> the hint, or null </summary>
        internal static string? Warning(DMesh3 input, DMesh3 result)
        {
            // (of the triangles: a vertex that none uses may lie anywhere)
            double share = DistanceFound(input, result) / MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            if (!(share > WarnAbove))
                return null;
            return "Parts of the mesh have lost their shape: the result is at least " + (100 * share).ToString("F1", CultureInfo.InvariantCulture) +
                " % of the model's size away from the input at one place. Reduce it less to keep the shape.";
        }

        /// <summary> the largest distance from the measured points of each mesh to the other mesh, at most the Hausdorff distance </summary>
        internal static double DistanceFound(DMesh3 input, DMesh3 result)
        {
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return 0;
            double largest = 0;
            measure(input, result, ref largest);
            measure(result, input, ref largest);
            return largest;
        }

        static void measure(DMesh3 from, DMesh3 to, ref double largest)
        {
            var tree = new DMeshAABBTree3(to, true);
            foreach (Vector3d p in points(from)) {
                // (stops at the first triangle no farther than the largest distance so far)
                double sqr = double.MaxValue;
                if (tree.FindTriangleWithin(p, largest, ref sqr, out int tid) == false && tid != DMesh3.InvalidID)
                    largest = Math.Max(largest, Math.Sqrt(sqr));
            }
        }

        // one of each block of ids, at a scattered but fixed place in it: every n-th id would run in step with equal parts, and hit the same corner of each
        static IEnumerable<Vector3d> points(DMesh3 mesh)
        {
            int i = 0, step = step_for(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices()) {
                if (taken(i++, step) && mesh.GetVtxEdgeCount(vid) > 0)
                    yield return mesh.GetVertex(vid);
            }
            i = 0; step = step_for(mesh.TriangleCount);
            foreach (int tid in mesh.TriangleIndices()) {
                if (taken(i++, step))
                    yield return mesh.GetTriCentroid(tid);
            }
            i = 0; step = step_for(mesh.EdgeCount);
            foreach (int eid in mesh.EdgeIndices()) {
                if (taken(i++, step))
                    yield return mesh.GetEdgePoint(eid, 0.5);
            }
        }

        static bool taken(int i, int step)
        {
            uint scattered = unchecked((uint)(i / step) * 2654435769u);
            return i % step == (int)(((ulong)scattered * (ulong)step) >> 32);
        }

        static int step_for(int count) { return Math.Max(1, (count + MostPoints - 1) / MostPoints); }
    }
}
