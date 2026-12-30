#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;
using gs;

namespace g3
{
    /// <summary>
    /// Has a simplified mesh lost the shape of its input (#4686, #4520)? A quick look at points of both meshes, and at the volume of a closed one. Each distance is one at a real place, so the largest of them is
    /// never more than the true largest distance, and a result is never called lost that is closer than it says. It can miss a small spot
    /// </summary>
    internal sealed class SimplifiedShape
    {
        /// <summary> lost above this share of the diagonal of the input's box </summary>
        internal const double WarnAbove = 0.02;
        /// <summary> lost above this change of the volume of a closed mesh, as a share of it </summary>
        internal const double WarnVolumeAbove = 0.05;
        /// <summary> a volume below this share of the diagonal's cube is that of a sheet with two sides, and not measured </summary>
        internal const double LeastVolume = 1e-5;
        /// <summary> the most points of a kind (vertices, triangle centres, edge middles) that are measured on each mesh </summary>
        internal const int MostPoints = 2000;

        readonly DMesh3 input;
        /// <summary> the volume of a closed input (VolumeOfParts); 0: not measured </summary>
        internal readonly double Volume;
        /// <summary> the vertices of the parts that are stored inside out, null if there are none </summary>
        internal readonly bool[]? InsideOut;
        DMeshAABBTree3? inputTree;
        /// <summary> of the box of the input's triangles (a vertex that none uses may lie anywhere) </summary>
        internal readonly double Diagonal;

        /// <summary> input: only read, and must not change </summary>
        internal SimplifiedShape(DMesh3 input)
        {
            this.input = input;
            Diagonal = MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            double volume = input.TriangleCount > 0 && input.IsClosed() ? volume_of_parts(input, ref InsideOut) : 0;
            Volume = volume > LeastVolume * Diagonal * Diagonal * Diagonal ? volume : 0;
        }

        /// <summary> the hint, or null </summary>
        internal static string? Warning(DMesh3 input, DMesh3 result) { return new SimplifiedShape(input).Lost(result); }

        /// <summary> what result has lost, in words, or null. Worth nothing after a cancel </summary>
        internal string? Lost(DMesh3 result, Func<bool>? cancelF = null)
        {
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return null;
            if (Volume > 0) {
                double change = VolumeOfParts(result) / Volume - 1;
                if (Math.Abs(change) > WarnVolumeAbove)
                    return "Parts of the mesh have lost their shape: the volume of the result is " + (100 * Math.Abs(change)).ToString("F1", CultureInfo.InvariantCulture) +
                        " % " + (change < 0 ? "smaller" : "larger") + " than that of the input. Reduce it less to keep the shape.";
            }
            double share = DistanceTo(result, cancelF) / Diagonal;
            if (!(share > WarnAbove))
                return null;
            return "Parts of the mesh have lost their shape: the result is at least " + (100 * share).ToString("F1", CultureInfo.InvariantCulture) +
                " % of the model's size away from the input at one place. Reduce it less to keep the shape.";
        }

        /// <summary> the sum over the parts of a closed mesh, each counted positive: one that is stored inside out doesn't cancel another </summary>
        internal static double VolumeOfParts(DMesh3 mesh)
        {
            bool[]? ignored = null;
            return volume_of_parts(mesh, ref ignored);
        }

        static double volume_of_parts(DMesh3 mesh, ref bool[]? insideOut)
        {
            Vector3d centre = MeshRepairMetrics.TriangleBounds(mesh).Center;
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            double sum = 0;
            foreach (MeshConnectedComponents.Component c in parts.Components) {
                double volume = MeshMeasurements.VolumeArea(mesh, c.Indices, (vid) => mesh.GetVertex(vid) - centre).x;
                sum += Math.Abs(volume);
                if (volume < 0) {
                    insideOut = insideOut ?? new bool[mesh.MaxVertexID];
                    foreach (int tid in c.Indices) {
                        Index3i tv = mesh.GetTriangle(tid);
                        insideOut[tv.a] = insideOut[tv.b] = insideOut[tv.c] = true;
                    }
                }
            }
            return sum;
        }

        /// <summary> the largest distance from the measured points of each mesh to the other mesh, at most the Hausdorff distance </summary>
        internal static double DistanceFound(DMesh3 input, DMesh3 result)
        {
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return 0;
            return new SimplifiedShape(input).DistanceTo(result);
        }

        /// <summary> as DistanceFound, from this input </summary>
        internal double DistanceTo(DMesh3 result, Func<bool>? cancelF = null)
        {
            double largest = 0;
            measure(input, new DMeshAABBTree3(result, true), ref largest, cancelF);
            inputTree = inputTree ?? new DMeshAABBTree3(input, true);
            measure(result, inputTree, ref largest, cancelF);
            return largest;
        }

        static void measure(DMesh3 from, DMeshAABBTree3 tree, ref double largest, Func<bool>? cancelF)
        {
            int i = 0;
            foreach (Vector3d p in points(from)) {
                if (cancelF != null && i++ % 64 == 0 && cancelF())
                    return;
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
