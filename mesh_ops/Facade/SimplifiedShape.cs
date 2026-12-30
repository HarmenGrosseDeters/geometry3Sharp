#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;
using gs;

namespace g3
{
    /// <summary>
    /// Has a simplified mesh lost the shape of its input (#4686, #4520)? A quick look at points of both meshes, exact where that comes near the limit, and at the volume of the closed parts. Each distance is one at a real place, so the largest of them is
    /// never more than the true largest distance, and a result is never called lost that is closer than it says. It can miss a small spot
    /// </summary>
    internal sealed class SimplifiedShape
    {
        /// <summary> lost above this share of the diagonal of the input's box </summary>
        internal const double WarnAbove = 0.02;
        /// <summary> lost above this change of the volume of the closed parts together, as a share of it </summary>
        internal const double WarnVolumeAbove = 0.05;
        /// <summary> a volume below this share of the cubed diagonals of the closed parts' own boxes is that of sheets with two sides, and not measured </summary>
        internal const double LeastVolume = 1e-5;
        /// <summary> the most points of a kind (vertices, triangle centres, edge middles) that are measured on each mesh </summary>
        internal const int MostPoints = 2000;
        /// <summary> the points find at least this share of WarnAbove, and not more than it: measured exactly, up to MostSubdivisions </summary>
        internal const double MeasureExactlyAbove = 0.4;
        internal const int MostSubdivisions = 100000;

        readonly DMesh3 input;
        /// <summary> the volume of the closed parts of the input (VolumeOfParts); 0: not measured </summary>
        internal readonly double Volume;
        /// <summary> per triangle: does its part's volume count (1), count negative because it is stored inside out (-1), or not, because it is open (0)? </summary>
        internal readonly sbyte[] VolumeSign;
        DMeshAABBTree3? inputTree;
        /// <summary> of the box of the input's triangles (a vertex that none uses may lie anywhere) </summary>
        internal readonly double Diagonal;

        /// <summary> was the last result of Lost too far away (true), or lost only volume, or nothing (false)? </summary>
        internal bool FarAway { get; private set; }

        /// <summary> input: only read, and must not change </summary>
        internal SimplifiedShape(DMesh3 input)
        {
            this.input = input;
            Diagonal = MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            VolumeSign = new sbyte[input.MaxTriangleID];
            double volume = volume_of_parts(input, VolumeSign, out double boxes);
            Volume = volume > LeastVolume * boxes ? volume : 0;
        }

        /// <summary> the hint, or null </summary>
        internal static string? Warning(DMesh3 input, DMesh3 result) { return new SimplifiedShape(input).Lost(result); }

        /// <summary> what result has lost, in words, or null. Worth nothing after a cancel </summary>
        internal string? Lost(DMesh3 result, Func<bool>? cancelF = null) { return Lost(result, cancelF, out _); }

        /// <summary> excess: the distance or the change of the volume as a multiple of its limit, whichever is larger (above 1: lost) </summary>
        internal string? Lost(DMesh3 result, Func<bool>? cancelF, out double excess)
        {
            excess = 0;
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return null;
            double change = Volume > 0 ? VolumeOfParts(result) / Volume - 1 : 0;
            double share = DistanceTo(result, cancelF) / Diagonal;
            if (share > MeasureExactlyAbove * WarnAbove && share <= WarnAbove)
                share = Math.Max(share, exact_distance(result, cancelF) / Diagonal);
            FarAway = share > WarnAbove;
            excess = Math.Max(share / WarnAbove, Math.Abs(change) / WarnVolumeAbove);
            if (Math.Abs(change) > WarnVolumeAbove)
                return "Parts of the mesh have lost their shape: the volume of the result is " + (100 * Math.Abs(change)).ToString("F1", CultureInfo.InvariantCulture) +
                    " % " + (change < 0 ? "smaller" : "larger") + " than that of the input. Reduce it less to keep the shape.";
            if (!(share > WarnAbove))
                return null;
            return "Parts of the mesh have lost their shape: the result is at least " + (100 * share).ToString("F1", CultureInfo.InvariantCulture) +
                " % of the model's size away from the input at one place. Reduce it less to keep the shape.";
        }

        /// <summary> the sum over the closed parts of a mesh (0 if there are none), each counted positive: one that is stored inside out doesn't cancel another </summary>
        internal static double VolumeOfParts(DMesh3 mesh)
        {
            return volume_of_parts(mesh, null, out _);
        }

        // boxes: the sum of the cubed diagonals of the closed parts' boxes (not that of the mesh: small parts can lie far apart)
        static double volume_of_parts(DMesh3 mesh, sbyte[]? sign, out double boxes)
        {
            Vector3d centre = MeshRepairMetrics.TriangleBounds(mesh).Center;
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            double sum = 0;
            boxes = 0;
            foreach (MeshConnectedComponents.Component c in parts.Components) {
                if (is_closed(mesh, c.Indices, out AxisAlignedBox3d box) == false)
                    continue;
                double diagonal = box.DiagonalLength;
                boxes += diagonal * diagonal * diagonal;
                double volume = MeshMeasurements.VolumeArea(mesh, c.Indices, (vid) => mesh.GetVertex(vid) - centre).x;
                sum += Math.Abs(volume);
                if (sign != null) {
                    foreach (int tid in c.Indices)
                        sign[tid] = (sbyte)(volume < 0 ? -1 : 1);
                }
            }
            return sum;
        }

        static bool is_closed(DMesh3 mesh, int[] part, out AxisAlignedBox3d box)
        {
            box = AxisAlignedBox3d.Empty;
            foreach (int tid in part) {
                if (mesh.IsBoundaryTriangle(tid))
                    return false;
                Index3i tv = mesh.GetTriangle(tid);
                box.Contain(mesh.GetVertex(tv.a));
                box.Contain(mesh.GetVertex(tv.b));
                box.Contain(mesh.GetVertex(tv.c));
            }
            return true;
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

        // the lower end of an interval around the Hausdorff distance: a value at a real place too. The upper end can stay above the limit without being true
        double exact_distance(DMesh3 result, Func<bool>? cancelF)
        {
            var exact = new MeshHausdorffDistance(input, result) {
                SpatialA = inputTree, PatchBound = true, Tolerance = 0.02 * WarnAbove * Diagonal, MaxSubdivisions = MostSubdivisions
            };
            if (cancelF != null)
                exact.CancelF = cancelF;
            exact.Compute();
            return double.IsNaN(exact.LowerBound) ? 0 : exact.LowerBound;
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
