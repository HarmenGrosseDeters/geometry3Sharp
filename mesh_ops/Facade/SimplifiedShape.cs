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
        /// <summary> lost above this change of the volume of a single closed part, as a share of it, if the part is large and solid enough to be seen: its box has at least
        /// LeastPartSize of the diagonal, and it fills at least LeastPartVolume of the cubed diagonal of its box </summary>
        internal const double WarnPartVolumeAbove = 0.25;
        internal const double LeastPartSize = 0.1, LeastPartVolume = 1e-3;
        /// <summary> a volume below this share of the cubed diagonals of the closed parts' own boxes is that of sheets with two sides, and not measured </summary>
        internal const double LeastVolume = 1e-5;
        /// <summary> the most points of a kind (vertices, triangle centres, edge middles) that are measured on each mesh </summary>
        internal const int MostPoints = 2000;
        /// <summary> the points find at least this share of WarnAbove, and not more than it: measured exactly, up to MostSubdivisions. Small on purpose: a result was 5.2 % off where the points found 0.8 % </summary>
        internal const double MeasureExactlyAbove = 0.02;
        internal const int MostSubdivisions = 100000;

        readonly DMesh3 input;
        /// <summary> the volume of the closed parts of the input (VolumeOfParts); 0: not measured </summary>
        internal readonly double Volume;
        /// <summary> per triangle: does its part's volume count (1), count negative because it is stored inside out (-1), or not, because it is open (0)? </summary>
        internal readonly sbyte[] VolumeSign;
        /// <summary> per triangle: the part whose volume is looked at by itself (WarnPartVolumeAbove), or -1; null if there are none </summary>
        internal int[]? PartOf { get; private set; }
        /// <summary> the volume of each of these parts </summary>
        internal double[] PartVolume { get { return partVolume.ToArray(); } }
        readonly List<double> partVolume = new List<double>();
        readonly List<Vector3d> partCentre = new List<Vector3d>();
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
            double boxes = 0;
            double volume = volume_of_parts(input, (part, box, partVolumeSigned) => {
                double diagonal = box.DiagonalLength, cube = diagonal * diagonal * diagonal, size = Math.Abs(partVolumeSigned);
                boxes += cube;
                foreach (int tid in part)
                    VolumeSign[tid] = (sbyte)(partVolumeSigned < 0 ? -1 : 1);
                if (diagonal < LeastPartSize * Diagonal || !(size > LeastPartVolume * cube))
                    return;
                if (PartOf == null) {
                    PartOf = new int[input.MaxTriangleID];
                    for (int i = 0; i < PartOf.Length; ++i)
                        PartOf[i] = -1;
                }
                foreach (int tid in part)
                    PartOf[tid] = partVolume.Count;
                partVolume.Add(size);
                partCentre.Add(box.Center);
            });
            Volume = volume > LeastVolume * boxes ? volume : 0;
        }

        /// <summary> the hint, or null </summary>
        internal static string? Warning(DMesh3 input, DMesh3 result) { return new SimplifiedShape(input).Lost(result, null, false, out _); }

        /// <summary> what result has lost, in words, or null. Worth nothing after a cancel. sameIds: result is the input after some collapses, so its triangles have kept their ids. Only then the parts are
        /// looked at one by one. excess: the distance or a change of volume as a multiple of its limit, whichever is largest (above 1: lost) </summary>
        internal string? Lost(DMesh3 result, Func<bool>? cancelF, bool sameIds, out double excess)
        {
            excess = 0;
            if (input.TriangleCount == 0 || result.TriangleCount == 0)
                return null;
            double change = Volume > 0 ? VolumeOfParts(result) / Volume - 1 : 0;
            double share = DistanceTo(result, cancelF) / Diagonal;
            if (share > MeasureExactlyAbove * WarnAbove && share <= WarnAbove)
                share = Math.Max(share, exact_distance(result, share, cancelF) / Diagonal);
            FarAway = share > WarnAbove;
            double part = 0;
            if (sameIds) {
                foreach (double c in PartChanges(result))
                    part = Math.Abs(c) > Math.Abs(part) ? c : part;
            }
            excess = Math.Max(share / WarnAbove, Math.Max(Math.Abs(change) / WarnVolumeAbove, Math.Abs(part) / WarnPartVolumeAbove));
            if (Math.Abs(change) > WarnVolumeAbove)
                return "Parts of the mesh have lost their shape: the volume of the result is " + (100 * Math.Abs(change)).ToString("F1", CultureInfo.InvariantCulture) +
                    " % " + (change < 0 ? "smaller" : "larger") + " than that of the input. Reduce it less to keep the shape.";
            if (Math.Abs(part) > WarnPartVolumeAbove)
                return "A part of the mesh has lost its shape: its volume is " + (100 * Math.Abs(part)).ToString("F1", CultureInfo.InvariantCulture) +
                    " % " + (part < 0 ? "smaller" : "larger") + " than in the input. Reduce it less to keep the shape.";
            if (!(share > WarnAbove))
                return null;
            return "Parts of the mesh have lost their shape: the result is at least " + (100 * share).ToString("F1", CultureInfo.InvariantCulture) +
                " % of the model's size away from the input at one place. Reduce it less to keep the shape.";
        }

        /// <summary> the sum over the closed parts of a mesh (0 if there are none), each counted positive: one that is stored inside out doesn't cancel another </summary>
        internal static double VolumeOfParts(DMesh3 mesh)
        {
            return volume_of_parts(mesh, null);
        }

        /// <summary> the change of the volume of each part of PartOf, as a share of it, in a mesh whose triangles have kept their ids </summary>
        internal double[] PartChanges(DMesh3 result)
        {
            double[] change = PartVolume;
            if (PartOf == null)
                return change;
            for (int i = 0; i < change.Length; ++i)
                change[i] = 0;
            foreach (int tid in result.TriangleIndices()) {
                int part = PartOf[tid];
                if (part < 0)
                    continue;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                result.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d centre = partCentre[part];
                change[part] += VolumeSign[tid] * (a - centre).Dot((b - centre).Cross(c - centre)) / 6;
            }
            for (int i = 0; i < change.Length; ++i)
                change[i] = change[i] / partVolume[i] - 1;
            return change;
        }

        /// <summary> the largest change of volume, of all parts together or of one, as a multiple of its limit (triangle ids as in PartChanges) </summary>
        internal double VolumeExcess(DMesh3 result)
        {
            double excess = Volume > 0 ? Math.Abs(VolumeOfParts(result) / Volume - 1) / WarnVolumeAbove : 0;
            foreach (double c in PartChanges(result))
                excess = Math.Max(excess, Math.Abs(c) / WarnPartVolumeAbove);
            return excess;
        }

        // found: called with each closed part, its box and its volume (negative: stored inside out)
        static double volume_of_parts(DMesh3 mesh, Action<int[], AxisAlignedBox3d, double>? found)
        {
            Vector3d centre = MeshRepairMetrics.TriangleBounds(mesh).Center;
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            double sum = 0;
            foreach (MeshConnectedComponents.Component c in parts.Components) {
                if (is_closed(mesh, c.Indices, out AxisAlignedBox3d box) == false)
                    continue;
                double volume = MeshMeasurements.VolumeArea(mesh, c.Indices, (vid) => mesh.GetVertex(vid) - centre).x;
                sum += Math.Abs(volume);
                if (found != null)
                    found(c.Indices, box, volume);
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
        double exact_distance(DMesh3 result, double found, Func<bool>? cancelF)
        {
            // coarse first, only until no place can be farther away than WarnAbove. Most results end here
            MeshHausdorffDistance exact = null!;
            foreach (double tolerance in new[] { 0.9 * (1 - found / WarnAbove), 0.02 }) {
                exact = new MeshHausdorffDistance(input, result) {
                    SpatialA = inputTree, PatchBound = true, Tolerance = Math.Max(tolerance, 0.02) * WarnAbove * Diagonal, MaxSubdivisions = MostSubdivisions
                };
                if (cancelF != null)
                    exact.CancelF = cancelF;
                exact.Compute();
                if (exact.Converged && exact.UpperBound <= WarnAbove * Diagonal)
                    break;
            }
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
