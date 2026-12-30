using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MarkLostSurface: hollow spaces of the result that the input does not clearly have (#4679, #4698)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the hollow spaces of the result that the input does not clearly have; with one or more, ResultLosses has UnclearHollowSpace. Either the space could be looked into from outside
        /// and the repair closed the opening, eg an open cockpit, or a through-hole that got a lid on each rim (counted if the lid is at least SmallLossMarkShare of the input's surface). Or its wall runs outward
        /// like that of a solid, and it is hollow only because most of the shell around it runs inward, though not all: which of the two is turned wrong is not known
        /// </summary>
        public int DoubtfulHollowSpaces { get; private set; }

        void mark_doubtful_spaces(DMesh3 given)
        {
            phase_timer.Restart();
            DoubtfulHollowSpaces = MeshRepairDoubtfulSpaces.Count(given, Mesh, CancelF);
            end_phase("doubtful_spaces");
            if (DoubtfulHollowSpaces > 0)
                ResultLosses |= Losses.UnclearHollowSpace;
        }
    }

    /// <summary> which hollow spaces of a repaired mesh does its input not clearly have? </summary>
    internal static class MeshRepairDoubtfulSpaces
    {
        /// <summary> a triangle of the result is made by the repair where its centre is farther than this share of the diagonal from the input </summary>
        internal const double Made = 1e-4;
        /// <summary> open: at least this share of the rays from the lid outward leaves without meeting the input. A space with a crack or a small hole in both walls has less </summary>
        internal const double OpenShare = 0.01;
        /// <summary> a shell whose triangles run against each other: at least this share of its area runs against the rest </summary>
        internal const double MixedShare = 0.1;
        const int Points = 64, Rays = 128;

        /// <summary> 0 if cancelled </summary>
        internal static int Count(DMesh3 given, DMesh3 result, Func<bool> cancelF)
        {
            var parts = new MeshConnectedComponents(result);
            parts.FindConnectedT();
            if (parts.Count < 2 || given.TriangleCount == 0)
                return 0;
            DMeshAABBTree3 tree = null;
            double near = Made * MeshRepairMetrics.TriangleBounds(given).DiagonalLength, least = MeshRobustRepair.SmallLossMarkShare * MeshMeasurements.AreaT(given, given.TriangleIndices());
            var volume = new double[parts.Count];
            for (int k = 0; k < volume.Length; ++k)
                volume[k] = MeshMeasurements.VolumeArea(result, parts[k].Indices, result.GetVertex).x;
            var against = new double[parts.Count];      // (of the shells: the share of the area that runs against the input, once asked for)
            for (int k = 0; k < against.Length; ++k)
                against[k] = -1;
            int count = 0;
            for (int k = 0; k < parts.Count; ++k) {
                if (cancelF != null && cancelF())
                    return 0;
                // (its lid can't be larger than the whole of it)
                if (!(volume[k] < 0) || MeshMeasurements.AreaT(result, parts[k].Indices) < least)
                    continue;
                tree = tree ?? new DMeshAABBTree3(given, true);
                var lid = new List<int>();
                double turned = against_input(tree, result, parts[k].Indices, near, lid), area = MeshMeasurements.AreaT(result, lid);
                if (area >= least && is_open(tree, result, lid, area)) {
                    ++count;
                    continue;
                }
                if (turned < 1 - MixedShare)
                    continue;
                int around = shell_around(result, parts, volume, k);
                if (around < 0)
                    continue;
                if (against[around] < 0)
                    against[around] = against_input(tree, result, parts[around].Indices, near, null);
                if (against[around] > 0.5 && against[around] < 1 - MixedShare)
                    ++count;
            }
            return count;
        }

        // of the area of these triangles that lies on the input: the share that runs against it. made: gets those that lie farther from it
        static double against_input(DMeshAABBTree3 given, DMesh3 result, int[] triangles, double near, List<int> made)
        {
            double same = 0, turned = 0;
            foreach (int t in triangles) {
                int u = given.FindNearestTriangle(result.GetTriCentroid(t), near);
                if (u == DMesh3.InvalidID) {
                    made?.Add(t);
                    continue;
                }
                double cos = given.Mesh.GetTriNormal(u).Dot(result.GetTriNormal(t));
                if (cos > 0.9) same += result.GetTriArea(t);
                else if (cos < -0.9) turned += result.GetTriArea(t);
            }
            return turned > 0 ? turned / (same + turned) : 0;
        }

        // the smallest solid part around the hollow space k, or -1
        static int shell_around(DMesh3 result, MeshConnectedComponents parts, double[] volume, int k)
        {
            int best = -1;
            AxisAlignedBox3d inner = box_of(result, parts[k].Indices);
            for (int j = 0; j < parts.Count; ++j)
                if (volume[j] > -volume[k] && (best < 0 || volume[j] < volume[best]) && box_of(result, parts[j].Indices).Contains(inner))
                    best = j;
            return best;
        }
        static AxisAlignedBox3d box_of(DMesh3 mesh, int[] triangles)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (int t in triangles)
                box.Contain(mesh.GetTriBounds(t));
            return box;
        }

        // rays from points spread evenly over the lid, to the side of the result's solid: the way out that the lid closed
        static bool is_open(DMeshAABBTree3 given, DMesh3 result, List<int> lid, double area)
        {
            int free = 0, all = 0, next = 0;
            double passed = 0;
            foreach (int t in lid) {
                double size = result.GetTriArea(t);
                passed += size;
                // (a large triangle has several of the points: each at a place of its own)
                for (; next < Points && (next + 0.5) * area / Points < passed; ++next) {
                    double u = Math.Sqrt((next * 0.7548776662466927 + 0.5) % 1), v = (next * 0.5698402909980532 + 0.5) % 1;
                    Vector3d p = result.GetTriBaryPoint(t, 1 - u, u * (1 - v), u * v), outward = -result.GetTriNormal(t);
                    for (int i = 0; i < Rays; ++i) {
                        double z = 1 - (2 * i + 1) / (double)Rays, r = Math.Sqrt(1 - z * z), turn = i * 2.399963229728653;
                        var way = new Vector3d(r * Math.Cos(turn), r * Math.Sin(turn), z);
                        if (!(way.Dot(outward) > 0.05))
                            continue;
                        ++all;
                        free += given.FindNearestHitTriangle(new Ray3d(p, way)) == DMesh3.InvalidID ? 1 : 0;
                    }
                }
            }
            return all > 0 && free >= OpenShare * all;
        }
    }
}
