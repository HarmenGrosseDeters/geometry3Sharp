using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MarkLostSurface: an inner space of the result that was open to the outside in the input (#4679)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the inner spaces of the result that could be looked into from outside in the input, eg an open cockpit or a through-hole that got a lid on each rim: whether the opening was meant
        /// is not known. Counted if the lid is at least SmallLossMarkShare of the input's surface. With one or more, ResultLosses has UnclearHollowSpace
        /// </summary>
        public int ClosedOpenings { get; private set; }

        void mark_closed_openings(DMesh3 given)
        {
            phase_timer.Restart();
            ClosedOpenings = MeshRepairClosedOpenings.Count(given, Mesh, CancelF);
            end_phase("closed_openings");
            if (ClosedOpenings > 0)
                ResultLosses |= Losses.UnclearHollowSpace;
        }
    }

    /// <summary> which inner spaces of a repaired mesh have a lid that the repair made, with an open way out behind it? </summary>
    internal static class MeshRepairClosedOpenings
    {
        /// <summary> a triangle of the result is made by the repair where its centre is farther than this share of the diagonal from the input </summary>
        internal const double Made = 1e-4;
        /// <summary> open: at least this share of the rays from the lid outward leaves without meeting the input. A space with a crack or a small hole in both walls has less </summary>
        internal const double OpenShare = 0.01;
        const int Points = 64, Rays = 128;

        /// <summary> 0 if cancelled </summary>
        internal static int Count(DMesh3 given, DMesh3 result, Func<bool> cancelF)
        {
            var parts = new MeshConnectedComponents(result);
            parts.FindConnectedT();
            if (parts.Count < 2 || given.TriangleCount == 0)
                return 0;
            DMeshAABBTree3 tree = null;
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength, least = MeshRobustRepair.SmallLossMarkShare * MeshMeasurements.AreaT(given, given.TriangleIndices());
            int count = 0;
            foreach (MeshConnectedComponents.Component part in parts) {
                if (cancelF != null && cancelF())
                    return 0;
                // (its lid can't be larger than the whole of it)
                if (MeshMeasurements.AreaT(result, part.Indices) < least || !(MeshMeasurements.VolumeArea(result, part.Indices, result.GetVertex).x < 0))
                    continue;
                tree = tree ?? new DMeshAABBTree3(given, true);
                var lid = new List<int>();
                double area = 0;
                foreach (int t in part.Indices)
                    if (tree.FindNearestTriangle(result.GetTriCentroid(t), Made * diagonal) == DMesh3.InvalidID) {
                        lid.Add(t);
                        area += result.GetTriArea(t);
                    }
                if (area >= least && is_open(tree, result, lid, area))
                    ++count;
            }
            return count;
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
