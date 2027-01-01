using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MarkLostSurface: Losses.ThinNewWall where the repair made a thin wall that the input does not have (#4785)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the share (0 to 1; sampled) of the result's area that is a thin wall made by the repair: it lies farther than AddedSurfaceTolerance from every triangle of the input, and the other side of
        /// the result is nearer than that behind it. Above 0.15 %, ResultLosses has ThinNewWall. A lid on a thick body is new surface too, but not thin. NaN if not measured: for a result of the grid step (ResultPaths.Solidify),
        /// whose new surface has thin edges everywhere, for a wrap of the file as given (InputWrapReason), for a file passed through as it is, or if cancelled. The diagonal is that of the axis-parallel box, as for
        /// AddedSurfaceTolerance, so the share changes when the model is turned. The repair of the turned model can also make a smaller false wall, or none
        /// </summary>
        public double ThinNewWallShare { get; private set; } = double.NaN;

        // Losses.ThinNewWall above this share. Three real files are known to get false sheets: 0.25 % or more in every position tried in which the repair made them;
        // 880 other stored results, without those of the grid step, have at most 0.055 % (#4785)
        internal const double ThinNewWallMarkShare = 0.0015;

        // (after everything that asks ResultLosses for a decision: it only describes the result. A cancel ends the mark only)
        internal void mark_thin_new_walls(DMesh3 given)
        {
            phase_timer.Restart();
            ThinNewWallShare = MeshRepairThinNewWalls.Share(given, Mesh, AddedSurfaceTolerance * MeshRepairMetrics.TriangleBounds(given).DiagonalLength, CancelF);
            if (ThinNewWallShare > ThinNewWallMarkShare)
                ResultLosses |= Losses.ThinNewWall;
            end_phase("thin_new_walls");
        }
    }

    /// <summary> how much of a repaired mesh is a thin wall that its input does not have? </summary>
    internal static class MeshRepairThinNewWalls
    {
        const int Places = 40000;

        /// <summary>
        /// The share of Places places, spread evenly over the area of result, that lie farther than thickness from given and have another triangle of result nearer than that behind them. NaN if cancelled or without area
        /// </summary>
        internal static double Share(DMesh3 given, DMesh3 result, double thickness, Func<bool> cancelF)
        {
            double area = MeshMeasurements.AreaT(result, result.TriangleIndices()), passed = 0;
            if (!(area > 0) || given.TriangleCount == 0)
                return double.NaN;
            // (a triangle of the input is not new. After an exact repair these are most of them)
            bool[] same = new MeshRobustRepairLostArea.Unchanged(given, result).Of(result);
            DMeshAABBTree3 input = null, solid = null;
            var hits = new List<int>();
            int next = 0, thin = 0, asked = 0;
            foreach (int t in result.TriangleIndices()) {
                passed += result.GetTriArea(t);
                for (; next < Places && (next + 0.5) * area / Places < passed; ++next) {
                    if (same[t])
                        continue;
                    if ((asked++ & 255) == 0 && cancelF != null && cancelF())
                        return double.NaN;
                    // (a large triangle has many of the places: each at one of its own)
                    double u = Math.Sqrt((next * 0.7548776662466927 + 0.5) % 1), v = (next * 0.5698402909980532 + 0.5) % 1;
                    Vector3d p = result.GetTriBaryPoint(t, 1 - u, u * (1 - v), u * v);
                    input = input ?? new DMeshAABBTree3(given, true);
                    if (input.FindNearestTriangle(p, thickness) != DMesh3.InvalidID)
                        continue;
                    solid = solid ?? new DMeshAABBTree3(result, true);
                    hits.Clear();
                    solid.FindAllHitTriangles(new Ray3d(p, -result.GetTriNormal(t)), hits, thickness);
                    thin += hits.Exists(other => other != t) ? 1 : 0;
                }
            }
            return thin / (double)Places;
        }
    }
}
