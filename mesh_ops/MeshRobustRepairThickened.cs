using System;
using g3;

namespace gs
{
    // MarkLostSurface: Losses.ThickenedSurface where the wrap or the grid step made a plate of a surface without thickness (#3838)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the share (0 to 1) of the input's area that is a surface without a solid on either side, eg a flat sheet, and has become a thin plate in the result: no closed result can keep it as it is.
        /// Above LostSurfaceMarkShare, ResultLosses has ThickenedSurface. NaN if not measured: only after a true Apply() whose result comes from the grid step or the alpha wrap, for an input that is not closed
        /// </summary>
        public double ThickenedSurfaceShare { get; private set; } = double.NaN;

        // in the working frame (a share does not depend on it). A cancel ends the mark only: the result is complete
        void mark_thickened_surface(DMesh3 given)
        {
            if (given.IsClosed())
                return;
            ThickenedSurfaceShare = MeshRobustRepairThickened.Share(given, Mesh, CancelF);
            if (ThickenedSurfaceShare > LostSurfaceMarkShare)
                ResultLosses |= Losses.ThickenedSurface;
            end_phase("thickened_surface");
        }
    }

    /// <summary> How much surface without thickness became a thin plate (MeshRobustRepair.ThickenedSurfaceShare)? </summary>
    internal static class MeshRobustRepairThickened
    {
        /// <summary> both sides of a plate lie within this share of the input's diagonal of the surface </summary>
        internal const double MaxThickness = 0.02;
        /// <summary> and the plate itself this near: the contour of a grid can run a little beside the surface </summary>
        internal const double Beside = 0.005;
        // (a wall that bounds a solid has a winding number near 1 on one side, without its sign; an open sheet about 1/2 on both)
        const double Solid = 0.75, Step = 1e-5;

        /// <summary> the share; 0 for an input without area, NaN if cancelled </summary>
        internal static double Share(DMesh3 given, DMesh3 result, Func<bool> cancelF, bool parallel = true)
        {
            DMesh3 m = MeshRobustRepairSurfaceInput.weld(given);
            new MeshRepairOrientation(m).OrientComponents();
            Vector3d[] points, normals;
            if (result.TriangleCount == 0 || MeshRobustRepairSurfaceInput.sample(m, out points, out normals) == false)
                return 0;
            var tree = new DMeshAABBTree3(m, true);
            var made = new DMeshAABBTree3(result, true);
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(m);
            double diagonal = box.DiagonalLength;
            tree.FastWindingNumber(box.Center);        // (builds its cache before the parallel queries)
            var plate = new bool[points.Length];
            Action<int> ask = (i) => {
                if (cancelF != null && (i & 63) == 0 && cancelF())
                    return;
                Vector3d n = normals[i];
                // (the plate first: most points have none, and the winding number costs more)
                plate[i] = in_plate(made, points[i], n, diagonal)
                    && Math.Abs(tree.FastWindingNumber(points[i] + Step * diagonal * n)) < Solid && Math.Abs(tree.FastWindingNumber(points[i] - Step * diagonal * n)) < Solid;
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(points.Length), ask);
            else
                for (int i = 0; i < points.Length; ++i)
                    ask(i);
            if (cancelF != null && cancelF())
                return double.NaN;
            int of = 0;
            foreach (bool p in plate)
                of += p ? 1 : 0;
            return of / (double)points.Length;
        }

        // along the normal, from outside: the result is entered and left again within MaxThickness on both sides of the point, and passes it no farther than Beside
        static bool in_plate(DMeshAABBTree3 made, Vector3d p, Vector3d n, double diagonal)
        {
            double far = MaxThickness * diagonal, beside = Beside * diagonal;
            double at = far, entered = double.NaN;
            // (a few layers at most lie within this distance; more is no plate to tell)
            for (int hits = 0; hits < 16; ++hits) {
                var ray = new Ray3d(p + at * n, -n, true);
                int t = made.FindNearestHitTriangle(ray);
                if (t == DMesh3.InvalidID)
                    return false;
                double d = MeshQueries.TriangleIntersection(made.Mesh, t, ray).RayParameter;
                double hit = at - d;
                if (!(hit >= -far))
                    return false;
                if (made.Mesh.GetTriNormal(t).Dot(n) > 0)
                    entered = hit;
                else if (entered >= -beside && hit <= beside)
                    return true;
                else if (hit < -beside)
                    return false;
                at = hit - Step * diagonal * 0.01;
            }
            return false;
        }
    }
}
