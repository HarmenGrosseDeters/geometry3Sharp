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
            // (a sheet stored as a front and a back that share their rim is closed too, but not once equal positions are joined)
            if (given.IsClosed() && MeshRobustRepairSurfaceInput.weld(given).IsClosed())
                return;
            // (the timer still runs from the last phase of this instance: the repair before may have run in copies, whose time is not the mark's)
            phase_timer.Restart();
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
        /// <summary> a connected part is a sheet where at least this share of its area bounds no solid. In the wall of a thin solid with holes only the places behind a hole do not </summary>
        internal const double SheetPart = 0.3;
        /// <summary> or, for a sheet joined to a solid, this share of the surface around the point: in its plane, within this share of the diagonal </summary>
        internal const double SheetAround = 0.8, Around = 0.05;
        // (a wall that bounds a solid has a winding number near 1 on one side, without its sign; an open sheet about 1/2 on both)
        const double Solid = 0.75, Step = 1e-5;

        /// <summary> the share; 0 for an input without area, NaN if cancelled </summary>
        internal static double Share(DMesh3 given, DMesh3 result, Func<bool> cancelF, bool parallel = true)
        {
            DMesh3 m = MeshRobustRepairSurfaceInput.weld(given);
            new MeshRepairOrientation(m).OrientComponents();
            Vector3d[] points, normals;
            int[] triangles;
            if (result.TriangleCount == 0 || MeshRobustRepairSurfaceInput.sample(m, out points, out normals, out triangles) == false)
                return 0;
            var tree = new DMeshAABBTree3(m, true);
            var made = new DMeshAABBTree3(result, true);
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(m);
            double diagonal = box.DiagonalLength;
            tree.FastWindingNumber(box.Center);        // (builds its cache before the parallel queries)
            var plate = new bool[points.Length];
            var sheet = new bool[points.Length];
            double step = Step * diagonal;
            Action<int> ask = (i) => {
                if (cancelF != null && (i & 63) == 0 && cancelF())
                    return;
                Vector3d n = normals[i];
                // (triangles too small for a normal have none)
                if (!(n.LengthSquared > 0.5))
                    return;
                if (Math.Abs(tree.FastWindingNumber(points[i] + step * n)) >= Solid || Math.Abs(tree.FastWindingNumber(points[i] - step * n)) >= Solid)
                    return;
                double front, back;
                plate[i] = in_plate(made, points[i], n, diagonal, out front, out back) && another_wall(tree, points[i], n, front, back, step) == false;
                sheet[i] = plate[i] || another_wall(tree, points[i], n, MaxThickness * diagonal, -MaxThickness * diagonal, step) == false;
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(points.Length), ask);
            else
                for (int i = 0; i < points.Length; ++i)
                    ask(i);
            if (cancelF != null && cancelF())
                return double.NaN;
            bool[] sheetPart = of_sheet_parts(m, triangles, sheet);
            int of = 0;
            for (int i = 0; i < points.Length; ++i)
                of += plate[i] && (sheetPart[i] || is_sheet_around(points, normals, sheet, i, diagonal)) ? 1 : 0;
            return of / (double)points.Length;
        }

        // for each point: is its connected part a sheet?
        static bool[] of_sheet_parts(DMesh3 m, int[] triangles, bool[] sheet)
        {
            var components = new MeshConnectedComponents(m);
            components.FindConnectedT();
            var part = new int[m.MaxTriangleID];
            for (int c = 0; c < components.Count; ++c) {
                foreach (int t in components[c].Indices)
                    part[t] = c;
            }
            var all = new int[components.Count];
            var sheets = new int[components.Count];
            for (int i = 0; i < triangles.Length; ++i) {
                ++all[part[triangles[i]]];
                sheets[part[triangles[i]]] += sheet[i] ? 1 : 0;
            }
            var res = new bool[triangles.Length];
            for (int i = 0; i < triangles.Length; ++i)
                res[i] = sheets[part[triangles[i]]] >= SheetPart * all[part[triangles[i]]];
            return res;
        }

        static bool is_sheet_around(Vector3d[] points, Vector3d[] normals, bool[] sheet, int i, double diagonal)
        {
            int near = 0, sheets = 0;
            double radius = Around * diagonal;
            for (int j = 0; j < points.Length; ++j) {
                Vector3d d = points[j] - points[i];
                if (d.LengthSquared <= radius * radius && Math.Abs(d.Dot(normals[i])) <= Beside * diagonal && Math.Abs(normals[i].Dot(normals[j])) > 0.7) {
                    ++near;
                    sheets += sheet[j] ? 1 : 0;
                }
            }
            return sheets >= SheetAround * near;
        }

        // a second wall of the input in the same plate: the two bound a thin solid. Beside a hole in one of them the winding number does not say so
        static bool another_wall(DMeshAABBTree3 tree, Vector3d p, Vector3d n, double front, double back, double step)
        {
            return (front > step && hits_within(tree, p + step * n, n, front - step)) || (back < -step && hits_within(tree, p - step * n, -n, -back - step));
        }

        static bool hits_within(DMeshAABBTree3 tree, Vector3d from, Vector3d along, double length)
        {
            var ray = new Ray3d(from, along, true);
            int t = tree.FindNearestHitTriangle(ray, length);
            return t != DMesh3.InvalidID && MeshQueries.TriangleIntersection(tree.Mesh, t, ray).RayParameter <= length;
        }

        // along the normal, from outside: the result is entered and left again within MaxThickness on both sides of the point, and passes it no farther than Beside
        static bool in_plate(DMeshAABBTree3 made, Vector3d p, Vector3d n, double diagonal, out double front, out double back)
        {
            front = back = 0;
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
                else if (entered >= -beside && hit <= beside) {
                    front = entered;
                    back = hit;
                    return true;
                }
                else if (hit < -beside)
                    return false;
                at = hit - Step * diagonal * 0.01;
            }
            return false;
        }
    }
}
