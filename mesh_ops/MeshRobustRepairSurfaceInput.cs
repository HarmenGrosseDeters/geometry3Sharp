using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// opt-in (default false, #3248): wrap a file that is mostly surfaces without thickness (a stage set, a room, a scanned terrain; see SurfaceInputSolidShare) as it is, instead of repairing it.
        /// Such a file has no solid that a repair could restore: Solidify keeps the places where two sheets happen to lie close, and loses the rest.
        /// The result is a closed solid around every surface of the file. IT ADDS THICKNESS: it lies about UsedSurfaceThickness (0.25 % of the diagonal) outside of the surfaces on every side, so a sheet
        /// becomes a plate of about twice that, and edges get slightly rough. OPENINGS AND GAPS UP TO ABOUT 2 % OF THE DIAGONAL CLOSE (twice alpha, which is a radius), and separate parts closer than that become one part. ResultLosses then has ThickenedSurface: do not take the result
        /// for the solid of the file, eg for its volume or in an exact boolean. A closed input, and one whose surface mostly bounds a solid, is repaired as without the option.
        /// If the wrap fails, or the sheets lie so far apart that the thickness would bury them (0.25 % of the whole scene is much for a sheet of a tenth of it), the repair goes on as without the option.
        /// The wrap encloses: a room or a hollow without an opening wider than about 2 % of the diagonal becomes solid.
        /// </summary>
        public bool WrapSurfaceInputs = false;
        /// <summary> WrapSurfaceInputs: a file is mostly surface if less than this share of its visible surface bounds a solid </summary>
        public const double SurfaceInputMaxSolidShare = 0.5;
        /// <summary> WrapSurfaceInputs: alpha (the radius of the ball that has to pass an opening) and offset of the wrap, as shares of the diagonal of the input's bounding box </summary>
        public const double SurfaceWrapAlpha = 0.01, SurfaceWrapOffset = 0.0025;
        /// <summary>
        /// WrapSurfaceInputs: the share (0 to 1) of the input's visible surface that bounds a solid: by the winding number (without its sign) at least 3/4 on one side and at most 1/4 on the other. An open sheet has about
        /// 1/2 on both sides. NaN if not measured (option off, or the input is closed)
        /// </summary>
        public double SurfaceInputSolidShare { get; private set; } = double.NaN;
        /// <summary> WrapSurfaceInputs: how far the result lies outside the surfaces of the input, in its units (the offset of the wrap; around a single sheet up to 1.5 times as far at some spots, and where surfaces meet or lie close, and the wrap bridges the corner or the gap, up to about 4 times); 0 if the result is no such wrap </summary>
        public double UsedSurfaceThickness { get; private set; }

        // WrapSurfaceInputs, in the working frame, before any repair: true with the wrap in Mesh. false: not such a file, no clean wrap, or cancelled
        bool wrap_surface_input()
        {
            DMesh3 given = Mesh;
            if (given.TriangleCount == 0 || given.IsClosed())
                return false;
            double share = SurfaceInputSolidShare = MeshRobustRepairSurfaceInput.SolidShare(given, CancelF);
            end_phase("surface.share");
            if (!(share < SurfaceInputMaxSolidShare) || CancelF())
                return false;
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            // (small sheets far apart: the thickness, a share of the whole scene, would bury them)
            if (!((SurfaceWrapAlpha + SurfaceWrapOffset) * diagonal <= WrapMaxResolutionShare * MeshRepairMetrics.LargestPartDiagonal(given)))
                return false;
            var wrap = new MeshAlphaWrap(given) { Alpha = SurfaceWrapAlpha * diagonal, Offset = SurfaceWrapOffset * diagonal, CancelF = CancelF, MaxThreads = WrapMaxThreads };
            wrap.Compute();
            end_phase("surface.wrap");
            if (CancelF() || wrap.Status != MeshAlphaWrap.WrapStatus.Success || wrap.Result == null || wrap.Result.TriangleCount == 0)
                return false;
            DMesh3 result = SimplifyAlphaWrap ? simplify_wrap(wrap.Result, wrap.UsedOffset, given) ?? wrap.Result : wrap.Result;
            end_phase("surface.simplify");
            if (CancelF() || not_clean_reason(result, CheckSelfIntersections) != "")
                return false;
            AlphaWrap = wrap;
            AlphaWrapTriangles = wrap.Result.TriangleCount;
            AlphaWrapCoarsening = wrap.AlphaCoarsening;
            AlphaWrapSimplified = result != wrap.Result;
            Mesh = result;
            ResultReason = "";
            ResultPath = ResultPaths.AlphaWrap;
            UsedAlphaWrap = true;
            UsedSurfaceThickness = wrap.UsedOffset;
            if (marks_lost_surface)
                mark_lost_surface(given, result);
            ResultLosses |= Losses.ThickenedSurface;
            if (MeasureLostArea)
                measure_lost_area(given, result);
            end_phase("surface.reports");
            return true;
        }
    }

    /// <summary> Is an input a solid, with holes perhaps, or only surfaces (MeshRobustRepair.WrapSurfaceInputs)? </summary>
    internal static class MeshRobustRepairSurfaceInput
    {
        const int Samples = 4096;
        const double Solid = 0.75, Empty = 0.25, Step = 1e-5;

        /// <summary> the share of the visible surface that bounds a solid, see MeshRobustRepair.SurfaceInputSolidShare. 0 for an input without area; NaN if cancelled </summary>
        internal static double SolidShare(DMesh3 given, Func<bool> cancelF)
        {
            // (the triangles of a file can be loose and turned any way; whole parts turned the wrong way do not matter here, as the winding number is read without its sign)
            DMesh3 m = weld(given);
            new MeshRepairOrientation(m).OrientComponents();
            Vector3d[] points, normals;
            if (sample(m, out points, out normals) == false)
                return 0;
            var tree = new DMeshAABBTree3(m, true);
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(m);
            tree.FastWindingNumber(box.Center);        // (builds its cache before the parallel queries)
            double step = Step * box.DiagonalLength;
            Vector3d[] rays = MeshRobustRepairWrapVolume.directions();
            var visible = new bool[points.Length];
            var bounds = new bool[points.Length];
            gParallel.ForEach(Interval1i.Range(points.Length), (i) => {
                if (cancelF != null && (i & 63) == 0 && cancelF())
                    return;
                foreach (Vector3d r in rays) {
                    // (from the side of the surface that the ray leaves to)
                    double side = r.Dot(normals[i]) < 0 ? -1 : 1;
                    if (tree.FindNearestHitTriangle(new Ray3d(points[i] + side * step * normals[i], r, true)) == DMesh3.InvalidID) {
                        visible[i] = true;
                        break;
                    }
                }
                if (visible[i] == false)
                    return;
                double a = Math.Abs(tree.FastWindingFor(points[i] + step * normals[i], Empty, Solid)), b = Math.Abs(tree.FastWindingFor(points[i] - step * normals[i], Empty, Solid));
                bounds[i] = Math.Min(a, b) <= Empty && Math.Max(a, b) >= Solid;
            });
            if (cancelF != null && cancelF())
                return double.NaN;
            int n = 0, of = 0;
            for (int i = 0; i < points.Length; ++i) {
                of += visible[i] ? 1 : 0;
                n += bounds[i] ? 1 : 0;
            }
            return of == 0 ? 0 : n / (double)of;
        }

        // joins triangles at equal positions, whatever their direction: a file repeats vertices where the texture jumps. A triangle that would be a third one at an edge stays loose.
        // One that is stored twice counts once: a copy that is turned (a face to be seen from both sides) would cancel the winding number of the solid that it bounds
        static DMesh3 weld(DMesh3 given)
        {
            var m = new DMesh3();
            var at = new Dictionary<Vector3d, int>();
            var known = new HashSet<Index3i>();
            Func<Vector3d, int> vertex = (p) => {
                int v;
                if (at.TryGetValue(p, out v) == false)
                    at[p] = v = m.AppendVertex(p);
                return v;
            };
            foreach (int t in given.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                given.GetTriVertices(t, ref a, ref b, ref c);
                if (a == b || b == c || c == a)
                    continue;
                Index3i tri = new Index3i(vertex(a), vertex(b), vertex(c)), sorted = tri;
                if (sorted.a > sorted.b) sorted = new Index3i(sorted.b, sorted.a, sorted.c);
                if (sorted.b > sorted.c) sorted = new Index3i(sorted.a, sorted.c, sorted.b);
                if (sorted.a > sorted.b) sorted = new Index3i(sorted.b, sorted.a, sorted.c);
                if (known.Add(sorted) == false)
                    continue;
                if (m.AppendTriangle(tri) < 0)
                    m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            return m;
        }

        // Samples points, evenly over the area
        static bool sample(DMesh3 m, out Vector3d[] points, out Vector3d[] normals)
        {
            points = normals = null;
            double total = 0;
            foreach (int t in m.TriangleIndices())
                total += m.GetTriArea(t);
            if (!(total > 0) || double.IsInfinity(total))
                return false;
            points = new Vector3d[Samples];
            normals = new Vector3d[Samples];
            var rnd = new Random(1);
            double sum = 0;
            int at = 0;
            foreach (int t in m.TriangleIndices()) {
                double area = m.GetTriArea(t);
                sum += area > 0 ? area : 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                for (; at < Samples && (at + 0.5) * total < sum * Samples; ++at) {
                    double u = rnd.NextDouble(), v = rnd.NextDouble();
                    if (u + v > 1) {
                        u = 1 - u;
                        v = 1 - v;
                    }
                    points[at] = a + u * (b - a) + v * (c - a);
                    normals[at] = m.GetTriNormal(t);
                }
            }
            Array.Resize(ref points, at);       // (the last sum can round below the total)
            Array.Resize(ref normals, at);
            return at > 0;
        }
    }
}
