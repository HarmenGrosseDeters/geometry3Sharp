using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary> which inputs WrapInput wraps as they are </summary>
        public enum InputWraps
        {
            /// <summary> none </summary>
            None,
            /// <summary> files that are mostly surfaces without thickness (a stage set, a room, a scanned terrain; see SurfaceInputSolidShare), before any repair, and those of GridFilledSpaces </summary>
            SurfaceFiles,
            /// <summary> these, and every result that has lost surface or a body (OuterSurface, OpenSurface or Body in ResultLosses, measured for this also without MarkLostSurface), after the repair. Such a wrap can empty a solid that the repair had right, eg a scan with an open base </summary>
            SurfaceFilesAndFailures,
            /// <summary> (default) a file whose repair is refused, for any reason but NestingAmbiguous (#3248), so that a result of the repair is never replaced for it; and (#3759) one whose large open space the grid step (Solidify) has filled, eg the attic under a roof of single sheets: FilledSpaceShare above FilledSpaceLimit, measured for this
            /// also without MeasureFilledSpace. The second is taken only if the wrap fills none, fills no room that the repair kept, and leaves out at most 1 % of the solid (a smaller body with a crack can become hollow). Not with AlphaWrapFallback = false, which asks for no wrap </summary>
            GridFilledSpaces
        }
        /// <summary>
        /// Take the alpha wrap of the file as it is where a repair cannot work or did not (#3248). By default only where the repair is refused, or its grid step filled a large open space (GridFilledSpaces); None: never. InputWrapWarning is the text for the user. A file of surfaces has no solid that a repair could restore: Solidify keeps the
        /// places where two sheets happen to lie close, and loses the rest. The result is a closed solid around every surface of the file, NOT ITS REPAIR: every sheet becomes a plate of about twice
        /// UsedSurfaceThickness (0.033 % of the diagonal, too thin to print on most models), edges get rounded, OPENINGS AND GAPS UP TO ABOUT 0.7 % OF THE DIAGONAL CLOSE (twice alpha, which is a
        /// radius), a room or hollow without a wider opening becomes solid, and a body with a wider gap in its skin can become hollow. ResultLosses then has ThickenedSurface, and InputWrapReason says
        /// why the wrap was taken: do not take the result for the solid of the file, eg for its volume or in an exact boolean.
        /// A repair that ends clean and unmarked and filled no large space stays, bit for bit, as does the outcome where the wrap is not clean, or where the parts lie so far apart that alpha, a share of the whole scene, is
        /// large against them. A cancelled repair is not wrapped. A file whose inner shell can be a second body or the wall of a hollow space (NestingAmbiguous) stays refused by default: the wrap would fill it.
        /// AlphaWrapFallback = false turns off GridFilledSpaces, also as part of the other two; NewSurfaceFallback = false and RefuseOpenSurfaces do so for the wrap of a refused file. Of the other settings of the alpha wrap fallback only SimplifyAlphaWrap, WrapMaxThreads and the budget (WrapMaxEstimatedTriangles) apply (a budget can make the wrap coarser than the check of small parts far apart assumes). What the wrap fills or empties is asked where a failed repair led to it: HollowSpaceFilled, UnclearHollowSpace and EnclosedSpace in ResultLosses, HollowSpacesFilled; and
        /// ResultVolumeIoU is NaN. Time of the wrap (4 cores): 4 to 15 s on web files of 455,000 to 870,000
        /// triangles, up to 23 s on a busy machine; the simplification takes 3 to 9 s more.
        /// </summary>
        public InputWraps WrapInput = InputWraps.GridFilledSpaces;
        /// <summary> WrapInput: why the result is a wrap of the file as given: InputWrapSurfaceFile, InputWrapLostSurface, or the ResultReason of the refused repair. "" if it is none </summary>
        public string InputWrapReason { get; private set; } = "";
        /// <summary> InputWrapReason: the file is mostly surfaces without thickness </summary>
        public const string InputWrapSurfaceFile = "the file is mostly surfaces without thickness";
        /// <summary> InputWrapReason: the result of the repair had lost surface of the file </summary>
        public const string InputWrapLostSurface = "the repair lost surface of the file";
        /// <summary> InputWrapReason: the grid step of the repair had filled a large open space of the file </summary>
        public const string InputWrapFilledSpace = "the repair filled a large open space of the file";
        /// <summary> WrapInput: a result of the grid step with a larger FilledSpaceShare has filled an open space </summary>
        public const double FilledSpaceLimit = 0.001;
        /// <summary> WrapInput: a file is mostly surface if less than this share of its visible surface bounds a solid </summary>
        public const double SurfaceInputMaxSolidShare = 0.5;
        // alpha and offset of the wrap, shares of the diagonal. (fields and not constants for the tests only: a coarser wrap of the same shape takes a tenth of the time)
        internal double SurfaceWrapAlpha = 1.0 / 300, SurfaceWrapOffset = 1.0 / 3000;
        // the alpha of the quick try before a wrap in place of a grid result, in alphas of the wrap (coarse_wrap_empties); 0: no try
        internal double SurfaceWrapTry = 3;
        /// <summary>
        /// WrapInput: the share (0 to 1) of the input's visible surface that bounds a solid: by the winding number (without its sign) at least 3/4 on one side and at most 1/4 on the other. An open sheet has about
        /// 1/2 on both sides. NaN if not measured (WrapInput and RefuseOpenSurfaces off, or the input is closed)
        /// </summary>
        public double SurfaceInputSolidShare { get; private set; } = double.NaN;
        /// <summary>
        /// Refuse a file of surfaces without thickness instead of making a solid of it, for callers that need the solid of a real body (cracks and missing
        /// patches are fine). An input that is not closed and whose SurfaceInputSolidShare is below 0.5 is refused before any repair: Apply() false,
        /// ResultReason OpenSurfaceInput, ResultPath None, the mesh not repaired. A result that lacks open surfaces of the file or holds them as thin plates
        /// (OpenSurface or ThickenedSurface in ResultLosses, the latter also where a result of the grid step or the wrap has much more volume than the solids of the file; an exact one is only marked, NarrowSpace; else more than LostSurfaceMarkShare of the area; MarkLostSurface is taken as on), or has a part
        /// without thickness (at most a millionth of the diagonal: a sheet closed into a sliver), is refused too:
        /// Apply() false, ResultReason OpenSurfaceLost, the result in Mesh. That includes one small fin or sheet beside a solid. No wrap of the file as given
        /// is taken (WrapInput is taken as None). A closed input is not asked for its share. Default false
        /// </summary>
        public bool RefuseOpenSurfaces = false;
        /// <summary> RefuseOpenSurfaces: an input that is not closed is refused below this SurfaceInputSolidShare; above 0 and at most 1. A higher value refuses more, eg a box without its lid </summary>
        internal double MinSolidShare = SurfaceInputMaxSolidShare;
        /// <summary> ResultReason (RefuseOpenSurfaces): the file is mostly surfaces without thickness, and was not repaired </summary>
        public const string OpenSurfaceInput = "the file is mostly surfaces without thickness";
        /// <summary> ResultReason (RefuseOpenSurfaces): the result lacks open surfaces of the file, or holds them as thin plates </summary>
        public const string OpenSurfaceLost = "open surfaces of the file are lost or thickened in the result";

        // RefuseOpenSurfaces, in the working frame, before any repair. A cancel: true as well, the caller asks CancelF
        bool refuse_surface_input()
        {
            if (Mesh.TriangleCount == 0 || Mesh.IsClosed())
                return false;
            double share = SurfaceInputSolidShare = MeshRobustRepairSurfaceInput.SolidShare(Mesh, CancelF);
            end_phase("surface.share");
            if (CancelF())
                return true;
            if (!(share < MinSolidShare))
                return false;
            ResultReason = OpenSurfaceInput;
            return true;
        }

        // a sheet that is not quite flat can be closed into a solid of no volume, which no mark sees: a part whose thickness (twice its
        // volume by its area) is a millionth of its own diagonal or less
        internal static bool has_part_without_thickness(DMesh3 m)
        {
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            foreach (MeshConnectedComponents.Component part in parts) {
                // (about a vertex of the part: far from the origin the volume would be lost in the rounding)
                Vector3d o = m.GetVertex(m.GetTriangle(part.Indices[0]).a);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in part.Indices)
                    box.Contain(m.GetTriBounds(t));
                double limit = 1e-6 * box.DiagonalLength;
                Vector2d volumeArea = MeshMeasurements.VolumeArea(m, part.Indices, v => m.GetVertex(v) - o);
                if (!(2 * Math.Abs(volumeArea.x) > limit * volumeArea.y))
                    return true;
            }
            return false;
        }

        /// <summary> WrapInput: how far the result lies outside the surfaces of the input, in its units (the offset of the wrap; around a single sheet up to 1.5 times as far at some spots, and where surfaces meet or lie close, and the wrap bridges the corner or the gap, up to about 4 times); 0 if the result is no such wrap </summary>
        public double UsedSurfaceThickness { get; private set; }

        // (wrapOfFileFailed: any wrap of the file as given, for NextStep only)
        bool inputWrapFailed, wrapOfFileFailed;

        // WrapInput, in the working frame, before any repair: true with the wrap in Mesh. false: not such a file, no clean wrap, or cancelled
        bool wrap_surface_input()
        {
            DMesh3 given = Mesh;
            if (given.TriangleCount == 0 || given.IsClosed())
                return false;
            double share = SurfaceInputSolidShare = MeshRobustRepairSurfaceInput.SolidShare(given, CancelF);
            end_phase("surface.share");
            if (!(share < SurfaceInputMaxSolidShare) || CancelF())
                return false;
            MeshRobustRepair wrap = wrap_as_given(given);
            if (wrap == null) {
                inputWrapFailed = true;     // (the same wrap again after the repair would end the same)
                return false;
            }
            take_input_wrap(wrap, given, InputWrapSurfaceFile);
            return true;
        }

        // WrapInput = SurfaceFilesAndFailures, after the repair and the attempts of RepairLostSurface: true with the wrap in Mesh, else nothing has changed
        bool wrap_failed_input(DMesh3 given, bool repaired)
        {
            // (NarrowSpace alone is no lost surface, and a wrap would not open it)
            if ((repaired && (ResultLosses & (Losses.OuterSurface | Losses.OpenSurface | Losses.Body)) == 0) || given.TriangleCount == 0 || inputWrapFailed || CancelF())
                return false;
            MeshRobustRepair wrap = wrap_as_given(given);
            if (wrap == null)
                return false;
            WrapFaults faults = faults_of_wrap(given, welded_reading(given, CancelF, false, out _) ?? given, wrap.Mesh);
            if (CancelF())
                return false;
            bool unclear = ResultReason.Contains(NestingAmbiguous);
            take_input_wrap(wrap, given, repaired ? InputWrapLostSurface : ResultReason);
            name_faults(faults);
            if (unclear)
                ResultLosses |= Losses.UnclearHollowSpace;
            return true;
        }

        // WrapInput other than None, after a success: true with the wrap in Mesh, else nothing has changed. filledShare: of the result in Mesh, NaN if not asked
        bool wrap_filled_space(DMesh3 given, out double filledShare)
        {
            filledShare = double.NaN;
            if (ResultPath != ResultPaths.Solidify || given.TriangleCount == 0 || inputWrapFailed || CancelF())
                return false;
            filledShare = filled_space_share(given, Mesh, grid_cell());
            if (!(filledShare > FilledSpaceLimit))
                return false;
            resultTree = null;          // (the wrap needs the memory)
            DMesh3 reading = welded_reading(given, CancelF, false, out _) ?? given, oriented = OrientedReference(given) ?? given;
            List<DMesh3> parts = large_parts(reading);
            if (CancelF() || coarse_wrap_empties(given, oriented, parts))
                return false;
            MeshRobustRepair wrap = wrap_as_given(given);
            if (wrap == null)
                return false;
            double wrapShare = filled_space_share(given, wrap.Mesh);
            if (!(wrapShare <= FilledSpaceLimit) || CancelF())
                return false;
            // (a wrap goes in through a crack and empties the body behind it. The space under an open roof is no lost solid: it is closed in on one side)
            if (emptied_by(wrap.Mesh, given, oriented, parts) > MaxSolidLostByWrap || CancelF())
                return false;
            // (what the wrap cannot reach is solid in it: the hollow space of another body, which the grid keeps. It lies in the solid, so no mark for lost surface sees it)
            if (MeshRobustRepairHollows.HasInnerShell(reading)) {
                MeshRobustRepairHollows.Counts counts = MeshRobustRepairHollows.Count(reading, given, wrap.Mesh);
                if (counts.Filled - counts.Thin > HollowSpacesFilled - ThinHollowSpacesFilled)
                    return false;
            }
            // (a room with an opening narrower than the wrap's ball has no inner shell, and too few rays get out for the filled share)
            if (MeshRobustRepairWrapVolume.FilledShare(given, Mesh, wrap.Mesh) > MaxSpaceFilledByWrap || CancelF())
                return false;
            take_input_wrap(wrap, given, InputWrapFilledSpace);
            filledShare = wrapShare;
            return true;
        }
        // the share of the input's solid that a wrap leaves out, asked only where the input is closed in on nearly all sides
        static double emptied_by(DMesh3 wrap, DMesh3 given, DMesh3 oriented, List<DMesh3> parts)
        {
            return MeshRobustRepairWrapVolume.MissingShare(given, oriented, wrap, winding: MeshRobustRepairWrapVolume.SureWinding, parts: parts);
        }
        // A quick try before the wrap: one with SurfaceWrapTry times its alpha goes in through fewer openings and takes about a fifth of its time. If even that empties a body (twice the limit, for the noise
        // of the samples), the wrap would be refused for it, and is not made. false says nothing
        bool coarse_wrap_empties(DMesh3 given, DMesh3 oriented, List<DMesh3> parts)
        {
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (!(SurfaceWrapTry > 1) || wrap_fits(given, diagonal) == false)
                return false;
            phase_timer.Restart();
            MeshAlphaWrap coarse = wrap_of(given, diagonal, SurfaceWrapTry);
            bool empties = CancelF() == false && coarse.Status == MeshAlphaWrap.WrapStatus.Success && coarse.Result != null && coarse.Result.TriangleCount > 0
                && emptied_by(coarse.Result, given, oriented, parts) > 2 * MaxSolidLostByWrap;
            end_phase("surface.try");
            return empties;
        }
        // the connected parts of a mesh with at least 1 % of its area each (at most 100)
        static List<DMesh3> large_parts(DMesh3 m)
        {
            var parts = new List<DMesh3>();
            double all = MeshMeasurements.AreaT(m, m.TriangleIndices());
            var components = new MeshConnectedComponents(m);
            components.FindConnectedT();
            foreach (MeshConnectedComponents.Component c in components)
                if (c.Indices.Length > 3 && MeshMeasurements.AreaT(m, c.Indices) >= MaxSolidLostByWrap * all)
                    parts.Add(new DSubmesh3(m, c.Indices).SubMesh);
            return parts;
        }
        double grid_cell() { return ResultPath == ResultPaths.Solidify && Solidify != null ? Solidify.UsedCellSize * Solidify.RefineFactor : 0; }
        // (the noise of the samples, as in RepairLostSurface)
        internal const double MaxSolidLostByWrap = 0.01, MaxSpaceFilledByWrap = 0.01;

        // cell: of the grid that made the result, 0 for any other
        double filled_space_share(DMesh3 given, DMesh3 result, double cell = 0, DMeshAABBTree3 givenTree = null)
        {
            // (a clock of its own: the phase timer also holds the steps since the last phase)
            var own = System.Diagnostics.Stopwatch.StartNew();
            double share = MeshRobustRepairFilledOpenings.Share(given, result, CancelF, cell, givenTree, kept_tree(result));
            add_phase("filled_space", own.ElapsedMilliseconds);
            // (else the next phase counts this time again)
            phase_timer.Restart();
            return share;
        }

        // the wrap of a mesh as it is, simplified and checked, in an instance of its own. null: too coarse for its parts, not clean, or cancelled
        MeshRobustRepair wrap_as_given(DMesh3 given)
        {
            MeshRobustRepair wrap = clean_wrap_of(given);
            wrapOfFileFailed |= wrap == null;
            return wrap;
        }
        MeshRobustRepair clean_wrap_of(DMesh3 given)
        {
            // (the timer still runs from the last phase of this instance: the repair before may have run in copies, whose time is not the wrap's)
            phase_timer.Restart();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (wrap_fits(given, diagonal) == false)
                return null;
            MeshAlphaWrap wrap = wrap_of(given, diagonal, 1);
            end_phase("surface.wrap");
            if (CancelF() || wrap.Status != MeshAlphaWrap.WrapStatus.Success || wrap.Result == null || wrap.Result.TriangleCount == 0)
                return null;
            DMesh3 result = SimplifyAlphaWrap ? simplify_wrap(wrap.Result, wrap.UsedOffset, given) ?? wrap.Result : wrap.Result;
            end_phase("surface.simplify");
            if (CancelF() || not_clean_reason(result, CheckSelfIntersections) != "")
                return null;
            MeshRobustRepair c = cluster_instance(result);
            c.AlphaWrap = wrap;
            c.AlphaWrapTriangles = wrap.Result.TriangleCount;
            c.AlphaWrapCoarsening = wrap.AlphaCoarsening;
            c.AlphaWrapSimplified = result != wrap.Result;
            c.ResultReason = "";
            c.ResultPath = ResultPaths.AlphaWrap;
            c.UsedAlphaWrap = true;
            angle_stats(result, out c.AlphaWrapMinAngleDegrees, out c.AlphaWrapMaxAngleDegrees, out c.AlphaWrapShareAbove170);
            return c;
        }

        // (small parts far apart: alpha and the thickness, shares of the whole scene, would bury them)
        bool wrap_fits(DMesh3 given, double diagonal)
        {
            return (SurfaceWrapAlpha + SurfaceWrapOffset) * diagonal <= WrapMaxResolutionShare * MeshRepairMetrics.LargestPartDiagonal(given);
        }
        internal MeshAlphaWrap wrap_of(DMesh3 given, double diagonal, double coarser)
        {
            var wrap = new MeshAlphaWrap(given) { SkipNearFacets = false, Alpha = coarser * SurfaceWrapAlpha * diagonal, Offset = SurfaceWrapOffset * diagonal, CancelF = CancelF, MaxThreads = WrapMaxThreads,
                MaxEstimatedTriangles = WrapMaxEstimatedTriangles, MaxAlphaCoarsening = WrapMaxAlphaCoarsening, TwoPassBudget = WrapTwoPassBudget };
            wrap.Compute();
            return wrap;
        }

        void take_input_wrap(MeshRobustRepair wrap, DMesh3 given, string reason)
        {
            take_attempt(wrap);
            // (what describes the replaced repair and is not in take_attempt)
            AcceptedAsGiven = ResolvedOpenInput = HollowSpacesPutBack = TopologyChanged = false;
            HollowSpacesFilled = ThinHollowSpacesFilled = UnclearShellsFilled = WallsUnderAHole = DoubtfulHollowSpaces = 0;
            UnclearShellPoints = OtherFilledShellPoints = null;
            ThinComponentsRemoved = 0;
            ThinComponentsArea = 0;
            GenusBefore = GenusAfter = double.NaN;
            Clusters = NoClusters;
            ClusterStop = ClusterStops.None;
            LostSurfaceAttempt = LostSurfaceAttempts.None;
            LostParts = new LostPart[0];
            LostPartsSearched = false;
            ResultVolumeIoU = MeasuredVolumeIoU = ResultVolumeMissing = ResultVolumeExtra = double.NaN;       // (of a thicker solid, or of one where the file has none: it says nothing)
            UsedSurfaceThickness = wrap.AlphaWrap.UsedOffset;
            InputWrapReason = reason;
            if (marks_lost_surface)
                mark_lost_surface(given, Mesh);
            ResultLosses |= Losses.ThickenedSurface;
            if (MeasureLostArea) {
                // (NaN if cancelled: the result is complete without)
                UsedLostAreaTolerance = LostArea = LostAreaShare = LostAreaMaxDistance = LostOutsideArea = LostOutsideShare = double.NaN;
                LostTriangleIds = new List<int>();
                measure_lost_area(given, Mesh);
            }
            end_phase("surface.reports");
        }
    }

    /// <summary> Is an input a solid, with holes perhaps, or only surfaces (MeshRobustRepair.WrapInput)? </summary>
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
        internal static DMesh3 weld(DMesh3 given)
        {
            var m = DMesh3.WithoutNormals();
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
        internal static bool sample(DMesh3 m, out Vector3d[] points, out Vector3d[] normals) { return sample(m, out points, out normals, out _); }
        internal static bool sample(DMesh3 m, out Vector3d[] points, out Vector3d[] normals, out int[] triangles)
        {
            points = normals = null;
            triangles = null;
            double total = 0;
            foreach (int t in m.TriangleIndices())
                total += m.GetTriArea(t);
            if (!(total > 0) || double.IsInfinity(total))
                return false;
            points = new Vector3d[Samples];
            normals = new Vector3d[Samples];
            triangles = new int[Samples];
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
                    triangles[at] = t;
                }
            }
            Array.Resize(ref points, at);       // (the last sum can round below the total)
            Array.Resize(ref normals, at);
            Array.Resize(ref triangles, at);
            return at > 0;
        }
    }
}
