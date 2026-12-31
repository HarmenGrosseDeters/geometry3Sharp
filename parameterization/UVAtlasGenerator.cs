// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> outcome of UVAtlasGenerator </summary>
    public enum UVAtlasStatus
    {
        /// <summary> every chart is within the distortion limits, no overlaps </summary>
        Success = 0,
        /// <summary> no triangles or non-finite vertices </summary>
        InvalidMesh = 1,
        /// <summary> no overlaps, but some charts exceed the distortion limits (MaxCharts reached, or single charts that cannot be split) </summary>
        DistortionLimitExceeded = 2,
        /// <summary> no overlap-free layout was found (should not happen), or the packer refused (eg Padding 0 and every chart of zero size); the unpacked UVs are still returned, see Error </summary>
        Failed = 3,
        /// <summary> an invalid parameter (with Pack, Padding outside [0, UVPacker.MaxPadding)); nothing computed, see Error </summary>
        InvalidInput = 4,
        /// <summary> no overlaps and every chart is within the distortion limits, but fallback unfolding needed more charts than MaxCharts; the atlas is still returned, see Error </summary>
        ChartLimitExceeded = 5
    }


    /// <summary>
    /// Builds a UV atlas for an arbitrary mesh (closed or open, any genus, several components): seams or
    /// charts, a parameterization of each chart, packing into the unit square, all checked for overlaps with
    /// exact predicates.
    ///
    /// Per connected component, by Method:
    /// - Cones: BFF with cone singularities (ConeFlattening): one chart cut through automatically placed
    ///   cones. Falls back to Charts if the result overlaps itself.
    /// - Charts: chart segmentation by normals (MeshChartSegmentation), each chart cut into a disc if
    ///   needed (MeshDiscCut) and flattened with BFF (minimal area distortion).
    /// - SingleChart: the component cut into one disc (MeshDiscCut) and flattened with BFF.
    /// - Auto: Cones if that is overlap-free and within the distortion limits, otherwise Charts.
    /// A chart that overlaps itself, has inverted triangles or exceeds MaxAreaDistortion or
    /// MaxConformalDistortion is split in two (MeshChartSegmentation.SplitInTwo) and both parts are flattened
    /// again, while there are fewer than MaxCharts charts. A chart that still overlaps then gets the
    /// flip-free SLIM map (from the Tutte embedding), or the Tutte embedding itself, so the atlas is overlap-free.
    /// If the limit stops the splits with charts still over the distortion limits, on at most a quarter of a component's
    /// surface, a second pass is made for the component: the segmentation takes only half of its charts, and the rest
    /// goes to splitting the worst charts first (surface area times the excess over the limits). Its result replaces
    /// the first only if it has less surface over the limits. That is the only measure compared: the replacing atlas
    /// has no more surface over the limits, but can have more charts over them, higher mean distortion, less
    /// coverage, longer seams and triangles further from their chart's normal.
    /// Neighbouring injective non-point charts are then greedily merged in descending shared-border order while the
    /// union stays one injective disc, strictly reduces total seam length, keeps mean conformal and area distortion
    /// within min(user limit, 1.05) and min(user limit, 0.10), and keeps every triangle's conformal and area
    /// distortion within 1.5 and 0.50. When Pack is enabled in Auto or Charts mode and the mesh contains connected
    /// flat regions (&lt;= 0.1 deg, &gt; 0.1% area), a second flat-preserving candidate is also built and the better
    /// atlas is chosen by R2b+FRD (fewer float-rounding defects, within 10% estimated bilinear texture error, smallest
    /// cut flat-region area share, shortest visible seams).
    ///
    /// The result is a new mesh, AtlasMesh, with the input's triangles on vertices split along the seams
    /// (AtlasToInputVertex / AtlasToInputTriangle map back) and vertex UVs in [0,1]^2. The final checks
    /// (overlaps, inverted triangles, UV triangles of zero area on non-degenerate surface triangles) are exact on
    /// the double UVs. The UVs stored in AtlasMesh are rounded to float, which moves each by at most half an
    /// ulp; defects that only this rounding causes (tiny or sliver triangles) are counted in
    /// FloatRoundingDefects, and any remaining count is named in Error (not failed).
    /// Status says whether the limits are met; the input is not changed.
    /// </summary>
    public partial class UVAtlasGenerator
    {
        public enum Methods { Auto = 0, Charts = 1, Cones = 2, SingleChart = 3 }

        public DMesh3 Mesh;
        public Methods Method = Methods.Auto;
        /// <summary> limit per chart: area weighted mean of |log(area ratio)| up to the chart's scale </summary>
        public double MaxAreaDistortion = 0.25;
        /// <summary> limit per chart: area weighted mean of the conformal distortion s1/s2 (1 = conformal) </summary>
        public double MaxConformalDistortion = 1.2;
        /// <summary> charts: largest angle in degrees between a triangle normal and its chart normal </summary>
        public double MaxNormalAngle = 50;
        /// <summary>
        /// chart budget; every component gets at least one chart, so meshes with more components get more. It is a
        /// limit, not a target: charts are only added where the normals or the distortion limits ask for them. More
        /// charts mean longer seams and less coverage. At the default, DefaultMaxCharts, a computation that fails at the
        /// limit is tried once more with four times as many charts unless the mesh already has 4 * DefaultMaxCharts or
        /// more components (see ChartLimit). In Auto and Charts modes, if fallback unfolding of charts that cannot be
        /// cut, flattened injectively, or stayed squeezed above 1e6 conformal distortion needs more charts than
        /// Max(MaxCharts, ComponentCount), Status is ChartLimitExceeded (or DistortionLimitExceeded if charts are also
        /// over the distortion limits) and never Success
        /// </summary>
        public int MaxCharts = DefaultMaxCharts;

        /// <summary> the default of MaxCharts </summary>
        public const int DefaultMaxCharts = 1024;

        /// <summary>
        /// the chart limit of the result: MaxCharts, or 4 * DefaultMaxCharts where MaxCharts is the default, the atlas at it
        /// exceeded the distortion limits with the limit reached, at most a quarter of its charts were over them,
        /// ComponentCount was below 4 * DefaultMaxCharts, and the try with the higher limit was a Success (#4205, #4727).
        /// Where that try is skipped or fails too, the result at MaxCharts is kept
        /// </summary>
        public int ChartLimit;
        /// <summary> seams prefer sharp edges (MeshDiscCut.FeatureWeight) </summary>
        public double FeatureWeight = 1;
        /// <summary> cones: see ConeFlattening.MaxScaleFactor and MaxCones </summary>
        public double MaxConeScaleFactor = 0.2;
        public int MaxCones = 64;
        /// <summary>
        /// Auto only: abandon the cone attempt of a component once 12 cones are placed and the largest log scale factor is still
        /// above 6 * MaxConeScaleFactor (about 1.2): the cones would not reach the limits within MaxCones, and the attempt
        /// (up to MaxCones sparse factorizations) is discarded anyway. Measured on the 250-mesh Thingi10K selection: no
        /// accepted attempt is cut (the closest has a factor of 3.5 at 12 cones), 87 of 525 discarded attempts are, saving
        /// about 40 % of the discarded cone time. false: the attempt runs to its end (the result of Auto can differ only for a
        /// component whose cone result would have passed)
        /// </summary>
        public bool ConeEarlyStop = true;
        /// <summary> gap between charts in the unit square (UVPacker.Padding), in [0, UVPacker.MaxPadding) when Pack is set (else InvalidInput); with too many charts for the gap the packer lowers it (UVPacker.Padding); unused without Pack </summary>
        public double Padding = 0.005;
        /// <summary> false: no packing, each chart keeps its own UVs (charts overlap each other; Overlap only tests within charts) </summary>
        public bool Pack = true;

        public UVAtlasStatus Status = UVAtlasStatus.Success;
        /// <summary> why Status is not Success, or the count of leftover stored-float UV rounding defects on Success when FloatRoundingDefects &gt; 0; null on a clean Success </summary>
        public string Error;
        /// <summary> the input triangles, split along the seams, with vertex UVs </summary>
        public DMesh3 AtlasMesh;
        /// <summary> UV per vertex id of AtlasMesh </summary>
        public Vector2d[] UV;
        public int[] AtlasToInputVertex;
        public int[] AtlasToInputTriangle;
        /// <summary> chart index per triangle id of AtlasMesh </summary>
        public int[] TriangleChart;
        public int ChartCount;
        /// <summary> charts that exceed the distortion limits </summary>
        public int ChartsOverLimit;
        /// <summary> cone singularities used (Cones and Auto) </summary>
        public int ConeCount;
        /// <summary> connected components (through edges, after splitting bowtie vertices and inconsistently wound interior edges) </summary>
        public int ComponentCount;
        /// <summary> interior edges of the input whose two incident triangles traverse the edge in the same direction (split into seams before component and chart splitting) </summary>
        public int InconsistentWindingEdges { get; private set; }
        /// <summary> components flattened with cones </summary>
        public int ConeComponents;
        /// <summary> total length of the seams (input edges that became boundary edges); infinity if out of the double range </summary>
        public double SeamLength;
        /// <summary> UV triangles of zero area whose surface triangle is not degenerate (0 unless Status is Failed) </summary>
        public int CollapsedTriangleCount;
        /// <summary>
        /// with Pack = true, triangles whose UVs had exact zero area before packing (UVPacker.ZeroAreaInputTriangles, which includes collapsed triangles on non-degenerate surface triangles when Status is Failed);
        /// with Pack = false, Overlap.DegenerateTriangles minus CollapsedTriangleCount (excludes collapsed triangles)
        /// </summary>
        public int ZeroAreaInputTriangles;
        /// <summary>
        /// the same test of the UVs as stored in AtlasMesh (rounded to float). Rounding moves each UV by at most
        /// half a float ulp (6e-8 in the packed [0,1]^2; relative to the chart size with Pack = false), so its
        /// overlaps are at most that deep; they are reported, not failed.
        /// </summary>
        public UVOverlap StoredOverlap;
        /// <summary>
        /// overlapping pairs, inverted and collapsed triangles of the float UVs (StoredOverlap). With Status not
        /// Failed the double UVs have none, so these come from rounding tiny or sliver triangles (eg vertices
        /// 1e-7 apart). In Auto and Charts modes, up to two bounded repair passes try to remove them while staying
        /// within MaxCharts and at least 95 % of pre-repair coverage; any remaining defects are named with their
        /// count in Error
        /// </summary>
        public int FloatRoundingDefects;
        /// <summary>
        /// charts in the result produced by deterministic triangle-by-triangle greedy unfolding (or single-triangle
        /// splitting as the end of the line) when cutting, flattening, squeezed last-resort charts or accepted
        /// stored-float rounding repair used the fallback
        /// </summary>
        public int UnfoldedChartCount;
        /// <summary> exact overlap test of the final UVs (double, as in UV) </summary>
        public UVOverlap Overlap;
        /// <summary> distortion of the final UVs (charts scaled to their surface area), measured on the input times a power of two with
        /// edges of unit size: AreaScale is converted to the input's scale (0 or infinity if out of the double range); the
        /// scale-free measures are as at any scale; SymmetricDirichlet and ARAPEnergy, which depend on the scale, are those at unit scale </summary>
        public ParameterizationDistortion Distortion;
        /// <summary> fraction of the unit square covered (after packing) </summary>
        public double Coverage;
        /// <summary>
        /// the gap kept between the charts (their bounding rectangles for UVPacker, or exact Euclidean edge gap when
        /// UVOutlinePacker improves coverage) and to the border of the unit square after packing: at least Padding,
        /// within 1e-9 relative and the rounding of placing the charts, unless PaddingLowered; 0 without Pack or when
        /// packing failed
        /// </summary>
        public double AchievedPadding;
        /// <summary>
        /// the packer found no layout with Padding and lowered the gap to AchievedPadding. With rotation (UVPacker.AllowRotation, the
        /// default, which the generator uses) none exists: for N positive-area charts the gaps alone need at least
        /// (ceil(sqrt(N)) + 1) * Padding >= 1; without rotation, mixed chart sizes can be lowered although a layout exists. The
        /// layout is valid, but a caller that needs the gap (eg bleed for texture filtering) must check this
        /// </summary>
        public bool PaddingLowered;
        /// <summary> per chart: how it was flattened and its distortion </summary>
        public List<ChartInfo> Charts = new List<ChartInfo>();
        /// <summary> diagnostics: one entry per component for which the cone flattening was tried (Cones and Auto) </summary>
        public List<ConeAttempt> ConeAttempts = new List<ConeAttempt>();

        public class ConeAttempt
        {
            public int Triangles;
            /// <summary> cones placed; -1 if the flattening failed </summary>
            public int Cones;
            /// <summary> the cone chart was used </summary>
            public bool Accepted;
            public bool Injective, WithinLimits;
            /// <summary> ConeFlattening.EarlyStopped </summary>
            public bool StoppedEarly;
            public double Milliseconds;
            /// <summary> ConeFlattening.PlacementTrace </summary>
            public List<KeyValuePair<int, double>> Trace;
        }

        public class ChartInfo
        {
            public int Triangles;
            /// <summary> "cones", "bff", "lscm", "slim", "tutte", "unfold" or "point" (a chart of degenerate triangles only, all its UVs at one point) </summary>
            public string Method;
            public int Cones;
            public ParameterizationDistortion Distortion;
            public bool WithinLimits;
        }

        public UVAtlasGenerator(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        public bool Succeeded { get { return Status == UVAtlasStatus.Success; } }

        class Chart
        {
            public DMesh3 Disc;
            public Vector2d[] UV;           // by vertex id of Disc
            public int[] ToWorkV;           // vertex id of Disc -> vertex id of the work mesh
            public int[] ToWorkT;
            public ChartInfo Info = new ChartInfo();
            public bool Injective;
            public int SlimFailedAt;        // triangles of the last chart on its line of splits that SLIM could not help; 0: none
            public int SlimFailures;        // how many charts on that line it could not help
            public List<Chart> PreMergeLeaves; // original pre-merge charts (null if never merged); used to revert if final packed float UVs regress
        }

        DMesh3 work;
        int scaleExp;               // the unit scale: the atlas is computed on the input times 2^-scaleExp (see Compute)
        List<int[]> discToAtlasT;
        int[] workToV, workToT;
        List<Chart> charts;

        bool fail(UVAtlasStatus status, string error)
        {
            Status = status; Error = error;
            return false;
        }

        public bool Compute()
        {
            Retries = 0;
            bool limitReached;
            if (computeAtMaxCharts(out limitReached))
                return true;
            // Where most charts are over the limits, four times as many do not cure them either, and the try costs a
            // multiple of the time already spent (#4205). Where the component count already meets or exceeds RetryLimit,
            // every component would still get budget = 1 so retrying cannot split anything (#4727).
            if (Status != UVAtlasStatus.DistortionLimitExceeded || MaxCharts != RetryLimitFrom || Method == Methods.SingleChart
                || !limitReached || 4L * ChartsOverLimit > Math.Max(1, ChartCount - UnfoldedChartCount) || ComponentCount >= RetryLimit)
                return false;
            // a copy computes, so that a failure leaves the result at MaxCharts
            Retries++;
            var more = (UVAtlasGenerator)MemberwiseClone();
            more.MaxCharts = RetryLimit;
            more.isRetryRun = true;
            if (!more.compute(LocalFrom))
                return false;
            take(more);
            return true;
        }

        bool limitStopped;          // a component had charts over the limits with its share of MaxCharts used up
        bool isRetryRun;
        /// <summary> the value of MaxCharts that allows the try with more charts (tests lower it) </summary>
        internal int RetryLimitFrom = DefaultMaxCharts;
        /// <summary> the limit of that try (tests lower it) </summary>
        internal int RetryLimit = 4 * DefaultMaxCharts;
        /// <summary> number of retry attempts run by the last Compute() call (0 or 1; tests inspect it) </summary>
        internal int Retries;
        /// <summary> conformal distortion cutoff above which last-resort slim/tutte charts in splitCharts are unfolded instead (tests lower it) </summary>
        internal double MaxLastResortConformal = 1e6;
        /// <summary> minimum fraction of pre-repair coverage required to keep an optional stored-float rounding repair </summary>
        internal const double MinFloatRepairCoverageRatio = 0.95;
        /// <summary> maximum repair repack passes for double-precision defects (tests lower it) </summary>
        internal int MaxDoubleRepairPasses = 4;
        /// <summary> maximum repair repack passes for optional stored-float rounding defects (tests lower it) </summary>
        internal int MaxFloatRepairPasses = 2;
        /// <summary> cap on reported overlapping pairs passed to UVOverlap.Compute (tests lower it) </summary>
        internal int OverlapMaxReportedPairs = 64;
        /// <summary> number of repair repacks performed by the last Compute() call (tests inspect it) </summary>
        internal int RepairPasses;

        // the result of another computation on the same input
        internal void take(UVAtlasGenerator other)
        {
            Status = other.Status; Error = other.Error; AtlasMesh = other.AtlasMesh; UV = other.UV;
            AtlasToInputVertex = other.AtlasToInputVertex; AtlasToInputTriangle = other.AtlasToInputTriangle;
            TriangleChart = other.TriangleChart; ChartCount = other.ChartCount; ChartsOverLimit = other.ChartsOverLimit;
            ChartLimit = other.ChartLimit; ConeCount = other.ConeCount; ComponentCount = other.ComponentCount;
            InconsistentWindingEdges = other.InconsistentWindingEdges;
            ConeComponents = other.ConeComponents; SeamLength = other.SeamLength;
            CollapsedTriangleCount = other.CollapsedTriangleCount; ZeroAreaInputTriangles = other.ZeroAreaInputTriangles; StoredOverlap = other.StoredOverlap;
            FloatRoundingDefects = other.FloatRoundingDefects; UnfoldedChartCount = other.UnfoldedChartCount; RepairPasses = other.RepairPasses; Overlap = other.Overlap; Distortion = other.Distortion;
            Coverage = other.Coverage; AchievedPadding = other.AchievedPadding; PaddingLowered = other.PaddingLowered;
            Charts = other.Charts; ConeAttempts = other.ConeAttempts; SlimSkipped = other.SlimSkipped;
            DistanceSplits = other.DistanceSplits; AheadUsed = other.AheadUsed;
            UsedOutlinePacking = other.UsedOutlinePacking;
            MergedChartCount = other.MergedChartCount;
            SelectedCandidate = other.SelectedCandidate;
        }

        long globalUnfoldSteps;

        // the atlas with at most MaxCharts charts; limitReached: a computation used all of them
        bool computeAtMaxCharts(out bool limitReached)
        {
            limitReached = false;
            // Large components are segmented by local growing (#3452), which is faster but can need more charts for the
            // same limits. Where that does not give Success, everything is computed again with the whole mesh grown for
            // every chart: only successful atlases differ from that way.
            int localPasses = MeshChartSegmentation.LocalPasses;
            if (compute(LocalFrom))
                return true;
            limitReached = limitStopped;
            if (MeshChartSegmentation.LocalPasses == localPasses)
                return false;
            if (compute(int.MaxValue))
                return true;
            limitReached |= limitStopped;
            return false;
        }

        /// <summary> components of this many triangles or more are segmented by local growing (tests lower it) </summary>
        internal int LocalFrom = MeshChartSegmentation.LocalFrom;

        bool compute(int localFrom)
        {
            Status = UVAtlasStatus.Success; Error = null; AtlasMesh = null; UV = null; ChartLimit = MaxCharts; limitStopped = false;
            UsedOutlinePacking = false;
            MergedChartCount = 0;
            SelectedCandidate = null;
            globalUnfoldSteps = 0;
            ChartCount = ChartsOverLimit = ConeCount = ConeComponents = ComponentCount = InconsistentWindingEdges = CollapsedTriangleCount = ZeroAreaInputTriangles = FloatRoundingDefects = UnfoldedChartCount = RepairPasses = 0; SlimSkipped = DistanceSplits = 0; SeamLength = 0; Coverage = 0; AchievedPadding = 0; PaddingLowered = false;
            Charts = new List<ChartInfo>(); ConeAttempts = new List<ConeAttempt>();
            Overlap = null; Distortion = null; StoredOverlap = null;
            AtlasToInputVertex = AtlasToInputTriangle = TriangleChart = null;
            if (Pack && !(Padding >= 0 && Padding < UVPacker.MaxPadding))
                return fail(UVAtlasStatus.InvalidInput, "Padding must be in [0, " + UVPacker.MaxPadding.ToString(System.Globalization.CultureInfo.InvariantCulture) + "), is " + Padding.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
            if (Mesh.TriangleCount == 0)
                return fail(UVAtlasStatus.InvalidMesh, "mesh has no triangles");
            foreach (int vid in Mesh.VertexIndices()) {
                Vector3d p = Mesh.GetVertex(vid);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return fail(UVAtlasStatus.InvalidMesh, "vertex " + vid + " is not finite");
            }
            // Unit scale (#2084, as MeshGeodesicDistance and QuadRemesher): the atlas is computed on the input times 2^-scaleExp, the
            // exponent of its longest edge, so that the absolute thresholds of the flatteners and the packer act on edges of unit size
            // (at 1e300 or 1e-150 they collapsed the layout) and every power-of-two scale of an input gives the same UVs; assemble
            // puts the input positions back into AtlasMesh and scales SeamLength and the AreaScale of the distortions back.
            scaleExp = gs.IntrinsicTriangulation.EdgeExponent(Mesh);
            // a coordinate far beyond the edges (eg a triangle collapsed to a point, whose edges EdgeExponent does not see) must stay
            // below 2^500 at unit scale, so that its square is finite
            double maxCoord = 0;
            foreach (int vid in Mesh.VertexIndices()) {
                Vector3d p = Mesh.GetVertex(vid);
                maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
            }
            if (maxCoord > 0)
                scaleExp = Math.Max(scaleExp, MathUtil.FloorLog2(maxCoord) - 500);
            bool[] inconsistent = new bool[Mesh.MaxEdgeID];
            foreach (int eid in Mesh.EdgeIndices()) {
                if (MeshDiscCut.HasInconsistentWinding(Mesh, eid)) {
                    inconsistent[eid] = true;
                    InconsistentWindingEdges++;
                }
            }
            work = MeshDiscCut.SplitAlongEdges(Mesh, eid => inconsistent[eid], out workToV, out workToT);
            if (work == null)
                return fail(UVAtlasStatus.InvalidMesh, "could not split the bowtie vertices");
            if (scaleExp != 0)
                foreach (int vid in work.VertexIndices()) {
                    Vector3d p = work.GetVertex(vid);
                    work.SetVertex(vid, new Vector3d(ExactPoint3.ScaleB(p.x, -scaleExp), ExactPoint3.ScaleB(p.y, -scaleExp), ExactPoint3.ScaleB(p.z, -scaleExp)));
                }
            charts = new List<Chart>();

            List<List<int>> components = triangleComponents(work);
            ComponentCount = components.Count;
            double totalWorkArea = 0;
            foreach (int tid in work.TriangleIndices())
                totalWorkArea += work.GetTriArea(tid);

            if (CMode != null) return runConcept(components, totalWorkArea);
            if (Pack && UseTwoMapSelection && UseChartMerge && (Method == Methods.Auto || Method == Methods.Charts)) {
                return runWithTwoMapSelection(components, localFrom, totalWorkArea);
            }

            if (!buildStandardCharts(components, localFrom, totalWorkArea))
                return fail(UVAtlasStatus.Failed, Error);
            SelectedCandidate = "after";
            assemble(totalWorkArea, true, true);
            return Status == UVAtlasStatus.Success;
        }

        bool buildStandardCharts(List<List<int>> components, int localFrom, double totalWorkArea)
        {
            // the charts of the first pass of the components so far: the budget of a component does not depend on
            // whether an earlier one kept its second pass
            int firstPassCharts = 0;
            for (int ci = 0; ci < components.Count; ++ci) {
                List<int> comp = components[ci];
                int budget = Math.Max(1, MaxCharts - firstPassCharts - (components.Count - ci - 1));
                if (Method == Methods.SingleChart) {
                    string cutError;
                    Chart c = flattenDisc(comp, out cutError);
                    if (cutError != null) Error = cutError;
                    if (c == null)
                        return false;
                    if (!c.Injective) c = makeInjective(comp, c);
                    if (c == null)
                        return false;
                    charts.Add(c);
                    firstPassCharts++;
                    continue;
                }
                // the cone attempt of a large closed or open surface takes long, also where it is rejected: the segmentation
                // that the charts then start with is computed beside it, and abandoned where the cones are taken (#3452)
                using (SegmentAhead ahead = Method == Methods.Auto && comp.Count >= AheadFrom && Environment.ProcessorCount > 1
                    && !gParallel.SerialOnThisThread ? new SegmentAhead(this, comp, budget, localFrom) : null) {
                    if (Method == Methods.Cones || Method == Methods.Auto) {
                        var attempt = new ConeAttempt { Triangles = comp.Count };
                        var coneWatch = System.Diagnostics.Stopwatch.StartNew();
                        Chart c = flattenCones(comp, attempt);
                        attempt.Milliseconds = coneWatch.Elapsed.TotalMilliseconds;
                        ConeAttempts.Add(attempt);
                        if (c != null) { attempt.Injective = c.Injective; attempt.WithinLimits = c.Info.WithinLimits; }
                        if (c != null && c.Injective && (Method == Methods.Cones || c.Info.WithinLimits)) {
                            attempt.Accepted = true;
                            charts.Add(c);
                            ConeComponents++;
                            ConeCount += c.Info.Cones;
                            firstPassCharts++;
                            continue;
                        }
                    }
                    int used;
                    if (!flattenCharts(comp, budget, localFrom, ahead, totalWorkArea, out used, true))
                        return false;
                    firstPassCharts += used;
                }
            }
            return true;
        }


        /// <summary> components of this many triangles or more are segmented beside their cone attempt (tests lower it) </summary>
        internal int AheadFrom = MeshChartSegmentation.LocalFrom;
        /// <summary> for tests: the segmentations computed beside a cone attempt that the charts then used </summary>
        internal int AheadUsed;
        /// <summary> for tests: how many SLIM retries of charts that overlap without a fold were skipped </summary>
        internal int SlimSkipped;
        /// <summary> charts of up to this many triangles are always retried (tests lower it) </summary>
        internal int SlimRetryFloor = 20000;
        /// <summary> larger ones too, until SLIM has failed this many times on their line of splits </summary>
        internal int SlimRetryTries = 3;
        /// <summary> for tests: splits of overlapping charts by distance instead of by normals </summary>
        internal int DistanceSplits;
        /// <summary> only charts of more triangles than this are split by distance (tests lower it) </summary>
        internal int DistanceSplitFloor = 5000;
        /// <summary> and whose split by normals would leave under one triangle in this many on one side (tests lower it) </summary>
        internal int DistanceSplitShare = 500;
        /// <summary> for tests: runs on the second thread before its segmentation </summary>
        internal Action AheadStarted;
        /// <summary> internal switch for A/B benchmarks (no public user option) </summary>
        internal bool UseOutlinePacking = true;
        /// <summary> internal diagnostic: true when the last Compute() used UVOutlinePacker </summary>
        internal bool UsedOutlinePacking;
        /// <summary> internal switch for A/B benchmarks and tests (no public user option) </summary>
        internal bool UseChartMerge = true;
        /// <summary> internal switch for testing the real-place float-rounding merge guard </summary>
        internal bool UseMergeFloatGuard = true;
        /// <summary> internal switch for testing the area-derived scale-cap merge guard </summary>
        internal bool UseMergeScaleGuard = true;
        /// <summary> internal cap on merged chart MeanConformal (clamped to MaxConformalDistortion) </summary>
        internal double MergeMaxConformal = 1.05;
        /// <summary> internal cap on merged chart MeanAreaDistortion (clamped to MaxAreaDistortion) </summary>
        internal double MergeMaxArea = 0.10;
        /// <summary> internal switch for per-chart max conformal/area distortion guard inside mergeCharts </summary>
        internal bool UseMergeTriDistortionGuard = true;
        /// <summary> internal cap on any triangle's conformal distortion s1/s2 inside a merged chart </summary>
        internal double MergeMaxTriConformal = 1.5;
        /// <summary> internal cap on any triangle's |log(area ratio)| inside a merged chart </summary>
        internal double MergeMaxTriArea = 0.50;
        /// <summary> internal switch for 2-map(flatMerge, after) selection under R2b+FRD </summary>
        internal bool UseTwoMapSelection = true;
        /// <summary> internal diagnostic: winning candidate ("after", "flatMerge", or "fallback") </summary>
        internal string SelectedCandidate;
        /// <summary> internal test hook: forces the named candidate ("after" or "flatMerge") to be treated as failed </summary>
        internal Func<string, bool> ForceCandidateFailureForTest;
        /// <summary> internal diagnostic: number of neighbouring chart pairs merged in the last Compute() </summary>
        internal int MergedChartCount;

        // the first segmentation of a component's charts, on another thread: a function of the mesh (only read) and its
        // arguments, so the result is that of the call it replaces, whatever the threads do
        sealed class SegmentAhead : IDisposable
        {
            readonly UVAtlasGenerator gen;
            readonly System.Threading.Tasks.Task task;
            volatile bool abandoned;
            int[] labels;
            MeshChartSegmentation.State saved;
            int count, localPasses;

            internal SegmentAhead(UVAtlasGenerator gen, List<int> comp, int budget, int localFrom)
            {
                this.gen = gen;
                task = System.Threading.Tasks.Task.Factory.StartNew(() => {
                    gen.AheadStarted?.Invoke();
                    int before = MeshChartSegmentation.LocalPasses;
                    count = gen.firstSegmentation(comp, budget, localFrom, () => abandoned, out labels, out saved);
                    localPasses = MeshChartSegmentation.LocalPasses - before;
                }, System.Threading.CancellationToken.None, System.Threading.Tasks.TaskCreationOptions.LongRunning,
                    System.Threading.Tasks.TaskScheduler.Default);
            }

            internal int Take(out int[] labels, out MeshChartSegmentation.State saved)
            {
                task.GetAwaiter().GetResult();      // (an exception as the call itself would throw it)
                // Compute asks the calling thread's count whether local growing was used
                MeshChartSegmentation.LocalPasses += localPasses;
                gen.AheadUsed++;
                labels = this.labels;
                saved = this.saved;
                return count;
            }

            // where the charts were not asked for, their segmentation ends after its current pass; its errors do not matter
            public void Dispose()
            {
                abandoned = true;
                try { task.Wait(); }
                catch (AggregateException) { }
                task.Dispose();
            }
        }

        // a second pass is run only if at most this share of the component's surface is over the limits after the first
        const double SecondPassShare = 0.25;

        // the charts of a component; used: the number of charts of the first pass
        bool flattenCharts(List<int> comp, int budget, int localFrom, SegmentAhead ahead, double totalWorkArea, out int used, bool mergeAfter = true)
        {
            // the segmentation of the second pass is the first one stopped at half: it is resumed from there
            MeshChartSegmentation.State half0 = null;
            int[] labels;
            var swG = System.Diagnostics.Stopwatch.StartNew();
            int n = ahead != null ? ahead.Take(out labels, out half0) : firstSegmentation(comp, budget, localFrom, null, out labels, out half0);
            tick("divide " + MaxNormalAngle, swG);
            List<Chart> result = splitCharts(comp, budget, false, n, labels);
            used = 0;
            if (result == null)
                return false;
            used = result.Count;
            double over = areaOverLimits(result);
            // (a later pass can end with fewer charts than the budget, and so can a component whose share of it is used up)
            if (over > 0 && used >= budget)
                limitStopped = true;
            // where the limit stopped the splits, a second pass leaves half of the budget to them. Where most of the
            // surface is over the limits it cannot close the gap, at several times the work of the first
            if (over > 0 && used >= budget && budget > 1 && over <= SecondPassShare * areaOf(comp)) {
                string error = Error;
                MeshChartSegmentation.State unused;
                double maxAngle;
                int m = MeshChartSegmentation.Segment(work, comp, MaxNormalAngle, budget - budget / 2, 0.1, 4, 1, out labels, out maxAngle,
                    half0, 0, out unused, localFrom);
                List<Chart> half = splitCharts(comp, budget, true, m, labels);
                if (half != null && areaOverLimits(half) < over)
                    result = half;
                Error = error;
            }
            if (mergeAfter && UseChartMerge && result.Count > 1) {
                result = mergeCharts(result, totalWorkArea);
                used = result.Count;
            }
            charts.AddRange(result);
            return true;
        }

        // the segmentation that a component's charts start with (the second pass is resumed from the state saved at half)
        int firstSegmentation(List<int> comp, int budget, int localFrom, Func<bool> abandon, out int[] labels,
            out MeshChartSegmentation.State half)
        {
            double maxAngle;
            return MeshChartSegmentation.Segment(work, comp, MaxNormalAngle, budget, 0.1, 4, 1, out labels, out maxAngle,
                null, budget - budget / 2, out half, localFrom, abandon);
        }

        // the n charts of a segmentation, each flattened; then charts over the limits split while there are fewer than
        // budget, the worst first or breadth first. null if a chart has no injective flattening
        List<Chart> splitCharts(List<int> comp, int budget, bool worstFirst, int n, int[] labels)
        {
            var regions = new List<int>[n];
            for (int k = 0; k < n; ++k) regions[k] = new List<int>();
            for (int i = 0; i < comp.Count; ++i) regions[labels[i]].Add(comp[i]);

            // a chart, its region, and its place in the tree of splits: the initial chart it came from, then one step
            // per split
            var leaves = new List<(List<int> Region, Chart Chart, string Path)>();
            // (-priority, place in the tree, index into leaves) of the charts over the limits
            var open = new SortedSet<(double Key, string Path, int Index)>(Comparer<(double Key, string Path, int Index)>.Create(
                (x, y) => x.Key != y.Key ? x.Key.CompareTo(y.Key) : compareInTree(x.Path, y.Path)));
            Action<List<int>, Chart, string, int> add = (region, c, path, at) => {
                if (at == leaves.Count) leaves.Add((region, c, path)); else leaves[at] = (region, c, path);
                if (c == null || !c.Info.WithinLimits)
                    open.Add((worstFirst ? -splitPriority(region, c) : 0, path, at));
            };
            var initial = new List<List<int>>(n);
            foreach (var r in regions)
                if (r.Count > 0)
                    initial.Add(r);
            Chart[] flat = flattenAll(initial);
            for (int k = 0; k < flat.Length; ++k)
                add(initial[k], flat[k], k.ToString("D10", System.Globalization.CultureInfo.InvariantCulture), k);

            while (open.Count > 0 && leaves.Count < budget) {
                var next = open.Min;
                open.Remove(next);
                List<int> region = leaves[next.Index].Region;
                if (region.Count <= 1)
                    continue;
                int[] split;
                if (MeshChartSegmentation.SplitInTwo(work, region, 0.1, out split) != 2)
                    continue;
                var a = new List<int>(); var b = new List<int>();
                for (int i = 0; i < region.Count; ++i) (split[i] == 0 ? a : b).Add(region[i]);
                Chart parent = leaves[next.Index].Chart;
                Chart[] halves = flattenAll(new List<List<int>> { a, b }, parent);
                // The normals of a chart that only overlaps itself can differ on a few triangles only. Where taking
                // those off does not cure the large rest, split after split takes a few more off it: cut the chart
                // into two parts far apart instead (#4205)
                Chart rest = halves[a.Count > b.Count ? 0 : 1];
                if (parent != null && !parent.Injective && overlapsOnly(parent) && (rest == null || !rest.Injective)
                    && splitByDistanceInstead(region.Count, Math.Min(a.Count, b.Count), leaves.Count, budget)) {
                    splitByDistance(region, out a, out b);
                    ++DistanceSplits;
                    halves = flattenAll(new List<List<int>> { a, b }, parent);
                }
                add(a, halves[0], next.Path + "0", next.Index);
                add(b, halves[1], next.Path + "1", leaves.Count);
            }

            // by number of splits, then by place in the tree: the order does not depend on which chart was split first
            leaves.Sort((x, y) => compareInTree(x.Path, y.Path));
            var result = new List<Chart>(leaves.Count);
            foreach (var leaf in leaves) {
                Chart c = leaf.Chart;
                if (c == null || !c.Injective)
                    c = makeInjective(leaf.Region, c, rejectSqueezed: true);
                if (c == null) {
                    result.AddRange(unfoldToCharts(leaf.Region, ref globalUnfoldSteps));
                    Error = null;
                    continue;
                }
                result.Add(c);
            }
            return result;
        }

        /// <summary> whether a large overlapping chart, whose split by normals left only `smaller` triangles (under one in
        /// 500) on one side, is split by distance: only while most of the chart budget is free, else halves that still
        /// overlap use up the limit </summary>
        internal bool splitByDistanceInstead(int triangles, int smaller, int charts, int budget)
        {
            return triangles > DistanceSplitFloor && (long)DistanceSplitShare * smaller < triangles && budget >= 256 && 4L * charts < budget;
        }

        // two connected parts of a connected region: every triangle goes to the nearer (in steps over edges) of two
        // triangles far apart
        void splitByDistance(List<int> region, out List<int> a, out List<int> b)
        {
            var side = new Dictionary<int, int>(region.Count);
            var queue = new Queue<int>();
            Func<int, int, int> grow = (first, second) => {
                foreach (int t in region) side[t] = -1;
                queue.Clear();
                side[first] = 0; queue.Enqueue(first);
                if (second >= 0) { side[second] = 1; queue.Enqueue(second); }
                int last = first;
                while (queue.Count > 0) {
                    last = queue.Dequeue();
                    Index3i neighbours = work.GetTriNeighbourTris(last);
                    for (int j = 0; j < 3; ++j) {
                        int s;
                        if (side.TryGetValue(neighbours[j], out s) && s < 0) {
                            side[neighbours[j]] = side[last];
                            queue.Enqueue(neighbours[j]);
                        }
                    }
                }
                return last;
            };
            int from = grow(region[0], -1);
            grow(from, grow(from, -1));
            a = new List<int>(); b = new List<int>();
            foreach (int t in region) (side[t] == 0 ? a : b).Add(t);
        }

        static int compareInTree(string x, string y)
        {
            return x.Length != y.Length ? x.Length.CompareTo(y.Length) : string.CompareOrdinal(x, y);
        }

        double areaOverLimits(List<Chart> atlasCharts)
        {
            double sum = 0;
            foreach (Chart c in atlasCharts)
                if (!c.Info.WithinLimits)
                    foreach (int t in c.ToWorkT) sum += work.GetTriArea(t);
            return sum;
        }

        double areaOf(List<int> tris)
        {
            double sum = 0;
            foreach (int t in tris) sum += work.GetTriArea(t);
            return sum;
        }

        // surface area times the excess over the limits, the excess capped at 10 (a chart that folds counts as 10)
        double splitPriority(List<int> region, Chart c)
        {
            const double cap = 10;
            double excess = cap;
            if (c != null && c.Injective) {
                double area = (c.Info.Distortion.MeanAreaDistortion - MaxAreaDistortion) / Math.Max(MaxAreaDistortion, 1e-3);
                double conformal = (c.Info.Distortion.MeanConformal - MaxConformalDistortion) / Math.Max(MaxConformalDistortion - 1, 1e-3);
                double e = Math.Max(area, conformal);
                if (e < cap) excess = Math.Max(e, 1e-3);     // NaN and infinity stay at the cap
            }
            return areaOf(region) * excess;
        }

        // the triangles (of the work mesh) as a new mesh
        DMesh3 extract(IList<int> tris, out int[] toWorkV, out int[] toWorkT)
        {
            var sub = new DMesh3();
            var map = new Dictionary<int, int>();
            var tv = new List<int>();
            toWorkT = new int[tris.Count];
            for (int k = 0; k < tris.Count; ++k) {
                Index3i t = work.GetTriangle(tris[k]);
                Index3i nt = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int v;
                    if (!map.TryGetValue(t[j], out v)) {
                        v = sub.AppendVertex(work.GetVertex(t[j]));
                        map[t[j]] = v; tv.Add(t[j]);
                    }
                    nt[j] = v;
                }
                sub.AppendTriangle(nt);
                toWorkT[k] = tris[k];
            }
            toWorkV = tv.ToArray();
            return sub;
        }

        // the regions flattened side by side (each on its own copy of the triangles; the mesh is only read). The charts,
        // and Error where a cut fails, are those of one region after the other
        Chart[] flattenAll(List<List<int>> regions, Chart split = null)
        {
            var result = new Chart[regions.Count];
            var errors = new string[regions.Count];
            gParallel.ForRange(regions.Count, k => {
                Chart c = flattenDisc(regions[k], out errors[k]);
                // BFF is conformal; where it folds (eg at sliver triangles) the flip-free SLIM may be good enough
                // SLIM keeps triangles from folding, not parts apart. Where it has failed several times on a chart that
                // overlaps itself without a folded triangle, a large rest is tried again only once the splits have
                // halved the last chart it failed on: a split often takes only a few triangles off, and there the retry
                // costs seconds each time (#4205)
                int failedAt = split == null ? 0 : split.SlimFailedAt, failures = split == null ? 0 : split.SlimFailures;
                if (c != null && !c.Injective) {
                    bool noFold = overlapsOnly(c);
                    int n = regions[k].Count;
                    if (skipSlimRetry(noFold, n, failedAt, failures))
                        System.Threading.Interlocked.Increment(ref SlimSkipped);
                    else {
                        Chart s = slim(c);
                        if (s != null && s.Info.WithinLimits) c = s;
                        else if (noFold) { failedAt = n; ++failures; }
                    }
                }
                if (c != null) { c.SlimFailedAt = failedAt; c.SlimFailures = failures; }
                result[k] = c;
            });
            foreach (string error in errors)
                if (error != null)
                    Error = error;
            return result;
        }

        // a result with a UV map for every triangle: flipped triangles are left to evaluate()
        static bool hasMap(ParameterizationResult r)
        {
            return r.Succeeded || r.Status == ParameterizationStatus.FlippedTriangles;
        }

        /// <summary> whether a chart of so many triangles that is not injective goes without the SLIM retry; failedAt
        /// and failures: the last chart on its line of splits that SLIM could not help, and how many there were </summary>
        internal bool skipSlimRetry(bool noFold, int triangles, int failedAt, int failures)
        {
            return noFold && failures >= SlimRetryTries && triangles > SlimRetryFloor && 2 * triangles > failedAt;
        }

        // no UV triangle of the chart's map is flipped, of zero area or nearly collapsed
        static bool overlapsOnly(Chart c)
        {
            ParameterizationDistortion d = c.Info.Distortion;
            return d != null && d.FlippedTriangles + d.DegenerateUVTriangles == 0;
        }

        // cut the region into a disc, flatten with BFF (LSCM if BFF fails)
        Chart flattenDisc(IList<int> tris, out string error)
        {
            double seamLen; int discComps;
            return flattenDisc(tris, out error, out seamLen, out discComps);
        }

        Chart flattenDisc(IList<int> tris, out string error, out double seamLength, out int discComponents)
        {
            error = null;
            seamLength = 0;
            discComponents = 0;
            int[] subToWorkV, subToWorkT;
            DMesh3 sub = extract(tris, out subToWorkV, out subToWorkT);
            var swC = System.Diagnostics.Stopwatch.StartNew(); var cut = new MeshDiscCut(sub) { FeatureWeight = FeatureWeight };
            bool cutOk = cut.Compute(); tick("e disccut", swC); if (!cutOk) {
                error = "cutting a chart into a disc failed: " + cut.Error;
                return null;
            }
            seamLength = cut.SeamLength;
            discComponents = cut.Components;
            DMesh3 disc = cut.CutMesh;
            if (allDegenerate(disc)) {
                // nothing to flatten (eg a stray collinear triangle): the vertices at one point, which the final
                // checks accept because the surface triangles are degenerate too
                Chart lc = makeChart(disc, cut.CutToInputVertex, cut.CutToInputTriangle, subToWorkV, subToWorkT);
                evaluate(lc, pointLayout(disc), "point");
                return lc;
            }
            var swB = System.Diagnostics.Stopwatch.StartNew(); ParameterizationResult r = new BoundaryFirstFlattening(disc) { ScaleToSurfaceArea = true }.Compute(); tick("e bff", swB);
            string method = "bff";
            bool mapped = hasMap(r);        // a folded BFF map is kept: the overlap test judges it
            if (!mapped) {
                r = new LSCMParameterization(disc).Compute();
                method = "lscm";
                mapped = r.Succeeded;
            }
            var c = makeChart(disc, cut.CutToInputVertex, cut.CutToInputTriangle, subToWorkV, subToWorkT);
            if (!mapped) {
                c.Info.Method = method;
                return c;   // UV null: not injective, gets the fallback
            }
            evaluate(c, r, method);
            return c;
        }

        sealed class MergeEntry
        {
            public Chart Chart;
            public double IntraSeam;
            // Tracks the dominant chart lineage (largest triangle count, min id on tie) so a large chart absorbing
            // small neighbours does not repeatedly re-test the same previously rejected neighbour pairs.
            public int Lineage;
            // Lazily computed area-normalized longest side divided by sqrt(totalWorkArea) (-1: uncomputed).
            public double LongSide = -1;
        }

        static (int, int) lineageKey(int a, int b)
        {
            return a < b ? (a, b) : (b, a);
        }

        // greedily merge neighbouring charts in descending shared-border order while the joined region stays one
        // injective disc, net seam length strictly decreases, does not grow past the area-derived scale cap, and
        // distortion stays within min(user limit, merge cap)
        List<Chart> mergeCharts(List<Chart> input, double totalWorkArea)
        {
            double confCap = Math.Min(MaxConformalDistortion, MergeMaxConformal);
            double areaCap = Math.Min(MaxAreaDistortion, MergeMaxArea);
            if (confCap < 1.0 || areaCap < 0.0)
                return input;
            // Under ScaleChartsToSurfaceArea, a chart of dimensionless longest side l = L / sqrt(A_total) bounds
            // whole-atlas coverage by C <= (U / l)^2 where U = 1 - 2 * Padding. At normal packing usage C_norm = 0.64
            // (0.8 linear efficiency per axis), l_max = U / 0.8 = 1.25 * U.
            double sqrtTotal = totalWorkArea > 0 ? Math.Sqrt(totalWorkArea) : 0.0;
            double usableSide = Math.Max(1e-6, 1.0 - 2.0 * Padding);
            double maxAllowedLongSide = usableSide / 0.8;

            var active = new Dictionary<int, MergeEntry>(input.Count);
            var triChart = new Dictionary<int, int>();
            var orderIds = new List<int>(input.Count);
            int nextId = 0;
            foreach (Chart c in input) {
                int id = nextId++;
                orderIds.Add(id);
                foreach (int wt in c.ToWorkT)
                    triChart[wt] = id;
                active[id] = new MergeEntry { Chart = c, Lineage = id };
            }

            // Compute each non-point chart's internal disc-cut seam length (work coordinates) and collect unique
            // component interior edges sorted by edge id for deterministic border-length summation.
            var interiorEdges = new List<int>();
            foreach (int id in orderIds) {
                Chart c = active[id].Chart;
                if (c.Info.Method != "point" && c.Disc != null) {
                    double intra = 0;
                    foreach (int eid in c.Disc.BoundaryEdgeIndices()) {
                        Index2i ev = c.Disc.GetEdgeV(eid);
                        int ie = work.FindEdge(c.ToWorkV[ev.a], c.ToWorkV[ev.b]);
                        if (ie == DMesh3.InvalidID) continue;
                        Index2i et = work.GetEdgeT(ie);
                        if (et.b == DMesh3.InvalidID) continue;
                        int ca, cb;
                        if (triChart.TryGetValue(et.a, out ca) && triChart.TryGetValue(et.b, out cb) && ca == id && cb == id) {
                            Index2i ew = work.GetEdgeV(ie);
                            intra += 0.5 * work.GetVertex(ew.a).Distance(work.GetVertex(ew.b));
                        }
                    }
                    active[id].IntraSeam = intra;
                }
                foreach (int wt in c.ToWorkT) {
                    Index3i te = work.GetTriEdges(wt);
                    for (int j = 0; j < 3; ++j) {
                        int eid = te[j];
                        Index2i et = work.GetEdgeT(eid);
                        if (et.b == DMesh3.InvalidID || wt != Math.Min(et.a, et.b))
                            continue;
                        int ca, cb;
                        if (triChart.TryGetValue(et.a, out ca) && triChart.TryGetValue(et.b, out cb) && ca != cb) {
                            if (active[ca].Chart.Info.Method == "point" || active[cb].Chart.Info.Method == "point")
                                continue;
                            if (!active[ca].Chart.Injective || !active[cb].Chart.Injective)
                                continue;
                            interiorEdges.Add(eid);
                        }
                    }
                }
            }
            if (interiorEdges.Count == 0)
                return input;

            interiorEdges.Sort();
            var adjLen = new Dictionary<(int A, int B), double>();
            var adjOf = new Dictionary<int, List<int>>();
            Action<int, int, double> addAdj = (a, b, len) => {
                if (a > b) { int tmp = a; a = b; b = tmp; }
                var key = (a, b);
                double cur;
                if (adjLen.TryGetValue(key, out cur))
                    adjLen[key] = cur + len;
                else {
                    adjLen[key] = len;
                    List<int> la, lb;
                    if (!adjOf.TryGetValue(a, out la)) adjOf[a] = la = new List<int>();
                    if (!adjOf.TryGetValue(b, out lb)) adjOf[b] = lb = new List<int>();
                    la.Add(b); lb.Add(a);
                }
            };
            foreach (int eid in interiorEdges) {
                Index2i et = work.GetEdgeT(eid);
                Index2i ev = work.GetEdgeV(eid);
                double len = work.GetVertex(ev.a).Distance(work.GetVertex(ev.b));
                if (len > 0)
                    addAdj(triChart[et.a], triChart[et.b], len);
            }
            if (adjLen.Count == 0)
                return input;

            var queue = new SortedSet<(double NegLen, int A, int B)>();
            foreach (var kv in adjLen)
                queue.Add((-kv.Value, kv.Key.A, kv.Key.B));

            var rejected = new HashSet<(int, int)>();

            while (queue.Count > 0) {
                var best = queue.Min;
                queue.Remove(best);
                int a = best.A, b = best.B;
                MergeEntry ea, eb;
                if (!active.TryGetValue(a, out ea) || !active.TryGetValue(b, out eb))
                    continue;
                double sharedBorder = -best.NegLen;
                if (!(sharedBorder > 0))
                    break;
                var lkey = lineageKey(ea.Lineage, eb.Lineage);
                if (rejected.Contains(lkey))
                    continue;
                var mergedTris = new int[ea.Chart.ToWorkT.Length + eb.Chart.ToWorkT.Length];
                Array.Copy(ea.Chart.ToWorkT, 0, mergedTris, 0, ea.Chart.ToWorkT.Length);
                Array.Copy(eb.Chart.ToWorkT, 0, mergedTris, ea.Chart.ToWorkT.Length, eb.Chart.ToWorkT.Length);
                Array.Sort(mergedTris);

                string err;
                double newIntra;
                int discComps;
                Chart merged = flattenDisc(mergedTris, out err, out newIntra, out discComps);
                if (merged == null || discComps != 1 || !merged.Injective || merged.Info.Method == "point") {
                    rejected.Add(lkey);
                    continue;
                }
                ParameterizationDistortion d = merged.Info.Distortion;
                if (d != null && d.Triangles > 0 && (!(d.MeanConformal <= confCap) || !(d.MeanAreaDistortion <= areaCap))) {
                    rejected.Add(lkey);
                    continue;
                }
                if (UseMergeTriDistortionGuard && d != null && d.Triangles > 0
                    && (!(d.MaxConformal <= MergeMaxTriConformal) || !(d.MaxAreaDistortion <= MergeMaxTriArea))) {
                    rejected.Add(lkey);
                    continue;
                }
                // Strictly reduce total seam length (do not trade a shared border for a longer internal disc cut).
                if (!(newIntra <= ea.IntraSeam + eb.IntraSeam + 0.99 * sharedBorder)) {
                    rejected.Add(lkey);
                    continue;
                }
                double mergedLongSide = -1;
                if (Pack && UseMergeScaleGuard && sqrtTotal > 0) {
                    if (ea.LongSide < 0) {
                        double ls; Vector2d _; double mn, mx;
                        ea.LongSide = measureChartLongSide(ea.Chart, sqrtTotal, out ls, out _, out mn, out mx) ? ls : 0;
                    }
                    if (eb.LongSide < 0) {
                        double ls; Vector2d _; double mn, mx;
                        eb.LongSide = measureChartLongSide(eb.Chart, sqrtTotal, out ls, out _, out mn, out mx) ? ls : 0;
                    }
                    double mls; Vector2d _m; double mmn, mmx;
                    if (measureChartLongSide(merged, sqrtTotal, out mls, out _m, out mmn, out mmx)) {
                        mergedLongSide = mls;
                        if (mergedLongSide > maxAllowedLongSide && mergedLongSide > Math.Max(ea.LongSide, eb.LongSide)) {
                            rejected.Add(lkey);
                            continue;
                        }
                    }
                }

                if (ea.Chart.PreMergeLeaves == null && eb.Chart.PreMergeLeaves == null)
                    merged.PreMergeLeaves = new List<Chart> { ea.Chart, eb.Chart };
                else {
                    var leaves = new List<Chart>((ea.Chart.PreMergeLeaves?.Count ?? 1) + (eb.Chart.PreMergeLeaves?.Count ?? 1));
                    if (ea.Chart.PreMergeLeaves != null) leaves.AddRange(ea.Chart.PreMergeLeaves); else leaves.Add(ea.Chart);
                    if (eb.Chart.PreMergeLeaves != null) leaves.AddRange(eb.Chart.PreMergeLeaves); else leaves.Add(eb.Chart);
                    merged.PreMergeLeaves = leaves;
                }
                int nid = nextId++;
                active.Remove(a);
                active.Remove(b);
                int naTris = ea.Chart.ToWorkT.Length, nbTris = eb.Chart.ToWorkT.Length;
                int lin = naTris > nbTris ? ea.Lineage : (nbTris > naTris ? eb.Lineage : Math.Min(ea.Lineage, eb.Lineage));
                active[nid] = new MergeEntry { Chart = merged, IntraSeam = newIntra, Lineage = lin, LongSide = mergedLongSide };
                MergedChartCount++;
                foreach (int wt in mergedTris)
                    triChart[wt] = nid;

                // Merge adjacency deterministically in ascending neighbour id order. Keep adjLen/adjOf even for
                // rejected lineage pairs so a later merge into a larger chart with a different lineage still sees them.
                var combined = new SortedDictionary<int, double>();
                List<int> na, nb;
                if (adjOf.TryGetValue(a, out na)) {
                    foreach (int o in na) {
                        var k = a < o ? (a, o) : (o, a);
                        double l;
                        if (adjLen.TryGetValue(k, out l)) {
                            adjLen.Remove(k);
                            queue.Remove((-l, k.Item1, k.Item2));
                            if (o != b && active.ContainsKey(o)) {
                                double prev;
                                combined.TryGetValue(o, out prev);
                                combined[o] = prev + l;
                            }
                        }
                    }
                    adjOf.Remove(a);
                }
                if (adjOf.TryGetValue(b, out nb)) {
                    foreach (int o in nb) {
                        var k = b < o ? (b, o) : (o, b);
                        double l;
                        if (adjLen.TryGetValue(k, out l)) {
                            adjLen.Remove(k);
                            queue.Remove((-l, k.Item1, k.Item2));
                            if (o != a && active.ContainsKey(o)) {
                                double prev;
                                combined.TryGetValue(o, out prev);
                                combined[o] = prev + l;
                            }
                        }
                    }
                    adjOf.Remove(b);
                }
                adjLen.Remove((a, b));
                var newNbrs = new List<int>(combined.Count);
                foreach (var kv in combined) {
                    int o = kv.Key;
                    double l = kv.Value;
                    var nk = o < nid ? (o, nid) : (nid, o);
                    adjLen[nk] = l;
                    List<int> lo;
                    if (!adjOf.TryGetValue(o, out lo)) adjOf[o] = lo = new List<int>();
                    lo.Remove(a);
                    lo.Remove(b);
                    lo.Add(nid);
                    newNbrs.Add(o);
                    if (!rejected.Contains(lineageKey(lin, active[o].Lineage)))
                        queue.Add((-l, nk.Item1, nk.Item2));
                }
                adjOf[nid] = newNbrs;
            }

            // Canonical output order by ascending chart id (original tree order, then newly merged ids).
            var resultIds = new List<int>(active.Keys);
            resultIds.Sort();
            var result = new List<Chart>(resultIds.Count);
            foreach (int id in resultIds)
                result.Add(active[id].Chart);
            return result;
        }

        static bool allDegenerate(DMesh3 mesh)
        {
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                if (!new TriangleFrame(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)).Degenerate)
                    return false;
            }
            return true;
        }

        // UVs of a chart of degenerate triangles: all at one point. It has no area to texture, and a line of
        // its 3D length would not be scaled by the packer (zero UV area) and could dominate the atlas.
        static ParameterizationResult pointLayout(DMesh3 mesh)
        {
            Vector2d[] uv = new Vector2d[mesh.MaxVertexID];
            return new ParameterizationResult() { UV = uv, Distortion = ParameterizationDistortion.Compute(mesh, uv) };
        }

        Chart flattenCones(IList<int> tris, ConeAttempt attempt)
        {
            int[] subToWorkV, subToWorkT;
            DMesh3 sub = extract(tris, out subToWorkV, out subToWorkT);
            var cf = new ConeFlattening(sub) { FeatureWeight = FeatureWeight, MaxScaleFactor = MaxConeScaleFactor, MaxCones = MaxCones };
            if (ConeEarlyStop && Method == Methods.Auto) { cf.EarlyStopCones = 12; cf.EarlyStopFactor = 6; }
            ParameterizationResult r = cf.Compute();
            attempt.Trace = cf.PlacementTrace;
            attempt.StoppedEarly = cf.EarlyStopped;
            attempt.Cones = hasMap(r) ? cf.ConeVertices.Count : -1;
            if (!hasMap(r))
                return null;
            var c = makeChart(cf.CutMesh, cf.Cut.CutToInputVertex, cf.Cut.CutToInputTriangle, subToWorkV, subToWorkT);
            evaluate(c, r, "cones");
            c.Info.Cones = cf.ConeVertices.Count;
            return c;
        }

        // the chart's disc flattened with SLIM (from the Tutte embedding), null if SLIM fails
        Chart slim(Chart c)
        {
            ParameterizationResult r = new SLIMParameterization(c.Disc) { StartMap = SLIMParameterization.StartMaps.Tutte }.Compute();
            if (!r.Succeeded) return null;
            var s = new Chart() { Disc = c.Disc, ToWorkV = c.ToWorkV, ToWorkT = c.ToWorkT };
            s.Info.Triangles = c.Info.Triangles;
            evaluate(s, r, "slim");
            return s;
        }

        bool isSqueezedLastResort(Chart ch)
        {
            return ch.Info.Distortion != null && ch.Info.Distortion.Triangles > 0
                && (!MathUtil.IsFinite(ch.Info.Distortion.MeanConformal) || ch.Info.Distortion.MeanConformal > MaxLastResortConformal);
        }

        // flip-free fallback: SLIM from the Tutte embedding, or the Tutte embedding (convex boundary: injective)
        Chart makeInjective(IList<int> tris, Chart c, bool rejectSqueezed = false)
        {
            if (c == null) {
                int[] subToWorkV, subToWorkT;
                DMesh3 sub = extract(tris, out subToWorkV, out subToWorkT);
                var cut = new MeshDiscCut(sub) { FeatureWeight = FeatureWeight };
                if (!cut.Compute()) {
                    Error = "cutting a chart into a disc failed: " + cut.Error;
                    return null;
                }
                c = makeChart(cut.CutMesh, cut.CutToInputVertex, cut.CutToInputTriangle, subToWorkV, subToWorkT);
            }
            ParameterizationResult r = new SLIMParameterization(c.Disc) { StartMap = SLIMParameterization.StartMaps.Tutte }.Compute();
            if (r.Succeeded) {
                evaluate(c, r, "slim");
                if (c.Injective && (!rejectSqueezed || !isSqueezedLastResort(c))) return c;
            }
            r = new TutteEmbedding(c.Disc).Compute();
            // (a map with a few rounded triangles is still judged by the atlas's own test below)
            if (!r.Succeeded && r.Status != ParameterizationStatus.FlippedTriangles) {
                Error = "no injective parameterization of a chart: " + r.Error;
                return null;
            }
            evaluate(c, r, "tutte");
            if (!c.Injective) {
                Error = "no injective parameterization of a chart (Tutte embedding not injective, eg degenerate surface triangles)";
                return null;
            }
            if (rejectSqueezed && isSqueezedLastResort(c)) {
                Error = "last-resort Tutte embedding exceeded conformal distortion cutoff";
                return null;
            }
            return c;
        }

        Chart makeChart(DMesh3 disc, int[] discToSubV, int[] discToSubT, int[] subToWorkV, int[] subToWorkT)
        {
            var c = new Chart() { Disc = disc };
            c.ToWorkV = new int[disc.MaxVertexID];
            for (int v = 0; v < c.ToWorkV.Length; ++v) c.ToWorkV[v] = subToWorkV[discToSubV[v]];
            c.ToWorkT = new int[disc.MaxTriangleID];
            for (int t = 0; t < c.ToWorkT.Length; ++t) c.ToWorkT[t] = subToWorkT[discToSubT[t]];
            c.Info.Triangles = disc.TriangleCount;
            return c;
        }

        static bool FIRST = Environment.GetEnvironmentVariable("UVC_AHEAD") == "1";
        void evaluate(Chart c, ParameterizationResult r, string method)
        {
            c.UV = r.UV;
            c.Info.Method = method;
            c.Info.Distortion = r.Distortion;
            if (early != null && early(c)) { c.Injective = false; c.Info.WithinLimits = false; return; }
            var swE = System.Diagnostics.Stopwatch.StartNew(); UVOverlap ov; UVOverlap.FirstOnly = FIRST; try { ov = UVOverlap.Compute(c.Disc, r.UV); } finally { UVOverlap.FirstOnly = false; } tick("e overlap", swE);
            // UV triangles may be degenerate only where the surface triangle is
            c.Injective = ov.OverlappingPairs == 0 && ov.InvertedTriangles == 0 && CollapsedTriangles(c.Disc, ov) == 0;
            c.Info.WithinLimits = c.Injective && r.Distortion.Triangles > 0
                ? r.Distortion.MeanAreaDistortion <= MaxAreaDistortion && r.Distortion.MeanConformal <= MaxConformalDistortion
                : c.Injective;
        }

        /// <summary>
        /// UV-degenerate triangles of the overlap test whose surface triangle is not degenerate (a chart, or
        /// part of it, flattened to a line)
        /// </summary>
        public static int CollapsedTriangles(DMesh3 mesh, UVOverlap overlap)
        {
            int n = 0;
            foreach (int tid in overlap.DegenerateTriangleIds) {
                Index3i t = mesh.GetTriangle(tid);
                if (!new TriangleFrame(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)).Degenerate)
                    n++;
            }
            return n;
        }

        // Charts whose minimum-area bounding rectangle exceeds this multiple of sqrt(total surface area) are split
        // before final packing (#4508), capped at MaxLongChartExtraCharts extra charts and kept only if coverage
        // improves by at least MinLongChartCoverageGain.
        const double LongChartSideThreshold = 1.0;
        const int MaxLongChartExtraCharts = 5;
        const double MinLongChartCoverageGain = 0.02;
        const double MinSplitAreaFraction = 0.10;
        const double MaxSplitSpanRatio = 0.90;

        void buildAtlas(List<Chart> srcCharts, out DMesh3 atlas, out Vector2d[] uvOut, out int[] toVOut, out int[] toTOut,
            out int[] chartOfOut, out List<int[]> discToTOut, out List<ChartInfo> infos, out int overLimit)
        {
            atlas = new DMesh3(Mesh.HasVertexNormals, Mesh.HasVertexColors, true, Mesh.HasTriangleGroups);
            var uv = new List<Vector2d>();
            var toV = new List<int>();
            var toT = new List<int>();
            var chartOf = new List<int>();
            discToTOut = new List<int[]>();
            infos = new List<ChartInfo>(srcCharts.Count);
            overLimit = 0;
            for (int ci = 0; ci < srcCharts.Count; ++ci) {
                Chart c = srcCharts[ci];
                int[] map = new int[c.Disc.MaxVertexID];
                int[] tmap = new int[c.Disc.MaxTriangleID];
                discToTOut.Add(tmap);
                foreach (int v in c.Disc.VertexIndices()) {
                    map[v] = atlas.AppendVertex(work, c.ToWorkV[v]);
                    uv.Add(c.UV[v]);
                    toV.Add(workToV[c.ToWorkV[v]]);
                }
                foreach (int t in c.Disc.TriangleIndices()) {
                    Index3i tri = c.Disc.GetTriangle(t);
                    int wt = c.ToWorkT[t];
                    tmap[t] = atlas.AppendTriangle(new Index3i(map[tri.a], map[tri.b], map[tri.c]), Mesh.HasTriangleGroups ? work.GetTriangleGroup(wt) : -1);
                    toT.Add(workToT[wt]);
                    chartOf.Add(ci);
                }
                infos.Add(c.Info);
                if (!c.Info.WithinLimits) overLimit++;
            }
            uvOut = uv.ToArray();
            toVOut = toV.ToArray();
            toTOut = toT.ToArray();
            chartOfOut = chartOf.ToArray();
        }

        // Measure a chart's long side relative to sqrt(totalArea3) using the same surface-area scaling and
        // minimum-area bounding rectangle as UVPacker.prepare.
        bool measureChartLongSide(Chart c, double sqrtTotal, out double longSide, out Vector2d axis, out double minProj, out double maxProj)
        {
            longSide = 0; axis = Vector2d.AxisX; minProj = 0; maxProj = 0;
            if (!c.Injective || c.Disc.TriangleCount < 2 || c.UV == null)
                return false;
            double a3 = 0, auv = 0;
            foreach (int tid in c.Disc.TriangleIndices()) {
                Index3i t = c.Disc.GetTriangle(tid);
                Vector3d v0 = c.Disc.GetVertex(t.a);
                a3 += 0.5 * (c.Disc.GetVertex(t.b) - v0).Cross(c.Disc.GetVertex(t.c) - v0).Length;
                auv += 0.5 * Math.Abs((c.UV[t.b] - c.UV[t.a]).Cross(c.UV[t.c] - c.UV[t.a]));
            }
            if (!(a3 > 0) || !(auv > 0) || c.Disc.VertexCount < 3)
                return false;
            double scale = Math.Sqrt(a3 / auv);
            if (!MathUtil.IsFinite(scale) || !(scale > 0))
                return false;
            var pts = new Vector2d[c.Disc.VertexCount];
            int k = 0;
            foreach (int vid in c.Disc.VertexIndices()) {
                Vector2d p = c.UV[vid] * scale;
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y))
                    return false;
                pts[k++] = p;
            }
            Box2d box = new ContMinBox2(pts, 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox;
            Vector2d ax = box.Extent.y > box.Extent.x ? box.AxisY : box.AxisX;
            if (!(ax.Length > 0) || !MathUtil.IsFinite(ax.x) || !MathUtil.IsFinite(ax.y))
                return false;
            ax = ax.Normalized;
            longSide = 2.0 * Math.Max(box.Extent.x, box.Extent.y) / sqrtTotal;
            axis = ax;
            double mn = double.PositiveInfinity, mx = double.NegativeInfinity;
            foreach (int vid in c.Disc.VertexIndices()) {
                double pr = c.UV[vid].Dot(ax);
                if (pr < mn) mn = pr;
                if (pr > mx) mx = pr;
            }
            minProj = mn; maxProj = mx;
            return MathUtil.IsFinite(longSide) && MathUtil.IsFinite(minProj) && MathUtil.IsFinite(maxProj);
        }

        static List<List<int>> buildBoundaryArcs(int[] loop, double[] proj, double cut, double halfBand)
        {
            int n = loop.Length;
            var marked = new bool[n];
            for (int i = 0; i < n; ++i) {
                double p = proj[loop[i]];
                if (Math.Abs(p - cut) <= halfBand)
                    marked[i] = true;
            }
            // Include endpoints of any boundary edge that jumps completely across the cut line (long thin triangles).
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                double pi = proj[loop[i]] - cut;
                double pj = proj[loop[j]] - cut;
                if ((pi < 0 && pj > 0) || (pi > 0 && pj < 0)) {
                    marked[i] = true;
                    marked[j] = true;
                }
            }
            // Group cyclic contiguous marked runs into arcs.
            int firstFalse = -1;
            for (int i = 0; i < n; ++i)
                if (!marked[i]) { firstFalse = i; break; }
            var arcs = new List<List<int>>();
            if (firstFalse < 0)
                return arcs;
            int idx = firstFalse;
            while (true) {
                while (!marked[idx]) {
                    idx = (idx + 1) % n;
                    if (idx == firstFalse) return arcs;
                }
                var arc = new List<int>();
                while (marked[idx]) {
                    arc.Add(loop[idx]);
                    idx = (idx + 1) % n;
                    if (idx == firstFalse) { arcs.Add(arc); return arcs; }
                }
                arc.Sort();
                arcs.Add(arc);
            }
        }

        static List<List<int>> partitionByCutEdges(DMesh3 mesh, List<int> tids, HashSet<int> cutEdges)
        {
            int[] comp = new int[mesh.MaxTriangleID];
            for (int i = 0; i < comp.Length; ++i) comp[i] = -1;
            var groups = new List<List<int>>();
            var stack = new Stack<int>();
            foreach (int seed in tids) {
                if (comp[seed] >= 0) continue;
                var g = new List<int>();
                comp[seed] = groups.Count;
                stack.Push(seed);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    g.Add(t);
                    Index3i te = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        int eid = te[j];
                        if (cutEdges.Contains(eid)) continue;
                        Index2i et = mesh.GetEdgeT(eid);
                        int nb = et.a == t ? et.b : et.a;
                        if (nb != DMesh3.InvalidID && comp[nb] < 0) {
                            comp[nb] = groups.Count;
                            stack.Push(nb);
                        }
                    }
                }
                g.Sort();
                groups.Add(g);
            }
            groups.Sort((x, y) => x[0].CompareTo(y[0]));
            return groups;
        }

        struct CostNode : IComparable<CostNode>
        {
            public double Cost;
            public int Vid;
            public int CompareTo(CostNode other)
            {
                int c = Cost.CompareTo(other.Cost);
                return c != 0 ? c : Vid.CompareTo(other.Vid);
            }
        }

        // Split a topological disc chart along a shortest interior 3D edge path between distinct boundary arcs
        // near the midpoint of its long UV axis. Because the path touches the boundary only at its two endpoints,
        // it yields exactly two edge-connected discs with a short, non-zigzagging seam. UVs within each piece
        // are copied unchanged (no re-flattening).
        bool splitChartInTwo(Chart c, Vector2d axis, double minProj, double maxProj, out Chart first, out Chart second)
        {
            first = second = null;
            DMesh3 mesh = c.Disc;
            if (mesh.TriangleCount < 2)
                return false;
            double span = maxProj - minProj;
            if (!(span > 0) || !MathUtil.IsFinite(span))
                return false;

            var loops = new MeshBoundaryLoops(mesh);
            if (loops.Loops.Count != 1)
                return false;
            int[] loop = loops.Loops[0].Vertices;
            if (loop.Length < 4)
                return false;

            var tids = new List<int>(mesh.TriangleCount);
            double chartArea3 = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                tids.Add(tid);
                chartArea3 += mesh.GetTriArea(tid);
            }
            tids.Sort();
            if (!(chartArea3 > 0) || !MathUtil.IsFinite(chartArea3))
                return false;
            double minEdgeWeight = 1e-12 * Math.Sqrt(chartArea3);

            var proj = new double[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices())
                proj[vid] = c.UV[vid].Dot(axis);
            var isBoundary = new bool[mesh.MaxVertexID];
            foreach (int vid in loop) isBoundary[vid] = true;

            double cut = 0.5 * (minProj + maxProj);
            double[] bandFracs = { 0.15, 0.25, 0.40 };
            List<List<int>> bestGroups = null;
            double bestSeam = double.PositiveInfinity;
            double bestBalanceDiff = double.PositiveInfinity;

            int maxV = mesh.MaxVertexID;
            var arcOf = new int[maxV];
            var dist = new double[maxV];
            var prevV = new int[maxV];
            var prevE = new int[maxV];
            var settled = new bool[maxV];

            foreach (double bandFrac in bandFracs) {
                double halfBand = bandFrac * span;
                List<List<int>> arcs = buildBoundaryArcs(loop, proj, cut, halfBand);
                // If a wide band merged everything into one arc, fall back to exact crossing edges only.
                if (arcs.Count == 1)
                    arcs = buildBoundaryArcs(loop, proj, cut, 0.0);
                if (arcs.Count < 2)
                    continue;
                if (arcs.Count > 16) {
                    arcs.Sort((a, b) => {
                        int cmp = b.Count.CompareTo(a.Count);
                        return cmp != 0 ? cmp : a[0].CompareTo(b[0]);
                    });
                    arcs = arcs.GetRange(0, 16);
                    arcs.Sort((a, b) => a[0].CompareTo(b[0]));
                }
                for (int i = 0; i < maxV; ++i) arcOf[i] = -1;
                for (int ai = 0; ai < arcs.Count; ++ai)
                    foreach (int vid in arcs[ai]) arcOf[vid] = ai;

                // Multi-source Dijkstra from each arc to every higher-indexed arc through interior edges only.
                for (int srcArc = 0; srcArc < arcs.Count - 1; ++srcArc) {
                    for (int i = 0; i < maxV; ++i) {
                        dist[i] = double.PositiveInfinity;
                        prevV[i] = DMesh3.InvalidID;
                        prevE[i] = DMesh3.InvalidID;
                        settled[i] = false;
                    }
                    var pq = new SortedSet<CostNode>();
                    foreach (int sv in arcs[srcArc]) {
                        dist[sv] = 0.0;
                        pq.Add(new CostNode { Cost = 0.0, Vid = sv });
                    }
                    var bestTarget = new int[arcs.Count];
                    var bestTargetCost = new double[arcs.Count];
                    for (int i = 0; i < arcs.Count; ++i) { bestTarget[i] = DMesh3.InvalidID; bestTargetCost[i] = double.PositiveInfinity; }

                    while (pq.Count > 0) {
                        CostNode cur = pq.Min;
                        pq.Remove(cur);
                        int u = cur.Vid;
                        if (settled[u]) continue;
                        settled[u] = true;
                        // Do not walk along or through boundary vertices; they are allowed only as endpoints.
                        if (isBoundary[u] && arcOf[u] != srcArc) {
                            if (arcOf[u] > srcArc && cur.Cost < bestTargetCost[arcOf[u]]) {
                                bestTargetCost[arcOf[u]] = cur.Cost;
                                bestTarget[arcOf[u]] = u;
                            }
                            continue;
                        }
                        Vector3d pu = mesh.GetVertex(u);
                        double projU = proj[u];
                        foreach (int eid in mesh.VtxEdgesItr(u)) {
                            if (mesh.IsBoundaryEdge(eid)) continue;
                            Index2i ev = mesh.GetEdgeV(eid);
                            int v = ev.a == u ? ev.b : ev.a;
                            if (settled[v]) continue;
                            if (isBoundary[v] && arcOf[v] <= srcArc) continue;
                            double len3 = pu.Distance(mesh.GetVertex(v));
                            double midP = 0.5 * (projU + proj[v]);
                            double excess = Math.Max(0.0, Math.Abs(midP - cut) - halfBand) / span;
                            double w = Math.Max(len3, minEdgeWeight) * (1.0 + 4.0 * excess);
                            double nd = cur.Cost + w;
                            if (nd < dist[v]) {
                                if (!double.IsPositiveInfinity(dist[v]))
                                    pq.Remove(new CostNode { Cost = dist[v], Vid = v });
                                dist[v] = nd;
                                prevV[v] = u;
                                prevE[v] = eid;
                                pq.Add(new CostNode { Cost = nd, Vid = v });
                            }
                        }
                    }

                    for (int dstArc = srcArc + 1; dstArc < arcs.Count; ++dstArc) {
                        int tv = bestTarget[dstArc];
                        if (tv == DMesh3.InvalidID) continue;
                        var cutEdges = new HashSet<int>();
                        double seam3 = 0.0;
                        int step = tv;
                        while (prevE[step] != DMesh3.InvalidID) {
                            int eid = prevE[step];
                            cutEdges.Add(eid);
                            Index2i ev = mesh.GetEdgeV(eid);
                            seam3 += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                            step = prevV[step];
                        }
                        if (cutEdges.Count == 0 || seam3 >= bestSeam + 1e-12 * Math.Sqrt(chartArea3))
                            continue;
                        List<List<int>> groups = partitionByCutEdges(mesh, tids, cutEdges);
                        if (groups.Count != 2)
                            continue;
                        double a0 = 0, a1 = 0;
                        foreach (int tid in groups[0]) a0 += mesh.GetTriArea(tid);
                        foreach (int tid in groups[1]) a1 += mesh.GetTriArea(tid);
                        if (Math.Min(a0, a1) < MinSplitAreaFraction * chartArea3)
                            continue;
                        double maxPieceSpan = 0;
                        for (int pi = 0; pi < 2; ++pi) {
                            double mn = double.PositiveInfinity, mx = double.NegativeInfinity;
                            foreach (int tid in groups[pi]) {
                                Index3i t = mesh.GetTriangle(tid);
                                for (int j = 0; j < 3; ++j) {
                                    double pv = proj[t[j]];
                                    if (pv < mn) mn = pv;
                                    if (pv > mx) mx = pv;
                                }
                            }
                            if (mx - mn > maxPieceSpan) maxPieceSpan = mx - mn;
                        }
                        if (maxPieceSpan >= MaxSplitSpanRatio * span)
                            continue;
                        double balDiff = Math.Abs(a0 - a1);
                        double tieTol = 1e-12 * Math.Sqrt(chartArea3);
                        if (seam3 < bestSeam - tieTol || (Math.Abs(seam3 - bestSeam) <= tieTol && balDiff < bestBalanceDiff)) {
                            bestSeam = seam3;
                            bestBalanceDiff = balDiff;
                            bestGroups = groups;
                        }
                    }
                }
                if (bestGroups != null)
                    break;
            }
            if (bestGroups == null)
                return false;

            var pieces = new Chart[2];
            for (int pi = 0; pi < 2; ++pi) {
                List<int> g = bestGroups[pi];
                var sub = new DMesh3();
                var map = new Dictionary<int, int>(g.Count);
                var subUV = new List<Vector2d>(g.Count);
                var subToWorkV = new List<int>(g.Count);
                var subToWorkT = new int[g.Count];
                for (int k = 0; k < g.Count; ++k) {
                    int tid = g[k];
                    Index3i t = mesh.GetTriangle(tid);
                    Index3i nt = Index3i.Zero;
                    for (int j = 0; j < 3; ++j) {
                        int nv;
                        if (!map.TryGetValue(t[j], out nv)) {
                            nv = sub.AppendVertex(mesh.GetVertex(t[j]));
                            map[t[j]] = nv;
                            subUV.Add(c.UV[t[j]]);
                            subToWorkV.Add(c.ToWorkV[t[j]]);
                        }
                        nt[j] = nv;
                    }
                    sub.AppendTriangle(nt);
                    subToWorkT[k] = c.ToWorkT[tid];
                }
                string why;
                if (!MeshDiscCut.IsDiscs(sub, out why))
                    return false;
                Vector2d[] pUV = subUV.ToArray();
                ParameterizationDistortion d = ParameterizationDistortion.Compute(sub, pUV);
                bool within = c.Injective && d.Triangles > 0
                    ? d.MeanAreaDistortion <= MaxAreaDistortion && d.MeanConformal <= MaxConformalDistortion
                    : c.Injective;
                pieces[pi] = new Chart() {
                    Disc = sub,
                    UV = pUV,
                    ToWorkV = subToWorkV.ToArray(),
                    ToWorkT = subToWorkT,
                    Injective = c.Injective,
                    Info = new ChartInfo() {
                        Triangles = sub.TriangleCount,
                        Method = c.Info.Method,
                        Cones = pi == 0 ? c.Info.Cones : 0,
                        Distortion = d,
                        WithinLimits = within
                    }
                };
            }
            first = pieces[0];
            second = pieces[1];
            return true;
        }

        bool trySplitLongCharts(List<Chart> origCharts, double origCoverage, double origAchievedPadding, bool origPaddingLowered,
            int origChartsOverLimit, out List<Chart> bestCharts, out DMesh3 bestAtlas, out Vector2d[] bestBaseUV, out Vector2d[] bestUV,
            out int[] bestToV, out int[] bestToT, out int[] bestChartOf, out List<int[]> bestDiscToT, out List<ChartInfo> bestInfos,
            out int bestChartsOverLimit, out double bestCoverage, out double bestAchievedPadding, out bool bestPaddingLowered,
            out UVOverlap bestOverlap, out UVPacker bestPacker, out ParameterizationResult bestPr)
        {
            bestCharts = null; bestAtlas = null; bestBaseUV = null; bestUV = null; bestToV = null; bestToT = null;
            bestChartOf = null; bestDiscToT = null; bestInfos = null; bestOverlap = null;
            bestPacker = null; bestPr = null;
            bestChartsOverLimit = origChartsOverLimit;
            bestCoverage = origCoverage;
            bestAchievedPadding = origAchievedPadding;
            bestPaddingLowered = origPaddingLowered;

            int maxExtra = Math.Min(MaxLongChartExtraCharts, Math.Max(0, MaxCharts - origCharts.Count));
            if (maxExtra <= 0)
                return false;

            double totalArea3 = 0;
            foreach (Chart c in origCharts)
                foreach (int tid in c.Disc.TriangleIndices())
                    totalArea3 += c.Disc.GetTriArea(tid);
            if (!(totalArea3 > 0) || !MathUtil.IsFinite(totalArea3))
                return false;
            double sqrtTotal = Math.Sqrt(totalArea3);

            var metrics = new Dictionary<Chart, (double LongSide, Vector2d Axis, double MinP, double MaxP)>();
            bool anyLong = false;
            foreach (Chart c in origCharts) {
                double ls, mn, mx; Vector2d ax;
                if (measureChartLongSide(c, sqrtTotal, out ls, out ax, out mn, out mx)) {
                    metrics[c] = (ls, ax, mn, mx);
                    if (ls > LongChartSideThreshold) anyLong = true;
                }
            }
            if (!anyLong)
                return false;

            var cur = new List<Chart>(origCharts);
            var skip = new HashSet<Chart>();
            bool found = false;
            while (cur.Count - origCharts.Count < maxExtra) {
                int bestIdx = -1;
                double bestL = LongChartSideThreshold;
                for (int i = 0; i < cur.Count; ++i) {
                    if (skip.Contains(cur[i])) continue;
                    (double LongSide, Vector2d Axis, double MinP, double MaxP) m;
                    if (metrics.TryGetValue(cur[i], out m) && m.LongSide > bestL) {
                        bestL = m.LongSide;
                        bestIdx = i;
                    }
                }
                if (bestIdx < 0)
                    break;
                Chart target = cur[bestIdx];
                var tm = metrics[target];
                Chart p0, p1;
                if (!splitChartInTwo(target, tm.Axis, tm.MinP, tm.MaxP, out p0, out p1)) {
                    skip.Add(target);
                    continue;
                }
                // Do not let splitting a chart raise ChartsOverLimit (e.g. turn Success into DistortionLimitExceeded)
                // or leave the split in cur where it would block later splits on other charts.
                int deltaOver = (p0.Info.WithinLimits ? 0 : 1) + (p1.Info.WithinLimits ? 0 : 1) - (target.Info.WithinLimits ? 0 : 1);
                if (deltaOver > 0) {
                    skip.Add(target);
                    continue;
                }
                double ls, mn, mx; Vector2d ax;
                if (measureChartLongSide(p0, sqrtTotal, out ls, out ax, out mn, out mx)) metrics[p0] = (ls, ax, mn, mx);
                if (measureChartLongSide(p1, sqrtTotal, out ls, out ax, out mn, out mx)) metrics[p1] = (ls, ax, mn, mx);

                cur.RemoveAt(bestIdx);
                cur.Insert(bestIdx, p1);
                cur.Insert(bestIdx, p0);

                DMesh3 cAtlas; Vector2d[] cUV; int[] cToV, cToT, cChartOf; List<int[]> cDiscToT; List<ChartInfo> cInfos; int cOverLimit;
                buildAtlas(cur, out cAtlas, out cUV, out cToV, out cToT, out cChartOf, out cDiscToT, out cInfos, out cOverLimit);
                var packer = new UVPacker(cAtlas) { UV = cUV, Padding = Padding, ScaleChartsToSurfaceArea = true };
                ParameterizationResult pr = packer.Compute();
                if (!pr.Succeeded)
                    continue;
                bool padLowered = !pr.Converged;
                if (padLowered && !origPaddingLowered)
                    continue;
                if (origPaddingLowered && packer.AchievedPadding < origAchievedPadding - 1e-12)
                    continue;
                if (packer.Coverage <= bestCoverage)
                    continue;
                bool overflow = false;
                foreach (int v in cAtlas.VertexIndices()) {
                    Vector2f f = (Vector2f)pr.UV[v];
                    if (!MathUtil.IsFinite(f.x) || !MathUtil.IsFinite(f.y)) { overflow = true; break; }
                }
                if (overflow)
                    continue;
                UVOverlap ov = UVOverlap.Compute(cAtlas, pr.UV);
                if (ov.OverlappingPairs > 0 || ov.InvertedTriangles > 0 || CollapsedTriangles(cAtlas, ov) > 0)
                    continue;

                found = true;
                bestCharts = new List<Chart>(cur);
                bestAtlas = cAtlas;
                bestBaseUV = cUV;
                bestUV = pr.UV;
                bestToV = cToV;
                bestToT = cToT;
                bestChartOf = cChartOf;
                bestDiscToT = cDiscToT;
                bestInfos = cInfos;
                bestChartsOverLimit = cOverLimit;
                bestCoverage = packer.Coverage;
                bestAchievedPadding = packer.AchievedPadding;
                bestPaddingLowered = padLowered;
                bestOverlap = ov;
                bestPacker = packer;
                bestPr = pr;
            }
            return found && bestCoverage - origCoverage >= MinLongChartCoverageGain;
        }

        internal bool TrySplitChartForTest(DMesh3 mesh, Vector2d[] uv, out int chartCount, out double coverage, out UVOverlap overlap)
        {
            Mesh = mesh;
            work = mesh;
            workToV = new int[mesh.MaxVertexID];
            foreach (int v in mesh.VertexIndices()) workToV[v] = v;
            workToT = new int[mesh.MaxTriangleID];
            foreach (int t in mesh.TriangleIndices()) workToT[t] = t;
            var c = new Chart() {
                Disc = mesh,
                UV = uv,
                ToWorkV = workToV,
                ToWorkT = workToT,
                Injective = true,
                Info = new ChartInfo() {
                    Triangles = mesh.TriangleCount,
                    Method = "test",
                    Distortion = ParameterizationDistortion.Compute(mesh, uv),
                    WithinLimits = true
                }
            };
            var orig = new List<Chart> { c };
            var basePacker = new UVPacker(mesh) { UV = uv, Padding = Padding, ScaleChartsToSurfaceArea = true };
            ParameterizationResult basePr = basePacker.Compute();
            if (!basePr.Succeeded)
                throw new InvalidOperationException("baseline pack failed: " + basePr.Error);
            List<Chart> sCharts; DMesh3 sAtlas; Vector2d[] sUV; int[] sToV, sToT, sChartOf; List<int[]> sDiscToT; List<ChartInfo> sInfos;
            int sOverLimit; double sCov, sPad; bool sPadLow; UVOverlap sOv;
            bool accepted = trySplitLongCharts(orig, basePacker.Coverage, basePacker.AchievedPadding, !basePr.Converged, 0,
                out sCharts, out sAtlas, out _, out sUV, out sToV, out sToT, out sChartOf, out sDiscToT, out sInfos,
                out sOverLimit, out sCov, out sPad, out sPadLow, out sOv, out _, out _);
            if (accepted) {
                chartCount = sCharts.Count;
                coverage = sCov;
                overlap = sOv;
            } else {
                chartCount = orig.Count;
                coverage = basePacker.Coverage;
                overlap = UVOverlap.Compute(mesh, basePr.UV);
            }
            return accepted;
        }

        Dictionary<int, int> buildPreChartMap(List<Chart> preSplitCharts, int triCount)
        {
            var map = new Dictionary<int, int>(triCount);
            for (int pi = 0; pi < preSplitCharts.Count; ++pi) {
                int[] wts = preSplitCharts[pi].ToWorkT;
                for (int k = 0; k < wts.Length; ++k)
                    map[workToT[wts[k]]] = pi;
            }
            return map;
        }

        List<Chart> revertMarked(List<Chart> preSplitCharts, bool[] revert, ref int mergedCount)
        {
            var reverted = new List<Chart>(preSplitCharts.Count);
            for (int pi = 0; pi < preSplitCharts.Count; ++pi) {
                if (revert[pi]) {
                    List<Chart> leaves = preSplitCharts[pi].PreMergeLeaves;
                    reverted.AddRange(leaves);
                    mergedCount -= (leaves.Count - 1);
                } else
                    reverted.Add(preSplitCharts[pi]);
            }
            return reverted;
        }

        List<Chart> unfoldToCharts(IList<int> regionTris, ref long stepCounter)
        {
            List<UVGreedyUnfolder.UnfoldedChart> unfolded = UVGreedyUnfolder.Unfold(work, regionTris, MaxConformalDistortion, ref stepCounter);
            return wrapUnfoldedCharts(unfolded);
        }

        List<Chart> splitToSingleTriangleCharts(IList<int> regionTris)
        {
            List<UVGreedyUnfolder.UnfoldedChart> singles = UVGreedyUnfolder.SplitToSingleTriangles(work, regionTris);
            return wrapUnfoldedCharts(singles);
        }

        List<Chart> wrapUnfoldedCharts(List<UVGreedyUnfolder.UnfoldedChart> unfolded)
        {
            var result = new List<Chart>(unfolded.Count);
            foreach (var uc in unfolded) {
                var c = new Chart {
                    Disc = uc.Disc,
                    ToWorkV = uc.ToWorkV,
                    ToWorkT = uc.ToWorkT
                };
                c.Info.Triangles = uc.Disc.TriangleCount;
                if (uc.IsPoint) {
                    evaluate(c, pointLayout(uc.Disc), "point");
                } else {
                    var pr = new ParameterizationResult {
                        UV = uc.UV,
                        Distortion = ParameterizationDistortion.Compute(uc.Disc, uc.UV)
                    };
                    evaluate(c, pr, "unfold");
                }
                result.Add(c);
            }
            return result;
        }

        static List<int> chartWorkTriangles(Chart c)
        {
            var list = new List<int>(c.Disc.TriangleCount);
            foreach (int dt in c.Disc.TriangleIndices())
                list.Add(c.ToWorkT[dt]);
            return list;
        }

        void computeSeamAndDistortion(DMesh3 atlas, Vector2d[] uvForDistortion, ParameterizationDistortion preDistortion)
        {
            SeamLength = 0;
            // seams: atlas boundary edges on interior input edges (each seam edge has two sides)
            foreach (int eid in atlas.BoundaryEdgeIndices()) {
                Index2i ev = atlas.GetEdgeV(eid);
                int ie = Mesh.FindEdge(AtlasToInputVertex[ev.a], AtlasToInputVertex[ev.b]);
                if (ie != DMesh3.InvalidID && !Mesh.IsBoundaryEdge(ie))
                    SeamLength += 0.5 * atlas.GetVertex(ev.a).Distance(atlas.GetVertex(ev.b));
            }
            Distortion = preDistortion ?? ParameterizationDistortion.Compute(atlas, uvForDistortion);
        }

        void packAndEvaluate(List<Chart> inputCharts, bool allowOutline, bool allowLongSplit, out bool overflow, out string packError, bool computeMetrics = true)
        {
            preSplitCharts = inputCharts;
            charts = inputCharts;
            Status = UVAtlasStatus.Success;
            Error = null;
            SeamLength = 0;
            Distortion = null;
            Coverage = 0;
            AchievedPadding = 0;
            PaddingLowered = false;
            UsedOutlinePacking = false;

            DMesh3 atlas; Vector2d[] uvArr; int[] toVArr, toTArr, chartOfArr; List<int[]> discToT; List<ChartInfo> infos; int overLimit;
            buildAtlas(charts, out atlas, out uvArr, out toVArr, out toTArr, out chartOfArr, out discToT, out infos, out overLimit);
            discToAtlasT = discToT;
            Charts = infos;
            ChartsOverLimit = overLimit;
            AtlasMesh = atlas;
            AtlasToInputVertex = toVArr;
            AtlasToInputTriangle = toTArr;
            TriangleChart = chartOfArr;
            ChartCount = charts.Count;
            UV = uvArr;

            packError = null;
            UVOverlap precomputedOverlap = null;
            Vector2d[] unitUV = null;           // unpacked UVs at unit scale, for Distortion (both sides of it at unit scale)
            UVOverlap preOverlap = null;
            int preCollapsed = 0;
            int? packZeroArea = null;
            ParameterizationDistortion preDistortion = null;
            if (Pack) {
                var packer = new UVPacker(atlas) { UV = UV, Padding = Padding, ScaleChartsToSurfaceArea = true };
                ParameterizationResult pr = packer.Compute();
                if (pr.Succeeded) {
                    Vector2d[] packInputUV = UV;
                    UV = pr.UV;
                    Coverage = packer.Coverage;
                    AchievedPadding = packer.AchievedPadding;
                    PaddingLowered = !pr.Converged;
                    packZeroArea = packer.ZeroAreaInputTriangles;
                    if (allowLongSplit && Method != Methods.SingleChart && Method != Methods.Cones) {
                        List<Chart> sCharts; DMesh3 sAtlas; Vector2d[] sBaseUV, sUV; int[] sToV, sToT, sChartOf; List<int[]> sDiscToT; List<ChartInfo> sInfos;
                        int sOverLimit; double sCov, sPad; bool sPadLow; UVOverlap sOv; UVPacker sPacker; ParameterizationResult sPr;
                        if (trySplitLongCharts(charts, Coverage, AchievedPadding, PaddingLowered, ChartsOverLimit,
                            out sCharts, out sAtlas, out sBaseUV, out sUV, out sToV, out sToT, out sChartOf, out sDiscToT, out sInfos,
                            out sOverLimit, out sCov, out sPad, out sPadLow, out sOv, out sPacker, out sPr)) {
                            charts = sCharts;
                            atlas = sAtlas;
                            AtlasMesh = sAtlas;
                            packInputUV = sBaseUV;
                            UV = sUV;
                            AtlasToInputVertex = sToV;
                            AtlasToInputTriangle = sToT;
                            TriangleChart = sChartOf;
                            discToAtlasT = sDiscToT;
                            Charts = sInfos;
                            ChartCount = sCharts.Count;
                            ChartsOverLimit = sOverLimit;
                            Coverage = sCov;
                            AchievedPadding = sPad;
                            PaddingLowered = sPadLow;
                            precomputedOverlap = sOv;
                            packer = sPacker;
                            pr = sPr;
                            packZeroArea = sPacker.ZeroAreaInputTriangles;
                        }
                    }
                    if (allowOutline) {
                        var outPacker = new UVOutlinePacker(atlas) { UV = packInputUV, Padding = Padding, ScaleChartsToSurfaceArea = true };
                        ParameterizationResult opr = outPacker.ComputeWithBaseline(packer, pr, false);
                        if (!outPacker.UsedFallback && opr.Succeeded) {
                            UV = opr.UV;
                            Coverage = outPacker.Coverage;
                            AchievedPadding = outPacker.AchievedPadding;
                            PaddingLowered = outPacker.AchievedPadding < Padding - 1e-9;
                            preOverlap = outPacker.FinalOverlap;
                            preCollapsed = outPacker.CollapsedCount;
                            preDistortion = opr.Distortion;
                            UsedOutlinePacking = true;
                        }
                    }
                } else
                    packError = "packing failed (" + pr.Status + "): " + pr.Error;   // fails closed below: the UVs are unpacked
            }
            if (!Pack && scaleExp != 0) {
                // unpacked UVs are in surface lengths: back to the input's scale (the per-chart tests below use the unit-scale
                // chart UVs; the float range is checked on the stored UVs). The packer refuses only charts of zero size, whose
                // UVs are at one point: the same at every scale.
                unitUV = UV;
                UV = new Vector2d[unitUV.Length];
                for (int v = 0; v < UV.Length; ++v)
                    UV[v] = new Vector2d(ExactPoint3.ScaleB(unitUV[v].x, scaleExp), ExactPoint3.ScaleB(unitUV[v].y, scaleExp));
            }
            foreach (int v in atlas.VertexIndices())
                atlas.SetVertexUV(v, (Vector2f)UV[v]);

            if (computeMetrics)
                computeSeamAndDistortion(atlas, unitUV ?? UV, preDistortion);
            if (Pack) {
                Overlap = preOverlap ?? precomputedOverlap ?? UVOverlap.Compute(atlas, UV, OverlapMaxReportedPairs);
                StoredOverlap = UVOverlap.Compute(atlas, storedUV(UV), OverlapMaxReportedPairs);
            } else {
                // charts are not placed: test each chart by itself, with the triangle ids of AtlasMesh
                Overlap = new UVOverlap { MaxReportedPairs = OverlapMaxReportedPairs };
                StoredOverlap = new UVOverlap { MaxReportedPairs = OverlapMaxReportedPairs };
                for (int ci = 0; ci < charts.Count; ++ci) {
                    Chart c = charts[ci];
                    merge(Overlap, UVOverlap.Compute(c.Disc, c.UV, OverlapMaxReportedPairs), discToAtlasT[ci]);
                    merge(StoredOverlap, UVOverlap.Compute(c.Disc, storedUV(c.UV), OverlapMaxReportedPairs), discToAtlasT[ci]);
                }
            }
            CollapsedTriangleCount = preOverlap != null ? preCollapsed : CollapsedTriangles(atlas, Overlap);
            ZeroAreaInputTriangles = Pack ? (packZeroArea ?? 0) : Overlap.DegenerateTriangles - CollapsedTriangleCount;
            FloatRoundingDefects = StoredOverlap.OverlappingPairs + StoredOverlap.InvertedTriangles + CollapsedTriangles(atlas, StoredOverlap);
            overflow = false;
            foreach (int v in atlas.VertexIndices()) {
                Vector2f f = atlas.GetVertexUV(v);
                if (!MathUtil.IsFinite(f.x) || !MathUtil.IsFinite(f.y)) overflow = true;
            }
            int effectiveBudget = Math.Max(MaxCharts, ComponentCount);
            bool overChartBudget = ChartCount > effectiveBudget;
            string roundingNote = FloatRoundingDefects > 0
                ? FloatRoundingDefects + " stored-float UV rounding defect" + (FloatRoundingDefects == 1 ? " remains" : "s remain") + " (double UVs are valid)"
                : null;
            if (packError != null) {
                Status = UVAtlasStatus.Failed;
                Error = packError;
            } else if (Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0 || overflow) {
                Status = UVAtlasStatus.Failed;
                Error = Overlap.OverlappingPairs + " overlapping UV triangle pairs, " + Overlap.InvertedTriangles + " inverted UV triangles, "
                    + CollapsedTriangleCount + " UV triangles of zero area on non-degenerate surface triangles"
                    + (overflow ? ", UVs out of the float range" : "");
            } else if (ChartsOverLimit > 0) {
                Status = UVAtlasStatus.DistortionLimitExceeded;
                string why;
                if (Method == Methods.SingleChart)
                    why = "";
                else if (ComponentCount > 1 && ComponentCount >= MaxCharts)
                    why = "; the mesh has " + ComponentCount + " components, so MaxCharts = " + MaxCharts + " leaves none for splits; a value above " + ComponentCount + " may help";
                else if (ChartCount >= MaxCharts)
                    why = "; the chart limit MaxCharts = " + MaxCharts + " is reached, a higher one may help";
                else
                    why = "";
                string overNote = overChartBudget
                    ? "; fallback unfolding needed " + ChartCount + " charts, exceeding MaxCharts = " + MaxCharts
                    : "";
                Error = ChartsOverLimit + " of " + ChartCount + " charts exceed the distortion limits" + why + overNote
                    + (roundingNote != null ? "; " + roundingNote : "");
            } else if (overChartBudget) {
                Status = UVAtlasStatus.ChartLimitExceeded;
                Error = "fallback unfolding needed " + ChartCount + " charts, exceeding MaxCharts = " + MaxCharts
                    + (roundingNote != null ? "; " + roundingNote : "");
            } else {
                Status = UVAtlasStatus.Success;
                Error = roundingNote;   // null when clean; names leftover float rounding defects when > 0
            }
        }

        void collectDefectiveCharts(bool includeStored, out Dictionary<int, HashSet<int>> badWorkTrisByChart, out bool crossChart)
        {
            var bad = new Dictionary<int, HashSet<int>>();
            bool cross = false;
            var atlasToWorkT = new int[AtlasMesh.MaxTriangleID];
            for (int ci = 0; ci < charts.Count; ++ci) {
                int[] dToA = discToAtlasT[ci];
                int[] dToW = charts[ci].ToWorkT;
                for (int dt = 0; dt < dToA.Length; ++dt)
                    if (dt < dToW.Length)
                        atlasToWorkT[dToA[dt]] = dToW[dt];
            }
            Action<int> flagAtlasTri = at => {
                if (at < 0 || at >= TriangleChart.Length) return;
                int ci = TriangleChart[at];
                HashSet<int> set;
                if (!bad.TryGetValue(ci, out set))
                    bad[ci] = set = new HashSet<int>();
                set.Add(atlasToWorkT[at]);
            };
            Action<UVOverlap> collectFrom = ov => {
                if (ov == null) return;
                foreach (Index2i p in ov.Pairs) {
                    if (p.a >= 0 && p.a < TriangleChart.Length && p.b >= 0 && p.b < TriangleChart.Length
                        && TriangleChart[p.a] != TriangleChart[p.b])
                        cross = true;
                    flagAtlasTri(p.a);
                    flagAtlasTri(p.b);
                }
                foreach (int t in ov.InvertedTriangleIds)
                    flagAtlasTri(t);
                foreach (int t in ov.DegenerateTriangleIds) {
                    Index3i tri = AtlasMesh.GetTriangle(t);
                    if (!new TriangleFrame(AtlasMesh.GetVertex(tri.a), AtlasMesh.GetVertex(tri.b), AtlasMesh.GetVertex(tri.c)).Degenerate)
                        flagAtlasTri(t);
                }
            };
            collectFrom(Overlap);
            if (includeStored)
                collectFrom(StoredOverlap);

            // If Pairs was truncated at MaxReportedPairs, inspect every chart's placed UVs directly.
            bool truncatedDouble = Overlap != null && Overlap.OverlappingPairs > Overlap.Pairs.Count;
            bool truncatedStored = includeStored && StoredOverlap != null && StoredOverlap.OverlappingPairs > StoredOverlap.Pairs.Count;
            if (truncatedDouble || truncatedStored) {
                var trisByChart = new Dictionary<int, List<int>>();
                foreach (int at in AtlasMesh.TriangleIndices()) {
                    int ci = TriangleChart[at];
                    List<int> list;
                    if (!trisByChart.TryGetValue(ci, out list))
                        trisByChart[ci] = list = new List<int>();
                    list.Add(at);
                }
                foreach (var kv in trisByChart) {
                    List<int> atList = kv.Value;
                    var sub = new DMesh3(MeshComponents.None);
                    var vmap = new Dictionary<int, int>(atList.Count * 2);
                    var subUv = new List<Vector2d>(atList.Count * 2);
                    var subToAtlas = new List<int>(atList.Count);
                    for (int i = 0; i < atList.Count; ++i) {
                        int at = atList[i];
                        Index3i tri = AtlasMesh.GetTriangle(at);
                        int a, b, c;
                        if (!vmap.TryGetValue(tri.a, out a)) { a = sub.AppendVertex(AtlasMesh.GetVertex(tri.a)); vmap[tri.a] = a; subUv.Add(includeStored ? (Vector2d)(Vector2f)UV[tri.a] : UV[tri.a]); }
                        if (!vmap.TryGetValue(tri.b, out b)) { b = sub.AppendVertex(AtlasMesh.GetVertex(tri.b)); vmap[tri.b] = b; subUv.Add(includeStored ? (Vector2d)(Vector2f)UV[tri.b] : UV[tri.b]); }
                        if (!vmap.TryGetValue(tri.c, out c)) { c = sub.AppendVertex(AtlasMesh.GetVertex(tri.c)); vmap[tri.c] = c; subUv.Add(includeStored ? (Vector2d)(Vector2f)UV[tri.c] : UV[tri.c]); }
                        sub.AppendTriangle(a, b, c);
                        subToAtlas.Add(at);
                    }
                    UVOverlap subOv = UVOverlap.Compute(sub, subUv, int.MaxValue);
                    foreach (Index2i p in subOv.Pairs) {
                        flagAtlasTri(subToAtlas[p.a]);
                        flagAtlasTri(subToAtlas[p.b]);
                    }
                    foreach (int t in subOv.InvertedTriangleIds)
                        flagAtlasTri(subToAtlas[t]);
                    foreach (int t in subOv.DegenerateTriangleIds) {
                        Index3i tri = sub.GetTriangle(t);
                        if (!new TriangleFrame(sub.GetVertex(tri.a), sub.GetVertex(tri.b), sub.GetVertex(tri.c)).Degenerate)
                            flagAtlasTri(subToAtlas[t]);
                    }
                }
            }
            badWorkTrisByChart = bad;
            crossChart = cross;
        }

        List<Chart> preSplitCharts;

        sealed class PackSnapshot
        {
            public List<Chart> PreSplitCharts;
            public List<Chart> ChartsList;
            public DMesh3 AtlasMesh;
            public Vector2d[] UV;
            public int[] AtlasToInputVertex;
            public int[] AtlasToInputTriangle;
            public int[] TriangleChart;
            public List<int[]> DiscToAtlasT;
            public List<ChartInfo> Charts;
            public int ChartCount;
            public int ChartsOverLimit;
            public double Coverage;
            public double AchievedPadding;
            public bool PaddingLowered;
            public bool UsedOutlinePacking;
            public UVOverlap Overlap;
            public UVOverlap StoredOverlap;
            public int CollapsedTriangleCount;
            public int ZeroAreaInputTriangles;
            public int FloatRoundingDefects;
            public int MergedChartCount;
            public int UnfoldedChartCount;
            public UVAtlasStatus Status;
            public string Error;
            public double SeamLength;
            public ParameterizationDistortion Distortion;
            public bool MetricsDirty;
            public bool Overflow;
            public string PackError;
        }

        PackSnapshot saveSnapshot(bool metricsDirty, bool overflow, string packError)
        {
            return new PackSnapshot {
                PreSplitCharts = preSplitCharts,
                ChartsList = charts,
                AtlasMesh = AtlasMesh,
                UV = UV,
                AtlasToInputVertex = AtlasToInputVertex,
                AtlasToInputTriangle = AtlasToInputTriangle,
                TriangleChart = TriangleChart,
                DiscToAtlasT = discToAtlasT,
                Charts = Charts,
                ChartCount = ChartCount,
                ChartsOverLimit = ChartsOverLimit,
                Coverage = Coverage,
                AchievedPadding = AchievedPadding,
                PaddingLowered = PaddingLowered,
                UsedOutlinePacking = UsedOutlinePacking,
                Overlap = Overlap,
                StoredOverlap = StoredOverlap,
                CollapsedTriangleCount = CollapsedTriangleCount,
                ZeroAreaInputTriangles = ZeroAreaInputTriangles,
                FloatRoundingDefects = FloatRoundingDefects,
                MergedChartCount = MergedChartCount,
                UnfoldedChartCount = UnfoldedChartCount,
                Status = Status,
                Error = Error,
                SeamLength = SeamLength,
                Distortion = Distortion,
                MetricsDirty = metricsDirty,
                Overflow = overflow,
                PackError = packError
            };
        }

        void restoreSnapshot(PackSnapshot s, out bool metricsDirty, out bool overflow, out string packError)
        {
            preSplitCharts = s.PreSplitCharts;
            charts = s.ChartsList;
            AtlasMesh = s.AtlasMesh;
            UV = s.UV;
            AtlasToInputVertex = s.AtlasToInputVertex;
            AtlasToInputTriangle = s.AtlasToInputTriangle;
            TriangleChart = s.TriangleChart;
            discToAtlasT = s.DiscToAtlasT;
            Charts = s.Charts;
            ChartCount = s.ChartCount;
            ChartsOverLimit = s.ChartsOverLimit;
            Coverage = s.Coverage;
            AchievedPadding = s.AchievedPadding;
            PaddingLowered = s.PaddingLowered;
            UsedOutlinePacking = s.UsedOutlinePacking;
            Overlap = s.Overlap;
            StoredOverlap = s.StoredOverlap;
            CollapsedTriangleCount = s.CollapsedTriangleCount;
            ZeroAreaInputTriangles = s.ZeroAreaInputTriangles;
            FloatRoundingDefects = s.FloatRoundingDefects;
            MergedChartCount = s.MergedChartCount;
            UnfoldedChartCount = s.UnfoldedChartCount;
            Status = s.Status;
            Error = s.Error;
            SeamLength = s.SeamLength;
            Distortion = s.Distortion;
            metricsDirty = s.MetricsDirty;
            overflow = s.Overflow;
            packError = s.PackError;
        }

        static int doubleDefectCount(PackSnapshot s)
        {
            return (s.Overlap != null ? s.Overlap.OverlappingPairs + s.Overlap.InvertedTriangles : 0) + s.CollapsedTriangleCount;
        }

        static bool isBetterDoubleState(PackSnapshot candidate, PackSnapshot best)
        {
            int cDouble = doubleDefectCount(candidate);
            int bDouble = doubleDefectCount(best);
            if (cDouble != bDouble) return cDouble < bDouble;
            return candidate.Coverage > best.Coverage;
        }

        bool isAcceptableFloatState(PackSnapshot cur, PackSnapshot pre, PackSnapshot best, int effectiveBudget)
        {
            if (doubleDefectCount(cur) > 0) return false;
            if (cur.ChartCount > effectiveBudget) return false;
            if (cur.ChartsOverLimit > pre.ChartsOverLimit) return false;
            if (Pack) {
                if (cur.Coverage < MinFloatRepairCoverageRatio * pre.Coverage) return false;
                if (cur.PaddingLowered && !pre.PaddingLowered) return false;
                if (pre.PaddingLowered && cur.AchievedPadding < pre.AchievedPadding - 1e-12) return false;
            }
            int cStored = cur.StoredOverlap != null ? cur.StoredOverlap.OverlappingPairs + cur.StoredOverlap.InvertedTriangles : int.MaxValue;
            int bStored = best.StoredOverlap != null ? best.StoredOverlap.OverlappingPairs + best.StoredOverlap.InvertedTriangles : int.MaxValue;
            if (cStored != bStored) return cStored < bStored;
            return cur.FloatRoundingDefects < best.FloatRoundingDefects;
        }

        void appendUnfoldedOrSplit(List<Chart> nextCharts, Chart ch, HashSet<int> badWork, bool forceSingleTriangles)
        {
            List<int> allWork = chartWorkTriangles(ch);
            if (forceSingleTriangles) {
                nextCharts.AddRange(splitToSingleTriangleCharts(allWork));
            } else if (ch.Info.Method != "unfold") {
                nextCharts.AddRange(unfoldToCharts(allWork, ref globalUnfoldSteps));
            } else if (badWork.Count < allWork.Count) {
                var badList = new List<int>(badWork);
                var keepList = new List<int>(allWork.Count);
                for (int k = 0; k < allWork.Count; ++k)
                    if (!badWork.Contains(allWork[k]))
                        keepList.Add(allWork[k]);
                if (keepList.Count > 0)
                    nextCharts.AddRange(unfoldToCharts(keepList, ref globalUnfoldSteps));
                nextCharts.AddRange(splitToSingleTriangleCharts(badList));
            } else {
                nextCharts.AddRange(splitToSingleTriangleCharts(allWork));
            }
        }

        void assemble(double totalWorkArea, bool restoreScale = true, bool allowLongSplit = true)
        {
            bool allowOutline = UseOutlinePacking;
            bool outlineBlocked = false;
            bool metricsDirty = false;
            bool overflow;
            string packError;
            packAndEvaluate(charts, allowOutline, allowLongSplit, out overflow, out packError);

            int effectiveBudget = Math.Max(MaxCharts, ComponentCount);
            bool doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;

            // Post-pack scale-cap guard (#4744): if a merged chart limits the packed atlas scale (its placed bounding
            // box touches the usable border) and its area-normalized longest side is strictly longer than each of its
            // pre-merge leaves, revert those merged charts and re-pack, keeping the layout only if coverage improves.
            if (Pack && UseMergeScaleGuard && totalWorkArea > 0) {
                double sqrtTotal = Math.Sqrt(totalWorkArea);
                for (int pass = 0; pass < 3 && packError == null && !overflow && !doubleBad && MergedChartCount > 0; ++pass) {
                    List<Chart> pre = preSplitCharts;
                    Dictionary<int, int> preMap = buildPreChartMap(pre, AtlasMesh.TriangleCount);
                    var minU = new double[pre.Count];
                    var maxU = new double[pre.Count];
                    var minV = new double[pre.Count];
                    var maxV = new double[pre.Count];
                    for (int pi = 0; pi < pre.Count; ++pi) {
                        minU[pi] = minV[pi] = double.PositiveInfinity;
                        maxU[pi] = maxV[pi] = double.NegativeInfinity;
                    }
                    foreach (int at in AtlasMesh.TriangleIndices()) {
                        int pi;
                        if (!preMap.TryGetValue(AtlasToInputTriangle[at], out pi) || pre[pi].PreMergeLeaves == null)
                            continue;
                        Index3i tri = AtlasMesh.GetTriangle(at);
                        for (int j = 0; j < 3; ++j) {
                            Vector2d uv = UV[tri[j]];
                            if (uv.x < minU[pi]) minU[pi] = uv.x;
                            if (uv.x > maxU[pi]) maxU[pi] = uv.x;
                            if (uv.y < minV[pi]) minV[pi] = uv.y;
                            if (uv.y > maxV[pi]) maxV[pi] = uv.y;
                        }
                    }
                    double usableEff = UsedOutlinePacking
                        ? (double)(256 - 2 * (int)Math.Ceiling(Padding * 256)) / 256.0
                        : Math.Max(0.0, 1.0 - 2.0 * AchievedPadding);
                    double borderThresh = 0.98 * usableEff;
                    var revert = new bool[pre.Count];
                    bool anyRevert = false;
                    for (int pi = 0; pi < pre.Count; ++pi) {
                        if (pre[pi].PreMergeLeaves == null || double.IsPositiveInfinity(minU[pi]))
                            continue;
                        double packedSide = Math.Max(maxU[pi] - minU[pi], maxV[pi] - minV[pi]);
                        if (!(packedSide >= borderThresh))
                            continue;
                        double mcLong; Vector2d axM; double mnM, mxM;
                        if (!measureChartLongSide(pre[pi], sqrtTotal, out mcLong, out axM, out mnM, out mxM))
                            continue;
                        double maxLeafLong = 0;
                        foreach (Chart leaf in pre[pi].PreMergeLeaves) {
                            double ll; Vector2d axL; double mnL, mxL;
                            if (measureChartLongSide(leaf, sqrtTotal, out ll, out axL, out mnL, out mxL) && ll > maxLeafLong)
                                maxLeafLong = ll;
                        }
                        if (mcLong > maxLeafLong * (1.0 + 1e-6)) {
                            revert[pi] = true;
                            anyRevert = true;
                        }
                    }
                    if (!anyRevert)
                        break;
                    PackSnapshot saved = saveSnapshot(metricsDirty, overflow, packError);
                    int candMerged = MergedChartCount;
                    List<Chart> reverted = revertMarked(pre, revert, ref candMerged);
                    if (reverted.Count > effectiveBudget)
                        break;
                    MergedChartCount = candMerged;
                    packAndEvaluate(reverted, allowOutline, allowLongSplit, out overflow, out packError);
                    bool candDoubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                    if (packError == null && !overflow && !candDoubleBad
                        && FloatRoundingDefects <= saved.FloatRoundingDefects && Coverage > saved.Coverage + 1e-9) {
                        doubleBad = false;
                        metricsDirty = false;
                    } else {
                        restoreSnapshot(saved, out metricsDirty, out overflow, out packError);
                        doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                        break;
                    }
                }
            }

            // Post-pack real-place float-rounding guard (#4744): inspect every merged chart using its stored float UVs
            // at its real placed position. Revert any merged chart with real defects, re-pack, and keep whichever
            // layout has strictly fewer real FloatRoundingDefects (before invoking greedy unfolding below).
            if (UseMergeFloatGuard && Pack) {
                for (int pass = 0; pass < 3 && packError == null && !overflow && !doubleBad && MergedChartCount > 0 && FloatRoundingDefects > 0; ++pass) {
                    List<Chart> pre = preSplitCharts;
                    Dictionary<int, int> preMap = buildPreChartMap(pre, AtlasMesh.TriangleCount);
                    var revert = new bool[pre.Count];
                    Action<int> flagAtlasTri = at => {
                        if (at >= 0 && at < AtlasToInputTriangle.Length) {
                            int pi;
                            if (preMap.TryGetValue(AtlasToInputTriangle[at], out pi) && pre[pi].PreMergeLeaves != null)
                                revert[pi] = true;
                        }
                    };
                    foreach (Index2i p in StoredOverlap.Pairs) {
                        flagAtlasTri(p.a);
                        flagAtlasTri(p.b);
                    }
                    foreach (int t in StoredOverlap.InvertedTriangleIds)
                        flagAtlasTri(t);
                    foreach (int t in StoredOverlap.DegenerateTriangleIds) {
                        Index3i tri = AtlasMesh.GetTriangle(t);
                        if (!new TriangleFrame(AtlasMesh.GetVertex(tri.a), AtlasMesh.GetVertex(tri.b), AtlasMesh.GetVertex(tri.c)).Degenerate)
                            flagAtlasTri(t);
                    }
                    // If StoredOverlap.Pairs was truncated at MaxReportedPairs, test every merged chart's real placed float UVs directly.
                    if (StoredOverlap.OverlappingPairs > StoredOverlap.Pairs.Count) {
                        var trisByPre = new Dictionary<int, List<int>>();
                        foreach (int at in AtlasMesh.TriangleIndices()) {
                            int pi;
                            if (preMap.TryGetValue(AtlasToInputTriangle[at], out pi) && pre[pi].PreMergeLeaves != null && !revert[pi]) {
                                List<int> list;
                                if (!trisByPre.TryGetValue(pi, out list))
                                    trisByPre[pi] = list = new List<int>();
                                list.Add(at);
                            }
                        }
                        foreach (var kv in trisByPre) {
                            List<int> atList = kv.Value;
                            var sub = new DMesh3(MeshComponents.None);
                            var vmap = new Dictionary<int, int>(atList.Count * 2);
                            var subUv = new List<Vector2d>(atList.Count * 2);
                            for (int i = 0; i < atList.Count; ++i) {
                                Index3i tri = AtlasMesh.GetTriangle(atList[i]);
                                int a, b, c;
                                if (!vmap.TryGetValue(tri.a, out a)) { a = sub.AppendVertex(AtlasMesh.GetVertex(tri.a)); vmap[tri.a] = a; subUv.Add((Vector2d)AtlasMesh.GetVertexUV(tri.a)); }
                                if (!vmap.TryGetValue(tri.b, out b)) { b = sub.AppendVertex(AtlasMesh.GetVertex(tri.b)); vmap[tri.b] = b; subUv.Add((Vector2d)AtlasMesh.GetVertexUV(tri.b)); }
                                if (!vmap.TryGetValue(tri.c, out c)) { c = sub.AppendVertex(AtlasMesh.GetVertex(tri.c)); vmap[tri.c] = c; subUv.Add((Vector2d)AtlasMesh.GetVertexUV(tri.c)); }
                                sub.AppendTriangle(a, b, c);
                            }
                            UVOverlap subOv = UVOverlap.Compute(sub, subUv);
                            if (subOv.OverlappingPairs > 0 || subOv.InvertedTriangles > 0 || CollapsedTriangles(sub, subOv) > 0)
                                revert[kv.Key] = true;
                        }
                    }
                    bool anyRevert = false;
                    for (int pi = 0; pi < revert.Length; ++pi)
                        if (revert[pi]) { anyRevert = true; break; }
                    if (!anyRevert)
                        break;
                    PackSnapshot saved = saveSnapshot(metricsDirty, overflow, packError);
                    int candMerged = MergedChartCount;
                    List<Chart> reverted = revertMarked(pre, revert, ref candMerged);
                    if (reverted.Count > effectiveBudget)
                        break;
                    MergedChartCount = candMerged;
                    packAndEvaluate(reverted, allowOutline, allowLongSplit, out overflow, out packError);
                    bool candDoubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                    if (packError == null && !overflow && !candDoubleBad && FloatRoundingDefects < saved.FloatRoundingDefects) {
                        doubleBad = false;
                        metricsDirty = false;
                    } else {
                        restoreSnapshot(saved, out metricsDirty, out overflow, out packError);
                        doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                        break;
                    }
                }
            }

            doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
            bool repaired = false;

            // Phase A: repair double-precision overlaps, inversions, and collapsed non-degenerate triangles only.
            if (doubleBad && packError == null && !overflow && (Method == Methods.Auto || Method == Methods.Charts)) {
                repaired = true;
                PackSnapshot bestDouble = saveSnapshot(metricsDirty, overflow, packError);
                for (int pass = 0; pass < MaxDoubleRepairPasses && doubleBad && packError == null && !overflow; ++pass) {
                    Dictionary<int, HashSet<int>> badByChart;
                    bool crossChart;
                    collectDefectiveCharts(false, out badByChart, out crossChart);
                    if (crossChart && UsedOutlinePacking) {
                        outlineBlocked = true;
                        allowOutline = false;
                        packAndEvaluate(charts, false, false, out overflow, out packError, false);
                        RepairPasses++;
                        metricsDirty = true;
                        doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                        if (packError == null && !overflow) {
                            PackSnapshot cur = saveSnapshot(metricsDirty, overflow, packError);
                            if (isBetterDoubleState(cur, bestDouble))
                                bestDouble = cur;
                        }
                        continue;
                    }
                    if (badByChart.Count == 0)
                        break;
                    var nextCharts = new List<Chart>(charts.Count);
                    bool changed = false;
                    bool forceSingle = pass == MaxDoubleRepairPasses - 1;
                    for (int ci = 0; ci < charts.Count; ++ci) {
                        HashSet<int> badWork;
                        if (!badByChart.TryGetValue(ci, out badWork)) {
                            nextCharts.Add(charts[ci]);
                            continue;
                        }
                        Chart ch = charts[ci];
                        if (ch.Disc.TriangleCount <= 1) {
                            nextCharts.Add(ch);
                            continue;
                        }
                        changed = true;
                        appendUnfoldedOrSplit(nextCharts, ch, badWork, forceSingle);
                    }
                    if (!changed)
                        break;
                    allowOutline = UseOutlinePacking && !outlineBlocked && pass < 2 && nextCharts.Count <= 2048;
                    packAndEvaluate(nextCharts, allowOutline, false, out overflow, out packError, false);
                    RepairPasses++;
                    metricsDirty = true;
                    doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                    if (packError == null && !overflow) {
                        PackSnapshot cur = saveSnapshot(metricsDirty, overflow, packError);
                        if (isBetterDoubleState(cur, bestDouble))
                            bestDouble = cur;
                    }
                }
                if (bestDouble != null && isBetterDoubleState(bestDouble, saveSnapshot(metricsDirty, overflow, packError))) {
                    restoreSnapshot(bestDouble, out metricsDirty, out overflow, out packError);
                    doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                }
            }

            // Phase B: optional bounded stored-float rounding repair. Accepted only when MaxCharts holds,
            // no new distortion/padding regressions occur, defects strictly decrease, and coverage stays >= 95%.
            bool skipSpeculativeRetry = isRetryRun && ChartsOverLimit > 0;
            bool canRepairFloat = packError == null && !overflow && !doubleBad
                && FloatRoundingDefects > 0
                && (Method == Methods.Auto || Method == Methods.Charts)
                && ChartCount < effectiveBudget
                && !skipSpeculativeRetry;
            if (canRepairFloat) {
                PackSnapshot preFloat = saveSnapshot(metricsDirty, overflow, packError);
                PackSnapshot bestFloat = preFloat;
                bool currentIsBest = true;
                for (int fpass = 0; fpass < MaxFloatRepairPasses && FloatRoundingDefects > 0 && packError == null && !overflow; ++fpass) {
                    Dictionary<int, HashSet<int>> badByChart;
                    bool crossChart;
                    collectDefectiveCharts(true, out badByChart, out crossChart);
                    // Defensive sub-ULP guard: UVOutlinePacker enforces disjoint occupied cells and exact double
                    // overlap checks (40/40 concave Padding=0 trials produced 0 cross-chart stored-float overlaps).
                    if (crossChart && UsedOutlinePacking) {
                        outlineBlocked = true;
                        allowOutline = false;
                        packAndEvaluate(charts, false, false, out overflow, out packError, false);
                        RepairPasses++;
                        metricsDirty = true;
                        doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                        currentIsBest = false;
                        if (packError == null && !overflow) {
                            PackSnapshot cur = saveSnapshot(metricsDirty, overflow, packError);
                            if (isAcceptableFloatState(cur, preFloat, bestFloat, effectiveBudget)) {
                                bestFloat = cur;
                                currentIsBest = true;
                                repaired = true;
                                continue;
                            }
                        }
                        break;
                    }
                    if (badByChart.Count == 0)
                        break;
                    var nextCharts = new List<Chart>(charts.Count);
                    bool changed = false;
                    for (int ci = 0; ci < charts.Count; ++ci) {
                        HashSet<int> badWork;
                        if (!badByChart.TryGetValue(ci, out badWork)) {
                            nextCharts.Add(charts[ci]);
                            continue;
                        }
                        Chart ch = charts[ci];
                        if (ch.Disc.TriangleCount <= 1) {
                            nextCharts.Add(ch);
                            continue;
                        }
                        changed = true;
                        appendUnfoldedOrSplit(nextCharts, ch, badWork, false);
                    }
                    if (!changed || nextCharts.Count > effectiveBudget)
                        break;
                    allowOutline = UseOutlinePacking && !outlineBlocked && nextCharts.Count <= 2048;
                    packAndEvaluate(nextCharts, allowOutline, false, out overflow, out packError, false);
                    RepairPasses++;
                    metricsDirty = true;
                    doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                    currentIsBest = false;
                    if (packError != null || overflow || doubleBad)
                        break;
                    PackSnapshot curSnap = saveSnapshot(metricsDirty, overflow, packError);
                    if (isAcceptableFloatState(curSnap, preFloat, bestFloat, effectiveBudget)) {
                        bestFloat = curSnap;
                        currentIsBest = true;
                        repaired = true;
                    } else {
                        break;
                    }
                }
                if (!currentIsBest) {
                    restoreSnapshot(bestFloat, out metricsDirty, out overflow, out packError);
                    doubleBad = Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0;
                    packError = Status == UVAtlasStatus.Failed ? Error : null;
                    overflow = false;
                }
            }

            // Recover outline-packing coverage once after repair if it stays strictly valid with no new rounding defects.
            if (repaired && packError == null && !overflow && !doubleBad
                && StoredOverlap != null && StoredOverlap.OverlappingPairs == 0 && StoredOverlap.InvertedTriangles == 0
                && UseOutlinePacking && !outlineBlocked && !UsedOutlinePacking && charts.Count <= 2048) {
                PackSnapshot saved = saveSnapshot(metricsDirty, overflow, packError);
                bool tryOverflow;
                string tryPackErr;
                packAndEvaluate(charts, true, false, out tryOverflow, out tryPackErr, true);
                bool keepOutline = tryPackErr == null && !tryOverflow
                    && Overlap.OverlappingPairs == 0 && Overlap.InvertedTriangles == 0 && CollapsedTriangleCount == 0
                    && StoredOverlap.OverlappingPairs == 0 && StoredOverlap.InvertedTriangles == 0
                    && FloatRoundingDefects <= saved.FloatRoundingDefects && Coverage > saved.Coverage;
                if (keepOutline) {
                    metricsDirty = false;
                } else {
                    restoreSnapshot(saved, out metricsDirty, out overflow, out packError);
                }
            }

            if (metricsDirty && packError == null && AtlasMesh != null && UV != null) {
                Vector2d[] distUV = UV;
                if (!Pack && scaleExp != 0) {
                    distUV = new Vector2d[UV.Length];
                    for (int v = 0; v < UV.Length; ++v)
                        distUV[v] = new Vector2d(ExactPoint3.ScaleB(UV[v].x, -scaleExp), ExactPoint3.ScaleB(UV[v].y, -scaleExp));
                }
                computeSeamAndDistortion(AtlasMesh, distUV, null);
            }

            UnfoldedChartCount = 0;
            for (int ci = 0; ci < charts.Count; ++ci)
                if (charts[ci].Info.Method == "unfold")
                    UnfoldedChartCount++;

            if (restoreScale)
                applyScaleExp();
        }

        void applyScaleExp()
        {
            if (scaleExp != 0 && AtlasMesh != null) {
                // back to the input's scale: its positions, the seam length and, for packed UVs (in the unit square), UV area /
                // surface area (the unpacked UVs, in surface lengths, were scaled back before they were stored). The charts' distortions compare a chart's UVs with
                // its surface, both at unit scale: they hold at the input's scale as they are.
                foreach (int v in AtlasMesh.VertexIndices())
                    AtlasMesh.SetVertex(v, Mesh.GetVertex(AtlasToInputVertex[v]));
                SeamLength = ExactPoint3.ScaleB(SeamLength, scaleExp);
                if (Pack && Distortion != null)
                    Distortion.AreaScale = ExactPoint3.ScaleB(Distortion.AreaScale, -2 * scaleExp);
            }
        }

        static Vector2d[] storedUV(Vector2d[] uv)
        {
            Vector2d[] f = new Vector2d[uv.Length];
            for (int v = 0; v < uv.Length; ++v) f[v] = (Vector2d)(Vector2f)uv[v];
            return f;
        }

        // add the results of a chart's test, with its triangle ids mapped to AtlasMesh
        static void merge(UVOverlap into, UVOverlap from, int[] toAtlasT)
        {
            into.OverlappingPairs += from.OverlappingPairs;
            into.InvertedTriangles += from.InvertedTriangles;
            into.DegenerateTriangles += from.DegenerateTriangles;
            foreach (Index2i p in from.Pairs)
                if (into.Pairs.Count < into.MaxReportedPairs) {
                    int a = toAtlasT[p.a], b = toAtlasT[p.b];
                    into.Pairs.Add(new Index2i(Math.Min(a, b), Math.Max(a, b)));
                }
            foreach (int t in from.InvertedTriangleIds) into.InvertedTriangleIds.Add(toAtlasT[t]);
            foreach (int t in from.DegenerateTriangleIds) into.DegenerateTriangleIds.Add(toAtlasT[t]);
        }

        static List<List<int>> triangleComponents(DMesh3 mesh)
        {
            var comps = new List<List<int>>();
            int[] label = new int[mesh.MaxTriangleID];
            for (int i = 0; i < label.Length; ++i) label[i] = -1;
            foreach (int seed in mesh.TriangleIndices()) {
                if (label[seed] >= 0) continue;
                var list = new List<int>();
                var stack = new Stack<int>();
                stack.Push(seed); label[seed] = comps.Count;
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    list.Add(t);
                    Index3i nb = mesh.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j)
                        if (nb[j] != DMesh3.InvalidID && label[nb[j]] < 0) { label[nb[j]] = comps.Count; stack.Push(nb[j]); }
                }
                list.Sort();
                comps.Add(list);
            }
            return comps;
        }
    }
}
