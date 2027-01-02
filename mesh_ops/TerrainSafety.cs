// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;

// TerrainSafetyLines: this file holds the settings and results, Compute, the horizontal mode and the along-surface mode. The certificate of
// the Guaranteed mode is in TerrainSafety.Certificate.cs beside it. TerrainBreakLines, a source of its input lines, is in TerrainBreakLines.cs.
namespace gs
{
    /// <summary>
    /// Safety lines at a distance from source lines, eg crests (surveyed break lines or TerrainBreakLines),
    /// on the terrain; lines on both sides of the sources are returned. Polylines are open: repeat the
    /// first point to close a ring. Sources outside the terrain give no lines there.
    ///
    ///   - Horizontal (default): the distance measured horizontally, as safety distances from a crest
    ///     usually are. The edges near the sources are split (the surface stays the same, coarse survey
    ///     TINs are fine) and the line points found by bisection on them, so they lie exactly at the
    ///     distance; between them, around convex corners and line ends, the chords of the arcs lie at
    ///     most Tolerance inside it (across a concave bend of the sources they can lie outside it, on the
    ///     safe side). The lines are the border of the region within the distance: where the distance runs
    ///     along terrain edges (sources on grid lines, a distance of whole cells) a terrain point exactly at
    ///     the distance counts as outside, so an edge between two parts within the distance (two sources
    ///     2 x SafetyDistance apart) is a line, and an edge that the region only touches from outside is not.
    ///   - AlongSurface: the geodesic distance along the terrain (heat method), on the band within
    ///     3 x SafetyDistance of the sources, cut out and remeshed to EdgeLength (default SafetyDistance / 8)
    ///     with its boundary and break lines kept; RemeshedTerrain and Geodesic.Distance give the distance
    ///     field there. The heat method overestimates the distance next to break lines (by up to about 0.27 x
    ///     EdgeLength in tests with 75 degree faces), which would put the line too close to the crest:
    ///     the line is drawn at SafetyDistance + SafetyMargin (default 0.35 x EdgeLength). Not guaranteed:
    ///     on real crests (open pit, 1 m DGM) the heat method still overestimates by up to 1-2 m in places,
    ///     which puts the line that much too close (#1833: on a rough 1 m grid at SafetyDistance 12, 74 of 210 line
    ///     points lie up to 0.61 m inside it, by MeasureAlongSurface). Status Success in this mode means that the line was drawn, not that it
    ///     keeps the distance; Certified stays false. MeasureAlongSurface (off by default) measures how far inside the
    ///     line lies (MinLineGeodesic, LinePointsBelowSafetyDistance): a measurement with PolyhedralGeodesicDistance,
    ///     not a certificate. For a certified safe side use Guaranteed.
    ///   - Guaranteed: the straight 3D distance to the sources, which is never more than the distance
    ///     along the terrain: the line lies on the safe side for certain (computed like Horizontal, at
    ///     SafetyDistance + Tolerance, so the chords between the line points stay outside SafetyDistance).
    ///     It is conservative where the path along the terrain bends over another break line or the
    ///     straight line crosses a gap. How much is certified: shortest paths along the refined terrain
    ///     (Dijkstra over its vertices and SteinerPoints points per edge, straight through each triangle)
    ///     are upper bounds of the distance along the terrain; Excess gives, per line point, the upper
    ///     bound minus SafetyDistance, ie at most how far beyond SafetyDistance the point lies. The whole
    ///     segments are bounded (samples every ExcessTolerance / 8, the distance is 1-Lipschitz); while not
    ///     certified, the bound is computed again with twice the points per edge (up to MaxSteinerPoints). Certified if the lines lie at least SafetyDistance (MinLineDistance, exact)
    ///     and at most ExcessTolerance (default 0.2 m) beyond it; RequireCertified makes Compute fail otherwise. With
    ///     RequireCertified false (the default) Status Success does not mean Certified: check Certified (the lines are
    ///     on the safe side, MinLineDistance >= SafetyDistance, even when not certified: a run with a line inside it is
    ///     NotCertified, whatever RequireCertified says, #2037; what Certified adds is the
    ///     bound ExcessTolerance on how far beyond, MaxExcess, which is +infinity where nothing was bounded).
    ///     On the open pit test data: median excess 5-18 cm, 3% (5 m) to 44% (20 m) of the points above 20 cm.
    ///     An empty certificate: with sources off the terrain, or a distance beyond the terrain, Compute returns
    ///     true, also with RequireCertified, with Certified true, no lines and MinLineDistance double.MaxValue. It
    ///     means that no line exists and nothing was certified: check Lines.
    ///
    /// DistanceGuaranteed says in one flag whether Success comes with the distance guarantee of the mode: true for Horizontal
    /// (which returns NotCertified if unsplit edges prevent keeping the distance), for Guaranteed if Certified, never for AlongSurface.
    ///
    /// NoData and outliers: an edge near the sources (within the reach of the mode) with an end at NoDataValue, or
    /// steeper than MaxTerrainSlope, makes Compute fail with Status NoDataVertex or OutlierVertex and the vertices in
    /// OutlierVertices; the refinement does not start. A single vertex at z = -9999 (a nodata value) next to a source
    /// refined until memory ran out (1.8 million triangles for a spike of 1000 m on a 1 m grid, 34 times that at
    /// 10 km); remove or fix such vertices, or raise MaxTerrainSlope for real walls.
    ///
    /// Limits: Compute fails (Status TooLarge) above MaxCertifySteps, MaxSourcePoints and MaxRefinedTriangles. The last
    /// one is an estimate: the horizontal area of the band times the ratio of 3D to horizontal area of the terrain
    /// triangles near the sources, and it is no bound. On a 1 m grid the real count was 4.8 times of it on flat terrain,
    /// 4.6 times on a plane of slope 1 and 9.3 times at slope 20 (before the 3D ratio: 6.6 and 187 times; the splits at
    /// midpoints refine edges to the next power of two). Spikes make needles and far more (95 times for 1000 m): there the
    /// outlier check is the guard.
    /// It also does not know where the sources leave the terrain, and counts sources on top of each other twice.
    /// The limits do not cover slivers narrower than an edge.
    /// An exception (eg out of memory, or SteinerPoints too large for an array) leaves Certified false, but Lines,
    /// RefinedTerrain, MinLineDistance and UsedSteinerPoints may stay as they were at that point.
    /// </summary>
    public partial class TerrainSafetyLines
    {
        public enum Modes { Horizontal, AlongSurface, Guaranteed }
        public Modes Mode = Modes.Horizontal;

        /// <summary> why Compute returned false (Success if it returned true) </summary>
        public enum Statuses
        {
            /// <summary>
            /// the lines were drawn. Horizontal: at most Tolerance inside the distance. AlongSurface: no distance guarantee
            /// (see the class comment and MeasureAlongSurface). Guaranteed: on the safe side; within ExcessTolerance beyond
            /// it only if Certified (RequireCertified makes an uncertified result NotCertified instead; a line inside the distance is
            /// NotCertified always)
            /// </summary>
            Success,
            /// <summary> a parameter, the terrain or a source is invalid (see Compute) </summary>
            InvalidInput,
            /// <summary> a vertex of an edge near the sources has z = NoDataValue (OutlierVertices) </summary>
            NoDataVertex,
            /// <summary> an edge near the sources is steeper than MaxTerrainSlope (OutlierVertices) </summary>
            OutlierVertex,
            /// <summary> more steps or triangles than MaxCertifySteps, MaxSourcePoints or MaxRefinedTriangles </summary>
            TooLarge,
            /// <summary>
            /// Guaranteed with RequireCertified: a line point is not certified. Also, whatever RequireCertified says, a line inside SafetyDistance
            /// (MinLineDistance below it) or an unsplit terrain edge that prevents keeping the distance (Horizontal or Guaranteed);
            /// the lines are kept for inspection and DistanceGuaranteed is false
            /// </summary>
            NotCertified,
            /// <summary> AlongSurface: the geodesic distance failed; also after an exception in Compute </summary>
            Failed
        }
        public Statuses Status;
        /// <summary> the cause of a failed Compute() (null after a success): which input or parameter is invalid, which limit was exceeded </summary>
        public string Error;
        /// <summary> NoDataVertex, OutlierVertex: the vertices found (ids of Terrain), sorted </summary>
        public List<int> OutlierVertices = new List<int>();

        /// <summary> a vertex with exactly this z is a nodata value (eg -9999); NaN (default): none </summary>
        public double NoDataValue = double.NaN;
        /// <summary>
        /// an edge near the sources steeper than this (rise / run; default 100, 89.4 degrees) marks an outlier; its end
        /// with the larger height difference to its other neighbours is reported. +infinity: no check
        /// </summary>
        public double MaxTerrainSlope = 100;

        public DMesh3 Terrain;
        /// <summary> source points (on the terrain); polylines are densified </summary>
        public List<Vector3d> SourcePoints = new List<Vector3d>();
        public double SafetyDistance;
        /// <summary> AlongSurface: edge length for the distance computation; 0 = SafetyDistance / 8 </summary>
        public double EdgeLength = 0;
        /// <summary> AlongSurface: the line is drawn at SafetyDistance + SafetyMargin; negative = 0.35 x EdgeLength; not finite: Compute fails </summary>
        public double SafetyMargin = -1;
        /// <summary> AlongSurface: break lines bending more than this (degrees) are kept by the remeshing </summary>
        public double FeatureAngle = 20;
        /// <summary>
        /// AlongSurface: also measure how far the lines keep the distance (MinLineGeodesic, LinePointsBelowSafetyDistance):
        /// the distance along the band near the sources (refined, cut out like the band of the lines, not remeshed), with
        /// the source points inserted as vertices (within 1e-4 x EdgeLength of a corner or an edge: there), by PolyhedralGeodesicDistance (exact propagation of geodesic windows, whose accuracy is measured on the
        /// tested families, not certified), at each line point projected onto that terrain (the line lies on the remeshed band,
        /// within the remeshing's deviation of it). A measurement, not a certificate: it does not change
        /// the lines or the status; AlongSurfaceMeasured says whether it succeeded. Off by default (the outputs are then false,
        /// NaN and 0); costs one more geodesic distance on the band (0.2 s of a 1.5 s run on an 81 x 81 grid at 12 m)
        /// </summary>
        public bool MeasureAlongSurface = false;
        /// <summary>
        /// Horizontal: the line lies at most this much inside the distance (chords of arcs; +infinity: no limit,
        /// only the edge length limit of SafetyDistance); Guaranteed: the line is drawn this much outside.
        /// An absolute length in the units of the terrain (the default 0.01 is 1 cm for a terrain in metres), not relative to
        /// SafetyDistance: for data in other units or at another scale set it (eg at 2^-10 of metres with the default, a Guaranteed line
        /// is drawn about 6 SafetyDistances away), or use TolerancesRelativeToSafetyDistance
        /// </summary>
        public double Tolerance = 0.01;
        /// <summary>
        /// Guaranteed: line points farther than this beyond SafetyDistance (upper bound) are not certified;
        /// +infinity: no upper limit, only the lower bound (MinLineDistance) is certified. An absolute length in the units of the
        /// terrain (the default 0.2 is 20 cm for metres), not relative to SafetyDistance: set it for other units or scales, or use
        /// TolerancesRelativeToSafetyDistance
        /// </summary>
        public double ExcessTolerance = 0.2;
        /// <summary>
        /// Opt-in: Tolerance and ExcessTolerance are taken relative to SafetyDistance, as SafetyDistance / 500 and
        /// SafetyDistance / 25 (at a SafetyDistance of 5 the defaults 0.01 and 0.2), and the two fields are not read. The lines then
        /// scale with the input: the same result in metres, millimetres or at any power-of-two scale. Off by default: the absolute
        /// fields apply. UsedTolerance and UsedExcessTolerance give the values of the last Compute.
        /// </summary>
        public bool TolerancesRelativeToSafetyDistance = false;
        /// <summary> the Tolerance and ExcessTolerance the last Compute used (see TolerancesRelativeToSafetyDistance); 0 before a Compute
        /// and when it refused the input before them (eg an invalid SafetyDistance) </summary>
        public double UsedTolerance { get { return tol; } }
        /// <summary> see UsedTolerance </summary>
        public double UsedExcessTolerance { get { return excessTol; } }
        double tol, excessTol;
        /// <summary> Guaranteed: Compute fails if a line point is not certified (a line inside SafetyDistance fails also without it) </summary>
        public bool RequireCertified = false;
        /// <summary>
        /// Guaranteed: points per edge for the upper bound (more = tighter bound, slower); doubled up to
        /// MaxSteinerPoints while not certified, and while the graph (vertices + edges * points) has at most MaxCertifySteps nodes
        /// (a SteinerPoints above that is TooLarge)
        /// </summary>
        public int SteinerPoints = 3, MaxSteinerPoints = 12;
        /// <summary>
        /// Guaranteed: a budget for the work of the certificate, in relaxations of its shortest-path passes (about 6e-8 s each on a current
        /// machine). A pass, the first one (with SteinerPoints) included, is not made when the relaxations so far plus the most it can make
        /// (9 T (1 + S)^2 for T triangles and S points per edge, and the source seeds) would exceed it. The result then stays uncertified
        /// (CertifyBudgetExhausted; Success, or NotCertified with RequireCertified): at the points reached, or, without a first pass, with every
        /// line point uncertified and MaxExcess +infinity (UsedSteinerPoints 0). Where the certificate mesh ends uncertified and the budget did not
        /// stop it, the certificate runs again on RefinedTerrain under the same budget (the work of both counts). As a heuristic, doubling on
        /// RefinedTerrain stops early when M's MaxExcess at the same S is finite and RefinedTerrain at S improves neither MaxExcess nor
        /// UncertifiedSegments over M (when M's MaxExcess at S is +infinity, doubling continues); where that heuristic fires, the result
        /// remains on the safe side and keeps M's valid bound, though it may differ from a full unstopped fallback run if RefinedTerrain would
        /// only have overtaken M at a later doubling. Otherwise its result is reported if it is certified or better, else the first one stays.
        /// Default: no budget (+infinity). Eg 1e8 (about 6 s) stops the
        /// 40 m ramp of slope 30 at 3 points after 4.9 s instead of certifying it at 6 points in 12.9 s (benchmarks/TerrainSafetySlope).
        /// NaN or negative is InvalidInput.
        /// </summary>
        public double MaxCertifyRelaxations { get; set; } = double.PositiveInfinity;
        /// <summary> Guaranteed, after Compute: MaxCertifyRelaxations stopped the certificate, before its first pass or a doubling of the points, or
        /// before a pass of its second run on the refined terrain (the result is then not certified) </summary>
        public bool CertifyBudgetExhausted { get; private set; }
        /// <summary> (tests) Guaranteed, after Compute: the certificate mesh did not certify and the second run on RefinedTerrain was not made because its
        /// graph (vertices + edges * SteinerPoints) would have more than the step limit of nodes (MaxCertifySteps); the result is that of the certificate
        /// mesh. With RequireCertified the failure message says so. Not set where the budget or SkipRefinedTerrainFallbackForTests skipped it </summary>
        internal bool RefinedTerrainRunSkippedForSize;
        /// <summary> (tests) a limit of graph nodes in place of MaxCertifySteps for the passes and the second run (0: MaxCertifySteps) </summary>
        internal double CertifyStepsLimitForTests;
        double certify_steps_limit { get { return CertifyStepsLimitForTests > 0 ? CertifyStepsLimitForTests : MaxCertifySteps; } }

        // Limits for finite values that would need more steps or memory than any sensible use: above them Compute
        // fails. They are counts, so the decision does not depend on the units. Counted in double before any work.

        /// <summary>
        /// Guaranteed: most steps per pass of the upper bound, along the lines (1 per ExcessTolerance / 8) or along
        /// the sources (4 per edge length). 1e9 samples are 125 km of lines at ExcessTolerance = 1 mm, against 0.2 m
        /// by default, and hours of computing.
        /// </summary>
        public const double MaxCertifySteps = 1e9;
        /// <summary>
        /// AlongSurface: most points of the densified source lines (kept in memory, 24 bytes each, 2 per
        /// EdgeLength). 1e7 are 600 km of sources at the default EdgeLength of SafetyDistance / 8 for a distance of 1 m.
        /// </summary>
        public const double MaxSourcePoints = 1e7;
        /// <summary>
        /// Most triangles expected of refining the terrain near the sources (2 x area of the band, within the area of
        /// the terrain, / edge length^2; AlongSurface: also of the remeshing), which take in the order of 130 bytes
        /// each. 1e8 are 120 km of sparse sources at the default EdgeLength for a distance of 1 m, or 2000 km at the
        /// default Tolerance, by the estimate, and less with vertices close together (47 km and 778 km at 1 m apart):
        /// see the class comment and expected_refined_triangles.
        /// </summary>
        public const double MaxRefinedTriangles = 1e8;

        // outputs
        public List<List<Vector3d>> Lines = new List<List<Vector3d>>();
        /// <summary> Horizontal: the terrain with its edges near the sources split (same surface) </summary>
        public DMesh3 RefinedTerrain;
        /// <summary>
        /// AlongSurface: the band around the sources, remeshed to EdgeLength, on which Geodesic is computed. The remesh refuses collapses that
        /// leave a flat triangle, so it has no triangle of zero area on the inputs tested (PolyhedralGeodesicDistance accepts it); a model
        /// of millimetre cells far from the origin (coordinates of 5.7e6) can still keep a zero-length interior edge with two zero-area
        /// triangles on it
        /// </summary>
        public DMesh3 RemeshedTerrain;
        public MeshGeodesicDistance Geodesic;
        /// <summary>
        /// Guaranteed: per line point (same structure as Lines), an upper bound of how far beyond
        /// SafetyDistance it lies along the terrain; +infinity if more than 2 x ExcessTolerance + edge length
        /// </summary>
        public List<List<double>> Excess = new List<List<double>>();
        /// <summary>
        /// Guaranteed: upper bound of how far beyond SafetyDistance any point of the lines lies (between
        /// the line points too), and the number of line segments where it exceeds ExcessTolerance
        /// </summary>
        public double MaxExcess;
        public int UncertifiedSegments;
        /// <summary> Guaranteed: the smallest straight 3D distance of the lines to the sources (exact, segments) </summary>
        public double MinLineDistance;
        /// <summary>
        /// Guaranteed: the whole lines lie at least SafetyDistance from the sources and at most
        /// ExcessTolerance beyond it along the terrain
        /// </summary>
        public bool Certified;
        /// <summary>
        /// The lines keep the distance, certified, as far as the mode promises it: true after a successful Compute in Horizontal mode (at most Tolerance inside
        /// SafetyDistance) and in Guaranteed mode only if Certified (at least SafetyDistance, at most ExcessTolerance beyond it); false in AlongSurface
        /// mode always (no distance guarantee: a measurement by MeasureAlongSurface is not a certificate, so it does not set it) and after a Compute
        /// that returned false. Success alone does not say it; with no lines (sources off the terrain, a distance beyond it) it is true
        /// in Horizontal mode and, as Certified, in Guaranteed mode: there is nothing that could be wrong
        /// </summary>
        public bool DistanceGuaranteed;
        /// <summary> Guaranteed: points per edge used for the bound </summary>
        public int UsedSteinerPoints;
        /// <summary>
        /// AlongSurface with MeasureAlongSurface: the smallest measured distance along the terrain of a line point to the
        /// sources (see MeasureAlongSurface; below SafetyDistance: the line lies that much too close there); double.MaxValue
        /// with no line points; NaN unless AlongSurfaceMeasured
        /// </summary>
        public double MinLineGeodesic = double.NaN;
        /// <summary>
        /// AlongSurface with MeasureAlongSurface: the number of line points whose measured distance is below SafetyDistance;
        /// meaningless (0) unless AlongSurfaceMeasured
        /// </summary>
        public int LinePointsBelowSafetyDistance;
        /// <summary>
        /// AlongSurface with MeasureAlongSurface: true if the measurement ran to the end for every line point. False if it was
        /// off, or failed: a source point could not be inserted, the distance computation stopped (eg WindowLimit, degenerate
        /// triangles in the band), or a line point lies off the band or was not reached. Then MinLineGeodesic is NaN and
        /// LinePointsBelowSafetyDistance means nothing: read them only when this is true
        /// </summary>
        public bool AlongSurfaceMeasured;

        public TerrainSafetyLines(DMesh3 terrain, IEnumerable<int> sourceVertices, double distance)
        {
            Terrain = terrain;
            SafetyDistance = distance;
            // (an id that is not a vertex of the terrain, or a null terrain, is reported by Compute as InvalidInput; it threw here)
            foreach (int v in sourceVertices) {
                if (terrain != null && terrain.IsVertex(v)) SourcePoints.Add(terrain.GetVertex(v));
                else if (invalidSourceVertex == null) invalidSourceVertex = v;
            }
        }

        /// <summary> sources given as polylines (eg surveyed break lines) </summary>
        public TerrainSafetyLines(DMesh3 terrain, IEnumerable<List<Vector3d>> polylines, double distance)
        {
            Terrain = terrain;
            SafetyDistance = distance;
            polyLines = new List<List<Vector3d>>(polylines);
        }
        List<List<Vector3d>> polyLines;
        int? invalidSourceVertex;

        /// <summary>
        /// false (with no lines, no certificate, no outputs of an earlier Compute) if SafetyDistance is not
        /// positive and finite, the terrain is empty or a vertex of a triangle is not finite, a source point is not finite or a source segment is too
        /// long for its length to be finite, or the parameters of the mode are invalid: Tolerance must be positive
        /// (Horizontal; may be +infinity) or positive and finite (Guaranteed), ExcessTolerance (Guaranteed) must
        /// be positive (may be +infinity), EdgeLength and SafetyMargin (AlongSurface) must be finite. Also false if
        /// finite values need too much: see MaxCertifySteps, MaxSourcePoints and MaxRefinedTriangles.
        /// </summary>
        public bool Compute()
        {
            clear_outputs();
            tol = excessTol = 0;        // (here, not in clear_outputs: a TooLarge refusal after them keeps them, as the other failures)
            failStatus = Statuses.InvalidInput;
            // (an exception leaves Failed, not the status of an earlier Compute)
            Status = Statuses.Failed;
            Error = null;
            bool ok = false, returned = false;
            try {
                ok = compute();
                returned = true;
            } finally {
                // (set here, not before: a step of compute() that sets Error would hide that it threw)
                if (returned == false) Error = "an exception was thrown";
            }
            if (ok) Error = null;
            else if (Error == null) Error = failStatus.ToString();
            Status = ok ? Statuses.Success : failStatus;
            DistanceGuaranteed = ok && (Mode == Modes.Horizontal || (Mode == Modes.Guaranteed && Certified));
            return ok;
        }
        Statuses failStatus;

        // sets the status of a failure and its cause
        bool fail(Statuses s, string error) { failStatus = s; Error = error; return false; }

        bool compute()
        {
            if (Terrain == null || Terrain.TriangleCount == 0) return fail(Statuses.InvalidInput, "the terrain has no triangles");
            if (invalidSourceVertex != null) return fail(Statuses.InvalidInput, "source vertex " + invalidSourceVertex + " is not a vertex of the terrain");
            if (positive_finite(SafetyDistance) == false) return fail(Statuses.InvalidInput, "SafetyDistance must be positive and finite");
            tol = TolerancesRelativeToSafetyDistance ? SafetyDistance / 500 : Tolerance;
            excessTol = TolerancesRelativeToSafetyDistance ? SafetyDistance / 25 : ExcessTolerance;
            if (terrain_finite() == false) return fail(Statuses.InvalidInput, "a vertex of a terrain triangle is not finite");
            if (sources_finite() == false) return fail(Statuses.InvalidInput, "a source point is not finite, or a source segment's length is not");
            if (!(MaxTerrainSlope > 0)) return fail(Statuses.InvalidInput, "MaxTerrainSlope must be positive");
            if (Mode == Modes.Guaranteed)
                return compute_guaranteed();
            return (Mode == Modes.Horizontal) ? compute_horizontal() : compute_along_surface();
        }

        void clear_outputs()
        {
            Lines.Clear(); Excess.Clear(); OutlierVertices.Clear(); unsplitEdges.Clear();
            segments = null;
            MaxExcess = 0; UncertifiedSegments = 0; MinLineDistance = 0; Certified = false; DistanceGuaranteed = false; UsedSteinerPoints = 0;
            CertificateLatticeCandidates = 0;
            CertifyRelaxations = 0; CertifyBudgetExhausted = false; RefinedTerrainRunSkippedForSize = false; MarginRuleSplits = 0; ReachableTriangles = 0;
            RefinedTerrain = null; RemeshedTerrain = null; Geodesic = null; CertificateMesh = null; CertificateMeshMilliseconds = 0;
            MinLineGeodesic = double.NaN; LinePointsBelowSafetyDistance = 0; AlongSurfaceMeasured = false;
        }

        // steps along the source segments at this spacing, as the densifying loops take them (in double: the casts
        // to int of these loops overflow, with different results on the runtimes)
        double source_steps(double spacing)
        {
            double steps = 0;
            if (polyLines != null)
                foreach (var line in polyLines)
                    for (int i = 0; i + 1 < line.Count; ++i)
                        steps += Math.Max(1, Math.Ceiling(line[i].Distance(line[i + 1]) / spacing));
            return steps;
        }

        // Triangles expected of refining the band within reach of the sources down to this edge length, in one pass
        // over the sources: a strip along the source segments, and discs around their ends and the points, one per
        // occupied cell of size reach, as points that lie together share their disc. In units of edge^2: the
        // squares can leave the range of double where the ratios do not. It still misses: the band counted twice
        // where source segments run together or across each other (too high, so a refusal of many segments on top
        // of each other is possible); the parts of the band off the terrain (too high, but never above the
        // terrain); the terrain being steeper than the horizontal band, and the grading of the splits around
        // it (too low: see the class comment); a little dependence of the cells on the frame.
        internal double expected_refined_triangles(double reach, double edge)
        {
            double perEdge2 = 0;
            foreach (int tid in Terrain.TriangleIndices()) {
                double area = Terrain.GetTriArea(tid);
                if (area > 0) perEdge2 += area / edge / edge;   // (no NaN from coordinates that overflow it)
            }
            var cells = new HashSet<Vector2d>();
            Action<Vector3d> occupy = (p) => cells.Add(new Vector2d(Math.Floor(p.x / reach), Math.Floor(p.y / reach)));
            foreach (Vector3d p in SourcePoints)
                occupy(p);
            double length = 0;
            if (polyLines != null)
                foreach (var line in polyLines)
                    for (int i = 0; i < line.Count; ++i) {
                        occupy(line[i]);
                        if (i + 1 < line.Count)
                            length += line[i].Distance(line[i + 1]);
                    }
            double r = reach / edge;
            double band = 2 * r * (length / edge) + Math.PI * r * r * cells.Count;
            return 2 * Math.Min(perEdge2, band * area_ratio_near_sources(reach));
        }

        // 3D area / horizontal area of the terrain triangles that come within reach of the sources (horizontally),
        // at least 1: the refinement splits by 3D edge length, so steep terrain needs that many more triangles
        double area_ratio_near_sources(double reach)
        {
            if (segments == null)
                build_segments();
            if (segments.Count == 0)
                return 1;
            double area3 = 0, areaXY = 0;
            foreach (int tid in Terrain.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                Terrain.GetTriVertices(tid, ref a, ref b, ref c);
                Vector2d m = (a.xy + b.xy + c.xy) / 3;
                double rad = Math.Max(m.Distance(a.xy), Math.Max(m.Distance(b.xy), m.Distance(c.xy)));
                if (horizontal_distance(m, reach + rad) > reach + rad) continue;
                double axy = 0.5 * Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                area3 += Terrain.GetTriArea(tid);
                areaXY += axy;
            }
            double ratio = area3 / areaXY;
            // (no triangle near: 0 / 0; vertical triangles only: infinity, refused)
            return double.IsNaN(ratio) ? 1 : Math.Max(1, ratio);
        }

        bool refinement_too_large(double reach, double edge)
        {
            if (expected_refined_triangles(reach, edge) <= MaxRefinedTriangles)
                return false;
            fail(Statuses.TooLarge, "the refinement near the sources would exceed MaxRefinedTriangles");
            return true;
        }

        // NoData and outlier vertices on the edges within reach of the sources (horizontally); fails with their status
        bool has_outliers(double reach)
        {
            if (segments == null)
                build_segments();
            var noData = new SortedSet<int>();
            var outliers = new SortedSet<int>();
            foreach (int eid in Terrain.EdgeIndices()) {
                Index2i ev = Terrain.GetEdgeV(eid);
                Vector3d a = Terrain.GetVertex(ev.a), b = Terrain.GetVertex(ev.b);
                double r = reach + 0.5 * a.xy.Distance(b.xy);
                if (horizontal_distance(0.5 * (a.xy + b.xy), r) > r) continue;
                if (a.z == NoDataValue) noData.Add(ev.a);
                if (b.z == NoDataValue) noData.Add(ev.b);
                if (Math.Abs(a.z - b.z) > MaxTerrainSlope * a.xy.Distance(b.xy))
                    outliers.Add(spikier(ev.a, ev.b));
            }
            if (noData.Count > 0) {
                OutlierVertices.AddRange(noData);
                fail(Statuses.NoDataVertex, noData.Count + " vertices within reach of the sources have the NoDataValue height (see OutlierVertices)");
                return true;
            }
            if (outliers.Count > 0) {
                OutlierVertices.AddRange(outliers);
                fail(Statuses.OutlierVertex, outliers.Count + " vertices within reach of the sources are steeper than MaxTerrainSlope to a neighbour (see OutlierVertices)");
                return true;
            }
            return false;
        }

        // of the two ends of a steep edge, the one farther in height from the median of its neighbours
        int spikier(int va, int vb)
        {
            Func<int, double> dev = (v) => {
                var zs = new List<double>();
                foreach (int nb in Terrain.VtxVerticesItr(v)) zs.Add(Terrain.GetVertex(nb).z);
                zs.Sort();
                double med = zs.Count == 0 ? 0 : zs[zs.Count / 2];
                return Math.Abs(Terrain.GetVertex(v).z - med);
            };
            double da = dev(va), db = dev(vb);
            return (da > db || (da == db && va < vb)) ? va : vb;
        }

        /// <summary> (tests) p lies on the segment (a, b) up to 64 ulps of its coordinates (2^-46 of their magnitude): see certify </summary>
        internal static bool OnEdgeUpToRounding(Vector3d a, Vector3d b, Vector3d p)
        {
            double tol = Math.Max(a.MaxAbs, b.MaxAbs) * 1.4210854715202004e-14;
            return new Segment3d(a, b).DistanceSquared(p) <= tol * tol;
        }

        static bool positive_finite(double x)
        {
            return x > 0 && double.IsInfinity(x) == false;
        }

        // (the splits near a vertex that is not finite would never end: an edge to it never gets short)
        bool terrain_finite()
        {
            // (vertices without triangles do not count: they are not part of the surface)
            foreach (int tid in Terrain.TriangleIndices()) {
                Index3i t = Terrain.GetTriangle(tid);
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = Terrain.GetVertex(t[j]);
                    if (MathUtil.IsFinite(p.x) == false || MathUtil.IsFinite(p.y) == false || MathUtil.IsFinite(p.z) == false) return false;
                }
            }
            return true;
        }

        // Segments: an infinite length
        // would need about 2^31 densification steps, and their positions would be NaN.
        bool sources_finite()
        {
            foreach (Vector3d p in SourcePoints)
                if (p.IsFinite == false) return false;
            if (polyLines != null)
                foreach (var line in polyLines)
                    for (int i = 0; i < line.Count; ++i) {
                        if (line[i].IsFinite == false) return false;
                        if (i > 0 && MathUtil.IsFinite(line[i - 1].Distance(line[i])) == false) return false;
                    }
            return true;
        }


        // horizontal distance to the source segments (single points are degenerate segments)
        List<Segment2d> segments;
        List<Segment3d> segments3;
        PointHashGrid2d<int> segmentGrid;
        double maxSegLength;

        void build_segments()
        {
            segments = new List<Segment2d>();
            segments3 = new List<Segment3d>();
            var lines = new List<List<Vector3d>>();
            if (polyLines != null) lines.AddRange(polyLines);
            foreach (Vector3d p in SourcePoints) lines.Add(new List<Vector3d>() { p });
            maxSegLength = 0;
            foreach (var line in lines) {
                if (line.Count == 1) { segments.Add(new Segment2d(line[0].xy, line[0].xy)); segments3.Add(new Segment3d(line[0], line[0])); }
                for (int i = 0; i + 1 < line.Count; ++i) {
                    segments.Add(new Segment2d(line[i].xy, line[i + 1].xy));
                    segments3.Add(new Segment3d(line[i], line[i + 1]));
                    maxSegLength = Math.Max(maxSegLength, line[i].xy.Distance(line[i + 1].xy));
                }
            }
            segmentGrid = new PointHashGrid2d<int>(SafetyDistance + 0.5 * maxSegLength + MathUtil.Epsilon, -1);
            for (int k = 0; k < segments.Count; ++k)
                segmentGrid.InsertPointUnsafe(k, segments[k].Center);
        }

        // horizontal distance to the nearest source segment if it is at most radius, else MaxValue
        double horizontal_distance(Vector2d q, double radius)
        {
            // segments are binned by their midpoint, their points are within half their length of it
            var near = segmentGrid.FindNearestInRadius(q, radius + 0.5 * maxSegLength + MathUtil.Epsilon,
                (k) => Math.Sqrt(segments[k].DistanceSquared(q)));
            return (near.Key >= 0 && near.Value <= radius) ? near.Value : double.MaxValue;
        }

        // straight 3D distance to the nearest source segment if it is at most radius, else MaxValue (at
        // least the horizontal one, so the segments are found as in horizontal_distance)
        double distance_3d(Vector3d q, double radius)
        {
            var near = segmentGrid.FindNearestInRadius(q.xy, radius + 0.5 * maxSegLength + MathUtil.Epsilon,
                (k) => Math.Sqrt(segments3[k].DistanceSquared(q)));
            return (near.Key >= 0 && near.Value <= radius) ? near.Value : double.MaxValue;
        }

        // Split the edges that come within reach of the sources until they are at most maxLength long. Splits at edge
        // midpoints do not change the surface. The reach is measured in the metric of the mode's field: horizontally
        // (Horizontal, AlongSurface), in 3D (Guaranteed, its level is a 3D distance, #2037). This is what bounds the chords of
        // the line (see compute_horizontal): every edge with a point within reach is split, and with marginRule a longer edge AB
        // is split also where the margins of its ends beyond reach, d(A) - reach + d(B) - reach, add up to at most |AB| (in the
        // same metric; d clamped at reach + |AB|): an edge that stays longer then has margins of more than its length.
        // longestFirst (Horizontal, Guaranteed; #2044): the edges are split in the order of their 3D length, the longest first (ties: the
        // exact double length, then the smaller edge id), not in the order of a queue. Whether an edge is split depends on its ends only,
        // so the order changes the triangles, not the rule: the splits of a queue cut a long edge's triangles again and again from its
        // side (needles, and many more triangles and graph nodes for certify); in length order an edge is split only when no longer edge
        // waits for a split. This is the longest-edge order of Rivara (1984) without its angle bound: an edge outside the reach is never
        // split, so a triangle at the border of the refined zone can be split at an edge that is not its longest (and its new median can
        // be longer than the split edge); the bound is not claimed, the gain is measured (benchmarks/TerrainSafetySlope)
        struct UnsplitEdge
        {
            public int EdgeId;
            public MeshResult Reason;
            public UnsplitEdge(int edgeId, MeshResult reason) { EdgeId = edgeId; Reason = reason; }
        }
        readonly List<UnsplitEdge> unsplitEdges = new List<UnsplitEdge>();

        static int opposite_vertex(Index3i tri, int va, int vb)
        {
            if (tri.a != va && tri.a != vb) return tri.a;
            if (tri.b != va && tri.b != vb) return tri.b;
            return tri.c;
        }

        static double edge_length(DMesh3 mesh, int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            return mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
        }

        // Split eid, and if SplitEdge fails, inspect why and try splitting another edge of an incident triangle
        // to unblock it (e.g. Failed_HitValenceLimit on an opposite vertex is resolved by splitting one of that
        // triangle's other edges, replacing the high-valence opposite vertex with the new midpoint).
        static bool try_split_edge(DMesh3 mesh, int eid, Action<int> push, out DMesh3.EdgeSplitInfo info, out MeshResult lastResult)
        {
            lastResult = mesh.SplitEdge(eid, out info);
            if (lastResult == MeshResult.Ok)
                return true;
            var triedEdges = new HashSet<int> { eid };
            for (int attempt = 0; attempt < 2; ++attempt) {
                if (!mesh.IsEdge(eid))
                    return false;
                Index2i et = mesh.GetEdgeT(eid);
                Index2i ev = mesh.GetEdgeV(eid);
                int t0 = et.a, t1 = et.b;
                if (t0 < 0)
                    return false;
                if (t1 >= 0 && lastResult == MeshResult.Failed_HitValenceLimit) {
                    int c0 = opposite_vertex(mesh.GetTriangle(t0), ev.a, ev.b);
                    int c1 = opposite_vertex(mesh.GetTriangle(t1), ev.a, ev.b);
                    int v0 = c0 >= 0 ? mesh.GetVtxTriangleCount(c0) : -1;
                    int v1 = c1 >= 0 ? mesh.GetVtxTriangleCount(c1) : -1;
                    if (v1 > v0) { int tmp = t0; t0 = t1; t1 = tmp; }
                }
                bool splitAnyAlt = false;
                for (int ti = 0; ti < 2 && !splitAnyAlt; ++ti) {
                    int t = (ti == 0) ? t0 : t1;
                    if (t < 0) continue;
                    Index3i te = mesh.GetTriEdges(t);
                    int e1 = -1, e2 = -1;
                    for (int k = 0; k < 3; ++k) {
                        int e = te[k];
                        if (e == eid || triedEdges.Contains(e)) continue;
                        if (e1 < 0) e1 = e; else e2 = e;
                    }
                    if (e1 >= 0 && e2 >= 0) {
                        double l1 = edge_length(mesh, e1), l2 = edge_length(mesh, e2);
                        if (l2 > l1 || (l2 == l1 && e2 < e1)) { int tmp = e1; e1 = e2; e2 = tmp; }
                    }
                    for (int k = 0; k < 2; ++k) {
                        int alt = (k == 0) ? e1 : e2;
                        if (alt < 0) continue;
                        triedEdges.Add(alt);
                        DMesh3.EdgeSplitInfo altInfo;
                        if (mesh.SplitEdge(alt, out altInfo) == MeshResult.Ok) {
                            push(alt); push(altInfo.eNewBN); push(altInfo.eNewCN);
                            if (altInfo.eNewDN >= 0) push(altInfo.eNewDN);
                            splitAnyAlt = true;
                            break;
                        }
                    }
                }
                if (!splitAnyAlt)
                    return false;
                lastResult = mesh.SplitEdge(eid, out info);
                if (lastResult == MeshResult.Ok)
                    return true;
            }
            return false;
        }

        string format_unsplit_reasons()
        {
            var seen = new List<MeshResult>();
            for (int i = 0; i < unsplitEdges.Count; ++i)
                if (!seen.Contains(unsplitEdges[i].Reason))
                    seen.Add(unsplitEdges[i].Reason);
            return string.Join(", ", seen);
        }

        double min_source_distance(Vector2d center, double queryRadius, Func<int, double> distF)
        {
            double cellSize = SafetyDistance + 0.5 * maxSegLength + MathUtil.Epsilon;
            if (segments.Count <= 256 || queryRadius > 16.0 * cellSize) {
                double best = double.MaxValue;
                for (int k = 0; k < segments.Count; ++k) {
                    double d = distF(k);
                    if (d < best) best = d;
                }
                return best;
            }
            var near = segmentGrid.FindNearestInRadius(center, queryRadius, distF);
            return (near.Key >= 0) ? near.Value : double.MaxValue;
        }

        double segment_distance_2d(Vector2d p, Vector2d q, double radius)
        {
            Vector2d m = 0.5 * (p + q);
            double half = 0.5 * p.Distance(q);
            double mAbs = Math.Max(Math.Abs(m.x), Math.Abs(m.y));
            double slack = Math.Max(MathUtil.Epsilon, 1e-9 * Math.Max(radius + half, mAbs));
            return min_source_distance(m, radius + half + 0.5 * maxSegLength + slack,
                (k) => {
                    Vector2d p0 = segments[k].P0, p1 = segments[k].P1;
                    return segment_segment_distance(
                        new Vector3d(p.x - p0.x, p.y - p0.y, 0),
                        new Vector3d(q.x - p0.x, q.y - p0.y, 0),
                        Vector3d.Zero,
                        new Vector3d(p1.x - p0.x, p1.y - p0.y, 0));
                });
        }

        static bool point_in_triangle_2d(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            // the signs below are rounding noise for a triangle without plan area; a point outside its box is never inside
            if (p.x < Math.Min(a.x, Math.Min(b.x, c.x)) || p.x > Math.Max(a.x, Math.Max(b.x, c.x))
                || p.y < Math.Min(a.y, Math.Min(b.y, c.y)) || p.y > Math.Max(a.y, Math.Max(b.y, c.y)))
                return false;
            double area2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            if (area2 == 0.0)
                return false;
            double s1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            double s2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
            double s3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);
            return area2 > 0 ? (s1 >= 0 && s2 >= 0 && s3 >= 0) : (s1 <= 0 && s2 <= 0 && s3 <= 0);
        }

        double triangle_distance_2d(Vector2d a, Vector2d b, Vector2d c, double radius)
        {
            Vector2d m = (a + b + c) / 3.0;
            double rad = Math.Max(m.Distance(a), Math.Max(m.Distance(b), m.Distance(c)));
            double mAbs = Math.Max(Math.Abs(m.x), Math.Abs(m.y));
            double slack = Math.Max(MathUtil.Epsilon, 1e-9 * Math.Max(radius + rad, mAbs));
            return min_source_distance(m, radius + rad + 0.5 * maxSegLength + slack,
                (k) => {
                    Vector2d p0 = segments[k].P0, p1 = segments[k].P1;
                    Vector2d a0 = a - p0, b0 = b - p0, c0 = c - p0, s1 = p1 - p0;
                    if (point_in_triangle_2d(Vector2d.Zero, a0, b0, c0) || point_in_triangle_2d(s1, a0, b0, c0))
                        return 0.0;
                    Vector3d a3 = new Vector3d(a0.x, a0.y, 0), b3 = new Vector3d(b0.x, b0.y, 0), c3 = new Vector3d(c0.x, c0.y, 0);
                    Vector3d s1_3 = new Vector3d(s1.x, s1.y, 0);
                    double d0 = segment_segment_distance(a3, b3, Vector3d.Zero, s1_3);
                    double d1 = segment_segment_distance(b3, c3, Vector3d.Zero, s1_3);
                    double d2 = segment_segment_distance(c3, a3, Vector3d.Zero, s1_3);
                    return Math.Min(d0, Math.Min(d1, d2));
                });
        }

        double triangle_distance_3d(Vector3d a, Vector3d b, Vector3d c, double radius)
        {
            Vector3d m = (a + b + c) / 3.0;
            double rad = Math.Max(m.Distance(a), Math.Max(m.Distance(b), m.Distance(c)));
            double slack = Math.Max(MathUtil.Epsilon, 1e-9 * Math.Max(radius + rad, m.MaxAbs));
            Vector3d ab = b - a, ac = c - a;
            double maxE = Math.Max(ab.MaxAbs, Math.Max(ac.MaxAbs, (c - b).MaxAbs));
            bool degenerate = maxE == 0.0 || !((ab / maxE).Cross(ac / maxE).LengthSquared > 1e-28);
            return min_source_distance(m.xy, radius + rad + 0.5 * maxSegLength + slack,
                (k) => {
                    Vector3d p0 = segments3[k].P0, p1 = segments3[k].P1;
                    Vector3d a0 = a - p0, b0 = b - p0, c0 = c - p0, s1 = p1 - p0;
                    if (degenerate) {
                        double d0 = segment_segment_distance(a0, b0, Vector3d.Zero, s1);
                        double d1 = segment_segment_distance(b0, c0, Vector3d.Zero, s1);
                        double d2 = segment_segment_distance(c0, a0, Vector3d.Zero, s1);
                        return Math.Min(d0, Math.Min(d1, d2));
                    }
                    var tri = new Triangle3d(a0, b0, c0);
                    if (p0 == p1) {
                        var dq = new DistPoint3Triangle3(Vector3d.Zero, tri);
                        dq.GetSquared();
                        return dq.TriangleClosest.Length;
                    }
                    return new DistSegment3Triangle3(new Segment3d(Vector3d.Zero, s1), tri).Get();
                });
        }

        // Same 40-step bisection as MeshIsoCurves (RootMode = Bisection, RootModeSteps = 40), with vIn having field < 0
        // and vOut having field > 0.
        static Vector3d bisect_crossing(Vector3d vIn, Vector3d vOut, Func<Vector3d, double> field)
        {
            Vector3d a = vIn, b = vOut;
            for (int k = 0; k < 40; ++k) {
                Vector3d c = Vector3d.Lerp(a, b, 0.5);
                if (field(c) < 0) a = c; else b = c;
            }
            return Vector3d.Lerp(a, b, 0.5);
        }

        double safe_triangle_distance(Vector3d a, Vector3d b, Vector3d c, double radius, bool in3d)
        {
            return in3d ? triangle_distance_3d(a, b, c, radius) : triangle_distance_2d(a.xy, b.xy, c.xy, radius);
        }

        // Check every incident triangle of an edge in unsplitEdges that still exists and is longer than maxLength:
        // cut it with the same field, level, and edge bisection as the contour, keep the part outside (field >= 0),
        // and return true only if its smallest distance to the sources is below the promised distance minPromised
        // (allowing coordinate-relative rounding so large coordinates such as UTM do not cause false refusals).
        bool safe_part_violates_distance(DMesh3 mesh, double maxLength, Func<Vector3d, double> field, double minPromised, bool in3d)
        {
            if (!(minPromised > 0))
                return false;
            var checkedTris = new HashSet<int>();
            for (int i = 0; i < unsplitEdges.Count; ++i) {
                int eid = unsplitEdges[i].EdgeId;
                if (!mesh.IsEdge(eid)) continue;
                Index2i ev = mesh.GetEdgeV(eid);
                if (mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)) <= maxLength) continue;
                Index2i et = mesh.GetEdgeT(eid);
                for (int ti = 0; ti < 2; ++ti) {
                    int t = (ti == 0) ? et.a : et.b;
                    if (t < 0 || !checkedTris.Add(t)) continue;
                    Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                    mesh.GetTriVertices(t, ref v0, ref v1, ref v2);
                    double f0 = field(v0), f1 = field(v1), f2 = field(v2);
                    bool o0 = f0 >= 0, o1 = f1 >= 0, o2 = f2 >= 0;
                    int nOut = (o0 ? 1 : 0) + (o1 ? 1 : 0) + (o2 ? 1 : 0);
                    if (nOut == 0) continue;
                    double coordScale = Math.Max(SafetyDistance, Math.Max(v0.MaxAbs, Math.Max(v1.MaxAbs, v2.MaxAbs)));
                    double limit = minPromised - 1e-12 * coordScale;
                    if (!(limit > 0)) continue;
                    if (nOut == 3) {
                        if (safe_triangle_distance(v0, v1, v2, minPromised, in3d) < limit)
                            return true;
                    } else if (nOut == 1) {
                        Vector3d vo, vi1, vi2;
                        double fo;
                        if (o0) { vo = v0; fo = f0; vi1 = v1; vi2 = v2; }
                        else if (o1) { vo = v1; fo = f1; vi1 = v2; vi2 = v0; }
                        else { vo = v2; fo = f2; vi1 = v0; vi2 = v1; }
                        if (fo == 0) continue; // single vertex touching f == 0; contour leaves the triangle inside
                        Vector3d c1 = bisect_crossing(vi1, vo, field);
                        Vector3d c2 = bisect_crossing(vi2, vo, field);
                        if (safe_triangle_distance(vo, c1, c2, minPromised, in3d) < limit)
                            return true;
                    } else {
                        Vector3d vi, vo1, vo2;
                        double fo1, fo2;
                        if (!o0) { vi = v0; vo1 = v1; fo1 = f1; vo2 = v2; fo2 = f2; }
                        else if (!o1) { vi = v1; vo1 = v2; fo1 = f2; vo2 = v0; fo2 = f0; }
                        else { vi = v2; vo1 = v0; fo1 = f0; vo2 = v1; fo2 = f1; }
                        Vector3d c1 = (fo1 == 0) ? vo1 : bisect_crossing(vi, vo1, field);
                        Vector3d c2 = (fo2 == 0) ? vo2 : bisect_crossing(vi, vo2, field);
                        if (safe_triangle_distance(vo1, vo2, c2, minPromised, in3d) < limit)
                            return true;
                        if (fo1 != 0 && safe_triangle_distance(vo1, c2, c1, minPromised, in3d) < limit)
                            return true;
                    }
                }
            }
            return false;
        }

        DMesh3 refine_near_sources(double maxLength, double reach, bool reach3d = false, bool marginRule = false, bool longestFirst = false)
        {
            MarginRuleSplits = 0;
            unsplitEdges.Clear();
            DMesh3 mesh = new DMesh3(Terrain);
            var queue = longestFirst ? null : new Queue<int>();
            var heap = longestFirst ? new MinHeap() : null;
            Action<int> push = (e) => {
                if (!longestFirst) { queue.Enqueue(e); return; }
                Index2i v = mesh.GetEdgeV(e);
                heap.Enqueue(e, -mesh.GetVertex(v.a).Distance(mesh.GetVertex(v.b)));
            };
            foreach (int e in mesh.EdgeIndices()) push(e);
            while (longestFirst ? heap.Count > 0 : queue.Count > 0) {
                // (every entry is current unless an alternate-edge split shortened it early; stale heap entries are skipped below)
                int eid; double key = 0;
                if (longestFirst) heap.TryDequeue(out eid, out key); else eid = queue.Dequeue();
                if (mesh.IsEdge(eid) == false) continue;
                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
                double len = a.Distance(b);
                if (longestFirst && -key != len) continue;
                if (len <= maxLength) continue;
                // lower bound of the edge's distance: midpoint distance minus half the length
                bool in3d = reach3d && ReachHorizontalInGuaranteed == false;
                // the length in the metric of the mode (xy: Horizontal, AlongSurface; 3D: Guaranteed) and the midpoint distance, queried
                // to reach + that length (the margin rule below needs that much; beyond it neither test can split)
                double l = in3d ? len : a.xy.Distance(b.xy), far = reach + l;
                double dm = in3d ? distance_3d(0.5 * (a + b), far) : horizontal_distance(0.5 * (a.xy + b.xy), far);
                bool split = dm <= reach + 0.5 * l;
                // the margins of the ends: a distance to several sources (a polyline, several crests) is not convex, and the midpoint
                // test alone does not bound them (#2037); the distance is 1-Lipschitz, which the chord bound needs. Only for an edge
                // longer than maxLength in the metric (a shorter one is within the bound as it is), and only where it can fire:
                // margins of at most l put the midpoint within reach + l (d(M) <= (d(A) + d(B)) / 2 + l / 2)
                if (!split && marginRule && SkipMarginRule == false && l > maxLength && dm <= far) {
                    double da = Math.Min(in3d ? distance_3d(a, far) : horizontal_distance(a.xy, far), far);
                    double db = Math.Min(in3d ? distance_3d(b, far) : horizontal_distance(b.xy, far), far);
                    if ((da - reach) + (db - reach) <= l) { split = true; MarginRuleSplits++; }
                }
                if (!split) continue;
                DMesh3.EdgeSplitInfo info;
                MeshResult sr;
                if (!try_split_edge(mesh, eid, push, out info, out sr)) {
                    unsplitEdges.Add(new UnsplitEdge(eid, sr));
                    continue;
                }
                push(eid); push(info.eNewBN); push(info.eNewCN);
                if (info.eNewDN >= 0) push(info.eNewDN);
            }
            return mesh;
        }

        bool compute_horizontal()
        {
            Lines.Clear();
            build_segments();
            if (segments.Count == 0) return fail(Statuses.InvalidInput, "no sources");
            if (!(tol > 0)) return fail(Statuses.InvalidInput, "Tolerance must be positive (Horizontal)");
            // the line points are exact on the edges; between them a chord of an arc of radius
            // SafetyDistance (around convex corners and line ends) lies inside it by its sagitta, which is at most
            // Tolerance for a chord of up to 2 sqrt(Tolerance (2 SafetyDistance - Tolerance)) (exact, not the first-order
            // len^2 / (8 SafetyDistance), which let a chord of that length go Tolerance^2 / (2 SafetyDistance) further, and
            // 0.134 SafetyDistance where the cap below applied for a Tolerance above SafetyDistance / 8); a chord inside a
            // triangle crossed by the line, V inside and A, B outside, is at most that length (#2037): VA and VB have a point at
            // distance SafetyDistance, so they are split down to it; if AB is too (or is no longer), |PQ| <= max(|VA|, |VB|, |AB|)
            // (in Horizontal mode the lengths in xy: the split length is the 3D one, at least the xy one);
            // if AB is longer and not split, the margins of A and B beyond the distance add up to more than |AB| (the refinement
            // splits it otherwise, refine_near_sources), and the distance to any set of sources is 1-Lipschitz, so |PA| >= the margin
            // of A, |QB| >= that of B: |PQ| <= |VA| + |VB| - |PA| - |QB| < 2 maxLength - |AB| < maxLength. The sagitta bound holds
            // for the distance to any union of convex sources. An edge whose split fails (SplitEdge) is first retried after splitting
            // another edge of an incident triangle; if it still stays long and the distance cannot be kept, Horizontal and Guaranteed
            // modes refuse with NotCertified (DistanceGuaranteed = false). The edges are split to that length, and at most to
            // SafetyDistance (a chord of SafetyDistance has a sagitta of 0.134 SafetyDistance, below a Tolerance from SafetyDistance on)
            double maxLength = MaxChordLength(SafetyDistance, tol);
            if (has_outliers(SafetyDistance) || refinement_too_large(SafetyDistance, maxLength))
                return false;
            RefinedTerrain = refine_near_sources(maxLength, SafetyDistance, marginRule: true, longestFirst: !RefineInQueueOrder);
            double D = SafetyDistance;
            Func<Vector3d, double> field = (p) => Math.Min(horizontal_distance(p.xy, 2 * D), 2 * D) - D;
            var iso = new MeshIsoCurves(RefinedTerrain, field) {
                RootMode = MeshIsoCurves.RootfindingModes.Bisection, RootModeSteps = 40, WantGraphEdgeInfo = true
            };
            iso.Compute();
            drop_touching_edges(iso, field);
            chain_graph(iso.Graph);
            if (unsplitEdges.Count > 0) {
                double minLineDist2d = double.MaxValue;
                double lineCoordScale = D;
                foreach (var line in Lines)
                    for (int i = 0; i + 1 < line.Count; ++i) {
                        minLineDist2d = Math.Min(minLineDist2d, segment_distance_2d(line[i].xy, line[i + 1].xy, 2 * D));
                        lineCoordScale = Math.Max(lineCoordScale, Math.Max(line[i].MaxAbs, line[i + 1].MaxAbs));
                    }
                double minAllowed = double.IsInfinity(tol) ? 0.5 * Math.Sqrt(3) * D : Math.Max(0.0, D - tol);
                bool chordTooClose = minLineDist2d < minAllowed - 1e-12 * lineCoordScale;
                bool missedContour = !chordTooClose && safe_part_violates_distance(RefinedTerrain, maxLength, field, minAllowed, in3d: false);
                if (chordTooClose || missedContour) {
                    string reasons = format_unsplit_reasons();
                    if (chordTooClose)
                        return fail(Statuses.NotCertified, "the horizontal safety distance cannot be kept (min line distance "
                            + minLineDist2d.ToString("R", CultureInfo.InvariantCulture) + " < " + minAllowed.ToString("R", CultureInfo.InvariantCulture)
                            + "): " + unsplitEdges.Count + " terrain edge(s) near the sources could not be split (" + reasons + ")");
                    return fail(Statuses.NotCertified, "the horizontal safety distance cannot be kept (a contour near the sources may be missed): "
                        + unsplitEdges.Count + " terrain edge(s) near the sources could not be split (" + reasons + ")");
                }
            }
            return true;
        }

        /// <summary> (tests) the reach of the refinement in Guaranteed mode measured horizontally, as before #2037: the seam that reaches the safe-side guard </summary>
        internal bool ReachHorizontalInGuaranteed;
        /// <summary> (tests, measurements) the margin rule of the refinement off, as before #2037; and the splits it made in the last refinement </summary>
        internal bool SkipMarginRule;
        internal int MarginRuleSplits;
        /// <summary> (tests, measurements) the refinement of Horizontal and Guaranteed mode in the queue order of before #2044 </summary>
        internal bool RefineInQueueOrder;
        /// <summary> (tests, measurements) the relaxations of the last Compute's certificate </summary>
        internal long CertifyRelaxations;

        // (the old order of the operations: SeparateSweeps and KeepNarrowGaps bring nothing on terrain bands, #2229)
        internal static Remesher BandRemesher(DMesh3 band) => new Remesher(band) { MinTriangleQuality = 0, SeparateSweeps = false, KeepNarrowGaps = false };

        bool compute_along_surface()
        {
            Lines.Clear();
            // (0 and negative mean the default; a NaN would pass as the default too, +infinity in SafetyMargin
            // as a line out of reach: success with no lines)
            if (MathUtil.IsFinite(EdgeLength) == false || MathUtil.IsFinite(SafetyMargin) == false)
                return fail(Statuses.InvalidInput, "EdgeLength and SafetyMargin must be finite (AlongSurface)");
            double h = (EdgeLength > 0) ? EdgeLength : SafetyDistance / 8;
            if (h <= 0)
                return fail(Statuses.InvalidInput, "the edge length is not positive (AlongSurface)");
            if (has_outliers(3 * SafetyDistance + 2 * h))
                return false;
            if (!(source_steps(0.5 * h) <= MaxSourcePoints))
                return fail(Statuses.TooLarge, "the densified sources would have more than MaxSourcePoints points");
            if (refinement_too_large(3 * SafetyDistance + 2 * h, h))
                return false;

            // source points: densified polylines and the given points
            var pts = new List<Vector3d>(SourcePoints);
            if (polyLines != null)
                foreach (var line in polyLines)
                    for (int i = 0; i + 1 < line.Count || (line.Count == 1 && i == 0); ++i) {
                        Vector3d a = line[i], b = (i + 1 < line.Count) ? line[i + 1] : line[i];
                        int steps = Math.Max(1, MathUtil.ToIntSaturating(Math.Ceiling(a.Distance(b) / (0.5 * h))));
                        for (int k = 0; k <= steps; ++k)
                            pts.Add(Vector3d.Lerp(a, b, (double)k / steps));
                    }
            if (pts.Count == 0)
                return fail(Statuses.InvalidInput, "no sources");

            // only the band within 3 x SafetyDistance of the sources matters (the distance along the
            // surface is at least the straight distance; the margin keeps the band boundary, where the
            // heat method is less accurate, away from the line): cut it out, then remesh it uniformly
            // with the break lines and its boundary kept
            double band = 3 * SafetyDistance + 2 * h;
            // large (survey) triangles near the sources are split first, so the band is not whole triangles
            build_segments();
            DMesh3 refined = refine_near_sources(2 * h, band);
            var grid = new PointHashGrid3d<int>(band, -1);
            for (int i = 0; i < pts.Count; ++i)
                grid.InsertPointUnsafe(i, pts[i]);
            var band_tris = new MeshFaceSelection(refined);
            var seeds = new List<int>();
            foreach (int tid in refined.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                refined.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d m = (a + b + c) / 3;
                double rad = Math.Max(m.Distance(a), Math.Max(m.Distance(b), m.Distance(c)));
                var near = grid.FindNearestInRadius(m, band + rad, (i) => pts[i].Distance(m));
                if (near.Key < 0) continue;
                band_tris.Select(tid);
                if (near.Value <= rad + h) seeds.Add(tid);
            }
            // the band cut out of the triangles can touch itself at vertices (bowties) and leave islands of
            // triangles that are near a source in space but not connected to it on the terrain. The heat
            // method gives arbitrary distances on islands without a source (they then made spurious lines,
            // depending on rounding, eg at UTM coordinates), and the remesher degenerates at bowties: keep
            // the bowtie-free part connected to the sources
            band_tris.RemoveBowties();
            seeds.RemoveAll((tid) => band_tris.IsSelected(tid) == false);
            var keep = new MeshFaceSelection(refined);
            if (seeds.Count > 0)
                keep.FloodFill(seeds.ToArray(), (tid) => band_tris.IsSelected(tid));
            if (keep.Count == 0)
                return true;        // no terrain near the sources
            RemeshedTerrain = new DSubmesh3(refined, keep).SubMesh;
            // (MeasureAlongSurface: the same band before the remeshing, connected to the sources and bowtie-free)
            DMesh3 measureBand = MeasureAlongSurface ? new DSubmesh3(refined, keep).SubMesh : null;
            Remesher remesher = BandRemesher(RemeshedTerrain);
            MeshConstraintUtil.PreserveBoundaryAndFeatures(remesher, FeatureAngle);
            remesher.SetTargetEdgeLength(h);
            remesher.SmoothSpeedT = 0.5;
            // (#1898) refuse a collapse that leaves a flat triangle (and a smoothing move that turns one over): the band's break lines and its
            // boundary are constrained, so a collapse along such a straight line could leave three collinear corners, all fixed, that no later
            // pass removes. Zero-area triangles have no cotangent weights for the heat method, and PolyhedralGeodesicDistance refuses some
            remesher.PreventNormalFlips = true;
            // (#1921) a split whose midpoint rounds onto a vertex of the cap beside the edge leaves a zero-length edge, in frames of small cells at large coordinates
            remesher.PreventCoincidentSplits = true;
            for (int k = 0; k < 8; ++k)
                remesher.BasicRemeshPass();
            // a last pass without smoothing collapses / flips away triangles the last smoothing made degenerate
            remesher.EnableSmoothing = false;
            remesher.BasicRemeshPass();
            DMesh3 mesh = RemeshedTerrain;

            // sources mapped to the nearest vertices; sources off the terrain are ignored
            var spatial = new DMeshAABBTree3(mesh, true);
            var sources = new HashSet<int>();
            foreach (Vector3d p in pts) {
                int tid = spatial.FindNearestTriangle(p, h);
                if (tid < 0) continue;
                Index3i t = mesh.GetTriangle(tid);
                int best = t.a;
                foreach (int v in new[] { t.b, t.c })
                    if (mesh.GetVertex(v).DistanceSquared(p) < mesh.GetVertex(best).DistanceSquared(p)) best = v;
                sources.Add(best);
            }

            if (sources.Count == 0)
                return true;        // all sources off the terrain
            Geodesic = new MeshGeodesicDistance(mesh) { TimeFactor = 0.25 };
            if (Geodesic.Compute(sources) == false)
                return fail(Statuses.Failed, "the distance along the surface (MeshGeodesicDistance) failed");
            double[] dist = Geodesic.Distance;
            double level = SafetyDistance + ((SafetyMargin >= 0) ? SafetyMargin : 0.35 * h);
            var iso = new MeshIsoCurves(mesh, (v) => 0) {
                // NaN: not reachable from a source
                VertexValueF = (vid) => double.IsNaN(dist[vid]) ? SafetyDistance : dist[vid] - level,
                RootMode = MeshIsoCurves.RootfindingModes.SingleLerp
            };
            iso.Compute();
            chain_graph(iso.Graph);
            if (MeasureAlongSurface)
                measure_along_surface(measureBand, pts, band, h);
            return true;
        }

        // MeasureAlongSurface: the distance along the refined terrain (not remeshed) from the source points, by
        // PolyhedralGeodesicDistance: the source points are inserted as vertices into a copy (a corner within 1e-9 x h is
        // taken as it is, a point within 1e-9 x h of an edge splits the edge, any other point pokes its triangle), and each
        // line point, projected onto the copy, gets the distance of the window propagation at its point (TracePath)
        void measure_along_surface(DMesh3 refined, List<Vector3d> pts, double band, double h)
        {
            // (refined: the band cut out of the refined terrain, unchanged; mesh: its copy that gets the source points)
            var mesh = new DMesh3(refined, false, MeshComponents.None);
            var tree0 = new DMeshAABBTree3(refined, true);
            // the triangles of the copy by the triangle of refined they come from (ids of refined stay valid in the copy)
            var parts = new Dictionary<int, List<int>>();
            foreach (int t in refined.TriangleIndices()) parts[t] = new List<int> { t };
            var origin = new Dictionary<int, int>();
            var sources = new HashSet<int>();
            // a source point within 1e-4 x h of a corner is taken at the corner, within 1e-4 x h of an edge at the edge: closer
            // pokes or splits make slivers that the window propagation does not get through (WindowLimit); the measured distance
            // then starts up to 1e-4 x h from the source point
            double eps = 1e-4 * h;
            foreach (Vector3d p in pts) {
                int t0 = tree0.FindNearestTriangle(p, h);   // (sources farther than h from the band are off the terrain, as in the main path)
                if (t0 < 0) continue;
                // the candidates: the parts of t0 and of its neighbours (a point near an edge of t0)
                var cand = new List<int>(parts[t0]);
                Index3i nb = refined.GetTriNeighbourTris(t0);
                for (int k = 0; k < 3; ++k) if (nb[k] >= 0) cand.AddRange(parts[nb[k]]);
                int best = -1; double bestD = double.MaxValue; Vector3d bary = Vector3d.Zero;
                foreach (int t in cand) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    mesh.GetTriVertices(t, ref a, ref b, ref c);
                    var d = new DistPoint3Triangle3(p, new Triangle3d(a, b, c)).Compute();
                    if (d.DistanceSquared < bestD) { bestD = d.DistanceSquared; best = t; bary = d.TriangleBaryCoords; }
                }
                if (best < 0) continue;
                Index3i tv = mesh.GetTriangle(best);
                Vector3d q = bary.x * mesh.GetVertex(tv.a) + bary.y * mesh.GetVertex(tv.b) + bary.z * mesh.GetVertex(tv.c);
                int vNear = -1;
                for (int k = 0; k < 3; ++k) if (mesh.GetVertex(tv[k]).Distance(q) <= eps) vNear = tv[k];
                if (vNear >= 0) { sources.Add(vNear); continue; }
                int from = origin.TryGetValue(best, out int o) ? o : best;
                int edgeK = -1;
                for (int k = 0; k < 3; ++k) {
                    Vector3d ea = mesh.GetVertex(tv[k]), eb = mesh.GetVertex(tv[(k + 1) % 3]);
                    if (new Segment3d(ea, eb).DistanceSquared(q) <= eps * eps) edgeK = k;
                }
                if (edgeK >= 0) {
                    int va = tv[edgeK], vb = tv[(edgeK + 1) % 3];
                    int eid = mesh.FindEdge(va, vb);
                    Index2i et = mesh.GetEdgeT(eid);
                    double tpar = mesh.GetVertex(va).Distance(q) / mesh.GetVertex(va).Distance(mesh.GetVertex(vb));
                    Index2i ev = mesh.GetEdgeV(eid);
                    if (ev.a != va) tpar = 1 - tpar;
                    if (mesh.SplitEdge(eid, out DMesh3.EdgeSplitInfo info, tpar) != MeshResult.Ok) return;
                    int o0 = origin.TryGetValue(et.a, out int x0) ? x0 : et.a;
                    parts[o0].Add(info.eNewT2); origin[info.eNewT2] = o0;
                    if (et.b >= 0 && info.eNewT3 >= 0) {
                        int o1 = origin.TryGetValue(et.b, out int x1) ? x1 : et.b;
                        parts[o1].Add(info.eNewT3); origin[info.eNewT3] = o1;
                    }
                    sources.Add(info.vNew);
                } else {
                    if (mesh.PokeTriangle(best, bary, out DMesh3.PokeTriangleInfo info) != MeshResult.Ok) return;
                    parts[from].Add(info.new_t1); origin[info.new_t1] = from;
                    parts[from].Add(info.new_t2); origin[info.new_t2] = from;
                    sources.Add(info.new_vid);
                }
            }
            if (sources.Count == 0) return;
            var list = new List<int>(sources);
            list.Sort();
            var pg = new PolyhedralGeodesicDistance(mesh) { MaxDistance = band };
            PolyhedralGeodesicStatus st = pg.Compute(list);
            if (st != PolyhedralGeodesicStatus.Ok && st != PolyhedralGeodesicStatus.PartiallyReached) return;
            var tree = new DMeshAABBTree3(mesh, true);
            double min = double.MaxValue;
            int below = 0;
            foreach (var line in Lines)
                foreach (Vector3d p in line) {
                    int tid = tree.FindNearestTriangle(p);
                    double dp = double.MaxValue;
                    if (tid >= 0) {
                        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                        mesh.GetTriVertices(tid, ref a, ref b, ref c);
                        var d = new DistPoint3Triangle3(p, new Triangle3d(a, b, c)).Compute();
                        PolyhedralGeodesicPath path = pg.TracePath(tid, d.TriangleBaryCoords);
                        if (path.Status == PolyhedralGeodesicPathStatus.Ok && path.Distance < double.MaxValue) dp = path.Distance;
                    }
                    // a line point that is off the band, unreached or not traced: the measurement failed (it is no safe point)
                    if (!(dp < double.MaxValue)) { LinePointsBelowSafetyDistance = 0; return; }
                    min = Math.Min(min, dp);
                    if (dp < SafetyDistance) below++;
                }
            MinLineGeodesic = min;
            LinePointsBelowSafetyDistance = below;
            AlongSurfaceMeasured = true;
        }

        // The line is the border of the region within the distance (field < 0); a value of exactly 0 counts as outside.
        // MeshIsoCurves adds a terrain edge whose two ends are both at 0 as an OnEdge segment from each triangle at it
        // that is not on one side, and one arbitrary edge of a triangle whose three values are 0 (#1793). Where the
        // level runs along terrain edges (sources on grid lines, a distance of whole cells) that gave chords across
        // triangles and lines split at their corners. Such a segment is kept only if a triangle at its terrain edge
        // has a vertex within the distance: then it borders that region.
        void drop_touching_edges(MeshIsoCurves iso, Func<Vector3d, double> field)
        {
            DMesh3 mesh = iso.Mesh;
            var drop = new List<int>();
            foreach (int eid in iso.Graph.EdgeIndices()) {
                MeshIsoCurves.GraphEdgeInfo info = iso.GraphEdges[eid];
                if (info.caseType != MeshIsoCurves.TriangleCase.OnEdge)
                    continue;
                int me = info.mesh_edges.a;
                Index2i ev = mesh.GetEdgeV(me), et = mesh.GetEdgeT(me);
                bool borders = false;
                for (int k = 0; k < 2 && !borders; ++k) {
                    int t = k == 0 ? et.a : et.b;
                    if (t < 0) continue;
                    Index3i tri = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j)
                        if (tri[j] != ev.a && tri[j] != ev.b && field(mesh.GetVertex(tri[j])) < 0) borders = true;
                }
                if (!borders) drop.Add(eid);
            }
            foreach (int eid in drop)
                iso.Graph.RemoveEdge(eid, true);
        }

        // chain the iso segments into polylines: every edge exactly once; lines run between end points
        // and junctions (degree != 2), the rest are closed loops
        void chain_graph(DGraph3 g)
        {
            var used = new HashSet<int>();
            foreach (int v in g.VertexIndices()) {
                if (g.GetVtxEdgeCount(v) == 2) continue;
                foreach (int eid in g.VtxEdgesItr(v))
                    if (used.Contains(eid) == false)
                        add_line(walk(g, v, eid, used));
            }
            foreach (int eid in g.EdgeIndices())
                if (used.Contains(eid) == false)
                    add_line(walk(g, g.GetEdgeV(eid).a, eid, used));
        }

        void add_line(List<Vector3d> line)
        {
            if (line.Count > 1) Lines.Add(line);
        }

        static List<Vector3d> walk(DGraph3 g, int start, int eid, HashSet<int> used)
        {
            var line = new List<Vector3d>() { g.GetVertex(start) };
            int cur = start;
            while (true) {
                used.Add(eid);
                Index2i ev = g.GetEdgeV(eid);
                int next = (ev.a == cur) ? ev.b : ev.a;
                line.Add(g.GetVertex(next));
                if (next == start || g.GetVtxEdgeCount(next) != 2)
                    break;
                int ne = -1;
                foreach (int e in g.VtxEdgesItr(next))
                    if (used.Contains(e) == false) { ne = e; break; }
                if (ne < 0)
                    break;
                cur = next; eid = ne;
            }
            return line;
        }
    }
}
