// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Quality mesh of a domain: the constrained Delaunay triangulation of <see cref="ConstrainedDelaunayMesh2"/>, refined by
    /// Delaunay refinement until every triangle meets the minimum angle, the maximum area and the size function, or the Steiner
    /// limit is reached. Conforming: every output triangle has an empty circumcircle, also across segments, except across
    /// locked segments, which are never split (spec O2, O9).
    /// </summary>
    /// <remarks>
    /// <para>Ruppert's algorithm (1995) with Shewchuk's refinements (2002): encroached subsegments are split first, a bad
    /// triangle gets a vertex at its circumcentre unless that would encroach a subsegment, which is then split instead; a
    /// subsegment at an input vertex is split at a power of two from it (concentric shells), so that small input angles do not
    /// make refinement run away. Triangles whose small angle lies between two constrained edges are not refined for their angle.
    /// Split points are computed on the original input segment, so they stay within rounding of it however often a piece is
    /// split (spec O12).</para>
    /// <para>Without <see cref="Conforming"/> (the default), only a vertex inside the diametral lens of a subsegment encroaches on it
    /// (Shewchuk 2002, section 6.4: the points that see it under at least 120 degrees, a narrower region than the diametral circle)
    /// when the angle bound is at most arcsin(sqrt 3 / 4) = 25.65 degrees, the bound the paper proves for lenses; above it the
    /// diametral circle is used. As the paper's rule says (after Chew 1993), before a subsegment is bisected the free vertices (made by
    /// refinement, on no constraint) in its open diametral circle that see its midpoint are deleted. The paper's termination proof is
    /// for circumcentres and midpoint bisection; this mesher also inserts off-centres, splits at concentric shells next to input
    /// vertices and, on the snap grid, rounds every point to a pixel centre, so termination here is measured (catalogue, corpus, Herne
    /// tiles), not proven, and the Steiner limit bounds every run. With Conforming the circle is always used (O2).</para>
    /// <para>Terminates: angles up to about 33 degrees converge on ordinary input; any input stops at the Steiner limit
    /// (default 10 x (points + segments) + 100 000, spec Q13). Pieces that are too short to split in doubles stay as they are.</para>
    /// <para>Locked segments and locked rings (<see cref="Mesh2Segment.Locked"/>, <see cref="Mesh2Ring.Locked"/>; spec O8, O9) are
    /// never split by refinement; crossing constraints are still split at their intersections when <see cref="ResolveCrossings"/> is on.
    /// When a bad triangle's circumcentre or off-centre walks into or lands on a locked edge (also within rounding: a vertex there
    /// would leave a triangle without area beside the edge), refinement falls back to the triangle's
    /// centroid (for area or size-function bounds) or to valid interior candidates with a strict insertion-radius floor (for angle bounds),
    /// leaving only triangles whose circumcentre is genuinely blocked behind a locked edge (listed in
    /// <see cref="ConstrainedMesh2.BadTriangles"/> when below the angle). Under both <see cref="MinAngle"/> and <see cref="MaxArea"/>,
    /// triangles incident to a locked edge of length L have an angle-consistent area floor of (L^2 / 4) tan(MinAngle); with
    /// <see cref="MinAngle"/> = 0 there is no area floor.</para>
    /// <para>The mesh may not fill the convex hull. With no outer rings, no snap tolerance and at least one input constraint, the domain
    /// is the convex hull of the input minus holes. If such a run stops at the Steiner limit and the hull has exterior strips at least
    /// 2,000 times longer than high along a hull edge, the run is repeated once without those strips. The result is then valid but
    /// lacks them: <see cref="ConstrainedMesh2.PeeledHullTriangleCount"/> and <see cref="ConstrainedMesh2.PeeledHullArea"/> report how
    /// many triangles and how much area are missing, and the diagnostics say so. Runs that succeed at the first try, and runs with
    /// outer rings, are unchanged. Closed outlines are best passed as <see cref="Mesh2Ring"/>, which has no hull strips.</para>
    /// <para>Existing triangulations can be refined further via <see cref="Refine(TriangulationMesh2, IReadOnlyList{double?}, CancellationToken)"/>
    /// and <see cref="Refine(ConstrainedMesh2, IReadOnlyList{double?}, CancellationToken)"/> with optional per-triangle maximum areas (spec I8, O17).</para>
    /// </remarks>
    public sealed partial class QualityMesh2
    {
        // the same options in a new instance, for callers that mesh in a frame of their own (ContourLoftStack)
        internal QualityMesh2 Copy() => (QualityMesh2)MemberwiseClone();

        /// <summary> Minimum angle in degrees, at least 0 and below 60 (0: no angle bound). Default 20 (spec O3). </summary>
        public double MinAngle = 20;
        /// <summary>
        /// Maximum triangle angle in degrees, in (60, 180], or null (the default: no bound; 180 is a valid bound that nothing can
        /// violate, so it changes nothing). Combined with <see cref="MinAngle"/>, <see cref="MaxArea"/> and <see cref="SizeFunction"/>
        /// (spec Q3, O4). Best effort: the minimum-angle termination proofs do not cover splitting for the maximum angle, so the
        /// run is bounded by <see cref="SteinerLimit"/> and the refinement work cap, and every triangle that still violates the bound
        /// is listed in <see cref="ConstrainedMesh2.BadTriangles"/>, which with this option is the union of the triangles below
        /// <see cref="MinAngle"/> and those above this angle. Below 90 degrees (every angle of every triangle acute) there is no
        /// guarantee at all. Near 90 degrees with small input angles (about 3 degrees) the run goes on to the Steiner limit and ends
        /// with <see cref="ConstrainedMesh2.SteinerLimitReached"/>. A triangle is left above the bound when its split fails (a locked
        /// edge or a blocked or unsplittable position, oracle exemptions), when the snap grid is below its two-pixel floor, or when the
        /// Steiner limit or the work cap stops the run.
        /// </summary>
        public double? MaxAngle;
        bool HasMaxAngle => MaxAngle.HasValue && MaxAngle.Value < 180;
        /// <summary> Maximum triangle area, or null. </summary>
        public double? MaxArea;
        /// <summary>
        /// Target size at a point: the longest edge of a triangle may be at most h(x, y) at its centroid (decision D9), or null. Must
        /// be deterministic and thread safe; it is combined with the other bounds by taking the stricter one.
        /// </summary>
        public Func<double, double, double> SizeFunction;
        /// <summary> Most Steiner points to insert, or null for 10 x (points + segments) + 100 000. Every insertion counts, also of a
        /// vertex that is deleted later (diametral lenses delete free vertices before a bisection), so the output may hold fewer Steiner
        /// points than the limit when it was reached. </summary>
        public int? SteinerLimit;
        /// <summary>
        /// Conforming Delaunay even without bounds: split subsegments until none is encroached (spec O2), encroachment by the
        /// diametral circle. Off (the default): the result is constrained Delaunay, and up to 25.65 degrees encroachment is by the
        /// diametral lens, which inserts fewer points.
        /// </summary>
        public bool Conforming;
        /// <summary> Split crossing constraints (default); off: a crossing is a failure. </summary>
        public bool ResolveCrossings = true;
        /// <summary>
        /// Snap tolerance in coordinate units (spec O11, decision D14), as <see cref="ConstrainedDelaunayMesh2.SnapTolerance"/>; 0: automatic
        /// only. Every vertex refinement adds is on the grid too: Steiner and split points are rounded to pixel
        /// centres when inserted; a triangle whose shortest edge is at most two pixels is not refined; a triangle whose rounded point is
        /// taken or within half a pixel of a constraint stays, and a subsegment without a valid split point on the grid stays; both are
        /// counted in the diagnostics.
        /// The input's own rounding moves a point by at most half a pixel per axis; refinement vertices are hot pixels too and may reroute other
        /// chains, so at a sub-pixel wedge a chain can end up to about 2 pixels from its input edge (MESHING2D_SNAP.md, D14).
        /// </summary>
        public double SnapTolerance;

        /// <summary>
        /// Thin-wedge collapse tolerance in coordinate units (spec O13, F-19), as <see cref="ConstrainedDelaunayMesh2.WedgeTolerance"/>;
        /// 0 (default): off. A moved vertex lies on its host within rounding, not exactly (see there). Typical production value:
        /// <c>3 * SnapTolerance</c>.
        /// </summary>
        public double WedgeTolerance;


        /// <summary>
        /// Optional decimal output grid precision (spec O12, F-65): when set to <c>d</c> in <c>0..15</c>, every output vertex
        /// (input, constructed, and Steiner) is an exact decimal grid centre <c>k / 10^d</c>. Rounding an output vertex to
        /// <c>d</c> places with a correctly rounded decimal rounding (and with <see cref="Math.Round(double, int)"/> on .NET 10
        /// and .NET 11 within <c>|coord| * 10^d &lt; 2^40</c>) returns it unchanged, so post-export decimal rounding changes no
        /// coordinate and flips no triangle. Each input coordinate snaps to a neighbouring grid centre (the cell of the binary64
        /// spacing <c>fl(10^-d)</c>), which can differ from decimal rounding of the input by one unit of <c>10^-d</c> near a
        /// midpoint. Inherits the snap-grid index limit (<c>|coord| * 10^d &lt; 2^40</c>); setting a non-zero
        /// <see cref="SnapTolerance"/> that disagrees with <c>10^-d</c> throws <see cref="ArgumentException"/>.
        /// <c>null</c> (default): disabled (uses <see cref="SnapTolerance"/>).
        /// </summary>
        public int? OutputDecimalPlaces;

        /// <summary>
        /// Remove redundant free interior Steiner points after refinement (spec O14, default <c>false</c>).
        /// Only free Steiner vertices (created by refinement and not on any constrained segment or hull boundary) are
        /// candidates; a vertex is removed only when the exact Delaunay retriangulation of its star polygon satisfies
        /// all active minimum-angle, area, non-encroachment, and Delaunay invariants without increasing the number of
        /// triangles below <see cref="MinAngle"/>. Disabled when <see cref="SizeFunction"/> is set (spec O14 / O6).
        /// Deterministic.
        /// </summary>
        public bool ReduceSteiner;

        /// <summary>
        /// Number of post-refinement Steiner-point smoothing passes (spec O15, F-64/c); 0 (default): off.
        /// Each pass visits every free Steiner vertex (created by refinement and not on any constraint or hull boundary)
        /// in deterministic vertex-index order and relocates it only if the move strictly improves the smallest angle of
        /// its incident star while keeping exact orientation, local/conforming Delaunay invariants, active area/size
        /// bounds, and the snap grid (when set).
        /// </summary>
        public int SmoothingPasses;

        /// <summary>
        /// Coarsening after refinement (opt-in, default 0: off): at most this many rounds, each a pass of the vertex removal of
        /// <see cref="ReduceSteiner"/>, a pass of the (2,1) move that replaces two adjacent free Steiner vertices by one point
        /// (M. A. Abdelkader, S. A. Mitchell, M. S. Ebeida, CG:YRF 2014; not on the snap grid) and one optimal-Delaunay-triangulation
        /// smoothing pass (L. Chen, J. Xu 2004). Every step is checked exactly as in <see cref="ReduceSteiner"/> and
        /// <see cref="SmoothingPasses"/> (a move need only keep the smallest angle above <see cref="MinAngle"/>), so the result meets
        /// every bound refinement met, with fewer triangles. The rounds stop when one neither removes nor moves a vertex, or after two
        /// idle rounds in a row (fewer removals than one in a thousand of the live Steiner vertices, at least one). Disabled like
        /// <see cref="ReduceSteiner"/>, with a diagnostic; deterministic. All three passes of each round (removal, (2,1) move and
        /// ODT smoothing) are evaluated speculatively on several threads from 4 000 Steiner vertices on (not on the snap grid) and
        /// committed serially in the serial order, so the result is the serial one bit for bit for every thread count
        /// (<see cref="CoarseningMaxThreads"/>). The global path visits every vertex in a round; the opt-in
        /// <see cref="CoarseningLocalSmoothing"/> keeps a frontier between rounds. On the 200k-triangle benchmark the idle rule
        /// keeps 100 requested rounds below 10 s on net10.0 (docs/internal/design/MESHING2D_GRADED_SEEDING.md).
        /// </summary>
        public int CoarseningRounds;

        /// <summary>
        /// Opt-in for <see cref="CoarseningRounds"/> (default false: every round visits every vertex): after the first round, the
        /// smoothing moves only vertices near the removals and (2,1) moves of the rounds, and each pass tries only the vertices whose
        /// neighbourhood changed since that pass last tried them. The later rounds then cost in proportion to what changes, not to
        /// the mesh; the result has somewhat more triangles than with the global smoothing (on 200k triangles about 0.7 to
        /// 0.8 % more for about 30 to 40 % less time; on small meshes about 2 % more and no gain; docs/internal/design/MESHING2D_GRADED_SEEDING.md). Every bound is kept
        /// as with the default; deterministic. Ignored on the snap grid (its pixel checks reach beyond a vertex's neighbourhood).
        /// </summary>
        public bool CoarseningLocalSmoothing;

        /// <summary>
        /// The most threads the three passes of <see cref="CoarseningRounds"/> (removal, (2,1) move and ODT smoothing) evaluate on
        /// (default 0: the processor count up to 8, and 1 on a thread pool thread or inside <see cref="gParallel.SerialOnThisThread"/>;
        /// 1: serial). The result does not depend on it: the evaluations are speculative and read-only, commits happen serially in
        /// the serial order, and any speculation invalidated by an earlier commit of its block is evaluated again serially. Passes with
        /// fewer than 4 000 Steiner vertices (or on the snap grid) are always serial.
        /// </summary>
        public int CoarseningMaxThreads;

        /// <summary>
        /// Opt-in smallest-area-first refinement queue and expanded petal boundary search for pure angle-bound grading
        /// (default <c>false</c>: off, keeping the default output bit-identical to worst-angle-first refinement).
        /// Applies only when <see cref="MinAngle"/> &gt; 0 and no size bound (<see cref="MaxArea"/>, <see cref="SizeFunction"/>,
        /// per-region or per-triangle area bound), <see cref="MaxAngle"/> (&lt; 180), or snap grid (<see cref="SnapTolerance"/>,
        /// <see cref="OutputDecimalPlaces"/>) is active; ignored otherwise. When active, poor-angle triangles split smallest-area
        /// first using a scale-invariant normalized exponent key, and <c>PetalCandidates</c> adds 5 arc points per side plus
        /// Voronoi-edge/petal-circle intersections while strictly preserving the <c>BestCandidate</c> insertion-radius floor
        /// (docs/internal/design/MESHING2D_GRADING.md, section 7). Trade-off: cuts triangle counts on most graded inputs (−21 % on the
        /// <c>angles</c> suite, −4.5 to −11.7 % across 83 corpus inputs), while a few inputs grow slightly (e.g., <c>f-37</c>
        /// 100 001 → 100 005) and corpus median runtime increases 4–16 % outside <c>angles</c>. Deterministic and <c>2^k</c>
        /// scale-invariant.
        /// </summary>
        public bool GradedMinAreaFirst;

        /// <exception cref="ArgumentException">An option or the input is invalid (an angle outside [0, 60), a non-positive area, an invalid WedgeTolerance, or conflicting SnapTolerance / OutputDecimalPlaces).</exception>
        /// <exception cref="ArgumentOutOfRangeException"><see cref="OutputDecimalPlaces"/> is outside <c>[0, 15]</c>, or <see cref="SmoothingPasses"/>, <see cref="CoarseningRounds"/> or <see cref="CoarseningMaxThreads"/> is negative.</exception>
        public ConstrainedTriangulation2Result Compute(ConstrainedMesh2Input input, CancellationToken cancellationToken = default(CancellationToken))
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            ValidateOptions(out double snapTolerance, out int decimalPlaces);
            if (input.Regions != null)
                foreach (var r in input.Regions)
                    if (r != null && r.MaxArea != null && !(r.MaxArea.Value > 0)) throw new ArgumentException("a region's MaxArea must be positive");

            // Thin-wedge collapse (spec O13) preprocesses the input; Refine of an existing mesh has no such step
            int origInputCount = input.Points?.Count ?? 0;
            int mergedV = 0, reroutedE = 0;
            if (WedgeTolerance > 0) {
                new ConstrainedDelaunayMesh2.Builder(input, true, cancellationToken).Validate();
                if (!ConstrainedDelaunayMesh2.HullHasNoArea(input))
                    input = WedgeCollapse2.Apply(input, WedgeTolerance, cancellationToken, out mergedV, out reroutedE);
                cancellationToken.ThrowIfCancellationRequested();
            }

            var result = ComputeCore(input, null, snapTolerance, decimalPlaces, cancellationToken);
            if (mergedV == 0 && reroutedE == 0) return result;

            var diagnostics = new List<string> {
                "wedge: tolerance " + WedgeTolerance.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                + ", merged " + mergedV + " vertices, rerouted " + reroutedE + " edges"
            };
            if (result.Diagnostics != null) diagnostics.AddRange(result.Diagnostics);
            return new ConstrainedTriangulation2Result(result.Status, result.FailureKind, result.Mesh?.WithInputCount(origInputCount), diagnostics,
                result.ProblemCoordinate, result.FailureDetail);
        }

        /// <summary>
        /// Refines an existing point-set triangulation further (spec I8, O17), keeping its vertices and convex hull while enforcing
        /// this instance's quality bounds and optional per-triangle maximum areas. Does not modify <paramref name="mesh"/> (spec I9).
        /// </summary>
        /// <param name="mesh">The triangulation to refine.</param>
        /// <param name="triangleMaxAreas">Optional per-triangle maximum area (length equal to <see cref="TriangulationMesh2.TriangleCount"/>;
        /// null entries leave that triangle without a per-triangle limit). Combined with <see cref="MaxArea"/> by taking the stricter bound.</param>
        /// <param name="cancellationToken">Cancellation token.</param>
        /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
        /// <exception cref="ArgumentException">An option is invalid, or <paramref name="triangleMaxAreas"/> has the wrong length or a non-positive/non-finite entry.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><see cref="OutputDecimalPlaces"/> is outside <c>[0, 15]</c>, or <see cref="SmoothingPasses"/>, <see cref="CoarseningRounds"/> or <see cref="CoarseningMaxThreads"/> is negative.</exception>
        public ConstrainedTriangulation2Result Refine(TriangulationMesh2 mesh, IReadOnlyList<double?> triangleMaxAreas = null, CancellationToken cancellationToken = default(CancellationToken))
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            ValidateOptions(out double snapTolerance, out int decimalPlaces);
            var areas = ValidateTriangleAreas(triangleMaxAreas, mesh.TriangleCount);
            cancellationToken.ThrowIfCancellationRequested();
            if (mesh.TriangleCount == 0)
                return RefineEmptyMesh(mesh.Vertices, mesh.Vertices.Count, mesh.InputToVertex, null, snapTolerance, decimalPlaces, cancellationToken);
            var input = new ConstrainedMesh2Input { Points = mesh.Vertices.ToList() };
            var areaMap = areas == null ? null : new TriangleAreaMap(mesh, areas);
            return ComputeCore(input, areaMap, snapTolerance, decimalPlaces, cancellationToken);
        }

        /// <summary>
        /// Refines an existing constrained triangulation further (spec I8, O17), preserving its domain (outer boundaries, holes,
        /// islands; a domain that was the convex hull may be smaller, see below), region labels, subsegment markers, locks, heights, input vertex mapping, and original constraint geometry (spec O12)
        /// while enforcing this instance's quality bounds and optional per-triangle maximum areas. Does not modify <paramref name="mesh"/> (spec I9).
        /// If <paramref name="mesh"/> was made with hull strips peeled, the refined mesh still lacks them: its
        /// <see cref="ConstrainedMesh2.PeeledHullTriangleCount"/> and <see cref="ConstrainedMesh2.PeeledHullArea"/> are those of
        /// <paramref name="mesh"/> plus whatever this run peels itself (a hull-domain run that hits the Steiner limit is retried once
        /// without exterior strips at least 2,000 times longer than high; see the class remarks). The diagnostics say so.
        /// </summary>
        /// <param name="mesh">The constrained triangulation to refine.</param>
        /// <param name="triangleMaxAreas">Optional per-triangle maximum area (length equal to <see cref="ConstrainedMesh2.TriangleCount"/>;
        /// null entries leave that triangle without a per-triangle limit). Combined with <see cref="MaxArea"/> by taking the stricter bound.</param>
        /// <param name="cancellationToken">Cancellation token.</param>
        /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
        /// <exception cref="ArgumentException">An option is invalid, or <paramref name="triangleMaxAreas"/> has the wrong length or a non-positive/non-finite entry.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><see cref="OutputDecimalPlaces"/> is outside <c>[0, 15]</c>, or <see cref="SmoothingPasses"/>, <see cref="CoarseningRounds"/> or <see cref="CoarseningMaxThreads"/> is negative.</exception>
        public ConstrainedTriangulation2Result Refine(ConstrainedMesh2 mesh, IReadOnlyList<double?> triangleMaxAreas = null, CancellationToken cancellationToken = default(CancellationToken))
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            ValidateOptions(out double snapTolerance, out int decimalPlaces);
            var areas = ValidateTriangleAreas(triangleMaxAreas, mesh.TriangleCount);
            cancellationToken.ThrowIfCancellationRequested();
            if (mesh.TriangleCount == 0)
                return RefineEmptyMesh(mesh.Vertices, mesh.InputCount, mesh.InputToVertex, mesh.Heights, snapTolerance, decimalPlaces, cancellationToken);

            bool hasTriangleAreas = areas != null;
            bool willRefine = MinAngle > 0 || HasMaxAngle || MaxArea != null || SizeFunction != null || Conforming || hasTriangleAreas;
            bool useSavedSources = snapTolerance == 0 && mesh.SavedSources != null && mesh.SubsegmentSourceIds != null
                && mesh.SubsegmentSourceIds.Length == mesh.Subsegments.Count;

            var segments = new List<Mesh2Segment>(mesh.Subsegments.Count);
            var segSourceIds = useSavedSources ? new List<int[]>(mesh.Subsegments.Count) : null;
            var edgeSet = new HashSet<long>(PairKeys.Comparer);
            static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

            for (int i = 0; i < mesh.Subsegments.Count; ++i) {
                var s = mesh.Subsegments[i];
                edgeSet.Add(EdgeKey(s.A, s.B));
                if (useSavedSources) {
                    segments.Add(new Mesh2Segment(s.A, s.B, s.Marker, s.Locked));
                    segSourceIds.Add(mesh.SubsegmentSourceIds[i]);
                } else if (s.Markers != null && s.Markers.Length > 0) {
                    for (int m = 0; m < s.Markers.Length; ++m)
                        segments.Add(new Mesh2Segment(s.A, s.B, s.Markers[m], s.Locked));
                } else {
                    segments.Add(new Mesh2Segment(s.A, s.B, s.Marker, s.Locked));
                }
            }

            // Preserve any interior region-label transition edges not already in Subsegments (defensive)
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                var tri = mesh.Triangles[t];
                var nbs = mesh.Neighbours[t];
                int label = mesh.TriangleLabels[t];
                for (int k = 0; k < 3; ++k) {
                    int nb = nbs[k];
                    if (nb > t && mesh.TriangleLabels[nb] != label) {
                        int u = tri[(k + 1) % 3], v = tri[(k + 2) % 3];
                        if (edgeSet.Add(EdgeKey(u, v))) {
                            segments.Add(new Mesh2Segment(u, v));
                            segSourceIds?.Add(null);
                        }
                    }
                }
            }

            // Constrain domain boundary edges not already in Subsegments (e.g. convex hull edges of a point-set mesh) when refining or snapping
            int hullFrom = segments.Count;
            if (willRefine || snapTolerance > 0) {
                for (int t = 0; t < mesh.TriangleCount; ++t) {
                    var tri = mesh.Triangles[t];
                    var nbs = mesh.Neighbours[t];
                    for (int k = 0; k < 3; ++k) {
                        if (nbs[k] >= 0) continue;
                        int u = tri[(k + 1) % 3], v = tri[(k + 2) % 3];
                        if (edgeSet.Add(EdgeKey(u, v))) {
                            segments.Add(new Mesh2Segment(u, v));
                            segSourceIds?.Add(null);
                        }
                    }
                }
            }

            // Synthetic regions so Builder.Build maps tag > 0 back to each distinct nonzero region label
            var distinctLabels = new SortedSet<int>();
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                int l = mesh.TriangleLabels[t];
                if (l != 0) distinctLabels.Add(l);
            }
            var regions = new List<Mesh2Region>(distinctLabels.Count);
            var labelToTag = new Dictionary<int, int>(distinctLabels.Count);
            foreach (int l in distinctLabels) {
                regions.Add(new Mesh2Region { Label = l });
                labelToTag.Add(l, regions.Count);
            }

            // Canonicalize D17 near-duplicate alias slots (i < InputCount with InputToVertex[i] != i) to their representative's
            // coordinates so pass 2 never splits an already-merged alias across a snap pixel boundary or resurrects it as a vertex.
            var points = new List<Vector2d>(mesh.Vertices.Count);
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                if (i < mesh.InputCount) {
                    int rep = mesh.InputToVertex[i];
                    points.Add(rep >= 0 && rep < mesh.Vertices.Count ? mesh.Vertices[rep] : mesh.Vertices[i]);
                } else {
                    points.Add(mesh.Vertices[i]);
                }
            }

            var input = new ConstrainedMesh2Input {
                Points = points,
                Segments = segments,
                Regions = regions,
                Heights = mesh.Heights?.ToList()
            };

            bool hasExtraHull = hullFrom < segments.Count;
            ConstrainedTriangulation2Result RunOnce(bool peelHullSlivers) =>
                ConstrainedDelaunayMesh2.Snapped(input, snapTolerance, cancellationToken, (snapped, snap) => {
                    var builder = new ConstrainedDelaunayMesh2.Builder(snapped, ResolveCrossings, cancellationToken) {
                        OuterRingsCollapsed = snap?.OuterRingsCollapsed ?? false,
                        SnapRounded = snap != null
                    };
                    if (snap == null) {
                        if (useSavedSources) {
                            builder.PreloadedSources = mesh.SavedSources;
                            builder.SegmentSourceIds = segSourceIds;
                        }
                        if (mesh.ExistedBeforeRefinement != null) builder.PreloadedBeforeRefinement = mesh.ExistedBeforeRefinement;
                        if (hasExtraHull) builder.ExtraHullFrom = hullFrom;
                    } else if (hasExtraHull) {
                        if (willRefine) {
                            builder.HullSegmentsFrom = snap.SegmentChainStart[hullFrom];
                            builder.HullSegmentsTo = snap.SegmentChainStart[input.Segments.Count];
                        } else {
                            builder.ExtraHullFrom = snap.SegmentChainStart[hullFrom];
                        }
                    }
                    int classifyHint = -1;
                    builder.ClassifyTriangle = (pa, pb, pc) => {
                        if (!mesh.TryLocateCentroidMinArea(pa, pb, pc, null, ref classifyHint, out _, out int origT)) return -1;
                        int label = mesh.TriangleLabels[origT];
                        return label == 0 ? 0 : labelToTag[label];
                    };
                    var areaMap = areas == null ? null : new TriangleAreaMap(mesh, areas);
                    var refiner = new Refiner(this, builder, snap, areaMap, peelHullSlivers);
                    builder.refine = refiner.Run;
                    builder.IsBad = refiner.BelowAngle;
                    builder.IsInputAngleExempted = refiner.InputAngleExempted;
                    return builder.Run();
                }, decimalPlaces);

            var result = RunOnce(peelHullSlivers: false);
            if (result.Status == Triangulation2Status.PointLimit && snapTolerance == 0
                && CanPeelRefineMesh(hasExtraHull, hullFrom, segSourceIds, useSavedSources ? mesh.SavedSources : null)) {
                var peeled = RunOnce(peelHullSlivers: true);
                if (peeled.Status == Triangulation2Status.Success && peeled.Mesh != null && peeled.Mesh.PeeledHullTriangleCount > 0)
                    result = peeled;
            }

            if (result.Mesh == null) return result;
            var composedMap = new int[mesh.InputCount];
            for (int i = 0; i < mesh.InputCount; ++i) {
                int m = mesh.InputToVertex[i];
                composedMap[i] = m >= 0 && m < result.Mesh.InputToVertex.Count ? result.Mesh.InputToVertex[m] : -1;
            }
            var mappedMesh = result.Mesh.WithInputMapping(mesh.InputCount, composedMap, keepMetadata: snapTolerance == 0);
            // A mesh that was peeled before still lacks those strips: carry its report over and add what this run peeled
            // (the input mesh object is never modified, so a second call on the same object gives the same result).
            var diagnostics = result.Diagnostics;
            if (mesh.PeeledHullTriangleCount > 0) {
                mappedMesh.PeeledHullTriangleCount += mesh.PeeledHullTriangleCount;
                mappedMesh.PeeledHullArea += mesh.PeeledHullArea;
                var extra = "hull slivers missing from the input mesh: " + mesh.PeeledHullTriangleCount.ToString(System.Globalization.CultureInfo.InvariantCulture)
                    + " exterior triangle(s) (area " + mesh.PeeledHullArea.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                    + ") were peeled before it was made; the refined mesh does not fill the convex hull either (counts and area include them)";
                diagnostics = (diagnostics ?? new string[0]).Concat(new[] { extra }).ToList();
            }
            return new ConstrainedTriangulation2Result(result.Status, result.FailureKind, mappedMesh, diagnostics, result.ProblemCoordinate, result.FailureDetail);
        }

        static bool CanPeelRefineMesh(bool hasExtraHull, int hullFrom, List<int[]> segSourceIds, ConstrainedDelaunayMesh2.Source[] savedSources)
        {
            if (hullFrom == 0) return false;
            if (savedSources == null || segSourceIds == null) return hasExtraHull;
            bool hasHullOnly = hasExtraHull;
            bool hasReal = false;
            for (int i = 0; i < hullFrom; ++i) {
                var ids = segSourceIds[i];
                if (ids == null || ids.Length == 0) { hasReal = true; continue; }
                bool allHull = true;
                for (int j = 0; j < ids.Length; ++j)
                    if (!savedSources[ids[j]].Hull) { allHull = false; break; }
                if (allHull) hasHullOnly = true;
                else hasReal = true;
            }
            return hasHullOnly && hasReal;
        }

        ConstrainedTriangulation2Result RefineEmptyMesh(IReadOnlyList<Vector2d> vertices, int inputCount, IReadOnlyList<int> inputToVertex, IReadOnlyList<double> heights, double snapTolerance, int decimalPlaces, CancellationToken cancellationToken)
        {
            var points = new List<Vector2d>(vertices.Count);
            for (int i = 0; i < vertices.Count; ++i) {
                var p = snapTolerance > 0 && i < inputCount && inputToVertex[i] >= 0 && inputToVertex[i] < vertices.Count ? vertices[inputToVertex[i]] : vertices[i];
                points.Add(new Vector2d(p.x == 0 ? 0.0 : p.x, p.y == 0 ? 0.0 : p.y));
            }
            if (snapTolerance > 0) {
                var emptyInput = new ConstrainedMesh2Input {
                    Points = points,
                    Heights = heights?.ToList()
                };
                var snappedRes = ConstrainedDelaunayMesh2.Snapped(emptyInput, snapTolerance, cancellationToken, (snapped, snap) => {
                    var sv = new Vector2d[snapped.Points.Count];
                    for (int i = 0; i < sv.Length; ++i) {
                        var p = snapped.Points[i];
                        sv[i] = new Vector2d(p.x == 0 ? 0.0 : p.x, p.y == 0 ? 0.0 : p.y);
                    }
                    var smap = new int[sv.Length];
                    var first = new Dictionary<Vector2d, int>();
                    for (int i = 0; i < sv.Length; ++i) {
                        if (!first.TryGetValue(sv[i], out int f)) first.Add(sv[i], f = i);
                        smap[i] = f;
                    }
                    var smesh = new ConstrainedMesh2(sv, sv.Length, smap, new Index3i[0], new Index3i[0], new int[0], new Mesh2Subsegment[0],
                        snapped.Heights == null ? null : snapped.Heights.ToArray(), new int[0], new int[0], new int[0], new Vector2d[0], 0);
                    return new ConstrainedTriangulation2Result(Triangulation2Status.Empty, Triangulation2FailureKind.None, smesh, new string[0]);
                }, decimalPlaces);
                if (snappedRes.Mesh == null) return snappedRes;
                var composed = new int[inputCount];
                for (int i = 0; i < inputCount; ++i) {
                    int m = inputToVertex[i];
                    composed[i] = m >= 0 && m < snappedRes.Mesh.InputToVertex.Count ? snappedRes.Mesh.InputToVertex[m] : -1;
                }
                return new ConstrainedTriangulation2Result(snappedRes.Status, snappedRes.FailureKind,
                    snappedRes.Mesh.WithInputMapping(inputCount, composed, keepMetadata: false),
                    snappedRes.Diagnostics, snappedRes.ProblemCoordinate, snappedRes.FailureDetail);
            }
            var map = new int[inputToVertex.Count];
            for (int i = 0; i < map.Length; ++i) map[i] = inputToVertex[i];
            var empty = new ConstrainedMesh2(points.ToArray(), inputCount, map, new Index3i[0], new Index3i[0], new int[0], new Mesh2Subsegment[0],
                heights == null ? null : heights.ToArray(), new int[0], new int[0], new int[0], new Vector2d[0], 0);
            return new ConstrainedTriangulation2Result(Triangulation2Status.Empty, Triangulation2FailureKind.None, empty, new string[0]);
        }

        void ValidateOptions(out double snapTolerance, out int decimalPlaces)
        {
            if (double.IsNaN(MinAngle) || MinAngle < 0 || MinAngle >= 60) throw new ArgumentException("MinAngle must be at least 0 and below 60 degrees (decision D12)");
            if (MaxAngle != null && (double.IsNaN(MaxAngle.Value) || MaxAngle.Value <= 60 || MaxAngle.Value > 180)) throw new ArgumentException("MaxAngle must be above 60 and at most 180 degrees, or null (spec Q3)");
            if (MaxArea != null && !(MaxArea.Value > 0) || MaxArea != null && double.IsInfinity(MaxArea.Value)) throw new ArgumentException("MaxArea must be positive and finite");
            if (SteinerLimit != null && SteinerLimit.Value < 0) throw new ArgumentException("SteinerLimit must not be negative");
            if (WedgeTolerance != 0 && (double.IsNaN(WedgeTolerance) || !(WedgeTolerance > 0) || double.IsInfinity(WedgeTolerance)))
                throw new ArgumentException("WedgeTolerance must be zero or positive and finite (spec O13)");
            ConstrainedDelaunayMesh2.ResolveSnapGrid(SnapTolerance, OutputDecimalPlaces, out snapTolerance, out decimalPlaces);
            if (snapTolerance != 0 && (!(snapTolerance > 0) || double.IsInfinity(snapTolerance))) throw new ArgumentException("SnapTolerance must be zero or positive and finite (spec O11)");
            if (SmoothingPasses < 0) throw new ArgumentOutOfRangeException(nameof(SmoothingPasses), "SmoothingPasses must not be negative (spec O15)");
            if (CoarseningRounds < 0) throw new ArgumentOutOfRangeException(nameof(CoarseningRounds), "CoarseningRounds must not be negative");
            if (CoarseningMaxThreads < 0) throw new ArgumentOutOfRangeException(nameof(CoarseningMaxThreads), "CoarseningMaxThreads must not be negative");
        }

        static double?[] ValidateTriangleAreas(IReadOnlyList<double?> triangleMaxAreas, int triangleCount)
        {
            if (triangleMaxAreas == null) return null;
            if (triangleMaxAreas.Count != triangleCount)
                throw new ArgumentException("triangleMaxAreas must have one entry per triangle (" + triangleCount + " expected, got " + triangleMaxAreas.Count + ")", nameof(triangleMaxAreas));
            var copy = new double?[triangleCount];
            bool any = false;
            for (int i = 0; i < triangleCount; ++i) {
                var a = triangleMaxAreas[i];
                if (a != null) {
                    if (!(a.Value > 0) || double.IsInfinity(a.Value))
                        throw new ArgumentException("triangleMaxAreas[" + i + "] must be positive and finite", nameof(triangleMaxAreas));
                    copy[i] = a;
                    any = true;
                }
            }
            return any ? copy : null;
        }

        static bool CanPeelHullInput(ConstrainedMesh2Input input)
        {
            if (input.Rings != null) {
                for (int i = 0; i < input.Rings.Count; ++i)
                    if (input.Rings[i] != null && !input.Rings[i].Hole) return false;
            }
            if (input.Segments != null && input.Segments.Count > 0) return true;
            if (input.Rings != null && input.Rings.Count > 0) return true;
            if (input.Regions != null) {
                for (int i = 0; i < input.Regions.Count; ++i)
                    if (input.Regions[i]?.Ring != null && input.Regions[i].Ring.Length > 0) return true;
            }
            return false;
        }

        ConstrainedTriangulation2Result ComputeCore(ConstrainedMesh2Input input, TriangleAreaMap triangleAreas, double snapTolerance, int decimalPlaces, CancellationToken cancellationToken)
        {
            var first = ComputeCoreSingle(input, triangleAreas, snapTolerance, decimalPlaces, peelHullSlivers: false, cancellationToken);
            if (first.Status != Triangulation2Status.PointLimit || snapTolerance > 0 || !CanPeelHullInput(input))
                return first;
            var second = ComputeCoreSingle(input, triangleAreas, snapTolerance, decimalPlaces, peelHullSlivers: true, cancellationToken);
            if (second.Status == Triangulation2Status.Success && second.Mesh != null && second.Mesh.PeeledHullTriangleCount > 0)
                return second;
            return first;
        }

        ConstrainedTriangulation2Result ComputeCoreSingle(ConstrainedMesh2Input input, TriangleAreaMap triangleAreas, double snapTolerance, int decimalPlaces, bool peelHullSlivers, CancellationToken cancellationToken)
        {
            // On the grid, a hull domain's hull edges are snap-rounded with the segments (owner decision 2026-11-02, option C of
            // MESHING2D_HULL_GRID.md): appended as segments, their chains through hot pixels become the hull sources, so refinement
            // splits them in the envelopes of the true hull edges, as it splits segments
            int hullFrom = -1;
            if (snapTolerance > 0 && Refines(input, triangleAreas != null) && !(input.Rings ?? new List<Mesh2Ring>()).Any(r => r != null && !r.Hole)) {
                // (the input checked first, as Snapped does, so that a bad input gets its own message, not one of the hull; review)
                new ConstrainedDelaunayMesh2.Builder(input, true, cancellationToken).Validate();
                var hull = ExactHull(input.Points);
                if (hull.Count >= 3) {
                    var segments = new List<Mesh2Segment>(input.Segments ?? new List<Mesh2Segment>());
                    hullFrom = segments.Count;
                    for (int i = 0; i < hull.Count; ++i) segments.Add(new Mesh2Segment(hull[i], hull[(i + 1) % hull.Count]));
                    input = new ConstrainedMesh2Input { Points = input.Points, Segments = segments, Rings = input.Rings, HoleSeeds = input.HoleSeeds,
                        Regions = input.Regions, Heights = input.Heights };
                }
            }
            return ConstrainedDelaunayMesh2.Snapped(input, snapTolerance, cancellationToken, (snapped, snap) => {
                var builder = new ConstrainedDelaunayMesh2.Builder(snapped, ResolveCrossings, cancellationToken) { OuterRingsCollapsed = snap?.OuterRingsCollapsed ?? false, SnapRounded = snap != null };
                if (hullFrom >= 0) { builder.HullSegmentsFrom = snap.SegmentChainStart[hullFrom]; builder.HullSegmentsTo = snap.SegmentChainStart[input.Segments.Count]; }
                var refiner = new Refiner(this, builder, snap, triangleAreas, peelHullSlivers);
                builder.refine = refiner.Run;
                builder.IsBad = refiner.BelowAngle;
                builder.IsInputAngleExempted = refiner.InputAngleExempted;
                return builder.Run();
            }, decimalPlaces);
        }

        /// <summary> Per-triangle area lookup on an existing mesh, using hinted exact point location at the exact rational centroid. </summary>
        internal sealed class TriangleAreaMap
        {
            readonly TriangulationMesh2 triMesh;
            readonly ConstrainedMesh2 conMesh;
            readonly double?[] areas;
            int hint = -1;

            internal TriangleAreaMap(TriangulationMesh2 mesh, double?[] areas) { triMesh = mesh; this.areas = areas; }
            internal TriangleAreaMap(ConstrainedMesh2 mesh, double?[] areas) { conMesh = mesh; this.areas = areas; }

            internal double? At(Vector2d a, Vector2d b, Vector2d c)
            {
                if (triMesh != null) return triMesh.TryLocateCentroidMinArea(a, b, c, areas, ref hint, out var area) ? area : null;
                return conMesh.TryLocateCentroidMinArea(a, b, c, areas, ref hint, out var cArea, out _) ? cArea : null;
            }
        }

        /// <summary> refinement runs: an angle, an area, a size, a region area, per-triangle areas, or conforming (as Refiner.Run decides) </summary>
        bool Refines(ConstrainedMesh2Input input, bool hasTriangleAreas = false)
        {
            if (MinAngle > 0 || HasMaxAngle || MaxArea != null || SizeFunction != null || Conforming || hasTriangleAreas) return true;
            foreach (var r in input.Regions ?? new List<Mesh2Region>()) if (r != null && r.MaxArea != null) return true;
            return false;
        }

        /// <summary> the corners of the convex hull of the points, counter-clockwise, collinear points left out (exact) </summary>
        static List<int> ExactHull(IList<Vector2d> points)
        {
            var order = Enumerable.Range(0, points.Count).Where(i => !double.IsNaN(points[i].x) && !double.IsNaN(points[i].y))
                .OrderBy(i => points[i].x).ThenBy(i => points[i].y).ToList();
            var unique = new List<int>();
            foreach (int i in order) if (unique.Count == 0 || points[unique[unique.Count - 1]] != points[i]) unique.Add(i);
            if (unique.Count < 3) return unique;
            var hull = new List<int>();
            for (int pass = 0; pass < 2; ++pass) {
                int start = hull.Count;
                for (int j = 0; j < unique.Count; ++j) {
                    int i = pass == 0 ? unique[j] : unique[unique.Count - 1 - j];
                    while (hull.Count >= start + 2 && ExactPredicates.Orient2d(points[hull[hull.Count - 2]], points[hull[hull.Count - 1]], points[i]) <= 0)
                        hull.RemoveAt(hull.Count - 1);
                    hull.Add(i);
                }
                hull.RemoveAt(hull.Count - 1);
            }
            return hull;
        }

        internal sealed partial class Refiner
        {
            readonly QualityMesh2 options;
            readonly ConstrainedDelaunayMesh2.Builder b;
            DelaunayKernel2 k;
            readonly double sin2Min;
            /// <summary> tan(theta) of the angle bound theta (0 without an angle bound): minimum area over a locked edge of length L is (L^2 / 4) * tan(theta) </summary>
            readonly double tanMin;
            /// <summary> encroachment by the diametral lens instead of the circle (Shewchuk 2002, section 6.4) </summary>
            readonly bool lenses;
            /// <summary>
            /// Upper cap on <see cref="halfCot"/> when <see cref="bestCandidate"/> is active under diametral lenses off the snap grid
            /// (<c>!Conforming</c>, <c>MinAngle</c> at most 25.65° / <c>sin^2 &lt;= 3/16</c>, <see cref="lenses"/> active, <c>grid == null</c>):
            /// <c>cot(45° / 2) = 1 + sqrt(2)</c> places the default off-centre at most <c>(1 + sqrt(2)) / 2 ~= 1.2071</c> shortest-edge
            /// lengths along the bisector (apex angle >= 45°, insertion radius >= <c>1 / (2 sin 22.5°) l ~= 1.3066 l</c>). Under diametral
            /// lenses (120°, Shewchuk 2002 section 6.4) the expansion margin requires <c>&gt; 2 / sqrt(3) l ~= 1.1547 l</c>, so the cap keeps
            /// a positive margin (<c>1.3066 * sqrt(3) / 2 ~= 1.1315 &gt; 1</c>), while unlocking the full MinAngle petal in
            /// <see cref="BestCandidate"/> and pulling the <see cref="PetalCandidates"/> arc samples closer to the upper cap.
            /// Everywhere else (<c>Conforming</c>, <c>MinAngle &gt; 25.65°</c>, diametral circles, or <c>grid != null</c>) <see cref="halfCot"/>
            /// stays uncapped because diametral circles require <c>&gt;= sqrt(2) l ~= 1.4142 l</c> (<c>1.3066 / sqrt(2) ~= 0.924 &lt; 1</c>)
            /// and snap-grid runs preserve near-corridor refinement (F-65).
            /// </summary>
            internal static readonly double DefaultOffCentreHalfCotCap = 1.0 + Math.Sqrt(2.0);
            /// <summary> effective cot(theta / 2) for <see cref="OffCentre(int, out Vector2d)"/> and the <see cref="PetalCandidates"/> arc spacing: min(HalfCot(sin2Min), cap) when <see cref="bestCandidate"/> is active under constrained diametral lenses off the snap grid </summary>
            readonly double halfCot;
            /// <summary> bad triangles are split at off-centres (Ungor 2004) instead of circumcentres </summary>
            readonly bool offCentres;

            /// <summary>
            /// benchmarks only (per thread): when set, refinement adds what it inserts and refuses here, by cause: 0 subsegments split as
            /// encroached, 1 subsegments split because a triangle's point lies behind them, 2 because the point encroaches them, 3
            /// circumcentres, 4 off-centres, 5 grid-blocked triangles, 6 subsegments with no split point on the grid (5 and 6 of the last sweep
            /// only, the others summed over all), 7 points chosen among candidates other than the default (<see cref="BestCandidate"/>; an array
            /// of 7 leaves them uncounted)
            /// </summary>
            [ThreadStatic] internal static long[] CountsForBenchmarks;
            /// <summary> benchmarks only (all threads): called with true before and false after the coarsening rounds (the GC measurement of the corpus command) </summary>
            internal static Action<bool> CoarseningBoundaryForBenchmarks;
            int splitCause;

            /// <summary> benchmarks only: off-centres on or off (null: the default, on) </summary>
            [ThreadStatic] internal static bool? OffCentresForBenchmarks;
            /// <summary> tests and benchmarks only: override the half-cotangent cap (null: <see cref="DefaultOffCentreHalfCotCap"/>; double.PositiveInfinity: uncapped Ungor off-centre and petal spacing) </summary>
            [ThreadStatic] internal static double? OffCentreCapForBenchmarks;
            /// <summary> tests only: the rule that keeps chains from coinciding (<see cref="ValidGridSplit"/>) on or off (null: the
            /// default, on); off gives the refinement of before the fix, whose outputs the oracle's tests of rule (ii') need </summary>
            [ThreadStatic] internal static bool? KeepChainsApartForTests;
            readonly bool keepChainsApart;
            /// <summary> tests and benchmarks only (per thread): the rule that keeps a split from routing a chain through another chain's vertex of
            /// refinement (a pinch) on or off (null: the default, on) </summary>
            [ThreadStatic] internal static bool? KeepPinchFreeForTests;
            readonly bool keepPinchFree;
            /// <summary> tests only (per thread): a bad triangle is queued again instead of split, a livelock that does work without progress,
            /// which the defect cap of the refinement loop must stop </summary>
            [ThreadStatic] internal static bool StallForTests;
            readonly Queue<long> segments = new Queue<long>();
            readonly TriangleQueue triangles;
            /// <summary> benchmarks and tests only (per thread): bad triangles split worst first (smallest area in pure angle grading off the snap grid, smallest angle otherwise) or in the order queued (null: the default, on with an angle bound) </summary>
            [ThreadStatic] internal static bool? WorstFirstForBenchmarks;
            /// <summary> benchmarks and tests only (per thread): override smallest-area-first ordering of angle-bad triangles (null: default, active when bestCandidate &amp;&amp; !hasSizeBound &amp;&amp; !hasMax &amp;&amp; grid == null; false: smallest-angle MinSin2 ordering) </summary>
            [ThreadStatic] internal static bool? SmallAreaFirstForBenchmarks;
            /// <summary> benchmarks and tests only (per thread): override expanded petal candidates (5 arc points per side + Voronoi-edge/petal-circle intersections; null: default, active when bestCandidate &amp;&amp; !hasSizeBound &amp;&amp; !hasMax &amp;&amp; grid == null) </summary>
            [ThreadStatic] internal static bool? ExpandedPetalForBenchmarks;
            /// <summary> benchmarks and tests only (per thread): the split point of a triangle bad by its angle chosen among candidates on the
            /// bisector of its shortest edge (<see cref="BestCandidate"/>) or always the off-centre or circumcentre (null: the default, chosen) </summary>
            [ThreadStatic] internal static bool? BestCandidateForBenchmarks;
            readonly bool bestCandidate;
            /// <summary> benchmarks and tests only (per thread): the choice's candidates in the petal of the shortest edge
            /// (<see cref="PetalCandidates"/>) or step 1's on its bisector (null: the default, the petal) </summary>
            [ThreadStatic] internal static bool? PetalForBenchmarks;
            readonly bool petal;
            /// <summary> tests only (per thread): called for every choice of <see cref="BestCandidate"/> where the default point counts, with
            /// its insertion radius, the winner's (both squared, scaled), whether the winner is not the default point (only then it is
            /// used), and the winner </summary>
            [ThreadStatic] internal static Action<double, double, bool, Vector2d> PickedForTests;
            /// <summary> tests only (per thread): every angle test the choice reuses is checked against a fresh one (throws) </summary>
            [ThreadStatic] internal static bool CheckScoresForTests;
            /// <summary> tests only (per thread): the bound in <see cref="Score"/> off (every candidate's fan evaluated), to show that it
            /// leaves the choice unchanged </summary>
            [ThreadStatic] internal static bool ScoreBoundOffForTests;

            /// <summary>
            /// The queue of triangles to look at. When an angle bound is active, triangles below the bound are ordered in a binary heap
            /// (others follow in FIFO order): by smallest <see cref="MinSin2"/> first by default, or by smallest triangle area first
            /// when opt-in <see cref="QualityMesh2.GradedMinAreaFirst"/> is enabled for pure angle-bound grading off the snap grid
            /// (<see cref="smallAreaFirst"/>), using the scale-invariant normalized representation <c>(2 * ex + ea, ScaleB(a, -ea))</c>
            /// so scaling by <c>2^k</c> (including <c>2^-500</c> and <c>2^200</c>) preserves the heap order bit for bit without
            /// overflow or underflow. Ties break by queue sequence, so the order is deterministic. Processing smaller poor-angle
            /// triangles first expands outward from fine input features before coarser outer triangles are split, reducing Steiner
            /// points without altering any insertion-radius termination bound (MESHING2D_GRADING.md section 7). An entry may be stale;
            /// the main loop judges the triangle as it is when dequeued.
            /// </summary>
            internal sealed class TriangleQueue
            {
                readonly Refiner r;
                readonly bool worstFirst;
                readonly Queue<int> fifo = new Queue<int>();
                readonly List<(int exp, double key, long seq, int t)> heap = new List<(int exp, double key, long seq, int t)>();
                long seq;

                internal TriangleQueue(Refiner r, bool worstFirst) { this.r = r; this.worstFirst = worstFirst; }

                internal int Count => heap.Count + fifo.Count;

                static bool Less((int exp, double key, long seq, int t) a, (int exp, double key, long seq, int t) b)
                    => a.exp != b.exp ? a.exp < b.exp : a.key != b.key ? a.key < b.key : a.seq < b.seq;

                internal void Enqueue(int t)
                {
                    if (!worstFirst) { fifo.Enqueue(t); return; }
                    // (a slot that is no real triangle now goes to the FIFO; the main loop drops it)
                    if (t >= r.k.TriangleSlots || r.k.IsGhost(t)) { fifo.Enqueue(t); return; }
                    double s2 = r.MinSin2AndLocalArea(t, out int ex, out double localArea2);
                    // (a needle whose squared edges underflow even in the scaled frame gives 0/0: the worst, and a NaN would break the order)
                    if (double.IsNaN(s2)) s2 = 0;
                    // only triangles below the angle bound are ordered; the others (bad by size, or not bad: most of those queued) wait in
                    // the FIFO behind them, in the order queued as before (a heap of every triangle queued cost a quarter of the time)
                    if (s2 >= r.sin2Min) { fifo.Enqueue(t); return; }
                    int keyExp; double keyVal;
                    if (r.smallAreaFirst) {
                        double a = Math.Abs(localArea2);
                        if (a > 0) {
                            int ea = Exponent(a);
                            keyExp = 2 * ex + ea;
                            keyVal = ExactPoint3.ScaleB(a, -ea);
                        } else {
                            keyExp = int.MinValue;
                            keyVal = 0;
                        }
                    } else {
                        keyExp = 0;
                        keyVal = s2;
                    }
                    var item = (keyExp, keyVal, seq++, t);
                    heap.Add(item);
                    int i = heap.Count - 1;
                    while (i > 0) {
                        int parent = (i - 1) / 2;
                        if (!Less(item, heap[parent])) break;
                        heap[i] = heap[parent]; i = parent;
                    }
                    heap[i] = item;
                }

                internal int Dequeue()
                {
                    if (!worstFirst || heap.Count == 0) return fifo.Dequeue();
                    var top = heap[0];
                    var last = heap[heap.Count - 1];
                    heap.RemoveAt(heap.Count - 1);
                    int n = heap.Count, i = 0;
                    if (n > 0) {
                        while (true) {
                            int c = 2 * i + 1;
                            if (c >= n) break;
                            if (c + 1 < n && Less(heap[c + 1], heap[c])) ++c;
                            if (!Less(heap[c], last)) break;
                            heap[i] = heap[c]; i = c;
                        }
                        heap[i] = last;
                    }
                    return top.t;
                }
            }
            readonly HashSet<long> unsplittable = new HashSet<long>(PairKeys.Comparer);
            readonly HashSet<long> exempt = new HashSet<long>(EdgeKeyComparer.Instance);
            long limit, inserted, splits;
            /// <summary> in <see cref="WorkRemains"/>: splits run up to their insertion, which is not made </summary>
            bool probing;
            /// <summary> vertices below this id existed before refinement: input points and crossings, the apexes of input angles </summary>
            int firstSteiner;

            /// <summary> with a snap tolerance: the snapped input's grid, on which every vertex refinement adds must lie
            /// (MESHING2D_SNAP.md section 3g); null otherwise </summary>
            readonly SnapRounding2 snap;
            readonly SnapGrid grid;
            readonly TriangleAreaMap triangleAreas;
            /// <summary> triangles whose rounded circumcentre was refused (its pixel holds a vertex or is crossed by a constraint) </summary>
            internal long GridBlocked;
            /// <summary> subsegments with no valid split point on the grid </summary>
            internal long GridUnsplittable;
            /// <summary> retry pass after PointLimit on a hull domain: peel exterior hull slivers with length/height >= HullSliverRatio </summary>
            readonly bool peelHullSlivers;

            internal Refiner(QualityMesh2 options, ConstrainedDelaunayMesh2.Builder builder, SnapRounding2 snap = null, TriangleAreaMap triangleAreas = null, bool peelHullSlivers = false)
            {
                this.options = options; b = builder; this.snap = snap; grid = snap?.Grid; this.triangleAreas = triangleAreas; this.peelHullSlivers = peelHullSlivers;
                double s = Math.Sin(options.MinAngle * Math.PI / 180);
                sin2Min = s * s;
                hasMax = options.MaxAngle.HasValue && options.MaxAngle.Value < 180;
                if (hasMax) {
                    maxRefine = MaxAngleBound.ForRefine(options.MaxAngle.Value); maxReport = MaxAngleBound.ForReport(options.MaxAngle.Value);
                    areaFloor4 = 4 * JointAreaFloor(options.MinAngle, options.MaxAngle.Value);
                }
                tanMin = sin2Min > 0 ? Math.Sqrt(sin2Min / (1 - sin2Min)) : 0;
                double rawHalfCot = HalfCot(sin2Min);
                offCentres = OffCentresForBenchmarks ?? true;
                keepChainsApart = KeepChainsApartForTests ?? true;
                keepPinchFree = KeepPinchFreeForTests ?? keepChainsApart;
                deleteInCircle = DeleteInCircleForBenchmarks ?? true;
                // (without an angle bound the order and the split point stay as before: size refinement takes circumcentres)
                triangles = new TriangleQueue(this, WorstFirstForBenchmarks ?? options.MinAngle > 0);
                bestCandidate = BestCandidateForBenchmarks ?? options.MinAngle > 0;
                // lenses only for constrained Delaunay and up to the bound proven for them, arcsin(sqrt 3 / 4) = 25.65 degrees, ie
                // sin^2 <= 3/16 (exact in doubles); above it the diametral circle (owner decision 2026-11-02, rule 3i)
                bool lensProven = !options.Conforming && options.MinAngle > 0 && sin2Min <= 3.0 / 16;
                lenses = LensesForBenchmarks ?? lensProven;
                halfCot = bestCandidate && grid == null && lenses && lensProven
                    ? Math.Min(rawHalfCot, OffCentreCapForBenchmarks ?? DefaultOffCentreHalfCotCap)
                    : rawHalfCot;
                petal = PetalForBenchmarks ?? true;
                checkVertexSources = CheckVertexSourcesForTests;
            }
            readonly bool checkVertexSources;
            bool hasSizeBound, anyLocked, smallAreaFirst, expandedPetal;
            /// <summary> MaxAngle is set (below 180); the bound refinement splits against, and the nominal one BadTriangles reports (MaxAngleBound) </summary>
            readonly bool hasMax;
            readonly MaxAngleBound maxRefine, maxReport;
            /// <summary> 4 A_min / L^2: the joint area floor of a triangle on a locked edge of length L under both angle bounds, 0 for none (with MaxAngle only) </summary>
            readonly double areaFloor4;

            /// <summary>
            /// A_min / L^2 for a triangle on a locked edge of length L with all angles in [theta_min, theta_max] (docs/internal/design/Q3_MAX_ANGLE.md,
            /// section 3): the base angles are at least alpha = max(theta_min, 180 - 2 theta_max) and the area grows with both of them, so the
            /// least area is that of the isosceles triangle with base angles theta_min when theta_max >= 180 - 2 theta_min, otherwise that of
            /// the triangle with base angles alpha and 180 - theta_max - alpha. 0 when alpha is 0 (no floor)
            /// </summary>
            internal static double JointAreaFloor(double minDeg, double maxDeg)
            {
                double tmin = minDeg * Math.PI / 180, tmax = maxDeg * Math.PI / 180;
                double eff = Math.Max(tmin, Math.PI - 2 * tmax);
                if (!(eff > 0)) return 0;
                if (tmax >= Math.PI - 2 * tmin) return 0.25 * CoreMath.Tan(tmin);
                return 0.5 * CoreMath.Sin(eff) * CoreMath.Sin(tmax + eff) / CoreMath.Sin(tmax);
            }

            internal ConstrainedTriangulation2Result Run(ConstrainedDelaunayMesh2.Builder builder)
            {
                CoarseningRoundsRunForTests = 0;
                k = b.k;
                anyLocked = false;
                for (int si = 0; si < b.sources.Count; ++si) if (b.sources[si].Locked) { anyLocked = true; break; }
                hasSizeBound = options.MaxArea != null || options.SizeFunction != null || triangleAreas != null || HasRegionArea();
                bool gradedNoSize = options.GradedMinAreaFirst && bestCandidate && !hasSizeBound && !hasMax && grid == null;
                smallAreaFirst = SmallAreaFirstForBenchmarks ?? gradedNoSize;
                expandedPetal = ExpandedPetalForBenchmarks ?? gradedNoSize;
                int segmentCount = (b.input.Segments?.Count ?? 0);
                foreach (var r in b.input.Rings ?? new List<Mesh2Ring>()) segmentCount += r.Vertices.Length;
                limit = options.SteinerLimit ?? 10L * (b.n + segmentCount) + 100000;
                // (hull chains appended for refinement on the grid: refinement runs, also where the snapped input lost the region area
                // that asked for it, so that the hull is constrained and flooded as on every grid path; review)
                bool any = options.MinAngle > 0 || hasMax || hasSizeBound || options.Conforming || b.HullFromSegments;
                if (!any) return null;
                // (what is in the domain before refinement: an input point or segment that refinement leaves in no triangle is reported)
                var domainBefore = grid == null ? DomainVertices() : null;
                var hullFailure = ConstrainHull();
                if (hullFailure != null) return hullFailure;
                // On a peel retry, if nothing qualified to peel there is no point re-running refinement: return immediately so the caller returns the first result.
                if (peelHullSlivers && b.PeeledHullTriangleCount == 0)
                    return new ConstrainedTriangulation2Result(Triangulation2Status.PointLimit, Triangulation2FailureKind.None, null, null);
                // (Q17: what snapping already collapsed, to tell it apart from what refinement pinches; taken before the carve, which
                // lifts such pieces when the outside lies on both sides of them)
                var collapsedBySnapping = grid != null ? SegmentsWithoutArea() : null;
                CarveOutside();
                firstSteiner = k.VertexCount;
                b.RefinementStart = firstSteiner;
                k.Dirty = new List<int>();
                QueueAll();
                // steps: dequeues, for the cancellation check; work: the dequeues that split or try to (the defect cap counts these)
                long steps = 0, work = 0;
                int sweepStart = k.VertexCount;
                while (true) {
                    if (segments.Count == 0 && triangles.Count == 0) {
                        // the second phase: relocation, then every triangle again, now also judged by the maximum angle
                        if (hasMax && !maxPhase) {
                            maxPhase = true;
                            // (the relocation judges again the triangles it changes that the first phase gave up: their exemptions
                            // are dropped there; the others stay, so a bound no triangle reaches changes nothing)
                            RelocateForMaxAngle();
                            // on the grid the switch takes the place of the re-sweep below: after a sweep that inserted vertices the
                            // refusals are dropped and the counts start again, as there
                            if (grid != null && k.VertexCount != sweepStart) {
                                unsplittable.Clear(); exempt.Clear();
                                GridBlocked = 0; GridUnsplittable = 0;
                            }
                            sweepStart = k.VertexCount;
                            QueueAll();
                            continue;
                        }
                        // On the grid a refusal is not final: a split point or circumcentre refused because a constraint crossed its pixel
                        // becomes valid when that constraint is split and its pieces bend away (found by the grid fuzz test). When the
                        // queues drain after a sweep that inserted vertices, the refusals are dropped and everything is looked at again;
                        // a sweep without insertions ends refinement, so the counts reported are those of the final sweep. Each further
                        // sweep needs an insertion in the one before, and insertions are bounded by the grid and the Steiner limit.
                        if (grid == null || k.VertexCount == sweepStart || (unsplittable.Count == 0 && exempt.Count == 0)) break;
                        sweepStart = k.VertexCount;
                        unsplittable.Clear(); exempt.Clear();
                        GridBlocked = 0; GridUnsplittable = 0;
                        QueueAll();
                    }
                    if ((++steps & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                    // every vertex made since the input counts, crossings included (O7: the limit counts every Steiner point of the run)
                    // (at the limit an insertion is refused and reports the limit; the queues then drain without inserting, so the flag
                    // is set only when a bound was left unmet, not on a mesh that needs nothing; review of M3)
                    inserted = k.VertexCount - (k.N + 1);
                    // every split attempt inserts or retires its entry; a cap far above that only stops a defect, which is reported as
                    // one, not as the Steiner limit (review of M3). It counts work, not dequeues: a stale entry is retired at once, and
                    // stale entries are only made by work (Collect queues the triangles an insertion rewrote, once per flip that touched
                    // them), so they drain. Counting them hit the cap on a channel 2^-38 wide at a small Steiner limit, where splits across
                    // the channel flip the same triangles many times: a burst of 600k dequeues for 34k entries of distinct triangles (#638)
                    if (work > 64 * (limit + k.TriangleSlots) + 100000)
                        return b.Fail(Triangulation2FailureKind.RefinementLimit, null, "refinement did not settle within " + work + " split attempts (" + steps + " dequeues)");
                    if (segments.Count > 0) {
                        long key = segments.Dequeue();
                        int e = k.FindEdge((int)(key >> 32), (int)(key & 0xffffffff));
                        if (e < 0 || k.Seg[e] < 0 || !Encroached(e)) continue;
                        splitCause = 0;
                        ++work;
                        var failure = SplitSegment(e);
                        if (failure != null) return failure;
                        continue;
                    }
                    int t0 = triangles.Dequeue();
                    // (a deletion frees triangle slots: an entry past the end is stale; one whose slot was refilled is judged as it is now,
                    // and the triangle that moved out of the last slot was queued under its new slot)
                    if (t0 >= k.TriangleSlots || !InDomain(t0) || !Bad(t0)) continue;
                    ++work;
                    if (StallForTests) { triangles.Enqueue(t0); continue; }
                    var fail = SplitTriangle(t0);
                    if (fail != null) return fail;
                }
                CheckTagsNow();
                k.Dirty = null;
                // a hull tip narrower than a pixel may collapse (owner decision 2026-11-02, Q-H4): both hull chains run through one hot
                // pixel next to the corner, and the corner and the vertices of the shared chain are left in no triangle; reported, as
                // snapping reports collapsed segments
                if (b.HullFromSegments) {
                    var inDomain = new HashSet<int>();
                    for (int t = 0; t < k.TriangleSlots; ++t)
                        if (InDomain(t)) for (int j = 0; j < 3; ++j) inDomain.Add(k.V[3 * t + j]);
                    int collapsed = 0;
                    for (int v = 0; v < firstSteiner; ++v) if (v != k.Infinite && !inDomain.Contains(v) && OnHullChain(v)) ++collapsed;
                    if (collapsed > 0) b.diagnostics.Add("snap grid: " + collapsed + " vertices of the hull chains in no triangle (hull tips narrower than a pixel collapsed)");
                }
                // parts narrower than a pixel may collapse (owner decision 2026-11-02, spec Q17): input segments with a piece that has no
                // triangle on either side, those without one already after snapping and those that lost theirs in refinement (a split
                // point of one side's chain landing on the other side's, say) reported apart
                if (collapsedBySnapping != null) {
                    var collapsedAfter = SegmentsWithoutArea();
                    int pinched = collapsedAfter.Count(s => !collapsedBySnapping.Contains(s));
                    if (collapsedBySnapping.Count > 0) b.diagnostics.Add("snap grid: " + collapsedBySnapping.Count + " input segments with pieces on parts that snapping collapsed (no triangle on either side after snapping)");
                    if (pinched > 0) b.diagnostics.Add("snap grid: " + pinched + " input segments with pieces on parts that refinement pinched (a triangle on a side after snapping, none after refinement)");
                }
                if (domainBefore != null) ReportDropped(domainBefore);
                if (CountsForBenchmarks != null) { CountsForBenchmarks[5] += GridBlocked; CountsForBenchmarks[6] += GridUnsplittable; }
                if (grid != null && (GridBlocked > 0 || GridUnsplittable > 0))
                    b.diagnostics.Add("snap grid: " + GridBlocked + " triangles kept because the pixel of their circumcentre (or off-centre and then circumcentre) is taken or crossed by a constraint, "
                        + GridUnsplittable + " subsegments with no split point on the grid");
                // the result is a constrained Delaunay triangulation in any case, also when the limit stopped refinement
                var bad = k.NonDelaunayEdges();
                if (bad.Count > 0) k.RestoreDelaunay(bad);
                if (options.ReduceSteiner && options.SizeFunction == null && triangleAreas == null && !b.SteinerLimitReached) ReduceSteiner();
                if (options.CoarseningRounds > 0 && (options.SizeFunction != null || triangleAreas != null || b.SteinerLimitReached))
                    b.diagnostics.Add("coarsening skipped: CoarseningRounds is ignored " + (b.SteinerLimitReached ? "when the Steiner limit was reached" : "with a size function or per-triangle areas"));
                if (options.CoarseningRounds > 0 && options.SizeFunction == null && triangleAreas == null && !b.SteinerLimitReached) {
                    siftAborted = false;
                    // (bounded: at most CoarseningRounds rounds, each one removal pass (O(V) frontier work) and one smoothing pass)
                    // (stops when a round changes nothing, or after two idle rounds in a row: the smoothing alone keeps drifting by small
                    // steps that free nothing, measured 2026-11-30. A round is idle when it removes fewer than ceil(S / IdleRemovalRatio) of
                    // the S live Steiner vertices, at least one: the rounds stop on small relative progress (#1990: on 200 000 triangles
                    // the old rounds 10 to 30 removed 220 triangles in 18 s; the idle rule brought 100 requested rounds below 10 s).
                    // Integers only: the same rounds at every 2^k scale)
                    if ((options.CoarseningLocalSmoothing || FrontierOnlyForTests) && grid == null) {
                        coarseDirty = new byte[k.VertexCount + 16];
                        for (int v = 0; v < coarseDirty.Length; ++v) coarseDirty[v] = DirtyAll;
                        k.Dirty = new List<int>();
                    }
                    coarsening = true; specThreads = 0;
                    CoarseningBoundaryForBenchmarks?.Invoke(true);
                    try {
                        for (int round = 0, idle = 0; round < options.CoarseningRounds; ++round) {
                            CoarseningRoundsRunForTests = round + 1;
                            int removed = ReduceSteiner();
                            removed += SiftPass();
                            // (a (2,1) move whose made fan is not the checked one stops the coarsening: reported, never silent)
                            if (siftAborted) { b.diagnostics.Add("coarsening stopped: " + siftAbortReason); break; }
                            int moved = OdtSmooth();
                            idle = IdleRound(removed, LiveSteinerCount()) ? idle + 1 : 0;
                            if ((moved == 0 && removed == 0) || idle >= 2) break;
                        }
                    } finally { SpecTearDown(); CoarseningBoundaryForBenchmarks?.Invoke(false); }
                    coarseDirty = null; k.Dirty = null;
                }
                if (options.SmoothingPasses > 0) SmoothSteiner();
                // a refusal at the limit does not yet say that the mesh lacks a point (the triangle may be one that cannot be split)
                if (b.SteinerLimitReached) b.SteinerLimitReached = WorkRemains();
                if (b.SteinerLimitReached)
                    b.diagnostics.Add("steiner limit reached: refinement stopped at " + limit.ToString(System.Globalization.CultureInfo.InvariantCulture) + " Steiner points (mesh is valid constrained Delaunay, but angle/size bounds may remain unmet)");
                return null;
            }

            /// <summary>
            /// The limit refused an insertion: does one remain to be made on the finished mesh? Every bad triangle and encroached
            /// subsegment is tried again as if there were no limit, up to the insertion itself, which is not made: the mesh does not
            /// change. True also where this does not settle (not expected).
            /// </summary>
            bool WorkRemains()
            {
                probing = true;
                inserted = limit;
                b.SteinerLimitReached = false;
                QueueAll();
                long work = 0, cap = 8L * k.TriangleSlots + 1000;
                while (!b.SteinerLimitReached && (segments.Count > 0 || triangles.Count > 0)) {
                    if ((++work & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                    if (work > cap) return true;
                    if (segments.Count > 0) {
                        long key = segments.Dequeue();
                        int e = k.FindEdge((int)(key >> 32), (int)(key & 0xffffffff));
                        if (e >= 0 && k.Seg[e] >= 0 && Encroached(e) && SplitSegment(e) != null) return true;
                        continue;
                    }
                    int t = triangles.Dequeue();
                    if (t < k.TriangleSlots && InDomain(t) && Bad(t) && SplitTriangle(t) != null) return true;
                }
                return b.SteinerLimitReached;
            }

            /// <summary>
            /// the corner of the smallest angle (ties to the first). sin^2 of that angle is the same to a few ulps whichever of two nearly
            /// equal shortest edges is taken, but the corner is not: at a near-180 degree triangle the rounded products l1 l2 can order
            /// the two small angles the wrong way, or tie, and the oracle takes the exactly shortest edge (SpansSmallInputAngle), so the
            /// corner is chosen exactly
            /// </summary>
            int SmallestAngleCorner(int t) => ShortestEdgeCorner(k.Point(k.V[3 * t]), k.Point(k.V[3 * t + 1]), k.Point(k.V[3 * t + 2]));

            /// <summary>
            /// the corner opposite the shortest edge of the triangle abc, ie the corner of its smallest angle, exact (ties: the first). A
            /// floating-point filter, then integers when the two shortest squared lengths are within 2^-40 of each other or out of range
            /// </summary>
            internal static int ShortestEdgeCorner(Vector2d a, Vector2d b, Vector2d c)
            {
                double l0 = (b - c).LengthSquared, l1 = (c - a).LengthSquared, l2 = (a - b).LengthSquared;
                int j = l1 < l0 ? 1 : 0;
                double lj = j == 1 ? l1 : l0;
                if (l2 < lj) { j = 2; lj = l2; }
                // the nearest rival of the minimum (the squared lengths each carry a relative error of a few ulps)
                double rival = j == 0 ? Math.Min(l1, l2) : j == 1 ? Math.Min(l0, l2) : Math.Min(l0, l1);
                bool inRange = l0 > 1e-280 && l1 > 1e-280 && l2 > 1e-280 && l0 < 1e140 && l1 < 1e140 && l2 < 1e140;
                if (inRange && rival - lj > rival * (1.0 / (1L << 40))) return j;
                double[] v = { a.x, a.y, b.x, b.y, c.x, c.y };
                var m = new BigInteger[6];
                var ex = new int[6];
                int emin = int.MaxValue;
                for (int i = 0; i < 6; ++i) { ExactPoint3.Decompose(v[i], out m[i], out ex[i]); if (!m[i].IsZero) emin = Math.Min(emin, ex[i]); }
                if (emin == int.MaxValue) return 0;
                var q = new BigInteger[6];
                for (int i = 0; i < 6; ++i) q[i] = m[i].IsZero ? BigInteger.Zero : m[i] << (ex[i] - emin);
                BigInteger Len2(int p1, int p2) { var dx = q[2 * p1] - q[2 * p2]; var dy = q[2 * p1 + 1] - q[2 * p2 + 1]; return dx * dx + dy * dy; }
                BigInteger e0 = Len2(1, 2), e1 = Len2(2, 0), e2 = Len2(0, 1);
                int best = 0; BigInteger bl = e0;
                if (e1 < bl) { best = 1; bl = e1; }
                if (e2 < bl) best = 2;
                return best;
            }
        }
    }
}
