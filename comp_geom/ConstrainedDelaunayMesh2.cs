// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Constrained Delaunay triangulation of points, segments, rings, holes and regions, with exact predicates; the output
    /// coordinates are doubles and the mesh is valid on them (decision D1).
    /// </summary>
    /// <remarks>
    /// <para>Crossing, touching and overlapping constraints are split at their intersections (noding, spec O10). A crossing is
    /// computed exactly and rounded to the nearest double; the pieces then run through it, at most a few units in the last
    /// place off their input segment. A vertex within the automatic tolerance (2^-41 of the larger of the largest coordinate
    /// and the extent, about 2.6 um at UTM northings; spec O11, Q14) of a segment becomes a vertex of it, so every piece stays
    /// within that tolerance of each of its input segments. Input points within that tolerance of each other become one vertex
    /// (the first of them; <see cref="ConstrainedMesh2.InputToVertex"/> maps the others to it), so no ulp-wide triangle is made
    /// between them. With <see cref="ResolveCrossings"/> off, a crossing gives
    /// <see cref="Triangulation2FailureKind.CrossingConstraints"/>.</para>
    /// <para>The domain: a point belongs to it iff the innermost ring containing it (each ring by the even-odd rule) is an outer
    /// ring, or, without outer rings, iff it is in the convex hull and in no hole (decision D5, owner 2026-11-01). So an island in
    /// a lake is meshed, a lake in it removed again, a hole in a hole stays removed; a hole removes the free segments inside it,
    /// not the rings whose role is outer (Q7). Rings that overlap without nesting: the latest decides, with a diagnostic.
    /// Hole seeds remove the bounded cell of the constraints around them (D6). Regions by ring or seed label the triangles,
    /// the last one wins (I6, D16).</para>
    /// <para>Vertex ids: input point i is vertex i; crossings get ids from the input count on (Q8). Deterministic; independent
    /// instances may run concurrently.</para>
    /// </remarks>
    public sealed class ConstrainedDelaunayMesh2
    {
        /// <summary> Split crossing and overlapping constraints (default). Off: a crossing is a failure, never an invalid mesh. </summary>
        public bool ResolveCrossings = true;

        /// <summary> The automatic tolerance as a fraction of the larger of the largest coordinate and the extent. </summary>
        public const double AutoToleranceFactor = 1.0 / (1L << 41);

        /// <summary>
        /// Snap tolerance in coordinate units (spec O11); 0 (default): only the automatic tolerance. With a tolerance the input is snap
        /// rounded first (decision D14): every input point moves to the centre of its pixel on a grid of this width anchored at the origin
        /// (so input on that grid stays put), constraints are routed through the hot pixels, and every vertex ends at least half a pixel
        /// from every constraint edge not incident to it. With quality refinement every vertex it adds is on the grid as well. A point on
        /// the grid and a segment closer than half the tolerance (per axis) merge, features more than twice the tolerance apart never do,
        /// and in between the grid decides; two points off the grid merge if they fall into one pixel, so close points on either side of a
        /// pixel boundary stay apart. Collapsed rings and segments and dropped seeds are reported in the diagnostics. At least 2^-40 of the
        /// largest coordinate.
        /// </summary>
        public double SnapTolerance;

        /// <summary>
        /// Thin-wedge collapse tolerance in coordinate units (spec O13, F-19); 0 (default): off.
        /// When positive, non-locked constraint segments leaving a host constraint segment at an angle below 10 degrees
        /// whose far endpoint lies within <see cref="WedgeTolerance"/> of the host are collapsed into the host
        /// (moving free drifting-polyline vertices onto the host or rerouting corners via a perpendicular foot while
        /// keeping corner vertices present). Short features at &gt;= 10 degrees and segments farther than the tolerance
        /// are left untouched; host segments never move, and no segment moves more than <see cref="WedgeTolerance"/>
        /// from its original input position. A moved vertex lies on its host within rounding (a few ulp of the coordinates; the
        /// projection foot of a rotated host is not representable), not exactly. A move or a corner reroute that would make an edge meet a
        /// constraint that it did not meet before is not made, and a host that a corner reroute replaced (or that an earlier collapse already
        /// used) is no host of a later edge. Typical production value: <c>3 * SnapTolerance</c>.
        /// </summary>
        public double WedgeTolerance;

        /// <summary>
        /// Optional decimal output grid precision (spec O12, F-65): when set to <c>d</c> in <c>0..15</c>, every output vertex
        /// is an exact decimal grid centre <c>k / 10^d</c>. Rounding an output vertex to <c>d</c> places with a correctly
        /// rounded decimal rounding (and with <see cref="Math.Round(double, int)"/> on .NET 10 and .NET 11 within
        /// <c>|coord| * 10^d &lt; 2^40</c>) returns it unchanged, so post-export decimal rounding changes no coordinate and
        /// flips no triangle. Each input coordinate snaps to a neighbouring grid centre (the cell of the binary64 spacing
        /// <c>fl(10^-d)</c>), which can differ from decimal rounding of the input by one unit of <c>10^-d</c> near a midpoint.
        /// Inherits the snap-grid index limit (<c>|coord| * 10^d &lt; 2^40</c>); setting a non-zero <see cref="SnapTolerance"/>
        /// that disagrees with <c>10^-d</c> throws <see cref="ArgumentException"/>.
        /// <c>null</c> (default): disabled (uses <see cref="SnapTolerance"/>).
        /// </summary>
        public int? OutputDecimalPlaces;

        bool? divideAndConquerOverride;

        /// <summary>
        /// Switch for Option C divide-and-conquer point triangulation (#2220):
        /// default <c>true</c> from <see cref="DelaunayMesh2.DefaultParallelMinPoints"/> (16,384) points up.
        /// </summary>
        internal bool DivideAndConquer {
            get => divideAndConquerOverride ?? true;
            set => divideAndConquerOverride = value;
        }

        /// <summary> Internal thread control for tests and benchmarks: 0 = default, 1 = serial, &gt; 1 = fixed worker count. </summary>
        internal int MaxThreads;

        /// <summary> Internal threshold override for tests (used when <see cref="DivideAndConquer"/> is explicitly set). </summary>
        internal int ParallelMinPoints = DelaunayMesh2.DefaultParallelMinPoints;

        /// <summary> Internal block count override for tests (0 = automatic). </summary>
        internal int ForceBlocksForTests;

        /// <summary> For tests: called between the partition of the points and the triangulation of the leaves (a test cancels there). </summary>
        internal Action LeavesStartForTests;

        /// <summary> Diagnostic for tests: whether the last <see cref="Compute"/> call used Option C D&amp;C for its initial point triangulation. </summary>
        [ThreadStatic] internal static bool LastComputeUsedDivideAndConquerOnThisThread;

        /// <summary> Diagnostic for tests: number of Option C merge nodes that hit the seam-work fallback. </summary>
        [ThreadStatic] internal static int LastDivideAndConquerSeamFallbackCountOnThisThread;

        /// <summary> Diagnostic for tests: number of Option C merge nodes that took the degenerate serial fallback. </summary>
        [ThreadStatic] internal static int LastDivideAndConquerDegenerateFallbackCountOnThisThread;

        /// <exception cref="ArgumentException">The input is invalid, or SnapTolerance / WedgeTolerance / OutputDecimalPlaces is invalid or conflicting.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><see cref="OutputDecimalPlaces"/> is outside <c>[0, 15]</c>.</exception>
        public ConstrainedTriangulation2Result Compute(ConstrainedMesh2Input input, CancellationToken cancellationToken = default(CancellationToken))
        {
            LastComputeUsedDivideAndConquerOnThisThread = false;
            LastDivideAndConquerSeamFallbackCountOnThisThread = 0;
            LastDivideAndConquerDegenerateFallbackCountOnThisThread = 0;
            if (input == null) throw new ArgumentNullException(nameof(input));
            ResolveSnapGrid(SnapTolerance, OutputDecimalPlaces, out double tolerance, out int decimalPlaces);
            bool useDc = DivideAndConquer;
            int dcMinPts = divideAndConquerOverride == true ? Math.Max(2, ParallelMinPoints) : DelaunayMesh2.DefaultParallelMinPoints;
            int maxThreads = MaxThreads;
            int forceBlocks = ForceBlocksForTests;
            Action leavesStart = LeavesStartForTests;
            return Preprocess(input, tolerance, WedgeTolerance, cancellationToken, (snapped, snap) => new Builder(snapped, ResolveCrossings, cancellationToken) {
                OuterRingsCollapsed = snap?.OuterRingsCollapsed ?? false,
                SnapRounded = snap != null,
                UseDivideAndConquer = useDc,
                DivideAndConquerMinPoints = dcMinPts,
                MaxThreads = maxThreads,
                ForceBlocksForTests = forceBlocks,
                LeavesStartForTests = leavesStart
            }.Run(), decimalPlaces);
        }

        internal static ConstrainedTriangulation2Result Preprocess(ConstrainedMesh2Input input, double snapTolerance, double wedgeTolerance, CancellationToken cancel,
            Func<ConstrainedMesh2Input, SnapRounding2, ConstrainedTriangulation2Result> run, int decimalPlaces = -1)
        {
            if (wedgeTolerance != 0 && (double.IsNaN(wedgeTolerance) || !(wedgeTolerance > 0) || double.IsInfinity(wedgeTolerance)))
                throw new ArgumentException("WedgeTolerance must be zero or positive and finite (spec O13)");
            if (wedgeTolerance == 0) return Snapped(input, snapTolerance, cancel, run, decimalPlaces);

            new Builder(input, true, cancel).Validate();
            bool noArea = HullHasNoArea(input);
            int origCount = input.Points.Count;
            int mergedV = 0, reroutedE = 0;
            var wedged = noArea ? input : WedgeCollapse2.Apply(input, wedgeTolerance, cancel, out mergedV, out reroutedE);
            cancel.ThrowIfCancellationRequested();

            var result = Snapped(wedged, snapTolerance, cancel, run, decimalPlaces);
            if (mergedV == 0 && reroutedE == 0) return result;

            var diagnostics = new List<string> {
                "wedge: tolerance " + wedgeTolerance.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                + ", merged " + mergedV + " vertices, rerouted " + reroutedE + " edges"
            };
            if (result.Diagnostics != null) diagnostics.AddRange(result.Diagnostics);
            return new ConstrainedTriangulation2Result(result.Status, result.FailureKind, result.Mesh?.WithInputCount(origCount), diagnostics,
                result.ProblemCoordinate, result.FailureDetail);
        }

        internal static void ResolveSnapGrid(double snapTolerance, int? outputDecimalPlaces, out double tolerance, out int decimalPlaces)
        {
            if (outputDecimalPlaces == null) {
                tolerance = snapTolerance;
                decimalPlaces = -1;
                return;
            }
            int d = outputDecimalPlaces.Value;
            if (d < 0 || d > 15)
                throw new ArgumentOutOfRangeException(nameof(OutputDecimalPlaces), "OutputDecimalPlaces must be in [0, 15] (spec O12)");
            double step = 1.0 / SnapGrid.Pow10(d);
            if (snapTolerance != 0 && snapTolerance != step)
                throw new ArgumentException("SnapTolerance cannot disagree with OutputDecimalPlaces (leave SnapTolerance at 0 or set it to 10^-d; spec O12)");
            tolerance = step;
            decimalPlaces = d;
        }

        /// <summary>
        /// Finds a double-precision point certified strictly inside a closed ring under exact even-odd parity (spec I4, F-49, F-50, decision D10).
        /// Accepts rings in either orientation, with or without a repeated closing vertex.
        /// Every point returned with <c>true</c> is strictly inside the ring; returns <c>false</c> when the ring has no interior,
        /// no binary64 point lies strictly inside it, or only isolated sub-ULP diagonal lattice points exist off the probed scanlines.
        /// </summary>
        /// <param name="ring">The ring vertices in order.</param>
        /// <param name="point">When this method returns <c>true</c>, a point strictly inside <paramref name="ring"/>; otherwise default.</param>
        /// <returns><c>true</c> if a strictly interior double-precision point was found; otherwise <c>false</c>.</returns>
        /// <exception cref="ArgumentNullException"><paramref name="ring"/> is null.</exception>
        /// <exception cref="ArgumentException">A coordinate is NaN, infinite, or exceeds <see cref="DelaunayMesh2.CoordinateLimit"/>.</exception>
        public static bool TryGetInteriorPoint(IReadOnlyList<Vector2d> ring, out Vector2d point)
            => RingInterior2.TryGetInteriorPoint(ring, out point);

        /// <summary>
        /// Finds a double-precision point certified strictly inside an indexed closed ring under exact even-odd parity (spec I4, F-49, F-50, decision D10).
        /// Accepts rings in either orientation, with or without a repeated closing vertex.
        /// Every point returned with <c>true</c> is strictly inside the ring; returns <c>false</c> when the ring has no interior,
        /// no binary64 point lies strictly inside it, or only isolated sub-ULP diagonal lattice points exist off the probed scanlines.
        /// </summary>
        /// <param name="points">The point table referenced by <paramref name="ringIndices"/>.</param>
        /// <param name="ringIndices">Vertex indices into <paramref name="points"/> forming the ring in order.</param>
        /// <param name="point">When this method returns <c>true</c>, a point strictly inside the ring; otherwise default.</param>
        /// <returns><c>true</c> if a strictly interior double-precision point was found; otherwise <c>false</c>.</returns>
        /// <exception cref="ArgumentNullException"><paramref name="points"/> or <paramref name="ringIndices"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">An index in <paramref name="ringIndices"/> is outside <paramref name="points"/>.</exception>
        /// <exception cref="ArgumentException">A referenced coordinate is NaN, infinite, or exceeds <see cref="DelaunayMesh2.CoordinateLimit"/>.</exception>
        public static bool TryGetInteriorPoint(IReadOnlyList<Vector2d> points, IReadOnlyList<int> ringIndices, out Vector2d point)
            => RingInterior2.TryGetInteriorPoint(points, ringIndices, out point);

        /// <summary> runs the mesher on the snap-rounded input (D14) if a snap tolerance is set, and maps the result back to the input points </summary>
        internal static ConstrainedTriangulation2Result Snapped(ConstrainedMesh2Input input, double tolerance, CancellationToken cancel,
            Func<ConstrainedMesh2Input, SnapRounding2, ConstrainedTriangulation2Result> run, int decimalPlaces = -1)
        {
            if (tolerance == 0) return run(input, null);
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be zero or positive and finite (spec O11)");
            new Builder(input, true, cancel).Validate();
            // A domain whose input has no area is empty, decided exactly on the input, before snapping (MESHING2D_HULL_GRID.md, zero-area input): snapping
            // moves points by up to half a pixel and could turn collinear points into a triangle. A hull domain of collinear points and outer rings of
            // collinear vertices are decided here.
            bool noArea = HullHasNoArea(input);
            SnapRounding2 snap;
            try {
                snap = SnapRounding2.Apply(input, tolerance, cancel, decimalPlaces);
            } catch (InvalidOperationException e) {
                // a round limit or no pixel to restore: never seen in the fuzz tests; a failure status, not an exception
                return new ConstrainedTriangulation2Result(Triangulation2Status.Failed, Triangulation2FailureKind.InvalidTopology, null, new string[0], null, e.Message);
            }
            cancel.ThrowIfCancellationRequested();
            var result = noArea ? EmptyResult(snap.Result) : run(snap.Result, snap);
            var diagnostics = snap.Diagnostics.Concat(result.Diagnostics ?? new string[0]).ToList();
            diagnostics.Add("snap: tolerance " + tolerance.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ", input moved by at most "
                + snap.MaxDisplacement.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " per axis, " + snap.Crossings + " crossings, "
                + snap.Rounds + " rounds, restore " + snap.Spread + " spread, " + snap.ForcedSpread + " forced, " + snap.Widened + " widened");
            return new ConstrainedTriangulation2Result(result.Status, result.FailureKind, result.Mesh?.WithInputCount(input.Points.Count), diagnostics,
                result.ProblemCoordinate, result.FailureDetail);
        }

        /// <summary> the result for an input without area: no triangles, the (snapped) points as vertices, as the builder reports an empty domain </summary>
        static ConstrainedTriangulation2Result EmptyResult(ConstrainedMesh2Input snapped)
        {
            // (-0.0 as +0.0, as the builder normalises its vertices)
            var vertices = snapped.Points.Select(p => new Vector2d(p.x == 0 ? 0.0 : p.x, p.y == 0 ? 0.0 : p.y)).ToArray();
            var mapping = new int[vertices.Length];
            var first = new Dictionary<Vector2d, int>();
            for (int i = 0; i < vertices.Length; ++i) {
                if (!first.TryGetValue(vertices[i], out int f)) first.Add(vertices[i], f = i);
                mapping[i] = f;
            }
            var empty = new ConstrainedMesh2(vertices, vertices.Length, mapping, new Index3i[0], new Index3i[0], new int[0], new Mesh2Subsegment[0],
                snapped.Heights == null ? null : snapped.Heights.ToArray(), new int[0], new int[0], new int[0], new Vector2d[0], 0);
            return new ConstrainedTriangulation2Result(Triangulation2Status.Empty, Triangulation2FailureKind.None, empty, new string[0]);
        }

        /// <summary> the diagnostic of an empty domain whose input is not on one line (off the snap grid), with the automatic tolerance used </summary>
        internal static string EmptyDomainDiagnostic(double tolerance) =>
            "no triangle is left, though the input is not on one line: its domain is removed by holes, or no wider than the automatic tolerance "
            + tolerance.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
            + " (2^-41 of the larger of the largest coordinate and the extent), within which points and segments merge, so that such a domain "
            + "may vanish (spec O11; eg an input at an aspect ratio of 2^41 or more)";

        /// <summary>
        /// the input has no area, exactly: a hull domain (no outer ring) whose points are all on one line, or whose outer rings each have
        /// all their vertices on one line (or fewer than two distinct points)
        /// </summary>
        internal static bool HullHasNoArea(ConstrainedMesh2Input input)
        {
            var outer = new List<Mesh2Ring>();
            if (input.Rings != null)
                foreach (var r in input.Rings) if (r != null && !r.Hole) outer.Add(r);
            if (outer.Count == 0) return Collinear(input.Points, null);
            foreach (var r in outer) if (!Collinear(input.Points, r.Vertices)) return false;
            return true;
        }

        /// <summary> the points (of the given indices, or all) are on one line, exactly </summary>
        static bool Collinear(IList<Vector2d> points, int[] indices)
        {
            Vector2d? first = null, second = null;
            int n = indices == null ? points.Count : indices.Length;
            for (int k = 0; k < n; ++k) {
                var p = points[indices == null ? k : indices[k]];
                if (first == null) { first = p; continue; }
                if (p == first.Value) continue;
                if (second == null) { second = p; continue; }
                if (ExactPredicates.Orient2d(first.Value, second.Value, p) != 0) return false;
            }
            return true;
        }

        internal static Vector2d IntersectionForTests(Vector2d a, Vector2d b, Vector2d c, Vector2d d) => Builder.Intersection(a, b, c, d);
        internal static double RatioToDoubleForTests(BigInteger num, BigInteger den, int scale) => Builder.RatioToDouble(num, den, scale);

        /// <summary> an input piece of a constraint and where it came from </summary>
        internal struct Source
        {
            internal double AX, AY, BX, BY;
            internal int Ring;        // ring id (outer and hole rings, then region rings), or -1
            internal int Marker;
            /// <summary> kernel vertices of the input end points </summary>
            internal int VA, VB;
            /// <summary> the input constraint it is, as <see cref="ConstrainedMesh2.SubsegmentSources"/> numbers them; -1 for a hull edge </summary>
            internal int Input;
            internal bool Locked;
            /// <summary> an edge of the convex hull made a constraint by refinement (no input segment) </summary>
            internal bool Hull;
        }

        /// <summary>
        /// Compact 24-byte representation of a <see cref="Source"/> inside <see cref="Builder"/>: attached sources read their
        /// endpoint coordinates live from <see cref="DelaunayKernel2.Pts"/> at <see cref="VA"/>/<see cref="VB"/>;
        /// detached sources (e.g. from <see cref="Builder.PreloadedSources"/>) store their coordinates in a sparse side table.
        /// </summary>
        /// <remarks>
        /// Invariant: an attached source's endpoints (<see cref="VA"/>, <see cref="VB"/>) never move for the lifetime of the
        /// <see cref="Builder"/> or any <see cref="QualityMesh2"/> refinement built on it. Attached sources are added only from
        /// input/hull/crossing vertices before refinement begins, and <see cref="QualityMesh2"/> vertex relocations
        /// (<c>SmoothSteiner</c>, <c>RelocateForMaxAngle</c>, <c>OdtSmooth</c>) only ever move free interior Steiner vertices
        /// (<c>v &gt;= firstSteiner</c>).
        /// </remarks>
        internal struct CompactSource
        {
            internal int Ring;
            internal int Marker;
            internal int VA, VB;
            internal int Input;
            /// <summary> bit 0: Locked, bit 1: Hull, bit 2: Detached coordinates in side table </summary>
            internal byte Flags;
            internal bool Locked => (Flags & 1) != 0;
            internal bool Hull => (Flags & 2) != 0;
            internal bool Detached => (Flags & 4) != 0;
        }

        /// <summary> The constrained triangulation in the making; the refinement of <see cref="QualityMesh2"/> works on it. </summary>
        internal sealed class Builder
        {
            internal sealed class SourceStore : IReadOnlyList<Source>
            {
                readonly Builder owner;
                internal readonly List<CompactSource> Items = new List<CompactSource>();
                Dictionary<int, ConstrainedMesh2.DetachedSourceCoords> detached;

                internal SourceStore(Builder owner) { this.owner = owner; }

                public int Count => Items.Count;
                internal int Capacity { get => Items.Capacity; set => Items.Capacity = value; }

                internal void Clear()
                {
                    Items.Clear();
                    detached = null;
                }

                /// <summary>
                /// Appends an attached source whose coordinates are read live from <see cref="DelaunayKernel2.Pts"/>
                /// at <paramref name="va"/> and <paramref name="vb"/>. Callers must pass immutable non-Steiner kernel vertex ids
                /// (<see cref="QualityMesh2"/> smoothing and relocation only ever move free interior Steiner vertices).
                /// </summary>
                internal int AddAttached(int va, int vb, int ring, int marker, bool locked, bool hull, int input)
                {
                    var kernel = owner.k;
                    System.Diagnostics.Debug.Assert(kernel != null
                        && va >= 0 && va != kernel.Infinite && va < kernel.VertexCount && va < kernel.Pts.Length
                        && vb >= 0 && vb != kernel.Infinite && vb < kernel.VertexCount && vb < kernel.Pts.Length,
                        "Attached source endpoints must be valid, finite, immutable kernel vertices.");
                    int id = Items.Count;
                    byte flags = (byte)((locked ? 1 : 0) | (hull ? 2 : 0));
                    Items.Add(new CompactSource { Ring = ring, Marker = marker, VA = va, VB = vb, Input = input, Flags = flags });
                    return id;
                }

                internal void Add(Source s)
                {
                    int id = Items.Count;
                    byte flags = (byte)((s.Locked ? 1 : 0) | (s.Hull ? 2 : 0));
                    var kernel = owner.k;
                    bool attached = kernel != null
                        && s.VA >= 0 && s.VA != kernel.Infinite && s.VA < kernel.VertexCount && s.VA < kernel.Pts.Length
                        && s.VB >= 0 && s.VB != kernel.Infinite && s.VB < kernel.VertexCount && s.VB < kernel.Pts.Length
                        && SameBits(kernel.Pts[s.VA].x, s.AX) && SameBits(kernel.Pts[s.VA].y, s.AY)
                        && SameBits(kernel.Pts[s.VB].x, s.BX) && SameBits(kernel.Pts[s.VB].y, s.BY);
                    if (!attached) {
                        flags |= 4;
                        if (detached == null) detached = new Dictionary<int, ConstrainedMesh2.DetachedSourceCoords>();
                        detached[id] = new ConstrainedMesh2.DetachedSourceCoords(s.AX, s.AY, s.BX, s.BY);
                    }
                    Items.Add(new CompactSource { Ring = s.Ring, Marker = s.Marker, VA = s.VA, VB = s.VB, Input = s.Input, Flags = flags });
                }

                [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
                internal void GetCoords(int index, out double ax, out double ay, out double bx, out double by)
                {
                    var cs = Items[index];
                    if (cs.Detached) {
                        var dc = detached[index];
                        ax = dc.AX; ay = dc.AY; bx = dc.BX; by = dc.BY;
                    } else {
                        var pts = owner.k.Pts;
                        var pa = pts[cs.VA];
                        var pb = pts[cs.VB];
                        ax = pa.x; ay = pa.y;
                        bx = pb.x; by = pb.y;
                    }
                }

                internal int DetachedCountForTests => detached == null ? 0 : detached.Count;

                public Source this[int index]
                {
                    get {
                        var cs = Items[index];
                        GetCoords(index, out double ax, out double ay, out double bx, out double by);
                        return new Source {
                            AX = ax, AY = ay, BX = bx, BY = by,
                            Ring = cs.Ring, Marker = cs.Marker, VA = cs.VA, VB = cs.VB, Input = cs.Input,
                            Locked = cs.Locked, Hull = cs.Hull
                        };
                    }
                }

                public IEnumerator<Source> GetEnumerator()
                {
                    for (int i = 0; i < Items.Count; ++i) yield return this[i];
                }

                System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => GetEnumerator();
            }

            /// <summary>
            /// the input segments in [HullSegmentsFrom, HullSegmentsTo) are the snapped chains of the hull edges (QualityMesh2 on a
            /// grid, owner decision of 2026-11-02, MESHING2D_HULL_GRID.md section 7): they become hull sources, and ConstrainHull
            /// adds no hull edges of its own then
            /// </summary>
            internal int HullSegmentsFrom = int.MaxValue, HullSegmentsTo = int.MaxValue;
            internal bool HullFromSegments => HullSegmentsFrom != int.MaxValue;
            /// <summary> input points and input segments that refinement left in no triangle (QualityMesh2: parts narrower than the
            /// tolerance); published on the mesh for the tests </summary>
            internal int[] DroppedInputPoints = EmptyInts, DroppedInputSegments = EmptyInts;
            /// <summary> the first kernel vertex made by quality refinement (QualityMesh2 sets it; the vertices below it are the input points
            /// and the crossings), published on the mesh as <see cref="ConstrainedMesh2.ExistedBeforeRefinement"/> </summary>
            internal int RefinementStart = int.MaxValue;
            internal readonly ConstrainedMesh2Input input;
            readonly bool resolve;
            internal readonly CancellationToken cancel;
            internal List<string> diagnostics = new List<string>();
            internal readonly SourceStore sources;
            internal DelaunayKernel2 k;
            internal int n;
            int[] order, rank;
            bool hasRun;
            internal double tolerance;
            internal double[] heights;     // per kernel vertex (ranks, then new vertices), if any
            internal int outerRings, holeRings, regionRings;
            /// <summary> the input's outer rings all collapsed in snapping (SnapRounding2.OuterRingsCollapsed): no part of the plane is
            /// in the domain, though no outer ring is left (without this the domain would be the hull, D13, and cover input outside
            /// the rings; found with the star polygon fuzz, seeds 37 and 41) </summary>
            internal bool OuterRingsCollapsed;
            /// <summary> the input is the snap-rounded one (a snap tolerance is set): the snap diagnostics report what collapsed </summary>
            internal bool SnapRounded;
            bool[] ringIsHole;
            /// <summary> runs after the domain and the tags are known, before the output; a failure result stops it </summary>
            internal Func<Builder, ConstrainedTriangulation2Result> refine;
            /// <summary> filled by the refinement for the output </summary>
            internal bool SteinerLimitReached;
            internal Func<int, bool> IsBad;
            /// <summary> filled by quality refinement for triangles below MinAngle because input constraints force the angle </summary>
            internal Func<int, bool> IsInputAngleExempted;
            /// <summary> Optional preloaded sources and per-segment source-id lists for <see cref="QualityMesh2.Refine(ConstrainedMesh2, IReadOnlyList{double?}, CancellationToken)"/>,
            /// preserving original input segment endpoints across chained refinements (O12, O17). </summary>
            internal Source[] PreloadedSources;
            internal List<int[]> SegmentSourceIds;
            /// <summary> Optional per-input-vertex flag indicating whether each vertex existed before the first quality refinement pass
            /// (preserved across chained <see cref="QualityMesh2.Refine(ConstrainedMesh2, IReadOnlyList{double?}, CancellationToken)"/> calls). </summary>
            internal bool[] PreloadedBeforeRefinement;
            /// <summary> Input segments from this index on (when not covered by <see cref="SegmentSourceIds"/>) are boundary hull constraints (Hull = true, Input = -1)
            /// without invoking the snap-grid diagnostics of <see cref="HullFromSegments"/>. </summary>
            internal int ExtraHullFrom = int.MaxValue;
            /// <summary> Optional domain and region tag classifier (triangle vertices -> tag: -1 outside, 0 domain with no region, > 0 for 1 + region index).
            /// When set, classifies constraint-bounded cells in <see cref="Output"/> instead of ring-parity and seed flooding. </summary>
            internal Func<Vector2d, Vector2d, Vector2d, int> ClassifyTriangle;
            internal bool UseDivideAndConquer;
            internal int DivideAndConquerMinPoints = DelaunayMesh2.DefaultParallelMinPoints;
            internal int MaxThreads;
            internal int ForceBlocksForTests;
            internal Action LeavesStartForTests;

            internal Builder(ConstrainedMesh2Input input, bool resolve, CancellationToken cancel)
            {
                this.input = input; this.resolve = resolve; this.cancel = cancel;
                this.sources = new SourceStore(this);
            }

            void ResetRunState()
            {
                // Allocate a fresh list so any previously returned ConstrainedTriangulation2Result.Diagnostics is not mutated or aliased.
                diagnostics = new List<string>();
                sources.Clear();
                k = null;
                n = 0;
                order = null;
                rank = null;
                ranked = null;
                tolerance = 0;
                shift = 0;
                scaleFactor = 1.0;
                scaledTolerance = 0;
                heights = null;
                refV = null; refH = null; refX = null; refY = null; refZ = null;
                refHint = -1;
                outerRings = 0; holeRings = 0; regionRings = 0;
                ringIsHole = null;
                DroppedInputPoints = EmptyInts;
                DroppedInputSegments = EmptyInts;
                RefinementStart = int.MaxValue;
                SteinerLimitReached = false;
                nodingCrosses = 0;
                nodingConsecutiveSplits = 0;
                crossedHalfEdges.Clear();
                gridBuilt = false;
                gridHasSources = false;
                gridDense = false;
                cellIndex = null;
                cellStart = null;
                cellSources = null;
                gridMinCx = 0; gridMinCy = 0; gridMaxCx = 0; gridMaxCy = 0; gridNy = 0;
                sax = null; say = null; sdx = null; sdy = null; sl2 = null;
                smark = null; slock = null;
                gridX = 0; gridY = 0; gridCellX = 0; gridCellY = 0;
                nearOff = null; nearLen = null; nearPool = null; nearStamp = null; nearDirections = null;
                nearPoolLen = 0;
                WorkMergeInserts = 0; WorkPrefilterSteps = 0;
                WorkGridBuilds = 0; WorkCoverCalls = 0; WorkCoverCandidates = 0; WorkGridHashes = 0; WorkGridTwoPassDense = 0;
                WorkCoverSkipped = 0; WorkCoverFallbacks = 0; WorkNearBuilt = 0; WorkNearEntries = 0; WorkNearDedupChecks = 0; WorkNearChecks = 0;
                WorkIntersectionCalls = 0; WorkIntersectionFallbacks = 0;
            }

            internal ConstrainedTriangulation2Result Fail(Triangulation2FailureKind kind, Vector2d? where, string detail)
                => new ConstrainedTriangulation2Result(Triangulation2Status.Failed, kind, null, diagnostics, where, detail);

            internal ConstrainedTriangulation2Result Run()
            {
                LastComputeUsedDivideAndConquerOnThisThread = false;
                LastDivideAndConquerSeamFallbackCountOnThisThread = 0;
                LastDivideAndConquerDegenerateFallbackCountOnThisThread = 0;
                if (hasRun) ResetRunState();
                hasRun = true;
                Validate();
                n = input.Points.Count;
                var x = new double[n];
                var y = new double[n];
                var vertices = new Vector2d[n];
                double maxAbs = 0, minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue;
                for (int i = 0; i < n; ++i) {
                    var p = input.Points[i];
                    x[i] = p.x == 0 ? 0.0 : p.x; y[i] = p.y == 0 ? 0.0 : p.y;
                    vertices[i] = new Vector2d(x[i], y[i]);
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(x[i]), Math.Abs(y[i])));
                    minX = Math.Min(minX, x[i]); maxX = Math.Max(maxX, x[i]); minY = Math.Min(minY, y[i]); maxY = Math.Max(maxY, y[i]);
                }
                double magnitude = n == 0 ? 0 : Math.Max(maxAbs, Math.Max(maxX - minX, maxY - minY));
                tolerance = magnitude * AutoToleranceFactor;
                // tolerance tests run on differences scaled by a power of two to about 1, so that no square underflows at tiny scales
                // (review of M2: at 2^-560 a dot product was 0 and the walk found no wedge)
                if (magnitude > 0) {
                    ExactPoint3.Decompose(magnitude, out var mant, out int exp);
                    shift = -(int)(exp + ExactPoint3.BitLength(mant) - 1);
                    scaleFactor = ScaleFactorForShift(shift);
                    scaledTolerance = ExactPoint3.ScaleB(magnitude, shift) * AutoToleranceFactor;
                }
                cancel.ThrowIfCancellationRequested();
                bool mergedAny = MergeNearPoints(x, y);
                int leafCount = UseDivideAndConquer ? DelaunayMesh2.LeafCountFor(n, DivideAndConquerMinPoints) : 1;
                bool area;
                if (leafCount > 1) {
                    ranked = null;
                    Vector2d[] buildPts;
                    if (!mergedAny) {
                        buildPts = vertices;
                    } else {
                        // Decision D17: keep unmerged input coordinates on output vertices; triangulate merged coordinates.
                        buildPts = new Vector2d[n];
                        for (int i = 0; i < n; ++i) buildPts[i] = new Vector2d(x[i], y[i]);
                    }
                    bool par = MaxThreads != 1 && (gParallel.SerialOnThisThread || Environment.ProcessorCount > 1 || MaxThreads > 1);
                    try {
                        k = BuildPointDtDivideAndConquer(buildPts, leafCount, par, out area);
                    } catch (InvalidOperationException e) {
                        return Fail(Triangulation2FailureKind.InvalidTopology, null, e.Message);
                    }
                    order = k.Input;
                    rank = new int[n];
                    for (int r = 0; r < n; ++r) rank[order[r]] = r;
                    LastComputeUsedDivideAndConquerOnThisThread = true;
                    LastDivideAndConquerSeamFallbackCountOnThisThread = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;
                    LastDivideAndConquerDegenerateFallbackCountOnThisThread = DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread;
                } else {
                    // (the ranks of the prefilter serve the insertion order when no point moved)
                    order = ranked != null ? ranked.InsertionOrder() : DelaunayKernel2.InsertionOrder(x, y);
                    ranked = null;
                    rank = new int[n];
                    var pts = new Vector2d[n];
                    for (int r = 0; r < n; ++r) { int idx = order[r]; pts[r] = new Vector2d(x[idx], y[idx]); rank[idx] = r; }
                    k = new DelaunayKernel2(pts, order);
                    try {
                        area = k.Build(cancel);
                    } catch (InvalidOperationException e) {
                        return Fail(Triangulation2FailureKind.InvalidTopology, null, e.Message);
                    }
                }
                var mapping = new int[n];
                if (!area) {
                    var first = new Dictionary<Vector2d, int>();
                    for (int i = 0; i < n; ++i) {
                        if (!first.TryGetValue(vertices[i], out int f)) first.Add(vertices[i], f = i);
                        mapping[i] = f;
                    }
                    var empty = new ConstrainedMesh2(vertices, n, mapping, new Index3i[0], new Index3i[0], new int[0], new Mesh2Subsegment[0],
                        input.Heights == null ? null : input.Heights.ToArray(), new int[0], new int[0], new int[0], new Vector2d[0], 0);
                    // the merges left the points on one line, though the input is not (#986: a thin rectangle merges to two points)
                    if (!SnapRounded && !HullHasNoArea(input)) diagnostics.Add(EmptyDomainDiagnostic(tolerance));
                    return new ConstrainedTriangulation2Result(Triangulation2Status.Empty, Triangulation2FailureKind.None, empty, diagnostics);
                }
                for (int i = 0; i < n; ++i) mapping[i] = k.Representative[k.Vertex[rank[i]]];
                k.BeginConstraints();
                if (WalkStateSeedForTests != 0) k.WalkStateForTests = WalkStateSeedForTests;
                InitHeights();
                try {
                    var failure = InsertConstraints();
                    if (failure != null) return failure;
                    // a last linear pass: every unconstrained edge locally Delaunay, and unconstrained cocircular tie cells canonicalized (#2557)
                    var bad = k.VerifyAndCanonicalizeConstrainedTies();
                    if (bad.Count > 0) {
                        k.RestoreDelaunay(bad);
                        if (k.VerifyAndCanonicalizeConstrainedTies().Count > 0) return Fail(Triangulation2FailureKind.InvalidTopology, null, "the constrained Delaunay property could not be restored");
                    }
                } catch (InvalidOperationException e) {
                    return Fail(Triangulation2FailureKind.InvalidTopology, null, e.Message);
                }
                cancel.ThrowIfCancellationRequested();
                return Output(vertices, mapping);
            }

            DelaunayKernel2 BuildPointDtDivideAndConquer(Vector2d[] buildPts, int leafCount, bool par, out bool area)
            {
                if (par) {
                    using (var runner = new DelaunayKernel2.ParallelRunner(MaxThreads, ForceBlocksForTests))
                        return BuildPointDtDivideAndConquerWithRunner(buildPts, leafCount, runner, out area);
                }
                return BuildPointDtDivideAndConquerWithRunner(buildPts, leafCount, null, out area);
            }

            DelaunayKernel2 BuildPointDtDivideAndConquerWithRunner(Vector2d[] buildPts, int leafCount,
                DelaunayKernel2.ParallelRunner runner, out bool area)
            {
                var items = DelaunayMesh2.PartitionAlternatingCutsPacked(buildPts, leafCount, runner, out var cuts, out var leafLo, out var leafHi);
                cancel.ThrowIfCancellationRequested();
                LeavesStartForTests?.Invoke();
                var assembly = DelaunayMesh2.BuildAndAssembleFlatLeaves(items, cuts, leafLo, leafHi, runner, cancel);
                return DelaunayMesh2.MergeTree(assembly, runner, cancel, out area);
            }

            /// <summary>
            /// Points within the automatic tolerance of an earlier point are merged into it (spec O11, Q14): they get its coordinates
            /// for the triangulation, so the kernel maps them to it as exact duplicates; their slots keep their own coordinates
            /// (D17). A point merges only into a point that merged into nothing, so no chain moves anything farther than the tolerance.
            /// An exact duplicate of an earlier point takes that point's coordinates as they are then: identical inputs map to one vertex,
            /// also when the earlier one merged into a third point (a merged point is not in the cells, so the duplicate found another point
            /// within the tolerance, and the two inputs mapped differently; #863). The diagnostic counts the points merged into another
            /// point; exact duplicates, also of a merged point, are not counted
            /// </summary>
            bool MergeNearPoints(double[] x, double[] y)
            {
                if (!(scaledTolerance > 0) || n < 2) return false;
                if (!NoMergePrefilter && DelaunayKernel2.UsesRadixOrder(n) && NoPointsWithinTolerance(x, y)) return false;
                double cell = 2 * scaledTolerance, tol2 = scaledTolerance * scaledTolerance;
                double ox = x[0], oy = y[0];
                // intrusive singly-linked lists per cell (head in high 32 bits, tail in low 32 bits): preserves exact ascending
                // index order without allocating a List<int> per point
                var cells = new Dictionary<long, long>(n, PairKeys.Comparer);
                var cellNext = new int[n];
                long Key(long cx, long cy) => (cx << 32) ^ (cy & 0xffffffff);
                int merged = 0;
                var first = new Dictionary<(double, double), int>(n);
                for (int i = 0; i < n; ++i) {
                    // (keyed by the input coordinates, before any merge moved them; Run has turned -0 into 0 already)
                    if (first.TryGetValue((x[i], y[i]), out int twin)) { x[i] = x[twin]; y[i] = y[twin]; continue; }
                    first.Add((x[i], y[i]), i);
                    ++WorkMergeInserts;
                    double sx = Scaled(x[i] - ox), sy = Scaled(y[i] - oy);
                    long cx = MathUtil.ToLongSaturating(Math.Floor(sx / cell)), cy = MathUtil.ToLongSaturating(Math.Floor(sy / cell));
                    int into = -1;
                    for (long dx = -1; dx <= 1 && into < 0; ++dx)
                        for (long dy = -1; dy <= 1 && into < 0; ++dy) {
                            if (!cells.TryGetValue(Key(cx + dx, cy + dy), out long ht)) continue;
                            // (no exact duplicate of a point in the cells comes here: the cells hold first occurrences at their input
                            // coordinates, and a later occurrence took the branch above)
                            for (int j = (int)(ht >> 32); j >= 0; j = cellNext[j]) {
                                double ex = Scaled(x[i] - x[j]), ey = Scaled(y[i] - y[j]);
                                if (ex * ex + ey * ey <= tol2) { into = j; break; }
                            }
                        }
                    if (into >= 0) { x[i] = x[into]; y[i] = y[into]; ++merged; continue; }
                    long ownKey = Key(cx, cy);
                    cellNext[i] = -1;
                    if (!cells.TryGetValue(ownKey, out long ownHt)) {
                        cells.Add(ownKey, ((long)i << 32) | (uint)i);
                    } else {
                        int head = (int)(ownHt >> 32);
                        int tail = (int)ownHt;
                        cellNext[tail] = i;
                        cells[ownKey] = ((long)head << 32) | (uint)i;
                    }
                }
                if (merged > 0) diagnostics.Add(merged + " points within the automatic tolerance of another point were merged into it");
                return merged > 0;
            }

            /// <summary> ranks of the points, kept from <see cref="NoPointsWithinTolerance"/> for the insertion order while no point has moved </summary>
            DelaunayKernel2.RankedPoints ranked;
            /// <summary> for tests: the points put into the near-point hash (0 when the prefilter finds no pair) </summary>
            internal long WorkMergeInserts, WorkPrefilterSteps;
            /// <summary> for tests: run the merge without the prefilter, and build the cover grid as a hash of cell keys, as the unfiltered code does </summary>
            internal bool NoMergePrefilter, ForceSparseGrid, ForceGeneralGridBuild;

            /// <summary>
            /// An exact prefilter of <see cref="MergeNearPoints"/>: true when no two points are within the tolerance in both coordinates
            /// (the box of half side tol, which the circle of the merge test lies in), so that the merge would change nothing: no
            /// duplicates, no merges, no diagnostic. The points are taken in lexicographic (x, y) order, which the radix sorts of the
            /// insertion order produce anyway; a point is compared with the following points while their x lies within the tolerance, and
            /// in a run of equal x (a grid) the y ascend, so the run ends at the first y beyond it. The window is the tolerance itself,
            /// compared as the merge test computes the differences: with T the significand of tol (2^52 &lt;= T &lt; 2^53), the next double
            /// above tol squares to T^2 + 2T + 1 units, more than the spacing of the doubles there (at most 2^53 units, 2T + 1 &gt; 2^53), so
            /// a difference above tol has a rounded square above the rounded square of tol, and no pair outside the box passes the merge test.
            /// Worst case: the sweep takes at most 16 n + 4096 steps and then gives up (false: the merge runs as before). Points whose x differ
            /// by less than the tolerance but are not equal (a near-vertical road with noise in x) make the x window as long as the input,
            /// and the sweep quadratic, without the box ever holding two points; the budget bounds that, so that the filter costs the
            /// two radix sorts (the insertion order needs them anyway, 16 n at most more) plus O(n) steps, never more than the hash path it tries to save.
            /// </summary>
            bool NoPointsWithinTolerance(double[] x, double[] y)
            {
                var r = new DelaunayKernel2.RankedPoints(x, y);
                var lex = r.Lex;
                double win = scaledTolerance;
                long stepsAtStart = WorkPrefilterSteps, budget = 16L * n + 4096;
                int runEnd = 0;
                for (int p = 0; p < n; ++p) {
                    int ip = lex[p];
                    double xp = x[ip], yp = y[ip];
                    if (p >= runEnd) {
                        runEnd = p + 1;
                        while (runEnd < n && x[lex[runEnd]] == xp) ++runEnd;
                    }
                    for (int q = p + 1; q < n; ++q) {
                        int iq = lex[q];
                        if (++WorkPrefilterSteps - stepsAtStart > budget) return false;
                        double dx = Scaled(x[iq] - xp);
                        if (dx > win) break;
                        double dy = Scaled(y[iq] - yp);
                        if (Math.Abs(dy) <= win) return false;
                        if (dx == 0 && q < runEnd) q = runEnd - 1;   // (dy ascends within a run of equal x)
                    }
                }
                ranked = r;
                return true;
            }

            internal void Validate()
            {
                var pts = input.Points ?? throw new ArgumentException("input.Points is null");
                int ptCount = pts.Count;
                const double limit = DelaunayMesh2.CoordinateLimit;
                for (int i = 0; i < ptCount; ++i) {
                    var p = pts[i];
                    if (!(Math.Abs(p.x) <= limit) || !(Math.Abs(p.y) <= limit))
                        DelaunayMesh2.CheckCoordinate(p.x, p.y, "points[" + i + "]");
                }
                static void ThrowBadIndex(int v, string what, int count)
                    => throw new ArgumentException(what + " refers to point " + v + ", which does not exist (" + count + " points)");
                var segs = input.Segments;
                if (segs != null) {
                    int segCount = segs.Count;
                    for (int i = 0; i < segCount; ++i) {
                        var s = segs[i] ?? throw new ArgumentException("segments[" + i + "] is null");
                        if ((uint)s.A >= (uint)ptCount) ThrowBadIndex(s.A, "segments[" + i + "].A", ptCount);
                        if ((uint)s.B >= (uint)ptCount) ThrowBadIndex(s.B, "segments[" + i + "].B", ptCount);
                    }
                }
                var rings = input.Rings;
                if (rings != null) {
                    int ringCount = rings.Count;
                    for (int i = 0; i < ringCount; ++i) {
                        var r = rings[i] ?? throw new ArgumentException("rings[" + i + "] is null");
                        var rv = r.Vertices ?? throw new ArgumentException("rings[" + i + "] has no vertices");
                        for (int j = 0; j < rv.Length; ++j)
                            if ((uint)rv[j] >= (uint)ptCount) ThrowBadIndex(rv[j], "rings[" + i + "]", ptCount);
                    }
                }
                var holeSeeds = input.HoleSeeds;
                if (holeSeeds != null) {
                    int holeCount = holeSeeds.Count;
                    for (int i = 0; i < holeCount; ++i) {
                        var hs = holeSeeds[i];
                        if (!(Math.Abs(hs.x) <= limit) || !(Math.Abs(hs.y) <= limit))
                            DelaunayMesh2.CheckCoordinate(hs.x, hs.y, "holeSeeds[" + i + "]");
                    }
                }
                var regions = input.Regions;
                if (regions != null) {
                    int regionCount = regions.Count;
                    for (int i = 0; i < regionCount; ++i) {
                        var r = regions[i] ?? throw new ArgumentException("regions[" + i + "] is null");
                        if (r.Ring != null) {
                            var rr = r.Ring;
                            for (int j = 0; j < rr.Length; ++j)
                                if ((uint)rr[j] >= (uint)ptCount) ThrowBadIndex(rr[j], "regions[" + i + "]", ptCount);
                        } else {
                            var rs = r.Seed;
                            if (!(Math.Abs(rs.x) <= limit) || !(Math.Abs(rs.y) <= limit))
                                DelaunayMesh2.CheckCoordinate(rs.x, rs.y, "regions[" + i + "].Seed");
                        }
                    }
                }
                var inHeights = input.Heights;
                if (inHeights != null) {
                    if (inHeights.Count != ptCount) throw new ArgumentException("heights: one per point is needed");
                    for (int i = 0; i < ptCount; ++i)
                        if (double.IsNaN(inHeights[i]) || double.IsInfinity(inHeights[i])) throw new ArgumentException("heights[" + i + "] is not finite");
                }
            }

            internal int KV(int inputIndex) => k.Vertex[rank[inputIndex]];

            void InitHeights()
            {
                if (input.Heights == null) return;
                heights = new double[Math.Max(16, n + 1)];
                var set = new bool[n];
                for (int i = 0; i < n; ++i) {
                    int v = KV(i);
                    double z = input.Heights[i];
                    // the lowest index wins (decision D11): Representative is the lowest index of the vertex
                    if (k.Representative[v] == i) { heights[v] = z; set[v] = true; }
                }
                for (int i = 0; i < n; ++i) {
                    int v = KV(i);
                    if (k.Representative[v] != i && input.Heights[i] != heights[v])
                        diagnostics.Add("point " + i + " coincides with point " + k.Representative[v] + " but has another height; the lower index wins");
                }
            }

            /// <summary>
            /// The height of a crossing (Q9, D11): linear along the input segment with the lower index of the two that cross, between
            /// the heights of its input end points; independent of the insertion order. A diagnostic if the other segment disagrees.
            /// </summary>
            void SetCrossingHeight(int v, Piece piece, DelaunayKernel2.ConstraintSourceSlice c)
            {
                if (heights == null) return;
                if (v >= heights.Length) Array.Resize(ref heights, Math.Max(v + 1, 2 * heights.Length));
                int sa = piece.Sources == null ? piece.SingleSource : MinOf(piece.Sources);
                int sc = MinOf(c);
                double za = Along(v, sources[sa]), zc = Along(v, sources[sc]);
                heights[v] = sa <= sc ? za : zc;
                if (za != zc) diagnostics.Add("a crossing at (" + k.Pts[v].x.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ", "
                    + k.Pts[v].y.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ") lies on two constraints with different heights; the one given first wins");
            }

            static int MinOf(List<int> list)
            {
                int m = list[0];
                for (int i = 1; i < list.Count; ++i) if (list[i] < m) m = list[i];
                return m;
            }

            static int MinOf(DelaunayKernel2.ConstraintSourceSlice list)
            {
                int m = list[0];
                int c = list.Count;
                for (int i = 1; i < c; ++i) if (list[i] < m) m = list[i];
                return m;
            }

            double Along(int v, Source q)
            {
                if (q.VA < 0 || q.VB < 0) return 0;
                double dx = q.BX - q.AX, dy = q.BY - q.AY, l2 = dx * dx + dy * dy;
                var pv = k.Pts[v];
                double t = l2 > 0 ? ((pv.x - q.AX) * dx + (pv.y - q.AY) * dy) / l2 : 0;
                t = Math.Max(0, Math.Min(1, t));
                return heights[q.VA] + t * (heights[q.VB] - heights[q.VA]);
            }

            // the constrained triangulation before refinement, for the heights of Steiner points (Q9)
            int[] refV, refH;
            double[] refX, refY, refZ;

            int refHint = -1;

            internal void SnapshotReference()
            {
                if (heights == null) return;
                refHint = -1;
                int slots = k.TriangleSlots;
                refV = new int[3 * slots]; Array.Copy(k.V, refV, refV.Length);
                refH = new int[3 * slots]; Array.Copy(k.H, refH, refH.Length);
                refX = new double[k.VertexCount]; refY = new double[k.VertexCount]; refZ = new double[k.VertexCount];
                for (int v = 0; v < k.VertexCount; ++v) {
                    if (v == k.Infinite) continue;
                    var pv = k.Pts[v];
                    refX[v] = pv.x; refY[v] = pv.y; refZ[v] = v < heights.Length ? heights[v] : 0;
                }
            }

            /// <summary> the height of vertex v by linear interpolation on the reference triangulation (Q9) </summary>
            internal void SetHeightOnReference(int v)
            {
                if (heights == null || refV == null) return;
                if (v >= heights.Length) Array.Resize(ref heights, Math.Max(v + 1, 2 * heights.Length));
                var p = k.Point(v);
                int slots = refV.Length / 3, t = -1;
                bool Solid(int s0) => refV[3 * s0] != k.Infinite && refV[3 * s0 + 1] != k.Infinite && refV[3 * s0 + 2] != k.Infinite;
                Vector2d R(int i) => new Vector2d(refX[refV[i]], refY[refV[i]]);
                // from the triangle the last point was found in (refinement inserts near where it inserted before)
                if (refHint >= 0 && refHint < slots && Solid(refHint)) t = refHint;
                for (int s0 = 0; s0 < slots && t < 0; ++s0) if (Solid(s0)) t = s0;
                if (t < 0) return;
                // a visibility walk on a constrained triangulation that need not be Delaunay: the first edge tried is chosen by a
                // fixed pseudo-random sequence, so the walk cannot cycle for ever (a stochastic walk; review of M3); deterministic
                uint state = 2463534242u ^ (uint)v * 2654435761u;
                long guard = 8L * slots + 64;
                bool found = false;
                for (long step = 0; step < guard; ++step) {
                    state ^= state << 13; state ^= state >> 17; state ^= state << 5;
                    int start = (int)(state % 3), moved = -1;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + (start + j) % 3, f = 3 * t + (start + j + 1) % 3;
                        if (ExactPredicates.Orient2d(R(e), R(f), p) < 0) { moved = e; break; }
                    }
                    if (moved < 0) { found = true; break; }
                    int next = refH[moved] / 3;
                    if (!Solid(next)) { found = true; break; }   // outside the reference hull (a hull split rounded outwards): extrapolate
                    t = next;
                }
                if (!found) {
                    // (not expected) a scan for the containing triangle
                    for (int s0 = 0; s0 < slots; ++s0) {
                        if (!Solid(s0)) continue;
                        if (ExactPredicates.Orient2d(R(3 * s0), R(3 * s0 + 1), p) >= 0 && ExactPredicates.Orient2d(R(3 * s0 + 1), R(3 * s0 + 2), p) >= 0
                            && ExactPredicates.Orient2d(R(3 * s0 + 2), R(3 * s0), p) >= 0) { t = s0; break; }
                    }
                }
                refHint = t;
                int a = refV[3 * t], bb = refV[3 * t + 1], c = refV[3 * t + 2];
                double x0 = refX[a], y0 = refY[a], x1 = refX[bb] - x0, y1 = refY[bb] - y0, x2 = refX[c] - x0, y2 = refY[c] - y0;
                double det = x1 * y2 - y1 * x2, px = p.x - x0, py = p.y - y0;
                double l1 = (px * y2 - py * x2) / det, l2 = (x1 * py - y1 * px) / det;
                heights[v] = refZ[a] + l1 * (refZ[bb] - refZ[a]) + l2 * (refZ[c] - refZ[a]);
            }

            internal void SetHeight(int v, int u, int w)
            {
                if (heights == null) return;
                if (v >= heights.Length) Array.Resize(ref heights, Math.Max(v + 1, 2 * heights.Length));
                // linear along the piece u-w that v splits
                var pu = k.Pts[u]; var pw = k.Pts[w]; var pv = k.Pts[v];
                double dx = pw.x - pu.x, dy = pw.y - pu.y, l2 = dx * dx + dy * dy;
                double t = l2 > 0 ? ((pv.x - pu.x) * dx + (pv.y - pu.y) * dy) / l2 : 0;
                t = Math.Max(0, Math.Min(1, t));
                heights[v] = heights[u] + t * (heights[w] - heights[u]);
            }

            internal struct Piece
            {
                internal int U, W;
                /// <summary> used when <see cref="Sources"/> is null (the common single-source case; avoids a List allocation per piece) </summary>
                internal int SingleSource;
                internal List<int> Sources;
            }

            static List<int> CopyList(List<int> src)
            {
                int count = src.Count;
                var copy = new List<int>(count);
                for (int i = 0; i < count; ++i) copy.Add(src[i]);
                return copy;
            }

            ConstrainedTriangulation2Result InsertConstraints()
            {
                // the input constraints' ids (ConstrainedMesh2.SubsegmentSources): the segments, then the edges of the rings, then
                // those of the region rings, each in input order
                var rings = input.Rings;
                var regions = input.Regions;
                var segs = input.Segments;
                int ringCount = rings != null ? rings.Count : 0;
                int regionCount = regions != null ? regions.Count : 0;
                int segmentCount = segs != null ? segs.Count : 0;
                int estEdges = segmentCount;
                for (int r = 0; r < ringCount; ++r) estEdges += rings[r].Vertices.Length;
                for (int g = 0; g < regionCount; ++g) if (regions[g].Ring != null) estEdges += regions[g].Ring.Length;
                int preloadedCount = PreloadedSources != null ? PreloadedSources.Length : 0;
                if (sources.Capacity < estEdges + preloadedCount)
                    sources.Capacity = estEdges + preloadedCount;
                int nextRingEdge = segmentCount;
                // rings: outer and hole rings, then region rings, each with an id
                ringIsHole = new bool[ringCount + regionCount];
                for (int r = 0; r < ringCount; ++r) {
                    var ring = rings[r];
                    if (ring.Hole) { ringIsHole[r] = true; ++holeRings; } else ++outerRings;
                    var vs = ring.Vertices;
                    int vl = vs.Length;
                    for (int i = 0; i < vl; ++i) {
                        int a = vs[i], b = vs[i + 1 < vl ? i + 1 : 0];
                        sources.AddAttached(KV(a), KV(b), r, ring.Marker, ring.Locked, false, nextRingEdge++);
                    }
                }
                for (int g = 0; g < regionCount; ++g) {
                    var vs = regions[g].Ring;
                    if (vs == null) continue;
                    ++regionRings;
                    int vl = vs.Length;
                    for (int i = 0; i < vl; ++i) {
                        int a = vs[i], b = vs[i + 1 < vl ? i + 1 : 0];
                        sources.AddAttached(KV(a), KV(b), ringCount + g, 0, false, false, nextRingEdge++);
                    }
                }
                int preloadOffset = sources.Count;
                if (PreloadedSources != null) {
                    for (int i = 0; i < PreloadedSources.Length; ++i) {
                        var ps = PreloadedSources[i];
                        ps.Ring = -1;
                        ps.VA = ps.VA >= 0 && ps.VA < n ? KV(ps.VA) : -1;
                        ps.VB = ps.VB >= 0 && ps.VB < n ? KV(ps.VB) : -1;
                        sources.Add(ps);
                    }
                }
                int segSourceStart = sources.Count;
                if (segs != null) {
                    for (int si = 0; si < segmentCount; ++si) {
                        if (SegmentSourceIds != null && si < SegmentSourceIds.Count && SegmentSourceIds[si] != null)
                            continue;
                        var s = segs[si];
                        bool extraHull = si >= ExtraHullFrom;
                        // the snapped chains of the hull edges of a hull domain (QualityMesh2 on a grid): hull sources
                        bool hull = (si >= HullSegmentsFrom && si < HullSegmentsTo) || extraHull;
                        sources.AddAttached(KV(s.A), KV(s.B), -1, s.Marker, s.Locked, hull, extraHull ? -1 : si);
                    }
                }
                // Each crossing of two input segments makes at most one vertex, so more new vertices than pairs of sources mean the
                // rounded crossings feed on each other. Collinear overlaps can split k overlapping intervals on one line O(k^2) times
                // without creating vertices (#1400), while every split strictly shortens the piece (exact collinearity or Shortens).
                // So a runaway can occur only via repeated Cross calls without progress, or an unbounded run of splits without finishing
                // a piece (a LIFO split chain of a single piece visits each vertex at most once).
                // Because pending is a pure LIFO stack (InsertPiece, Split and Cross only Push onto it and never inspect it), streaming
                // each initial piece (in the order chosen below) and draining its splits/crossings before moving to the next initial piece executes
                // the exact same InsertPiece sequence without buffering O(estEdges) pieces in work and pending.
                long m = sources.Count, vertexLimit = m * (m - 1) / 2 + 2 * m + 1000, steps = 0;
                nodingCrosses = 0; nodingConsecutiveSplits = 0;
                var pending = new Stack<Piece>(16);
                ConstrainedTriangulation2Result Drain(Piece initial)
                {
                    pending.Push(initial);
                    while (pending.Count > 0) {
                        if ((++steps & 255) == 0) cancel.ThrowIfCancellationRequested();
                        long made = k.VertexCount - (k.N + 1);
                        long crossLimit = 64L * (m + n + made) + 100000;
                        long splitRunLimit = 2L * (n + made) + 1000;
                        if (made > vertexLimit || nodingCrosses > crossLimit || nodingConsecutiveSplits > splitRunLimit)
                            return Fail(Triangulation2FailureKind.NodingLimit, null, "noding did not settle: " + made + " vertices made in " + steps + " steps");
                        var piece = pending.Pop();
                        if (StallNodingModeForTests == 1) { ++nodingConsecutiveSplits; pending.Push(piece); continue; }
                        if (StallNodingModeForTests == 2) { ++nodingCrosses; nodingConsecutiveSplits = 0; pending.Push(piece); continue; }
                        var failure = InsertPiece(piece, pending);
                        if (failure != null) return failure;
                    }
                    return null;
                }
                // In input order until the insertions have crossed more edges than an ordinary input ever does; the rest then in random
                // order (#4024). A ring with long parallel sides in their order along it, eg a sheared comb, inserts every side into a
                // region that still holds all the points beyond it: n^2 / 8 crossed edges. In random order the expected number is
                // O(n log^2 k) for k segments that do not cross (Agarwal, Arge and Yi, Theorem 10 in J. R. Shewchuk, B. C. Brown, Fast
                // segment insertion and incremental construction of constrained Delaunay triangulations, 2015). The budget counts
                // edges, so every run switches at the same segment.
                crossedEdges = 0;
                LastSegmentsInRandomOrderOnThisThread = 0;
                List<Piece> rest = null;
                foreach (Piece initial in InitialPieces(preloadOffset, segSourceStart)) {
                    if (rest != null) { rest.Add(initial); continue; }
                    var failure = Drain(initial);
                    if (failure != null) return failure;
                    if (crossedEdges > CrossedEdgeBudget(m + n + k.VertexCount - (k.N + 1)))
                        rest = new List<Piece>();
                }
                if (rest != null) {
                    LastSegmentsInRandomOrderOnThisThread = rest.Count;
                    for (int i = rest.Count - 1; i >= 0; --i) {
                        int j = (int)(DelaunayKernel2.Mix((ulong)i) % (ulong)(i + 1));
                        Piece next = rest[j];
                        rest[j] = rest[i];
                        var failure = Drain(next);
                        if (failure != null) return failure;
                    }
                }
                LastCrossedEdgesOnThisThread = crossedEdges;
                return null;
            }

            /// <summary> the edges the insertions may cross before the remaining segments are inserted in random order; size: input
            /// points, segments and the vertices made so far </summary>
            internal static long CrossedEdgeBudget(long size) => CrossedEdgeBudgetForTests != 0 ? CrossedEdgeBudgetForTests : 200000 + 4 * size;

            long crossedEdges;      // (edges crossed by the walks of InsertPiece, also of those that ended in a split)

            /// <summary> tests only: another budget (0: the default; long.MaxValue: input order throughout; -1: random order after the first segment) </summary>
            [ThreadStatic] internal static long CrossedEdgeBudgetForTests;
            /// <summary> for tests: the edges crossed by the last run, and the segments it inserted in random order </summary>
            [ThreadStatic] internal static long LastCrossedEdgesOnThisThread;
            [ThreadStatic] internal static int LastSegmentsInRandomOrderOnThisThread;

            // the input constraints as pieces, in input order: the edges of the rings and region rings, then the segments (a preloaded source counts through the segments that name it)
            IEnumerable<Piece> InitialPieces(int preloadOffset, int segSourceStart)
            {
                var compact = sources.Items;
                for (int srcId = 0; srcId < preloadOffset; ++srcId) {
                    var cs = compact[srcId];
                    if (cs.VA != cs.VB)
                        yield return new Piece { U = cs.VA, W = cs.VB, SingleSource = srcId };
                }
                var segs = input.Segments;
                int segmentCount = segs != null ? segs.Count : 0;
                int segSrcId = segSourceStart;
                for (int si = 0; si < segmentCount; ++si) {
                    if (SegmentSourceIds != null && si < SegmentSourceIds.Count && SegmentSourceIds[si] != null) {
                        var s = segs[si];
                        int u = KV(s.A), w = KV(s.B);
                        if (u == w) continue;
                        var ids = SegmentSourceIds[si];
                        if (ids.Length == 1) {
                            yield return new Piece { U = u, W = w, SingleSource = preloadOffset + ids[0] };
                        } else {
                            var list = new List<int>(ids.Length);
                            for (int j = 0; j < ids.Length; ++j) list.Add(preloadOffset + ids[j]);
                            yield return new Piece { U = u, W = w, Sources = list };
                        }
                    } else {
                        int srcId = segSrcId++;
                        var cs = compact[srcId];
                        if (cs.VA != cs.VB)
                            yield return new Piece { U = cs.VA, W = cs.VB, SingleSource = srcId };
                    }
                }
            }

            /// <summary> for tests: the pieces this thread has walked from their other end (<see cref="DelaunayKernel2.IsHub"/>) </summary>
            [ThreadStatic] internal static long SegmentsFromTheOtherEndOnThisThread;

            long nodingCrosses, nodingConsecutiveSplits;
            /// <summary> tests only: 1 = simulate an endless split run, 2 = simulate endless crossings; verifies NodingLimit still stops runaways </summary>
            [ThreadStatic] internal static int StallNodingModeForTests;

            /// <summary> v is within the tolerance of the open segment u-w and of every source of the piece </summary>
            bool Near(int v, int u, int w, Piece piece)
            {
                if (!(scaledTolerance > 0)) return false;
                var pv = k.Pts[v]; var pu = k.Pts[u]; var pw = k.Pts[w];
                double px = pv.x, py = pv.y;
                if (!WithinTolerance(px, py, pu.x, pu.y, pw.x, pw.y)) return false;
                return NearSources(px, py, piece);
            }

            bool NearSources(double px, double py, Piece piece)
            {
                if (piece.Sources == null) {
                    sources.GetCoords(piece.SingleSource, out double ax, out double ay, out double bx, out double by);
                    return WithinTolerance(px, py, ax, ay, bx, by);
                }
                var src = piece.Sources;
                for (int i = 0; i < src.Count; ++i) {
                    sources.GetCoords(src[i], out double ax, out double ay, out double bx, out double by);
                    if (!WithinTolerance(px, py, ax, ay, bx, by)) return false;
                }
                return true;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            bool WithinPieceTolerance(double px, double py, double ux, double uy, double uwDx, double uwDy, double uwL2, double tol2)
            {
                double qx = Scaled(px - ux), qy = Scaled(py - uy);
                double t = (qx * uwDx + qy * uwDy) / uwL2;
                if (!(t > 0 && t < 1)) return false;
                double cx = t * uwDx - qx, cy = t * uwDy - qy;
                return cx * cx + cy * cy <= tol2;
            }

            /// <summary>
            /// splitting piece u-w at v (a vertex within the tolerance of it, not on it) leaves two pieces each strictly shorter than u-w:
            /// the condition for a tolerance split to make progress. Without it, two vertices within the tolerance of each other's piece,
            /// where refinement has made pieces about as short as the tolerance, split the piece at each other in turn for ever (the order
            /// along a piece is not reliable in doubles at that scale; found with ext/cdt/island at 32 and 34 degrees, constrained mode:
            /// NodingLimit "a segment split did not settle"). Squared lengths in scaled units: deterministic, so the length of the piece
            /// being inserted strictly decreases along every chain of such splits. All three tolerance splits (the existing edge, the
            /// start triangle, the walk) use it; the exact splits (a vertex on u-w) shorten anyway.
            /// </summary>
            bool Shortens(int v, int u, int w)
            {
                double uw = ScaledLen2(u, w);
                // strictly: the termination argument needs the length to decrease (with <= a part could be as long as u-w)
                return ScaledLen2(u, v) < uw && ScaledLen2(v, w) < uw;
            }

            double ScaledLen2(int a, int b)
            {
                var pa = k.Pts[a]; var pb = k.Pts[b];
                double dx = Scaled(pa.x - pb.x), dy = Scaled(pa.y - pb.y);
                return dx * dx + dy * dy;
            }

            /// <summary> vertices v and u are within the tolerance of each other </summary>
            bool NearPoint(int v, int u)
            {
                var pv = k.Pts[v]; var pu = k.Pts[u];
                double dx = Scaled(pv.x - pu.x), dy = Scaled(pv.y - pu.y);
                return dx * dx + dy * dy <= scaledTolerance * scaledTolerance;
            }

            int shift;
            double scaleFactor = 1.0;
            double scaledTolerance;

            // Exact IEEE-754 power-of-two scaling: multiplying any binary64 by a normal power of two 2^shift (-1022 <= shift <= 1023)
            // matches ExactPoint3.ScaleB(d, shift) bit-for-bit on all normals, subnormals, signed zeros, infinities, and NaNs.
            internal static double ScaleFactorForShift(int shift)
                => QualityMesh2.Refiner.Pow2OrZero(shift);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static double ScaleWithFactor(double d, int shift, double scaleFactor)
                => scaleFactor != 0.0 ? d * scaleFactor : ExactPoint3.ScaleB(d, shift);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            double Scaled(double d) => ScaleWithFactor(d, shift, scaleFactor);

            /// <summary> squared distance of p to segment a-b in scaled units; inside: the projection falls in the open segment </summary>
            double ScaledDist2(double px, double py, double ax, double ay, double bx, double by, out bool inside)
            {
                double dx = Scaled(bx - ax), dy = Scaled(by - ay), qx = Scaled(px - ax), qy = Scaled(py - ay);
                double l2 = dx * dx + dy * dy;
                inside = false;
                if (!(l2 > 0)) return qx * qx + qy * qy;
                double t = (qx * dx + qy * dy) / l2;
                inside = t > 0 && t < 1;
                t = Math.Max(0, Math.Min(1, t));
                double cx = t * dx - qx, cy = t * dy - qy;
                return cx * cx + cy * cy;
            }

            /// <summary> an end of one closed segment lies within the automatic tolerance of the other closed segment (in scaled units,
            /// as InsertPiece and MergeNearPoints decide): the two chains share a vertex there, at that end (returned) </summary>
            internal bool EndWithinTolerance(Source s, Source o, out Vector2d end)
            {
                end = default(Vector2d);
                if (!(scaledTolerance > 0)) return false;
                double t2 = scaledTolerance * scaledTolerance;
                if (ScaledDist2(s.AX, s.AY, o.AX, o.AY, o.BX, o.BY, out _) <= t2) { end = new Vector2d(s.AX, s.AY); return true; }
                if (ScaledDist2(s.BX, s.BY, o.AX, o.AY, o.BX, o.BY, out _) <= t2) { end = new Vector2d(s.BX, s.BY); return true; }
                if (ScaledDist2(o.AX, o.AY, s.AX, s.AY, s.BX, s.BY, out _) <= t2) { end = new Vector2d(o.AX, o.AY); return true; }
                if (ScaledDist2(o.BX, o.BY, s.AX, s.AY, s.BX, s.BY, out _) <= t2) { end = new Vector2d(o.BX, o.BY); return true; }
                return false;
            }

            bool WithinTolerance(double px, double py, double ax, double ay, double bx, double by)
            {
                double d2 = ScaledDist2(px, py, ax, ay, bx, by, out bool inside);
                return inside && d2 <= scaledTolerance * scaledTolerance;
            }

            void Split(int v, Piece piece, Stack<Piece> pending)
            {
                ++nodingConsecutiveSplits;
                if (piece.Sources == null) {
                    pending.Push(new Piece { U = v, W = piece.W, SingleSource = piece.SingleSource });
                    pending.Push(new Piece { U = piece.U, W = v, SingleSource = piece.SingleSource });
                } else {
                    pending.Push(new Piece { U = v, W = piece.W, Sources = piece.Sources });
                    pending.Push(new Piece { U = piece.U, W = v, Sources = CopyList(piece.Sources) });
                }
            }

            [MethodImpl(JitHints.Optimize)]
            internal ConstrainedTriangulation2Result InsertPiece(Piece piece, Stack<Piece> pending)
            {
                int u = piece.U, w = piece.W;
                if (u == w) { nodingConsecutiveSplits = 0; return null; }
                // the edge or the first triangle is found by going round u: start at the other end when this one has very many edges
                // and that one has not, or n segments from one point take time n^2 (#4069)
                if (k.IsHub(u) && !k.IsHub(w)) {
                    piece.U = w; piece.W = u;
                    u = piece.U; w = piece.W;
                    ++SegmentsFromTheOtherEndOnThisThread;
                }
                int existing = k.FindEdge(u, w);
                if (existing >= 0) {
                    if (k.Seg[existing] < 0) {
                        // a vertex within the tolerance of the piece becomes a vertex of it (O11) also when the edge exists already: such
                        // a vertex is the apex of a triangle at the edge (anything that close to the edge is in that triangle). Found with
                        // the corpus run (delaunator's issue43: points 5e-15 inside a hull edge, which refinement then split towards
                        // them down to the last bit)
                        for (int si = 0; si < 2; ++si) {
                            int side = si == 0 ? existing : k.H[existing];
                            int apex = k.V[Next(Next(side))];
                            // (not one within the tolerance of an end: in a cluster of such points the order along the piece is not
                            // reliable in doubles, and splits could go back and forth)
                            if (apex != k.Infinite && Near(apex, u, w, piece) && !NearPoint(apex, u) && !NearPoint(apex, w) && Shortens(apex, u, w)) { Split(apex, piece, pending); return null; }
                        }
                        k.SetConstraint(existing, piece.Sources == null ? k.NewConstraint(piece.SingleSource) : k.NewConstraint(piece.Sources));
                    }
                    else {
                        // a union: one input segment covers each piece once, so a source already there is the same piece again
                        // (re-inserted by a split), not a second cover; appending it made the lists grow without bound (found with M3)
                        int seg = k.Seg[existing];
                        if (piece.Sources == null) {
                            k.AddConstraintSource(seg, piece.SingleSource);
                        } else {
                            var ps = piece.Sources;
                            for (int i = 0; i < ps.Count; ++i) k.AddConstraintSource(seg, ps[i]);
                        }
                    }
                    nodingConsecutiveSplits = 0;
                    return null;
                }
                // the triangle at u whose wedge holds the direction to w; consecutive real CCW star triangles share spoke b_i == a_{i+1}
                var V = k.V; var H = k.H; var Seg = k.Seg; var Pts = k.Pts;
                int inf = k.Infinite;
                var pu = Pts[u]; var pw = Pts[w];
                int h = -1;
                int start = k.LeavingEdge(u);
                if (start >= 0) {
                    int e = start;
                    bool hasPrev = false;
                    int prevO = 0;
                    #if DEBUG
                    int prevV = -1;
                    #endif
                    do {
                        int t = (int)((uint)e / 3u), tb = 3 * t, r = e - tb;
                        int e1 = r == 2 ? tb : e + 1;
                        int e2 = r == 0 ? tb + 2 : e - 1;
                        int nextE = H[e2];
                        int a = V[e1], b = V[e2];
                        if ((u == inf) | (a == inf) | (b == inf)) {
                            hasPrev = false;
                        } else {
                            int oa;
                            if (hasPrev) {
                                #if DEBUG
                                Debug.Assert(a == prevV);
                                #endif
                                oa = prevO;
                            } else {
                                oa = ExactPredicates.Orient2d(pu, pw, Pts[a]);
                            }
                            int ob = ExactPredicates.Orient2d(pu, pw, Pts[b]);
                            if (oa == 0 && Ahead(pu, pw, Pts[a])) { Split(a, piece, pending); return null; }
                            if (ob == 0 && Ahead(pu, pw, Pts[b])) { Split(b, piece, pending); return null; }
                            if (oa < 0 && ob > 0) { h = e1; break; }
                            prevO = ob;
                            hasPrev = true;
                            #if DEBUG
                            prevV = b;
                            #endif
                        }
                        e = nextE;
                    } while (e != start);
                }
                if (h < 0) throw new InvalidOperationException("ConstrainedDelaunayMesh2: no triangle at a segment's end point");
                double uwDx = 0, uwDy = 0, uwL2 = 0, tol2 = 0;
                bool checkTol = false;
                if (scaledTolerance > 0) {
                    uwDx = Scaled(pw.x - pu.x);
                    uwDy = Scaled(pw.y - pu.y);
                    uwL2 = uwDx * uwDx + uwDy * uwDy;
                    tol2 = scaledTolerance * scaledTolerance;
                    checkTol = uwL2 > 0;
                }
                if (checkTol) {
                    int ht = (int)((uint)h / 3u), htb = 3 * ht;
                    int h1 = h - htb == 2 ? htb : h + 1;
                    int a = V[h], b = V[h1];
                    // (the tolerance splits here and in the walk shorten too, as in the existing-edge case: otherwise u-v and v-w could
                    // bring back u-w by the same mutual nearness; the exact splits, collinear or ov == 0, need no such guard)
                    var pa = Pts[a];
                    if (WithinPieceTolerance(pa.x, pa.y, pu.x, pu.y, uwDx, uwDy, uwL2, tol2) && NearSources(pa.x, pa.y, piece) && Shortens(a, u, w)) { Split(a, piece, pending); return null; }
                    var pb = Pts[b];
                    if (WithinPieceTolerance(pb.x, pb.y, pu.x, pu.y, uwDx, uwDy, uwL2, tol2) && NearSources(pb.x, pb.y, piece) && Shortens(b, u, w)) { Split(b, piece, pending); return null; }
                }
                var crossed = crossedHalfEdges;
                crossed.Clear();
                while (true) {
                    if (Seg[h] >= 0) { crossedEdges += crossed.Count; return Cross(piece, h, pending); }
                    crossed.Add(h);
                    int g = H[h];
                    int gt = (int)((uint)g / 3u), gtb = 3 * gt, gr = g - gtb;
                    int g1 = gr == 2 ? gtb : g + 1;
                    int g2 = gr == 0 ? gtb + 2 : g - 1;
                    int v = V[g2];
                    if (v == w) break;
                    var pv = Pts[v];
                    int ov = ExactPredicates.Orient2d(pu, pw, pv);
                    if (ov == 0 || (checkTol && WithinPieceTolerance(pv.x, pv.y, pu.x, pu.y, uwDx, uwDy, uwL2, tol2) && NearSources(pv.x, pv.y, piece) && Shortens(v, u, w))) {
                        crossedEdges += crossed.Count;
                        Split(v, piece, pending);
                        return null;
                    }
                    h = ov > 0 ? g1 : g2;
                }
                crossedEdges += crossed.Count;
                int edge = k.RecoverEdge(u, w, crossed);
                k.SetConstraint(edge, piece.Sources == null ? k.NewConstraint(piece.SingleSource) : k.NewConstraint(piece.Sources));
                nodingConsecutiveSplits = 0;
                return null;
            }

            readonly List<int> crossedHalfEdges = new List<int>();

            static int Next(int e) => e % 3 == 2 ? e - 2 : e + 1;

            /// <summary> a, collinear with u-w, lies on the side of u towards w (exact: coordinate comparisons) </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool Ahead(Vector2d pu, Vector2d pw, Vector2d pa)
            {
                if (pw.x != pu.x) return (pw.x > pu.x) == (pa.x > pu.x) && pa.x != pu.x;
                return (pw.y > pu.y) == (pa.y > pu.y) && pa.y != pu.y;
            }

            /// <summary> for tests &amp; profiling: crossing calls, exact BigInteger fallbacks, and flag to force the exact path </summary>
            internal long WorkIntersectionCalls, WorkIntersectionFallbacks;
            internal bool ForceIntersectionFallback, DisableCrossHintForTests;
            internal uint WalkStateSeedForTests;

            /// <summary> the piece crosses the constrained edge of half-edge h: split both at the rounded crossing </summary>
            ConstrainedTriangulation2Result Cross(Piece piece, int h, Stack<Piece> pending)
            {
                ++nodingCrosses;
                nodingConsecutiveSplits = 0;
                int u = piece.U, w = piece.W, r = k.V[h], l = k.V[Next(h)];
                ++WorkIntersectionCalls;
                Vector2d pa = k.Point(u), pb = k.Point(w), pc = k.Point(r), pd = k.Point(l);
                Vector2d x;
                if (ForceIntersectionFallback || !TryIntersectionFast(pa, pb, pc, pd, out x)) {
                    ++WorkIntersectionFallbacks;
                    x = IntersectionExact(pa, pb, pc, pd);
                }
                if (!resolve) return Fail(Triangulation2FailureKind.CrossingConstraints, x, "constraints cross and ResolveCrossings is off");
                var other = k.Sources[k.Seg[h]];
                int before = k.VertexCount, p;
                // At a vertex with very many edges x splits r-l where it is, and both halves stay constrained. Taking the constraint off
                // first and recovering the halves afterwards costs as many flips and crossed edges as r-l is non-Delaunay: n of each
                // for each of n lines from one point that another segment crosses (#4141). Elsewhere that costs little, and the old
                // way is kept: with vertices within the tolerance of a half, the two ways can end in different meshes
                bool inPlace = !UnconstrainBeforeSplitForTests && (k.IsHub(r) || k.IsHub(l))
                    && k.CanSplitEdgeAt(h, x.x, x.y) && ClearOfTheLine(h, r, l) && NearVertexInTriangle(x, h / 3, piece, other) < 0;
                if (inPlace) {
                    p = k.InsertPointLocated(x.x, x.y, h / 3, h);
                    ++CrossingsSplitInPlaceOnThisThread;
                } else {
                    other = k.UnconstrainSlice(h);
                    // without its constraint the edge r-l may not be Delaunay: restore that before inserting, since Lawson's insertion
                    // assumes a constrained Delaunay triangulation (review of M2: a non-Delaunay edge survived otherwise)
                    k.RestoreDelaunayEdge(h);
                    // Locate x once starting from the triangle h / 3 just unconstrained, canonicalizing interior shared edges to
                    // min(e, H[e]) so neither NearVertexInTriangle nor SplitEdge depends on hint or walkState (owner decision 2026-12-07).
                    int startHint = DisableCrossHintForTests ? -1 : h / 3;
                    int located = k.LocatePointFromCanonical(x.x, x.y, startHint, out int exact, out int onEdge);
                    // a vertex within the tolerance of the crossing and of every source of both pieces takes its place (O11): three segments
                    // through one point that is not a double would otherwise leave a triangle a few ulps wide (found with M3)
                    p = exact >= 0 ? exact : NearVertexInTriangle(x, located, piece, other);
                    if (p < 0) p = k.InsertPointLocated(x.x, x.y, located, onEdge);
                }
                if (k.VertexCount > before) SetCrossingHeight(p, piece, other);
                if (other.Count == 1) {
                    int o0 = other[0];
                    pending.Push(new Piece { U = r, W = p, SingleSource = o0 });
                    pending.Push(new Piece { U = p, W = l, SingleSource = o0 });
                } else {
                    var otherList = other.ToList();
                    pending.Push(new Piece { U = r, W = p, Sources = otherList });
                    pending.Push(new Piece { U = p, W = l, Sources = CopyList(otherList) });
                }
                if (piece.Sources == null) {
                    pending.Push(new Piece { U = p, W = w, SingleSource = piece.SingleSource });
                    pending.Push(new Piece { U = u, W = p, SingleSource = piece.SingleSource });
                } else {
                    pending.Push(new Piece { U = p, W = w, Sources = piece.Sources });
                    pending.Push(new Piece { U = u, W = p, Sources = CopyList(piece.Sources) });
                }
                return null;
            }

            /// <summary>
            /// both vertices across the edge h = r-l (no ghosts: <see cref="DelaunayKernel2.CanSplitEdgeAt"/>) are far from its line: nothing lies along the edge within reach of the tolerance,
            /// which then has no part in how the crossing is inserted
            /// </summary>
            bool ClearOfTheLine(int h, int r, int l)
            {
                var pr = k.Pts[r]; var pl = k.Pts[l];
                double dx = Scaled(pl.x - pr.x), dy = Scaled(pl.y - pr.y), limit = 1024 * scaledTolerance;
                for (int side = 0; side < 2; ++side) {
                    int apex = k.V[Next(Next(side == 0 ? h : k.H[h]))];
                    var pa = k.Pts[apex];
                    double c = dx * Scaled(pa.y - pr.y) - dy * Scaled(pa.x - pr.x);
                    if (c * c <= limit * limit * (dx * dx + dy * dy)) return false;
                }
                return true;
            }

            /// <summary> tests only: take the constraint off every crossed edge before the crossing is inserted </summary>
            [ThreadStatic] internal static bool UnconstrainBeforeSplitForTests;
            /// <summary> for tests: the crossed edges this thread has split in place </summary>
            [ThreadStatic] internal static long CrossingsSplitInPlaceOnThisThread;

            int NearVertexInTriangle(Vector2d x, int t, Piece piece, DelaunayKernel2.ConstraintSourceSlice c)
            {
                if (!(scaledTolerance > 0)) return -1;
                double tol2 = scaledTolerance * scaledTolerance;
                int best = -1; double bestD = double.MaxValue;
                // the corners of the containing triangle and of its neighbours (t checked first to match exact tie-break order)
                for (int pass = 0; pass < 4; ++pass) {
                    int s0 = pass == 0 ? t : k.H[3 * t + (pass - 1)] / 3;
                    for (int i = 0; i < 3; ++i) {
                        int v = k.V[3 * s0 + i];
                        if (v == k.Infinite) continue;
                        var pv = k.Pts[v];
                        double vx = pv.x, vy = pv.y;
                        double dx = Scaled(vx - x.x), dy = Scaled(vy - x.y), d = dx * dx + dy * dy;
                        if (d > tol2 || d >= bestD) continue;
                        bool all = true;
                        if (piece.Sources == null) {
                            sources.GetCoords(piece.SingleSource, out double ax, out double ay, out double bx, out double by);
                            if (ScaledDist2(vx, vy, ax, ay, bx, by, out _) > tol2) all = false;
                        } else {
                            var a = piece.Sources;
                            for (int ai = 0; ai < a.Count; ++ai) {
                                sources.GetCoords(a[ai], out double ax, out double ay, out double bx, out double by);
                                if (ScaledDist2(vx, vy, ax, ay, bx, by, out _) > tol2) { all = false; break; }
                            }
                        }
                        if (all) {
                            int cc = c.Count;
                            for (int ci = 0; ci < cc; ++ci) {
                                sources.GetCoords(c[ci], out double ax, out double ay, out double bx, out double by);
                                if (ScaledDist2(vx, vy, ax, ay, bx, by, out _) > tol2) { all = false; break; }
                            }
                        }
                        if (all) { best = v; bestD = d; }
                    }
                }
                return best;
            }

            /// <summary>
            /// The crossing of segments a-b and c-d (not parallel), computed exactly and rounded to a double point.
            /// Uses a certified double-word filter (<see cref="TryIntersectionFast"/>; docs/internal/design/CDT_M2_INTERSECTION_FILTER.md)
            /// and falls back to <see cref="IntersectionExact"/> (<see cref="BigInteger"/> + <see cref="RatioToDouble"/>) whenever
            /// the rounding cannot be certified. Output is bit-identical to <see cref="IntersectionExact"/> on every input.
            /// </summary>
            internal static Vector2d Intersection(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                return TryIntersectionFast(a, b, c, d, out Vector2d fast) ? fast : IntersectionExact(a, b, c, d);
            }

            /// <summary>
            /// Certified double-word fast path for <see cref="Intersection"/> (no FMA, no float, zero allocations).
            /// Returns true only when both coordinates are certified by <see cref="DoubleWord.RoundsTo"/> to equal
            /// <see cref="RatioToDouble"/> bit-for-bit (docs/internal/design/CDT_M2_INTERSECTION_FILTER.md).
            /// </summary>
            internal static bool TryIntersectionFast(Vector2d a, Vector2d b, Vector2d c, Vector2d d, out Vector2d result)
            {
                DoubleWord abx = DoubleWord.Diff(b.x, a.x);
                DoubleWord aby = DoubleWord.Diff(b.y, a.y);
                DoubleWord cdx = DoubleWord.Diff(d.x, c.x);
                DoubleWord cdy = DoubleWord.Diff(d.y, c.y);
                DoubleWord den = abx * cdy - aby * cdx;
                DoubleWord acx = DoubleWord.Diff(c.x, a.x);
                DoubleWord acy = DoubleWord.Diff(c.y, a.y);
                DoubleWord num = acx * cdy - acy * cdx;
                DoubleWord t = DoubleWord.Div(num, den);
                if (!t.IsValid) { result = default(Vector2d); return false; }
                DoubleWord x = DoubleWord.Of(a.x) + t * abx;
                DoubleWord y = DoubleWord.Of(a.y) + t * aby;
                if (x.RoundsTo(out double rx) && y.RoundsTo(out double ry)) {
                    result = new Vector2d(rx, ry);
                    return true;
                }
                result = default(Vector2d);
                return false;
            }

            /// <summary>
            /// Exact BigInteger fallback for <see cref="Intersection"/>: every double is an integer times a power of two,
            /// so with a common exponent the crossing is a ratio of integers rounded via <see cref="RatioToDouble"/>.
            /// </summary>
            internal static Vector2d IntersectionExact(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                ExactPoint3.Decompose(a.x, out var m0, out int e0);
                ExactPoint3.Decompose(a.y, out var m1, out int e1);
                ExactPoint3.Decompose(b.x, out var m2, out int e2);
                ExactPoint3.Decompose(b.y, out var m3, out int e3);
                ExactPoint3.Decompose(c.x, out var m4, out int e4);
                ExactPoint3.Decompose(c.y, out var m5, out int e5);
                ExactPoint3.Decompose(d.x, out var m6, out int e6);
                ExactPoint3.Decompose(d.y, out var m7, out int e7);
                int emin = int.MaxValue;
                if (!m0.IsZero && e0 < emin) emin = e0;
                if (!m1.IsZero && e1 < emin) emin = e1;
                if (!m2.IsZero && e2 < emin) emin = e2;
                if (!m3.IsZero && e3 < emin) emin = e3;
                if (!m4.IsZero && e4 < emin) emin = e4;
                if (!m5.IsZero && e5 < emin) emin = e5;
                if (!m6.IsZero && e6 < emin) emin = e6;
                if (!m7.IsZero && e7 < emin) emin = e7;
                if (emin == int.MaxValue) emin = 0;
                BigInteger ax = m0.IsZero ? BigInteger.Zero : m0 << (e0 - emin);
                BigInteger ay = m1.IsZero ? BigInteger.Zero : m1 << (e1 - emin);
                BigInteger bx = m2.IsZero ? BigInteger.Zero : m2 << (e2 - emin);
                BigInteger by = m3.IsZero ? BigInteger.Zero : m3 << (e3 - emin);
                BigInteger cx = m4.IsZero ? BigInteger.Zero : m4 << (e4 - emin);
                BigInteger cy = m5.IsZero ? BigInteger.Zero : m5 << (e5 - emin);
                BigInteger dx = m6.IsZero ? BigInteger.Zero : m6 << (e6 - emin);
                BigInteger dy = m7.IsZero ? BigInteger.Zero : m7 << (e7 - emin);
                // t = cross(c - a, d - c) / cross(b - a, d - c)
                BigInteger den = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx);
                BigInteger num = (cx - ax) * (dy - cy) - (cy - ay) * (dx - cx);
                if (den.Sign < 0) { den = -den; num = -num; }
                BigInteger xn = ax * den + num * (bx - ax), yn = ay * den + num * (by - ay);
                return new Vector2d(RatioToDouble(xn, den, emin), RatioToDouble(yn, den, emin));
            }

            /// <summary>
            /// num / den * 2^scale (den > 0) rounded to nearest, ties to even, in integer arithmetic only: no conversion of a large
            /// BigInteger to double, whose rounding may differ between runtimes. Below the normal range a second rounding to the
            /// subnormal grid follows: the result is then within one unit in the last place, not always the nearest.
            /// </summary>
            internal static double RatioToDouble(BigInteger num, BigInteger den, int scale)
            {
                if (num.IsZero) return 0;
                bool negative = num.Sign < 0;
                if (negative) num = -num;
                long shift = 55 - (ExactPoint3.BitLength(num) - ExactPoint3.BitLength(den));
                BigInteger q = shift >= 0 ? BigInteger.DivRem(num << (int)shift, den, out BigInteger rem) : BigInteger.DivRem(num, den << (int)-shift, out rem);
                // q has 55 or 56 bits; keep 53, round with the dropped bits and the remainder as sticky
                int drop = (int)ExactPoint3.BitLength(q) - 53;
                BigInteger kept = q >> drop, dropped = q - (kept << drop), half = BigInteger.One << (drop - 1);
                int c = dropped.CompareTo(half);
                if (c > 0 || (c == 0 && !rem.IsZero) || (c == 0 && !kept.IsEven)) kept += 1;
                double mantissa = (double)(long)kept;   // exact: at most 2^53
                double r = ExactPoint3.ScaleB(mantissa, (int)(scale - shift + drop));
                return negative ? -r : r;
            }

            // ------------------------------------------------------------ domain, labels, output

            // Domain membership from scratch, by ring parity (D5): per triangle slot the interned set of rings it lies inside of
            // (each ring by the even-odd rule), and per set whether it is in the domain: the innermost ring of the set decides by its
            // role (owner decision of 2026-11-01: islands in lakes are meshed, a hole in a hole stays removed). Ring r is inside ring
            // q when every triangle inside r is inside q, read off the sets of the real triangles; the innermost ring of a set is
            // inside all the others. Rings that overlap without nesting have none: the latest ring of the set decides, reported in
            // overlaps.

            static readonly int[] EmptyInts = new int[0];

            sealed class IntArrayComparer : IEqualityComparer<int[]>
            {
                internal static readonly IntArrayComparer Instance = new IntArrayComparer();
                public bool Equals(int[] a, int[] b)
                {
                    if (ReferenceEquals(a, b)) return true;
                    if (a == null || b == null || a.Length != b.Length) return false;
                    for (int i = 0; i < a.Length; ++i) if (a[i] != b[i]) return false;
                    return true;
                }
                public int GetHashCode(int[] a)
                {
                    if (a == null) return 0;
                    unchecked {
                        uint h = 2166136261u;
                        for (int i = 0; i < a.Length; ++i) h = (h ^ (uint)a[i]) * 16777619u;
                        return (int)h;
                    }
                }
            }

            internal void RingParity(out int[] state, out List<int> setSingle, out List<int[]> setMulti, out bool[] inside, out List<int[]> overlaps)
            {
                int slots = k.TriangleSlots;
                int baseRings = input.Rings != null ? input.Rings.Count : 0;
                if (baseRings == 0 && regionRings == 0) {
                    state = new int[slots];
                    setSingle = new List<int>(1) { -1 };
                    setMulti = null;
                    inside = new[] { !OuterRingsCollapsed };
                    overlaps = new List<int[]>();
                    return;
                }
                int totalRings = ringIsHole != null ? ringIsHole.Length : baseRings;

                // per constraint: the rings it toggles (odd multiplicity), inline for 0/1/2 rings (zero per-edge int[] allocations)
                // togA[c] == -1: empty; togA[c] >= 0 && togB[c] == -1: { togA[c] }; togA[c] >= 0 && togB[c] >= 0: { togA[c], togB[c] } sorted;
                // togA[c] == -2: multiToggles[-togB[c] - 2] (length >= 3, sorted)
                int segCount = k.Sources.Count;
                var togA = new int[segCount];
                var togB = new int[segCount];
                List<int[]> multiToggles = null;
                List<int> scratch = null, oddBuf = null;
                var compactSources = sources.Items;
                for (int c = 0; c < segCount; ++c) {
                    var srcs = k.Sources[c];
                    int sc = srcs.Count;
                    if (sc == 0) { togA[c] = -1; togB[c] = -1; continue; }
                    if (sc == 1) {
                        int r0 = compactSources[srcs[0]].Ring;
                        togA[c] = r0; togB[c] = -1;
                        continue;
                    }
                    if (sc == 2) {
                        int r0 = compactSources[srcs[0]].Ring, r1 = compactSources[srcs[1]].Ring;
                        if (r0 < 0) { togA[c] = r1; togB[c] = -1; }
                        else if (r1 < 0) { togA[c] = r0; togB[c] = -1; }
                        else if (r0 == r1) { togA[c] = -1; togB[c] = -1; }
                        else if (r0 < r1) { togA[c] = r0; togB[c] = r1; }
                        else { togA[c] = r1; togB[c] = r0; }
                        continue;
                    }
                    if (scratch == null) { scratch = new List<int>(sc); oddBuf = new List<int>(sc); }
                    scratch.Clear();
                    for (int si = 0; si < sc; ++si) {
                        int ring = compactSources[srcs[si]].Ring;
                        if (ring >= 0) scratch.Add(ring);
                    }
                    if (scratch.Count == 0) { togA[c] = -1; togB[c] = -1; continue; }
                    if (scratch.Count == 1) { togA[c] = scratch[0]; togB[c] = -1; continue; }
                    scratch.Sort();
                    oddBuf.Clear();
                    for (int i = 0; i < scratch.Count; ) {
                        int r = scratch[i], j = i + 1;
                        while (j < scratch.Count && scratch[j] == r) ++j;
                        if (((j - i) & 1) == 1) oddBuf.Add(r);
                        i = j;
                    }
                    if (oddBuf.Count == 0) { togA[c] = -1; togB[c] = -1; }
                    else if (oddBuf.Count == 1) { togA[c] = oddBuf[0]; togB[c] = -1; }
                    else if (oddBuf.Count == 2) { togA[c] = oddBuf[0]; togB[c] = oddBuf[1]; }
                    else {
                        if (multiToggles == null) multiToggles = new List<int[]>();
                        int mi = multiToggles.Count;
                        multiToggles.Add(oddBuf.ToArray());
                        togA[c] = -2;
                        togB[c] = -(mi + 2);
                    }
                }

                // the rings each triangle lies inside of (odd parity), by a breadth-first search from the outside; sets are interned:
                // setSingle[si] == -1: empty; >= 0: singleton { setSingle[si] }; <= -2: multi-ring set setMulti[-setSingle[si] - 2] (length >= 2)
                var setSingleLocal = new List<int>(Math.Min(totalRings + 1, 16)) { -1 };
                List<int[]> setMultiLocal = null;
                var singleSetId = new int[totalRings];
                for (int r = 0; r < totalRings; ++r) singleSetId[r] = -1;
                Dictionary<int[], int> multiIndex = null;
                int InternSingle(int r)
                {
                    int id = singleSetId[r];
                    if (id >= 0) return id;
                    id = setSingleLocal.Count;
                    setSingleLocal.Add(r);
                    singleSetId[r] = id;
                    return id;
                }
                int InternMulti(int[] set)
                {
                    if (multiIndex == null) multiIndex = new Dictionary<int[], int>(IntArrayComparer.Instance);
                    if (!multiIndex.TryGetValue(set, out int id)) {
                        if (setMultiLocal == null) setMultiLocal = new List<int[]>();
                        int mi = setMultiLocal.Count;
                        setMultiLocal.Add(set);
                        id = setSingleLocal.Count;
                        setSingleLocal.Add(-(mi + 2));
                        multiIndex.Add(set, id);
                    }
                    return id;
                }

                state = new int[slots];
                for (int t = 0; t < slots; ++t) state[t] = -1;
                var queue = new Queue<int>();
                for (int t = 0; t < slots; ++t) if (k.IsGhost(t)) { state[t] = 0; queue.Enqueue(t); }
                Dictionary<long, int> xorCache = null;
                List<int> xorBuf = null;
                var curTmp = new int[1];
                var togTmp1 = new int[1];
                var togTmp2 = new int[2];
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    int st = state[t];
                    int curS = setSingleLocal[st];
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j, t2 = k.H[e] / 3;
                        if (state[t2] >= 0) continue;
                        int c = k.Seg[e];
                        int ta = c < 0 ? -1 : togA[c];
                        if (ta == -1) {
                            state[t2] = st;
                        } else {
                            int tb = togB[c];
                            int s2;
                            if (curS == -1 && ta >= 0 && tb == -1) s2 = InternSingle(ta);
                            else if (curS >= 0 && ta >= 0 && tb == -1 && curS == ta) s2 = 0;
                            else if (curS >= 0 && ta >= 0 && tb >= 0 && curS == ta) s2 = InternSingle(tb);
                            else if (curS >= 0 && ta >= 0 && tb >= 0 && curS == tb) s2 = InternSingle(ta);
                            else {
                                if (xorCache == null) xorCache = new Dictionary<long, int>(PairKeys.Comparer);
                                long key = ((long)st << 32) | (uint)c;
                                if (!xorCache.TryGetValue(key, out s2)) {
                                    int[] curArr;
                                    if (curS == -1) curArr = EmptyInts;
                                    else if (curS >= 0) { curTmp[0] = curS; curArr = curTmp; }
                                    else curArr = setMultiLocal[-curS - 2];

                                    int[] togArr;
                                    if (ta == -2) togArr = multiToggles[-tb - 2];
                                    else if (tb == -1) { togTmp1[0] = ta; togArr = togTmp1; }
                                    else { togTmp2[0] = ta; togTmp2[1] = tb; togArr = togTmp2; }

                                    if (xorBuf == null) xorBuf = new List<int>(curArr.Length + togArr.Length);
                                    XorInto(curArr, togArr, xorBuf);
                                    if (xorBuf.Count == 0) s2 = 0;
                                    else if (xorBuf.Count == 1) s2 = InternSingle(xorBuf[0]);
                                    else s2 = InternMulti(xorBuf.ToArray());
                                    xorCache.Add(key, s2);
                                }
                            }
                            state[t2] = s2;
                        }
                        queue.Enqueue(t2);
                    }
                }

                setSingle = setSingleLocal;
                setMulti = setMultiLocal;
                int setCount = setSingleLocal.Count;
                var used = new bool[setCount];
                for (int t = 0; t < slots; ++t) if (!k.IsGhost(t)) used[state[t]] = true;

                // per ring: the rings that contain everything inside it (itself included), the intersection of the sets it is in.
                // A ring appearing in a used singleton set { r } has container intersection { r } (soloRing[r] = true) and needs no HashSet.
                // For multi-ring sets when regionRings > 0, domainMulti caches the prefix of rings < baseRings.
                int[][] domainMulti = null;
                if (regionRings > 0 && setMultiLocal != null) {
                    domainMulti = new int[setMultiLocal.Count][];
                    for (int mi = 0; mi < setMultiLocal.Count; ++mi) {
                        var set = setMultiLocal[mi];
                        if (set[set.Length - 1] < baseRings) { domainMulti[mi] = set; continue; }
                        int kept = 0;
                        while (kept < set.Length && set[kept] < baseRings) ++kept;
                        if (kept == 0) domainMulti[mi] = EmptyInts;
                        else {
                            var d = new int[kept];
                            Array.Copy(set, d, kept);
                            domainMulti[mi] = d;
                        }
                    }
                }
                var soloRing = new bool[baseRings];
                HashSet<int>[] containers = null;
                for (int si = 0; si < setCount; ++si) {
                    if (!used[si]) continue;
                    int ss = setSingleLocal[si];
                    if (ss == -1) continue;
                    if (ss >= 0) {
                        if (ss < baseRings) soloRing[ss] = true;
                        continue;
                    }
                    int mi = -ss - 2;
                    var dr = domainMulti != null ? domainMulti[mi] : setMultiLocal[mi];
                    if (dr.Length == 0) continue;
                    if (dr.Length == 1) { soloRing[dr[0]] = true; continue; }
                    if (containers == null) containers = new HashSet<int>[baseRings];
                    for (int ri = 0; ri < dr.Length; ++ri) {
                        int r = dr[ri];
                        if (soloRing[r]) continue;
                        if (containers[r] == null) containers[r] = new HashSet<int>(dr);
                        else containers[r].IntersectWith(dr);
                    }
                }
                inside = new bool[setCount];
                overlaps = new List<int[]>();
                for (int si = 0; si < setCount; ++si) {
                    int ss = setSingleLocal[si];
                    if (ss == -1) { inside[si] = outerRings == 0 && !OuterRingsCollapsed; continue; }
                    if (ss >= 0) {
                        inside[si] = ss < baseRings ? !ringIsHole[ss] : (outerRings == 0 && !OuterRingsCollapsed);
                        continue;
                    }
                    int mi = -ss - 2;
                    var rings = domainMulti != null ? domainMulti[mi] : setMultiLocal[mi];
                    if (rings.Length == 0) { inside[si] = outerRings == 0 && !OuterRingsCollapsed; continue; }
                    if (rings.Length == 1) { inside[si] = !ringIsHole[rings[0]]; continue; }
                    int pick = -1;
                    for (int ri = 0; ri < rings.Length; ++ri) {
                        int r = rings[ri];
                        if (soloRing[r] || containers == null || containers[r] == null) continue;
                        var cr = containers[r];
                        bool allIn = true;
                        for (int qi = 0; qi < rings.Length; ++qi)
                            if (!cr.Contains(rings[qi])) { allIn = false; break; }
                        if (allIn && r > pick) pick = r;
                    }
                    if (pick < 0) {
                        pick = rings[rings.Length - 1];   // sorted ascending
                        if (used[si]) overlaps.Add(rings);
                    }
                    inside[si] = !ringIsHole[pick];
                }
            }

            /// <summary> per triangle slot: in the domain by ring parity (hole seeds not applied); for the refinement's tag check, after the
            /// refinement constrained the hull of a hull domain </summary>
            internal bool[] InsideFromScratch()
            {
                RingParity(out var state, out _, out _, out var inside, out _);
                var result = new bool[state.Length];
                for (int t = 0; t < state.Length; ++t) result[t] = !k.IsGhost(t) && inside[state[t]];
                // a hull domain (D13) whose hull refinement constrained (ConstrainHull; a hull edge on an input segment keeps that
                // segment as its constraint): the domain ends at the constraints, so what the ghosts reach without crossing one is
                // outside, eg the sliver between the old, now unconstrained hull edge and the two pieces of a hull edge whose split
                // point rounded inwards, as the tags have it (found by the tag check on F-35 and F-3/c). All input lies inside the hull,
                // so no other constraint is met from outside. (The check then follows ConstrainHull's own rule: a hull edge that
                // ConstrainHull left unconstrained would leak in both; the oracle's area and coverage checks catch that.)
                // (with OuterRingsCollapsed nothing is inside already, and the flood changes nothing)
                if (outerRings == 0) {
                    var seen = new bool[state.Length];
                    var queue = new Queue<int>();
                    for (int t = 0; t < state.Length; ++t) if (k.IsGhost(t)) { seen[t] = true; queue.Enqueue(t); }
                    while (queue.Count > 0) {
                        int t = queue.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j, t2 = k.H[e] / 3;
                            if (seen[t2] || k.Seg[e] >= 0) continue;
                            seen[t2] = true; result[t2] = false; queue.Enqueue(t2);
                        }
                    }
                }
                return result;
            }

            ConstrainedTriangulation2Result Output(Vector2d[] inputVertices, int[] mapping)
            {
                nearOff = null;   // (the certificate's per-vertex lists belong to one triangulation)
                int slots = k.TriangleSlots;
                if (ClassifyTriangle != null) {
                    // Partition non-ghost triangles into constraint-bounded cells so tags never differ across an unconstrained edge.
                    var visited = new bool[slots];
                    var queue = new Queue<int>();
                    for (int t = 0; t < slots; ++t) {
                        if (!k.IsGhost(t)) continue;
                        k.Tag[t] = -1;
                        visited[t] = true;
                        if (SnapRounded) queue.Enqueue(t);
                    }
                    // On a snapped mesh, every boundary edge of the input mesh was added as a constraint, so any triangle reachable
                    // from a ghost without crossing a constraint lies strictly outside the domain.
                    while (queue.Count > 0) {
                        int t = queue.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j;
                            if (k.Seg[e] >= 0) continue;
                            int nb = k.H[e] / 3;
                            if (visited[nb]) continue;
                            visited[nb] = true;
                            k.Tag[nb] = -1;
                            queue.Enqueue(nb);
                        }
                    }
                    var cell = new List<int>();
                    var areaByTag = new Dictionary<int, double>();
                    for (int seed = 0; seed < slots; ++seed) {
                        if (visited[seed]) continue;
                        cell.Clear();
                        visited[seed] = true;
                        cell.Add(seed);
                        for (int ci = 0; ci < cell.Count; ++ci) {
                            int c = cell[ci];
                            for (int j = 0; j < 3; ++j) {
                                int e = 3 * c + j;
                                if (k.Seg[e] >= 0) continue;
                                int nb = k.H[e] / 3;
                                if (visited[nb]) continue;
                                visited[nb] = true;
                                cell.Add(nb);
                            }
                        }
                        int cellTag;
                        if (!SnapRounded || cell.Count == 1) {
                            int rep = cell[0];
                            cellTag = ClassifyTriangle(k.Point(k.V[3 * rep]), k.Point(k.V[3 * rep + 1]), k.Point(k.V[3 * rep + 2]));
                        } else {
                            // On the snap grid, boundary snapping can shift a thin sliver triangle's centroid slightly across an unsnapped
                            // boundary; classify the entire constraint-bounded cell by scale-free area-weighted majority.
                            areaByTag.Clear();
                            int maxEx = int.MinValue;
                            for (int ci = 0; ci < cell.Count; ++ci) {
                                int c = cell[ci];
                                var p0 = k.Point(k.V[3 * c]);
                                var d1 = k.Point(k.V[3 * c + 1]) - p0;
                                var d2 = k.Point(k.V[3 * c + 2]) - p0;
                                int ex = QualityMesh2.Refiner.ScaleOf(d1.x, d1.y, d2.x, d2.y);
                                if (ex > maxEx) maxEx = ex;
                            }
                            for (int ci = 0; ci < cell.Count; ++ci) {
                                int c = cell[ci];
                                var p0 = k.Point(k.V[3 * c]);
                                var p1 = k.Point(k.V[3 * c + 1]);
                                var p2 = k.Point(k.V[3 * c + 2]);
                                var q0 = new Vector2d(ExactPoint3.ScaleB(p1.x - p0.x, -maxEx), ExactPoint3.ScaleB(p1.y - p0.y, -maxEx));
                                var r0 = new Vector2d(ExactPoint3.ScaleB(p2.x - p0.x, -maxEx), ExactPoint3.ScaleB(p2.y - p0.y, -maxEx));
                                double area = Math.Abs(0.5 * (q0.x * r0.y - q0.y * r0.x));
                                int tag = ClassifyTriangle(p0, p1, p2);
                                areaByTag[tag] = (areaByTag.TryGetValue(tag, out double cur) ? cur : 0.0) + area;
                            }
                            cellTag = -1;
                            double bestArea = -1.0;
                            foreach (var kv in areaByTag) {
                                if (kv.Value > bestArea || (kv.Value == bestArea && kv.Key > cellTag)) {
                                    bestArea = kv.Value;
                                    cellTag = kv.Key;
                                }
                            }
                        }
                        for (int ci = 0; ci < cell.Count; ++ci) k.Tag[cell[ci]] = cellTag;
                    }
                    if (refine != null) {
                        SnapshotReference();
                        var failure = refine(this);
                        if (failure != null) return failure;
                    }
                    return Build(inputVertices, mapping);
                }
                RingParity(out var state, out var setSingle, out var setMulti, out var inside, out var overlaps);
                int baseRings = input.Rings != null ? input.Rings.Count : 0;
                var keep = new bool[slots];
                for (int t = 0; t < slots; ++t) keep[t] = !k.IsGhost(t) && inside[state[t]];
                // D5: where rings overlap without nesting, the latest of them decides; say so
                for (int oi = 0; oi < overlaps.Count; ++oi) {
                    var rings = overlaps[oi];
                    diagnostics.Add("rings " + string.Join(", ", rings) + " overlap without nesting; ring " + rings[rings.Length - 1] + " (the latest) decides where they overlap");
                }
                // hole seeds (D6): the bounded cell of the constraints around the seed
                var holeSeeds = input.HoleSeeds;
                if (holeSeeds != null) {
                    for (int i = 0; i < holeSeeds.Count; ++i) {
                        var cell = SeedCell(holeSeeds[i], keep, "hole seed " + i, requireBounded: true);
                        if (cell != null) for (int ci = 0; ci < cell.Count; ++ci) keep[cell[ci]] = false;
                    }
                }
                // regions, the last wins: per triangle the index of its region, -1 for none
                var regions = input.Regions;
                int regionCount = regions != null ? regions.Count : 0;
                if (regionCount == 0) {
                    for (int t = 0; t < slots; ++t) k.Tag[t] = keep[t] ? 0 : -1;
                } else {
                    var regionOf = new int[slots];
                    for (int t = 0; t < slots; ++t) regionOf[t] = -1;
                    var seedRegionOf = new int[slots];   // per triangle: the index of the last seed region that labelled it, or -1
                    for (int t = 0; t < slots; ++t) seedRegionOf[t] = -1;
                    for (int g = 0; g < regionCount; ++g) {
                        var region = regions[g];
                        if (region.Ring != null) {
                            // by ring: the latest region ring of each set, found once per set below
                            continue;
                        } else {
                            var cell = SeedCell(region.Seed, keep, "region seed " + g, requireBounded: false);
                            if (cell != null) for (int ci = 0; ci < cell.Count; ++ci) { int t = cell[ci]; if (keep[t]) { regionOf[t] = g; seedRegionOf[t] = g; } }
                        }
                    }
                    // region rings: per distinct set, the region ring with the highest index wins over seeds of lower index
                    if (regionRings > 0) {
                        var regionOfSet = new int[setSingle.Count];
                        for (int si = 0; si < setSingle.Count; ++si) {
                            int best = -1;
                            int ss = setSingle[si];
                            if (ss >= 0) {
                                if (ss >= baseRings) best = ss - baseRings;
                            } else if (ss < -1) {
                                var s = setMulti[-ss - 2];
                                for (int ri = 0; ri < s.Length; ++ri) {
                                    int ring = s[ri];
                                    if (ring >= baseRings && ring - baseRings > best) best = ring - baseRings;
                                }
                            }
                            regionOfSet[si] = best;
                        }
                        // seeds were applied in order above; a ring region overrides a seed region of a lower index only
                        for (int t = 0; t < slots; ++t) {
                            if (!keep[t]) continue;
                            int g = regionOfSet[state[t]];
                            if (g >= 0 && g >= seedRegionOf[t]) regionOf[t] = g;
                        }
                    }
                    // the tag of a triangle: -1 outside the domain, else 1 + its region (0: none); splits and flips pass it on
                    for (int t = 0; t < slots; ++t) k.Tag[t] = keep[t] ? regionOf[t] + 1 : -1;
                }
                if (refine != null) {
                    SnapshotReference();
                    var failure = refine(this);
                    if (failure != null) return failure;
                }
                return Build(inputVertices, mapping);
            }

            static void XorInto(int[] a, int[] b, List<int> r)
            {
                r.Clear();
                int i = 0, j = 0;
                while (i < a.Length || j < b.Length) {
                    if (j == b.Length || (i < a.Length && a[i] < b[j])) r.Add(a[i++]);
                    else if (i == a.Length || b[j] < a[i]) r.Add(b[j++]);
                    else { ++i; ++j; }
                }
            }

            /// <summary>
            /// The triangles of the cell of the constraints that contains the seed strictly inside a kept triangle; null (with a
            /// diagnostic) if the seed is outside, on a constraint or vertex, in a removed area, or (for holes) the cell is unbounded.
            /// </summary>
            List<int> SeedCell(Vector2d seed, bool[] keep, string what, bool requireBounded)
            {
                int t = k.LocatePoint(seed.x, seed.y, out int vertex);
                if (k.IsGhost(t) || !keep[t]) { diagnostics.Add(what + " is outside the domain or in a removed area and is ignored"); return null; }
                if (vertex >= 0) { diagnostics.Add(what + " is on a vertex and is ignored"); return null; }
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    if (ExactPredicates.Orient2d(k.Point(k.V[e]), k.Point(k.V[Next(e)]), seed) == 0) {
                        if (k.Seg[e] >= 0) { diagnostics.Add(what + " is on a constraint and is ignored"); return null; }
                    }
                }
                var cell = new List<int> { t };
                var seen = new HashSet<int> { t };
                for (int i = 0; i < cell.Count; ++i) {
                    int c = cell[i];
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * c + j;
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2)) {
                            if (requireBounded) { diagnostics.Add(what + " lies in an unbounded cell and removes nothing"); return null; }
                            continue;
                        }
                        if (seen.Add(t2)) cell.Add(t2);
                    }
                }
                return cell;
            }

            ConstrainedTriangulation2Result Build(Vector2d[] inputVertices, int[] mapping)
            {
                int slots = k.TriangleSlots;
                var regions = input.Regions;
                // vertex ids: input vertices by representative; new vertices numbered from n in order of first use
                var outId = new int[k.VertexCount];
                for (int v = 0; v < outId.Length; ++v) outId[v] = -1;
                for (int r = 0; r < n; ++r) if (k.Vertex[r] == r) outId[r] = k.Representative[r];
                var extra = new List<Vector2d>();
                var extraKernel = new List<int>();
                var extraHeights = heights != null ? new List<double>() : null;
                var id = new int[slots];
                int[] savedSourceMap = null;
                if (!SnapRounded) {
                    savedSourceMap = new int[sources.Count];
                    for (int si = 0; si < savedSourceMap.Length; ++si) savedSourceMap[si] = -1;
                }
                int count = 0;
                int subsegCount = 0;
                int totalSourceRefs = 0;
                int activeSourceCount = 0;
                for (int t = 0; t < slots; ++t) {
                    bool keepT = k.Tag[t] >= 0 && !k.IsGhost(t);
                    id[t] = keepT ? count++ : -1;
                    if (!keepT) continue;
                    int b3 = 3 * t;
                    for (int j = 0; j < 3; ++j) {
                        int e = b3 + j;
                        int v = k.V[e];
                        if (outId[v] < 0) {
                            outId[v] = n + extra.Count;
                            extra.Add(k.Point(v));
                            extraKernel.Add(v);
                            if (extraHeights != null) extraHeights.Add(heights[v]);
                        }
                        int c2 = k.Seg[e];
                        if (c2 < 0) continue;
                        int nbSlot = k.H[e] / 3;
                        if (nbSlot < t && id[nbSlot] >= 0) continue;
                        ++subsegCount;
                        var srcs = k.Sources[c2];
                        int sc = srcs.Count;
                        totalSourceRefs += sc;
                        if (savedSourceMap != null) {
                            for (int si = 0; si < sc; ++si) {
                                int z = srcs[si];
                                if (savedSourceMap[z] == -1) {
                                    savedSourceMap[z] = -2;
                                    ++activeSourceCount;
                                }
                            }
                        }
                    }
                }
                Vector2d[] vertices;
                if (extra.Count == 0) {
                    vertices = inputVertices;
                } else {
                    vertices = new Vector2d[n + extra.Count];
                    Array.Copy(inputVertices, vertices, n);
                    for (int j = 0; j < extra.Count; ++j) vertices[n + j] = extra[j];
                }
                var triangles = new Index3i[count];
                var neighbours = new Index3i[count];
                var labels = new int[count];
                var subsegments = new Mesh2Subsegment[subsegCount];
                var subsegSourceOffsets = new int[subsegCount + 1];
                var subsegSourceInputs = new int[totalSourceRefs];
                var subsegSourceIds = SnapRounded ? null : new int[totalSourceRefs];
                var compactSavedSources = SnapRounded ? null : new ConstrainedMesh2.CompactSavedSource[activeSourceCount];
                Dictionary<int, ConstrainedMesh2.DetachedSourceCoords> detachedSavedCoords = null;

                // Scan non-hull sources once: Covering only adds non-hull sources and only affects Markers and Locked.
                bool anyMarker = false, anyLocked = false, singleMarkerOnly = true;
                int uniqueMarker = 0;
                var compactSources = sources.Items;
                for (int s = 0; s < compactSources.Count; ++s) {
                    var q = compactSources[s];
                    if (q.Hull) continue;
                    if (q.Locked) anyLocked = true;
                    int mk = q.Marker;
                    if (mk != 0) {
                        if (!anyMarker) { anyMarker = true; uniqueMarker = mk; }
                        else if (mk != uniqueMarker) singleMarkerOnly = false;
                    }
                }
                var markerBuf = new List<int>();
                int subIdx = 0;
                int srcPos = 0;
                int nextSavedSource = 0;

                for (int t = 0; t < slots; ++t) {
                    int i = id[t];
                    if (i < 0) continue;
                    int a = outId[k.V[3 * t]], b = outId[k.V[3 * t + 1]], c = outId[k.V[3 * t + 2]];
                    int rot = a < b && a < c ? 0 : b < c ? 1 : 2;
                    int e0 = 3 * t + rot, e1 = 3 * t + (rot + 1) % 3, e2 = 3 * t + (rot + 2) % 3;
                    triangles[i] = new Index3i(outId[k.V[e0]], outId[k.V[e1]], outId[k.V[e2]]);
                    neighbours[i] = new Index3i(id[k.H[e1] / 3], id[k.H[e2] / 3], id[k.H[e0] / 3]);
                    labels[i] = k.Tag[t] > 0 ? regions[k.Tag[t] - 1].Label : 0;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j, c2 = k.Seg[e];
                        if (c2 < 0) continue;
                        int nb = id[k.H[e] / 3];
                        if (nb >= 0 && nb < i) continue;
                        var srcs = k.Sources[c2];
                        int sc = srcs.Count;
                        int vu = k.V[e], vw = k.V[Next(e)];
                        bool locked = false;
                        int m0 = 0;
                        markerBuf.Clear();
                        for (int si = 0; si < sc; ++si) {
                            var q = compactSources[srcs[si]];
                            locked |= q.Locked;
                            int mk = q.Marker;
                            if (mk != 0) AddMarker(mk, ref m0, markerBuf);
                        }
                        bool needLock = anyLocked && !locked;
                        bool needMarker = anyMarker && !(singleMarkerOnly && m0 == uniqueMarker && markerBuf.Count == 0);
                        if ((needLock || needMarker) && scaledTolerance > 0)
                            CoverSubsegment(vu, vw, c2, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker);
                        int[] outMarkers;
                        int outMarker;
                        if (m0 == 0) {
                            outMarkers = EmptyInts;
                            outMarker = 0;
                        } else if (markerBuf.Count == 0) {
                            outMarkers = new[] { m0 };
                            outMarker = m0;
                        } else {
                            markerBuf.Sort();
                            outMarkers = markerBuf.ToArray();
                            outMarker = 0;
                        }
                        subsegments[subIdx] = new Mesh2Subsegment { A = outId[vu], B = outId[vw], Markers = outMarkers, Marker = outMarker, Locked = locked };
                        subsegSourceOffsets[subIdx] = srcPos;
                        for (int si = 0; si < sc; ++si) {
                            int z = srcs[si];
                            var src = compactSources[z];
                            subsegSourceInputs[srcPos + si] = src.Input;
                            if (compactSavedSources != null) {
                                int sz = savedSourceMap[z];
                                if (sz < 0) {
                                    int va = src.VA >= 0 && src.VA < outId.Length ? outId[src.VA] : -1;
                                    int vb = src.VB >= 0 && src.VB < outId.Length ? outId[src.VB] : -1;
                                    byte flags = (byte)(src.Flags & 3);
                                    sz = nextSavedSource++;
                                    sources.GetCoords(z, out double sax0, out double say0, out double sbx0, out double sby0);
                                    if (va < 0 || vb < 0
                                        || !SameBits(vertices[va].x, sax0) || !SameBits(vertices[va].y, say0)
                                        || !SameBits(vertices[vb].x, sbx0) || !SameBits(vertices[vb].y, sby0)) {
                                        flags |= 4;
                                        if (detachedSavedCoords == null) detachedSavedCoords = new Dictionary<int, ConstrainedMesh2.DetachedSourceCoords>();
                                        detachedSavedCoords[sz] = new ConstrainedMesh2.DetachedSourceCoords(sax0, say0, sbx0, sby0);
                                    }
                                    compactSavedSources[sz] = new ConstrainedMesh2.CompactSavedSource {
                                        VA = va, VB = vb, Input = src.Input, Marker = src.Marker, Flags = flags
                                    };
                                    savedSourceMap[z] = sz;
                                }
                                subsegSourceIds[srcPos + si] = sz;
                            }
                        }
                        srcPos += sc;
                        ++subIdx;
                    }
                }
                subsegSourceOffsets[subIdx] = srcPos;
                double[] outHeights = null;
                if (heights != null) {
                    outHeights = new double[vertices.Length];
                    for (int i = 0; i < n; ++i) outHeights[i] = input.Heights[i];
                    for (int i = 0; i < n; ++i) outHeights[i] = outHeights[mapping[i]];
                    for (int j = 0; j < extra.Count; ++j) outHeights[n + j] = extraHeights[j];
                }
                var bad = new List<int>();
                var angleExempted = new List<int>();
                if (IsBad != null)
                    for (int t = 0; t < slots; ++t) {
                        if (id[t] < 0 || !IsBad(t)) continue;
                        bad.Add(id[t]);
                        if (IsInputAngleExempted != null && IsInputAngleExempted(t)) angleExempted.Add(id[t]);
                    }
                // the full triangulation behind the mesh, for point location: hand off k's buffers directly unless over-allocated
                int fullEdgeCount = 3 * slots;
                long maxFullEdges = (long)fullEdgeCount + (fullEdgeCount >> 1);
                int[] fullV = k.V.Length <= maxFullEdges ? k.V : CopyTrim(k.V, fullEdgeCount);
                int[] fullH = k.H.Length <= maxFullEdges ? k.H : CopyTrim(k.H, fullEdgeCount);
                int vCount = k.VertexCount;
                int coordCount = Math.Min(vCount, k.Pts.Length);
                long maxCoords = (long)coordCount + (coordCount >> 1);
                Vector2d[] fullPts = k.Pts.Length <= maxCoords ? k.Pts : CopyTrim(k.Pts, coordCount);
                var mesh = new ConstrainedMesh2(vertices, n, mapping, triangles, neighbours, labels, subsegments, outHeights,
                    fullV, fullH, id, fullPts, slots, vCount, k.Infinite);
                mesh.BadTriangles = bad.AsReadOnly();
                mesh.InputAngleExemptedTriangles = angleExempted.AsReadOnly();
                mesh.SteinerLimitReached = SteinerLimitReached;
                mesh.DroppedInputPoints = DroppedInputPoints; mesh.DroppedInputSegments = DroppedInputSegments;
                mesh.subsegSourceOffsets = subsegSourceOffsets;
                mesh.subsegSourceInputs = subsegSourceInputs;
                if (compactSavedSources != null) {
                    mesh.compactSavedSources = compactSavedSources;
                    mesh.detachedSavedCoords = detachedSavedCoords;
                    mesh.subsegSourceIdData = subsegSourceIds;
                }
                var before = new bool[vertices.Length];
                for (int i = 0; i < n; ++i)
                    before[i] = PreloadedBeforeRefinement != null && i < PreloadedBeforeRefinement.Length ? PreloadedBeforeRefinement[i] : true;
                for (int j = 0; j < extraKernel.Count; ++j) before[n + j] = extraKernel[j] < RefinementStart;
                mesh.ExistedBeforeRefinement = before;
                var status = count == 0 ? Triangulation2Status.Empty : Triangulation2Status.Success;
                // an empty domain although the input is not on one line: either its holes remove it, or it is no wider than the automatic
                // tolerance, whose merges of points and of points onto segments (O11) collapsed it (#986: a pentagon at an aspect ratio of
                // 2^41 or more relative to its largest coordinate); on the snap grid the snap lines report collapsed parts instead
                if (count == 0 && !SnapRounded && !HullHasNoArea(input))
                    diagnostics.Add(EmptyDomainDiagnostic(tolerance));
                return new ConstrainedTriangulation2Result(status, Triangulation2FailureKind.None, mesh, diagnostics);
            }

            static bool SameBits(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);

            static T[] CopyTrim<T>(T[] src, int length)
            {
                var dst = new T[length];
                Array.Copy(src, dst, length);
                return dst;
            }

            static bool HasMarker(int mk, int m0, List<int> extra)
            {
                if (m0 == 0) return false;
                if (mk == m0) return true;
                if (extra.Count == 0) return false;
                return extra.Contains(mk);
            }

            static void AddMarker(int mk, ref int m0, List<int> extra)
            {
                if (m0 == 0) { m0 = mk; return; }
                if (mk == m0) return;
                if (extra.Count == 0) { extra.Add(m0); extra.Add(mk); return; }
                if (!extra.Contains(mk)) extra.Add(mk);
            }

            /// <summary>
            /// Augments a subsegment's markers and lock flag with any non-hull source whose input segment passes within twice the
            /// automatic tolerance (2^-40 relative) of both ends u and w (spec O11, R8).
            /// </summary>
            void CoverSubsegment(int u, int w, int ownSegId, ref bool locked, ref int m0, List<int> markerBuf,
                bool anyLocked, bool anyMarker, bool singleMarkerOnly, int uniqueMarker)
            {
                double tube = 2 * scaledTolerance;
                if (!(tube > 0)) return;
                if (!gridBuilt) BuildGrid();
                if (!gridHasSources) return;
                ++WorkCoverCalls;
                var pu = k.Pts[u]; var pw = k.Pts[w];
                double ux = Scaled(pu.x - gridX), uy = Scaled(pu.y - gridY), wx = Scaled(pw.x - gridX), wy = Scaled(pw.y - gridY);
                double tube2 = tube * tube;
                double perpFactor = 4.0 * tube2;
                // every source is in the cells it passes through; one that passes within the tube of u is in u's cell or in a cell
                // across a border within the tube (review of M2: the star of u can hide a source)
                double x = ux / gridCellX, y = uy / gridCellY, rx = tube / gridCellX, ry = tube / gridCellY;
                long x0 = MathUtil.ToLongSaturating(Math.Floor(x - rx)), x1 = MathUtil.ToLongSaturating(Math.Floor(x + rx)), y0 = MathUtil.ToLongSaturating(Math.Floor(y - ry)), y1 = MathUtil.ToLongSaturating(Math.Floor(y + ry));
                // the certificate: when no source of the candidates of u and w passes the tests at both ends, the scans below change nothing
                if (!NoCoverCertificate) {
                    if (CoverFree(u, w, ux, uy, wx, wy, tube, tube2, perpFactor, locked, m0, markerBuf)) { ++WorkCoverSkipped; return; }
                    ++WorkCoverFallbacks;
                }
                ClampToGrid(ref x0, ref x1, ref y0, ref y1);
                for (long cx = x0; cx <= x1; ++cx)
                    for (long cy = y0; cy <= y1; ++cy) {
                        if (!TryCell(cx, cy, out int at, out int end)) continue;
                        for (int q = at; q < end; ++q) {
                            int s = cellSources[q];
                            ++WorkCoverCandidates;
                            if (ConsiderCoverSource(s, ux, uy, wx, wy, tube2, perpFactor, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker))
                                return;
                        }
                    }
                // and the constraints of the triangles at both ends (in case rounding in the traversal skipped a corner cell);
                // checking e0 (spoke leaving v) and Next(e0) (opposite v) visits every edge in the closed star once (Prev(e0) shares k.Seg with the next spoke)
                for (int pass = 0; pass < 2; ++pass) {
                    int v = pass == 0 ? u : w;
                    foreach (int e0 in k.Star(v)) {
                        int c0 = k.Seg[e0];
                        if (c0 >= 0 && c0 != ownSegId) {
                            var cs = k.Sources[c0];
                            for (int si = 0; si < cs.Count; ++si) {
                                if (ConsiderCoverSource(cs[si], ux, uy, wx, wy, tube2, perpFactor, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker))
                                    return;
                            }
                        }
                        int c1 = k.Seg[Next(e0)];
                        if (c1 >= 0 && c1 != ownSegId) {
                            var cs = k.Sources[c1];
                            for (int si = 0; si < cs.Count; ++si) {
                                if (ConsiderCoverSource(cs[si], ux, uy, wx, wy, tube2, perpFactor, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker))
                                    return;
                            }
                        }
                    }
                }
            }

            // ---- the cover certificate (#2220 PR 3, docs/internal/design/CDT_M2_COVER_CERTIFICATE.md)
            // For a vertex v, the sources the cover scans of CoverSubsegment can take from it: the sources in the cells of the grid that v
            // reaches and those of the constraints in the star of v (and across it), that pass the perpendicular filter and the distance
            // test at v. Kept per vertex (computed once, a vertex has several subsegments). A source adds to a subsegment u-w only when it
            // passes both tests at u and at w, and only a candidate of u or of w is looked at: when no source of the two lists passes both
            // tests (and would add a marker or the lock), the scans add nothing and are skipped. Otherwise they run as before.
            int[] nearOff, nearLen, nearPool, nearStamp;   // (nearStamp[s] == v + 1: s is in the list of v being built)
            int nearPoolLen;
            /// <summary> for tests: scan always (the certificate off), or let the certificate always fail (the scans run after it); counters of the certificate </summary>
            internal bool NoCoverCertificate, ForceCoverFallback;
            internal long WorkCoverSkipped, WorkCoverFallbacks, WorkNearBuilt, WorkNearEntries, WorkNearDedupChecks;

            bool CoverFree(int u, int w, double ux, double uy, double wx, double wy, double tube, double tube2, double perpFactor,
                bool locked, int m0, List<int> markerBuf)
            {
                if (ForceCoverFallback) return false;
                if (nearOff == null) {
                    int vc = k.VertexCount;
                    nearOff = new int[vc]; nearLen = new int[vc];
                    for (int i = 0; i < vc; ++i) nearOff[i] = -1;
                    nearStamp = new int[sax.Length];
                    nearPool = new int[1024];
                    nearPoolLen = 0;
                    nearDirections = null;
                }
                for (int pass = 0; pass < 2; ++pass) {
                    int v = pass == 0 ? u : w;
                    if (nearOff[v] < 0) BuildNear(v, pass == 0 ? ux : wx, pass == 0 ? uy : wy, tube, tube2, perpFactor);
                    int start = nearOff[v], end = start + nearLen[v];
                    double dx = wx - ux, dy = wy - uy;
                    // a source within the tube of both ends is almost parallel to u-w: the sine of the angle is at most 2 tube / length,
                    // and the pseudo angle moves no faster than the angle. 8 tube / length leaves room for rounding
                    double spread = 8 * tube / Math.Sqrt(dx * dx + dy * dy);
                    if (nearLen[v] > CoverDirectionMin && spread < 0.25 && !NoCoverDirectionsForTests) {
                        var (keys, byKey) = NearByDirection(v);
                        double at = PseudoAngle(dx, dy), lo = at - spread - 1e-12, hi = at + spread + 1e-12;
                        // (-1 and 1 are the same line)
                        if (WouldAddBetween(keys, byKey, lo, hi, ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)
                            || (hi > 1 && WouldAddBetween(keys, byKey, -1, hi - 2, ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf))
                            || (lo < -1 && WouldAddBetween(keys, byKey, lo + 2, 1, ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)))
                            return false;
                        continue;
                    }
                    for (int i = start; i < end; ++i) {
                        ++WorkNearChecks;
                        if (CoverWouldAdd(nearPool[i], ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)) return false;
                    }
                }
                return true;
            }

            /// <summary> a vertex with more sources near it keeps them ordered by direction (else n subsegments at one point cost n^2, #4141) </summary>
            const int CoverDirectionMin = 64;
            Dictionary<int, (double[] Keys, int[] Sources)> nearDirections;
            /// <summary> for tests: every list is scanned from end to end; the sources looked at in the lists </summary>
            internal bool NoCoverDirectionsForTests;
            internal long WorkNearChecks;

            (double[] Keys, int[] Sources) NearByDirection(int v)
            {
                if (nearDirections == null) nearDirections = new Dictionary<int, (double[], int[])>();
                if (nearDirections.TryGetValue(v, out var entry)) return entry;
                int len = nearLen[v];
                var keys = new double[len];
                var byKey = new int[len];
                Array.Copy(nearPool, nearOff[v], byKey, 0, len);
                for (int i = 0; i < len; ++i) keys[i] = PseudoAngle(sdx[byKey[i]], sdy[byKey[i]]);
                Array.Sort(keys, byKey);
                nearDirections.Add(v, (keys, byKey));
                return (keys, byKey);
            }

            /// <summary> monotone in the angle of the line through (dx, dy), in [-1, 1] with -1 and 1 the same line, with slope between 1/2 and 1; no libm </summary>
            static double PseudoAngle(double dx, double dy)
            {
                if (dy < 0) { dx = -dx; dy = -dy; }
                double s = Math.Abs(dx) + dy;
                return s > 0 ? dx / s : 0;
            }

            bool WouldAddBetween(double[] keys, int[] byKey, double lo, double hi, double ux, double uy, double wx, double wy, double tube2,
                double perpFactor, bool locked, int m0, List<int> markerBuf)
            {
                int i = 0, end = keys.Length;
                while (i < end) {
                    int mid = (i + end) >> 1;
                    if (keys[mid] < lo) i = mid + 1; else end = mid;
                }
                for (; i < keys.Length && keys[i] <= hi; ++i) {
                    ++WorkNearChecks;
                    if (CoverWouldAdd(byKey[i], ux, uy, wx, wy, tube2, perpFactor, locked, m0, markerBuf)) return true;
                }
                return false;
            }

            void BuildNear(int v, double vx, double vy, double tube, double tube2, double perpFactor)
            {
                ++WorkNearBuilt;
                int first = nearPoolLen;
                // (the cells of the grid, as CoverSubsegment reaches them from v)
                double x = vx / gridCellX, y = vy / gridCellY, rx = tube / gridCellX, ry = tube / gridCellY;
                long x0 = MathUtil.ToLongSaturating(Math.Floor(x - rx)), x1 = MathUtil.ToLongSaturating(Math.Floor(x + rx)), y0 = MathUtil.ToLongSaturating(Math.Floor(y - ry)), y1 = MathUtil.ToLongSaturating(Math.Floor(y + ry));
                ClampToGrid(ref x0, ref x1, ref y0, ref y1);
                for (long cx = x0; cx <= x1; ++cx)
                    for (long cy = y0; cy <= y1; ++cy) {
                        if (!TryCell(cx, cy, out int at, out int end)) continue;
                        for (int q = at; q < end; ++q) AddNear(v, cellSources[q], vx, vy, tube2, perpFactor);
                    }
                // (and the constraints of the triangles at v, as CoverSubsegment does at both its ends)
                foreach (int e0 in k.Star(v)) {
                    int c0 = k.Seg[e0];
                    if (c0 >= 0) {
                        var cs = k.Sources[c0];
                        for (int si = 0; si < cs.Count; ++si) AddNear(v, cs[si], vx, vy, tube2, perpFactor);
                    }
                    int c1 = k.Seg[Next(e0)];
                    if (c1 >= 0) {
                        var cs = k.Sources[c1];
                        for (int si = 0; si < cs.Count; ++si) AddNear(v, cs[si], vx, vy, tube2, perpFactor);
                    }
                }
                nearOff[v] = first; nearLen[v] = nearPoolLen - first;
                WorkNearEntries += nearLen[v];
            }

            /// <summary> for tests: the near list of a vertex (builds it if needed), and the same by a scan of every source; the grid cell size and origin (original units) </summary>
            internal int[] NearListForTests(int v)
            {
                var (ux, uy, tube, tube2, perpFactor) = CoverScalars(v);
                if (nearOff == null) { int vc = k.VertexCount; nearOff = new int[vc]; nearLen = new int[vc]; for (int i = 0; i < vc; ++i) nearOff[i] = -1; nearPool = new int[1024]; nearStamp = new int[sax.Length]; }
                if (nearOff[v] < 0) BuildNear(v, ux, uy, tube, tube2, perpFactor);
                var r = new int[nearLen[v]];
                Array.Copy(nearPool, nearOff[v], r, 0, r.Length);
                return r;
            }

            internal int[] NearListByScanForTests(int v)
            {
                var (ux, uy, tube, tube2, perpFactor) = CoverScalars(v);
                var r = new List<int>();
                for (int s = 0; s < sax.Length; ++s) {
                    if (double.IsNaN(sax[s])) continue;
                    double qx = ux - sax[s], qy = uy - say[s], c = qx * sdy[s] - qy * sdx[s];
                    if (c * c > perpFactor * sl2[s]) continue;
                    if (SegDist2(qx, qy, sdx[s], sdy[s], sl2[s]) <= tube2) r.Add(s);
                }
                return r.ToArray();
            }

            (double ux, double uy, double tube, double tube2, double perpFactor) CoverScalars(int v)
            {
                double tube = 2 * scaledTolerance;
                if (!gridBuilt) BuildGrid();
                var pv = k.Pts[v];
                return (Scaled(pv.x - gridX), Scaled(pv.y - gridY), tube, tube * tube, 4.0 * tube * tube);
            }

            internal int KernelVertexCountForTests => k.VertexCount;
            internal int KernelInfiniteForTests => k.Infinite;
            /// <summary> the y of the border between the grid rows k - 1 and k, in the units of the input </summary>
            internal double GridBorderYForTests(long row) => gridY + ExactPoint3.ScaleB(row * gridCellY, -shift);
            internal long GridRowOfForTests(double y) => (long)Math.Floor(Scaled(y - gridY) / gridCellY);

            /// <summary> s passes the perpendicular filter and the distance test of ConsiderCoverSource at the point (vx, vy) (the same expressions) </summary>
            void AddNear(int v, int s, double vx, double vy, double tube2, double perpFactor)
            {
                double ax = sax[s];
                if (double.IsNaN(ax)) return;   // a hull source
                double ay = say[s], dx = sdx[s], dy = sdy[s], l2 = sl2[s];
                double qx = vx - ax, qy = vy - ay;
                double c = qx * dy - qy * dx;
                if (c * c > perpFactor * l2) return;
                if (SegDist2(qx, qy, dx, dy, l2) > tube2) return;
                ++WorkNearDedupChecks;   // (one check per candidate: the steps of the duplicate test, a stamp compare)
                if (nearStamp[s] == v + 1) return;   // (once per list: a stamp, no scan of the list built so far, which was quadratic in the list)
                nearStamp[s] = v + 1;
                if (nearPoolLen == nearPool.Length) {
                    if (nearPool.Length >= 0x3FFFFFC7) throw new InvalidOperationException("ConstrainedDelaunayMesh2: the near lists of the cover test are too long");
                    Array.Resize(ref nearPool, 2 * nearPool.Length);
                }
                nearPool[nearPoolLen++] = s;
            }

            /// <summary> <see cref="ConsiderCoverSource"/> without its effects: the source would add the lock or a marker to the subsegment (given what it has) </summary>
            bool CoverWouldAdd(int s, double ux, double uy, double wx, double wy, double tube2, double perpFactor, bool locked, int m0, List<int> markerBuf)
            {
                bool addsLock = slock[s] && !locked;
                int mk = smark[s];
                bool addsMarker = mk != 0 && !HasMarker(mk, m0, markerBuf);
                if (!addsLock && !addsMarker) return false;
                double ax = sax[s], ay = say[s], dx = sdx[s], dy = sdy[s], l2 = sl2[s];
                double limit = perpFactor * l2;
                double qux = ux - ax, quy = uy - ay;
                double cu = qux * dy - quy * dx;
                if (cu * cu > limit) return false;
                double qwx = wx - ax, qwy = wy - ay;
                double cw = qwx * dy - qwy * dx;
                if (cw * cw > limit) return false;
                return SegDist2(qux, quy, dx, dy, l2) <= tube2 && SegDist2(qwx, qwy, dx, dy, l2) <= tube2;
            }

            bool ConsiderCoverSource(int s, double ux, double uy, double wx, double wy, double tube2, double perpFactor,
                ref bool locked, ref int m0, List<int> markerBuf,
                bool anyLocked, bool anyMarker, bool singleMarkerOnly, int uniqueMarker)
            {
                double ax = sax[s];
                if (double.IsNaN(ax)) return false;   // NaN: a hull source
                // (the lock and marker of the source as the grid took them: no copy of the 56 bytes of the Source per candidate)
                bool addsLock = slock[s] && !locked;
                int mk = smark[s];
                bool addsMarker = mk != 0 && !HasMarker(mk, m0, markerBuf);
                if (!addsLock && !addsMarker) return false;
                // conservative division-free perpendicular filter: |cross| <= (tube + 2^-50) * sqrt(l2) < 2 * tube * sqrt(l2) whenever dist <= tube
                double ay = say[s], dx = sdx[s], dy = sdy[s], l2 = sl2[s];
                double limit = perpFactor * l2;
                double qux = ux - ax, quy = uy - ay;
                double cu = qux * dy - quy * dx;
                if (cu * cu > limit) return false;
                double qwx = wx - ax, qwy = wy - ay;
                double cw = qwx * dy - qwy * dx;
                if (cw * cw > limit) return false;
                if (SegDist2(qux, quy, dx, dy, l2) <= tube2 && SegDist2(qwx, qwy, dx, dy, l2) <= tube2) {
                    if (addsLock) locked = true;
                    if (addsMarker) AddMarker(mk, ref m0, markerBuf);
                    if ((!anyLocked || locked) && (!anyMarker || (singleMarkerOnly && m0 == uniqueMarker && markerBuf.Count == 0)))
                        return true;
                }
                return false;
            }

            /// <summary>
            /// The point lies within the automatic tolerance of a source other than the given ones (the closed segment). For the
            /// refinement: a split point there would merge the two constraints' chains (O11), which refinement must not cause.
            /// </summary>
            internal bool NearOtherSource(double px, double py, DelaunayKernel2.ConstraintSourceSlice own)
            {
                if (!(scaledTolerance > 0)) return false;
                if (!gridBuilt) BuildGrid();
                if (!gridHasSources) return false;
                double x = Scaled(px - gridX) / gridCellX, y = Scaled(py - gridY) / gridCellY, rx = scaledTolerance / gridCellX, ry = scaledTolerance / gridCellY;
                long x0 = MathUtil.ToLongSaturating(Math.Floor(x - rx)), x1 = MathUtil.ToLongSaturating(Math.Floor(x + rx)), y0 = MathUtil.ToLongSaturating(Math.Floor(y - ry)), y1 = MathUtil.ToLongSaturating(Math.Floor(y + ry));
                double tol2 = scaledTolerance * scaledTolerance;
                ClampToGrid(ref x0, ref x1, ref y0, ref y1);
                for (long cx = x0; cx <= x1; ++cx)
                    for (long cy = y0; cy <= y1; ++cy) {
                        if (!TryCell(cx, cy, out int at, out int end)) continue;
                        for (int q = at; q < end; ++q) {
                            int src = cellSources[q];
                            if (own.Contains(src)) continue;
                            sources.GetCoords(src, out double ax, out double ay, out double bx, out double by);
                            if (ScaledDist2(px, py, ax, ay, bx, by, out _) <= tol2) return true;
                        }
                    }
                return false;
            }

            /// <summary> for tests: <see cref="NearOtherSource"/> by a scan of every source, the reference for the cell grid </summary>
            internal bool NearOtherSourceLinear(double px, double py, DelaunayKernel2.ConstraintSourceSlice own)
            {
                if (!(scaledTolerance > 0)) return false;
                double tol2 = scaledTolerance * scaledTolerance;
                var compactSources = sources.Items;
                for (int src = 0; src < compactSources.Count; ++src) {
                    if (compactSources[src].Hull || own.Contains(src)) continue;
                    sources.GetCoords(src, out double ax, out double ay, out double bx, out double by);
                    if (ScaledDist2(px, py, ax, ay, bx, by, out _) <= tol2) return true;
                }
                return false;
            }

            /// <summary> squared distance of a point (relative to source start) to segment (dx, dy) with squared length l2 </summary>
            static double SegDist2(double qx, double qy, double dx, double dy, double l2)
            {
                double t = l2 > 0 ? Math.Max(0, Math.Min(1, (qx * dx + qy * dy) / l2)) : 0;
                double cx = t * dx - qx, cy = t * dy - qy;
                return cx * cx + cy * cy;
            }

            // a uniform grid over the sources' bounding box, mapping cell keys to CSR ranges in cellSources; the sources'
            // start points, vectors, and squared lengths scaled and relative to the grid origin
            bool gridBuilt, gridHasSources;
            // the cells are a dense array (cx - gridMinCx) * gridNy + (cy - gridMinCy) when the traversed cells span at most
            // 4 per entry (always for the sqrt(m) grid: the box is covered by (side + 1)^2 cells), else a hash of the cell keys
            Dictionary<long, int> cellIndex;
            bool gridDense;
            long gridMinCx, gridMinCy, gridMaxCx, gridMaxCy;
            long gridNy;
            int[] cellStart, cellSources;
            /// <summary> for tests: BuildGrid runs, CoverSubsegment calls that reached the grid, and the sources they considered from the cells </summary>
            internal long WorkGridBuilds, WorkCoverCalls, WorkCoverCandidates, WorkGridHashes, WorkGridTwoPassDense;
            internal bool GridIsDenseForTests => gridDense;
            internal int[] GridCellStartForTests => cellStart;
            internal int[] GridCellSourcesForTests => cellSources;
            internal (long minCx, long maxCx, long minCy, long maxCy, long ny) GridBoundsForTests => (gridMinCx, gridMaxCx, gridMinCy, gridMaxCy, gridNy);
            double[] sax, say, sdx, sdy, sl2;
            int[] smark;
            bool[] slock;
            double gridX, gridY, gridCellX, gridCellY;

            void BuildGrid()
            {
                gridBuilt = true;
                var compactSources = sources.Items;
                int m = compactSources.Count;
                sax = new double[m]; say = new double[m]; sdx = new double[m]; sdy = new double[m]; sl2 = new double[m];
                smark = new int[m]; slock = new bool[m];
                double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
                for (int s = 0; s < m; ++s) {
                    if (compactSources[s].Hull) continue;
                    sources.GetCoords(s, out double qax, out double qay, out double qbx, out double qby);
                    minX = Math.Min(minX, Math.Min(qax, qbx)); maxX = Math.Max(maxX, Math.Max(qax, qbx));
                    minY = Math.Min(minY, Math.Min(qay, qby)); maxY = Math.Max(maxY, Math.Max(qay, qby));
                }
                ++WorkGridBuilds;
                if (minX > maxX) { gridHasSources = false; return; }
                gridX = minX; gridY = minY;
                double side = Math.Max(1, Math.Sqrt(m));
                gridCellX = Math.Max(Scaled(maxX - minX) / side, 64 * scaledTolerance);
                gridCellY = Math.Max(Scaled(maxY - minY) / side, 64 * scaledTolerance);

                long epMinCx = long.MaxValue, epMaxCx = long.MinValue, epMinCy = long.MaxValue, epMaxCy = long.MinValue;
                for (int s = 0; s < m; ++s) {
                    var q = compactSources[s];
                    if (q.Hull) { sax[s] = double.NaN; continue; }
                    sources.GetCoords(s, out double qax, out double qay, out double qbx, out double qby);
                    double ax = Scaled(qax - gridX), ay = Scaled(qay - gridY);
                    double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                    double dx = bx - ax, dy = by - ay;
                    sax[s] = ax; say[s] = ay; sdx[s] = dx; sdy[s] = dy; sl2[s] = dx * dx + dy * dy;
                    smark[s] = q.Marker; slock[s] = q.Locked;
                    long cx0 = MathUtil.ToLongSaturating(Math.Floor(ax / gridCellX));
                    long cy0 = MathUtil.ToLongSaturating(Math.Floor(ay / gridCellY));
                    long cx1 = MathUtil.ToLongSaturating(Math.Floor(bx / gridCellX));
                    long cy1 = MathUtil.ToLongSaturating(Math.Floor(by / gridCellY));
                    if (cx0 < epMinCx) epMinCx = cx0; if (cx0 > epMaxCx) epMaxCx = cx0;
                    if (cx1 < epMinCx) epMinCx = cx1; if (cx1 > epMaxCx) epMaxCx = cx1;
                    if (cy0 < epMinCy) epMinCy = cy0; if (cy0 > epMaxCy) epMaxCy = cy0;
                    if (cy1 < epMinCy) epMinCy = cy1; if (cy1 > epMaxCy) epMaxCy = cy1;
                }

                // Fast 2-pass dense counting sort: counts directly into start[cells + 2] and scatters into exact-sized
                // cellSources[len] without allocating temporary ka[]/va[]/fill[] buffers. Falls back to ka/va if
                // ForceSparseGrid is set, coordinates saturate int32 cell keys, the grid is too sparse, or a traversal overshoots.
                if (!ForceSparseGrid && !ForceGeneralGridBuild
                    && epMinCx >= int.MinValue && epMaxCx <= int.MaxValue
                    && epMinCy >= int.MinValue && epMaxCy <= int.MaxValue) {
                    long nx = epMaxCx - epMinCx + 1, ny = epMaxCy - epMinCy + 1;
                    if (nx > 0 && ny > 0 && nx <= int.MaxValue && ny <= int.MaxValue) {
                        long cellsLong = nx * ny;
                        if (cellsLong <= int.MaxValue - 2 && cellsLong <= 4L * m + 1024) {
                            int cells = (int)cellsLong;
                            var denseStart = new int[cells + 2];
                            int denseLen = 0;
                            bool ok = true;
                            for (int s = 0; s < m; ++s) {
                                if (compactSources[s].Hull) continue;
                                sources.GetCoords(s, out _, out _, out double qbx, out double qby);
                                double ax = sax[s], ay = say[s];
                                double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                                if (!TraverseCount(ax / gridCellX, ay / gridCellY, bx / gridCellX, by / gridCellY,
                                    epMinCx, epMaxCx, epMinCy, epMaxCy, ny, denseStart, ref denseLen)) {
                                    ok = false;
                                    break;
                                }
                            }
                            if (ok && denseLen > 0 && cellsLong <= 4L * denseLen + 1024) {
                                for (int c = 1; c <= cells; ++c) denseStart[c + 1] += denseStart[c];
                                var denseSorted = new int[denseLen];
                                for (int s = 0; s < m; ++s) {
                                    if (compactSources[s].Hull) continue;
                                    sources.GetCoords(s, out _, out _, out double qbx, out double qby);
                                    double ax = sax[s], ay = say[s];
                                    double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                                    TraverseScatter(ax / gridCellX, ay / gridCellY, bx / gridCellX, by / gridCellY,
                                        epMinCx, epMinCy, ny, denseStart, denseSorted, s);
                                }
                                gridHasSources = true;
                                gridDense = true;
                                gridMinCx = epMinCx; gridMinCy = epMinCy; gridMaxCx = epMaxCx; gridMaxCy = epMaxCy; gridNy = ny;
                                cellStart = denseStart; cellSources = denseSorted;
                                ++WorkGridTwoPassDense;
                                return;
                            }
                        }
                    }
                }

                int cap = Math.Max(16, 2 * m);
                var ka = new long[cap];
                var va = new int[cap];
                int len = 0;
                for (int s = 0; s < m; ++s) {
                    if (compactSources[s].Hull) continue;
                    sources.GetCoords(s, out _, out _, out double qbx, out double qby);
                    double ax = sax[s], ay = say[s];
                    double bx = Scaled(qbx - gridX), by = Scaled(qby - gridY);
                    Traverse(ax / gridCellX, ay / gridCellY, bx / gridCellX, by / gridCellY, ref ka, ref va, ref len, s);
                }
                gridHasSources = len > 0;
                if (len > 0 && !ForceSparseGrid && TryDenseGrid(ka, va, len)) return;
                ++WorkGridHashes;
                Array.Sort(ka, va, 0, len);
                int uniqueCount = 0;
                for (int i = 0; i < len; ++i)
                    if (i == 0 || ka[i] != ka[i - 1]) ++uniqueCount;
                var idx = new Dictionary<long, int>(uniqueCount, PairKeys.Comparer);
                var start = new int[uniqueCount + 1];
                int u = 0;
                for (int i = 0; i < len; ++i) {
                    if (i == 0 || ka[i] != ka[i - 1]) {
                        idx.Add(ka[i], u);
                        start[u++] = i;
                    }
                }
                start[u] = len;
                cellIndex = idx; cellStart = start; cellSources = va;
            }

            /// <summary>
            /// The cell entries (key, source; the sources ascend) as a dense counting sort: the same cells with the same sources, only
            /// ordered by source within a cell (the cover result is a union, so the order of the sources decides nothing). False when the keys
            /// do not decode (saturated cells) or span too many cells.
            /// </summary>
            bool TryDenseGrid(long[] ka, int[] va, int len)
            {
                long minCx = long.MaxValue, maxCx = long.MinValue, minCy = long.MaxValue, maxCy = long.MinValue;
                for (int i = 0; i < len; ++i) {
                    long key = ka[i];
                    long cx = key >> 32, cy = (int)key;
                    if (((cx << 32) ^ (cy & 0xffffffff)) != key) return false;
                    if (cx < minCx) minCx = cx; if (cx > maxCx) maxCx = cx;
                    if (cy < minCy) minCy = cy; if (cy > maxCy) maxCy = cy;
                }
                long nx = maxCx - minCx + 1, ny = maxCy - minCy + 1;
                if (nx > int.MaxValue || ny > int.MaxValue || nx * ny > 4L * len + 1024 || nx * ny > int.MaxValue - 2) return false;
                int cells = (int)(nx * ny);
                var start = new int[cells + 2];
                for (int i = 0; i < len; ++i) {
                    long key = ka[i];
                    ++start[(int)((((key >> 32) - minCx) * ny + ((int)key - minCy)) + 2)];
                }
                for (int c = 1; c <= cells; ++c) start[c + 1] += start[c];
                var sorted = new int[len];
                for (int i = 0; i < len; ++i) {
                    long key = ka[i];
                    int c = (int)(((key >> 32) - minCx) * ny + ((int)key - minCy));
                    sorted[start[c + 1]++] = va[i];
                }
                gridDense = true;
                gridMinCx = minCx; gridMinCy = minCy; gridMaxCx = maxCx; gridMaxCy = maxCy; gridNy = ny;
                cellStart = start; cellSources = sorted;
                return true;
            }

            /// <summary> the cell range of a query inside the cells that hold sources (a dense grid has no others) </summary>
            void ClampToGrid(ref long x0, ref long x1, ref long y0, ref long y1)
            {
                if (!gridDense) return;
                if (x0 < gridMinCx) x0 = gridMinCx;
                if (x1 > gridMaxCx) x1 = gridMaxCx;
                if (y0 < gridMinCy) y0 = gridMinCy;
                if (y1 > gridMaxCy) y1 = gridMaxCy;
            }

            bool TryCell(long cx, long cy, out int start, out int end)
            {
                if (gridDense) {
                    int c = (int)((cx - gridMinCx) * gridNy + (cy - gridMinCy));
                    start = cellStart[c]; end = cellStart[c + 1];
                    return start < end;
                }
                if (!cellIndex.TryGetValue((cx << 32) ^ (cy & 0xffffffff), out int at)) { start = end = 0; return false; }
                start = cellStart[at]; end = cellStart[at + 1];
                return true;
            }

            /// <summary> Pass 1 of the dense grid build: counts traversed cells directly into start[c + 2], returning false on overshoot or overflow. </summary>
            internal static bool TraverseCount(double ax, double ay, double bx, double by,
                long minCx, long maxCx, long minCy, long maxCy, long ny, int[] start, ref int len)
            {
                long cx = MathUtil.ToLongSaturating(Math.Floor(ax)), cy = MathUtil.ToLongSaturating(Math.Floor(ay)), ex = MathUtil.ToLongSaturating(Math.Floor(bx)), ey = MathUtil.ToLongSaturating(Math.Floor(by));
                double dx = bx - ax, dy = by - ay;
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                double tdx = dx != 0 ? Math.Abs(1 / dx) : double.PositiveInfinity, tdy = dy != 0 ? Math.Abs(1 / dy) : double.PositiveInfinity;
                double tx = dx != 0 ? ((sx > 0 ? cx + 1 - ax : ax - cx) * tdx) : double.PositiveInfinity;
                double ty = dy != 0 ? ((sy > 0 ? cy + 1 - ay : ay - cy) * tdy) : double.PositiveInfinity;
                long guard = Math.Abs(ex - cx) + Math.Abs(ey - cy) + 2;
                for (long i = 0; i <= guard; ++i) {
                    if (cx < minCx || cx > maxCx || cy < minCy || cy > maxCy || len == int.MaxValue) return false;
                    ++start[(int)((cx - minCx) * ny + (cy - minCy)) + 2];
                    ++len;
                    if (cx == ex && cy == ey) break;
                    if (tx < ty) { tx += tdx; cx += sx; } else { ty += tdy; cy += sy; }
                }
                return true;
            }

            /// <summary> Pass 2 of the dense grid build: scatters source into sorted[start[c + 1]++] for the exact cells counted by TraverseCount. </summary>
            static void TraverseScatter(double ax, double ay, double bx, double by,
                long minCx, long minCy, long ny, int[] start, int[] sorted, int source)
            {
                long cx = MathUtil.ToLongSaturating(Math.Floor(ax)), cy = MathUtil.ToLongSaturating(Math.Floor(ay)), ex = MathUtil.ToLongSaturating(Math.Floor(bx)), ey = MathUtil.ToLongSaturating(Math.Floor(by));
                double dx = bx - ax, dy = by - ay;
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                double tdx = dx != 0 ? Math.Abs(1 / dx) : double.PositiveInfinity, tdy = dy != 0 ? Math.Abs(1 / dy) : double.PositiveInfinity;
                double tx = dx != 0 ? ((sx > 0 ? cx + 1 - ax : ax - cx) * tdx) : double.PositiveInfinity;
                double ty = dy != 0 ? ((sy > 0 ? cy + 1 - ay : ay - cy) * tdy) : double.PositiveInfinity;
                long guard = Math.Abs(ex - cx) + Math.Abs(ey - cy) + 2;
                for (long i = 0; i <= guard; ++i) {
                    sorted[start[(int)((cx - minCx) * ny + (cy - minCy)) + 1]++] = source;
                    if (cx == ex && cy == ey) break;
                    if (tx < ty) { tx += tdx; cx += sx; } else { ty += tdy; cy += sy; }
                }
            }

            /// <summary> the unit cells a segment passes through, in order (Amanatides and Woo 1987), each once </summary>
            static void Traverse(double ax, double ay, double bx, double by, ref long[] keys, ref int[] values, ref int len, int source)
            {
                long cx = MathUtil.ToLongSaturating(Math.Floor(ax)), cy = MathUtil.ToLongSaturating(Math.Floor(ay)), ex = MathUtil.ToLongSaturating(Math.Floor(bx)), ey = MathUtil.ToLongSaturating(Math.Floor(by));
                double dx = bx - ax, dy = by - ay;
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                double tdx = dx != 0 ? Math.Abs(1 / dx) : double.PositiveInfinity, tdy = dy != 0 ? Math.Abs(1 / dy) : double.PositiveInfinity;
                double tx = dx != 0 ? ((sx > 0 ? cx + 1 - ax : ax - cx) * tdx) : double.PositiveInfinity;
                double ty = dy != 0 ? ((sy > 0 ? cy + 1 - ay : ay - cy) * tdy) : double.PositiveInfinity;
                long guard = Math.Abs(ex - cx) + Math.Abs(ey - cy) + 2;
                for (long i = 0; i <= guard; ++i) {
                    if (len == keys.Length) {
                        int newCap = 2 * keys.Length;
                        Array.Resize(ref keys, newCap);
                        Array.Resize(ref values, newCap);
                    }
                    keys[len] = (cx << 32) ^ (cy & 0xffffffff);
                    values[len] = source;
                    ++len;
                    if (cx == ex && cy == ey) break;
                    if (tx < ty) { tx += tdx; cx += sx; } else { ty += tdy; cy += sy; }
                }
            }

        }
    }
}
