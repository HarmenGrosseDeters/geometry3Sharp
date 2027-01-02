// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// ConstrainedDelaunayMesh2: this file holds the public API, the builder's state and Run(). The builder's stages:
//   ConstrainedDelaunayMesh2.Input.cs: the point Delaunay triangulation, merging near points, input validation and heights
//   ConstrainedDelaunayMesh2.Constraints.cs: inserting constraint segments, noding within the tolerance and exact intersections
//   ConstrainedDelaunayMesh2.Output.cs: region classification, refinement set-up and the output mesh
//   ConstrainedDelaunayMesh2.Cover.cs: covering subsegments with their sources, with the certificate and its grid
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
    public sealed partial class ConstrainedDelaunayMesh2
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
        internal sealed partial class Builder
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
            internal int PeeledHullTriangleCount;
            internal double PeeledHullArea;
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
                PeeledHullTriangleCount = 0;
                PeeledHullArea = 0;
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

            int refHint = -1;
            double scaleFactor = 1.0;

            readonly List<int> crossedHalfEdges = new List<int>();

            // ------------------------------------------------------------ domain, labels, output

            // Domain membership from scratch, by ring parity (D5): per triangle slot the interned set of rings it lies inside of
            // (each ring by the even-odd rule), and per set whether it is in the domain: the innermost ring of the set decides by its
            // role (owner decision of 2026-11-01: islands in lakes are meshed, a hole in a hole stays removed). Ring r is inside ring
            // q when every triangle inside r is inside q, read off the sets of the real triangles; the innermost ring of a set is
            // inside all the others. Rings that overlap without nesting have none: the latest ring of the set decides, reported in
            // overlaps.

            static readonly int[] EmptyInts = new int[0];

        }
    }
}
