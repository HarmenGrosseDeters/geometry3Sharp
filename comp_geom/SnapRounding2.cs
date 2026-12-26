using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

// SnapRounding2: this file holds the public API, the state, the pixel tests, Restore() and the grid class. Further parts:
//   SnapRounding2.Crossings.cs: finding the proper crossings of the input segments and their pixels
//   SnapRounding2.Routing.cs: the trees of hot pixels and the routing of the segments through them
//   SnapRounding2.Build.cs: order of the pixels along a segment, critical pixels and building the result
namespace g3
{
    /// <summary>
    /// Snap rounding at an explicit tolerance (spec O11, decision D14): snap rounding on a grid of pixel width tol anchored
    /// at the origin (J. D. Hobby, Practical segment intersection with finite precision output, CGTA 1999), followed by the restore step of
    /// Snap Rounding with Restore (A. Belussi, S. Migliorini, M. Negri, G. Pelagatti, ACM TSAS 2016), so that every vertex ends at least
    /// half a pixel from every edge not incident to it.
    ///
    /// Drift: the rounding of the input moves a point by at most half a pixel per axis. Vertices that refinement adds are hot pixels of the
    /// mesher's output (MESHING2D_HULL_GRID.md, Q17) and can reroute other chains, so at a sub-pixel wedge a chain may end up to about 2 pixels
    /// from its input edge.
    ///
    /// Pixels are half-open, closed on the left and bottom (Hobby). A pixel is hot if it holds an input point or a crossing of two input
    /// segments. Every input point moves to the centre of its pixel; every input segment becomes the chain through the centres of the hot
    /// pixels it touches, in order along it. A hot pixel whose interior an output edge crosses, its ends outside the pixel, is critical;
    /// SRR's ChoosePixel picks a pixel next to it in the envelope of the edge's input segment (rules R1 to R3) and makes it hot; by SRR's
    /// Proposition 4.14 the result is snap rounding on the grown set of hot pixels, so every round routes all segments again, which keeps
    /// SR's guarantees (no crossings, topology up to collapse) at every step. Splitting only the critical edge, as SRR's listing does,
    /// can make the new edge cross another chain away from any hot pixel (found by the fuzz test). Only pixels that are not hot yet are
    /// chosen, so every round adds one; all lie in the envelopes of the input segments, so the rounds end.
    ///
    /// Arithmetic: every double is an integer times a power of two; with the common exponent of all input coordinates and the pixel width,
    /// twice every coordinate is an integer, and so are the pixel corners (2k ± 1) W and centres 2 k W. Every decision is exact.
    /// </summary>
    internal sealed partial class SnapRounding2
    {
        /// <summary> the snapped input: input points at their pixel centres, extra hot pixel centres appended, segments and rings as chains </summary>
        public ConstrainedMesh2Input Result;
        /// <summary> per input segment, the index of its first piece in Result.Segments (one more entry: the end of the last chain) </summary>
        internal int[] SegmentChainStart;
        /// <summary> the largest distance by which an input point moved, per axis (at most half a pixel) </summary>
        public double MaxDisplacement;
        public int Rounds, Crossings, Spread, Widened, ForcedSpread, CollapsedSegments, CollapsedRings, DroppedSeeds;
        /// <summary> the input had outer rings and snapping collapsed every one of them: the domain is empty, not the hull (the result
        /// has no outer ring left, which alone would read as a hull domain, D13) </summary>
        public bool OuterRingsCollapsed;
        /// <summary> the pixel grid, for refinement on the grid (all output vertices on it) </summary>
        public SnapGrid Grid;
        /// <summary> the input segments each output chain edge comes from (by the edge's end coordinates, either order), for O12 splits;
        /// several when the chains of several input segments share the edge </summary>
        // (private: a Dictionary has no specified enumeration order, so nothing outside this class may enumerate it; the members below only
        // look entries up, and Build adds them in chain order. DeterminismStage1ObligationTests.SnapRounding2_Origin_IsNotVisible)
        readonly Dictionary<(Vector2d, Vector2d), List<(Vector2d a, Vector2d b)>> Origin = new Dictionary<(Vector2d, Vector2d), List<(Vector2d, Vector2d)>>();

        /// <summary> the first input segment an output chain edge comes from, or false (a hull edge, or an edge the mesher made) </summary>
        public bool TryOrigin(Vector2d p, Vector2d q, out (Vector2d a, Vector2d b) origin)
        {
            origin = default((Vector2d, Vector2d));
            if (!Origin.TryGetValue(Ordered(p, q), out var list)) return false;
            origin = list[0];
            return true;
        }

        /// <summary> all input segments an output chain edge comes from (empty if none), in chain order; read only: it is the stored list </summary>
        public IReadOnlyList<(Vector2d a, Vector2d b)> Origins(Vector2d p, Vector2d q) => Origin.TryGetValue(Ordered(p, q), out var list) ? (IReadOnlyList<(Vector2d a, Vector2d b)>)list : new List<(Vector2d, Vector2d)>();

        static (Vector2d, Vector2d) Ordered(Vector2d p, Vector2d q) => p.x < q.x || (p.x == q.x && p.y <= q.y) ? (p, q) : (q, p);
        public readonly List<string> Diagnostics = new List<string>();

        const int RoundLimit = 1000;

        readonly ConstrainedMesh2Input input;
        /// <summary> the number of points of the input; the snapped input's points from here on are hot pixel centres it made </summary>
        internal int InputCount => input.Points.Count;
        readonly System.Threading.CancellationToken cancel;
        readonly int emin;                  // the common exponent: coordinates and pixel width are integers times 2^emin
        readonly double w;
        readonly int decimalPlaces;         // -1: binary64 k * w; 0..15: exact decimal k / 10^decimalPlaces (spec O12)
        readonly SnapGrid grid;
        readonly BigInteger W;              // the pixel width in units
        readonly BigInteger[] X, Y;         // twice the input coordinates, in units
        readonly long[] KX, KY;             // the pixel of each input point
        readonly List<(int a, int b)> routed = new List<(int, int)>();   // input point pairs of every constraint edge, routed once each
        readonly Dictionary<(int, int), int> routedIndex = new Dictionary<(int, int), int>();
        readonly HashSet<(long, long)> hot = new HashSet<(long, long)>();
        readonly long bucket;                // side of the spatial buckets, in pixels
        List<List<(long, long)>> chains;

        // Per-instance test switches and diagnostic work counters (never affect output when false).
        internal bool DisableFastAddCrossingsForTests;
        internal bool DisableRouteEndpointFastPathForTests;
        internal long WorkCrossingBoxTests;
        internal long WorkCrossingBvhNodeVisits;
        internal long WorkCrossingSharedEndpointSkipped;
        internal long WorkCtorPixelFastHits;
        internal long WorkRouteEndpointFastHits;
        internal long WorkPixelTreeFallbacks;
        internal long WorkPixelTreeNodeVisits;
        internal long WorkChangedChainsR2Plus;

        internal static void DecomposeLong(double v, out long m, out int e)
        {
            if (double.IsNaN(v) || double.IsInfinity(v))
                throw new ArgumentException("ExactPoint3.Decompose: value is not finite");
            long bits = BitConverter.DoubleToInt64Bits(v);
            bool neg = bits < 0;
            int exp = (int)((bits >> 52) & 0x7FF);
            long man = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0)
                exp = 1;
            else
                man |= 1L << 52;
            if (man == 0) {
                m = 0; e = 0;
                return;
            }
            e = exp - 1075;
            while ((man & 1L) == 0) {
                man >>= 1; ++e;
            }
            m = neg ? -man : man;
        }

        long PixelOfInput(double v, BigInteger twiceUnits)
        {
            if (!DisableFastAddCrossingsForTests) {
                // Guard strictly below 2^40 - 2 (exact binary64): by monotonicity of IEEE-754 division,
                // |fl(v / w)| < 2^40 - 2 implies |v / w|_exact < 2^40 - 2, so |floor(v / w + 0.5)| < 2^40.
                // Values at or beyond 2^40 - 2 fall back to exact PixelOf(twiceUnits, 1) for the 2^40 ArgumentException boundary.
                const double SafePixelRatio = 1099511627774.0; // (1L << 40) - 2
                double ratio = v / w;
                if (!double.IsNaN(ratio) && !double.IsInfinity(ratio) && Math.Abs(ratio) < SafePixelRatio) {
                    ++WorkCtorPixelFastHits;
                    return grid.Pixel(v);
                }
            }
            return PixelOf(twiceUnits, BigInteger.One);
        }

        SnapRounding2(ConstrainedMesh2Input input, double tolerance, System.Threading.CancellationToken cancel, int decimalPlaces, bool disableFastAddCrossings = false)
        {
            this.input = input; this.cancel = cancel;
            w = tolerance;
            this.decimalPlaces = decimalPlaces;
            DisableFastAddCrossingsForTests = disableFastAddCrossings;
            grid = new SnapGrid(w, decimalPlaces);
            int n = input.Points.Count;
            // the common exponent of all coordinates and the pixel width
            var exps = new int[2 * n + 1];
            emin = int.MaxValue;
            X = new BigInteger[n]; Y = new BigInteger[n]; KX = new long[n]; KY = new long[n];
            if (DisableFastAddCrossingsForTests) {
                var bmant = new BigInteger[2 * n + 1];
                for (int i = 0; i <= 2 * n; ++i) {
                    double v = i == 2 * n ? w : (i % 2 == 0 ? input.Points[i / 2].x : input.Points[i / 2].y);
                    ExactPoint3.Decompose(v, out bmant[i], out exps[i]);
                    if (!bmant[i].IsZero) emin = Math.Min(emin, exps[i]);
                }
                int e0 = emin;
                BigInteger Units(int i) => bmant[i].IsZero ? BigInteger.Zero : bmant[i] << (exps[i] - e0);
                W = Units(2 * n);
                for (int i = 0; i < n; ++i) {
                    X[i] = 2 * Units(2 * i); Y[i] = 2 * Units(2 * i + 1);
                    KX[i] = PixelOf(X[i], BigInteger.One); KY[i] = PixelOf(Y[i], BigInteger.One);
                }
            } else {
                var mant = new long[2 * n + 1];
                for (int i = 0; i < n; ++i) {
                    var p = input.Points[i];
                    DecomposeLong(p.x, out mant[2 * i], out exps[2 * i]);
                    if (mant[2 * i] != 0) emin = Math.Min(emin, exps[2 * i]);
                    DecomposeLong(p.y, out mant[2 * i + 1], out exps[2 * i + 1]);
                    if (mant[2 * i + 1] != 0) emin = Math.Min(emin, exps[2 * i + 1]);
                }
                DecomposeLong(w, out mant[2 * n], out exps[2 * n]);
                if (mant[2 * n] != 0) emin = Math.Min(emin, exps[2 * n]);
                int e0 = emin;
                W = mant[2 * n] == 0 ? BigInteger.Zero : new BigInteger(mant[2 * n]) << (exps[2 * n] - e0);
                for (int i = 0; i < n; ++i) {
                    var p = input.Points[i];
                    long mx = mant[2 * i], my = mant[2 * i + 1];
                    BigInteger xi = mx == 0 ? BigInteger.Zero : new BigInteger(mx) << (exps[2 * i] - e0 + 1);
                    BigInteger yi = my == 0 ? BigInteger.Zero : new BigInteger(my) << (exps[2 * i + 1] - e0 + 1);
                    X[i] = xi; Y[i] = yi;
                    KX[i] = PixelOfInput(p.x, xi);
                    KY[i] = PixelOfInput(p.y, yi);
                }
            }
            void Route(int a, int b)
            {
                if (a == b) return;
                var key = a < b ? (a, b) : (b, a);
                if (routedIndex.ContainsKey(key)) return;
                routedIndex.Add(key, routed.Count);
                routed.Add(key);
            }
            foreach (var s in input.Segments) Route(s.A, s.B);
            foreach (var r in input.Rings) for (int i = 0; i < r.Vertices.Length; ++i) Route(r.Vertices[i], r.Vertices[(i + 1) % r.Vertices.Length]);
            foreach (var g in input.Regions) if (g.Ring != null) for (int i = 0; i < g.Ring.Length; ++i) Route(g.Ring[i], g.Ring[(i + 1) % g.Ring.Length]);
            // buckets of about the mean constraint length, at least 4 pixels, a power of two
            double length = 0;
            foreach (var (a, b) in routed) length += Math.Abs(KX[a] - KX[b]) + Math.Abs(KY[a] - KY[b]);
            double mean = routed.Count == 0 ? 4 : length / routed.Count;
            bucket = 4;
            while (bucket < mean && bucket < (1L << 40)) bucket *= 2;
        }

        /// <summary> culture-invariant text of an integer or a pixel (the minus sign of a culture is not the same everywhere; O1 of DETERMINISM_PROOF.md 5.4) </summary>
        static string I(long v) => v.ToString(System.Globalization.CultureInfo.InvariantCulture);
        static string I((long, long) p) => "(" + I(p.Item1) + ", " + I(p.Item2) + ")";

        /// <summary> the pixel holding the point num / den (twice the coordinate, in units; den > 0): floor((num / den + W) / (2 W)) </summary>
        long PixelOf(BigInteger num, BigInteger den)
        {
            BigInteger q = FloorDiv(num + W * den, 2 * W * den);
            // (at most 2^40 pixels from the origin: the centres k w then round to doubles within 2^-12 pixels, so the half-pixel separation
            // holds on the doubles up to that; a smaller tolerance is below the automatic one, 2^-41 of the magnitude, anyway)
            if (BigInteger.Abs(q) >= (BigInteger.One << 40)) throw new ArgumentException("SnapTolerance is too small for the coordinates: it must be at least 2^-40 of the largest coordinate");
            return (long)q;
        }

        static BigInteger FloorDiv(BigInteger a, BigInteger b)
        {
            var q = BigInteger.DivRem(a, b, out var r);
            if (!r.IsZero && (r.Sign < 0) != (b.Sign < 0)) q -= 1;
            return q;
        }

        /// <summary> Snap-rounds the input; throws ArgumentException for a tolerance that is not positive and finite or too small </summary>
        public static SnapRounding2 Apply(ConstrainedMesh2Input input, double tolerance, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken), int decimalPlaces = -1)
        {
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be positive and finite");
            var s = new SnapRounding2(input, tolerance, cancel, decimalPlaces);
            s.Compute();
            return s;
        }

        internal static SnapRounding2 ApplyWithCrossingOptions(ConstrainedMesh2Input input, double tolerance, bool disableFastAddCrossings, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken), int decimalPlaces = -1)
        {
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be positive and finite");
            var s = new SnapRounding2(input, tolerance, cancel, decimalPlaces, disableFastAddCrossings);
            s.Compute();
            return s;
        }

        internal static SnapRounding2 ApplyForTests(ConstrainedMesh2Input input, double tolerance, System.Threading.CancellationToken cancel, out SnapRounding2 instance, bool disableFastAddCrossings = false, int decimalPlaces = -1)
        {
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be positive and finite");
            var s = new SnapRounding2(input, tolerance, cancel, decimalPlaces, disableFastAddCrossings);
            instance = s;
            s.Compute();
            return s;
        }

        internal static SnapRounding2 ApplyWithRouteEndpointOption(ConstrainedMesh2Input input, double tolerance, bool disableRouteEndpointFastPath, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken), int decimalPlaces = -1)
        {
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be positive and finite");
            var s = new SnapRounding2(input, tolerance, cancel, decimalPlaces);
            s.DisableRouteEndpointFastPathForTests = disableRouteEndpointFastPath;
            s.Compute();
            return s;
        }

        internal static SnapRounding2 ApplyWithRouteAndIncrementalOptions(ConstrainedMesh2Input input, double tolerance, bool disableRouteEndpointFastPath, bool disableIncrementalForTests)
        {
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be positive and finite");
            var s = new SnapRounding2(input, tolerance, default(System.Threading.CancellationToken), -1);
            s.DisableRouteEndpointFastPathForTests = disableRouteEndpointFastPath;
            s.DisableIncrementalForTests = disableIncrementalForTests;
            s.Compute();
            return s;
        }

        // ------------------------------------------------------------ exact geometry on twice the coordinates

        BigInteger Cx((long, long) p) => 2 * p.Item1 * W;
        BigInteger Cy((long, long) p) => 2 * p.Item2 * W;

        static int Orient(BigInteger px, BigInteger py, BigInteger qx, BigInteger qy, BigInteger cx, BigInteger cy)
            => ((qx - px) * (cy - py) - (qy - py) * (cx - px)).Sign;

        // flat 2D k-d tree (BVH) over sorted hot pixels
        struct HotNode
        {
            public long MinX, MaxX, MinY, MaxY;
            public int Start, Count, Left, Right;
        }

        // Disjoint per-round hot-pixel trees whose union equals hot (compacted whenever adding another tree would exceed MaxRoundTrees).
        // Round 1 builds roundTrees[0] = H_1; round r >= 2 appends ΔH_r = H_r \ H_{r-1} so untouched segments
        // and unchanged chains query only the small delta tree.
        internal const int DefaultMaxRoundTrees = 16;
        internal int MaxRoundTrees = DefaultMaxRoundTrees;
        readonly List<PixelTree> roundTrees = new List<PixelTree>();
        PixelTree latestFullTree;
        PixelTree latestDeltaTree;
        List<(long, long)> pendingDeltaHot;
        bool incrementalRound;
        bool[] chainChanged;
        bool[] prevRoundCritical;
        // Shared buffers for QueryHotTreeAppend, RouteAll, and Restore; none may be called re-entrantly.
        readonly List<(long, long)> queryHits = new List<(long, long)>();
        readonly List<(long, long)> deltaHits = new List<(long, long)>();
        readonly int[] queryStack = new int[128];

        // Per-instance test switch and diagnostic work counters (never affect algorithm output unless DisableIncrementalForTests is set).
        internal bool DisableIncrementalForTests;
        internal long WorkReroutedSegmentsR2Plus;
        internal long WorkReroutedLongR2Plus;
        internal long WorkReroutedBigIntR2Plus;
        internal long WorkCriticalOneStepSkipped;
        internal long WorkCriticalDeltaTreeQueries;
        internal long WorkCriticalDeltaTreeHits;
        internal long WorkCriticalFullTreeQueries;
        internal int WorkRoundTreeCompactions;

        internal static SnapRounding2 ApplyWithOptions(ConstrainedMesh2Input input, double tolerance, bool disableIncrementalForTests, System.Threading.CancellationToken cancel = default(System.Threading.CancellationToken), int decimalPlaces = -1, int maxRoundTrees = DefaultMaxRoundTrees)
        {
            if (!(tolerance > 0) || double.IsInfinity(tolerance)) throw new ArgumentException("SnapTolerance must be positive and finite");
            if (maxRoundTrees < 1) throw new ArgumentOutOfRangeException(nameof(maxRoundTrees), "maxRoundTrees must be at least 1");
            var s = new SnapRounding2(input, tolerance, cancel, decimalPlaces) { DisableIncrementalForTests = disableIncrementalForTests, MaxRoundTrees = maxRoundTrees };
            s.Compute();
            return s;
        }

        /// <summary> segment pq against the pixel: its open interior (interior), or Hobby's half-open square (contact) </summary>
        bool Meets(BigInteger px, BigInteger py, BigInteger qx, BigInteger qy, (long, long) k, bool interior)
        {
            BigInteger x0 = (2 * k.Item1 - 1) * W, x1 = (2 * k.Item1 + 1) * W, y0 = (2 * k.Item2 - 1) * W, y1 = (2 * k.Item2 + 1) * W;
            BigInteger lx = BigInteger.Min(px, qx), hx = BigInteger.Max(px, qx), ly = BigInteger.Min(py, qy), hy = BigInteger.Max(py, qy);
            if (hx < x0 || lx > x1 || hy < y0 || ly > y1) return false;
            int pos = 0, neg = 0;
            bool point = px == qx && py == qy;
            if (!point) {
                BigInteger dx = qx - px, dy = qy - py;
                int o0 = (dx * (y0 - py) - dy * (x0 - px)).Sign;
                if (o0 > 0) ++pos; else if (o0 < 0) ++neg;
                int o1 = (dx * (y0 - py) - dy * (x1 - px)).Sign;
                if (o1 > 0) ++pos; else if (o1 < 0) ++neg;
                int o2 = (dx * (y1 - py) - dy * (x1 - px)).Sign;
                if (o2 > 0) ++pos; else if (o2 < 0) ++neg;
                int o3 = (dx * (y1 - py) - dy * (x0 - px)).Sign;
                if (o3 > 0) ++pos; else if (o3 < 0) ++neg;
            }
            bool open = point ? (px > x0 && px < x1 && py > y0 && py < y1) : (hx > x0 && lx < x1 && hy > y0 && ly < y1 && pos > 0 && neg > 0);
            if (open) return true;
            if (interior) return false;
            if (!point && (pos == 4 || neg == 4)) return false;
            // the segment meets the closed square only on its boundary: count the left and bottom sides without the top-left and
            // bottom-right corners
            if (py == qy && (py == y0 || py == y1)) return py == y0 && hx >= x0 && lx < x1;
            if (px == qx && (px == x0 || px == x1)) return px == x0 && hy >= y0 && ly < y1;
            if (px >= x0 && px <= x1 && py >= y0 && py <= y1) return px < x1 && py < y1;
            if (qx >= x0 && qx <= x1 && qy >= y0 && qy <= y1) return qx < x1 && qy < y1;
            // through a corner: only the bottom-left one belongs to the pixel
            return Orient(px, py, qx, qy, x0, y0) == 0 && lx <= x0 && x0 <= hx && ly <= y0 && y0 <= hy;
        }

        /// <summary>
        /// Exact test whether the segment between pixel centres p and q crosses the open interior of pixel k:
        /// equivalent to Meets(Cx(p), Cy(p), Cx(q), Cy(q), k, true), with the common factor W &gt; 0 divided out.
        /// Uses exact 64-bit integer arithmetic when |dx|, |dy| &lt;= 2^29 (|det| &lt;= 2^61 + 2^31 &lt; 2^63), else BigInteger.
        /// </summary>
        internal static bool MeetsPixelCentreInterior((long, long) p, (long, long) q, (long, long) k)
        {
            long px = p.Item1, py = p.Item2, qx = q.Item1, qy = q.Item2, kx = k.Item1, ky = k.Item2;
            long lx = px < qx ? px : qx, hx = px > qx ? px : qx;
            long ly = py < qy ? py : qy, hy = py > qy ? py : qy;
            if (hx < kx || lx > kx || hy < ky || ly > ky) return false;
            if (px == qx && py == qy) return px == kx && py == ky;
            long dpx = qx - px, dpy = qy - py;
            const long SafeSpan = 1L << 29;
            if (Math.Abs(dpx) <= SafeSpan && Math.Abs(dpy) <= SafeSpan) {
                long dx = 2 * dpx, dy = 2 * dpy;
                long ux0 = 2 * (kx - px) - 1, ux1 = ux0 + 2;
                long uy0 = 2 * (ky - py) - 1, uy1 = uy0 + 2;
                int pos = 0, neg = 0;
                long o0 = dx * uy0 - dy * ux0; if (o0 > 0) ++pos; else if (o0 < 0) ++neg;
                long o1 = dx * uy0 - dy * ux1; if (o1 > 0) ++pos; else if (o1 < 0) ++neg;
                long o2 = dx * uy1 - dy * ux1; if (o2 > 0) ++pos; else if (o2 < 0) ++neg;
                long o3 = dx * uy1 - dy * ux0; if (o3 > 0) ++pos; else if (o3 < 0) ++neg;
                return pos > 0 && neg > 0;
            }
            BigInteger bdx = (BigInteger)dpx * 2, bdy = (BigInteger)dpy * 2;
            BigInteger bux0 = (BigInteger)(kx - px) * 2 - 1, bux1 = bux0 + 2;
            BigInteger buy0 = (BigInteger)(ky - py) * 2 - 1, buy1 = buy0 + 2;
            int bpos = 0, bneg = 0;
            int bo0 = (bdx * buy0 - bdy * bux0).Sign; if (bo0 > 0) ++bpos; else if (bo0 < 0) ++bneg;
            int bo1 = (bdx * buy0 - bdy * bux1).Sign; if (bo1 > 0) ++bpos; else if (bo1 < 0) ++bneg;
            int bo2 = (bdx * buy1 - bdy * bux1).Sign; if (bo2 > 0) ++bpos; else if (bo2 < 0) ++bneg;
            int bo3 = (bdx * buy1 - bdy * bux0).Sign; if (bo3 > 0) ++bpos; else if (bo3 < 0) ++bneg;
            return bpos > 0 && bneg > 0;
        }

        /// <summary>
        /// Exact test of segment pq against Hobby's half-open pixel k (contact) when all coordinates and 2*W fit safely in
        /// 64-bit signed integers (|dx| * (|dy| + 2*W + 4) &lt; 2^60). Equivalent to Meets(px, py, qx, qy, k, false).
        /// </summary>
        static bool MeetsContactLong(long px, long py, long qx, long qy, long dx, long dy, long lx, long hx, long ly, long hy, long wL, (long, long) k)
        {
            long x0 = (2 * k.Item1 - 1) * wL, x1 = (2 * k.Item1 + 1) * wL;
            if (hx < x0 || lx > x1) return false;
            long y0 = (2 * k.Item2 - 1) * wL, y1 = (2 * k.Item2 + 1) * wL;
            if (hy < y0 || ly > y1) return false;
            int pos = 0, neg = 0;
            bool point = px == qx && py == qy;
            if (!point) {
                long o0 = dx * (y0 - py) - dy * (x0 - px); if (o0 > 0) ++pos; else if (o0 < 0) ++neg;
                long o1 = dx * (y0 - py) - dy * (x1 - px); if (o1 > 0) ++pos; else if (o1 < 0) ++neg;
                long o2 = dx * (y1 - py) - dy * (x1 - px); if (o2 > 0) ++pos; else if (o2 < 0) ++neg;
                long o3 = dx * (y1 - py) - dy * (x0 - px); if (o3 > 0) ++pos; else if (o3 < 0) ++neg;
            }
            bool open = point ? (px > x0 && px < x1 && py > y0 && py < y1) : (hx > x0 && lx < x1 && hy > y0 && ly < y1 && pos > 0 && neg > 0);
            if (open) return true;
            if (!point && (pos == 4 || neg == 4)) return false;
            if (py == qy && (py == y0 || py == y1)) return py == y0 && hx >= x0 && lx < x1;
            if (px == qx && (px == x0 || px == x1)) return px == x0 && hy >= y0 && ly < y1;
            if (px >= x0 && px <= x1 && py >= y0 && py <= y1) return px < x1 && py < y1;
            if (qx >= x0 && qx <= x1 && qy >= y0 && qy <= y1) return qx < x1 && qy < y1;
            return dx * (y0 - py) - dy * (x0 - px) == 0 && lx <= x0 && x0 <= hx && ly <= y0 && y0 <= hy;
        }

        /// <summary>
        /// where segment pq enters and leaves the closed pixel, as fractions of its length (num / den, den > 0); chains are ordered by
        /// entry, then by exit, so that a pixel the segment only touches where it starts comes before the one it then runs through
        /// (a segment starting on the side two pixels share; found by the fuzz test)
        /// </summary>
        ((BigInteger num, BigInteger den) entry, (BigInteger num, BigInteger den) exit) Span(
            BigInteger px, BigInteger py, BigInteger dx, BigInteger dy, BigInteger absDx, BigInteger absDy, (long, long) k)
        {
            BigInteger x0 = (2 * k.Item1 - 1) * W, x1 = (2 * k.Item1 + 1) * W, y0 = (2 * k.Item2 - 1) * W, y1 = (2 * k.Item2 + 1) * W;
            (BigInteger, BigInteger) enter = (BigInteger.Zero, BigInteger.One), leave = (BigInteger.One, BigInteger.One);
            void Slab(BigInteger p, BigInteger d, BigInteger den, BigInteger lo, BigInteger hi)
            {
                if (d.IsZero) return;
                BigInteger nIn, nOut;
                if (d.Sign > 0) { nIn = lo - p; nOut = hi - p; }
                else { nIn = p - hi; nOut = p - lo; }
                if (nIn * enter.Item2 > enter.Item1 * den) enter = (nIn, den);
                if (nOut * leave.Item2 < leave.Item1 * den) leave = (nOut, den);
            }
            Slab(px, dx, absDx, x0, x1);
            Slab(py, dy, absDy, y0, y1);
            return (enter, leave);
        }

        static bool OkFilter(double v) => v == 0 || (Math.Abs(v) > 1e-140 && Math.Abs(v) < 1e140);

        /// <summary>
        /// Certified floating-point filter for Meets(a, b, k, interior) in both open-interior and half-open-contact modes.
        /// Uses the exact same monotone box test and SN-5 corner-orientation bound as <see cref="SnapGrid.CrossesInteriorFilter"/>:
        /// returns +1 only when the segment strictly crosses the open pixel interior (true for both interior=true and interior=false),
        /// -1 only when the segment is strictly disjoint from the closed pixel [x0, x1] x [y0, y1] (false for both modes),
        /// and 0 whenever undecided (boundary contact, degenerate point, near-zero orientation, out-of-range coordinates or |k| &gt;= 2^52).
        /// </summary>
        internal static int MeetsFilter(Vector2d a, Vector2d b, long kx, long ky, double w)
        {
            const long big = 1L << 52;
            if (!(w > 0) || !(kx > -big && kx < big && ky > -big && ky < big)) return 0;
            double x0 = (kx - 0.5) * w, x1 = (kx + 0.5) * w, y0 = (ky - 0.5) * w, y1 = (ky + 0.5) * w;
            if (!(OkFilter(a.x) && OkFilter(a.y) && OkFilter(b.x) && OkFilter(b.y)
                && OkFilter(x0) && OkFilter(x1) && OkFilter(y0) && OkFilter(y1) && OkFilter(w))) return 0;
            double ax = a.x > b.x ? a.x : b.x, ix = a.x < b.x ? a.x : b.x;
            double ay = a.y > b.y ? a.y : b.y, iy = a.y < b.y ? a.y : b.y;
            if (ax < x0 || ix > x1 || ay < y0 || iy > y1) return -1;
            if (ax == x0 || ix == x1 || ay == y0 || iy == y1) return 0;
            double dx = b.x - a.x, dy = b.y - a.y;
            double adx = Math.Abs(dx), ady = Math.Abs(dy);
            double ex0 = x0 - a.x, ex1 = x1 - a.x, ey0 = y0 - a.y, ey1 = y1 - a.y;
            double l0 = dx * ey0, l1 = dx * ey1, r0 = dy * ex0, r1 = dy * ex1;
            if (!(OkFilter(l0) && OkFilter(l1) && OkFilter(r0) && OkFilter(r1))) return 0;
            double aex0 = Math.Abs(ex0) + Math.Abs(x0), aex1 = Math.Abs(ex1) + Math.Abs(x1);
            double aey0 = Math.Abs(ey0) + Math.Abs(y0), aey1 = Math.Abs(ey1) + Math.Abs(y1);
            double b0 = 6e-16 * (adx * aey0 + ady * aex0);
            double b1 = 6e-16 * (adx * aey0 + ady * aex1);
            double b2 = 6e-16 * (adx * aey1 + ady * aex1);
            double b3 = 6e-16 * (adx * aey1 + ady * aex0);
            if (!(OkFilter(b0) && OkFilter(b1) && OkFilter(b2) && OkFilter(b3))) return 0;
            int pos = 0, neg = 0;
            double o0 = l0 - r0; if (o0 > b0) ++pos; else if (o0 < -b0) ++neg; else return 0;
            double o1 = l0 - r1; if (o1 > b1) ++pos; else if (o1 < -b1) ++neg; else return 0;
            double o2 = l1 - r1; if (o2 > b2) ++pos; else if (o2 < -b2) ++neg; else return 0;
            double o3 = l1 - r0; if (o3 > b3) ++pos; else if (o3 < -b3) ++neg; else return 0;
            return pos > 0 && neg > 0 ? 1 : -1;
        }

        internal struct MetLong
        {
            public long EnN, EnD, ExN, ExD, X, Y;
        }

        /// <summary>
        /// Exact 64-bit equivalent of <see cref="Span"/> for a meeting pixel when the segment satisfies the RouteAll
        /// useLong guard (|px|, |py|, |qx|, |qy|, |x0|, |x1|, |y0|, |y1| &lt;= 10^18 and |dx| * |dy| &lt; 10^18).
        /// Because the segment meets the closed pixel, 0 &lt;= EnN &lt;= EnD and 0 &lt;= ExN &lt;= ExD with denominators
        /// in {1, |dx|, |dy|}, so all cross-products in SpanLong and CompareMetLong stay strictly below 2^61 &lt; long.MaxValue.
        /// </summary>
        internal static MetLong SpanLong(long px, long py, long dx, long dy, long absDx, long absDy, long wL, (long, long) k)
        {
            long x0 = (2 * k.Item1 - 1) * wL, x1 = (2 * k.Item1 + 1) * wL;
            long y0 = (2 * k.Item2 - 1) * wL, y1 = (2 * k.Item2 + 1) * wL;
            long enN = 0, enD = 1, exN = 1, exD = 1;
            if (dx != 0) {
                long nIn = dx > 0 ? x0 - px : px - x1;
                long nOut = dx > 0 ? x1 - px : px - x0;
                if (nIn > 0) { enN = nIn; enD = absDx; }
                if (nOut < absDx) { exN = nOut; exD = absDx; }
            }
            if (dy != 0) {
                long nIn = dy > 0 ? y0 - py : py - y1;
                long nOut = dy > 0 ? y1 - py : py - y0;
                if (nIn > 0 && nIn * enD > enN * absDy) { enN = nIn; enD = absDy; }
                if (nOut < absDy && nOut * exD < exN * absDy) { exN = nOut; exD = absDy; }
            }
            return new MetLong { EnN = enN, EnD = enD, ExN = exN, ExD = exD, X = k.Item1, Y = k.Item2 };
        }

        /// <summary> Exact 64-bit equivalent of <see cref="CompareMet"/> for pixels on the same useLong segment. </summary>
        internal static int CompareMetLong(MetLong u, MetLong v)
        {
            int c = u.EnD == v.EnD
                ? u.EnN.CompareTo(v.EnN)
                : (u.EnN * v.EnD).CompareTo(v.EnN * u.EnD);
            if (c != 0) return c;
            c = u.ExD == v.ExD
                ? u.ExN.CompareTo(v.ExN)
                : (u.ExN * v.ExD).CompareTo(v.ExN * u.ExD);
            if (c != 0) return c;
            c = u.X.CompareTo(v.X);
            return c != 0 ? c : u.Y.CompareTo(v.Y);
        }

        /// <summary>
        /// Certified interval enclosure [enLo, enHi] of the exact entry parameter computed by <see cref="Span"/> for a
        /// pixel (kx, ky) that segment pa-pb meets. ExactInterval guarantees enLo &lt;= t_entry &lt;= enHi, so strict
        /// separation (enHi_u &lt; enLo_v) proves CompareMet(u, v) == -1 without BigInteger arithmetic.
        /// </summary>
        internal static void EntryInterval(Vector2d pa, Vector2d pb, ExactInterval axI, ExactInterval ayI,
            ExactInterval dxI, ExactInterval dyI, ExactInterval wI, long kx, long ky, out double enLo, out double enHi)
        {
            const long big = 1L << 52;
            if (!(wI.Lo > 0) || !(kx > -big && kx < big && ky > -big && ky < big)) {
                enLo = 0.0; enHi = 1.0;
                return;
            }
            enLo = 0.0; enHi = 0.0;
            if (pa.x != pb.x) {
                ExactInterval tx = pb.x > pa.x
                    ? (ExactInterval.Of(kx - 0.5) * wI - axI) / dxI
                    : (axI - ExactInterval.Of(kx + 0.5) * wI) / (-dxI);
                if (tx.Lo > enLo) enLo = tx.Lo;
                if (tx.Hi > enHi) enHi = tx.Hi;
            }
            if (pa.y != pb.y) {
                ExactInterval ty = pb.y > pa.y
                    ? (ExactInterval.Of(ky - 0.5) * wI - ayI) / dyI
                    : (ayI - ExactInterval.Of(ky + 0.5) * wI) / (-dyI);
                if (ty.Lo > enLo) enLo = ty.Lo;
                if (ty.Hi > enHi) enHi = ty.Hi;
            }
            if (enHi > 1.0) enHi = 1.0;
        }

        /// <summary>
        /// SRR's Restore with ChoosePixel (their Table II), for each critical pixel and edge, among pixels not hot yet: a free pixel next to
        /// it in the envelope of the edge's input segment that routes the edge around it, nearest to the segment (R1, spread); else the
        /// nearest such pixel even if not free (R3, spread). R2 (the critical pixel itself) cannot apply here: a segment crossing it would
        /// have been routed through it. If no pixel next to it qualifies, the nearest pixel of the envelope within two pixels on the edge's
        /// span is taken (Widened). All choices of a round are made on the same arrangement, so the result does not depend on the order
        /// (their Proposition 4.17).
        /// </summary>
        void Restore(List<((long, long) cp, int chain, int edge)> critical)
        {
            // Pass 1: collect each critical entry's useful neighbours (<= 8 per critical pixel) and the unique pixels needing Free().
            // Indexing only these candidate pixels (typically a handful to a few hundred) avoids building an O(E log^2 E) BVH over
            // tens of thousands of chain edges on every round.
            var usefulAll = new List<(long, long)>[critical.Count];
            var querySet = new HashSet<(long, long)>();
            var queryList = new List<(long, long)>();
            for (int ci = 0; ci < critical.Count; ++ci) {
                var (cp, c, e) = critical[ci];
                var (sa, sb) = routed[c];
                var psa = input.Points[sa]; var psb = input.Points[sb];
                var a = chains[c][e]; var b = chains[c][e + 1];
                // the critical pixel itself is never in the envelope here: a segment that crossed it would have been routed through it
                var useful = new List<(long, long)>();
                for (long dx = -1; dx <= 1; ++dx) for (long dy = -1; dy <= 1; ++dy) {
                    if (dx == 0 && dy == 0) continue;
                    var p = (cp.Item1 + dx, cp.Item2 + dy);
                    if (hot.Contains(p)) continue;
                    int mf = MeetsFilter(psa, psb, p.Item1, p.Item2, w);
                    if (mf < 0 || (mf == 0 && !Meets(X[sa], Y[sa], X[sb], Y[sb], p, true))) continue;
                    if (MeetsPixelCentreInterior(a, p, cp) || MeetsPixelCentreInterior(p, b, cp)) continue;
                    useful.Add(p);
                    if (querySet.Add(p)) queryList.Add(p);
                }
                usefulAll[ci] = useful;
            }

            // Pass 2: determine which candidate pixels are crossed by any chain edge (lookup-only HashSet, never enumerated).
            var notFree = new HashSet<(long, long)>();
            int qCount = queryList.Count;
            if (qCount > 0) {
                var qPts = new (long x, long y)[qCount];
                for (int i = 0; i < qCount; ++i) qPts[i] = queryList[i];
                var qNodes = new HotNode[Math.Max(1, 2 * qCount)];
                int qNodeCount = 0;
                (long x, long y)[] qTmp = null;
                BuildPixelNode(qPts, ref qTmp, qNodes, ref qNodeCount, 0, qCount, 0, ref WorkPixelTreeFallbacks);
                var blocked = new bool[qCount];
                int remaining = qCount;
                long rMinX = qNodes[0].MinX, rMaxX = qNodes[0].MaxX, rMinY = qNodes[0].MinY, rMaxY = qNodes[0].MaxY;
                for (int c = 0; c < chains.Count && remaining > 0; ++c) {
                    var ch = chains[c];
                    for (int e = 0; e + 1 < ch.Count && remaining > 0; ++e) {
                        var p0 = ch[e]; var p1 = ch[e + 1];
                        long lx = p0.Item1 < p1.Item1 ? p0.Item1 : p1.Item1, hx = p0.Item1 > p1.Item1 ? p0.Item1 : p1.Item1;
                        if (hx < rMinX || lx > rMaxX) continue;
                        long ly = p0.Item2 < p1.Item2 ? p0.Item2 : p1.Item2, hy = p0.Item2 > p1.Item2 ? p0.Item2 : p1.Item2;
                        if (hy < rMinY || ly > rMaxY) continue;
                        int top = 0;
                        queryStack[top++] = 0;
                        while (top > 0) {
                            var node = qNodes[queryStack[--top]];
                            if (hx < node.MinX || lx > node.MaxX || hy < node.MinY || ly > node.MaxY) continue;
                            if (node.Count > 0) {
                                int end = node.Start + node.Count;
                                for (int i = node.Start; i < end; ++i) {
                                    if (blocked[i]) continue;
                                    var q = qPts[i];
                                    if (q.x < lx || q.x > hx || q.y < ly || q.y > hy) continue;
                                    if (MeetsPixelCentreInterior(p0, p1, q)) {
                                        blocked[i] = true;
                                        notFree.Add((q.x, q.y));
                                        if (--remaining == 0) { top = 0; break; }
                                    }
                                }
                            } else {
                                queryStack[top++] = node.Right;
                                queryStack[top++] = node.Left;
                            }
                        }
                    }
                }
            }

            bool Free((long, long) p) => !notFree.Contains(p);
            // Incremental round invariant: every chosen pixel (from useful or wider) satisfies !hot.Contains(p) and
            // Meets(X[sa], Y[sa], X[sb], Y[sb], p, interior: true), which implies Hobby half-open contact
            // (Meets(..., false) / MeetsContactLong), so RouteAll in the next round must hit p on segment c and set
            // chainChanged[c] = true. Recording prevRoundCritical[c] enforces queryFull locally in Critical() as well.
            for (int i = 0; i < prevRoundCritical.Length; ++i) prevRoundCritical[i] = false;
            var added = new List<(long, long)>(critical.Count);
            for (int ci = 0; ci < critical.Count; ++ci) {
                var (cp, c, e) = critical[ci];
                prevRoundCritical[c] = true;
                var (sa, sb) = routed[c];
                var a = chains[c][e]; var b = chains[c][e + 1];
                var useful = usefulAll[ci];
                var free = useful.Where(Free).ToList();
                (long, long) chosen;
                if (free.Count > 0) { chosen = Nearest(free, sa, sb); ++Spread; }
                else if (useful.Count > 0) { chosen = Nearest(useful, sa, sb); ++ForcedSpread; }
                else {
                    // no useful pixel left next to it: the nearest pixel of the envelope that is not hot yet, within two pixels, on the
                    // part of the segment between the edge's ends
                    var wider = new List<(long, long)>();
                    for (long dx = -2; dx <= 2; ++dx) for (long dy = -2; dy <= 2; ++dy) {
                        var p = (cp.Item1 + dx, cp.Item2 + dy);
                        if (!hot.Contains(p) && Meets(X[sa], Y[sa], X[sb], Y[sb], p, true) && Between(sa, sb, a, b, p)) wider.Add(p);
                    }
                    if (wider.Count == 0) throw new InvalidOperationException("snap rounding: no pixel to restore critical pixel " + I(cp) + " on the chain of segment "
                        + input.Points[sa] + " - " + input.Points[sb] + " (SRR, Proposition 4.9)");
                    chosen = Nearest(wider, sa, sb); ++Widened;
                }
                added.Add(chosen);
            }
            var deltaHot = new List<(long, long)>(added.Count);
            foreach (var p in (IEnumerable<(long, long)>)added) {
                if (hot.Add(p)) deltaHot.Add(p);
            }
            pendingDeltaHot = deltaHot;
        }

    }

    /// <summary>
    /// The pixel grid of a snap tolerance (D14, O12): pixels of width w centred on the points k w, half-open (closed left and bottom),
    /// anchored at the origin. Every decision is exact: the coordinates and w as integers on their common power of two.
    /// When <c>decimalPlaces</c> is in 0..15 (opt-in <c>OutputDecimalPlaces</c>, where 10^d &lt; 2^53 is exact in binary64),
    /// <see cref="Centre"/> computes k / 10^d instead of k * w so every grid centre is the exact binary64 value of k / 10^d,
    /// unchanged by correctly rounded decimal rounding to d places (no 1-ULP drift on export), while keeping
    /// <c>SnapTolerance</c> power-of-two scale invariant when disabled.
    /// </summary>
    internal sealed class SnapGrid
    {
        public readonly double W;
        internal readonly double DecimalScale;
        internal readonly int DecimalPlaces;

        public SnapGrid(double w, int decimalPlaces = -1)
        {
            W = w;
            DecimalPlaces = decimalPlaces;
            DecimalScale = decimalPlaces >= 0 ? Pow10(decimalPlaces) : 0;
        }

        internal static double Pow10(int decimalPlaces)
        {
            double p = 1.0;
            for (int i = 0; i < decimalPlaces; ++i) p *= 10.0;
            return p;
        }

        /// <summary>
        /// the pixel index of x: floor(x / w + 1/2), exactly. A filter first, else the exact quotient (<see cref="PixelExact"/>).
        /// Refinement on the grid rounds every candidate point (profiled: the BigInteger quotient was a tenth of the split-point choice).
        ///
        /// The filter needs no error bound, only that rounding is monotone (w &gt; 0; for any other w the exact path alone, as before).
        /// Let q = x / w exactly, r = fl(fl(q) + 1/2) and f = floor(r), and suppose f &lt; r (r is no integer; then |r| &lt; 2^52, beyond
        /// which every double is one, and f + 1/2 is a double). If q + 1/2 &lt; f, then q &lt; f - 1/2, so fl(q) &lt;= fl(f - 1/2) and
        /// r &lt;= fl(fl(f - 1/2) + 1/2) = f (at f = -2^52, f - 1/2 is no double, but q &lt; f - 1/2 then forces fl(q) &lt;= f - 1, and
        /// fl(f - 1 + 1/2) = f, the tie rounding to the even f), a contradiction; if q + 1/2 &gt;= f + 1, then fl(q) &gt;= f + 1/2 and r &gt;= f + 1, again. So f &lt;= q + 1/2 &lt; f + 1: the index is
        /// f. Where r is an integer (q + 1/2 may lie just below it), infinite or NaN, the exact quotient decides
        /// </summary>
        public long Pixel(double x)
        {
            if (W > 0) {
                double r = x / W + 0.5, f = Math.Floor(r);
                if (f < r) return (long)f;
            }
            return PixelExact(x);
        }

        /// <summary> the pixel index of x: floor(x / w + 1/2), from the exact quotient </summary>
        internal long PixelExact(double x)
        {
            ExactPoint3.Decompose(x, out var mx, out int ex);
            ExactPoint3.Decompose(W, out var mw, out int ew);
            int lo = mx.IsZero ? ew : Math.Min(ex, ew);
            BigInteger num = mx.IsZero ? BigInteger.Zero : mx << (ex - lo), den = mw << (ew - lo);
            var q = BigInteger.DivRem(2 * num + den, 2 * den, out var r);
            if (!r.IsZero && r.Sign < 0) q -= 1;
            return (long)q;
        }

        public double Centre(long k) => DecimalScale > 0 ? k / DecimalScale : k * W;

        /// <summary> the centre of the pixel holding the circumcentre of triangle abc, exactly (false for a degenerate triangle;
        /// requires |k| &lt; 2^52 in binary mode, or |k| &lt; 2^51 in decimal mode so Pixel(Centre(k)) == k holds everywhere) </summary>
        public bool CircumcentrePixelCentre(Vector2d a, Vector2d b, Vector2d c, out Vector2d centre)
        {
            centre = default(Vector2d);
            var v = new[] { a.x, a.y, b.x, b.y, c.x, c.y, W };
            var m = new BigInteger[7]; var e = new int[7];
            int lo = int.MaxValue;
            for (int i = 0; i < 7; ++i) { ExactPoint3.Decompose(v[i], out m[i], out e[i]); if (!m[i].IsZero) lo = Math.Min(lo, e[i]); }
            BigInteger U(int i) => m[i].IsZero ? BigInteger.Zero : m[i] << (e[i] - lo);
            BigInteger ax = U(0), ay = U(1), bx = U(2) - ax, by = U(3) - ay, cx = U(4) - ax, cy = U(5) - ay, w = U(6);
            BigInteger d = 2 * (bx * cy - by * cx);
            if (d.IsZero) return false;
            BigInteger b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
            // circumcentre = a + (ux, uy) / d; pixel = floor((ax + ux / d) / w + 1/2) = floor((2 (ax d + ux) + w d) / (2 w d))
            BigInteger ux = cy * b2 - by * c2, uy = bx * c2 - cx * b2;
            if (d.Sign < 0) { d = -d; ux = -ux; uy = -uy; }
            BigInteger Floor(BigInteger n, BigInteger q) { var f = BigInteger.DivRem(n, q, out var r); if (!r.IsZero && r.Sign < 0) f -= 1; return f; }
            BigInteger kx = Floor(2 * (ax * d + ux) + w * d, 2 * w * d), ky = Floor(2 * (ay * d + uy) + w * d, 2 * w * d);
            BigInteger maxIndex = BigInteger.One << (DecimalScale > 0 ? 51 : 52);
            if (BigInteger.Abs(kx) >= maxIndex || BigInteger.Abs(ky) >= maxIndex) return false;
            centre = new Vector2d(Centre((long)kx), Centre((long)ky));
            return true;
        }
        public Vector2d Round(Vector2d p) => new Vector2d(Centre(Pixel(p.x)), Centre(Pixel(p.y)));
        public bool OnGrid(Vector2d p) => Round(p) == p;

        /// <summary>
        /// does segment ab cross the open interior of pixel (kx, ky), exactly. A filter first (<see cref="CrossesInteriorFilter"/>);
        /// where it cannot decide, the exact test (<see cref="CrossesInteriorExact"/>). Refinement on the grid asks this for every
        /// split point it tries (profiled: the BigInteger test was a tenth of the mesher's time on the Herne tiles at snap 0.01)
        /// </summary>
        public bool CrossesInterior(Vector2d a, Vector2d b, long kx, long ky)
        {
            int f = CrossesInteriorFilter(a, b, kx, ky);
            return f != 0 ? f > 0 : CrossesInteriorExact(a, b, kx, ky);
        }

        /// <summary>
        /// The filter of <see cref="CrossesInterior"/>: 1 crosses, -1 does not, 0 undecided (the exact test decides). u = 2^-53.
        /// - The pixel's sides: (k -+ 1/2) is exact for |k| &lt; 2^52, and the product with w rounds once, s = fl(S) of the true side S.
        /// - The box test compares exact coordinates v (doubles) with the sides. Rounding is monotone, so v &lt; s implies v &lt; S (if
        ///   S &lt;= v, then s = fl(S) &lt;= fl(v) = v), and v &gt; s implies v &gt; S; where v = s, undecided. No error bound is needed.
        /// - A corner's orientation against ab, O = DX EY - DY EX (DX = bx - ax, EY = CY - ay for the true corner (CX, CY)), in
        ///   doubles: dx = DX (1 + d1); ey = (CY (1 + d0) - ay)(1 + d2) = EY (1 + d2) + CY d0 (1 + d2); l = dx ey (1 + d3), and r
        ///   alike; o = (l - r)(1 + d4). With |di| &lt;= u: |o - O| &lt;= (3u + O(u^2)) (|DX| |EY| + |DY| |EX|) + (u + O(u^2)) (|DX| |CY|
        ///   + |DY| |CX|) + u (|l| + |r|) &lt;= 5u (1 + 4u) (|dx| (|ey| + |cy|) + |dy| (|ex| + |cx|)), the computed values standing in
        ///   for the true ones within (1 + 2u). That 5u (1 + 4u) ≈ 5.551e-16 is a coarser majorant (bounding |o - O|); for a sign
        ///   test only, the final rounding of o drops out and tools/ErrorBoundAudit/bounds.py (SN-5) proves the sharper 3u
        ///   requirement (~3.331e-16). The bound used is 6e-16 times that sum (~5.4 u, 1.80x margin over the proved 3u requirement): an orientation
        ///   beyond it has its true sign; within it, undecided. Valid where no rounding is absolute: every input, side, product and the
        ///   bound normal and far from overflow, in [1e-140, 1e140] or zero (Ok; else undecided), and a difference of doubles that is
        ///   subnormal is exact.
        /// The decisions then equal the exact test's, step for step (the box test, then the four signs; a degenerate segment, a == b,
        /// has every orientation 0 and goes to the exact test)
        /// </summary>
        internal int CrossesInteriorFilter(Vector2d a, Vector2d b, long kx, long ky)
        {
            // (w &gt; 0 only: the exact test alone otherwise, as before; |k| &lt; 2^52 by comparisons: Math.Abs(long.MinValue) throws)
            const long big = 1L << 52;
            if (!(W > 0) || !(kx > -big && kx < big && ky > -big && ky < big)) return 0;
            double x0 = (kx - 0.5) * W, x1 = (kx + 0.5) * W, y0 = (ky - 0.5) * W, y1 = (ky + 0.5) * W;
            bool Ok(double v) => v == 0 || (Math.Abs(v) > 1e-140 && Math.Abs(v) < 1e140);
            if (!(Ok(a.x) && Ok(a.y) && Ok(b.x) && Ok(b.y) && Ok(x0) && Ok(x1) && Ok(y0) && Ok(y1) && Ok(W))) return 0;
            // the box test: outside where the segment's extent ends at or before a side (max &lt;= x0 or min &gt;= x1, per axis)
            double ax = Math.Max(a.x, b.x), ix = Math.Min(a.x, b.x), ay = Math.Max(a.y, b.y), iy = Math.Min(a.y, b.y);
            if (ax < x0 || ix > x1 || ay < y0 || iy > y1) return -1;
            if (ax == x0 || ix == x1 || ay == y0 || iy == y1) return 0;
            double dx = b.x - a.x, dy = b.y - a.y;
            int pos = 0, neg = 0;
            foreach (var (cx, cy) in new[] { (x0, y0), (x1, y0), (x1, y1), (x0, y1) }) {
                double ex = cx - a.x, ey = cy - a.y, l = dx * ey, r = dy * ex, o = l - r;
                double bound = 6e-16 * (Math.Abs(dx) * (Math.Abs(ey) + Math.Abs(cy)) + Math.Abs(dy) * (Math.Abs(ex) + Math.Abs(cx)));
                if (!(Ok(l) && Ok(r) && Ok(bound))) return 0;
                if (o > bound) ++pos; else if (o < -bound) ++neg;
                else return 0;
            }
            return pos > 0 && neg > 0 ? 1 : -1;
        }

        /// <summary> does segment ab cross the open interior of pixel (kx, ky), from exact integers </summary>
        internal bool CrossesInteriorExact(Vector2d a, Vector2d b, long kx, long ky)
        {
            var v = new[] { a.x, a.y, b.x, b.y, W };
            var m = new BigInteger[5]; var e = new int[5];
            int lo = int.MaxValue;
            for (int i = 0; i < 5; ++i) { ExactPoint3.Decompose(v[i], out m[i], out e[i]); if (!m[i].IsZero) lo = Math.Min(lo, e[i]); }
            BigInteger U(int i) => m[i].IsZero ? BigInteger.Zero : 2 * (m[i] << (e[i] - lo));
            BigInteger px = U(0), py = U(1), qx = U(2), qy = U(3), w = U(4) / 2;
            BigInteger x0 = (2 * kx - 1) * w, x1 = (2 * kx + 1) * w, y0 = (2 * ky - 1) * w, y1 = (2 * ky + 1) * w;
            if (BigInteger.Max(px, qx) <= x0 || BigInteger.Min(px, qx) >= x1 || BigInteger.Max(py, qy) <= y0 || BigInteger.Min(py, qy) >= y1) return false;
            if (px == qx && py == qy) return true;
            int pos = 0, neg = 0;
            foreach (var (cx, cy) in new[] { (x0, y0), (x1, y0), (x1, y1), (x0, y1) }) {
                int o = ((qx - px) * (cy - py) - (qy - py) * (cx - px)).Sign;
                if (o > 0) ++pos; else if (o < 0) ++neg;
            }
            return pos > 0 && neg > 0;
        }
    }
}
