using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // Leaves out the parts of the cut lines that lie strictly inside a closed polyhedron of CoverMesh
    // (docs/design/MITERED_COVERED_CUT_LINES.md; #2363, #1806). The caller guarantees that no point strictly inside such a
    // polyhedron is on the boundary of its result; every point outside keeps its vertices and constraints.
    internal partial class ExactMeshArrangement
    {
        /// <summary>
        /// closed oriented triangle meshes (one per connected component of its vertex ids; a component that is not closed covers nothing) whose kernels cover: a point strictly inside the
        /// planes of all triangles of a component has winding number at least 1 there, whatever its shape (all solid angles have one sign).
        /// Null: nothing is left out. The triangles only give planes and points of the grid: they are in no pair, tree or output.
        /// </summary>
        internal DMesh3 CoverMesh;
        /// <summary>
        /// the caller could not show for every component that its winding number is 0 or more everywhere. Then a component counts as positive only if its vertex
        /// centroid is certainly inside all its planes (it is star-shaped then), and no component covers whose box meets the box of another one: outside that box the
        /// other's winding number is 0, so inside the cover the sum stays at least 1.
        /// </summary>
        internal bool CoversMayBeNegative;
        /// <summary> of the last Compute: closed components that cover, and with CoversMayBeNegative those not shown positive and those not used for that reason </summary>
        internal int CoverComponents, CoversNotPositive, CoversNearNegative;
        /// <summary> of the last Compute: lines that were asked, left out completely, and cut; and the points kept between two covers </summary>
        internal long CoverLines, CoverLinesDropped, CoverLinesCut, CoverPointsKept, CoverFilterDropped;
        /// <summary> of the last Compute: input triangles that lie in a cover </summary>
        internal int CoverCulled;

        int[] coverVertexPoints;
        internal int CoverFirstP { get { return coverFirst; } }
        int coverFirst = -1;                    // the first cover triangle in Triangles (-1: none)
        List<int> coverTris;                    // the cover triangles, component after component: one for each of the component's planes
        FourWords[] coverWords;                 // their exact planes, loaded once
        bool[] convex;                          // per component: no part of it is in front of one of its planes, so what is outside a plane is on no facet either
        double[] coverLocal;                    // per plane A, B, C and a corner of its triangle (near_side)
        double[] coverApprox;                   // their approximations, four doubles each, one after the other: every near component is asked for each point and line
        int[] facetOrder;                   // the triangles of the components by plane: those in the plane of coverTris[k] are the entries planeStart[k] .. planeStart[k + 1]
        int[] planeStart;
        double[] facetApprox;                   // the approximations of the three edge planes of these triangles, twelve doubles each
        int[] coverEntry;                       // per cover triangle: the entry of coverTris with its plane
        FourWords[] facetEdges;                 // per cover triangle and edge: the plane of the edge, when a sign first needs it (whoever stores it, the same value)
        int[] coverPlane;                       // and the keys of these planes (CanonicalPlane)
        List<int> coverStart;                   // per component its first entry in coverTris (and the end)
        TriangleBoxTree coverTree;              // the components' boxes, in grid approximations (a filter only: a cover it misses only leaves more)
        [ThreadStatic] static int lastCover;
        [ThreadStatic] static CoverScratch coverScratch;
        object recentKey;                       // a new one per Compute (the scratch of a thread outlives the arrangement; this keeps none alive)

        int[] triComponent;                     // per input triangle its component (-1: none that covers)
        List<int> facetTris;                    // all triangles of the components, component after component
        List<int> facetStart;                   // per component its first entry in facetTris (and the end)
        byte[] flatEdges;                       // per cover triangle a bit for each edge across which its component goes on in the same plane
        /// <summary> (tests) without: a line in an outer plane of a component is never covered (it is on the component's boundary) </summary>
        internal bool CoverFacets = true;
        /// <summary> of the last Compute: the lines and points in outer planes were left out too (CoverFacets, and the components are in the order of the triangles) </summary>
        internal bool UsedCoverFacets;

        bool has_covers { get { return coverTris != null; } }

        // (probe only) timers in ticks and counts
        static readonly List<long[]> AllDB = new List<long[]>(); [ThreadStatic] static long[] tdb; internal static long[] DB { get { var d = new long[64]; lock (AllDB) foreach (var t in AllDB) for (int i = 0; i < 64; ++i) d[i] += t[i]; return d; } } static void add(int i, long v) { if (tdb == null) { tdb = new long[128]; lock (AllDB) AllDB.Add(tdb); } tdb[i] += v; }
        public static string Timers() { long[] DB = ExactMeshArrangement.DB; double f = 1000.0 / System.Diagnostics.Stopwatch.Frequency; return string.Format(System.Globalization.CultureInfo.InvariantCulture, "point_ms={0:F0} n={1} comps={2} planes={3} near={4} load_ms={5:F0} n={6} side_n={7} line_ms={8:F0} n={9} meet_ms={10:F0} n={11} dropped={12} tests={13} strict_ms={14:F0} facet_ms={15:F0} filter_ms={16:F0} n={17} minmax_ms={18:F0} n={19} linecomps={20} ora_n={23} ora_ms={24:F0} gc={21} hist={22}", DB[0]*f, DB[1], DB[2], DB[3], DB[4], DB[5]*f, DB[6], DB[7], DB[8]*f, DB[9], DB[10]*f, DB[11], DB[12], DB[13], DB[14]*f, DB[15]*f, DB[16]*f, DB[17], DB[18]*f, DB[19], DB[20], GC.CollectionCount(0)+"/"+GC.CollectionCount(1)+"/"+GC.CollectionCount(2), string.Join(",", new ArraySegment<long>(DB, 32, 20)), DB[51], DB[52]*f); }
        sealed class CoverScratch
        {
            public readonly List<int> Hits = new List<int>(), PointHits = new List<int>(), Near = new List<int>();
            public readonly List<CoverInterval> Found = new List<CoverInterval>(), Used = new List<CoverInterval>();
            public FourWords Lo, Hi;        // the exact ends of the line at hand, computed when a plane first needs them
            public readonly double[] Points = new double[20];       // covered_line_filter: four points with their error and order key
            public sbyte[] S0 = new sbyte[32], S1 = new sbyte[32];
            // the exact points asked for last, by id modulo their number: the lines of a triangle share ends
            public readonly FourWords[] Recent = new FourWords[1024];
            public readonly int[] RecentId = new int[1024];
            public object RecentOf;
            // per component the plane that was found to have the last line in front of it: tried first, the lines of a triangle are near each other (it only says earlier what
            // the loop over the planes says)
            public int[] LastOut = new int[0];
        }

        // a component that can have a point: strictly inside all its planes (exact), or on one of the planes Near that pass by the point. Side: the exact side to these, where known
        internal struct CoverAtPoint
        {
            public int Component;
            public bool Strict;
            public int[] Near;
            public sbyte[] Side;
        }

        // four integers, a plane (A, B, C, D) or a point (X, Y, Z, W), for the signs of A X + B Y + C Z - D W: first as double words with a certified error, and as limbs
        // where these cannot decide. Many planes pass nearer to a point than its approximation can tell (the outer planes of the pieces along a flat or
        // slightly bent face), so the signs after the first filter are the main cost here (#2363)
        internal sealed class FourWords
        {
            public readonly ExactPoint3 Point;      // (of a point)
            public Vector3d Hi, Lo;                 // (of a point: its input coordinates as double words, and a bound of their errors; near_side)
            public double Err;
            public List<CoverAtPoint> Covers;       // (of a point: covers_at_point, when first needed)
            readonly BigInteger v0, v1, v2, v3;
            readonly DoubleWord w0, w1, w2, w3;
            PreparedLimbs limbs;        // (when first needed: whoever stores it, the same value)

            public FourWords(ExactPoint3 x) : this(x.X, x.Y, x.Z, x.W) { Point = x; }

            public FourWords(BigInteger a, BigInteger b, BigInteger c, BigInteger d)
            {
                v0 = a; v1 = b; v2 = c; v3 = d;
                // one power of two for the four values (it changes no sign), so that a product of two sums of products stays in the range of DoubleWord (2^480)
                long bits = Math.Max(Math.Max(ExactPoint3.BitLength(a), ExactPoint3.BitLength(b)), Math.Max(ExactPoint3.BitLength(c), ExactPoint3.BitLength(d)));
                int scale = (int)Math.Min(0, Bits - bits);
                w0 = Word(a, scale); w1 = Word(b, scale); w2 = Word(c, scale); w3 = Word(d, scale);
            }

            const int Bits = 116;

            // v 2^scale. Each value keeps its own leading bits: D is far larger than A, B and C (by the size of the coordinates). The first two doubles of the leading 120 bits
            // leave at most 2^-53 of the second one, and the bits behind the 120 less than 2^-119 of v: together below 2^-104 of v
            public static DoubleWord Word(BigInteger v, int scale)
            {
                int behind = (int)Math.Max(0, ExactPoint3.BitLength(v) - 120);
                v >>= behind;
                double hi = ExactPoint3.ToDoubleNearest(v), lo = ExactPoint3.ToDoubleNearest(v - new BigInteger(hi));
                hi = ExactPoint3.ScaleB(hi, behind + scale);
                if (v.IsZero == false && Math.Abs(hi) < Smallest)
                    return DoubleWord.Invalid;
                return new DoubleWord(hi, ExactPoint3.ScaleB(lo, behind + scale), Math.Abs(hi) * Rest);
            }

            const double Smallest = 1.0842021724855044e-19 * 1.0842021724855044e-19 * 1.0842021724855044e-19 * 1.0842021724855044e-19;     // 2^-252: far inside the range rule of DoubleWord
            const double Rest = 4.930380657631324e-32;          // 2^-104

            // A X + B Y + C Z - D W, up to the powers of two of the plane and of the point
            [MethodImpl(JitHints.Optimize)]
            public static DoubleWord Value(FourWords plane, FourWords x)
            {
                return plane.w0 * x.w0 + plane.w1 * x.w1 + (plane.w2 * x.w2 - plane.w3 * x.w3);
            }

            // its sign, exact
            [MethodImpl(JitHints.Optimize)]
            public static int Side(FourWords plane, FourWords x, bool filter)
            {
                if (filter) {
                    int s = Value(plane, x).Sign;
                    if (s != 0)
                        return s;
                }
                return PreparedLimbs.PlaneSide(plane.prepared(), x.prepared());
            }

            PreparedLimbs prepared()
            {
                PreparedLimbs l = System.Threading.Volatile.Read(ref limbs);
                if (l == null) {
                    l = new PreparedLimbs(v0, v1, v2, v3);
                    System.Threading.Volatile.Write(ref limbs, l);
                }
                return l;
            }
        }

        // the open part of a line inside one component: between the points where the line meets the planes A and B (keys as in PlaneOf; -1: beyond
        // the line's end); TA, TB their approximate parameters and EA, EB the errors
        struct CoverInterval
        {
            public int Component, A, B;
            public double TA, TB, EA, EB;
        }

        // the components of CoverMesh, its non-degenerate triangles by component (after build_triangles)
        [MethodImpl(JitHints.Optimize)]
        void build_covers(List<int> coverTids)
        {
            var root = new int[CoverMesh.MaxVertexID];
            for (int i = 0; i < root.Length; ++i) root[i] = i;
            foreach (int tid in coverTids) {
                Index3i t = CoverMesh.GetTriangle(tid);
                int a = find_root(root, t.a), b = find_root(root, t.b);
                if (a != b) root[Math.Max(a, b)] = Math.Min(a, b);
                a = find_root(root, t.a); b = find_root(root, t.c);
                if (a != b) root[Math.Max(a, b)] = Math.Min(a, b);
            }
            var component = new Dictionary<int, int>();
            var lists = new List<List<int>>();
            for (int k = 0; k < coverTids.Count; ++k) {
                if (triDegenerate[coverFirst + k])
                    continue;
                int r = find_root(root, CoverMesh.GetTriangle(coverTids[k]).a), c;
                if (component.TryGetValue(r, out c) == false) {
                    component[r] = c = lists.Count;
                    lists.Add(new List<int>());
                }
                lists[c].Add(coverFirst + k);
            }
            // only closed components cover: each edge as often in one direction as in the other (a polyhedron that was built from parts with their own vertices
            // is several open components here, and the planes of a part alone bound a larger region)
            var open = new bool[lists.Count];
            var balance = new Dictionary<long, int>(3 * coverTids.Count, EdgeKeyComparer.Instance);
            foreach (int tid in coverTids) {
                Index3i t = CoverMesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3], n;
                    long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                    balance.TryGetValue(key, out n);
                    balance[key] = n + (a < b ? 1 : -1);
                }
            }
            foreach (int tid in coverTids) {
                Index3i t = CoverMesh.GetTriangle(tid);
                int c;
                if (component.TryGetValue(find_root(root, t.a), out c) == false)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3];
                    open[c] |= balance[a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a] != 0;
                }
            }
            coverTris = new List<int>(coverTids.Count);
            coverStart = new List<int>(lists.Count + 1);
            var boxes = new List<AxisAlignedBox3d>(lists.Count);
            CoversNotPositive = CoversNearNegative = 0;
            if (CoversMayBeNegative)
                exclude_negative(lists, open);
            // one triangle for each plane of a component
            var planes = new List<int>[lists.Count];
            gParallel.ForRange(lists.Count, (i) => {
                if (open[i])
                    return;
                var distinct = new List<int>();
                foreach (int ti in lists[i]) {
                    bool known = false;
                    for (int k = 0; k < distinct.Count && known == false; ++k)
                        known = same_side(distinct[k], ti);
                    if (known == false)
                        distinct.Add(ti);
                }
                planes[i] = distinct;
            });
            for (int i = 0; i < lists.Count; ++i) {
                if (open[i])
                    continue;
                coverStart.Add(coverTris.Count);
                foreach (int ti in planes[i])
                    coverTris.Add(ti);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int ti in lists[i]) {
                    for (int k = 0; k < 3; ++k)
                        box.Contain(approx[triCorners[ti][k]]);
                }
                boxes.Add(box);
            }
            coverStart.Add(coverTris.Count);
            coverTree = new TriangleBoxTree(boxes);
            coverWords = new FourWords[coverTris.Count];
            coverPlane = new int[coverTris.Count];
            coverApprox = new double[4 * coverTris.Count];
            coverLocal = new double[6 * coverTris.Count];
            gParallel.ForRange(coverTris.Count, (k) => {
                InputTriangle t = Triangles[coverTris[k]];
                Array.Copy(t.PlaneApprox, 0, coverApprox, 4 * k, 4);
                Array.Copy(t.PlaneApprox, 0, coverLocal, 6 * k, 3);
                Vector3d v = t.V0;
                coverLocal[6 * k + 3] = v.x; coverLocal[6 * k + 4] = v.y; coverLocal[6 * k + 5] = v.z;
            });
            CoverComponents = boxes.Count;
            UsedCoverFacets = CoverFacets;
            if (CoverFacets) {
                facetTris = new List<int>(coverTids.Count);
                facetStart = new List<int>(lists.Count + 1);
                var used = new int[coverTids.Count];
                for (int k = 0; k < used.Length; ++k) used[k] = -1;
                for (int i = 0, c = 0; i < lists.Count; ++i) {
                    if (open[i])
                        continue;
                    facetStart.Add(facetTris.Count);
                    foreach (int ti in lists[i]) {
                        used[ti - coverFirst] = c;
                        facetTris.Add(ti);
                    }
                    c++;
                }
                facetStart.Add(facetTris.Count);
                edgeParts = new EdgeParts[3 * coverFirst];
                find_facets(used);
                flatEdges = new byte[coverTids.Count];
                gParallel.ForRange(facetStart.Count - 1, (c) => find_flat_edges(c, coverTids));
            }
        }

        // CoversMayBeNegative: marks as open (no cover) the components not shown positive and those whose box meets the box of one
        void exclude_negative(List<List<int>> lists, bool[] open)
        {
            var boxes = new AxisAlignedBox3d[lists.Count];
            var negative = new List<AxisAlignedBox3d>();
            // (open components are parts of polyhedra: only all of them together have winding number 0 outside their box)
            AxisAlignedBox3d parts = AxisAlignedBox3d.Empty;
            bool anyParts = false;
            for (int i = 0; i < lists.Count; ++i) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                Vector3d sum = Vector3d.Zero;
                foreach (int ti in lists[i])
                    for (int k = 0; k < 3; ++k) {
                        Vector3d x = approx[triCorners[ti][k]];
                        box.Contain(x);
                        sum += x;
                    }
                // (the approximations are off by a few units in the last place)
                double pad = 1e-9 * ((box.Max.x - box.Min.x) + (box.Max.y - box.Min.y) + (box.Max.z - box.Min.z));
                var margin = new Vector3d(pad, pad, pad);
                box.Contain(box.Min - margin);
                box.Contain(box.Max + margin);
                boxes[i] = box;
                if (open[i]) {
                    parts.Contain(box);
                    anyParts = true;
                } else if (inside_all_planes(lists[i], sum / (3 * lists[i].Count)) == false) {
                    negative.Add(box);
                    open[i] = true;
                    CoversNotPositive++;
                }
            }
            if (anyParts)
                negative.Add(parts);
            if (negative.Count == 0)
                return;
            var tree = new TriangleBoxTree(negative);
            var hits = new List<int>();
            for (int i = 0; i < lists.Count; ++i) {
                if (open[i])
                    continue;
                hits.Clear();
                tree.Query(boxes[i], hits);
                if (hits.Count > 0) {
                    open[i] = true;
                    CoversNearNegative++;
                }
            }
        }

        bool inside_all_planes(List<int> tris, Vector3d x)
        {
            foreach (int ti in tris) {
                double err, v = plane_value(Triangles[ti].PlaneApprox, 0, x, 0, out err);
                if (!(v < -err))
                    return false;
            }
            return true;
        }

        internal static int find_root(int[] root, int x)
        {
            while (root[x] != x)
                x = root[x] = root[root[x]];
            return x;
        }

        // the planes of s and t are equal and have the same side in front (nearly parallel in doubles, then exact)
        bool same_side(int s, int t)
        {
            double[] a = Triangles[s].PlaneApprox, b = Triangles[t].PlaneApprox;
            Vector3d m = new Vector3d(a[0], a[1], a[2]), n = new Vector3d(b[0], b[1], b[2]);
            double mm = m.LengthSquared, nn = n.LengthSquared, x = m.Cross(n).LengthSquared;
            if (m.Dot(n) <= 0 || x > 1e-16 * mm * nn)
                return false;
            return same_plane(Triangles[s].P, Triangles[t].P);
        }

        // the exact words and the key of every cover plane, and the facets by plane, before the parallel use
        void prepare_covers()
        {
            recentKey = new object();
            gParallel.ForRange(coverTris.Count, (k) => {
                Plane p = Triangles[coverTris[k]].P;
                coverWords[k] = new FourWords(p.A, p.B, p.C, p.D);
                coverPlane[k] = CanonicalPlane(4 * coverTris[k]);
            });
            coverEntry = new int[Triangles.Count - coverFirst];
            for (int k = 0; k < coverTris.Count; ++k)
                coverEntry[coverTris[k] - coverFirst] = k;
            if (UsedCoverFacets == false)
                return;
            convex = new bool[facetStart.Count - 1];
            gParallel.ForRange(convex.Length, (c) => {
                bool all = true;
                for (int k = coverStart[c]; k < coverStart[c + 1] && all; ++k)
                    for (int f = facetStart[c]; f < facetStart[c + 1] && all; ++f)
                        all = side_of(facetTris[f], coverTris[k]) <= 0;
                convex[c] = all;
            });
            facetEdges = new FourWords[3 * (Triangles.Count - coverFirst)];
            facetOrder = new int[facetTris.Count];
            planeStart = new int[coverTris.Count + 1];
            gParallel.ForRange(facetStart.Count - 1, (c) => {
                for (int f = facetStart[c]; f < facetStart[c + 1]; ++f) {
                    int u = facetTris[f], k = coverStart[c], plane = CanonicalPlane(4 * u);
                    while (k < coverStart[c + 1] && coverPlane[k] != plane) ++k;
                    if (k == coverStart[c + 1])         // (equal planes can have different keys: CanonicalPlane)
                        for (k = coverStart[c]; same_side(coverTris[k], u) == false; ) ++k;
                    coverEntry[u - coverFirst] = k;
                }
            });
            foreach (int u in facetTris)
                planeStart[coverEntry[u - coverFirst] + 1]++;
            for (int k = 0; k < coverTris.Count; ++k)
                planeStart[k + 1] += planeStart[k];
            var next = new int[coverTris.Count];
            Array.Copy(planeStart, next, next.Length);
            foreach (int u in facetTris)
                facetOrder[next[coverEntry[u - coverFirst]]++] = u;
            facetApprox = new double[12 * facetOrder.Length];
            gParallel.ForRange(facetOrder.Length, (f) => Array.Copy(Triangles[facetOrder[f]].PlaneApprox, 4, facetApprox, 12 * f, 12));
        }

        /// <summary>
        /// The covers are asked only where a pair of triangles brings at least this many crossings of cut lines (0: always). A pair costs the same whether its line is covered or not;
        /// what the covers save are the pieces, and these come from the crossings. Many narrow triangles around an axis are in many pairs with boxes that overlap, but few of their
        /// lines cross
        /// </summary>
        internal double CoverMinCrossings;
        /// <summary> or where the triangles in at least DeepLines pairs alone bring at least this many crossings: a few deep places in a large input </summary>
        internal double CoverMaxCrossings = double.MaxValue;
        const int DeepLines = 50;
        /// <summary>
        /// of the last Compute with covers: the crossings per pair and those in the triangles with many lines (covers_pay). CoversDoNotPay: they are too few, and Compute stopped before it cut
        /// anything; the caller starts again without covers, so that everything that needs all lines is there again (ExactMeshBoolean)
        /// </summary>
        internal double CoverCrossings, CoverDeepCrossings;
        internal bool CoversDoNotPay;

        // m lines in a triangle cross in at most m (m - 1) / 2 points. The sum of these over all triangles, per pair
        bool covers_pay(List<long> pairs)
        {
            var count = new int[Triangles.Count];
            foreach (long pr in pairs) {
                ++count[(int)(pr >> 32)];
                ++count[(int)(pr & 0xFFFFFFFF)];
            }
            double sum = 0, deep = 0;
            foreach (int m in count) {
                double crossings = 0.5 * m * (m - 1.0);
                sum += crossings;
                if (m >= DeepLines)
                    deep += crossings;
            }
            CoverCrossings = sum / Math.Max(1, pairs.Count);
            CoverDeepCrossings = deep;
            return coreCulled > 0 || CoverCrossings >= CoverMinCrossings || deep >= CoverMaxCrossings;
        }

        // the triangles with all three corners certainly strictly inside one cover (a kernel is convex, so the whole triangle is): no part of them is on the result's
        // boundary, and the lines in which they cut other triangles are covered too, so they are in no pair and give no piece. In doubles with their error bounds;
        // a triangle that is missed only stays
        // (probe only, no proof) everything nearer than Ora * d to the input counts as covered: the upper limit of what an inner cover can save
        internal static double Ora = double.Parse(Environment.GetEnvironmentVariable("ORA") ?? "0", System.Globalization.CultureInfo.InvariantCulture);
        static DMeshAABBTree3 oraTree; static DMesh3 oraMesh;
        internal static long OraTicks, OraCalls;
        double ora_dist(Vector3d x)
        {
            Vector3d v = new Vector3d(ExactPoint3.ScaleB(x.x + centerD[0], ScaleExp), ExactPoint3.ScaleB(x.y + centerD[1], ScaleExp), ExactPoint3.ScaleB(x.z + centerD[2], ScaleExp));
            int id = oraTree.FindNearestTriangle(v, 1.5 * ExactMeshBoolean.CensusD);
            return id < 0 ? double.MaxValue : Math.Sqrt(MeshQueries.TriangleDistance(oraMesh, id, v).DistanceSquared) / ExactMeshBoolean.CensusD;
        }
        internal static double CoreMin = double.Parse(Environment.GetEnvironmentVariable("COREMIN") ?? "0", System.Globalization.CultureInfo.InvariantCulture);
        internal static long CoreNodes;
        sealed class CoreNode { public Vector3d C; public double H; public int State; public CoreNode[] Kids; }     // state 1 inside, 2 not, 3 mixed
        static CoreNode coreRoot; static bool coreOff; internal static double CoreAreaCells; static List<Segment3d> coreRim;
        static int core_state(CoreNode n)
        {
            double D = ExactMeshBoolean.CensusD, r = 1.7320508075688776 * n.H;
            int id = oraTree.FindNearestTriangle(n.C, Ora * D + r);
            double dist = id < 0 ? double.MaxValue : Math.Sqrt(MeshQueries.TriangleDistance(oraMesh, id, n.C).DistanceSquared);
            System.Threading.Interlocked.Increment(ref CoreNodes);
            if (dist + r < Ora * D && coreRim != null)
                foreach (Segment3d e in coreRim) if (Math.Sqrt(e.DistanceSquared(n.C)) < Ora * D + r) return 2 * n.H <= CoreMin * D ? 2 : 3;      // (the polyhedra do not reach around a rim)
            return dist + r < Ora * D ? 1 : dist - r >= Ora * D || 2 * n.H <= CoreMin * D ? 2 : 3;
        }
        static int core_query(CoreNode n, in Vector3d lo, in Vector3d hi)
        {
            if (lo.x > n.C.x + n.H || lo.y > n.C.y + n.H || lo.z > n.C.z + n.H || hi.x < n.C.x - n.H || hi.y < n.C.y - n.H || hi.z < n.C.z - n.H) return 0;
            int st = System.Threading.Volatile.Read(ref n.State);
            if (coreOff) return 2;
            if (st == 0) { st = core_state(n); System.Threading.Volatile.Write(ref n.State, st); }
            if (st < 3) return st;
            CoreNode[] kids = System.Threading.Volatile.Read(ref n.Kids);
            if (kids == null) {
                kids = new CoreNode[8]; double h = 0.5 * n.H;
                for (int i = 0; i < 8; ++i) kids[i] = new CoreNode() { H = h, C = n.C + new Vector3d((i & 1) != 0 ? h : -h, (i & 2) != 0 ? h : -h, (i & 4) != 0 ? h : -h) };
                kids = System.Threading.Interlocked.CompareExchange(ref n.Kids, kids, null) ?? kids;
            }
            int m = 0;
            for (int i = 0; i < 8 && m != 3; ++i) m |= core_query(kids[i], lo, hi);
            return m;
        }
        internal int ora_cell(Vector3d a, Vector3d b, Vector3d c)      // 1 inside, 0 mixed, -1 outside
        {
            if (CoreMin > 0) {
                double sc = ExactPoint3.ScaleB(1, ScaleExp);
                var o = new Vector3d(centerD[0], centerD[1], centerD[2]);
                Vector3d lo = sc * (new Vector3d(Math.Min(a.x, Math.Min(b.x, c.x)), Math.Min(a.y, Math.Min(b.y, c.y)), Math.Min(a.z, Math.Min(b.z, c.z))) + o), hi = sc * (new Vector3d(Math.Max(a.x, Math.Max(b.x, c.x)), Math.Max(a.y, Math.Max(b.y, c.y)), Math.Max(a.z, Math.Max(b.z, c.z))) + o), w = 1e-12 * (coreRoot.H + coreRoot.C.Length) * Vector3d.One;
                lo -= w; hi += w;
                int q = core_query(coreRoot, lo, hi);
                return q == 1 ? 1 : q == 3 ? 0 : -1;
            }
            Vector3d m = (a + b + c) / 3;
            double r = Math.Sqrt(Math.Max((a - m).LengthSquared, Math.Max((b - m).LengthSquared, (c - m).LengthSquared))) * ExactPoint3.ScaleB(1, ScaleExp) / ExactMeshBoolean.CensusD;
            double d = ora_dist(m);
            return d + r < Ora ? 1 : d - r >= Ora ? -1 : 0;
        }
        bool ora_all(Vector3d a, Vector3d b, Vector3d c, int depth)
        {
            int st = ora_cell(a, b, c);
            if (st != 0) return st > 0;
            if (depth >= 8) return false;
            double ab = (a - b).LengthSquared, bc = (b - c).LengthSquared, ca = (c - a).LengthSquared;
            if (bc >= ab && bc >= ca) { Vector3d w = a; a = b; b = c; c = w; } else if (ca >= ab) { Vector3d w = c; c = b; b = a; a = w; }
            Vector3d m = 0.5 * (a + b);
            return ora_all(a, m, c, depth + 1) && ora_all(m, b, c, depth + 1);
        }
        static void ora_init() { if (Ora > 0 && oraMesh != ExactMeshBoolean.CensusMesh) { oraMesh = ExactMeshBoolean.CensusMesh; oraTree = new DMeshAABBTree3(oraMesh, true); coreRim = null; foreach (int e in oraMesh.BoundaryEdgeIndices()) { Index2i ev = oraMesh.GetEdgeV(e); (coreRim ?? (coreRim = new List<Segment3d>())).Add(new Segment3d(oraMesh.GetVertex(ev.a), oraMesh.GetVertex(ev.b))); } var bb = oraMesh.CachedBounds; coreRoot = new CoreNode() { C = bb.Center, H = 0.5 * Math.Max(bb.Width, Math.Max(bb.Height, bb.Depth)) + 2 * ExactMeshBoolean.CensusD }; CoreNodes = 0; double area = 0; foreach (int t in oraMesh.TriangleIndices()) area += oraMesh.GetTriArea(t); double hc = CoreMin * ExactMeshBoolean.CensusD; CoreAreaCells = area / (hc * hc); coreOff = CoreMin > 0 && CoreAreaCells > 1e6; } }
        int coreCulled;
        void cull_covered()
        {
            coreCulled = 0;
            ora_init();
            string uf = Environment.GetEnvironmentVariable("ORA2R"); byte[] useful = uf == null ? null : System.IO.File.ReadAllBytes(uf);
            if (useful != null && useful.Length != coverFirst) throw new Exception("ORA2 " + useful.Length + " " + coverFirst);
            gParallel.ForRange(coverFirst, (ti) => {
                if (triDegenerate[ti] || Culled[ti])
                    return;
                Index3i t = triCorners[ti];
                if (Ora > 0 && ora_all(approx[t.a], approx[t.b], approx[t.c], 0)) { Culled[ti] = true; System.Threading.Interlocked.Increment(ref coreCulled); return; }
                if (useful != null && useful[ti] == 0) { Culled[ti] = true; return; }
                double[] q = (coverScratch ?? (coverScratch = new CoverScratch())).Points;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int k = 0; k < 3; ++k) {
                    Vector3d x = approx[t[k]];
                    q[5 * k] = x.x; q[5 * k + 1] = x.y; q[5 * k + 2] = x.z; q[5 * k + 3] = approxErr[t[k]];
                    box.Contain(x);
                }
                if (find_cover(box, q, 3))
                    Culled[ti] = true;
            });
            CoverCulled = 0;
            for (int ti = 0; ti < coverFirst; ++ti)
                if (Culled[ti])
                    CoverCulled++;
        }

        // the side of point id to the plane of triangle ti: -1 behind it (inside), 0 on it, +1 in front. Exact
        [MethodImpl(JitHints.Optimize)]
        int cover_side(int id, int ti)
        {
            double err, v = plane_value(Triangles[ti].PlaneApprox, 0, approx[id], approxErr[id], out err);
            if (DisableFilters == false && (v > err || v < -err))
                return v > 0 ? 1 : -1;
            if (OnPlaneByConstruction(id, CanonicalPlane(4 * ti)))
                return 0;
            ExactPoint3 x = Exact(id);
            Plane p = Triangles[ti].P;
            return ExactLimbSigns.PlaneSide(p.A, p.B, p.C, p.D, x.X, x.Y, x.Z, x.W);
        }

        // cover_side after the filter, for an end of the line at hand (loaded: its exact point, kept for the next plane) and the cover plane k
        [MethodImpl(JitHints.Optimize)]
        int end_side(int id, int k, ref FourWords loaded)
        {
            load_end(id, ref loaded);
            int side = near_side(k, loaded);
            if (side != Unknown)
                return side;
            if (on_plane_by_construction(id, k))
                return 0;
            int res = FourWords.Side(coverWords[k], loaded, DisableFilters == false); add(7, 1); add(32 + 2 * (int)keys[id].Kind + (res == 0 ? 1 : 0), 1);
            return res;
        }

        bool on_plane_by_construction(int id, int k)
        {
            return corner_in_plane(id, k) || OnPlaneByConstruction(id, CanonicalPlane(4 * coverTris[k]));
        }

        // the point id is a corner of a triangle of the component in the cover plane k: at a corner of the input the planes of all polyhedra around it pass through one point
        bool corner_in_plane(int id, int k)
        {
            if (UsedCoverFacets == false)
                return has_corner(coverTris[k], id);
            for (int f = planeStart[k]; f < planeStart[k + 1]; ++f)
                if (has_corner(facetOrder[f], id))
                    return true;
            return false;
        }

        bool has_corner(int ti, int id)
        {
            Index3i c = triCorners[ti];
            return c.a == id || c.b == id || c.c == id;
        }

        // the side of the point to the cover plane k where doubles can tell, else Unknown. The plane is taken through a corner of its triangle, which is exact in doubles, and the
        // point as a double word: the error is relative to the distance from that corner and not to the coordinates, so that planes which really pass by the point are all that is left.
        // With u = 2^-53, d = (Hi - corner) + Lo has at most 2 u |d| + u |Lo| and the error Err, each coefficient u, the products u and the two sums 2 u: below 8 u (the constant U below is 2 u) of the
        // sum of the absolute terms, and the rest (Lo is at most u |Hi|, so u |Lo| is below 2^-105 |Hi|) is in the bound Err
        [MethodImpl(JitHints.Optimize)]
        int near_side(int k, FourWords p)
        {
            if (DisableFilters)
                return Unknown;
            double err, v = local_value(k, p, out err);
            return v > err ? 1 : v < -err ? -1 : Unknown;
        }

        [MethodImpl(JitHints.Optimize)]
        double local_value(int k, FourWords p, out double err)
        {
            int o = 6 * k;
            double[] q = coverLocal;
            double a = q[o] * ((p.Hi.x - q[o + 3]) + p.Lo.x), b = q[o + 1] * ((p.Hi.y - q[o + 4]) + p.Lo.y), c = q[o + 2] * ((p.Hi.z - q[o + 5]) + p.Lo.z);
            err = 1.01 * (8 * U * (Math.Abs(a) + Math.Abs(b) + Math.Abs(c)) + (Math.Abs(q[o]) + Math.Abs(q[o + 1]) + Math.Abs(q[o + 2])) * p.Err);
            return a + b + c;
        }

        // the input coordinates of the exact point x as double words
        void set_local(FourWords p)
        {
            ExactPoint3 x = p.Point;
            DoubleWord w = FourWords.Word(x.W, 0), dx = DoubleWord.Div(FourWords.Word(x.X + Center[0] * x.W, 0), w), dy = DoubleWord.Div(FourWords.Word(x.Y + Center[1] * x.W, 0), w),
                dz = DoubleWord.Div(FourWords.Word(x.Z + Center[2] * x.W, 0), w);
            p.Hi = new Vector3d(ExactPoint3.ScaleB(dx.Hi, ScaleExp), ExactPoint3.ScaleB(dy.Hi, ScaleExp), ExactPoint3.ScaleB(dz.Hi, ScaleExp));
            p.Lo = new Vector3d(ExactPoint3.ScaleB(dx.Lo, ScaleExp), ExactPoint3.ScaleB(dy.Lo, ScaleExp), ExactPoint3.ScaleB(dz.Lo, ScaleExp));
            // (an underflow of a scaled value is below the smallest normal double)
            p.Err = ExactPoint3.ScaleB(dx.Err + dy.Err + dz.Err, ScaleExp) + 4.930380657631324e-32 * (Math.Abs(p.Hi.x) + Math.Abs(p.Hi.y) + Math.Abs(p.Hi.z)) + 1e-300;
        }

        // the exact point of an end of the line at hand, not stored for others (publish_exact would serialize the threads on its lock, for points of which most
        // are left out). Computed also if another thread has stored it: that one is reduced, its double words differ in the last bits, and with them which of two covers that end
        // at the same place is taken (choose_covers), so the number of pieces depended on the threads
        void load_end(int id, ref FourWords loaded)
        {
            if (loaded != null)
                return;
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); load_end0(id, ref loaded); add(5, System.Diagnostics.Stopwatch.GetTimestamp() - t0); add(6, 1);
        }
        void load_end0(int id, ref FourWords loaded)
        {
            CoverScratch s = coverScratch ?? (coverScratch = new CoverScratch());
            int at = id & (s.Recent.Length - 1);
            if (s.RecentOf != recentKey) {
                Array.Clear(s.Recent, 0, s.Recent.Length);
                s.RecentOf = recentKey;
                s.LastOut = new int[coverStart.Count - 1];
                for (int c = 0; c < s.LastOut.Length; ++c) s.LastOut[c] = coverStart[c];
            }
            if (s.Recent[at] == null || s.RecentId[at] != id) {
                s.Recent[at] = new FourWords(keys[id].Kind == PointKind.Input ? Exact(id) : compute_exact(keys[id], false));
                set_local(s.Recent[at]);
                s.RecentId[at] = id;
            }
            loaded = s.Recent[at];
        }

        // the point where the boundary of t (sides s0, s1, s2 to the plane, not all 0) meets the plane, as approximations; false: fewer than two
        [MethodImpl(JitHints.Optimize)]
        bool approx_plane_points(InputTriangle t, int s0, int s1, int s2, double[] pa, double[] q, int at)
        {
            Index3i c = t.Corners;
            int n = 0;
            for (int k = 0; k < 3; ++k) {
                int sa = k == 0 ? s0 : k == 1 ? s1 : s2, sb = k == 0 ? s1 : k == 1 ? s2 : s0;
                Vector3d x; double e;
                if (sa == 0) {
                    x = approx[c[k]]; e = approxErr[c[k]];
                } else if (sa * sb < 0) {
                    int a = c[k], b = c[(k + 1) % 3];
                    double esp, esq;
                    double sp = plane_value(pa, 0, approx[a], approxErr[a], out esp), sq = plane_value(pa, 0, approx[b], approxErr[b], out esq);
                    x = segment_point(approx[a], approxErr[a], approx[b], approxErr[b], sp, esp, sq, esq, out e);
                } else
                    continue;
                if (n == 2 || finite(x) == false)
                    return false;
                int o = at + 5 * n++;
                q[o] = x.x; q[o + 1] = x.y; q[o + 2] = x.z; q[o + 3] = e;
                double ek;
                q[o + 4] = order_key(x, e, out ek);
                if (!(ek < double.MaxValue)) return false;
            }
            return n == 2;
        }

        // true: the line in which t and u meet lies strictly inside one component (decided in doubles with their error bounds, before any point is made)
        [MethodImpl(JitHints.Optimize)]
        bool covered_line_filter(InputTriangle t, int st0, int st1, int st2, InputTriangle u, int su0, int su1, int su2) { long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); bool r = covered_line_filter0(t, st0, st1, st2, u, su0, su1, su2); add(16, System.Diagnostics.Stopwatch.GetTimestamp() - t0); add(17, 1); return r; }
        bool covered_line_filter0(InputTriangle t, int st0, int st1, int st2, InputTriangle u, int su0, int su1, int su2)
        {
            if (DisableFilters)
                return false;
            double[] q = (coverScratch ?? (coverScratch = new CoverScratch())).Points;
            if (approx_plane_points(t, st0, st1, st2, u.PlaneApprox, q, 0) == false || approx_plane_points(u, su0, su1, su2, t.PlaneApprox, q, 10) == false)
                return false;
            // the ends of the common part are the second and third of the four points along the line: by the approximate order, and every point that
            // the errors do not separate from them
            double k0 = q[4], k1 = q[9], k2 = q[14], k3 = q[19], w;
            if (k0 > k1) { w = k0; k0 = k1; k1 = w; }
            if (k2 > k3) { w = k2; k2 = k3; k3 = w; }
            double lo = MathUtil.MaxExact(k0, k2), hi = MathUtil.MinExact(k1, k3), tol = 0;
            for (int i = 0; i < 4; ++i) {
                double ek;
                order_key(new Vector3d(q[5 * i], q[5 * i + 1], q[5 * i + 2]), q[5 * i + 3], out ek);
                tol = MathUtil.MaxExact(tol, ek);
            }
            tol *= 2.1;
            int n = 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int i = 0; i < 4; ++i) {
                double k = q[5 * i + 4];
                if (Math.Abs(k - lo) > tol && Math.Abs(k - hi) > tol)
                    continue;
                for (int j = 0; j < 4; ++j)
                    q[5 * n + j] = q[5 * i + j];
                box.Contain(new Vector3d(q[5 * n], q[5 * n + 1], q[5 * n + 2]));
                n++;
            }
            return find_cover(box, q, n);
        }

        // some component has the n points of q (their approximations in box) certainly strictly inside
        [MethodImpl(JitHints.Optimize)]
        bool find_cover(AxisAlignedBox3d box, double[] q, int n)
        {
            int last = lastCover;
            if (last < coverStart.Count - 1 && covered_by(last, q, n))
                return true;
            CoverScratch s = coverScratch ?? (coverScratch = new CoverScratch());
            s.Hits.Clear();
            coverTree.Query(box, s.Hits);
            foreach (int c in s.Hits)
                if (c != last && covered_by(c, q, n)) {
                    lastCover = c;
                    return true;
                }
            return false;
        }

        [MethodImpl(JitHints.Optimize)]
        bool covered_by(int c, double[] q, int n)
        {
            for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                for (int i = 0; i < n; ++i) {
                    double err, v = plane_value(coverApprox, 4 * k, new Vector3d(q[5 * i], q[5 * i + 1], q[5 * i + 2]), q[5 * i + 3], out err);
                    if (!(v < -err))
                        return false;
                }
            }
            return true;
        }

        /// <summary>
        /// The parts of the segment lo-hi (lo before hi in the order of ComparePoints), which lies in the planes k1 and k2, that are not strictly inside
        /// a component: appended to parts, a single point as a segment with equal ends. Exact; the covers that are tried are a choice, a cover
        /// left out only leaves more. x and y are the triangles that meet in the line (y the owner of the edge where both are in one plane): on_facet. The parts on facets
        /// are exact and complete, so that all triangles that have the line keep the same.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        void uncovered_parts0(int lo, int hi, int k1, int k2, int x, int y, int line, List<Segment> parts)
        {
            CoverScratch s = coverScratch ?? (coverScratch = new CoverScratch());
            s.Hits.Clear(); s.Found.Clear(); s.Used.Clear();
            s.Lo = s.Hi = null;
            covers_near(lo, hi, s.Hits);
            System.Threading.Interlocked.Increment(ref CoverLines);
            int planeX = CanonicalPlane(4 * (x < 0 ? ~x : x)), planeY = CanonicalPlane(4 * y);
            long t2 = System.Diagnostics.Stopwatch.GetTimestamp(); try {
            for (int i = 0; i < s.Hits.Count; ++i) {
                CoverInterval v;
                bool outside;
                if (cover_interval(s, s.Hits[i], lo, hi, planeX, planeY, out v, out outside) == false) {
                    if (outside && UsedCoverFacets && convex[s.Hits[i]])
                        s.Hits[i] = -1;         // (on none of its facets)
                    continue;
                }
                if (v.A < 0 && v.B < 0) {
                    System.Threading.Interlocked.Increment(ref CoverLinesDropped);
                    return;
                }
                s.Found.Add(v);
            }
            } finally { add(14, System.Diagnostics.Stopwatch.GetTimestamp() - t2); }
            if (s.Found.Count > 0)
                choose_covers(s.Found, s.Used);
            long t1 = System.Diagnostics.Stopwatch.GetTimestamp(); add(20, s.Hits.Count);
            if (UsedCoverFacets) try {
                Vector3d a = approx[lo], b = approx[hi];
                double ea = approxErr[lo], eb = approxErr[hi];
                foreach (int c in s.Hits) {
                    if (c < 0)
                        continue;
                    for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                        bool inPlane = coverPlane[k] == planeX || coverPlane[k] == planeY;
                        if (inPlane && planeX == planeY && c >= triComponent[y])
                            continue;       // (on_facet: the order counts in the common plane only, as in covered_point)
                        if (inPlane == false) {
                            load_end(lo, ref s.Lo);
                            if (near_side(k, s.Lo) != Unknown)
                                continue;
                            load_end(hi, ref s.Hi);
                            if (near_side(k, s.Hi) != Unknown)
                                continue;
                        }
                        for (int f = planeStart[k]; f < planeStart[k + 1]; ++f) {
                            CoverInterval v;
                            if (facet_interval(s, c, f, lo, hi, x, y, ref inPlane, out v) == false)
                                continue;
                            if (v.A < 0 && v.B < 0) {
                                System.Threading.Interlocked.Increment(ref CoverLinesDropped);
                                return;
                            }
                            s.Used.Add(v);
                        }
                    }
                }
            }
            finally { add(15, System.Diagnostics.Stopwatch.GetTimestamp() - t1); }
            if (s.Used.Count == 0) {
                add_part(lo, hi, true, true, k1, k2, x, y, line, parts);
                return;
            }
            int ignored;
            List<CoverInterval> used = s.Used;
            // by their begins (few: insertion)
            for (int i = 1; i < used.Count; ++i) {
                CoverInterval v = used[i];
                int j = i - 1;
                while (j >= 0 && used[j].A >= 0 && (v.A < 0 || order_crossings(s, lo, hi, used[j].A, used[j].TA, used[j].EA, v.A, v.TA, v.EA) > 0)) { used[j + 1] = used[j]; j--; }
                used[j + 1] = v;
            }
            // (the points are made for the parts that stay only)
            int before = parts.Count;
            CoverInterval end = used[0];
            if (end.A >= 0)
                add_part(lo, cover_end(end.A, lo, hi, k1, k2, end.TA), true, false, k1, k2, x, y, line, parts);
            for (int i = 1; i < used.Count && end.B >= 0; ++i) {
                CoverInterval v = used[i];
                int cmp = v.A < 0 ? -1 : order_crossings(s, lo, hi, v.A, v.TA, v.EA, end.B, end.TB, end.EB);
                if (cmp > 0) {
                    parts.Add(new Segment(cover_end(end.B, lo, hi, k1, k2, end.TB), cover_end(v.A, lo, hi, k1, k2, v.TA), line));
                    end = v;
                } else if (cmp == 0) {
                    int point = cover_end(end.B, lo, hi, k1, k2, end.TB);
                    if (one_wall(point, end, v) == false && (UsedCoverFacets == false || covered_point(point, x, y, out ignored) == false)) {
                        parts.Add(new Segment(point, point, line));
                        System.Threading.Interlocked.Increment(ref CoverPointsKept);
                    }
                    end = v;
                } else if (v.B < 0 || order_crossings(s, lo, hi, v.B, v.TB, v.EB, end.B, end.TB, end.EB) > 0)
                    end = v;
            }
            if (end.B >= 0)
                add_part(cover_end(end.B, lo, hi, k1, k2, end.TB), hi, false, true, k1, k2, x, y, line, parts);
            System.Threading.Interlocked.Increment(ref (parts.Count == before ? ref CoverLinesDropped : ref CoverLinesCut));
        }

        void uncovered_parts(int lo, int hi, int k1, int k2, int x, int y, int line, List<Segment> parts) { long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); uncovered_parts0(lo, hi, k1, k2, x, y, line, parts); add(8, System.Diagnostics.Stopwatch.GetTimestamp() - t0); add(9, 1); }
        // the components whose box the segment lo-hi can meet; a long line across many small components has far more of them in its box
        void covers_near(int lo, int hi, List<int> hits)
        {
            Vector3d a = approx[lo], b = approx[hi];
            double size = Math.Abs(a.x) + Math.Abs(a.y) + Math.Abs(a.z) + Math.Abs(b.x) + Math.Abs(b.y) + Math.Abs(b.z);
            var into = new HitList() { Hits = hits };
            coverTree.QuerySegment(a, b, 4 * (approxErr[lo] + approxErr[hi]) + 16 * U * size, ref into);
        }
        struct HitList : TriangleBoxTree.IIndexVisitor
        {
            public List<int> Hits;
            public void Visit(int i) { Hits.Add(i); }
        }

        // the part p-q of a line in the planes k1 and k2, whose ends endP, endQ are those of the line there; a single point only if nothing covers it. An end that lies on a
        // facet is no point of the result, but the kernel behind the facet can miss a sliver next to it (its walls are plane only up to rounding): there the part begins where it
        // first meets another plane of the component, which it does not leave before. A line that ended at the facet would put a point into the triangles that go on in front of it
        void add_part(int p, int q, bool endP, bool endQ, int k1, int k2, int x, int y, int line, List<Segment> parts)
        {
            int c;
            if (UsedCoverFacets) {
                if (p == q) {
                    if (covered_point(p, x, y, out c))
                        return;
                } else {
                    int p1 = p, q1 = q;
                    if (endP && covered_point(p, x, y, out c)) {
                        p1 = first_crossing(c, p, q, k1, k2);
                        if (p1 < 0) {
                            add_part(q, q, false, false, k1, k2, x, y, line, parts);
                            return;
                        }
                    }
                    if (endQ && covered_point(q, x, y, out c)) {
                        q1 = first_crossing(c, q, p, k1, k2);
                        if (q1 < 0) {
                            add_part(p, p, false, false, k1, k2, x, y, line, parts);
                            return;
                        }
                    }
                    if ((p1 != p || q1 != q) && ComparePoints(p1, q1) >= 0)
                        return;
                    p = p1; q = q1;
                }
            }
            parts.Add(new Segment(p, q, line));
        }

        // where the way from p to q first crosses a plane of component c; -1: nowhere
        int first_crossing(int c, int p, int q, int k1, int k2)
        {
            ExactPoint3 a = compute_exact_of(p), b = compute_exact_of(q);
            int best = -1;
            BigInteger v0 = BigInteger.Zero, v1 = BigInteger.One;
            for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                Plane plane = Triangles[coverTris[k]].P;
                BigInteger w0 = plane_value(plane, a), w1 = plane_value(plane, b);
                if (w0.Sign * w1.Sign >= 0)
                    continue;
                w0 = BigInteger.Abs(w0); w1 = BigInteger.Abs(w1);
                if (best < 0 || w0 * v1 < v0 * w1) { best = k; v0 = w0; v1 = w1; }
            }
            return best < 0 ? -1 : PlanesPointImplicit(k1, k2, 4 * coverTris[best]);
        }

        ExactPoint3 compute_exact_of(int id)
        {
            FourWords loaded = null;
            load_end(id, ref loaded);
            return loaded.Point;
        }

        // the end of an interval: the segment's own end where the plane passes through it, else the point of the three planes
        int cover_end(int k, int lo, int hi, int k1, int k2, double t)
        {
            if (t == 0) return lo;      // (cover_interval gives 0 and 1 only to a plane through that end)
            if (t == 1) return hi;
            return PlanesPointImplicit(k1, k2, k);
        }

        // two covers that touch at the point where one ends and the other begins, in one plane, the point strictly inside all their other planes: both sides of
        // that plane near the point are covered, so no sheet that crosses it there bounds the result
        [MethodImpl(JitHints.Optimize)]
        bool one_wall(int point, CoverInterval e, CoverInterval b)
        {
            Plane p = PlaneOf(e.B);
            if ((e.B & 3) != 0 || (b.A & 3) != 0 || same_plane(p, PlaneOf(b.A)) == false)
                return false;
            for (int m = 0; m < 2; ++m) {
                int c = m == 0 ? e.Component : b.Component;
                for (int k = coverStart[c]; k < coverStart[c + 1]; ++k)
                    if (cover_side(point, coverTris[k]) >= 0 && same_plane(p, Triangles[coverTris[k]].P) == false)
                        return false;
            }
            return true;
        }

        const int Unknown = 2;

        // where a line crosses a plane, from the plane's values at the ends: the part t of the way, strictly between 0 and 1, and its error
        static void crossing(double v0, double e0, double v1, double e1, out double t, out double dt)
        {
            double den = Math.Abs(v0) + Math.Abs(v1), ee = 1.01 * (e0 + e1);
            t = Math.Abs(v0) / den;
            dt = den > 2 * ee ? ee / (den - ee) + 4 * U : 1;
            if (!(t >= 0 && t <= 1) || !(dt <= 1)) { t = 0.5; dt = 1; }
            // (0 and 1 are kept for the planes through the ends)
            if (t == 0) t = double.Epsilon;
            else if (t == 1) t = 1 - 0.5 * U;
        }

        // the order along the line, from lo to hi, of the points where it meets the cover planes p and q (each has lo and hi on different sides, or one of
        // them on it). Exact, without the points: with the values p0, p1 and q0, q1 of the planes at the ends, the parts of the way are |p0| / (|p0| + |p1|)
        // and |q0| / (|q0| + |q1|), and the weights of lo and hi are factors of both products
        [MethodImpl(JitHints.Optimize)]
        int compare_crossings(CoverScratch s, int lo, int hi, int p, int q)
        {
            load_end(lo, ref s.Lo);
            load_end(hi, ref s.Hi);
            if (DisableFilters == false) {
                FourWords wp = cover_words(p), wq = cover_words(q);
                DoubleWord d = FourWords.Value(wp, s.Lo).Abs * FourWords.Value(wq, s.Hi).Abs - FourWords.Value(wq, s.Lo).Abs * FourWords.Value(wp, s.Hi).Abs;
                if (d.Sign != 0)
                    return d.Sign;
            }
            Plane a = PlaneOf(p), b = PlaneOf(q);
            ExactPoint3 x = s.Lo.Point, y = s.Hi.Point;
            BigInteger p0 = plane_value(a, x), p1 = plane_value(a, y), q0 = plane_value(b, x), q1 = plane_value(b, y);
            return (BigInteger.Abs(p0) * BigInteger.Abs(q1)).CompareTo(BigInteger.Abs(q0) * BigInteger.Abs(p1));
        }

        // the plane p (a key as in PlaneOf) of a cover triangle or of its edge
        FourWords cover_words(int p) { return (p & 3) == 0 ? coverWords[coverEntry[(p >> 2) - coverFirst]] : facet_edge(p >> 2, (p & 3) - 1); }

        // compare_crossings after the approximations t of the parts of the way and their errors e
        int order_crossings(CoverScratch s, int lo, int hi, int p, double tp, double ep, int q, double tq, double eq)
        {
            if (p == q) return 0;
            if (tp + ep < tq - eq) return -1;
            if (tp - ep > tq + eq) return 1;
            return compare_crossings(s, lo, hi, p, q);
        }

        static BigInteger plane_value(Plane p, ExactPoint3 x) { return p.A * x.X + p.B * x.Y + p.C * x.Z - p.D * x.W; }

        /// <summary>
        /// A facet of component c: its triangles in one plane P (that of the cover triangle p). Just behind a point inside it everything is covered (c is closed and winds nowhere
        /// negatively, so its winding number is at least 1 there); what is in front of it, and which of the triangles in P stands for the result there, decides what is needed. The rule is that of
        /// polyhedra grown by tiny amounts, a lower component by more (docs/design/MITERED_COVERED_CUT_LINES.md): the triangles x and y meet in P along a line or in a point, and
        /// that needs no cut where it lies on the facet if
        /// - x and y are in P and y, whose edge it is, has the side of the facet and is behind it in the order: y stands for nothing there;
        /// - one of them is in P, has the side of the facet and is behind it in the order: the same;
        /// - one of them is not in P and does not reach in front of it: it only ends at the covered side.
        /// ~x stands for any triangle in the plane of x.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        bool on_facet(int c, int p, int x, int y)
        {
            if (UsedCoverFacets == false)
                return false;
            int plane = CanonicalPlane(4 * p);
            int sx = CanonicalPlane(4 * (x < 0 ? ~x : x)) == plane ? 0 : x < 0 ? 1 : side_of(x, p), sy = CanonicalPlane(4 * y) == plane ? 0 : side_of(y, p);
            if (sx == 0 && sy == 0)
                return c < triComponent[y] && same_side(p, y);
            if (sx == 0)
                return sy < 0 || (x >= 0 && c < triComponent[x] && same_side(p, x));
            if (sy == 0)
                return sx < 0 || (c < triComponent[y] && same_side(p, y));
            return sx < 0 || sy < 0;
        }

        // 0: triangle t is in the plane of the cover triangle p; -1: no part of it is in front; 1: a part is. Exact
        [MethodImpl(JitHints.Optimize)]
        int side_of(int t, int p)
        {
            InputTriangle T = Triangles[t], P = Triangles[p];
            int result = 0;
            for (int k = 0; k < 3; ++k) {
                int s = ExactPredicates.Orient3d(P.V0, P.V1, P.V2, input_vertex(T, k));
                if (s > 0)
                    return 1;
                if (s < 0)
                    result = -1;
            }
            return result;
        }

        // the side of point id to edge k of triangle ti, in the triangle's plane: -1 inside, 0 on its line, 1 outside. Exact
        [MethodImpl(JitHints.Optimize)]
        int edge_side(int id, int ti, int k, ref FourWords loaded)
        {
            double err, v = plane_value(Triangles[ti].PlaneApprox, 4 * (k + 1), approx[id], approxErr[id], out err);
            if (DisableFilters == false && (v > err || v < -err))
                return v > 0 ? 1 : -1;
            Index3i c = triCorners[ti];
            if (id == c[k] || id == c[(k + 1) % 3])
                return 0;
            PointKey key = keys[id];
            long edge = EdgeKey(c[k], c[(k + 1) % 3]);
            if ((key.Kind == PointKind.Segments && (key.A == edge || key.B == edge)) || (key.Kind == PointKind.EdgePlane && key.A == edge))
                return 0;
            load_end(id, ref loaded);
            return FourWords.Side(facet_edge(ti, k), loaded, DisableFilters == false);
        }

        // the plane through edge k of the cover triangle ti
        FourWords facet_edge(int ti, int k)
        {
            int at = 3 * (ti - coverFirst) + k;
            FourWords e = System.Threading.Volatile.Read(ref facetEdges[at]);
            if (e == null) {
                Plane p = Triangles[ti].EdgePlanes[k];
                e = new FourWords(p.A, p.B, p.C, p.D);
                System.Threading.Volatile.Write(ref facetEdges[at], e);
            }
            return e;
        }

        // the point a (with the error e) is outside an edge of the triangle facetOrder[f], by the approximations
        [MethodImpl(JitHints.Optimize)]
        bool certainly_outside(Vector3d a, double e, int f)
        {
            if (DisableFilters)
                return false;
            for (int o = 12 * f; o < 12 * f + 12; o += 4) {
                double err, v = plane_value(facetApprox, o, a, e, out err);
                if (v > err)
                    return true;
            }
            return false;
        }

        bool covered_point(int id, int x, int y, out int component) { long t0 = System.Diagnostics.Stopwatch.GetTimestamp(); bool r = covered_point0(id, x, y, out component); add(0, System.Diagnostics.Stopwatch.GetTimestamp() - t0); add(1, 1); return r; }
        // the point id, in which the triangles x and y meet, is strictly inside a component or on a facet of one that needs no cut there. Exact, and all components
        // are asked: every triangle that has the point decides the same
        [MethodImpl(JitHints.Optimize)]
        bool covered_point0(int id, int x, int y, out int component)
        {
            component = -1;
            FourWords loaded = null;
            load_end(id, ref loaded);
            int planeX = CanonicalPlane(4 * (x < 0 ? ~x : x)), planeY = CanonicalPlane(4 * y);
            if (loaded.Covers == null)
                loaded.Covers = covers_at_point(id, planeX, planeY, ref loaded);
            Vector3d a = approx[id];
            double e = approxErr[id];
            foreach (CoverAtPoint p in loaded.Covers) {
                component = p.Component;
                if (p.Side.Length > 0 && p.Side[0] == 1 && convex[component])
                    continue;               // (found outside by an earlier line)
                for (int i = 0; i < p.Near.Length; ++i) {
                    int k = p.Near[i], side = p.Side[i];
                    if (side != 0 && side != Unknown)
                        continue;
                    bool inX = coverPlane[k] == planeX, inY = coverPlane[k] == planeY;
                    if (inX && inY && component >= triComponent[y])
                        continue;           // (on_facet)
                    if (inX || inY)
                        side = 0;
                    for (int f = planeStart[k]; f < planeStart[k + 1] && (side == 0 || side == Unknown); ++f) {
                        int u = facetOrder[f];
                        // (the exact side only where it matters: for a facet triangle that can have the point)
                        // (and a corner of the triangle is on two of its edges: on_facet_triangle)
                        if (has_corner(u, id) || certainly_outside(a, e, f))
                            continue;
                        if (side == Unknown && i > 0 && p.Side[0] == Unknown && convex[component]) {
                            add(49, 1); p.Side[0] = (sbyte)end_side(id, p.Near[0], ref loaded);
                            if (p.Side[0] == 1)
                                break;
                        }
                        if (side == Unknown)
                            { add(50, 1); side = end_side(id, k, ref loaded); }
                        if (side == 0 && on_facet_triangle(id, u, ref loaded) && on_facet(component, u, x, y))
                            return true;
                    }
                    p.Side[i] = (sbyte)side;
                    if ((side == 1 || p.Side[0] == 1) && convex[component])
                        break;              // (outside)
                }
                if (p.Strict)
                    return true;
            }
            return false;
        }

        // the plane that has the point farthest in front, by the approximate values, comes first: along a slightly bent face hundreds of planes pass by the point within the last
        // digit, and one exact sign in front of a plane of a convex component says that the point is outside. (Only an order: every sign that decides is exact)
        void foremost_first(List<int> near, FourWords p)
        {
            int best = 0;
            double most = double.NegativeInfinity;
            for (int i = 0; i < near.Count; ++i) {
                double err, v = local_value(near[i], p, out err);
                if (v > most) { most = v; best = i; }
            }
            if (best > 0) { int k = near[0]; near[0] = near[best]; near[best] = k; }
        }

        // the components that can have the point id strictly inside or on a facet, in the order of the tree, up to the first that has it strictly inside: the same for all
        // triangles that meet there, so it is found once for the lines that share the point. planeX, planeY: two planes that have the point
        [MethodImpl(JitHints.Optimize)]
        List<CoverAtPoint> covers_at_point(int id, int planeX, int planeY, ref FourWords loaded)
        {
            var at = new List<CoverAtPoint>();
            CoverScratch s = coverScratch;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            contain_point(ref box, id);
            s.PointHits.Clear();
            coverTree.Query(box, s.PointHits);
            add(2, s.PointHits.Count); add(3, 1);
            foreach (int c in s.PointHits) {
                bool strict = true, outside = convex[c] && near_side(s.LastOut[c], loaded) == 1;
                s.Near.Clear();
                for (int k = coverStart[c]; k < coverStart[c + 1] && outside == false; ++k) {
                    int side = near_side(k, loaded);
                    if (side == 1) {
                        strict = false;     // (a facet can still have the point if the component is not convex)
                        outside = convex[c];
                        s.LastOut[c] = k;
                    }
                    else if (side == Unknown)
                        s.Near.Add(k);
                }
                if (outside || (strict == false && s.Near.Count == 0))
                    continue;
                foremost_first(s.Near, loaded);
                var sides = new sbyte[s.Near.Count];
                for (int i = 0; i < sides.Length; ++i) {        // (what the construction says costs no arithmetic)
                    int k = s.Near[i];
                    bool on = coverPlane[k] == planeX || coverPlane[k] == planeY || on_plane_by_construction(id, k);
                    sides[i] = (sbyte)(on ? 0 : Unknown);
                    strict &= on == false;
                }
                for (int i = 0; i < sides.Length && strict; ++i) {
                    add(48, 1); sides[i] = (sbyte)end_side(id, s.Near[i], ref loaded);
                    strict = sides[i] < 0;
                    outside = sides[i] == 1 && convex[c];
                }
                if (outside)
                    continue;
                at.Add(new CoverAtPoint() { Component = c, Strict = strict, Near = s.Near.ToArray(), Side = sides });
                if (strict)
                    break;
            }
            return at;
        }

        // the point id, in the plane of the triangle u of a facet, is inside u or on an edge of it with another triangle of the facet behind. Exact
        [MethodImpl(JitHints.Optimize)]
        bool on_facet_triangle(int id, int u, ref FourWords loaded)
        {
            int zeros = 0;
            for (int k = 0; k < 3; ++k) {
                int side = edge_side(id, u, k, ref loaded);
                if (side > 0 || (side == 0 && (++zeros > 1 || (flatEdges[u - coverFirst] & (1 << k)) == 0)))
                    return false;
            }
            return true;
        }

        // the part of the line lo-hi inside the facet triangle facetOrder[f] of component c (inPlane: the line is known to be in its plane), if that needs no cut there; false: none. Exact
        [MethodImpl(JitHints.Optimize)]
        bool facet_interval(CoverScratch s, int c, int f, int lo, int hi, int x, int y, ref bool inPlane, out CoverInterval v)
        {
            v = new CoverInterval() { Component = c, A = -1, B = -1, TA = double.NegativeInfinity, TB = double.PositiveInfinity };
            int u = facetOrder[f], at = 12 * f;
            Vector3d a = approx[lo], b = approx[hi];
            double ea = approxErr[lo], eb = approxErr[hi], e0, e1, v0, v1;
            // (an edge with both ends certainly outside first)
            for (int k = 0; k < 3; ++k) {
                v0 = plane_value(facetApprox, at + 4 * k, a, ea, out e0);
                v1 = plane_value(facetApprox, at + 4 * k, b, eb, out e1);
                if (v0 > e0 && v1 > e1)
                    return false;
            }
            if (on_facet(c, u, x, y) == false)
                return false;
            if (inPlane == false) {
                int entry = coverEntry[u - coverFirst];
                if (end_side(lo, entry, ref s.Lo) != 0 || end_side(hi, entry, ref s.Hi) != 0)
                    return false;
                inPlane = true;
            }
            for (int k = 0; k < 3; ++k) {
                int s0 = edge_side(lo, u, k, ref s.Lo), s1 = edge_side(hi, u, k, ref s.Hi), edge = 4 * u + 1 + k;
                if (s0 < 0 && s1 < 0)
                    continue;
                if (s0 == 0 && s1 == 0 && (flatEdges[u - coverFirst] & (1 << k)) != 0)
                    continue;           // (along an edge inside the facet)
                if (s0 >= 0 && s1 >= 0)
                    return false;
                double t, dt;
                if (s0 == 0) { t = 0; dt = 0; } else if (s1 == 0) { t = 1; dt = 0; } else {
                    v0 = plane_value(facetApprox, at + 4 * k, a, ea, out e0);
                    v1 = plane_value(facetApprox, at + 4 * k, b, eb, out e1);
                    crossing(v0, e0, v1, e1, out t, out dt);
                }
                if (s0 < 0) {
                    if (v.B < 0 || order_crossings(s, lo, hi, edge, t, dt, v.B, v.TB, v.EB) < 0) { v.B = edge; v.TB = t; v.EB = dt; }
                } else if (v.A < 0 || order_crossings(s, lo, hi, edge, t, dt, v.A, v.TA, v.EA) > 0) { v.A = edge; v.TA = t; v.EA = dt; }
            }
            return v.A < 0 || v.B < 0 || order_crossings(s, lo, hi, v.A, v.TA, v.EA, v.B, v.TB, v.EB) < 0;
        }

        // the edges of the triangles of component c with a triangle of c on the other side in the same plane, the same side in front
        void find_flat_edges(int c, List<int> coverTids)
        {
            for (int f = facetStart[c]; f < facetStart[c + 1]; ++f) {
                int u = facetTris[f];
                Index3i t = CoverMesh.GetTriangle(coverTids[u - coverFirst]);
                for (int k = 0; k < 3; ++k)
                    for (int g = facetStart[c]; g < facetStart[c + 1]; ++g) {
                        int w = facetTris[g];
                        Index3i o = CoverMesh.GetTriangle(coverTids[w - coverFirst]);
                        if (((o.a == t[(k + 1) % 3] && o.b == t[k]) || (o.b == t[(k + 1) % 3] && o.c == t[k]) || (o.c == t[(k + 1) % 3] && o.a == t[k])) && same_side(u, w)) {
                            flatEdges[u - coverFirst] |= (byte)(1 << k);
                            break;
                        }
                    }
            }
        }

        // box with the approximation of point id and its error
        void contain_point(ref AxisAlignedBox3d box, int id)
        {
            Vector3d x = approx[id];
            double e = 4 * approxErr[id] + 8 * U * (Math.Abs(x.x) + Math.Abs(x.y) + Math.Abs(x.z));
            var m = new Vector3d(e, e, e);
            box.Contain(x - m);
            box.Contain(x + m);
        }

        // the component of every input triangle, found by its corners (the cover triangles are copies of input triangles). The order of the components must be that of
        // the triangles, as a piece is given by the first of the triangles that contain it: where several components have the triangle, it is the first that keeps the order.
        // Only the last operand is made of them (Inward: the first is the input, whose triangles have the corners of the prisms' outer faces and stand before all components)
        void find_facets(int[] component)
        {
            var first = new Dictionary<Index3i, int>();
            var next = new int[component.Length];       // the cover triangles with the same corners, by index
            for (int k = component.Length - 1; k >= 0; --k)
                if (component[k] >= 0) {
                    Index3i key = corner_key(coverFirst + k);
                    int n;
                    next[k] = first.TryGetValue(key, out n) ? n : -1;
                    first[key] = k;
                }
            triComponent = new int[coverFirst];
            int from = coverFirst, last = -1;          // the last operand that has triangles
            for (int mi = Meshes.Count - 1; mi >= 0 && from == coverFirst; --mi)
                from -= MeshTriangles[mi].Count;
            for (int ti = 0; ti < coverFirst; ++ti) {
                int c = -1, k;
                if (ti >= from && triDegenerate[ti] == false && first.TryGetValue(corner_key(ti), out k)) {
                    while (k >= 0 && component[k] < last)
                        k = next[k];
                    if (k < 0)
                        UsedCoverFacets = false;
                    else
                        c = last = component[k];
                }
                triComponent[ti] = c;
            }
        }

        // the corners of triangle ti, turned so that the smallest id is the first
        Index3i corner_key(int ti)
        {
            Index3i t = triCorners[ti];
            if (t.b < t.a && t.b < t.c) return new Index3i(t.b, t.c, t.a);
            if (t.c < t.a && t.c < t.b) return new Index3i(t.c, t.a, t.b);
            return t;
        }

        // the part of lo-hi strictly inside component c; false: none (outside: and the line is certainly outside the kernel, not even on its boundary)
        [MethodImpl(JitHints.Optimize)]
        bool cover_interval(CoverScratch s, int c, int lo, int hi, int planeX, int planeY, out CoverInterval v, out bool outside)
        {
            outside = false;
            v = new CoverInterval() { Component = c, A = -1, B = -1, TA = double.NegativeInfinity, TB = double.PositiveInfinity };
            Vector3d a = approx[lo], b = approx[hi];
            double ea = approxErr[lo], eb = approxErr[hi];
            load_end(lo, ref s.Lo);
            load_end(hi, ref s.Hi);
            if (near_side(s.LastOut[c], s.Lo) == 1 && near_side(s.LastOut[c], s.Hi) == 1) {
                outside = true;
                return false;
            }
            // first in doubles: a plane with both ends certainly in front, or an exit certainly before an entry
            int first = coverStart[c], n = coverStart[c + 1] - first;
            // (a plane that contains the line has no part of it behind)
            for (int i = 0; i < n; ++i)
                if (coverPlane[first + i] == planeX || coverPlane[first + i] == planeY)
                    return false;
            if (s.S0.Length < n) { s.S0 = new sbyte[2 * n]; s.S1 = new sbyte[2 * n]; }
            sbyte[] side0 = s.S0, side1 = s.S1;
            double enter = double.NegativeInfinity, leave = double.PositiveInfinity;
            for (int i = 0; i < n; ++i) {
                double e0, e1, v0 = local_value(first + i, s.Lo, out e0), v1 = local_value(first + i, s.Hi, out e1);
                int s0 = Unknown, s1 = Unknown;
                if (DisableFilters == false) {
                    s0 = v0 > e0 ? 1 : v0 < -e0 ? -1 : Unknown;
                    s1 = v1 > e1 ? 1 : v1 < -e1 ? -1 : Unknown;
                }
                // (one end in front and the other within the error of the plane: at most a sliver at that end could be covered, not worth an exact sign)
                if (s0 + s1 >= 2 && s0 + s1 != 2 * Unknown) {
                    outside = s0 == 1 && s1 == 1;
                    if (outside)
                        s.LastOut[c] = first + i;
                    return false;
                }
                side0[i] = (sbyte)s0; side1[i] = (sbyte)s1;
                if (s0 * s1 == -1) {
                    double t, dt;
                    crossing(v0, e0, v1, e1, out t, out dt);
                    if (s0 < 0) leave = MathUtil.MinExact(leave, t + dt);
                    else enter = MathUtil.MaxExact(enter, t - dt);
                    if (enter > leave) {
                        outside = true;
                        return false;
                    }
                }
            }
            // (the planes that pass near both ends first: they decide most of what is left)
            for (int i = 0; i < n; ++i)
                if (side0[i] == Unknown && side1[i] == Unknown) {
                    side0[i] = (sbyte)end_side(lo, first + i, ref s.Lo);
                    side1[i] = (sbyte)end_side(hi, first + i, ref s.Hi);
                    if (side0[i] >= 0 && side1[i] >= 0)
                        return false;
                }
            for (int i = 0; i < n; ++i) {
                int s0 = side0[i], s1 = side1[i];
                if (s0 == Unknown) s0 = end_side(lo, first + i, ref s.Lo);
                if (s0 >= 0 && s1 == 1)
                    return false;
                if (s1 == Unknown) s1 = end_side(hi, first + i, ref s.Hi);
                if (s0 < 0 && s1 < 0)
                    continue;
                if (s0 >= 0 && s1 >= 0)
                    return false;
                double t, dt;
                if (s0 == 0) { t = 0; dt = 0; } else if (s1 == 0) { t = 1; dt = 0; } else {
                    double e0, e1;
                    double v0 = local_value(first + i, s.Lo, out e0), v1 = local_value(first + i, s.Hi, out e1);
                    crossing(v0, e0, v1, e1, out t, out dt);
                }
                if (s0 < 0) {
                    // the line leaves here: the earliest exit counts
                    if (v.B < 0 || t + dt < v.TB - v.EB || (t - dt <= v.TB + v.EB && compare_crossings(s, lo, hi, 4 * coverTris[first + i], v.B) < 0)) {
                        v.B = 4 * coverTris[first + i]; v.TB = t; v.EB = dt;
                    }
                } else if (v.A < 0 || t - dt > v.TA + v.EA || (t + dt >= v.TA - v.EA
                    && compare_crossings(s, lo, hi, 4 * coverTris[first + i], v.A) > 0)) {
                    v.A = 4 * coverTris[first + i]; v.TA = t; v.EA = dt;
                }
            }
            if (v.A >= 0 && v.B >= 0 && !(v.TA + v.EA < v.TB - v.EB))
                return v.TA - v.EA <= v.TB + v.EB && compare_crossings(s, lo, hi, v.A, v.B) < 0;
            return true;
        }

        // a few of the intervals with the same union, by their approximate ends (a union that is smaller only leaves more)
        [MethodImpl(JitHints.Optimize)]
        static void choose_covers(List<CoverInterval> found, List<CoverInterval> used)
        {
            double cur = double.NegativeInfinity, curErr = 0;
            bool begun = false;
            while (cur < double.PositiveInfinity) {
                // the longest of those that certainly begin before the covered part ends
                int best = -1;
                for (int i = 0; i < found.Count; ++i) {
                    CoverInterval v = found[i];
                    bool certain = begun ? (v.A < 0 || v.TA + v.EA < cur - curErr) : v.A < 0;
                    if (certain && v.TB > cur && (best < 0 || v.TB > found[best].TB))
                        best = i;
                }
                if (best >= 0) {
                    used.Add(found[best]);
                    cur = found[best].TB; curErr = found[best].EB; begun = true;
                    continue;
                }
                // those that begin about there: the exact order decides
                double next = double.PositiveInfinity;
                for (int i = 0; i < found.Count; ++i)
                    if (found[i].TB > cur && found[i].A >= 0 && found[i].TA - found[i].EA < next)
                        next = found[i].TA - found[i].EA;
                if (next == double.PositiveInfinity)
                    return;
                double from = begun ? MathUtil.MaxExact(next, cur + curErr) : next, reach = cur, reachErr = curErr;
                for (int i = 0; i < found.Count; ++i) {
                    CoverInterval v = found[i];
                    if (v.TB > cur && v.A >= 0 && v.TA - v.EA <= from) {
                        used.Add(v);
                        if (v.TB > reach) { reach = v.TB; reachErr = v.EB; }
                    }
                }
                if (!(reach > cur))
                    return;
                cur = reach; curErr = reachErr; begun = true;
            }
        }

        // edge k of triangle ui is a flat edge of a clipped region: its clips are no constraints of the triangles they cross
        internal bool is_ghost_edge(int ui, int k) { return is_ghost_segment(new Segment(-1, -1, 4 * ui + 1 + k)); }

        // an edge of a triangle in a plane, without the parts that are covered for every triangle of that plane; immutable
        sealed class EdgeParts
        {
            public int Plane;
            public Segment[] Parts;
        }
        EdgeParts[] edgeParts;                  // per input triangle and edge: of the last plane that asked (a value of the edge and the plane, whoever stores it)

        // edge k of triangle ui, which lies in the plane of triangle ti; ui itself does not. Where ui is in front of ti the component of ti counts too (on_facet): then only the
        // answer that nothing stays is one for every triangle of the plane
        [MethodImpl(JitHints.Optimize)]
        Segment[] parts_of_edge(int ui, int k, int ti)
        {
            int plane = CanonicalPlane(4 * ti);
            EdgeParts e = System.Threading.Volatile.Read(ref edgeParts[3 * ui + k]);
            if (e == null || e.Plane != plane) {
                e = new EdgeParts() { Plane = plane, Parts = parts_of_edge(ui, k, 4 * ti, 4 * ui, ~ti) };
                System.Threading.Volatile.Write(ref edgeParts[3 * ui + k], e);
            }
            return e.Parts;
        }

        Segment[] parts_of_edge(int ui, int k, int k1, int k2, int x)
        {
            Index3i c = triCorners[ui];
            int p = c[k], q = c[(k + 1) % 3];
            if (ComparePoints(p, q) > 0) { int w = p; p = q; q = w; }
            var parts = new List<Segment>();
            uncovered_parts(p, q, k1, k2, x, ui, 0, parts);
            return parts.ToArray();
        }

        // the edge (0, 1, 2) of a triangle with these signs of its corners to a plane that lies in the plane, the third corner not; -1: none
        static int edge_in_plane(int s0, int s1, int s2)
        {
            if (s0 == 0) return s1 == 0 ? (s2 != 0 ? 0 : -1) : s2 == 0 ? 2 : -1;
            return s1 == 0 && s2 == 0 ? 1 : -1;
        }

        // the part lo-hi of the edge of which source are the parts that stay
        [MethodImpl(JitHints.Optimize)]
        void clip_parts(Segment[] source, int lo, int hi, int k1, int k2, int x, int y, int line, List<Segment> parts)
        {
            foreach (Segment e in source) {
                int p = ComparePoints(e.P, lo) > 0 ? e.P : lo, q = ComparePoints(e.Q, hi) < 0 ? e.Q : hi, c = ComparePoints(p, q);
                if (c <= 0)
                    add_part(p, c == 0 ? p : q, true, true, k1, k2, x, y, line, parts);
            }
        }

        // the clipped edges of coplanar triangles (find_intersections adds them whole, as the ghosts are only known after it)
        [MethodImpl(JitHints.Optimize)]
        void cut_coplanar_lines()
        {
            // the parts of each edge that stay, the same for every triangle of its plane: asked once
            var edges = new Segment[3 * coverFirst][];
            if (UsedCoverFacets)
                gParallel.ForRange(coverFirst, (ui) => {
                    if (Cancellation.IsCancellationRequested || is_culled(ui) || Triangles[ui].Coplanar.Count == 0)
                        return;
                    for (int k = 0; k < 3; ++k)
                        if (is_ghost_edge(ui, k) == false)
                            edges[3 * ui + k] = parts_of_edge(ui, k, 4 * ui, 4 * ui + 1 + k, ui);
                });
            gParallel.ForRange(Triangles.Count, (ti) => {
                if (Cancellation.IsCancellationRequested || is_culled(ti))
                    return;
                InputTriangle t = Triangles[ti];
                List<Segment> segments = t.Segments;
                bool any = false;
                for (int k = 0; k < segments.Count && any == false; ++k)
                    any = (segments[k].Line & 3) != 0 && is_ghost_segment(segments[k]) == false;
                if (any == false)
                    return;
                var kept = new List<Segment>(segments.Count);
                var parts = new List<Segment>();
                for (int k = 0; k < segments.Count; ++k) {
                    Segment s = segments[k];
                    if ((s.Line & 3) == 0 || is_ghost_segment(s)) {
                        kept.Add(s);
                        continue;
                    }
                    parts.Clear();
                    Segment[] edge = edges[3 * (s.Line >> 2) + (s.Line & 3) - 1];
                    if (edge != null) clip_parts(edge, s.P, s.Q, 4 * ti, s.Line, ti, s.Line >> 2, s.Line, parts);
                    else uncovered_parts(s.P, s.Q, 4 * ti, s.Line, ti, s.Line >> 2, s.Line, parts);
                    foreach (Segment p in parts) {
                        if (p.P == p.Q) t.AddPoint(p.P);
                        else kept.Add(p);
                    }
                }
                t.Segments = kept;
            });
        }
    }
}
