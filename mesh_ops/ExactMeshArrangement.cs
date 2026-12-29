// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// ExactMeshArrangement: this file holds the types, points and their filters, Compute() and the pair intersection. Further parts:
//   ExactMeshArrangement.BoxTree.cs: the box tree over triangles and segments used by the arrangement
//   ExactMeshArrangement.Candidates.cs: finding the candidate triangle pairs and the shared planes
//   ExactMeshArrangement.Contacts.cs: triangles that only touch, and the points where a triangle meets a plane
//   ExactMeshArrangement.Triangulate.cs: inserting the points and segments of each input triangle and triangulating it
namespace g3
{
    /// <summary>
    /// Exact arrangement of the triangles of several meshes: every triangle is split along its intersections
    /// with the triangles of the other meshes, so that the pieces only meet along shared edges and vertices.
    ///
    /// All input coordinates are converted exactly to one integer grid (a double is m * 2^e). New points are
    /// implicit: an edge crossing a triangle plane, two coplanar edges crossing, or three planes (the triangle
    /// planes, and for each triangle edge the plane through the edge perpendicular to the triangle). A point is
    /// stored as its construction with a double approximation and a bound on its error; the predicates decide
    /// from the approximations when the bounds allow it, and compute the point as a canonical rational
    /// (ExactPoint3) only when they do not. The same construction gives the same point id; coincident points
    /// from different constructions are merged afterwards (merge_points), so equal points have one id.
    /// Each split triangle is retriangulated with an exact constrained Delaunay triangulation in a coordinate
    /// projection. A point on an edge is always also computed by the triangles on the other side of the edge
    /// (it is the end of their intersection with the same triangle), so the pieces stay connected.
    ///
    /// Intersections between triangles of the same mesh are computed if SelfIntersections is set; then also
    /// T-junctions (a vertex on the edge of a neighbour, closed by a degenerate triangle) are split, since the
    /// triangles touch along a segment. Degenerate (zero-area) triangles are not part of the output.
    ///
    /// Sources (implemented from the papers, no code taken over; see docs/SOURCES.md): Zhou, Grinspun, Zorin,
    /// Jacobson, "Mesh Arrangements for Solid Geometry", 2016 (exact arrangement); Attene, "Indirect Predicates
    /// for Geometric Constructions", 2020, and Cherchi, Livesu, Scateni, Attene, "Fast and Robust Mesh
    /// Arrangements using Floating-point Arithmetic", 2020 (implicit points with filters); Shewchuk, "Adaptive
    /// Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates", 1997 (error bounds); Sloan,
    /// "A fast algorithm for generating constrained Delaunay triangulations", 1993.
    ///
    /// Point ids: the geometry of the result (the set of exact points, the triangles and the constraint edges as
    /// geometry) is deterministic. The ids of the input vertices are deterministic too (build_points runs serially:
    /// the same input gives the same ids). The ids of new points (intersections) are assigned in the parallel
    /// phases and depend on the thread schedule, so they may differ between runs, even between fresh instances on the same
    /// input. An id is only a label within one run: <see cref="Output"/> and <see cref="ConstraintEdges"/>
    /// carry such ids (<see cref="VertexPoints"/> holds only the deterministic ids of input points). To compare, sort or store points, go through <see cref="Exact(int)"/>
    /// (or <see cref="ComparePoints"/> for an order) or the canonical mapping <see cref="Canonical(int)"/>, never
    /// through the numeric value of an id.
    /// </summary>
    internal partial class ExactMeshArrangement
    {
        public struct Plane
        {
            // A x + B y + C z = D
            public BigInteger A, B, C, D;
            public Plane(BigInteger a, BigInteger b, BigInteger c, BigInteger d) { A = a; B = b; C = c; D = d; }
        }

        public struct Segment
        {
            public int P, Q;
            public int Line;       // key of a plane that intersects the triangle plane in the segment's line (PlaneOf)
            public Segment(int p, int q, int line) { P = p; Q = q; Line = line; }
        }

        /// <summary>
        /// A handle on an input triangle (the arrangement and its index in Triangles): the data live in arrays of the
        /// arrangement, about 37 bytes per triangle instead of an object of 88 and a slot of 8 (the triangles live through
        /// the whole computation, every byte of them is copied by the GC). Copies are the same triangle.
        /// </summary>
        public readonly struct InputTriangle
        {
            internal readonly ExactMeshArrangement arr;
            internal readonly int Index;            // in Triangles
            internal InputTriangle(ExactMeshArrangement arr, int index) { this.arr = arr; Index = index; }

            public int Mesh { get { return arr.triMesh[Index]; } }
            public int Tid { get { return arr.triTid[Index]; } }
            public Index3i Corners { get { return arr.triCorners[Index]; } }
            /// <summary> input coordinates of the corners </summary>
            /// (those of the input points: welded by position, and -0.0 is +0.0 there; every consumer compares or adds
            /// coordinates, so the sign of a zero changes no result)
            public Vector3d V0 { get { return arr.inputCoords[arr.triCorners[Index].a]; } }
            public Vector3d V1 { get { return arr.inputCoords[arr.triCorners[Index].b]; } }
            public Vector3d V2 { get { return arr.inputCoords[arr.triCorners[Index].c]; } }
            public bool Degenerate { get { return arr.triDegenerate[Index]; } }
            /// <summary> mutual exclusion for adding to this triangle (a handle is a value: one of the arrangement's stripes) </summary>
            internal object Lock { get { return arr.triLocks[Index & (arr.triLocks.Length - 1)]; } }
            // (allocated when the triangle is touched: most are not; the shared empty ones must not be changed, not
            // even sorted)
            internal sealed class Touch
            {
                public List<Segment> Segments;
                public HashSet<int> Points;
                public List<int> Coplanar;
                public List<int> Partners;
                // (#1630) the edge planes of the segments that were dropped as duplicates of a kept segment (same ends, another line), per edge key
                public Dictionary<long, List<int>> Aliases;
            }
            static readonly List<Segment> noSegments = new List<Segment>();
            static readonly HashSet<int> noPoints = new HashSet<int>();
            static readonly List<int> noCoplanar = new List<int>();
            Touch touch() { return arr.triTouch[Index] ?? (arr.triTouch[Index] = new Touch()); }
            public List<Segment> Segments { get { return arr.triTouch[Index]?.Segments ?? noSegments; } set { touch().Segments = value; } }
            public HashSet<int> Points { get { return arr.triTouch[Index]?.Points ?? noPoints; } set { touch().Points = value; } }
            /// <summary> input triangles of other meshes in the same plane, intersecting </summary>
            public List<int> Coplanar { get { return arr.triTouch[Index]?.Coplanar ?? noCoplanar; } }
            internal void AddSegment(Segment s) { Touch t = touch(); (t.Segments ?? (t.Segments = new List<Segment>())).Add(s); }
            internal void AddPoint(int p) { Touch t = touch(); (t.Points ?? (t.Points = new HashSet<int>())).Add(p); }
            internal void AddCoplanar(int c) { Touch t = touch(); (t.Coplanar ?? (t.Coplanar = new List<int>())).Add(c); }
            internal Dictionary<long, List<int>> Aliases { get { return arr.triTouch[Index]?.Aliases; } set { touch().Aliases = value; } }
            /// <summary>
            /// the input triangles that meet this one along a segment (not coplanar), in the order the intersections were
            /// found (it depends on the thread schedule: for uses that do not depend on the order). Not the triangles named by
            /// Segments: the unique segments keep one of several equal ones, so a triangle can be missing there
            /// </summary>
            internal List<int> Partners { get { return arr.triTouch[Index]?.Partners ?? noCoplanar; } }
            internal void AddPartner(int u) { Touch t = touch(); (t.Partners ?? (t.Partners = new List<int>())).Add(u); }

            // planes are computed when first needed (most triangles are far from all intersections), in an object of
            // their own (published at once: other threads may compute and read them at the same time)
            internal sealed class PlaneData
            {
                public Plane P;
                // (the exact edge planes only when they are used, in the exact stages of some coincident constructions:
                // they live as long as the triangle and are larger than the plane, so the GC would copy them for every
                // triangle near an intersection; their approximations are kept)
                public Plane[] EdgePlanes;
                public double[] PlaneApprox;
                public int Axis, Sign;
            }
            public Plane P { get { return ensure().P; } }
            /// <summary> edge k: Corners[k] -> Corners[k+1], plane through the edge perpendicular to the triangle </summary>
            public Plane[] EdgePlanes
            {
                get {
                    PlaneData d = ensure();
                    return System.Threading.Volatile.Read(ref d.EdgePlanes) ?? compute_edge_planes(d);
                }
            }
            /// <summary> the planes P, EdgePlanes[0..2] as doubles (A, B, C, D each, relative error at most 2^-52) </summary>
            internal double[] PlaneApprox { get { return ensure().PlaneApprox; } }
            /// <summary> unnormalized normal (b-a)x(c-a) </summary>
            public BigInteger NX { get { return ensure().P.A; } }
            public BigInteger NY { get { return ensure().P.B; } }
            public BigInteger NZ { get { return ensure().P.C; } }
            /// <summary> projection: drop Axis; Sign = sign of the normal component on that axis </summary>
            public int Axis { get { return ensure().Axis; } }
            public int Sign { get { return ensure().Sign; } }

            PlaneData ensure()
            {
                return System.Threading.Volatile.Read(ref arr.triPlanes[Index]) ?? compute_planes();
            }

            [MethodImpl(JitHints.Optimize)]
            PlaneData compute_planes()
            {
                if (Degenerate)
                    throw new InvalidOperationException("ExactMeshArrangement: degenerate triangle has no plane");
                PlaneData fd = compute_planes_fixed();
                if (fd != null) {
                    // (another thread may store the same values)
                    System.Threading.Volatile.Write(ref arr.triPlanes[Index], fd);
                    return fd;
                }
                ExactPoint3 a = arr.Exact(Corners[0]), b = arr.Exact(Corners[1]), c = arr.Exact(Corners[2]);
                BigInteger ux = b.X - a.X, uy = b.Y - a.Y, uz = b.Z - a.Z;
                BigInteger vx = c.X - a.X, vy = c.Y - a.Y, vz = c.Z - a.Z;
                BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
                Plane tp = new Plane(nx, ny, nz, nx * a.X + ny * a.Y + nz * a.Z);
                BigInteger ax = BigInteger.Abs(nx), ay = BigInteger.Abs(ny), az = BigInteger.Abs(nz);
                int ta = (ax >= ay && ax >= az) ? 0 : (ay >= az) ? 1 : 2;
                int ts = ((ta == 0) ? nx : (ta == 1) ? ny : nz).Sign;
                Plane[] ep = edge_planes(nx, ny, nz);
                var pa = new double[16];
                for (int k = 0; k < 4; ++k) {
                    Plane q = (k == 0) ? tp : ep[k - 1];
                    pa[4 * k] = ExactPoint3.ToDoubleNearest(q.A); pa[4 * k + 1] = ExactPoint3.ToDoubleNearest(q.B); pa[4 * k + 2] = ExactPoint3.ToDoubleNearest(q.C); pa[4 * k + 3] = ExactPoint3.ToDoubleNearest(q.D);
                }
                // (another thread may store the same values)
                var d = new PlaneData() { P = tp, Axis = ta, Sign = ts, PlaneApprox = pa };
                System.Threading.Volatile.Write(ref arr.triPlanes[Index], d);
                return d;
            }

            // compute_planes on the fixed-width corners (integer points, so W = 1), the same values (FixedArith.
            // TrianglePlanes); null if a corner is a fallback point
            // (internal: the tests check that this path is taken)
            internal PlaneData compute_planes_fixed()
            {
                int ra = arr.exact_ref(Corners[0]), rb = arr.exact_ref(Corners[1]), rc = arr.exact_ref(Corners[2]);
                if (ra <= 0 || rb <= 0 || rc <= 0)
                    return null;
                ref FixedPoint3 fa = ref arr.fixedPoints[ra - 1], fb = ref arr.fixedPoints[rb - 1], fc = ref arr.fixedPoints[rc - 1];
                if (fa.WIsOne == false || fb.WIsOne == false || fc.WIsOne == false)
                    return null;
                var pa = new double[16];
                BigInteger nx, ny, nz, d;
                int ta, ts;
                FixedArith.TrianglePlanes(ref fa, ref fb, ref fc, pa, out nx, out ny, out nz, out d, out ta, out ts);
                return new PlaneData() { P = new Plane(nx, ny, nz, d), Axis = ta, Sign = ts, PlaneApprox = pa };
            }

            Plane[] edge_planes(BigInteger nx, BigInteger ny, BigInteger nz)
            {
                var ep = new Plane[3];
                for (int k = 0; k < 3; ++k)
                    ep[k] = edge_plane(nx, ny, nz, arr.Exact(Corners[k]), arr.Exact(Corners[(k + 1) % 3]));
                return ep;
            }

            Plane[] compute_edge_planes(PlaneData d)
            {
                // (another thread may store the same values)
                Plane[] ep = edge_planes(d.P.A, d.P.B, d.P.C);
                System.Threading.Volatile.Write(ref d.EdgePlanes, ep);
                return ep;
            }

            // plane through the integer points p, q, perpendicular to the triangle plane
            [MethodImpl(JitHints.Optimize)]
            static Plane edge_plane(BigInteger NX, BigInteger NY, BigInteger NZ, ExactPoint3 p, ExactPoint3 q)
            {
                BigInteger dx = q.X - p.X, dy = q.Y - p.Y, dz = q.Z - p.Z;
                BigInteger nx = dy * NZ - dz * NY;
                BigInteger ny = dz * NX - dx * NZ;
                BigInteger nz = dx * NY - dy * NX;
                return new Plane(nx, ny, nz, nx * p.X + ny * p.Y + nz * p.Z);
            }
        }

        public struct OutputTriangle
        {
            public int Mesh, Source;     // Source: index into Triangles
            public int A, B, C;
        }

        public List<DMesh3> Meshes;
        public int ScaleExp;        // input coordinate = integer coordinate * 2^ScaleExp
        public readonly TriangleList Triangles;
        // the input triangles, per index (InputTriangle is a handle on these)
        int triangleCount;
        int[] triMesh, triTid;
        Index3i[] triCorners;               // point ids
        bool[] triDegenerate;
        InputTriangle.PlaneData[] triPlanes;
        InputTriangle.Touch[] triTouch;
        bool inCompute;
        object[] triLocks = new object[0];      // stripes (a power of two), sized by build_triangles before any parallel phase
        static object[] make_locks(int n) { var l = new object[n]; for (int i = 0; i < n; ++i) l[i] = new object(); return l; }

        /// <summary> the input triangles as a list of handles </summary>
        public sealed class TriangleList : IReadOnlyList<InputTriangle>
        {
            readonly ExactMeshArrangement arr;
            internal TriangleList(ExactMeshArrangement arr) { this.arr = arr; }
            public int Count { get { return arr.triangleCount; } }
            public InputTriangle this[int index] { get { return new InputTriangle(arr, index); } }
            public IEnumerator<InputTriangle> GetEnumerator()
            {
                for (int i = 0; i < arr.triangleCount; ++i)
                    yield return new InputTriangle(arr, i);
            }
            System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() { return GetEnumerator(); }
        }
        /// <summary>
        /// The pieces of the last Compute (replaced by a new list at the start of the next one). A, B and C are point ids of
        /// this run: the ids of input vertices are deterministic, the ids of new points depend on the thread schedule (see the
        /// class summary). They are invalid after the next Compute, which numbers the points anew (see Compute). Compare or sort
        /// the corners through <see cref="Exact(int)"/> or <see cref="ComparePoints"/>, not by id; the geometry is deterministic.
        /// </summary>
        public List<OutputTriangle> Output = new List<OutputTriangle>();
        /// <summary>
        /// Undirected edges (<see cref="EdgeKey"/> of two point ids) on intersection curves. The ids are labels of this run
        /// (new points get schedule-dependent ids, see the class summary); the set of edges as geometry is deterministic,
        /// so map the end points through <see cref="Exact(int)"/> before comparing two runs. Replaced by a new set at the start of
        /// the next Compute; its ids are invalid after it.
        /// </summary>
        public HashSet<long> ConstraintEdges = new HashSet<long>(EdgeKeyComparer.Instance);     // undirected point id pairs on intersection curves
        /// <summary>
        /// (#1630) keep, for every input triangle with at least EdgeLinesMinCoplanar coplanar triangles, the edge planes of the coplanar triangles that
        /// each edge of its output triangulation lies on (EdgeLinesOf): the walk of the coplanar stacks reads them. Off by default
        /// </summary>
        internal bool RecordEdgeLines;
        internal int EdgeLinesMinCoplanar = 16;
        Dictionary<long, int[]>[] edgeLines;
        /// <summary>
        /// the coplanar triangles whose boundary an output edge of input triangle ti lies on: per edge key (EdgeKey of its point ids), the indices of
        /// those triangles in ascending order (null for a triangle that has none recorded, or if RecordEdgeLines was off or the triangle has fewer coplanar triangles)
        /// </summary>
        internal Dictionary<long, int[]> EdgeLinesOf(int ti) { return edgeLines != null ? edgeLines[ti] : null; }
        /// <summary> (#1630) forget the edge planes once the stacks are built (memory on large overlays) </summary>
        internal void ReleaseEdgeLines() { edgeLines = null; }
        /// <summary>
        /// Per mesh: vertex id to point id. Written only in the serial build_points phase (input vertices at the same
        /// double position share one id), so every id here is an input-point id and deterministic: the same input gives the
        /// same ids in every run. It is not updated when equal points are merged later; the merged identity of an id is
        /// <see cref="Canonical(int)"/> (<see cref="Exact(int)"/> gives its point). Rebuilt by the next Compute, whose ids
        /// replace these.
        /// </summary>
        public int[][] VertexPoints;        // per mesh: vertex id -> point id
        public List<int>[] MeshTriangles;   // per mesh: indices into Triangles
        public int IntersectingPairs;
        // tests (counted in check mode only): candidate pairs the Devillers-Guigue test rejected, and proper pairs whose
        // decision was compared with the construction's
        internal int PrefilterRejected, PrefilterChecked;
        // tests: every proper pair is decided both ways, the prefilter's decision compared with the construction's
        // (InvalidOperationException if they differ); read when the intersections are searched, on the calling thread
        [ThreadStatic] internal static bool CheckPrefilterOnThisThread;
        bool checkPrefilter;
        public int SegmentCrossings;        // points where two intersection segments cross inside a triangle
        /// <summary> segment pairs and segment-point pairs examined in the triangles (for tests: about linear in their number) </summary>
        public long CandidateTests;
        /// <summary> for tests and benchmarks (#2451): edge flips of all face triangulations (a function of the input and the insertion order) </summary>
        internal long TriangulationFlips;
        /// <summary> for tests and benchmarks (#2451): point locations of all face triangulations that fell back to the linear search </summary>
        internal long TriangulationLinearSearches;
        /// <summary> exact stages of the triangulation's Orient and InCircle that the local filter decided (LocalPoints) </summary>
        internal long LocalFilterDecided;
        /// <summary> points converted to local coordinates for that filter (LocalPoints) </summary>
        internal long LocalFilterPoints;
        /// <summary> Orient calls of the triangulation decided 0 by the points' constructions (collinear_on_input_edge or LocalPoints.CollinearByConstruction) </summary>
        internal long ConstructionZeros;
        /// <summary> for tests: the local filter of the triangulation (LocalPoints) on; off gives the same results </summary>
        internal bool LocalFilters = true;
        /// <summary> points that were merged because different constructions gave the same point </summary>
        public int MergedPoints;

        public ExactMeshArrangement(List<DMesh3> meshes)
        {
            Meshes = meshes;
            Triangles = new TriangleList(this);
        }

        public static long EdgeKey(int a, int b)
        {
            return (a < b) ? (((long)a << 32) | (uint)b) : (((long)b << 32) | (uint)a);
        }

        /// <summary> plane key: 4 * triangle for the triangle's plane, 4 * triangle + 1 + k for its edge plane k </summary>
        [MethodImpl(JitHints.Optimize)]
        public Plane PlaneOf(int key)
        {
            InputTriangle t = Triangles[key >> 2];
            return ((key & 3) == 0) ? t.P : t.EdgePlanes[(key & 3) - 1];
        }

        const double U = 2.220446049250313e-16;     // 2^-52
        // absolute term of the error bounds of approximations: relative bounds (multiples of U) fail where a result
        // is subnormal or underflows to zero (absolute error up to 2^-1075 per rounding, or the whole value). Far
        // above that, and far below the distances of distinct points (quotients of bounded integers), so the
        // filters still decide
        internal const double Tiny = 1e-300;
        // for tests: always evaluate the predicates exactly (integer points with double coordinates still go
        // through ExactPredicates, whose own filter is exact)
        internal bool DisableFilters = false;

        static double max_abs(Vector3d a)
        {
            return MathUtil.MaxExact(Math.Abs(a.x), MathUtil.MaxExact(Math.Abs(a.y), Math.Abs(a.z)));
        }

        [MethodImpl(JitHints.Optimize)]
        static bool finite(Vector3d a)
        {
            double s = a.x + a.y + a.z;
            return double.IsNaN(s) == false && double.IsInfinity(s) == false;
        }

        // A x + B y + C z - D for the plane at pa[o..o+3] (relative errors 2^-52) and a point with coordinate errors e
        [MethodImpl(JitHints.Optimize)]
        internal static double plane_value(double[] pa, int o, Vector3d x, double e, out double err)
        {
            double A = pa[o], B = pa[o + 1], C = pa[o + 2], D = pa[o + 3];
            double ax = A * x.x, by = B * x.y, cz = C * x.z;
            // coefficients U, evaluation (3 products, 3 sums) below 2 U of the sum of the absolute terms
            err = 1.01 * (3 * U * (Math.Abs(ax) + Math.Abs(by) + Math.Abs(cz) + Math.Abs(D)) + (Math.Abs(A) + Math.Abs(B) + Math.Abs(C)) * e);
            return ax + by + cz - D;
        }

        /// <summary>
        /// Approximation of the point P + t (Q - P), t = |sp| / (|sp| + |sq|), where the segment P-Q crosses the zero
        /// set of a function (exactly of opposite signs at the ends) with approximate values sp, sq (errors esp, esq).
        /// The error of t is below (esp + esq) / (|sp| + |sq| - esp - esq), and the point stays on the segment.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static Vector3d segment_point(Vector3d P, double ep, Vector3d Q, double eq, double sp, double esp, double sq, double esq, out double err)
        {
            double a = Math.Abs(sp), b = Math.Abs(sq), den = a + b, ee = 1.01 * (esp + esq);
            double t = a / den;
            if (!(t >= 0)) t = 0.5;     // NaN
            if (t > 1) t = 1;
            double dt = (den > 2 * ee) ? ee / (den - ee) + 2 * U : 1;
            if (!(dt < 1)) dt = 1;
            Vector3d d = Q - P;
            err = 1.01 * (MathUtil.MaxExact(ep, eq) + dt * max_abs(d) + 3 * U * (max_abs(P) + max_abs(d))) + Tiny;
            return P + t * d;
        }

        // orient2d of the approximations in coordinates (i, j), with coordinate errors at most e: the determinant and
        // a bound on its error. With errors eps = 2 e + U M of the differences (all at most M): products 2 eps (2 M + eps),
        // rounding 2 U M^2 (Shewchuk: 3 u + 16 u^2 of the terms)
        [MethodImpl(JitHints.Optimize)]
        internal static double orient2d_approx(Vector3d a, Vector3d b, Vector3d c, int i, int j, double e, out double err)
        {
            double bx = b[i] - a[i], by = b[j] - a[j], cx = c[i] - a[i], cy = c[j] - a[j];
            double M = MathUtil.MaxExact(MathUtil.MaxExact(Math.Abs(bx), Math.Abs(by)), MathUtil.MaxExact(Math.Abs(cx), Math.Abs(cy)));
            double eps = 2 * e + U * M;
            err = 1.01 * (2 * eps * (2 * M + eps) + 3 * U * M * M) + Tiny;
            double det = bx * cy - by * cx;
            // (a product overflowed: for M above about 1.34e154 a product can be infinite while the bound, evaluated as
            // 3 U M M, is still finite; the sign of the infinite difference does not stand for the exact points within e.
            // Undecided, as in incircle_approx; review of #732)
            if (!(Math.Abs(det) <= double.MaxValue))
                err = double.PositiveInfinity;
            return det;
        }

        [MethodImpl(JitHints.Optimize)]
        Vector3d planes_approx(int k1, int k2, int k3, out double err)
        {
            return planes_approx(Triangles[k1 >> 2].PlaneApprox, 4 * (k1 & 3), Triangles[k2 >> 2].PlaneApprox, 4 * (k2 & 3),
                Triangles[k3 >> 2].PlaneApprox, 4 * (k3 & 3), out err);
        }

        // the point common to the planes at q1[o1..o1+3], q2[o2..], q3[o3..] (coefficients with relative errors 2^-52)
        [MethodImpl(JitHints.Optimize)]
        internal static Vector3d planes_approx(double[] q1, int o1, double[] q2, int o2, double[] q3, int o3, out double err)
        {
            double a1 = q1[o1], b1 = q1[o1 + 1], c1 = q1[o1 + 2], d1 = q1[o1 + 3];
            double a2 = q2[o2], b2 = q2[o2 + 1], c2 = q2[o2 + 2], d2 = q2[o2 + 3];
            double a3 = q3[o3], b3 = q3[o3 + 1], c3 = q3[o3 + 2], d3 = q3[o3 + 3];
            // cross products and their absolute versions (for the error bounds)
            double c23x = b2 * c3 - c2 * b3, c23y = c2 * a3 - a2 * c3, c23z = a2 * b3 - b2 * a3;
            double c31x = b3 * c1 - c3 * b1, c31y = c3 * a1 - a3 * c1, c31z = a3 * b1 - b3 * a1;
            double c12x = b1 * c2 - c1 * b2, c12y = c1 * a2 - a1 * c2, c12z = a1 * b2 - b1 * a2;
            double p23x = Math.Abs(b2 * c3) + Math.Abs(c2 * b3), p23y = Math.Abs(c2 * a3) + Math.Abs(a2 * c3), p23z = Math.Abs(a2 * b3) + Math.Abs(b2 * a3);
            double p31x = Math.Abs(b3 * c1) + Math.Abs(c3 * b1), p31y = Math.Abs(c3 * a1) + Math.Abs(a3 * c1), p31z = Math.Abs(a3 * b1) + Math.Abs(b3 * a1);
            double p12x = Math.Abs(b1 * c2) + Math.Abs(c1 * b2), p12y = Math.Abs(c1 * a2) + Math.Abs(a1 * c2), p12z = Math.Abs(a1 * b2) + Math.Abs(b1 * a2);
            double det = a1 * c23x + b1 * c23y + c1 * c23z;
            double nx = d1 * c23x + d2 * c31x + d3 * c12x;
            double ny = d1 * c23y + d2 * c31y + d3 * c12y;
            double nz = d1 * c23z + d2 * c31z + d3 * c12z;
            // degree 3 in the coefficients: their errors (U each) and the rounding of 5 operations, below 8 U of the
            // absolute terms
            double edet = 8 * U * (Math.Abs(a1) * p23x + Math.Abs(b1) * p23y + Math.Abs(c1) * p23z);
            double enx = 8 * U * (Math.Abs(d1) * p23x + Math.Abs(d2) * p31x + Math.Abs(d3) * p12x);
            double eny = 8 * U * (Math.Abs(d1) * p23y + Math.Abs(d2) * p31y + Math.Abs(d3) * p12y);
            double enz = 8 * U * (Math.Abs(d1) * p23z + Math.Abs(d2) * p31z + Math.Abs(d3) * p12z);
            Vector3d x = new Vector3d(nx / det, ny / det, nz / det);
            double ad = Math.Abs(det);
            // (nearly dependent planes: no bound, the point is computed exactly)
            err = double.PositiveInfinity;
            if (ad > 2.02 * edet) {
                double den = ad - 1.01 * edet;
                double ex = (enx + Math.Abs(x.x) * edet) / den, ey = (eny + Math.Abs(x.y) * edet) / den, ez = (enz + Math.Abs(x.z) * edet) / den;
                err = 1.01 * MathUtil.MaxExact(ex, MathUtil.MaxExact(ey, ez)) + 2 * U * max_abs(x) + Tiny;
            }
            return x;
        }

        // order of the points: by a generic linear function a . p (few points with different coordinates have equal
        // values, unlike for a single coordinate, so the exact points are rarely needed), then lexicographic
        internal static readonly double[] Alpha = { 1.0, 0.7548776662466927, 0.5698402909980532 };
        static readonly BigInteger[] AlphaInt = { alpha_int(Alpha[0]), alpha_int(Alpha[1]), alpha_int(Alpha[2]) };
        // (each at most 2^53: one limb)
        static readonly ulong[] AlphaLimb = { (ulong)AlphaInt[0], (ulong)AlphaInt[1], (ulong)AlphaInt[2] };
        [MethodImpl(JitHints.Optimize)]
        static BigInteger alpha_int(double a)
        {
            // a * 2^53, an integer for a in [0.5, 1]
            BigInteger m; int e;
            ExactPoint3.Decompose(a, out m, out e);
            return m << (e + 53);
        }

        // a . p of the approximation, with a bound on its error
        [MethodImpl(JitHints.Optimize)]
        internal static double order_key(Vector3d a, double e, out double err)
        {
            double x = Alpha[0] * a.x, y = Alpha[1] * a.y, z = Alpha[2] * a.z;
            err = 1.01 * (2.33 * e + 2 * U * (Math.Abs(x) + Math.Abs(y) + Math.Abs(z))) + Tiny;
            return x + y + z;
        }

        /// <summary> a total order of the exact points (deterministic, unlike point ids); 0 iff the points are equal </summary>
        [MethodImpl(JitHints.Optimize)]
        public int ComparePoints(int a, int b)
        {
            if (a == b)
                return 0;
            PredicateStats.Call(PredicateStats.Kind.ArrCompare);
            if (DisableFilters == false) {
                double ea, eb;
                double ka = order_key(approx[a], approxErr[a], out ea), kb = order_key(approx[b], approxErr[b], out eb);
                double bound = 1.01 * (ea + eb);
                if (ka - kb > bound) return 1;
                if (kb - ka > bound) return -1;
            }
            PredicateStats.ExactStage(PredicateStats.Kind.ArrCompare);
            int ra = exact_ref(a), rb = exact_ref(b);
            if (ra > 0 && rb > 0)
                return FixedArith.ComparePoints(ref fixedPoints[ra - 1], ref fixedPoints[rb - 1], AlphaLimb[0], AlphaLimb[1], AlphaLimb[2]);
            ExactPoint3 pa = Exact(a), pb = Exact(b);
            BigInteger fa = (AlphaInt[0] * pa.X + AlphaInt[1] * pa.Y + AlphaInt[2] * pa.Z) * pb.W;
            BigInteger fb = (AlphaInt[0] * pb.X + AlphaInt[1] * pb.Y + AlphaInt[2] * pb.Z) * pa.W;
            int c = fa.CompareTo(fb);
            if (c != 0)
                return c;
            for (int k = 0; k < 3; ++k) {
                c = (pa[k] * pb.W).CompareTo(pb[k] * pa.W);
                if (c != 0) return c;
            }
            return 0;
        }

        /// <summary>
        /// Merge coincident points from different constructions: each gets the id with the smallest key (a
        /// rational point if there is one, so input vertices keep their coordinates). Candidates are points whose
        /// order keys (with error bounds) overlap; they are compared exactly.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        void merge_points()
        {
            int n = PointCount;
            int[] prev = canonical;
            var ids = new List<int>(n);
            for (int id = 0; id < n; ++id)
                if (prev == null || id >= prev.Length || prev[id] == id)
                    ids.Add(id);
            int m = ids.Count;
            double[] lo = new double[m], hi = new double[m];
            int[] order = new int[m];
            int preTightened = 0;
            double wideFactor = (PreTightenWideMerge && MergeWideErrorFactor > 0) ? MergeWideErrorFactor : 0;
            gParallel.ForRange(m, (k) => {
                int id = ids[k];
                Vector3d a;
                double ea;
                if (merge_enclosure(id, wideFactor, out a, out ea))
                    System.Threading.Interlocked.Add(ref preTightened, 1);
                double e;
                double key = order_key(a, ea, out e);
                e = 1.01 * e + U * Math.Abs(key);
                lo[k] = key - e;
                hi[k] = key + e;
                // an approximation beyond the double range (key or error infinite, interval NaN): the point
                // may equal any other
                if (!(lo[k] <= hi[k])) {
                    lo[k] = double.NegativeInfinity;
                    hi[k] = double.PositiveInfinity;
                }
                order[k] = k;
            });
            MergeWidePreTightened += preTightened;
            double[] sortLo = (double[])lo.Clone();
            Array.Sort(sortLo, order);
            if (TieOrderSeed != 0)
                TiedRuns += permute_ties(sortLo, order, TieOrderSeed);
            int[] next = new int[n];
            for (int id = 0; id < n; ++id)
                next[id] = (prev != null && id < prev.Length) ? prev[id] : id;
            var clusters = new List<KeyValuePair<int, int>>();
            for (int s = 0; s < m; ) {
                double top = hi[order[s]];
                int e = s + 1;
                while (e < m && lo[order[e]] <= top) {
                    top = MathUtil.MaxExact(top, hi[order[e]]);
                    e++;
                }
                if (e - s > 1) {
                    clusters.Add(new KeyValuePair<int, int>(s, e));
                    if (e - s > MergeMaxClusterSize)
                        MergeMaxClusterSize = e - s;
                }
                s = e;
            }
            int merged = 0, pairBoxRejected = 0;
            gParallel.ForRange(clusters.Count, (ci) => {
                bool boxRej;
                int c = merge_cluster(ids, order, lo, clusters[ci].Key, clusters[ci].Value, next, out boxRej);
                if (c > 0)
                    System.Threading.Interlocked.Add(ref merged, c);
                if (boxRej)
                    System.Threading.Interlocked.Add(ref pairBoxRejected, 1);
            });
            MergePairBoxRejected += pairBoxRejected;
            // points merged before follow their (possibly merged) canonical point
            for (int id = 0; id < n; ++id)
                next[id] = next[next[id]];
            MergedPoints += merged;
            canonical = next;
            if (RefreshExactApprox)
                refresh_approx_from_exact(ids, next);
        }

        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();
        /// <summary> bytes allocated per phase (by all threads; 0 on netstandard2.0), for profiling </summary>
        internal Dictionary<string, long> PhaseAllocatedBytes = new Dictionary<string, long>();

        /// <summary>
        /// the budget of Compute: when the pieces of its triangulation (PredictedPieces, known before it) would be more,
        /// Compute stops before the triangulation (Stopped is Budget, Output gets nothing); 0: no limit
        /// </summary>
        internal long MaxPieces;
        internal bool EnableEarlyPieceBudgetCheck;
        internal long PieceLowerBound { get; private set; }
        internal bool HasPiecePrediction { get; private set; }
        /// <summary> Compute stops at the next phase or block of work once this is cancelled (Stopped is Cancelled) </summary>
        internal System.Threading.CancellationToken Cancellation;
        /// <summary> why the last Compute stopped early (None: it ran to the end) </summary>
        internal StopReason Stopped;
        internal enum StopReason { None, Budget, Cancelled }
        /// <summary>
        /// the number of pieces the triangulation of the last Compute adds to Output, computed before it (exact): a
        /// touched input triangle with i points inside it and e on its edges (its corners not counted) is triangulated into
        /// 2 i + e + 1 triangles (Euler's formula, whatever the constraints: the triangulation has exactly these
        /// vertices); an untouched one is one piece, a degenerate or culled one none
        /// </summary>
        public long PredictedPieces;

        // the cancellation as a stop (true: stop now)
        bool cancelled()
        {
            if (Cancellation.IsCancellationRequested == false)
                return false;
            Stopped = StopReason.Cancelled;
            return true;
        }

        // a Compute has run on this instance: the next one starts from the inputs again (reset_run_state)
        bool computed;

        /// <summary>
        /// the state a Compute leaves (issue 1512): points, canonical ids, input triangles, output and counters. A second
        /// Compute on one instance builds them again from the meshes; without this it added the input triangles and points a
        /// second time, next to the merged ones of the first run, and its triangulation inserted a point twice. Point ids
        /// from the first run (also those of AddPoint after it) are invalid afterwards.
        /// </summary>
        void reset_run_state()
        {
            approx = new ChunkedList<Vector3d>();
            approxErr = new ChunkedList<double>();
            keys = new ChunkedList<PointKey>();
            exactRef = new ChunkedList<int>();
            fixedPoints = new FixedPointStore();
            exactPoints = new ChunkedList<ExactBox>();
            inputCoords = new ChunkedList<Vector3d>();
            keyIndex = make_shards<PointKey>();
            rationalIndex = make_shards<HashedPoint>();
            fixedIndex = make_shards<FixedKey>();
            nextPoint = 0;
            canonical = null;
            triangleCount = 0;
            triMesh = null; triTid = null; triCorners = null; triDegenerate = null; triPlanes = null; triTouch = null; RegionOf = null; flatMask = null; regionClipped = null; activeCoplanar = null;
            UsedLinearCoplanarPairs = false;
            UsedPrecomputedSelfPairs = 0;
            SelfJoinHubs = 0; SelfJoinBoxPairs = 0;
            SelfJoinStarsAllPairs = 0;
            ProxySelfJoinHubMeshes = 0;
            ProxyNeededHits = 0; ProxyLeavesPutOff = 0;
            reset_stage5_diagnostics();
            touchedPoints = null;
            planeRep = null;
            Culled = null;
            Output = new List<OutputTriangle>();
            ConstraintEdges = new HashSet<long>(EdgeKeyComparer.Instance);
            MergedPoints = 0;
            SegmentCrossings = 0;
            IntersectingPairs = 0;
            SelfIntersectingPairs = 0;
            PrefilterRejected = 0; PrefilterChecked = 0; PreDecidedPairs = 0;
            CulledCount = 0; CullTests = 0; TriangulatedTriangles = 0;
            CandidatePairs = 0; CandidatePairList = null; NeededList = null; NeededExtraList = null;
            Trees = null;
            TriangulationFlips = 0; TriangulationLinearSearches = 0; BrioFaces = 0; CandidateTests = 0; LocalFilterDecided = 0; LocalFilterPoints = 0; ConstructionZeros = 0;
            RefreshCounts = null;
            MergeWidePreTightened = 0; MergeMaxClusterSize = 0; MergePairBoxRejected = 0;
            crossMeshMask = null;
            PostCulled = null;
            PostCulledCount = 0;
        }

        /// <summary>
        /// Computes the arrangement of Meshes. It may be called again on the same instance (also after Meshes changed): every
        /// call after the first starts from the inputs and gives what a new instance would give. Everything that refers to
        /// points is then invalid: the ids in Output, VertexPoints, ConstraintEdges and Segments, and the ids AddPoint returned
        /// after an earlier Compute (the point tables are emptied, so a stale id may be out of range or another point).
        /// AddPoint before the first Compute is not supported: the inputs' points are numbered by Compute, and the first
        /// Compute does not reset the tables.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public void Compute()
        {
            bool prevInCompute = inCompute;
            inCompute = true;
            try {
                if (computed)
                    reset_run_state();
                computed = true;
                var clock = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
                var total = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
                Stopped = StopReason.None;
                PredictedPieces = 0;
                PieceLowerBound = 0;
                HasPiecePrediction = false;
                TiedRuns = 0;
                if (cancelled())
                    return;
                build_points();
                clock.Lap("setup.points");
                build_triangles();
                clock.Lap("setup.triangles");
                total.Lap("setup");
                if (cancelled())
                    return;
                find_intersections(clock);
                total.Lap("intersections");
                if (cancelled() || CoversDoNotPay || (OnlyAskCovers && has_covers))
                    return;
                merge_points();
                clock.Lap("merge.points");
                if (PostIntersectionCuller != null) {
                    PostCulled = new bool[Triangles.Count];
                    PostIntersectionCuller.PostIntersectionCullOpen();
                    clock.Lap("merge.cull_open");
                    if (cancelled())
                        return;
                }
                // (#1775) With RegionClipping on, endpoint_budget_lower_bound excludes ghost segments via is_ghost_segment
                // (RegionOf, flatMask and regionClipped are frozen after find_intersections), so the bound stays sound.
                if (EnableEarlyPieceBudgetCheck && MaxPieces > 0) {
                    long lowerBound = endpoint_budget_lower_bound();
                    clock.Lap("merge.endpoint_budget");
                    if (cancelled())
                        return;
                    if (lowerBound > MaxPieces) {
                        total.Lap("merge");
                        if (!cancelled()) {
                            PieceLowerBound = lowerBound;
                            Stopped = StopReason.Budget;
                        }
                        return;
                    }
                }
                int before = PointCount;
                int sched = Environment.ProcessorCount > 1 ? DefaultScheduleMode : 0;
                if (sched == 1) {
                    gParallel.ForRangeCapped(Triangles.Count, () => new PrepareScratch(this), (ti, scratch) => {
                        if (Cancellation.IsCancellationRequested == false)
                            prepare_triangle(ti, scratch);
                    }, 128);
                } else if (sched == 2) {
                    gParallel.ForRangeCapped(Triangles.Count, () => new PrepareScratch(this), (ti, scratch) => {
                        if (Cancellation.IsCancellationRequested == false)
                            prepare_triangle(ti, scratch);
                    }, 512);
                } else if (sched == 3) {
                    int[] crossOrder;
                    int crossHeavy;
                    build_lpt_crossings_order(out crossOrder, out crossHeavy);
                    if (crossHeavy > 0) {
                        gParallel.ForRangeLargestFirst(crossHeavy, () => new PrepareScratch(this), (k, scratch) => {
                            if (Cancellation.IsCancellationRequested == false)
                                prepare_triangle(crossOrder[k], scratch);
                        });
                    }
                    int crossTail = crossOrder.Length - crossHeavy;
                    if (crossTail > 0) {
                        gParallel.ForRange(crossTail, () => new PrepareScratch(this), (k, scratch) => {
                            if (Cancellation.IsCancellationRequested == false)
                                prepare_triangle(crossOrder[crossHeavy + k], scratch);
                        });
                    }
                } else {
                    gParallel.ForRange(Triangles.Count, () => new PrepareScratch(this), (ti, scratch) => {
                        if (Cancellation.IsCancellationRequested == false)
                            prepare_triangle(ti, scratch);
                    });
                }
                keyIndex = null;
                clock.Lap("merge.crossings");
                if (cancelled())
                    return;
                if (PointCount > before)
                    merge_points();
                clock.Lap("merge.points2");
                if (cancelled())
                    return;
                int[] triOrder = null;
                int triHeavy = 0;
                if (sched == 3) {
                    long untouchedActive;
                    build_lpt_triangulate_order(out triOrder, out triHeavy, out untouchedActive);
                    PredictedPieces = predict_pieces_lpt(triOrder, triHeavy, untouchedActive);
                } else {
                    PredictedPieces = predict_pieces(sched);
                }
                clock.Lap("merge.predict");
                total.Lap("merge");
                if (cancelled()) {
                    touchedPoints = null;
                    return;
                }
                HasPiecePrediction = true;
                if (MaxPieces > 0 && PredictedPieces > MaxPieces) {
                    Stopped = StopReason.Budget;
                    touchedPoints = null;
                    return;
                }
                var pieces = new List<OutputTriangle>[Triangles.Count];
                var constraints = new List<long>[Triangles.Count];
                edgeLines = RecordEdgeLines ? new Dictionary<long, int[]>[Triangles.Count] : null;
                // (a culled triangle has no pairs, so it is not split: it stays one piece, which the output leaves out)
                if (sched == 1) {
                    gParallel.ForRangeCapped(Triangles.Count, () => new TriangulateScratch(this), (ti, scratch) => {
                        if (Cancellation.IsCancellationRequested == false && triangulated(Triangles[ti]))
                            triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                    }, 128);
                } else if (sched == 2) {
                    gParallel.ForRangeCapped(Triangles.Count, () => new TriangulateScratch(this), (ti, scratch) => {
                        if (Cancellation.IsCancellationRequested == false && triangulated(Triangles[ti]))
                            triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                    }, 512);
                } else if (sched == 3) {
                    if (triHeavy > 0) {
                        gParallel.ForRangeLargestFirst(triHeavy, () => new TriangulateScratch(this), (k, scratch) => {
                            if (Cancellation.IsCancellationRequested == false) {
                                int ti = triOrder[k];
                                triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                            }
                        });
                    }
                    int triTail = triOrder.Length - triHeavy;
                    if (triTail > 0) {
                        gParallel.ForRange(triTail, () => new TriangulateScratch(this), (k, scratch) => {
                            if (Cancellation.IsCancellationRequested == false) {
                                int ti = triOrder[triHeavy + k];
                                triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                            }
                        });
                    }
                } else {
                    gParallel.ForRange(Triangles.Count, () => new TriangulateScratch(this), (ti, scratch) => {
                        if (Cancellation.IsCancellationRequested == false && triangulated(Triangles[ti]))
                            triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                    });
                }
                touchedPoints = null;
                if (ReleaseTouchAfterTriangulation)
                    ReleaseTouchTables();
                if (cancelled())
                    return;
                int pieceCount = 0;
                TriangulatedTriangles = 0;
                for (int ti = 0; ti < Triangles.Count; ++ti) {
                    pieceCount += (pieces[ti] != null) ? pieces[ti].Count : 1;
                    if (pieces[ti] != null)
                        TriangulatedTriangles++;
                }
                Output.Capacity = Math.Max(Output.Capacity, Output.Count + pieceCount);
                for (int ti = 0; ti < Triangles.Count; ++ti) {
                    InputTriangle t = Triangles[ti];
                    if (is_culled(ti) || triangulated(t) == false)
                        continue;
                    if (pieces[ti] != null)
                        Output.AddRange(pieces[ti]);
                    else if (t.Degenerate == false)
                        Output.Add(new OutputTriangle() { Mesh = t.Mesh, Source = ti, A = t.Corners[0], B = t.Corners[1], C = t.Corners[2] });
                    if (constraints[ti] != null)
                        foreach (long key in constraints[ti])
                            ConstraintEdges.Add(key);
                }
                total.Lap("triangulation");
            } finally {
                inCompute = prevInCompute;
            }
        }

        // #4570 Cure 2 four-runs benchmark switch (0=cure1 default, 1=cap128, 2=cap512, 3=lpt_c via ForRangeLargestFirst).
        internal static int DefaultScheduleMode = 0;

        void build_lpt_crossings_order(out int[] order, out int heavyCount)
        {
            int n = Triangles.Count;
            if (n == 0) {
                order = new int[0];
                heavyCount = 0;
                return;
            }
            const int HeavyThreshold = 32;
            var bucketCounts = new int[HeavyThreshold];
            List<(int w, int ti)> heavy = null;
            int total = 0;
            for (int ti = 0; ti < n; ++ti) {
                if (PostCulled != null && PostCulled[ti])
                    continue;
                InputTriangle.Touch t = triTouch[ti];
                if (t == null)
                    continue;
                int segs = t.Segments != null ? t.Segments.Count : 0;
                int pts = t.Points != null ? t.Points.Count : 0;
                int copl = t.Coplanar != null ? t.Coplanar.Count : 0;
                if (segs == 0 && pts == 0 && copl <= 1)
                    continue;
                int w = 2 * segs + pts;
                if (w >= HeavyThreshold) {
                    if (heavy == null) heavy = new List<(int w, int ti)>();
                    heavy.Add((w, ti));
                } else {
                    bucketCounts[w]++;
                }
                total++;
            }
            order = new int[total];
            int pos = 0;
            if (heavy != null) {
                heavy.Sort((a, b) => {
                    int c = b.w.CompareTo(a.w);
                    return c != 0 ? c : a.ti.CompareTo(b.ti);
                });
                for (int i = 0; i < heavy.Count; ++i)
                    order[pos++] = heavy[i].ti;
                heavyCount = heavy.Count;
            } else {
                heavyCount = 0;
            }
            var offsets = new int[HeavyThreshold];
            for (int w = HeavyThreshold - 1; w >= 0; --w) {
                offsets[w] = pos;
                pos += bucketCounts[w];
            }
            for (int ti = 0; ti < n; ++ti) {
                if (PostCulled != null && PostCulled[ti])
                    continue;
                InputTriangle.Touch t = triTouch[ti];
                if (t == null)
                    continue;
                int segs = t.Segments != null ? t.Segments.Count : 0;
                int pts = t.Points != null ? t.Points.Count : 0;
                int copl = t.Coplanar != null ? t.Coplanar.Count : 0;
                if (segs == 0 && pts == 0 && copl <= 1)
                    continue;
                int w = 2 * segs + pts;
                if (w < HeavyThreshold)
                    order[offsets[w]++] = ti;
            }
        }

        void build_lpt_triangulate_order(out int[] order, out int heavyCount, out long untouchedActiveCount)
        {
            int n = Triangles.Count;
            untouchedActiveCount = 0;
            if (n == 0) {
                order = new int[0];
                heavyCount = 0;
                return;
            }
            const int HeavyThreshold = 32;
            var bucketCounts = new int[HeavyThreshold];
            List<(int w, int ti)> heavy = null;
            int total = 0;
            for (int ti = 0; ti < n; ++ti) {
                if (is_culled(ti) || triDegenerate[ti] || triangulated(Triangles[ti]) == false)
                    continue;
                InputTriangle.Touch t = triTouch[ti];
                int segs = (t != null && t.Segments != null) ? t.Segments.Count : 0;
                int pts = (t != null && t.Points != null) ? t.Points.Count : 0;
                if (segs == 0 && pts == 0) {
                    untouchedActiveCount++;
                    continue;
                }
                int w = pts + segs;
                if (w >= HeavyThreshold) {
                    if (heavy == null) heavy = new List<(int w, int ti)>();
                    heavy.Add((w, ti));
                } else {
                    bucketCounts[w]++;
                }
                total++;
            }
            order = new int[total];
            int pos = 0;
            if (heavy != null) {
                heavy.Sort((a, b) => {
                    int c = b.w.CompareTo(a.w);
                    return c != 0 ? c : a.ti.CompareTo(b.ti);
                });
                for (int i = 0; i < heavy.Count; ++i)
                    order[pos++] = heavy[i].ti;
                heavyCount = heavy.Count;
            } else {
                heavyCount = 0;
            }
            var offsets = new int[HeavyThreshold];
            for (int w = HeavyThreshold - 1; w >= 1; --w) {
                offsets[w] = pos;
                pos += bucketCounts[w];
            }
            for (int ti = 0; ti < n; ++ti) {
                if (is_culled(ti) || triDegenerate[ti] || triangulated(Triangles[ti]) == false)
                    continue;
                InputTriangle.Touch t = triTouch[ti];
                int segs = (t != null && t.Segments != null) ? t.Segments.Count : 0;
                int pts = (t != null && t.Points != null) ? t.Points.Count : 0;
                if (segs == 0 && pts == 0)
                    continue;
                int w = pts + segs;
                if (w < HeavyThreshold)
                    order[offsets[w]++] = ti;
            }
        }

        /// <summary>
        /// Release per-triangle touch tables (Segments, Points, Partners, Aliases) right after triangulation while keeping Coplanar.
        /// Set by closed-mesh ExactMeshBoolean callers; left false for open-mesh booleans (CrossingGrid reads Partners),
        /// ExactMeshImprint (reads Segments), and direct ExactMeshArrangement callers.
        /// </summary>
        internal bool ReleaseTouchAfterTriangulation;

        internal void ReleaseTouchTables()
        {
            if (triTouch == null)
                return;
            for (int ti = 0; ti < triTouch.Length; ++ti) {
                var t = triTouch[ti];
                if (t == null)
                    continue;
                t.Segments = null;
                t.Points = null;
                t.Partners = null;
                t.Aliases = null;
                if (t.Coplanar == null)
                    triTouch[ti] = null;
            }
        }



        // the points of each touched input triangle as triangulate_touched inserts them (touched_points), from
        // predict_pieces to the triangulation, which releases them
        int[][] touchedPoints;

        // (#3085) true when the walk of the coplanar stacks cannot run on ti: it needs every boundary of a coplanar triangle inside ti as a
        // constraint with a recorded edge plane. That fails when a coplanar triangle of ti is in a clipped region (its flat edges are ghost
        // segments in ti) and on an active plane of the linear pair path (the partners of the other mesh are not in Coplanar, and their flat
        // edges are never added)
        internal bool HasGhostClips(int ti)
        {
            if (regionClipped == null)
                return false;
            if (IsOnActiveCoplanarPlane(ti))
                return true;
            foreach (int ui in Triangles[ti].Coplanar)
                if (regionClipped[RegionOf[ui]])
                    return true;
            return false;
        }

        // (#1630, #1775) RegionClipping classifies clips of flat edges of embedded regions as ghost segments:
        // prepare_touched moves them out of t.Segments into ghosts, where their endpoints may be discarded.
        // RegionOf, flatMask and regionClipped are frozen after find_intersections(), so calling this helper
        // at the early budget checkpoint and in prepare_touched classifies every segment identically.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool is_ghost_segment(Segment s)
        {
            if (regionClipped == null)
                return false;
            int kk = (s.Line & 3) - 1;
            int ui = s.Line >> 2;
            return kk >= 0 && (flatMask[ui] & (1 << kk)) != 0 && regionClipped[RegionOf[ui]];
        }

        // After the first merge, all known points have canonical ids. Later preparation keeps every point in t.Points
        // and adds both endpoints of every non-ghost segment (!is_ghost_segment). Ghost segments (flat-edge clips of
        // embedded regions when RegionClipping is on) may have their endpoints discarded in prepare_touched and are
        // excluded here; RegionOf, flatMask and regionClipped are frozen after find_intersections, so is_ghost_segment
        // matches prepare_touched identically. Removing Canonical(t.Corners[k]) (whereas touched_points removes raw
        // t.Corners[k]) can only drop additional points, which is the safe direction. Each remaining distinct canonical
        // point requires at least one additional piece (1 + 2*inner + edge >= 1 + |K|).
        [MethodImpl(JitHints.Optimize)]
        long endpoint_budget_lower_bound()
        {
            // Subtract from the budget to avoid summing an unbounded number of possibly duplicate references.
            long remaining = MaxPieces;
            for (int ti = 0; ti < Triangles.Count && remaining >= 0; ++ti) {
                if ((ti & 127) == 0 && cancelled())
                    return 0;
                InputTriangle t = Triangles[ti];
                if (!is_culled(ti) && !t.Degenerate && triangulated(t))
                    remaining -= 1L + t.Points.Count + 2L * t.Segments.Count;
            }
            if (remaining >= 0 || cancelled())
                return 0;

            long lowerBound = 0;
            for (int ti = 0; ti < Triangles.Count; ++ti) {
                if ((ti & 127) == 0 && cancelled())
                    return 0;
                InputTriangle t = Triangles[ti];
                if (is_culled(ti) || t.Degenerate || !triangulated(t))
                    continue;
                lowerBound++;
                if (t.Points.Count > 0 || t.Segments.Count > 0) {
                    HashSet<int> known = null;
                    if (t.Points.Count > 0) {
                        known = canonical_touched_points(t, true);
                        if (known == null)
                            return 0;
                    }
                    int scanned = 0;
                    foreach (Segment s in t.Segments) {
                        if ((++scanned & 1023) == 0 && cancelled())
                            return 0;
                        if (is_ghost_segment(s))
                            continue;
                        if (known == null)
                            known = new HashSet<int>();
                        known.Add(Canonical(s.P));
                        known.Add(Canonical(s.Q));
                    }
                    if (known != null) {
                        for (int k = 0; k < 3; ++k)
                            known.Remove(Canonical(t.Corners[k]));
                        lowerBound += known.Count;
                    }
                }
                if (lowerBound > MaxPieces)
                    return lowerBound;
            }
            return 0;
        }

        // Both the endpoint check and the full predictor start with the same canonical point set.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        HashSet<int> canonical_touched_points(InputTriangle t, bool cancellable)
        {
            var set = new HashSet<int>();
            int scanned = 0;
            foreach (int p in t.Points) {
                if (cancellable && (++scanned & 1023) == 0 && cancelled())
                    return null;
                set.Add(Canonical(p));
            }
            return set;
        }

        // the points of a touched input triangle that its triangulation inserts: the canonical ids of its points without
        // its corners, in the order of ComparePoints (deterministic: point ids are not, they are assigned in parallel)
        [MethodImpl(JitHints.Optimize)]
        int[] touched_points(InputTriangle t)
        {
            HashSet<int> set = canonical_touched_points(t, false);
            for (int k = 0; k < 3; ++k)
                set.Remove(t.Corners[k]);
            var ordered = new int[set.Count];
            set.CopyTo(ordered);
            Array.Sort(ordered, ComparePoints);
            return ordered;
        }

        // PredictedPieces: the pieces of each input triangle as the triangulation will give them (Euler), summed in index order
        [MethodImpl(JitHints.Optimize)]
        long predict_pieces(int sched)
        {
            touchedPoints = new int[Triangles.Count][];
            var per = new int[Triangles.Count];
            // (cancelled: the triangles left are skipped, and the sum is partial; Compute then stops with Cancelled)
            if (sched == 1) {
                gParallel.ForRangeCapped(Triangles.Count, (ti) => {
                    if (Cancellation.IsCancellationRequested == false)
                        per[ti] = predicted_pieces(ti);
                }, 128);
            } else if (sched == 2) {
                gParallel.ForRangeCapped(Triangles.Count, (ti) => {
                    if (Cancellation.IsCancellationRequested == false)
                        per[ti] = predicted_pieces(ti);
                }, 512);
            } else {
                gParallel.ForRange(Triangles.Count, (ti) => {
                    if (Cancellation.IsCancellationRequested == false)
                        per[ti] = predicted_pieces(ti);
                });
            }
            long sum = 0;
            for (int ti = 0; ti < per.Length; ++ti)
                sum += per[ti];
            return sum;
        }

        [MethodImpl(JitHints.Optimize)]
        long predict_pieces_lpt(int[] order, int heavyCount, long untouchedActiveCount)
        {
            touchedPoints = new int[Triangles.Count][];
            var per = new int[order.Length];
            if (heavyCount > 0) {
                gParallel.ForRangeLargestFirst(heavyCount, (k) => {
                    if (Cancellation.IsCancellationRequested == false)
                        per[k] = predicted_pieces(order[k]);
                });
            }
            int tail = order.Length - heavyCount;
            if (tail > 0) {
                gParallel.ForRange(tail, (k) => {
                    if (Cancellation.IsCancellationRequested == false)
                        per[heavyCount + k] = predicted_pieces(order[heavyCount + k]);
                });
            }
            long sum = untouchedActiveCount;
            for (int k = 0; k < per.Length; ++k)
                sum += per[k];
            return sum;
        }

        [MethodImpl(JitHints.Optimize)]
        bool point_on_input_edge(int x, int a, int b, long e)
        {
            int cx = Canonical(x);
            if (cx == a || cx == b)
                return true;
            PointKey key = keys[cx];
            return (key.Kind == PointKind.EdgePlane && key.A == e)
                || (key.Kind == PointKind.Segments && (key.A == e || key.B == e));
        }

        [MethodImpl(JitHints.Optimize)]
        bool all_on_edge(long e, int x, int y)
        {
            int a = (int)(e >> 32), b = (int)(e & 0xFFFFFFFF);
            return point_on_input_edge(x, a, b, e) && point_on_input_edge(y, a, b, e);
        }

        // three points that all lie on the same input edge by their constructions (exact: Orient is 0 without exact_ref)
        [MethodImpl(JitHints.Optimize)]
        bool collinear_on_input_edge(int p, int q, int r)
        {
            PointKey kp = keys[Canonical(p)];
            if (kp.Kind == PointKind.EdgePlane) {
                if (all_on_edge(kp.A, q, r)) return true;
            } else if (kp.Kind == PointKind.Segments) {
                if (all_on_edge(kp.A, q, r) || all_on_edge(kp.B, q, r)) return true;
            }
            PointKey kq = keys[Canonical(q)];
            if (kq.Kind == PointKind.EdgePlane) {
                if (all_on_edge(kq.A, p, r)) return true;
            } else if (kq.Kind == PointKind.Segments) {
                if (all_on_edge(kq.A, p, r) || all_on_edge(kq.B, p, r)) return true;
            }
            PointKey kr = keys[Canonical(r)];
            if (kr.Kind == PointKind.EdgePlane) {
                if (all_on_edge(kr.A, p, q)) return true;
            } else if (kr.Kind == PointKind.Segments) {
                if (all_on_edge(kr.A, p, q) || all_on_edge(kr.B, p, q)) return true;
            }
            return false;
        }

        // the pieces of input triangle ti: those of triangulate (its points as triangulate_touched takes them, the corners
        // left out; a point on an edge has orientation 0 to it, in the projection that the triangulation uses)
        [MethodImpl(JitHints.Optimize)]
        int predicted_pieces(int ti)
        {
            InputTriangle t = Triangles[ti];
            if (is_culled(ti) || t.Degenerate || triangulated(t) == false)
                return 0;
            if (t.Points.Count == 0 && t.Segments.Count == 0)
                return 1;
            int[] pts = touched_points(t);
            touchedPoints[ti] = pts;
            Index3i tc = t.Corners;
            int c0 = tc.a, c1 = tc.b, c2 = tc.c;
            long e0 = EdgeKey(c0, c1), e1 = EdgeKey(c1, c2), e2 = EdgeKey(c2, c0);
            int inner = 0, onEdge = 0;
            foreach (int p in pts) {
                if (point_on_input_edge(p, c0, c1, e0) || point_on_input_edge(p, c1, c2, e1) || point_on_input_edge(p, c2, c0, e2)) {
                    onEdge++;
                    continue;
                }
                bool edge = Orient(t, c0, c1, p) == 0 || Orient(t, c1, c2, p) == 0 || Orient(t, c2, c0, p) == 0;
                if (edge) onEdge++; else inner++;
            }
            return 2 * inner + onEdge + 1;
        }

        [MethodImpl(JitHints.Optimize)]
        void build_points()
        {
            // common exponent: every coordinate is an integer multiple of 2^ScaleExp
            int eMin = int.MaxValue;
            Vector3d min = Vector3d.Zero, max = Vector3d.Zero;
            bool first = true;
            for (int mi = 0; mi <= Meshes.Count; ++mi) {
                DMesh3 mesh = mi < Meshes.Count ? Meshes[mi] : CoverMesh;       // (the covers' vertices are on the grid too)
                if (mesh == null)
                    continue;
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    for (int k = 0; k < 3; ++k) {
                        if (v[k] != 0)
                            eMin = Math.Min(eMin, lowest_exponent(v[k]));
                        if (first || v[k] < min[k]) min[k] = v[k];
                        if (first || v[k] > max[k]) max[k] = v[k];
                    }
                    first = false;
                }
            }
            if (eMin == int.MaxValue)
                eMin = 0;
            ScaleExp = eMin;
            // center of the box, a grid point that is a double (so that the approximations below are exact sums)
            for (int k = 0; k < 3; ++k) {
                double c = Math.Round(ExactPoint3.ScaleB(0.5 * min[k] + 0.5 * max[k], -ScaleExp));
                if (double.IsInfinity(c) || double.IsNaN(c))
                    c = 0;
                centerD[k] = c;
                Center[k] = new BigInteger(c);
            }

            // input points (welded by position: equal doubles are equal points)
            int vertexCount = 0;
            foreach (DMesh3 mesh in Meshes)
                vertexCount += mesh.VertexCount;
            var index = new Dictionary<Vector3d, int>(vertexCount);
            VertexPoints = new int[Meshes.Count][];
            coverVertexPoints = CoverMesh != null ? new int[CoverMesh.MaxVertexID] : null;
            for (int mi = 0; mi <= Meshes.Count; ++mi) {
                DMesh3 mesh = mi < Meshes.Count ? Meshes[mi] : CoverMesh;
                if (mesh == null)
                    continue;
                int[] vertexPoints = mi < Meshes.Count ? (VertexPoints[mi] = new int[mesh.MaxVertexID]) : coverVertexPoints;
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    for (int k = 0; k < 3; ++k)
                        if (v[k] == 0) v[k] = 0;    // -0.0
                    int id;
                    if (index.TryGetValue(v, out id) == false) {
                        id = new_id();
                        index[v] = id;
                        inputCoords.Set(id, v);
                        Vector3d a = Vector3d.Zero;
                        double e = 0;
                        bool hasExact = false;
                        ExactPoint3 x = default(ExactPoint3);
                        for (int k = 0; k < 3; ++k) {
                            // grid value v 2^-ScaleExp (exact) minus the center: rounded once, error below u |a|
                            a[k] = ExactPoint3.ScaleB(v[k], -ScaleExp) - centerD[k];
                            e = MathUtil.MaxExact(e, U * Math.Abs(a[k]));
                        }
                        if (finite(a) == false) {
                            // beyond the double range in grid units
                            x = input_exact(v);
                            hasExact = true;
                            a = x.ApproxVector3d();
                            e = 4 * U * max_abs(a);
                        }
                        store(id, a, e, new PointKey(PointKind.Input, id, 0, 0));
                        if (hasExact)
                            publish_exact(id, x);
                    }
                    vertexPoints[vid] = id;
                }
            }
        }

        /// <summary>
        /// The points of one input triangle in coordinates relative to its first corner, in the projection of the
        /// triangle (L3, docs/design/EXACT_BOOLEAN_TAIL_55928.md, section 4): the second filter of Orient and InCircle in
        /// the triangulation, where the points are close together against their distance from the origin and the
        /// approximations' absolute errors exceed their distances. Each coordinate is the exact difference x - o,
        /// rounded once (ExactPoint3.ToDouble: to nearest since #1410, a 64-bit truncated quotient before), so its error
        /// is below 2^-52 of its magnitude; o cancels exactly in both determinants, which are polynomials in the
        /// differences of the points. Computed when a point first needs it; one instance per worker thread, reset per triangle.
        /// </summary>
        internal sealed class LocalPoints
        {
            readonly ExactMeshArrangement arr;
            InputTriangle t;
            int i, j;
            ExactPoint3 o;
            bool hasOrigin;
            // (created when a point first needs its local coordinates: most triangles never ask)
            Dictionary<int, int> index;
            List<Vector3d> points;
            /// <summary> exact stages that the local filter decided </summary>
            public long Decided;
            /// <summary> points converted </summary>
            public int Count { get { return points == null ? 0 : points.Count; } }
            /// <summary> Orient calls decided 0 by point constructions (collinear_on_input_edge or CollinearByConstruction) </summary>
            public long Zeros;
            // (per plane key: whether that plane meets the triangle's plane in a line, exactly)
            Dictionary<int, bool> cuts;

            /// <summary>
            /// p, q, r collinear by their constructions (sufficient, not necessary): all three lie on one plane K that
            /// meets the triangle's plane in a line (every point of the triangle's arrangement lies in its plane, so they
            /// lie on that line), or all three on the line of one of the triangle's edges. A point lies on K by
            /// construction if K is one of the planes it was constructed from (Planes: three planes, EdgePlane: the plane
            /// and, through the edge's ends, the planes of the triangles they are corners of), or it is a corner of the
            /// triangle whose plane is K. Exact: then Orient is 0, without arithmetic on the points
            /// </summary>
            public bool CollinearByConstruction(int p, int q, int r)
            {
                int tp = arr.CanonicalPlane(4 * t.Index);
                for (int n = 0; n < 3; ++n) {
                    PointKey key = arr.keys[arr.Canonical(n == 0 ? p : n == 1 ? q : r)];
                    if (key.Kind == PointKind.Planes) {
                        if (on_common((int)key.A, tp, p, q, r) || on_common((int)key.B, tp, p, q, r) || on_common((int)key.C, tp, p, q, r))
                            return true;
                    } else if (key.Kind == PointKind.EdgePlane) {
                        if (on_common((int)key.B, tp, p, q, r))
                            return true;
                    }
                }
                Index3i c = t.Corners;
                for (int k = 0; k < 3; ++k) {
                    int a = c[k], b = c[(k + 1) % 3];
                    if (on_edge(p, a, b) && on_edge(q, a, b) && on_edge(r, a, b))
                        return true;
                }
                return false;
            }

            bool on_common(int plane, int tp, int p, int q, int r)
            {
                plane = arr.CanonicalPlane(plane);
                if (plane == tp || arr.OnPlaneByConstruction(p, plane) == false || arr.OnPlaneByConstruction(q, plane) == false
                    || arr.OnPlaneByConstruction(r, plane) == false)
                    return false;
                if (cuts == null)
                    cuts = new Dictionary<int, bool>();
                bool v;
                if (cuts.TryGetValue(plane, out v) == false) {
                    // (the normals not parallel: the cross product of the exact normals is not 0)
                    Plane P = t.P, K = arr.PlaneOf(plane);
                    v = (P.B * K.C - P.C * K.B).IsZero == false || (P.C * K.A - P.A * K.C).IsZero == false || (P.A * K.B - P.B * K.A).IsZero == false;
                    cuts[plane] = v;
                }
                return v;
            }

            // x on the line of the triangle's edge a-b by its construction: a corner of it, or constructed on that edge
            bool on_edge(int x, int a, int b)
            {
                if (x == a || x == b)
                    return true;
                PointKey key = arr.keys[arr.Canonical(x)];
                return key.Kind == PointKind.EdgePlane && key.A == EdgeKey(a, b);
            }

            public LocalPoints(ExactMeshArrangement arr, InputTriangle t)
            {
                this.arr = arr;
                Reset(t);
            }

            internal LocalPoints(ExactMeshArrangement arr)
            {
                this.arr = arr;
            }

            [MethodImpl(JitHints.Optimize)]
            internal void Reset(InputTriangle t)
            {
                this.t = t;
                i = (t.Axis + 1) % 3; j = (t.Axis + 2) % 3;
                hasOrigin = false;
                Decided = 0;
                Zeros = 0;
                if (points != null) {
                    points.Clear();
                    index.Clear();
                }
                if (cuts != null)
                    cuts.Clear();
            }

            /// <summary> the local coordinates of p (x, y, and the bound of their errors as z), false if not usable </summary>
            public bool Get(int p, out Vector3d l)
            {
                int k;
                if (hasOrigin == false) {
                    if (index == null) {
                        index = new Dictionary<int, int>();
                        points = new List<Vector3d>();
                    }
                    o = arr.Exact(t.Corners[0]);
                    // (an input point: an integer grid point)
                    if (o.W.IsOne == false)
                        throw new InvalidOperationException("ExactMeshArrangement: the first corner of a triangle is not a grid point");
                    hasOrigin = true;
                }
                if (index.TryGetValue(p, out k) == false) {
                    ExactPoint3 x = arr.Exact(p);
                    double lx = ExactPoint3.ToDouble(x[i] - o[i] * x.W, x.W, 0), ly = ExactPoint3.ToDouble(x[j] - o[j] * x.W, x.W, 0);
                    double m = MathUtil.MaxExact(Math.Abs(lx), Math.Abs(ly));
                    // (an infinite or NaN value, or a nonzero one near the subnormal range, where the relative bound
                    // does not hold: not usable)
                    if (!(m < 1e300) || tiny(lx) || tiny(ly))
                        lx = double.NaN;
                    k = points.Count;
                    points.Add(new Vector3d(lx, ly, 2.3e-16 * m));
                    index.Add(p, k);
                }
                l = points[k];
                return double.IsNaN(l.x) == false;
            }

            static bool tiny(double v) { return v != 0 && Math.Abs(v) < 1e-290; }
        }

        // incircle determinant of the approximations in coordinates (i, j), with coordinate errors at most e, and a
        // bound on its error
        [MethodImpl(JitHints.Optimize)]
        internal static double incircle_approx(Vector3d fa, Vector3d fb, Vector3d fc, Vector3d fd, int i, int j, double e, out double bound)
        {
            // differences at most M with errors eps = 2 e + U M; lifts and 2x2 minors at most 2 M^2 with errors
            // eta = 2 eps (2 M + eps); the three terms: 3 eta (4 M^2 + eta); rounding (Shewchuk) 10 u of the
            // absolute terms, at most 12 M^4
            double adx = fa[i] - fd[i], ady = fa[j] - fd[j], bdx = fb[i] - fd[i], bdy = fb[j] - fd[j], cdx = fc[i] - fd[i], cdy = fc[j] - fd[j];
            double fdet = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy)
                + (bdx * bdx + bdy * bdy) * (cdx * ady - adx * cdy)
                + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
            double M = MathUtil.MaxExact(MathUtil.MaxExact(MathUtil.MaxExact(Math.Abs(adx), Math.Abs(ady)), MathUtil.MaxExact(Math.Abs(bdx), Math.Abs(bdy))), MathUtil.MaxExact(Math.Abs(cdx), Math.Abs(cdy)));
            double eps = 2 * e + U * M, eta = 2 * eps * (2 * M + eps), M2 = M * M;
            bound = 1.01 * (3 * eta * (4 * M2 + eta) + 64 * U * M2 * M2) + Tiny;
            // (a term overflowed: the terms reach 12 M^4 while the bound's M^4 can still be finite, so for M between about
            // 8e76 and 1.2e77 the sum is +-infinity or NaN with a finite bound, and its sign says nothing; undecided.
            // #710: a difference of two cubes near 1e-223 with a corner at 1e-284, grid coordinates near 1e77)
            if (!(Math.Abs(fdet) <= double.MaxValue))
                bound = double.PositiveInfinity;
            return fdet;
        }

        // d . (a - b) for the direction d rounded to double (fdx, fdy, fdz: relative errors U) and approximations a, b
        // with coordinate errors at most e, and a bound on its error: differences with errors 2 e + U |.|, rounding
        // of the dot product
        [MethodImpl(JitHints.Optimize)]
        internal static double along_approx(double fdx, double fdy, double fdz, Vector3d fa, Vector3d fb, double e, out double bound)
        {
            double ux = fa.x - fb.x, uy = fa.y - fb.y, uz = fa.z - fb.z;
            bound = 1.01 * (2 * e * (Math.Abs(fdx) + Math.Abs(fdy) + Math.Abs(fdz))
                + 5 * U * (Math.Abs(fdx * ux) + Math.Abs(fdy * uy) + Math.Abs(fdz * uz))) + Tiny;
            return fdx * ux + fdy * uy + fdz * uz;
        }

        /// <summary> also intersect the triangles of each mesh with each other (self-intersections) </summary>
        public bool SelfIntersections = false;
        /// <summary> triangles per batch of the candidate pair search (bounds its memory; smaller for tests) </summary>
        internal long CandidateBatchSize = 1 << 24;

        // Operation-aware early-out (active zones, Rossignac and Voelcker 1989): with CullOutsideOf = { m, ... } and
        // CullTest set (ExactMeshBoolean, for a result inside each of the closed meshes m), a triangle of another mesh whose
        // box meets no box of mesh m lies wholly inside or wholly outside m; CullTest(m, triangle) is asked, in parallel,
        // after CullPrepare, and a triangle outside is culled: it takes part in no candidate pair (with any mesh, also its
        // own) and gives no output piece. It stays in MeshTriangles and Trees, so winding number queries still see it (its
        // mesh stays closed). The segments it would have added to other triangles lie outside m, so they only split pieces
        // outside m.
        internal int[] CullOutsideOf;
        internal Func<int, int, bool> CullTest;
        internal Action CullPrepare;
        // per input triangle, after Compute: culled by the early-out; and their number
        internal bool[] Culled;
        internal int CulledCount;
        // (#2409 R1) post-intersection early region cull (keeps Culled/CulledCount dedicated to t3a_cull so safeSurfaceEdges stays active)
        internal bool TrackCrossMeshTouch;
        internal ExactMeshBoolean PostIntersectionCuller;
        internal bool[] PostCulled;
        internal int PostCulledCount;
        ulong[] crossMeshMask;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool is_culled(int ti)
        {
            return Culled[ti] || (PostCulled != null && PostCulled[ti]);
        }

        internal bool TouchesMesh(int ti, int mesh)
        {
            return crossMeshMask == null || (uint)mesh >= 64u || (crossMeshMask[ti] & (1UL << mesh)) != 0;
        }
        // per mesh: whether Compute triangulates its triangles and outputs their pieces (null: all meshes, the default). A mesh that
        // is not takes part in the intersections as usual (the segments and points it adds to the other meshes' triangles are
        // the same), but its own triangles are neither triangulated nor output, and not counted in PredictedPieces. The pieces
        // of the other meshes are the same as without the mask (the triangulation is per input triangle). The exact imprint
        // (docs/internal/design/EXACT_IMPRINT.md) triangulates its target only.
        internal bool[] TriangulateMeshes;
        bool triangulated(InputTriangle t) { return TriangulateMeshes == null || TriangulateMeshes[t.Mesh]; }
        public int SelfIntersectingPairs;
        /// <summary>
        /// for tests: the candidate pairs within a mesh by one self-join of its box tree (each pair once), else by a
        /// query per triangle (each pair found twice, once dropped): the same pairs, in another order
        /// </summary>
        internal bool SelfJoin = true;
        /// <summary>
        /// per mesh (null: none): the mesh is certified to have no self-intersections (SelfIntersectionCertificate, set by ExactMeshBoolean), so
        /// the pairs of its triangles with each other are not looked for. The pairs with the triangles of other meshes are found as before
        /// </summary>
        internal bool[] SkipSelfPairs;
        internal bool skip_self_pairs(int mesh) { return SkipSelfPairs != null && mesh < SkipSelfPairs.Length && SkipSelfPairs[mesh]; }
        /// <summary> the number of times a certified mesh's self-join was skipped (for tests; a mesh counts once in each pair-finding path that asks: self_pairs and the same-mesh proxy loop of the regions. The candidates() path with SelfJoin == false also skips the mesh's own pairs, but does not count: it runs in the pair search's parallel part, and the count would have to be summed there) </summary>
        internal int SkippedSelfJoins;
        /// <summary>
        /// per mesh (null: none): caller-supplied superset of raw (ta, tb) self-intersecting non-degenerate triangle
        /// ID pairs of Meshes[m] (e.g. from MeshRepairMetrics.SelfIntersectionPairsAtMost on Round 0 of MeshRobustRepair).
        /// Filtered here by !Degenerate, !Culled and !touch_only (recovering the exact arrangement self-pair set even
        /// for unwelded coincident vertices).
        /// </summary>
        internal IReadOnlyList<Index2i>[] PrecomputedSelfPairs;
        internal bool has_precomputed_self_pairs(int mesh) { return PrecomputedSelfPairs != null && mesh < PrecomputedSelfPairs.Length && PrecomputedSelfPairs[mesh] != null; }
        /// <summary> diagnostic for tests: number of meshes whose self-pairs came from PrecomputedSelfPairs in the last Compute() </summary>
        internal int UsedPrecomputedSelfPairs;
        /// <summary> minimum vertex degree in a mesh to activate hub-star self-pair decomposition (#2230 Step 1) </summary>
        internal const int DefaultHubDegree = 64;
        [ThreadStatic] internal static bool DisableHubJoinOnThisThread;
        [ThreadStatic] internal static int HubDegreeOverrideOnThisThread;
        /// <summary> diagnostic for tests: hub vertices and fallback all-pair stars handled by self_pairs_hubs in the last Compute() </summary>
        internal int SelfJoinHubs, SelfJoinStarsAllPairs;
        // tests: the box pairs the joins of the last Compute with hubs gave the exact test (without the outlier partition's and the stars')
        internal long SelfJoinBoxPairs;
        /// <summary> diagnostic for tests: meshes whose same-mesh pairs of the linear coplanar path came from the hub-star join (#2492) in the last Compute() </summary>
        internal int ProxySelfJoinHubMeshes;
        /// <summary> per mesh: box tree of its triangles (in the order of MeshTriangles), after Compute() (ExactMeshBoolean releases them after its classification) </summary>
        public TriangleBoxTree[] Trees;

        /// <summary>
        /// Stage 5 (4B-1, docs/internal/design/COPLANAR_REGION_CLIPPING.md section 10): Region-Proxy 3D BVH + exact 2D coplanar walks
        /// and Passes 2A-2C for linear coplanar pair discovery (Commit 4; default is true). Requires RegionClipping and
        /// SelfIntersections; falls back to the legacy path otherwise or when no certified proxy component exists.
        /// </summary>
        internal bool LinearCoplanarPairs = true;
        /// <summary>True if the last Compute() used the Stage 5 proxy-BVH pair path (diagnostic for tests).</summary>
        internal bool UsedLinearCoplanarPairs;

        // for tests: points constructed with triangles of one plane share their key (CanonicalPlane)
        internal bool ShareCoplanarConstructions = true;

        // the early-out of CullOutsideOf: Culled, CulledCount. For each mesh k of CullOutsideOf in turn, the triangles of
        // the other meshes (not culled yet) whose box meets no box of k do not meet its surface: one whose box misses k's
        // whole box lies outside it (k is closed: winding number 0 there); of the others, two with a common corner (an
        // exact point) lie on the same side of k, so CullTest(k, triangle) is asked once per connected set of them (for
        // its smallest triangle), not per triangle. Deterministic: the meshes in the order given, the sets and their
        // representatives depend only on the triangles, not on the thread order.
        void cull(List<AxisAlignedBox3d>[] boxes, TriangleBoxTree[] trees)
        {
            Culled = new bool[Triangles.Count];
            CulledCount = 0;
            CullTests = 0;
            if (CullOutsideOf is null || CullTest is null)
                return;
            CullPrepare?.Invoke();
            var free = new bool[Triangles.Count];
            var parent = new int[Triangles.Count];
            var outside = new bool[Triangles.Count];
            var atPoint = new int[PointCount];
            int culled = 0, tests = 0;
            foreach (int m0 in CullOutsideOf) {
                if (m0 < 0 || m0 >= Meshes.Count)
                    continue;
                TriangleBoxTree tree = trees[m0];
                AxisAlignedBox3d meshBox = AxisAlignedBox3d.Empty;
                foreach (AxisAlignedBox3d bx in boxes[m0])
                    meshBox.Contain(bx);
                Array.Clear(free, 0, free.Length);
                for (int m = 0; m < Meshes.Count; ++m) {
                    if (m == m0)
                        continue;
                    List<int> tris = MeshTriangles[m];
                    gParallel.ForRange(tris.Count, (k) => {
                        int ti = tris[k];
                        if (Triangles[ti].Degenerate || Culled[ti])
                            return;
                        AxisAlignedBox3d bx = boxes[m][k];
                        // (closed boxes: touching counts as meeting)
                        bool missesMeshBox = meshBox.Max.x < bx.Min.x || bx.Max.x < meshBox.Min.x || meshBox.Max.y < bx.Min.y
                            || bx.Max.y < meshBox.Min.y || meshBox.Max.z < bx.Min.z || bx.Max.z < meshBox.Min.z;
                        // (no shared counter: the culled triangles are counted once, at the end)
                        if (missesMeshBox)
                            Culled[ti] = true;
                        else
                            free[ti] = tree.Any(bx) == false;
                    });
                }
                // connected sets by common corners (union-find, the smaller triangle index as the root)
                for (int ti = 0; ti < parent.Length; ++ti)
                    parent[ti] = ti;
                Func<int, int> find = (x) => {
                    while (parent[x] != x) {
                        parent[x] = parent[parent[x]];
                        x = parent[x];
                    }
                    return x;
                };
                for (int p = 0; p < atPoint.Length; ++p)
                    atPoint[p] = -1;
                for (int ti = 0; ti < Triangles.Count; ++ti) {
                    if (free[ti] == false)
                        continue;
                    Index3i c = Triangles[ti].Corners;
                    for (int k = 0; k < 3; ++k) {
                        int other = atPoint[c[k]];
                        if (other >= 0) {
                            int ra = find(ti), rb = find(other);
                            if (ra != rb) {
                                if (ra < rb) parent[rb] = ra; else parent[ra] = rb;
                            }
                        } else
                            atPoint[c[k]] = ti;
                    }
                }
                var roots = new List<int>();
                for (int ti = 0; ti < Triangles.Count; ++ti)
                    if (free[ti] && find(ti) == ti)
                        roots.Add(ti);
                Array.Clear(outside, 0, outside.Length);
                int mesh = m0;
                gParallel.ForRange(roots.Count, (k) => outside[roots[k]] = CullTest(mesh, roots[k]));
                for (int ti = 0; ti < Triangles.Count; ++ti)
                    if (free[ti] && outside[find(ti)])
                        Culled[ti] = true;
                tests += roots.Count;
            }
            for (int ti = 0; ti < Triangles.Count; ++ti)
                if (Culled[ti])
                    culled++;
            CulledCount = culled;
            CullTests = tests;
        }
        // the number of CullTest calls of the last Compute (one per connected set)
        internal int CullTests;
        // the input triangles that were triangulated (split into pieces) in the last Compute
        internal int TriangulatedTriangles;
        // (#3507) what the cull left out: its triangles, plus the triangles of other meshes whose boxes meet theirs (a pair of
        // two culled triangles once). Counting stops once it reaches limit. Serial; needs Trees
        internal long LeftOutByCull(double limit)
        {
            long n = 0;
            var hits = new List<int>();
            for (int m = 0; m < Meshes.Count && n < limit; ++m) {
                foreach (int ti in MeshTriangles[m]) {
                    if (n >= limit)
                        break;
                    if (Culled[ti] == false || Triangles[ti].Degenerate)
                        continue;
                    n++;
                    AxisAlignedBox3d box = triangle_box(Triangles[ti]);
                    for (int other = 0; other < Meshes.Count; ++other) {
                        if (other == m)
                            continue;
                        hits.Clear();
                        Trees[other].Query(box, hits);
                        foreach (int k in hits) {
                            int ui = MeshTriangles[other][k];
                            if (Culled[ui] == false || ti < ui)
                                n++;
                        }
                    }
                }
            }
            return n;
        }

        /// <summary> for tests: false keeps those pairs as candidate pairs </summary>
        internal bool DropCornerContactPairs = true;

        static int clamped(long count) { return count < int.MaxValue ? (int)count : int.MaxValue; }

        // the box of the exact input coordinates of triangle ti, as Trees holds it
        internal AxisAlignedBox3d InputBox(int ti) { return triangle_box(Triangles[ti]); }

        [MethodImpl(JitHints.Optimize)]
        static AxisAlignedBox3d triangle_box(InputTriangle t)
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(t.V0);
            box.Contain(t.V1);
            box.Contain(t.V2);
            return box;
        }

        static Vector3d input_vertex(InputTriangle t, int k)
        {
            return (k == 0) ? t.V0 : (k == 1) ? t.V1 : t.V2;
        }


        [MethodImpl(JitHints.Optimize)]
        void intersect(int ti, int ui)
        {
            InputTriangle T = Triangles[ti], U = Triangles[ui];
            Vector3d t0 = input_vertex(T, 0), t1 = input_vertex(T, 1), t2 = input_vertex(T, 2);
            Vector3d u0 = input_vertex(U, 0), u1 = input_vertex(U, 1), u2 = input_vertex(U, 2);
            // sides with the exact double predicates (same sign as N . (v - a) on the integer grid)
            int sT0 = ExactPredicates.Orient3d(u0, u1, u2, t0);
            int sT1 = ExactPredicates.Orient3d(u0, u1, u2, t1);
            int sT2 = ExactPredicates.Orient3d(u0, u1, u2, t2);
            if ((sT0 > 0 && sT1 > 0 && sT2 > 0) || (sT0 < 0 && sT1 < 0 && sT2 < 0))
                return;
            int sU0 = ExactPredicates.Orient3d(t0, t1, t2, u0);
            int sU1 = ExactPredicates.Orient3d(t0, t1, t2, u1);
            int sU2 = ExactPredicates.Orient3d(t0, t1, t2, u2);
            if ((sU0 > 0 && sU1 > 0 && sU2 > 0) || (sU0 < 0 && sU1 < 0 && sU2 < 0))
                return;

            if (sT0 == 0 && sT1 == 0 && sT2 == 0) {
                intersect_coplanar(ti, ui);
                return;
            }
            // the proper case (no vertex in the other plane): decided by the signs alone, without the points
            // (docs/internal/design/TRITRI_PREFILTER.md); other cases, and pairs that meet, take the construction below
            bool proper = sT0 != 0 && sT1 != 0 && sT2 != 0 && sU0 != 0 && sU1 != 0 && sU2 != 0;
            bool apart = proper && apart_on_the_line(t0, t1, t2, sT0, sT1, sT2, u0, u1, u2, sU0, sU1, sU2);
            if (apart) {
                // Stryker disable once all: without the early return the construction below decides the same (slower)
                if (checkPrefilter == false)
                    return;
                // (counted in check mode only: these pairs are most of the candidates, a shared counter would cost)
                System.Threading.Interlocked.Increment(ref PrefilterRejected);
            }

            if (has_covers && meet_in_covered_cells(ti, ui)) {
                System.Threading.Interlocked.Increment(ref CoverCellPairsDropped);
                return;
            }
            if (has_covers && covered_line_filter(T, sT0, sT1, sT2, U, sU0, sU1, sU2)) {
                System.Threading.Interlocked.Increment(ref IntersectingPairs);
                System.Threading.Interlocked.Increment(ref CoverFilterDropped);
                return;
            }

            // an edge of one in the plane of the other: the parts of the edge that stay are the same for every triangle of that plane
            int edgeU = -1, edgeT = -1;
            if (UsedCoverFacets) {
                edgeU = edge_in_plane(sU0, sU1, sU2); edgeT = edge_in_plane(sT0, sT1, sT2);
                if ((edgeU >= 0 && parts_of_edge(ui, edgeU, ti).Length == 0) || (edgeT >= 0 && parts_of_edge(ti, edgeT, ui).Length == 0)) {
                    System.Threading.Interlocked.Increment(ref IntersectingPairs);
                    System.Threading.Interlocked.Increment(ref CoverFilterDropped);
                    return;
                }
            }

            // All points where T and U meet the intersection line L = Plane(T) ∩ Plane(U) are collinear on L.
            // ComparePoints is a strict linear-lexicographic order (Alpha.p, x, y, z), hence strictly monotonic
            // along every line in Q^3 — ordering the two intervals along L needs no cross-product Direction.
            int loT, hiT, loU, hiU;
            plane_points_min_max(T, sT0, sT1, sT2, 4 * ui, out loT, out hiT);
            plane_points_min_max(U, sU0, sU1, sU2, 4 * ti, out loU, out hiU);
            int lo = (ComparePoints(loT, loU) >= 0) ? loT : loU;
            int hi = (ComparePoints(hiT, hiU) <= 0) ? hiT : hiU;
            int c = ComparePoints(lo, hi);
            if (checkPrefilter && proper)
                System.Threading.Interlocked.Increment(ref PrefilterChecked);
            if (checkPrefilter && proper && apart != (c > 0))
                throw new InvalidOperationException(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "ExactMeshArrangement: the prefilter says {0}, the construction {1} (triangles {2}, {3})", new object[] { apart ? "apart" : "meeting", c > 0 ? "apart" : "meeting", ti, ui }));
            if (c > 0)
                return;
            System.Threading.Interlocked.Increment(ref IntersectingPairs);
            if (c == 0) {
                if (UsedCoverFacets && covered_point(lo, ti, ui, out _))
                    return;
                lock (T.Lock) {
                    T.AddPoint(lo);
                    if (crossMeshMask != null && T.Mesh != U.Mesh)
                        crossMeshMask[ti] |= 1UL << U.Mesh;
                }
                lock (U.Lock) {
                    U.AddPoint(lo);
                    if (crossMeshMask != null && T.Mesh != U.Mesh)
                        crossMeshMask[ui] |= 1UL << T.Mesh;
                }
            } else if (has_covers) {
                var parts = new List<Segment>();
                if (edgeU >= 0 && edgeT < 0 && sU0 + sU1 + sU2 < 0) clip_parts(parts_of_edge(ui, edgeU, ti), lo, hi, 4 * ti, 4 * ui, ti, ui, 0, parts);
                else if (edgeT >= 0 && edgeU < 0 && sT0 + sT1 + sT2 < 0) clip_parts(parts_of_edge(ti, edgeT, ui), lo, hi, 4 * ti, 4 * ui, ti, ui, 0, parts);
                else uncovered_parts(lo, hi, 4 * ti, 4 * ui, ti, ui, 0, parts);
                for (int side = 0; side < 2 && parts.Count > 0; ++side) {
                    InputTriangle X = side == 0 ? T : U;
                    int other = side == 0 ? ui : ti;
                    lock (X.Lock) {
                        foreach (Segment p in parts) {
                            if (p.P == p.Q) X.AddPoint(p.P);
                            else X.AddSegment(new Segment(p.P, p.Q, 4 * other));
                        }
                        X.AddPartner(other);
                    }
                }
            } else {
                lock (T.Lock) {
                    T.AddSegment(new Segment(lo, hi, 4 * ui));
                    T.AddPartner(ui);
                    if (crossMeshMask != null && T.Mesh != U.Mesh)
                        crossMeshMask[ti] |= 1UL << U.Mesh;
                }
                lock (U.Lock) {
                    U.AddSegment(new Segment(lo, hi, 4 * ti));
                    U.AddPartner(ti);
                    if (crossMeshMask != null && T.Mesh != U.Mesh)
                        crossMeshMask[ui] |= 1UL << T.Mesh;
                }
            }
        }

        // Devillers and Guigue (2002), the proper case: the triangles t and u each have their vertices strictly on both
        // sides of the other's plane (sT[k] = Orient3d(u0, u1, u2, t_k), sU[k] = Orient3d(t0, t1, t2, u_k), all non-zero).
        // Both triangles meet the line L of the two planes in a segment; they intersect iff the segments overlap. With
        // p1 the vertex of t alone on its side and p2 the one of u (q, r follow in cyclic order), and q2, r2 swapped where
        // p1 is below u's plane, q1, r1 where p2 is below t's plane, the segments overlap iff
        // Orient3d(p1, q1, p2, q2) <= 0 and Orient3d(p1, r1, r2, p2) <= 0. True: they are apart (no common point)
        [MethodImpl(JitHints.Optimize)]
        internal static bool apart_on_the_line(Vector3d t0, Vector3d t1, Vector3d t2, int[] sT, Vector3d u0, Vector3d u1, Vector3d u2, int[] sU)
        {
            return apart_on_the_line(t0, t1, t2, sT[0], sT[1], sT[2], u0, u1, u2, sU[0], sU[1], sU[2]);
        }

        [MethodImpl(JitHints.Optimize)]
        static bool apart_on_the_line(Vector3d t0, Vector3d t1, Vector3d t2, int sT0, int sT1, int sT2, Vector3d u0, Vector3d u1, Vector3d u2, int sU0, int sU1, int sU2)
        {
            int i, sTi;
            if (sT0 != sT1 && sT0 != sT2) { i = 0; sTi = sT0; }
            else if (sT1 != sT0 && sT1 != sT2) { i = 1; sTi = sT1; }
            else { i = 2; sTi = sT2; }
            int j, sUj;
            if (sU0 != sU1 && sU0 != sU2) { j = 0; sUj = sU0; }
            else if (sU1 != sU0 && sU1 != sU2) { j = 1; sUj = sU1; }
            else { j = 2; sUj = sU2; }
            Vector3d p1 = pick(t0, t1, t2, i), q1 = pick(t0, t1, t2, i + 1), r1 = pick(t0, t1, t2, i + 2);
            Vector3d p2 = pick(u0, u1, u2, j), q2 = pick(u0, u1, u2, j + 1), r2 = pick(u0, u1, u2, j + 2);
            // (a cyclic order keeps the plane's orientation: the sign of p1 to (p2, q2, r2) is sT[i], of p2 to (p1, q1, r1) sU[j])
            if (sTi < 0) { Vector3d w = q2; q2 = r2; r2 = w; }
            if (sUj < 0) { Vector3d w = q1; q1 = r1; r1 = w; }
            return ExactPredicates.Orient3d(p1, q1, p2, q2) > 0 || ExactPredicates.Orient3d(p1, r1, r2, p2) > 0;
        }

        static Vector3d pick(Vector3d a, Vector3d b, Vector3d c, int k)
        {
            k %= 3;
            return k == 0 ? a : k == 1 ? b : c;
        }
    }
}
