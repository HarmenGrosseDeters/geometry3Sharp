// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary>
    /// Intrinsic triangulation of a triangle mesh: the same surface and the same vertices, but triangles whose
    /// edges are geodesics along the surface, described only by their lengths (Sharp, Soliman and Crane,
    /// "Navigating Intrinsic Triangulations", 2019). FlipToDelaunay() flips edges until the triangulation
    /// is intrinsic Delaunay (Bobenko and Springborn 2007): then all cotan weights are non-negative, the
    /// cotan Laplacian satisfies a maximum principle and mass + t * Laplacian is an M-matrix, however
    /// bad (sliver, obtuse, needle) the input triangles are. The geometry is not changed.
    ///
    /// Data structure: halfedges in an array (halfedge 3t+k of triangle t runs from corner k to k+1, in
    /// the mesh orientation), which also represents triangulations that are not simplicial complexes
    /// (two edges between the same vertices), as they occur after intrinsic flips. Every halfedge carries
    /// its length and a signpost: its direction at its tail vertex, as an angle in the vertex' tangent
    /// space, measured counter-clockwise from the first edge of the vertex in the input mesh and scaled
    /// so that the angles around the vertex sum to 2 pi. Boundary vertices are not scaled: their first
    /// boundary edge has the angle 0, the other one the angle sum (so the discrete connection is exactly
    /// flat on flat meshes, boundaries included). The signposts give the correspondence with the input mesh
    /// (TraceEdge) and the Levi-Civita connection used by the vector heat method.
    ///
    /// Degenerate input triangles (zero area, coincident vertices) are handled by intrinsic mollification
    /// (Sharp and Crane, "A Laplacian for Nonmanifold Triangle Meshes", 2020): all edge lengths are
    /// increased by the smallest delta that makes every triangle inequality hold with a margin of
    /// MollifyFactor * mean edge length. Delta is 0 for meshes without (nearly) degenerate triangles.
    ///
    /// Vertices must be manifold (one fan of triangles each; split bowtie vertices first); boundaries are
    /// allowed. Vertices without triangles are not part of the triangulation.
    ///
    /// DelaunayRefine() also inserts vertices (circumcenters, boundary edge midpoints): then the
    /// triangulation has more vertices than the mesh; indices from InputVertexCount on are inserted
    /// vertices (VertexID -1), located on the input surface by VertexPosition / GetInputLocation.
    /// ExtractCommonSubdivision() gives the overlay of the intrinsic and the input triangles.
    /// </summary>
    public partial class IntrinsicTriangulation
    {
        public DMesh3 Mesh { get; private set; }

        /// <summary> amount added to every input edge length by the mollification (0 for good meshes), in the units of the mesh </summary>
        public double MollificationDelta { get { return Up(mollificationDeltaU); } }

        /// <summary> mean input edge length (before mollification), in the units of the mesh </summary>
        public double MeanEdgeLength { get { return Up(meanEdgeLengthU); } }

        // Unit scale (docs/research/MAGNITUDE_ROBUSTNESS_2026-11.md, option (a)): the lengths are stored times 2^-ScaleExponent,
        // with ScaleExponent the binary exponent of the largest coordinate difference along an input edge, so that the longest
        // edge is in [1, 2 sqrt 3). A mesh scaled by 2^j has the same scaled lengths bit for bit, at every scale: the squares
        // and fourth powers of the geometry (areas, cotangents) neither overflow nor underflow, and the absolute thresholds of the
        // walks and of the classes built on this one act on lengths of unit size. The public accessors give caller units.
        double mollificationDeltaU, meanEdgeLengthU;
        bool lengthUnderflow;
        int scaleExp;

        /// <summary> the exponent k of the unit scale: lengths of the triangulation are stored times 2^-k (0 for an empty or non-finite mesh) </summary>
        internal int ScaleExponent { get { return scaleExp; } }

        /// <summary>
        /// the input has edges whose lengths differ by more than 2^200 (the shortest non-zero one is below 2^-200 of the
        /// longest): the squares and fourth powers of the lengths no longer stay clear of the underflow. The classes with a
        /// failure status refuse such an input; this class, FlipToDelaunay and VectorHeatMethod have none, they run and the
        /// result is not reliable: check this flag. Never true for an ordinary mesh
        /// </summary>
        public bool HasLengthDisparity { get; private set; }

        /// <summary> x times 2^k, exact except for a result that is subnormal or overflows </summary>
        internal double Up(double x) { return scaleExp == 0 ? x : ExactPoint3.ScaleB(x, scaleExp); }
        /// <summary> an area of unit scale in the units of the mesh (times 2^2k) </summary>
        internal double UpArea(double a) { return scaleExp == 0 ? a : ExactPoint3.ScaleB(a, 2 * scaleExp); }
        internal Vector2d Up(Vector2d v) { return scaleExp == 0 ? v : new Vector2d(Up(v.x), Up(v.y)); }
        /// <summary> mean input edge length in unit scale </summary>
        internal double MeanEdgeLengthU { get { return meanEdgeLengthU; } }
        /// <summary> the distance of two positions of the mesh, with the square of the difference taken in unit scale (no overflow beyond about 2^511) </summary>
        internal double DistanceBetween(Vector3d a, Vector3d b) { return scaleExp == 0 ? a.Distance(b) : Up(Down(b - a).Length); }
        /// <summary> x times 2^-k </summary>
        internal double Down(double x) { return scaleExp == 0 ? x : ExactPoint3.ScaleB(x, -scaleExp); }
        internal Vector3d Down(Vector3d v) { return scaleExp == 0 ? v : new Vector3d(ExactPoint3.ScaleB(v.x, -scaleExp), ExactPoint3.ScaleB(v.y, -scaleExp), ExactPoint3.ScaleB(v.z, -scaleExp)); }
        /// <summary> the difference b - a of two mesh positions in unit scale (the difference is taken first, in the units of the mesh) </summary>
        internal Vector3d DownDiff(Vector3d a, Vector3d b) { return Down(b - a); }

        /// <summary> edge length of halfedge h in unit scale (see ScaleExponent) </summary>
        internal double LengthU(int h) { return hLen[h]; }

        int N, F;               // current vertex and triangle counts (arrays may be larger)
        int N0, F0;             // input vertex and triangle counts
        int[] toIndex;          // mesh vid -> vertex index (-1 if not in a triangle)
        int[] toVertex;         // vertex index -> mesh vid (-1 for inserted vertices)

        // intrinsic halfedges
        int[] hV;               // tail vertex index
        int[] hTwin;            // -1 on the boundary
        double[] hLen;
        double[] hAngle;        // signpost angle at the tail
        int[] vHe;              // an outgoing halfedge; the first one counter-clockwise at boundary vertices
        double[] vScale;        // signpost angle per actual angle
        double[] vAngleSum;
        bool[] vBoundary;

        // the input mesh, in the same halfedge layout, for TraceEdge
        int[] inTwin;
        double[] inAngle;
        Vector2d[] inLayout;    // per input halfedge: the position of its tail in a layout of its triangle
        int[] inTid;            // triangle index -> mesh tid
        int[] inVHe;

        // inserted vertices (index >= N0): input triangle index, position in its layout (inLayout), and the
        // direction (in that layout) of signpost angle 0; on the boundary also the input boundary halfedge
        // and the parameter along it
        int[] vInTri;
        Vector2d[] vInPos;
        double[] vInRef;
        int[] vInEdge;
        double[] vInEdgeT;


        /// <param name="mesh"> input triangle mesh to build the intrinsic triangulation on </param>
        /// <param name="mollifyFactor"> minimum triangle inequality margin, relative to the mean edge length </param>
        public IntrinsicTriangulation(DMesh3 mesh, double mollifyFactor = 1e-6)
        {
            Mesh = mesh;
            build(mollifyFactor);
        }

        /// <summary> number of vertices of the triangulation (those used by triangles) </summary>
        public int VertexCount { get { return N; } }
        /// <summary> number of vertices of the input mesh in the triangulation; indices from here on are inserted </summary>
        public int InputVertexCount { get { return N0; } }
        /// <summary> is vertex index i inserted by DelaunayRefine (not a mesh vertex)? </summary>
        public bool IsInserted(int i) { return i >= N0; }
        public int TriangleCount { get { return F; } }
        public int HalfedgeCount { get { return 3 * F; } }

        /// <summary> mesh vertex id of vertex index i, -1 for inserted vertices </summary>
        public int VertexID(int i) { return i < N0 ? toVertex[i] : -1; }
        /// <summary> vertex index of a mesh vertex id, -1 if the vertex is not used by a triangle </summary>
        public int VertexIndex(int vid) { return (vid >= 0 && vid < toIndex.Length) ? toIndex[vid] : -1; }

        public static int Next(int h) { return 3 * (h / 3) + (h % 3 + 1) % 3; }
        public static int Prev(int h) { return 3 * (h / 3) + (h % 3 + 2) % 3; }
        /// <summary> tail vertex index of halfedge h </summary>
        public int Tail(int h) { return hV[h]; }
        /// <summary> head vertex index of halfedge h </summary>
        public int Head(int h) { return hV[Next(h)]; }
        public int Twin(int h) { return hTwin[h]; }
        public double Length(int h) { return Up(hLen[h]); }
        /// <summary> signpost: direction of halfedge h in the tangent space of its tail (see class comment) </summary>
        public double Signpost(int h) { return hAngle[h]; }
        /// <summary> direction of the edge of h at its head vertex, pointing back to the tail </summary>
        public double ReverseSignpost(int h) { return hTwin[h] >= 0 ? hAngle[hTwin[h]] : LastSignpost(Head(h)); }
        /// <summary> signpost of the second boundary edge of boundary vertex index i (its angle sum; boundary vertices are not scaled) </summary>
        public double LastSignpost(int i) { return vScale[i] * vAngleSum[i]; }

        internal static double vertex_scale(bool boundary, double angleSum)
        {
            return (boundary || !(angleSum > 0)) ? 1 : 2 * Math.PI / angleSum;
        }
        public bool IsBoundaryVertex(int i) { return vBoundary[i]; }
        /// <summary> sum of the triangle angles at vertex index i (2 pi minus the angle defect) </summary>
        public double AngleSum(int i) { return vAngleSum[i]; }
        /// <summary> signpost angle per actual angle at vertex index i (2 pi / angle sum; 1 on the boundary) </summary>
        public double AngleScale(int i) { return vScale[i]; }
        /// <summary> an outgoing halfedge of vertex index i (at a boundary vertex the boundary edge with signpost 0) </summary>
        public int VertexHalfedge(int i) { return vHe[i]; }
        /// <summary> next outgoing halfedge counter-clockwise around the tail, -1 after the last at a boundary vertex </summary>
        public int NextAroundVertex(int h) { return hTwin[Prev(h)]; }

        /// <summary> triangle t as mesh vertex ids (-1 for vertices inserted by DelaunayRefine; GetTriangleIndices gives all) </summary>
        public Index3i GetTriangle(int t)
        {
            return new Index3i(toVertex[hV[3 * t]], toVertex[hV[3 * t + 1]], toVertex[hV[3 * t + 2]]);
        }
        /// <summary> triangle t as vertex indices </summary>
        public Index3i GetTriangleIndices(int t)
        {
            return new Index3i(hV[3 * t], hV[3 * t + 1], hV[3 * t + 2]);
        }

        /// <summary> interior angle of the triangle of h at the tail of h </summary>
        public double CornerAngle(int h)
        {
            // sides: h (tail-head), prev(h) (third-tail); opposite: next(h)
            return angle_from_lengths(hLen[Next(h)], hLen[h], hLen[Prev(h)]);
        }

        /// <summary> cotangent of the angle opposite halfedge h in its triangle </summary>
        public double OppositeCotan(int h)
        {
            return cotan_from_lengths(hLen[h], hLen[Next(h)], hLen[Prev(h)]);
        }

        /// <summary> cotan weight of the edge of h: half the sum of the cotangents of the opposite angles </summary>
        public double CotanWeight(int h)
        {
            double w = 0.5 * OppositeCotan(h);
            if (hTwin[h] >= 0) w += 0.5 * OppositeCotan(hTwin[h]);
            return w;
        }

        /// <summary> area of triangle t, in the units of the mesh (squared): +infinity (or 0) where the square of the units leaves the double range, beyond about 2^+-510 </summary>
        public double TriangleArea(int t)
        {
            return scaleExp == 0 ? TriangleAreaU(t) : ExactPoint3.ScaleB(TriangleAreaU(t), 2 * scaleExp);
        }

        /// <summary> area of triangle t in unit scale </summary>
        internal double TriangleAreaU(int t)
        {
            return area_from_lengths(hLen[3 * t], hLen[3 * t + 1], hLen[3 * t + 2]);
        }

        /// <summary>
        /// isometric layout of triangle t in the plane, counter-clockwise: corner 0 at the origin, corner 1
        /// on the positive x axis
        /// </summary>
        public void GetTriangleLayout(int t, out Vector2d q0, out Vector2d q1, out Vector2d q2)
        {
            GetTriangleLayoutU(t, out q0, out q1, out q2);
            if (scaleExp == 0) return;
            q1 = new Vector2d(Up(q1.x), Up(q1.y));
            q2 = new Vector2d(Up(q2.x), Up(q2.y));
        }

        /// <summary> the layout of GetTriangleLayout in unit scale </summary>
        internal void GetTriangleLayoutU(int t, out Vector2d q0, out Vector2d q1, out Vector2d q2)
        {
            int h = 3 * t;
            double a0 = CornerAngle(h);
            q0 = Vector2d.Zero;
            q1 = new Vector2d(hLen[h], 0);
            double l2 = hLen[h + 2];
            q2 = new Vector2d(l2 * CoreMath.Cos(a0), l2 * CoreMath.Sin(a0));
        }

        /// <summary> smallest triangle angle (radians) </summary>
        public double MinAngle()
        {
            double m = Math.PI;
            for (int h = 0; h < 3 * F; ++h) m = Math.Min(m, CornerAngle(h));
            return m;
        }

        /// <summary> largest triangle angle (radians) </summary>
        public double MaxAngle()
        {
            double m = 0;
            for (int h = 0; h < 3 * F; ++h) m = Math.Max(m, CornerAngle(h));
            return m;
        }


        /// <summary> the shortest non-zero edge of the input in unit scale below which the input counts as disparate (2^-200) </summary>
        const double DisparityLimit = 6.223015277861142e-61;

        // the binary exponent of the largest coordinate difference along an input edge (0 if none is finite and non-zero)
        int largest_edge_exponent() { return EdgeExponent(Mesh); }

        /// <summary> the unit scale exponent of the mesh: the binary exponent of its largest coordinate difference along a triangle edge (0 if there is none) </summary>
        internal static int EdgeExponent(DMesh3 mesh)
        {
            double m = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d d = mesh.GetVertex(tri[(k + 1) % 3]) - mesh.GetVertex(tri[k]);
                    m = Math.Max(m, Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z))));
                }
            }
            return (m > 0 && !double.IsInfinity(m)) ? binary_exponent(m) : 0;
        }

        // the binary exponent of a finite x > 0: x = m 2^e with m in [1, 2)
        internal static int binary_exponent(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            if (e != 0) return e - 1023;
            // subnormal: normalize (exact)
            bits = BitConverter.DoubleToInt64Bits(x * 18446744073709551616.0);
            return (int)((bits >> 52) & 0x7FF) - 1023 - 64;
        }

        /// <summary> do the edge lengths of the mesh differ by more than 2^200 (the shortest non-zero one is below 2^-200 of the longest)? </summary>
        internal static bool HasEdgeDisparity(DMesh3 mesh)
        {
            int k = EdgeExponent(mesh);
            double shortest = double.MaxValue;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                for (int c = 0; c < 3; ++c) {
                    Vector3d d = mesh.GetVertex(tri[(c + 1) % 3]) - mesh.GetVertex(tri[c]);
                    double x = ExactPoint3.ScaleB(d.x, -k), y = ExactPoint3.ScaleB(d.y, -k), z = ExactPoint3.ScaleB(d.z, -k);
                    double l = Math.Sqrt(x * x + y * y + z * z);
                    if (l == 0 && (x != 0 || y != 0 || z != 0)) return true;      // the squares vanish: below about 2^-511 of the longest edge
                    if (l > 0 && l < shortest) shortest = l;
                }
            }
            return shortest < DisparityLimit;
        }

        // the length of the input edge a-b in unit scale: the same bits at every 2^j scale of the mesh
        double edge_length_unit(int a, int b)
        {
            Vector3d d = Down(Mesh.GetVertex(b) - Mesh.GetVertex(a));
            double l = Math.Sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
            if (l == 0 && (d.x != 0 || d.y != 0 || d.z != 0)) lengthUnderflow = true;       // below about 2^-511 of the longest edge: the squares vanish
            return l;
        }

        void build(double mollifyFactor)
        {
            toIndex = new int[Mesh.MaxVertexID];
            for (int k = 0; k < toIndex.Length; ++k) toIndex[k] = -1;
            var vlist = new List<int>();
            var tlist = new List<int>();
            foreach (int tid in Mesh.TriangleIndices()) {
                tlist.Add(tid);
                Index3i t = Mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    if (toIndex[t[k]] < 0) { toIndex[t[k]] = vlist.Count; vlist.Add(t[k]); }
            }
            toVertex = vlist.ToArray();
            inTid = tlist.ToArray();
            N = toVertex.Length;
            F = inTid.Length;

            hV = new int[3 * F];
            hTwin = new int[3 * F];
            hLen = new double[3 * F];
            hAngle = new double[3 * F];
            scaleExp = largest_edge_exponent();
            var edgeHalf = new Dictionary<int, int>();      // mesh eid -> first halfedge seen
            double sum = 0;
            for (int t = 0; t < F; ++t) {
                Index3i tri = Mesh.GetTriangle(inTid[t]);
                for (int k = 0; k < 3; ++k) {
                    int h = 3 * t + k;
                    int a = tri[k], b = tri[(k + 1) % 3];
                    hV[h] = toIndex[a];
                    hTwin[h] = -1;
                    hLen[h] = edge_length_unit(a, b);
                    sum += hLen[h];
                    int eid = Mesh.FindEdge(a, b);
                    int other;
                    if (edgeHalf.TryGetValue(eid, out other)) {
                        hTwin[h] = other; hTwin[other] = h;
                        hLen[h] = hLen[other];      // bitwise the same length on both sides
                    } else
                        edgeHalf[eid] = h;
                }
            }
            meanEdgeLengthU = (F > 0) ? sum / (3 * F) : 0;

            double shortest = double.MaxValue;
            for (int h = 0; h < 3 * F; ++h) if (hLen[h] > 0 && hLen[h] < shortest) shortest = hLen[h];
            HasLengthDisparity = shortest < DisparityLimit || lengthUnderflow;       // (before the mollification, which lengthens the short edges)

            // mollification
            double eps = mollifyFactor * meanEdgeLengthU;
            double delta = 0;
            for (int t = 0; t < F; ++t)
                for (int k = 0; k < 3; ++k) {
                    double a = hLen[3 * t + k], b = hLen[3 * t + (k + 1) % 3], c = hLen[3 * t + (k + 2) % 3];
                    delta = Math.Max(delta, eps - (b + c - a));
                }
            mollificationDeltaU = delta;
            if (delta > 0)
                for (int h = 0; h < 3 * F; ++h) hLen[h] += delta;

            // vertex fans: the outgoing halfedges counter-clockwise, starting at the boundary
            vHe = new int[N];
            for (int i = 0; i < N; ++i) vHe[i] = -1;
            for (int h = 0; h < 3 * F; ++h) {
                int i = hV[h];
                if (vHe[i] < 0 || hTwin[h] < 0) vHe[i] = h;
            }
            vScale = new double[N];
            vAngleSum = new double[N];
            vBoundary = new bool[N];
            int[] fanCount = new int[N];
            for (int i = 0; i < N; ++i) {
                int h0 = vHe[i];
                vBoundary[i] = hTwin[h0] < 0;
                double s = 0;
                int h = h0, count = 0;
                while (true) {
                    count++;
                    s += CornerAngle(h);
                    int nh = NextAroundVertex(h);
                    if (nh < 0 || nh == h0) break;
                    h = nh;
                    if (count > 3 * F) break;
                }
                fanCount[i] = count;
                vAngleSum[i] = s;
                vScale[i] = vertex_scale(vBoundary[i], s);
                double phi = 0;
                h = h0;
                for (int k = 0; k < count; ++k) {
                    hAngle[h] = phi;
                    phi += vScale[i] * CornerAngle(h);
                    h = NextAroundVertex(h);
                }
            }
            // manifold check: each vertex' fan must contain all its halfedges
            int[] heCount = new int[N];
            for (int h = 0; h < 3 * F; ++h) heCount[hV[h]]++;
            for (int i = 0; i < N; ++i)
                if (heCount[i] != fanCount[i])
                    throw new ArgumentException("IntrinsicTriangulation: non-manifold (bowtie) vertex " + toVertex[i]
                        + "; split bowtie vertices first");

            inTwin = (int[])hTwin.Clone();
            inAngle = (double[])hAngle.Clone();
            inVHe = (int[])vHe.Clone();
            inLayout = new Vector2d[3 * F];
            for (int t = 0; t < F; ++t) {
                Vector2d q0, q1, q2;
                GetTriangleLayoutU(t, out q0, out q1, out q2);
                inLayout[3 * t] = q0; inLayout[3 * t + 1] = q1; inLayout[3 * t + 2] = q2;
            }
            N0 = N; F0 = F;
            vInTri = new int[N]; vInPos = new Vector2d[N]; vInRef = new double[N];
            vInEdge = new int[N]; vInEdgeT = new double[N];
            for (int i = 0; i < N; ++i) { vInTri[i] = -1; vInEdge[i] = -1; }
        }


        /// <summary> is the edge of h locally Delaunay (opposite angles sum to at most pi)? Boundary edges are. </summary>
        public bool IsDelaunay(int h, double tolerance = 1e-10)
        {
            if (hTwin[h] < 0) return true;
            return OppositeCotan(h) + OppositeCotan(hTwin[h]) >= -tolerance;
        }

        /// <summary> are all edges locally Delaunay? </summary>
        public bool IsDelaunay(double tolerance = 1e-10)
        {
            for (int h = 0; h < 3 * F; ++h)
                if (IsDelaunay(h, tolerance) == false) return false;
            return true;
        }


        /// <summary>
        /// Flips edges until every edge is intrinsic Delaunay (Lawson's algorithm, which terminates for
        /// intrinsic triangulations, Indermitte et al. 2001). Returns the number of flips. For edge lengths more than 2^200 apart
        /// (HasLengthDisparity) the lengths of the triangulation leave the range of the geometry and the flips are not reliable.
        /// </summary>
        public int FlipToDelaunay(double tolerance = 1e-10)
        {
            var seeds = new List<int>();
            for (int h = 0; h < 3 * F; ++h)
                if (hTwin[h] > h) seeds.Add(h);
            return flip_from(seeds, null, tolerance);
        }

        // Lawson flips starting from the edges of the seed halfedges; the faces of all flipped edges are
        // added to changedFaces (if not null). Returns the number of flips.
        int flip_from(IEnumerable<int> seeds, List<int> changedFaces, double tolerance)
        {
            var queue = new Queue<int>();
            var queued = new HashSet<int>();
            foreach (int s in seeds) {
                if (hTwin[s] < 0) continue;
                int rep = Math.Min(s, hTwin[s]);
                if (queued.Add(rep)) queue.Enqueue(rep);
            }
            int flips = 0;
            // a guard against cycling by rounding only: a sheared strip needs about F^2 / 8 flips (#3930). With a tolerance below the rounding
            // of the cotangents, points on one circle do cycle, and only this limit ends it: there it stays linear in F
            long maxFlips = 100L * 3 * F + 1000 + (tolerance >= 1e-12 ? Math.Min((long)F * F, 1000000000) : 0);
            while (queue.Count > 0 && flips < maxFlips) {
                int h = queue.Dequeue();
                queued.Remove(h);
                int t = hTwin[h];
                if (t < 0) continue;
                if (IsDelaunay(h, tolerance)) continue;
                if (FlipEdge(h) == false) continue;
                flips++;
                if (changedFaces != null) { changedFaces.Add(h / 3); changedFaces.Add(t / 3); }
                // the four outer edges of the diamond (now Next/Prev of h and its twin)
                int[] outer = { Next(h), Prev(h), Next(t), Prev(t) };
                foreach (int o in outer) {
                    int ot = hTwin[o];
                    if (ot < 0) continue;
                    int rep = Math.Min(o, ot);
                    if (queued.Add(rep)) queue.Enqueue(rep);
                }
            }
            return flips;
        }


        /// <summary>
        /// Flips the interior edge of halfedge h (i -> j, in triangle (i, j, k), twin in (j, i, l)) to the
        /// edge (k, l). Returns false (and changes nothing) if the edge is on the boundary or the two
        /// triangles do not form a convex quadrilateral. Afterwards h runs k -> l and its twin l -> k.
        /// </summary>
        public bool FlipEdge(int h)
        {
            int ta = hTwin[h];
            if (ta < 0 || ta / 3 == h / 3) return false;
            int ha = h, hb = Next(ha), hc = Prev(ha);       // i->j, j->k, k->i
            int tb = Next(ta), tc = Prev(ta);               // i->l, l->j
            int vi = hV[ha], vj = hV[hb], vk = hV[hc], vl = hV[tc];

            // layout: i at the origin, j on the x axis, k above, l below
            double lij = hLen[ha];
            double aI1 = CornerAngle(ha), aI2 = CornerAngle(tb);        // angles at i in both triangles
            double aJ1 = CornerAngle(hb), aJ2 = CornerAngle(ta);        // angles at j
            if (aI1 + aI2 >= Math.PI - 1e-12 || aJ1 + aJ2 >= Math.PI - 1e-12)
                return false;
            Vector2d pk = hLen[hc] * new Vector2d(CoreMath.Cos(aI1), CoreMath.Sin(aI1));
            Vector2d pl = hLen[tb] * new Vector2d(CoreMath.Cos(aI2), -CoreMath.Sin(aI2));
            double lkl = pk.Distance(pl);
            if (!(lkl > 0)) return false;

            // signposts of the new edge: from k->i (counter-clockwise, by the new angle at k), from l->j
            double angK = angle_from_lengths(hLen[tb], hLen[hc], lkl);      // in (k, i, l) at k: opposite i->l
            double angL = angle_from_lengths(hLen[hb], hLen[tc], lkl);      // in (l, j, k) at l: opposite j->k
            // (boundary signposts run from 0 to the angle sum, which can exceed 2 pi: not wrapped)
            double phiK = add_angle(vk, hAngle[hc], vScale[vk] * angK);
            double phiL = add_angle(vl, hAngle[tc], vScale[vl] * angL);

            long crossedTwice = hN != null ? flipped_coordinate_twice(ha, ta) : 0;
            if (flipUndoLog != null)
                record_flip_undo(ha, hb, hc, ta, tb, tc, vi, vj, vk, vl);
            changed = true;
            MutationEpoch++;

            // new triangles: slot (ha, hb, hc) = (k->l, l->j, j->k), slot (ta, tb, tc) = (l->k, k->i, i->l)
            relocate(new[] { hb, tc, hc, tb }, new[] { hc, hb, tb, tc });
            set_he(ha, vk, ta, lkl, phiK);
            set_he(ta, vl, ha, lkl, phiL);
            if (hN != null) set_flipped_coordinates(ha, ta, crossedTwice);
            // vertex halfedges on the flipped edge: i->j is gone (i->l, now in tc), j->i too (j->k, now in hc)
            if (vHe[vi] == ha) vHe[vi] = tc;
            if (vHe[vj] == ta) vHe[vj] = hc;
            return true;
        }

        // Snapshot of the exact pre-flip state of one diamond (6 halfedges + 4 vertex halfedges + optional integer coords).
        // Zero heap allocation per flip when recording; null log means zero overhead for all other callers.
        struct FlipUndo
        {
            public int Ha, Ta;
            public int V0, V1, V2, V3, V4, V5;
            public int T0, T1, T2, T3, T4, T5;
            public double L0, L1, L2, L3, L4, L5;
            public double A0, A1, A2, A3, A4, A5;
            public int Vi, Vj, Vk, Vl;
            public int HeI, HeJ, HeK, HeL;
            public bool OldChanged;
            public bool HadIntCoords;
            public int N0, N1, N2, N3, N4, N5;
            public int R0, R1, R2, R3, R4, R5;
        }

        List<FlipUndo> flipUndoLog;

        /// <summary> Incremented on every flip, undo, or non-undoable mutation so reuse caches detect external edits. </summary>
        internal long MutationEpoch { get; private set; }

        /// <summary> Enables recording of subsequent flips for LIFO restoration via <see cref="UndoFlips"/>. </summary>
        internal void BeginFlipUndoLog()
        {
            if (flipUndoLog == null) flipUndoLog = new List<FlipUndo>();
        }

        /// <summary> Current rollback mark in the flip-undo log (-1 if recording is inactive). </summary>
        internal int FlipUndoMark { get { return flipUndoLog != null ? flipUndoLog.Count : -1; } }

        internal bool CanUndoFlipsTo(int mark)
        {
            return flipUndoLog != null && mark >= 0 && mark <= flipUndoLog.Count;
        }

        internal void InvalidateFlipUndoLog()
        {
            flipUndoLog = null;
            MutationEpoch++;
        }

        void record_flip_undo(int ha, int hb, int hc, int ta, int tb, int tc, int vi, int vj, int vk, int vl)
        {
            var u = new FlipUndo {
                Ha = ha, Ta = ta,
                V0 = hV[ha], V1 = hV[hb], V2 = hV[hc], V3 = hV[ta], V4 = hV[tb], V5 = hV[tc],
                T0 = hTwin[ha], T1 = hTwin[hb], T2 = hTwin[hc], T3 = hTwin[ta], T4 = hTwin[tb], T5 = hTwin[tc],
                L0 = hLen[ha], L1 = hLen[hb], L2 = hLen[hc], L3 = hLen[ta], L4 = hLen[tb], L5 = hLen[tc],
                A0 = hAngle[ha], A1 = hAngle[hb], A2 = hAngle[hc], A3 = hAngle[ta], A4 = hAngle[tb], A5 = hAngle[tc],
                Vi = vi, Vj = vj, Vk = vk, Vl = vl,
                HeI = vHe[vi], HeJ = vHe[vj], HeK = vHe[vk], HeL = vHe[vl],
                OldChanged = changed,
                HadIntCoords = hN != null
            };
            if (hN != null) {
                u.N0 = hN[ha]; u.N1 = hN[hb]; u.N2 = hN[hc]; u.N3 = hN[ta]; u.N4 = hN[tb]; u.N5 = hN[tc];
                u.R0 = hR[ha]; u.R1 = hR[hb]; u.R2 = hR[hc]; u.R3 = hR[ta]; u.R4 = hR[tb]; u.R5 = hR[tc];
            }
            flipUndoLog.Add(u);
        }

        /// <summary> Restores all flips recorded after <paramref name="mark"/> in exact LIFO reverse order (bit-identical). </summary>
        internal void UndoFlips(int mark)
        {
            if (flipUndoLog == null || mark < 0 || mark > flipUndoLog.Count)
                throw new InvalidOperationException("invalid flip undo mark");
            if (flipUndoLog.Count == mark) return;
            for (int i = flipUndoLog.Count - 1; i >= mark; --i) {
                FlipUndo u = flipUndoLog[i];
                int ha = u.Ha, ta = u.Ta;
                int hb = Next(ha), hc = Prev(ha), tb = Next(ta), tc = Prev(ta);
                hV[ha] = u.V0; hTwin[ha] = u.T0; hLen[ha] = u.L0; hAngle[ha] = u.A0;
                hV[hb] = u.V1; hTwin[hb] = u.T1; hLen[hb] = u.L1; hAngle[hb] = u.A1;
                hV[hc] = u.V2; hTwin[hc] = u.T2; hLen[hc] = u.L2; hAngle[hc] = u.A2;
                hV[ta] = u.V3; hTwin[ta] = u.T3; hLen[ta] = u.L3; hAngle[ta] = u.A3;
                hV[tb] = u.V4; hTwin[tb] = u.T4; hLen[tb] = u.L4; hAngle[tb] = u.A4;
                hV[tc] = u.V5; hTwin[tc] = u.T5; hLen[tc] = u.L5; hAngle[tc] = u.A5;
                if (u.T1 >= 0) hTwin[u.T1] = hb;
                if (u.T2 >= 0) hTwin[u.T2] = hc;
                if (u.T4 >= 0) hTwin[u.T4] = tb;
                if (u.T5 >= 0) hTwin[u.T5] = tc;
                vHe[u.Vi] = u.HeI; vHe[u.Vj] = u.HeJ; vHe[u.Vk] = u.HeK; vHe[u.Vl] = u.HeL;
                if (u.HadIntCoords) {
                    if (hN == null) {
                        InvalidateFlipUndoLog();
                        throw new InvalidOperationException("integer coordinates were dropped while flip-undo entries remained");
                    }
                    hN[ha] = u.N0; hR[ha] = u.R0;
                    hN[hb] = u.N1; hR[hb] = u.R1;
                    hN[hc] = u.N2; hR[hc] = u.R2;
                    hN[ta] = u.N3; hR[ta] = u.R3;
                    hN[tb] = u.N4; hR[tb] = u.R4;
                    hN[tc] = u.N5; hR[tc] = u.R5;
                }
                changed = u.OldChanged;
            }
            flipUndoLog.RemoveRange(mark, flipUndoLog.Count - mark);
            MutationEpoch++;
        }

        /// <summary>
        /// Where the record of halfedge x is after FlipEdge(h) (with twin ta = Twin(h) before the flip): the
        /// flip moves the four outer halfedges of the diamond to other slots (see FlipEdge); h and ta
        /// themselves then hold the new edge, other halfedges are not moved.
        /// </summary>
        internal static int FlipRelocated(int x, int h, int ta)
        {
            if (x == Next(h)) return Prev(h);
            if (x == Prev(ta)) return Next(h);
            if (x == Prev(h)) return Next(ta);
            if (x == Next(ta)) return Prev(ta);
            return x;
        }


        /// <summary>
        /// Cotan Laplacian of the triangulation (positive semidefinite: L_ii = sum of the weights, L_ij =
        /// minus the weight; summed over parallel edges), in vertex indices.
        /// </summary>
        public SymmetricSparseMatrix CotanLaplacian()
        {
            var L = new SymmetricSparseMatrix(N);
            double[] diag = new double[N];
            for (int h = 0; h < 3 * F; ++h) {
                int i = hV[h], j = Head(h);
                if (i == j) continue;
                double c = 0.5 * OppositeCotan(h);
                L[i, j] = L[i, j] - c;
                diag[i] += c; diag[j] += c;
            }
            for (int i = 0; i < N; ++i) L[i, i] = diag[i];
            return L;
        }

        /// <summary> lumped (barycentric) vertex areas, in vertex indices and the units of the mesh (squared; +infinity beyond about 2^512, see TriangleArea) </summary>
        public double[] VertexAreas()
        {
            double[] a = VertexAreasU();
            if (scaleExp != 0) for (int i = 0; i < a.Length; ++i) a[i] = ExactPoint3.ScaleB(a[i], 2 * scaleExp);
            return a;
        }

        /// <summary> VertexAreas in unit scale </summary>
        internal double[] VertexAreasU()
        {
            double[] a = new double[N];
            for (int t = 0; t < F; ++t) {
                double A = TriangleAreaU(t) / 3;
                for (int k = 0; k < 3; ++k) a[hV[3 * t + k]] += A;
            }
            return a;
        }


        /// <summary>
        /// The path of the intrinsic edge of halfedge h over the input mesh, from its tail to its head
        /// vertex: the points where it crosses input edges, found by walking straight from the tail in
        /// the direction of its signpost for its length (exact up to rounding; with mollification the
        /// path is computed in the mollified geometry and mapped to the input triangles barycentrically).
        /// Where the edge runs exactly through an input vertex, or ends at its head through the edges around
        /// it, the crossings there are all returned: consecutive points can coincide up to rounding (about
        /// 1e-10 of the edge length), and the last point is the end of the walk, not the exact head position.
        /// </summary>
        public List<Vector3d> TraceEdge(int h)
        {
            var path = new List<Vector3d>();
            path.Add(VertexPosition(hV[h]));
            int t; Vector2d p, d;
            start_walk(hV[h], hAngle[h], out t, out p, out d);
            var steps = new List<WalkCrossing>();
            // an edge after many flips crosses the input many times: the usual limit of a walk cut the path short (#3930)
            walk_input(ref t, ref p, ref d, hLen[h], steps, 1000000 + 6 * F0);
            foreach (var c in steps) path.Add(to_world(c.Halfedge / 3, c.Point));
            path.Add(to_world(t, p));
            return path;
        }

        /// <summary> a crossing of a walk with an input edge: the input halfedge it leaves through, parameter along it </summary>
        internal struct WalkCrossing
        {
            public int Halfedge;
            public double U;
            public Vector2d Point;      // in the layout of the triangle of Halfedge
        }

        // Start of a straight walk from vertex index i in the direction of signpost angle phi: the input
        // triangle, the position in its layout and the unit direction there.
        internal void start_walk(int i, double phi, out int t, out Vector2d p, out Vector2d d)
        {
            if (i >= N0) {
                t = vInTri[i];
                p = vInPos[i];
                double a = vInRef[i] + phi / vScale[i];
                d = new Vector2d(CoreMath.Cos(a), CoreMath.Sin(a));
                return;
            }
            // the input corner at i that contains the direction
            int h0 = inVHe[i], best = -1;
            double bestOff = 0;
            int hh = h0, guard = 0;
            do {
                double off = vBoundary[i] ? phi - inAngle[hh] : wrap(phi - inAngle[hh]);
                if (off >= -1e-12 && (best < 0 || off < bestOff)) { best = hh; bestOff = off; }
                hh = inTwin[Prev(hh)];
            } while (hh >= 0 && hh != h0 && ++guard < 3 * F0);
            if (best < 0) { best = h0; bestOff = 0; }
            t = best / 3;
            int c = best % 3;
            p = inLayout[best];
            Vector2d e = inLayout[3 * t + (c + 1) % 3] - p;
            double a0 = CoreMath.Atan2(e.y, e.x) + Math.Max(0, bestOff) / vScale[i];
            d = new Vector2d(CoreMath.Cos(a0), CoreMath.Sin(a0));
        }

        internal enum WalkEnd { Reached, Boundary, OutOfSteps }

        // Walks straight from p (in the layout of input triangle t) in the unit direction d for the given
        // length over the input triangles (see walk). Returns false if it ran into the boundary or did not
        // arrive.
        internal bool walk_input(ref int t, ref Vector2d p, ref Vector2d d, double length, List<WalkCrossing> crossings, int maxSteps = 0)
        {
            int hit;
            return walk(ref t, ref p, ref d, length, input_layout, inTwin, maxSteps > 0 ? maxSteps : 6 * F0 + 20, true, crossings, out hit) == WalkEnd.Reached;
        }

        void input_layout(int t, Vector2d[] q)
        {
            q[0] = inLayout[3 * t]; q[1] = inLayout[3 * t + 1]; q[2] = inLayout[3 * t + 2];
        }

        // Walks straight from p (in the layout of triangle t, corners of halfedges 3t, 3t+1, 3t+2 given by
        // layoutOf) in the unit direction d for the given length, unfolding across edges (twin); on return
        // t, p, d describe the end point and the arriving direction, and the crossed edges are added to
        // crossings (if not null). Points on an edge of the triangle (eg a start vertex) leave through it
        // only if the direction points out of it, and never through the edge just entered. At the
        // boundary the walk stops (hit: the boundary halfedge), or with slide, if it is running along a
        // boundary edge, slides along it. Shared by the walks over the input and over the intrinsic triangles.
        WalkEnd walk(ref int t, ref Vector2d p, ref Vector2d d, double length, Action<int, Vector2d[]> layoutOf,
            int[] twin, int maxSteps, bool slide, List<WalkCrossing> crossings, out int hit)
        {
            hit = -1;
            double remaining = length;
            int entered = -1;
            Vector2d[] q = new Vector2d[3], q2 = new Vector2d[3];
            for (int step = 0; step < maxSteps; ++step) {
                // arrived up to rounding (eg exactly at a vertex, where it would otherwise keep crossing the
                // edges around the vertex at distance 0)
                if (remaining <= 1e-12 * length) return WalkEnd.Reached;
                layoutOf(t, q);
                double scale = 0;
                for (int k = 0; k < 3; ++k) scale = Math.Max(scale, q[k].Distance(q[(k + 1) % 3]));
                double tol = 1e-12 * scale;
                double bestS = double.MaxValue; int exit = -1;
                for (int k = 0; k < 3; ++k) {
                    if (3 * t + k == entered) continue;      // a straight line crosses an edge once
                    Vector2d a = q[k], e = q[(k + 1) % 3] - a;
                    double el = e.Length;
                    if (!(el > 0)) continue;
                    double rate = (e.x * d.y - e.y * d.x) / el;           // < 0: towards the edge
                    if (rate >= -1e-12) continue;                         // away from it or parallel (rounding)
                    Vector2d ap = p - a;
                    double dist = (e.x * ap.y - e.y * ap.x) / el;        // > 0 inside
                    double s = (dist <= tol) ? 0 : dist / -rate;
                    if (s < bestS) { bestS = s; exit = k; }
                }
                if (exit < 0 || remaining <= bestS) {
                    p = p + remaining * d;
                    return WalkEnd.Reached;
                }
                int eh = 3 * t + exit;
                Vector2d A = q[exit], B = q[(exit + 1) % 3];
                Vector2d x = p + bestS * d;
                double u = MathUtil.Clamp((x - A).Dot(B - A) / (B - A).LengthSquared, 0, 1);
                x = A + u * (B - A);
                int tw = twin[eh];
                if (tw < 0) {
                    hit = eh;
                    p = x;
                    if (slide == false) return WalkEnd.Boundary;
                    remaining -= bestS;
                    if (bestS > 1e-9 * length) return remaining <= 1e-9 * length ? WalkEnd.Reached : WalkEnd.Boundary;
                    // on the boundary edge: slide along it
                    Vector2d ue = unit(B - A);
                    double along = d.Dot(ue);
                    if (Math.Abs(along) < 1e-9) return WalkEnd.Boundary;
                    d = along > 0 ? ue : -ue;
                    entered = eh;                   // do not leave through the edge it slides along
                    continue;
                }
                if (crossings != null) crossings.Add(new WalkCrossing() { Halfedge = eh, U = u, Point = x });
                remaining -= bestS;
                // unfold into the neighbour: the edge runs B -> A there
                int t2 = tw / 3;
                layoutOf(t2, q2);
                Vector2d A2 = q2[(tw % 3 + 1) % 3], B2 = q2[tw % 3];
                Vector2d u1 = unit(B - A), n1 = new Vector2d(-u1.y, u1.x);
                Vector2d u2 = unit(B2 - A2), n2 = new Vector2d(-u2.y, u2.x);
                d = unit(d.Dot(u1) * u2 + d.Dot(n1) * n2);
                p = A2 + u * (B2 - A2);
                t = t2; entered = tw;
            }
            return WalkEnd.OutOfSteps;
        }

        // (for tests of the consistency checks only) moves inserted vertex v to parameter u on input halfedge ih
        // without changing the triangulation, which is then no longer consistent with its input locations
        internal void place_inserted_vertex(int v, int ih, double u)
        {
            vInTri[v] = ih / 3;
            vInPos[v] = inLayout[ih] + u * (inLayout[Next(ih)] - inLayout[ih]);
        }

        /// <summary> position on the input surface of vertex index i (inserted vertices from their input location) </summary>
        public Vector3d VertexPosition(int i)
        {
            if (i < N0) return Mesh.GetVertex(toVertex[i]);
            return to_world(vInTri[i], vInPos[i]);
        }

        /// <summary>
        /// location of vertex index i on the input mesh: mesh triangle id and barycentric coordinates
        /// (for mesh vertices: a triangle of the vertex, with coordinate 1 at it)
        /// </summary>
        public void GetInputLocation(int i, out int tid, out Vector3d bary)
        {
            int t; Vector2d p;
            if (i < N0) { t = inVHe[i] / 3; p = inLayout[inVHe[i]]; } else { t = vInTri[i]; p = vInPos[i]; }
            tid = inTid[t];
            bary = barycentric(t, p);
        }

        Vector3d barycentric(int t, Vector2d p)
        {
            Vector2d q0 = inLayout[3 * t], q1 = inLayout[3 * t + 1], q2 = inLayout[3 * t + 2];
            double det = (q1.x - q0.x) * (q2.y - q0.y) - (q2.x - q0.x) * (q1.y - q0.y);
            double b1 = ((p.x - q0.x) * (q2.y - q0.y) - (q2.x - q0.x) * (p.y - q0.y)) / det;
            double b2 = ((q1.x - q0.x) * (p.y - q0.y) - (p.x - q0.x) * (q1.y - q0.y)) / det;
            return new Vector3d(1 - b1 - b2, b1, b2);
        }

        Vector3d to_world(int t, Vector2d p)
        {
            Vector3d b = barycentric(t, p);
            Index3i tri = Mesh.GetTriangle(inTid[t]);
            return b.x * Mesh.GetVertex(tri.a) + b.y * Mesh.GetVertex(tri.b) + b.z * Mesh.GetVertex(tri.c);
        }


        /// <summary>
        /// Tangent basis of a mesh vertex in which the signpost angles are measured: e1 is the direction of
        /// the vertex' first input edge projected into the tangent plane (normal: angle-weighted), e2 = n x e1.
        /// If that edge has no direction there (length 0: a coincident neighbour), e1 is the direction ToWorld
        /// gives it: interpolated between the neighbouring edges that have one (see wedge_angles).
        /// </summary>
        public void GetTangentBasis(int vid, out Vector3d e1, out Vector3d e2, out Vector3d n)
        {
            tangent_frame(vid, false, out e1, out e2, out n, out _, out _);
        }

        // the basis of GetTangentBasis, and with wedges the corners of tangent_wedges
        void tangent_frame(int vid, bool wedges, out Vector3d e1, out Vector3d e2, out Vector3d n,
            out List<double> sign, out List<double> world)
        {
            int i = VertexIndex(vid);
            if (i < 0)
                throw new ArgumentException("IntrinsicTriangulation: " + vid + " is not a mesh vertex with triangles");
            Vector3d p = Mesh.GetVertex(vid);
            n = Vector3d.Zero;
            int h0 = inVHe[i], hh = h0, guard = 0;
            do {
                Index3i tri = Mesh.GetTriangle(inTid[hh / 3]);
                Vector3d a = Mesh.GetVertex(tri.a), b = Mesh.GetVertex(tri.b), c = Mesh.GetVertex(tri.c);
                Vector3d fn = DownDiff(a, b).Cross(DownDiff(a, c));
                double l = fn.Length;
                if (l > 0) n += CornerAngle_input(hh) * (fn / l);
                hh = inTwin[Prev(hh)];
            } while (hh >= 0 && hh != h0 && ++guard < 3 * F0);
            if (n.Length < 1e-300) n = Vector3d.AxisZ;
            n /= n.Length;
            sign = world = null;
            Vector3d q = Mesh.GetVertex(toVertex[hV_input_head(h0)]);
            Vector3d qp = DownDiff(p, q);
            e1 = qp - qp.Dot(n) * n;
            if (!(e1.Length < 1e-300)) {
                e1 /= e1.Length;
                e2 = n.Cross(e1);
                if (wedges) wedge_angles(i, p, n, e1, e2, out sign, out world);
                return;
            }
            // the first edge has no direction in the tangent plane: the angles in a provisional basis from the first
            // edge that has one, then turned so that the first edge's interpolated direction is e1 (its angle 0)
            List<Vector3d> dirs;
            fan_edges(i, p, out sign, out dirs);
            int j = 0;
            while (j < dirs.Count && projected(dirs[j], n).Length < 1e-300) j++;
            if (j == dirs.Count) j = -1;
            if (j < 0) {
                // no edge with a direction (all neighbours coincide): an arbitrary axis, signpost angles as they are
                e1 = Math.Abs(n.x) < 0.9 ? Vector3d.AxisX.Cross(n) : Vector3d.AxisY.Cross(n);
                e1 /= e1.Length;
                e2 = n.Cross(e1);
                sign.Add(next_turn(sign[sign.Count - 1]));
                world = new List<double>(sign);
                return;
            }
            Vector3d b1 = projected(dirs[j], n);
            b1 /= b1.Length;
            Vector3d b2 = n.Cross(b1);
            wedge_angles(i, p, n, b1, b2, out sign, out world);
            double theta = world[0];
            for (int k = 0; k < world.Count; ++k) world[k] -= theta;
            world[0] = 0;
            e1 = CoreMath.Cos(theta) * b1 + CoreMath.Sin(theta) * b2;
            e1 /= e1.Length;
            e2 = n.Cross(e1);
        }

        static Vector3d projected(Vector3d d, Vector3d n) => d - d.Dot(n) * n;

        /// <summary> acos(c) for c clamped to [-1, 1] through the correctly rounded atan2 (sqrt and the products are exact IEEE operations) </summary>
        static double AcosDeterministic(double c)
        {
            c = Math.Max(-1.0, Math.Min(1.0, c));
            return CoreMath.Atan2(Math.Sqrt((1.0 - c) * (1.0 + c)), c);
        }

        internal double CornerAngle_input(int h)
        {
            int t = h / 3, c = h % 3;
            Vector2d a = inLayout[h], b = inLayout[3 * t + (c + 1) % 3], d = inLayout[3 * t + (c + 2) % 3];
            Vector2d u = b - a, w = d - a;
            double lu = Math.Sqrt(u.x * u.x + u.y * u.y), lw = Math.Sqrt(w.x * w.x + w.y * w.y);
            if (!(lu > 0 && lw > 0)) return AcosDeterministic(0);
            // the angle between the edges, with a portable acos: the dot product of the unit vectors. (Before, the dot of the
            // unnormalized edge vectors, clamped to [-1, 1]: the angle only for edges of length 1, so the tangent normal, which weights
            // the corners by these angles, and with it GetTangentBasis, ToWorld, FromWorld and the callers of ToWorld depended on
            // the scale of the mesh.)
            return AcosDeterministic((u.x * w.x + u.y * w.y) / (lu * lw));
        }

        int hV_input_head(int h)
        {
            Index3i tri = Mesh.GetTriangle(inTid[h / 3]);
            return toIndex[tri[(h % 3 + 1) % 3]];
        }

        // The input edges around vertex index i (at p) counter-clockwise from the first one: their signpost angles
        // and 3D vectors; at a boundary vertex the last one is the other boundary edge (signpost LastSignpost).
        void fan_edges(int i, Vector3d p, out List<double> sign, out List<Vector3d> dirs)
        {
            sign = new List<double>();
            dirs = new List<Vector3d>();
            int h0 = inVHe[i], hh = h0, guard = 0;
            while (true) {
                sign.Add(inAngle[hh]);
                dirs.Add(DownDiff(p, Mesh.GetVertex(toVertex[hV_input_head(hh)])));
                // the head of the last input corner, at a boundary vertex
                int nh = inTwin[Prev(hh)];
                if (nh < 0) {
                    sign.Add(LastSignpost(i));
                    dirs.Add(DownDiff(p, Mesh.GetVertex(toVertex[hV_input_head(Next(hh))])));
                    break;
                }
                if (nh == h0 || ++guard > 3 * F0) break;
                hh = nh;
            }
        }

        // Corners around a vertex as pairs of (signpost angle, angle in the projected tangent plane), from
        // the first input edge counter-clockwise, closed by the first edge again at 2 pi (the gap outside
        // a boundary vertex is a corner too). Both angle sequences increase.
        void tangent_wedges(int vid, out List<double> sign, out List<double> world, out Vector3d e1, out Vector3d e2)
        {
            tangent_frame(vid, true, out e1, out e2, out _, out sign, out world);
        }

        // The angles of tangent_wedges in the basis e1, e2 (normal n), the first edge that has a direction at 0.
        // An edge without a direction in the tangent plane (length 0: a coincident neighbour, finding G2) has a
        // signpost angle (it has a length in the mollified intrinsic geometry) but no world angle: it gets the
        // world angle interpolated linearly in the signpost angle between the neighbouring edges that have one,
        // cyclically over the closing corner, so its two corners map as one, as if the edge were not there (the
        // map is linear within each corner). Edges with a direction keep their angles, so a vertex without such
        // an edge gives the same angles as before, bit for bit.
        void wedge_angles(int i, Vector3d p, Vector3d n, Vector3d e1, Vector3d e2, out List<double> sign, out List<double> world)
        {
            List<Vector3d> dirs;
            fan_edges(i, p, out sign, out dirs);
            int K = sign.Count;
            world = new List<double>(K + 1);
            double prevW = 0, raw0 = 0;
            int first = -1, last = -1;
            for (int k = 0; k < K; ++k) {
                Vector3d d = dirs[k];
                if (projected(d, n).Length < 1e-300) { world.Add(double.NaN); continue; }
                double w = CoreMath.Atan2(d.Dot(e2), d.Dot(e1));
                if (first < 0) { raw0 = w; w = 0; first = k; }
                else {
                    // the first edge is at 0 by definition, its own Atan2 (raw0) only about 0: an edge in the same
                    // direction (a neighbour that coincides with the first one) may come out just below 0 and must
                    // not be taken a full turn later; it gets 0, a corner of no width (as for the identity)
                    double lo = (last == first) ? Math.Min(raw0, 0) : prevW;
                    while (w < lo) w += 2 * Math.PI;
                    w = Math.Max(w, prevW);
                }
                world.Add(w);
                prevW = w;
                last = k;
            }
            // close the circle back at the first edge, keeping both sequences increasing: a boundary vertex with
            // an angle sum above 2 pi has signposts beyond 2 pi, and the projection of a folded fan (saddles)
            // winds more than once. Directions are only defined modulo 2 pi, so map_angle uses the first corner
            // that contains an angle.
            double turnS = next_turn(sign[K - 1]), turnW = next_turn(world[last]);
            sign.Add(turnS);
            world.Add(first == 0 ? turnW : double.NaN);
            // the edges without a direction: between two that have one, or in the run from the last one over the
            // closing corner to the first one (a turn later; first > 0 only for a provisional basis, see
            // tangent_frame)
            bool[] has = new bool[K + 1];
            for (int k = 0; k <= K; ++k) has[k] = !double.IsNaN(world[k]);
            for (int k = 0; k <= K; ++k) {
                if (has[k]) continue;
                double s = sign[k], sa, wa, sb, wb, shift = 0;
                if (k < first) { s += turnS; shift = turnW; }
                if (k < first || k > last) { sa = sign[last]; wa = world[last]; sb = sign[first] + turnS; wb = world[first] + turnW; }
                else {
                    int a = k - 1, b = k + 1;
                    while (!has[a]) a--;
                    while (!has[b]) b++;
                    sa = sign[a]; wa = world[a]; sb = sign[b]; wb = world[b];
                }
                double span = sb - sa;
                world[k] = wa + (span > 0 ? (s - sa) / span : 0) * (wb - wa) - shift;
            }
        }

        // smallest multiple of 2 pi, at least 2 pi, that is above a (or equal to it)
        static double next_turn(double a)
        {
            const double twoPi = 2 * Math.PI;
            return Math.Max(1, Math.Ceiling(a / twoPi - 1e-12)) * twoPi;
        }

        static double map_angle(double a, List<double> from, List<double> to)
        {
            a = wrap(a);
            for (int k = 0; k + 1 < from.Count; ++k)
                if (a <= from[k + 1] || k + 2 == from.Count) {
                    double span = from[k + 1] - from[k];
                    double f = (span > 0) ? (a - from[k]) / span : 0;
                    return to[k] + f * (to[k + 1] - to[k]);
                }
            return a;
        }

        /// <summary>
        /// tangent vector (in the vertex' signpost coordinates) to a 3D vector in the tangent plane: the
        /// angle is mapped linearly within each corner between the signpost and the projected directions
        /// of its edges, so mesh edge directions map exactly (also at boundary and curved vertices)
        /// </summary>
        public Vector3d ToWorld(int vid, Vector2d v)
        {
            List<double> sign, world;
            Vector3d e1, e2;
            tangent_wedges(vid, out sign, out world, out e1, out e2);
            double len = v.Length;
            if (len == 0) return Vector3d.Zero;
            double a = map_angle(CoreMath.Atan2(v.y, v.x), sign, world);
            return len * (CoreMath.Cos(a) * e1 + CoreMath.Sin(a) * e2);
        }

        /// <summary> 3D vector projected into the tangent plane of a vertex, in its signpost coordinates (inverse of ToWorld) </summary>
        public Vector2d FromWorld(int vid, Vector3d w)
        {
            List<double> sign, world;
            Vector3d e1, e2;
            tangent_wedges(vid, out sign, out world, out e1, out e2);
            Vector2d t = new Vector2d(w.Dot(e1), w.Dot(e2));
            double len = t.Length;
            if (len == 0) return Vector2d.Zero;
            double a = map_angle(CoreMath.Atan2(t.y, t.x), world, sign);
            return new Vector2d(len * CoreMath.Cos(a), len * CoreMath.Sin(a));
        }


        static Vector2d unit(Vector2d v)
        {
            double l = Math.Sqrt(v.x * v.x + v.y * v.y);
            return l > 0 ? v / l : v;
        }

        internal static double wrap(double a)
        {
            const double twoPi = 2 * Math.PI;
            a = a % twoPi;
            if (a < 0) a += twoPi;
            if (a >= twoPi) a -= twoPi;
            return a;
        }

        // Kahan's formula for the area from the sides
        internal static double area_from_lengths(double a, double b, double c)
        {
            // sort a >= b >= c
            if (a < b) { double t = a; a = b; b = t; }
            if (b < c) { double t = b; b = c; c = t; }
            if (a < b) { double t = a; a = b; b = t; }
            double p = (a + (b + c)) * (c - (a - b)) * (c + (a - b)) * (a + (b - c));
            return p > 0 ? 0.25 * Math.Sqrt(p) : 0;
        }

        // angle opposite side a
        internal static double angle_from_lengths(double a, double b, double c)
        {
            double A4 = 4 * area_from_lengths(a, b, c);
            double x = b * b + c * c - a * a;           // 2 b c cos
            return CoreMath.Atan2(A4, x);                   // tan = 4A / (b^2 + c^2 - a^2)
        }

        internal static double cotan_from_lengths(double a, double b, double c)
        {
            double A4 = 4 * area_from_lengths(a, b, c);
            double x = b * b + c * c - a * a;
            if (A4 <= 0) return x >= 0 ? 1e30 : -1e30;
            return x / A4;
        }
    }
}
