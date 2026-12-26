// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary>
    /// The Vector Heat Method (Sharp, Soliman and Crane, "The Vector Heat Method", ACM TOG 2019): parallel
    /// transport of tangent vectors along shortest geodesics, extension of scalar values to the nearest
    /// source, and the logarithmic map (geodesic polar coordinates around a vertex), each by a few
    /// prefactored sparse linear solves of short-time heat flow.
    ///
    /// Computed on the intrinsic Delaunay triangulation of the mesh (IntrinsicTriangulation; can be turned
    /// off with IntrinsicDelaunay = false): its cotan weights are non-negative, so the scalar heat is an
    /// M-matrix solve that is accurate however small the heat gets, and poor input triangles (slivers,
    /// obtuse angles) do not spoil the result.
    ///
    /// Tangent vectors are Vector2d in the tangent space of each vertex, in the signpost coordinates of
    /// IntrinsicTriangulation (angle 0 along the vertex' first mesh edge, angles scaled to sum to 2 pi at
    /// interior vertices);
    /// Triangulation.ToWorld / FromWorld convert to and from 3D vectors. Results are arrays indexed by
    /// mesh vertex id, NaN for vertices without a source in their connected component (and for vertices
    /// without triangles, and for a transported vector where the vectors of several sources cancel exactly).
    ///
    /// The log map is a robust replacement for MeshLocalParam's discrete exponential map, which
    /// accumulates error along Dijkstra paths. Its length is the heat method distance r on the intrinsic
    /// triangulation (for neighbours of the source the length of their edge). Its direction: by the Gauss lemma the gradient of r^2 / 2 at a vertex is the log map
    /// vector parallel transported along the geodesic, so measured against the transported reference
    /// vector of the source (vector heat) it gives the angle at the source. (Diffusing outward vectors
    /// from the one-ring of the source instead is biased by the shape of the one-ring, by some 20 degrees
    /// on a mesh whose vertices have six neighbours, independently of the resolution.) r^2 is smooth at
    /// the source, so the direction is well defined up to the cut locus. On meshes with long, thin triangles (raw CAD models) the
    /// directions are often tens of degrees off: remesh evenly first, IntrinsicRefine halves the error. Like the heat method distance,
    /// it is less accurate within a few edge lengths of boundary corners, and from a source on the boundary: there the heat
    /// may not leave through the boundary (Neumann heat only, MeshGeodesicDistance takes the mean of both kinds), and directions
    /// near that boundary are up to about 25 degrees off, at every resolution. At a boundary source whose angle sum
    /// exceeds 2 pi (a ruffled boundary) log map angles beyond 2 pi are exact as signposts, but a tangent
    /// vector only determines its angle modulo 2 pi, so ToWorld maps them into the first corners.
    ///
    /// Heat decays by about a factor 2.6 per edge length; beyond ~600 edge lengths from a source it
    /// would underflow, and then the diffusion time is increased automatically (DiffusionTime).
    /// </summary>
    // Range (#1377): the lengths are processed in a unit scale (times 2^-k, k from the longest edge), so a mesh scaled by any power of two
    // gives the same result bit for bit. This class has no failure status: for edge lengths more than 2^200 apart (the shortest non-zero
    // edge below 2^-200 of the longest, IntrinsicTriangulation.HasLengthDisparity) the fourth powers of the lengths underflow and the
    // result is not reliable; it is not refused (documented limit): check Triangulation.HasLengthDisparity.
    public class VectorHeatMethod
    {
        public DMesh3 Mesh { get; private set; }

        /// <summary> diffusion time = TimeFactor * (mean edge length)^2 </summary>
        public double TimeFactor = 1.0;

        /// <summary> work on the intrinsic Delaunay triangulation (true) or on the mesh triangles </summary>
        public bool IntrinsicDelaunay = true;

        /// <summary>
        /// also refine the intrinsic Delaunay triangulation (IntrinsicTriangulation.DelaunayRefine with
        /// RefineMinAngle, RefineMaxInsertions): no negative cotan weights at boundary edges opposite obtuse
        /// angles (otherwise clamped to 0 in the heat operators), and a minimum angle. Results are still
        /// reported at the mesh vertices.
        /// </summary>
        public bool IntrinsicRefine = false;
        /// <summary> minimum angle (degrees, at most 30) of the refinement; 0 only splits boundary edges opposite obtuse angles </summary>
        public double RefineMinAngle = 25;
        /// <summary> insertion limit of the refinement (0: 10 * vertices + 1000) </summary>
        public int RefineMaxInsertions = 0;
        /// <summary> result of the refinement; null if not refined </summary>
        public IntrinsicRefinementResult Refinement { get { check_structure(); return refinement; } }
        IntrinsicRefinementResult refinement;

        /// <summary> the triangulation the operators are built on (built on first use) </summary>
        public IntrinsicTriangulation Triangulation { get { check_structure(); return triangulation; } }
        IntrinsicTriangulation triangulation;

        /// <summary> diffusion time of the last computation </summary>
        /// <summary> the diffusion time of the last solve, in the units of the mesh (squared): +infinity beyond about 2^512 (the solves use the unit scale and are not affected) </summary>
        public double DiffusionTime { get; private set; }
        double diffusionTimeU;              // DiffusionTime in the unit scale of the triangulation (the squared edge length unit)


        public VectorHeatMethod(DMesh3 mesh)
        {
            Mesh = mesh;
        }


        int N;
        double[] mass;
        int[] component;
        int componentCount;
        int[] pinned;               // per component: vertex fixed to 0 in the Poisson problem
        SparseCholesky poisson;
        double[] heatWeight;        // per halfedge (first of its edge): cotan weight, at least 0
        int timestamp = -1;
        bool builtIntrinsic, builtRefine;
        double builtRefineAngle;
        int builtRefineMax;

        // heat operators of one diffusion time; the Dirichlet one is built when needed
        class HeatOperators
        {
            public SparseCholesky Scalar, Vector, Dirichlet;
        }
        // per growth factor of the diffusion time against underflow (1 = TimeFactor * h^2), for builtTimeFactor
        Dictionary<double, HeatOperators> heatCache = new Dictionary<double, HeatOperators>();
        double builtTimeFactor = double.NaN;
        double timeScale = 1;
        HeatOperators ops;          // operators of the current query

        void precompute()
        {
            // a failure (eg a factorization) leaves nothing that claims to be up to date
            triangulation = null;
            ops = null;
            heatCache.Clear();
            builtTimeFactor = double.NaN;
            try {
                build_structure();
            } catch {
                triangulation = null;
                throw;
            }
            timestamp = Mesh.ShapeTimestamp;
            builtIntrinsic = IntrinsicDelaunay;
            builtRefine = IntrinsicRefine; builtRefineAngle = RefineMinAngle; builtRefineMax = RefineMaxInsertions;
        }

        void build_structure()
        {
            refinement = null;
            triangulation = IntrinsicDelaunay
                ? IntrinsicTriangulation.BuildDelaunay(Mesh, IntrinsicRefine, out refinement, RefineMinAngle, RefineMaxInsertions)
                : new IntrinsicTriangulation(Mesh);
            IntrinsicTriangulation T = triangulation;
            N = T.VertexCount;
            mass = T.VertexAreasU();            // unit scale: the lengths of the triangulation are stored times 2^-k (#1377)

            // connected components
            int[] parent = new int[N];
            for (int i = 0; i < N; ++i) parent[i] = i;
            Func<int, int> find = (i) => { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
            for (int h = 0; h < T.HalfedgeCount; ++h)
                parent[find(T.Tail(h))] = find(T.Head(h));
            component = new int[N];
            var ids = new Dictionary<int, int>();
            var pin = new List<int>();
            for (int i = 0; i < N; ++i) {
                int r = find(i), c;
                if (ids.TryGetValue(r, out c) == false) { c = ids.Count; ids[r] = c; pin.Add(i); }
                component[i] = c;
            }
            componentCount = ids.Count;
            pinned = pin.ToArray();
            isBoundary = new bool[N];
            hasBoundary = false;
            for (int i = 0; i < N; ++i)
                if (T.IsBoundaryVertex(i)) { isBoundary[i] = true; hasBoundary = true; }
            heatWeight = new double[T.HalfedgeCount];
            for (int h = 0; h < T.HalfedgeCount; ++h)
                if (T.Twin(h) < 0 || T.Twin(h) > h) heatWeight[h] = heat_weight(h);

            // Poisson problem: cotan Laplacian with one vertex per component fixed
            bool[] isPinned = new bool[N];
            foreach (int p in pinned) isPinned[p] = true;
            var entries = new List<KeyValuePair<Index2i, double>>();
            add_laplacian(entries, h => T.CotanWeight(h), isPinned);
            foreach (int p in pinned) entries.Add(entry(p, p, 1));
            poisson = factor(N, entries, "Poisson problem");
        }

        static KeyValuePair<Index2i, double> entry(int i, int j, double v)
        {
            return new KeyValuePair<Index2i, double>(new Index2i(i, j), v);
        }

        // cotan Laplacian entries with the given edge weights (once per edge, summed over parallel edges);
        // rows and columns of fixed vertices (null: none) are left out
        void add_laplacian(List<KeyValuePair<Index2i, double>> entries, Func<int, double> weight, bool[] fixedV)
        {
            IntrinsicTriangulation T = triangulation;
            for (int h = 0; h < T.HalfedgeCount; ++h) {
                if (T.Twin(h) >= 0 && T.Twin(h) < h) continue;
                int i = T.Tail(h), j = T.Head(h);
                if (i == j) continue;
                double c = weight(h);
                bool fi = fixedV != null && fixedV[i], fj = fixedV != null && fixedV[j];
                if (fi == false) entries.Add(entry(i, i, c));
                if (fj == false) entries.Add(entry(j, j, c));
                if (fi == false && fj == false) entries.Add(entry(i, j, -c));
            }
        }

        static SparseCholesky factor(int n, List<KeyValuePair<Index2i, double>> entries, string what)
        {
            var chol = new SparseCholesky(n, entries);
            if (chol.IsValid == false)
                throw new InvalidOperationException("VectorHeatMethod: factorization of the " + what + " failed: " + chol.Error);
            return chol;
        }

        double diffusion_time(double scale)
        {
            double h0 = triangulation.MeanEdgeLengthU;
            return TimeFactor * scale * h0 * h0;
        }

        // makes the heat operators of diffusion time TimeFactor * scale * h^2 current (cached per scale)
        void select_heat(double scale)
        {
            ops = null;
            timeScale = scale;
            diffusionTimeU = diffusion_time(scale);
            DiffusionTime = triangulation.UpArea(diffusionTimeU);
            HeatOperators o;
            if (heatCache.TryGetValue(scale, out o) == false) {
                o = factor_heat(diffusionTimeU);
                heatCache[scale] = o;
            }
            ops = o;
        }

        HeatOperators factor_heat(double t)
        {
            IntrinsicTriangulation T = triangulation;
            var s = new List<KeyValuePair<Index2i, double>>();
            var v = new List<KeyValuePair<Index2i, double>>();
            for (int i = 0; i < N; ++i) {
                s.Add(entry(i, i, mass[i]));
                v.Add(entry(2 * i, 2 * i, mass[i]));
                v.Add(entry(2 * i + 1, 2 * i + 1, mass[i]));
            }
            for (int h = 0; h < T.HalfedgeCount; ++h) {
                if (T.Twin(h) >= 0 && T.Twin(h) < h) continue;      // once per edge
                int i = T.Tail(h), j = T.Head(h);
                double c = t * heatWeight[h];
                double rho = transport_angle(h);
                double cr = CoreMath.Cos(rho), sr = CoreMath.Sin(rho);
                if (i == j) {
                    // a loop edge: c |x_i - r x_i|^2 = 2c (1 - cos rho) |x_i|^2
                    v.Add(entry(2 * i, 2 * i, 2 * c * (1 - cr)));
                    v.Add(entry(2 * i + 1, 2 * i + 1, 2 * c * (1 - cr)));
                    continue;
                }
                s.Add(entry(i, i, c)); s.Add(entry(j, j, c)); s.Add(entry(i, j, -c));
                // Hermitian connection Laplacian: (i, j) = -c r_ji, r_ji = exp(i rho) transports from j to i;
                // as a real 2x2 block [[a, -b], [b, a]] of the complex entry a + ib
                double a = -c * cr, b = -c * sr;
                v.Add(entry(2 * i, 2 * i, c)); v.Add(entry(2 * i + 1, 2 * i + 1, c));
                v.Add(entry(2 * j, 2 * j, c)); v.Add(entry(2 * j + 1, 2 * j + 1, c));
                v.Add(entry(2 * i, 2 * j, a));
                v.Add(entry(2 * i, 2 * j + 1, -b));
                v.Add(entry(2 * i + 1, 2 * j, b));
                v.Add(entry(2 * i + 1, 2 * j + 1, a));
            }
            return new HeatOperators() {
                Scalar = factor(N, s, "heat operator"), Vector = factor(2 * N, v, "vector heat operator")
            };
        }

        // Edge weight of the heat operators: the cotan weight, but at least 0. After the Delaunay flips only
        // boundary edges opposite an obtuse angle can have negative weights (they cannot be flipped);
        // clamping them keeps the heat operators M-matrices and the connection Laplacian positive
        // semidefinite. The Poisson problem uses the exact cotan Laplacian.
        double heat_weight(int h)
        {
            return Math.Max(0, triangulation.CotanWeight(h));
        }

        // rotation angle that transports a tangent vector from the head of h to its tail along the edge:
        // the angle relative to the edge is kept, and the edge direction at the head (pointing to the tail)
        // continues as the opposite of the direction of h at the tail
        double transport_angle(int h)
        {
            return triangulation.Signpost(h) - triangulation.ReverseSignpost(h) + Math.PI;
        }

        // rebuilds the triangulation and the Poisson factor if the mesh or their options changed
        void check_structure()
        {
            if (triangulation == null || timestamp != Mesh.ShapeTimestamp || builtIntrinsic != IntrinsicDelaunay
                || builtRefine != IntrinsicRefine
                || (IntrinsicRefine && (builtRefineAngle != RefineMinAngle || builtRefineMax != RefineMaxInsertions)))
                precompute();
        }

        // Start of every query: the structure, and the heat operators of TimeFactor * h^2. A longer diffusion
        // time against underflow (indicator_heat) holds only for the query that needed it; its operators stay
        // cached for the next such query.
        void check()
        {
            if (!(TimeFactor > 0) || double.IsInfinity(TimeFactor))
                throw new ArgumentException("VectorHeatMethod: TimeFactor must be positive and finite");
            check_structure();
            if (builtTimeFactor != TimeFactor) {
                heatCache.Clear();
                select_heat(1);
                builtTimeFactor = TimeFactor;       // only after the factorizations succeeded
            } else
                select_heat(1);
        }

        int index_of(int vid)
        {
            if (vid < 0 || vid >= Mesh.MaxVertexID || Mesh.IsVertex(vid) == false)
                throw new ArgumentException("VectorHeatMethod: " + vid + " is not a vertex of the mesh");
            return triangulation.VertexIndex(vid);
        }

        // scalar heat of the indicator of the sources; increases the diffusion time while it underflows
        double[] indicator_heat(List<int> src, bool[] hasSource)
        {
            while (true) {
                double[] b = new double[N];
                foreach (int s in src) b[s] += 1;        // a source given twice counts twice here too: the average
                double[] phi = new double[N];
                ops.Scalar.Solve(b, phi);
                bool underflow = false;
                for (int i = 0; i < N && underflow == false; ++i)
                    if (hasSource[component[i]] && !(phi[i] > 1e-250)) underflow = true;
                if (underflow == false || timeScale > 1e12)
                    return phi;
                select_heat(timeScale * 4);
            }
        }

        bool[] source_components(List<int> src)
        {
            bool[] has = new bool[componentCount];
            foreach (int s in src) has[component[s]] = true;
            return has;
        }

        // length of (x, y); the squares of a heat below about 1e-150, far from the source, would underflow
        static double length(double x, double y)
        {
            double l = Math.Sqrt(x * x + y * y);
            if (l > 1e-140) return l;
            double m = Math.Max(Math.Abs(x), Math.Abs(y));
            if (!(m > 0)) return 0;
            x /= m; y /= m;
            return m * Math.Sqrt(x * x + y * y);
        }

        T[] per_vertex<T>(Func<int, T> value, T invalid, bool[] hasSource)
        {
            T[] r = new T[Mesh.MaxVertexID];
            for (int k = 0; k < r.Length; ++k) r[k] = invalid;
            for (int i = 0; i < N; ++i)
                if (hasSource[component[i]] && triangulation.IsInserted(i) == false) r[triangulation.VertexID(i)] = value(i);
            return r;
        }


        /// <summary>
        /// Extends values given at source vertices to every vertex: each vertex gets the value of the
        /// geodesically nearest source (smoothly blended near equidistant points).
        /// </summary>
        public double[] ExtendScalar(IEnumerable<KeyValuePair<int, double>> sources)
        {
            check();
            var src = new List<int>();
            double[] b = new double[N];
            foreach (var kv in sources) {
                int i = index_of(kv.Key);
                if (i < 0) continue;
                src.Add(i);
                b[i] += kv.Value;
            }
            if (src.Count == 0) throw new ArgumentException("VectorHeatMethod.ExtendScalar: no source vertex with triangles");
            bool[] has = source_components(src);
            double[] phi = indicator_heat(src, has);
            double[] u = new double[N];
            ops.Scalar.Solve(b, u);
            return per_vertex(i => u[i] / phi[i], double.NaN, has);
        }


        /// <summary>
        /// Parallel transport of tangent vectors at source vertices to every vertex, along the shortest
        /// geodesic to the nearest source. Result in each vertex' tangent coordinates (see class comment).
        /// The zero vector goes to the zero vector.
        /// </summary>
        public Vector2d[] TransportVectors(IEnumerable<KeyValuePair<int, Vector2d>> sources)
        {
            check();
            var src = new List<int>();
            var values = new List<Vector2d>();
            double[] largest = new double[componentCount];
            foreach (var kv in sources) {
                int i = index_of(kv.Key);
                if (i < 0) continue;
                src.Add(i);
                values.Add(kv.Value);
                largest[component[i]] = Math.Max(largest[component[i]], Math.Max(Math.Abs(kv.Value.x), Math.Abs(kv.Value.y)));
            }
            // each connected component is transported in units of its largest vector (a power of two, so the bits stay): squares and
            // products with a small heat neither overflow nor underflow
            double[] unit = Array.ConvertAll(largest, l => l > 0 && l <= double.MaxValue ? BitConverter.Int64BitsToDouble(Math.Max(BitConverter.DoubleToInt64Bits(l) >> 52, 1) << 52) : 1);
            double[] b = new double[2 * N], bm = new double[N];
            for (int k = 0; k < src.Count; ++k) {
                double scale = unit[component[src[k]]];
                Vector2d v = new Vector2d(values[k].x / scale, values[k].y / scale);
                b[2 * src[k]] += v.x; b[2 * src[k] + 1] += v.y;
                bm[src[k]] += length(v.x, v.y);
            }
            if (src.Count == 0) throw new ArgumentException("VectorHeatMethod.TransportVectors: no source vertex with triangles");
            bool[] has = source_components(src);
            double[] phi = indicator_heat(src, has);
            double[] u = new double[N];
            ops.Scalar.Solve(bm, u);
            double[] y = new double[2 * N];
            ops.Vector.Solve(b, y);
            Vector2d nan = new Vector2d(double.NaN, double.NaN);
            return per_vertex(i => {
                if (u[i] == 0) return Vector2d.Zero;        // only zero vectors at the sources
                double l = length(y[2 * i], y[2 * i + 1]);
                if (!(l > 0)) return nan;
                return unit[component[i]] * ((u[i] / phi[i] / l) * new Vector2d(y[2 * i], y[2 * i + 1]));
            }, nan, has);
        }

        /// <summary> parallel transport of the tangent vector v at a source vertex to every vertex </summary>
        public Vector2d[] TransportVector(int sourceVid, Vector2d v)
        {
            return TransportVectors(new KeyValuePair<int, Vector2d>[] { new KeyValuePair<int, Vector2d>(sourceVid, v) });
        }


        /// <summary>
        /// Logarithmic map around a vertex: for every vertex the tangent vector at the source whose
        /// geodesic (exponential map) reaches it; its length is the geodesic distance. In the source's
        /// tangent coordinates (Triangulation.ToWorld(sourceVid, v) gives the 3D direction).
        /// </summary>
        public Vector2d[] ComputeLogMap(int sourceVid)
        {
            check();
            IntrinsicTriangulation T = triangulation;
            int x = index_of(sourceVid);
            if (x < 0) throw new ArgumentException("VectorHeatMethod.ComputeLogMap: the source vertex has no triangles");
            var src = new List<int>() { x };
            bool[] has = source_components(src);
            double[] heat = indicator_heat(src, has);

            // reference field: the transported unit vector of angle 0 at the source
            double[] b = new double[2 * N];
            b[2 * x] = 1;
            double[] R = new double[2 * N];
            ops.Vector.Solve(b, R);

            // geodesic distance r (heat method), and per vertex the gradient of r^2 / 2: by the Gauss
            // lemma it is the log map vector transported along the geodesic, so relative to the
            // transported reference it gives the log map in the source's tangent space. r^2 is smooth at
            // the source, unlike r.
            double[] r = heat_distance(x, heat, has);
            double[] gx = new double[N], gy = new double[N], gw = new double[N];
            Vector2d[] q = new Vector2d[3];
            for (int t = 0; t < T.TriangleCount; ++t) {
                T.GetTriangleLayoutU(t, out q[0], out q[1], out q[2]);
                Index3i tv = T.GetTriangleIndices(t);
                double area2 = (q[1].x - q[0].x) * (q[2].y - q[0].y) - (q[2].x - q[0].x) * (q[1].y - q[0].y);
                if (!(area2 > 0)) continue;
                Vector2d g = Vector2d.Zero;
                for (int k = 0; k < 3; ++k) {
                    Vector2d e = q[(k + 2) % 3] - q[(k + 1) % 3];
                    g += (0.5 * r[tv[k]] * r[tv[k]]) * new Vector2d(-e.y, e.x);
                }
                g /= area2;
                for (int k = 0; k < 3; ++k) {
                    int h = 3 * t + k;
                    // triangle to vertex: rotate by the signpost of the corner's edge minus its direction in the layout.
                    // The signposts stretch the corner's angle by AngleScale: match them at the corner's bisector, not at
                    // its first edge, which would turn every gradient to the same side
                    Vector2d e = q[(k + 1) % 3] - q[k];
                    double rot = T.Signpost(h) - CoreMath.Atan2(e.y, e.x), w = T.CornerAngle(h);
                    int i = tv[k];
                    rot += 0.5 * w * (T.AngleScale(i) - 1);
                    double cr = CoreMath.Cos(rot), sr = CoreMath.Sin(rot);
                    gx[i] += w * (cr * g.x - sr * g.y);
                    gy[i] += w * (sr * g.x + cr * g.y);
                    gw[i] += w;
                }
            }

            Vector2d nan = new Vector2d(double.NaN, double.NaN);
            Vector2d[] log = new Vector2d[N];
            for (int i = 0; i < N; ++i) {
                if (has[component[i]] == false) continue;
                double rl = length(R[2 * i], R[2 * i + 1]);
                Vector2d G = new Vector2d(gx[i], gy[i]);
                double gl = G.Length;
                if (!(rl > 0) || !(gl > 0) || i == x) { log[i] = Vector2d.Zero; continue; }
                // G * conj(R / |R|), scaled to length r
                double cx = (G.x * R[2 * i] + G.y * R[2 * i + 1]) / rl, cy = (G.y * R[2 * i] - G.x * R[2 * i + 1]) / rl;
                log[i] = (r[i] / gl) * new Vector2d(cx, cy);
            }
            // the neighbours of the source: exactly along their (shortest) edge, unless the way along the mesh edges is
            // shorter (an edge of the Delaunay triangulation is a geodesic, but not always a shortest one)
            var shortest = new Dictionary<int, double>();
            var along = new Dictionary<int, Vector2d>();
            Action<int, double, double> neighbour = (j, l, a) => {
                double cur;
                if (j == x || (shortest.TryGetValue(j, out cur) && !(l < cur))) return;
                shortest[j] = l;
                along[j] = new Vector2d(l * CoreMath.Cos(a), l * CoreMath.Sin(a));
            };
            int h0 = T.VertexHalfedge(x), hh = h0, guard = 0;
            do {
                neighbour(T.Head(hh), T.LengthU(hh), T.Signpost(hh));
                int next = T.NextAroundVertex(hh);
                if (next < 0) {
                    // boundary source: the last neighbour is reached by the incoming boundary edge
                    int hin = IntrinsicTriangulation.Prev(hh);
                    neighbour(T.Tail(hin), T.LengthU(hin), T.ReverseSignpost(hin));
                }
                hh = next;
            } while (hh >= 0 && hh != h0 && ++guard < T.HalfedgeCount);
            Dictionary<int, double> detours = longer_than_edge_path(sourceVid, shortest);
            foreach (var kv in along) {
                double path;
                if (detours.TryGetValue(kv.Key, out path) == false) { log[kv.Key] = kv.Value; continue; }
                // the way round: the direction of the heat, the length between the straight line and that path
                double l = log[kv.Key].Length, straight = Mesh.GetVertex(sourceVid).Distance(Mesh.GetVertex(T.VertexID(kv.Key)));
                if (l > 0) log[kv.Key] *= T.Down(MathUtil.Clamp(T.Up(l), straight, path)) / l;
            }
            return per_vertex(i => T.Up(log[i]), nan, has);
        }


        // The neighbours (vertex index, length of the intrinsic edge in unit scale) that a path of mesh edges from the source reaches
        // on a shorter way. A mesh edge itself is a straight segment, so no path is shorter: only flipped edges are checked.
        Dictionary<int, double> longer_than_edge_path(int sourceVid, Dictionary<int, double> neighbours)
        {
            var longer = new Dictionary<int, double>();
            var check = new Dictionary<int, double>();      // by mesh vertex id
            double limit = 0;
            foreach (var kv in neighbours) {
                if (triangulation.IsInserted(kv.Key)) continue;
                int vid = triangulation.VertexID(kv.Key);
                double l = triangulation.Up(kv.Value);
                // (the mesh edge itself; a flip can leave another, longer edge between the same two vertices)
                if (Mesh.FindEdge(sourceVid, vid) != DMesh3.InvalidID
                    && l <= Mesh.GetVertex(sourceVid).Distance(Mesh.GetVertex(vid)) + 2 * triangulation.MollificationDelta) continue;
                check[vid] = l;
                limit = Math.Max(limit, l);
            }
            if (check.Count == 0) return longer;
            // Dijkstra up to the longest of these edges; mollification makes the edge longer than it is
            double margin = 2 * triangulation.MollificationDelta;
            var dist = new Dictionary<int, double>() { { sourceVid, 0 } };
            var done = new HashSet<int>();
            var queue = new SortedSet<(double d, int vid)>() { (0, sourceVid) };
            int open = check.Count;
            while (queue.Count > 0 && open > 0) {
                var (d, v) = queue.Min;
                queue.Remove((d, v));
                done.Add(v);
                double l;
                if (check.TryGetValue(v, out l)) {
                    open--;
                    if (l > d + margin) longer[triangulation.VertexIndex(v)] = d;
                }
                foreach (int w in Mesh.VtxVerticesItr(v)) {
                    if (done.Contains(w)) continue;
                    double dw = d + Mesh.GetVertex(v).Distance(Mesh.GetVertex(w)), old;
                    if (!(dw < limit)) continue;
                    if (dist.TryGetValue(w, out old)) {
                        if (!(dw < old)) continue;
                        queue.Remove((old, w));
                    }
                    dist[w] = dw;
                    queue.Add((dw, w));
                }
            }
            return longer;
        }


        // heat method distance from vertex index x (Crane et al. 2013) on the triangulation, given the heat
        // of the source; on meshes with a boundary the mean of the Neumann and Dirichlet heat, for a source on the boundary only
        // the Neumann heat. (With the mean and a free source, as in MeshGeodesicDistance, the directions far from a boundary source
        // get about twice as good, but those near it worse, #3930.)
        double[] heat_distance(int x, double[] heat, bool[] has)
        {
            IntrinsicTriangulation T = triangulation;
            double[] u = heat;
            if (T.IsBoundaryVertex(x) == false && hasBoundary) {
                double[] b = new double[N];
                b[x] = 1;
                double[] ud = new double[N];
                dirichlet_heat().Solve(b, ud);
                u = new double[N];
                for (int i = 0; i < N; ++i) u[i] = 0.5 * (heat[i] + (isBoundary[i] ? 0 : ud[i]));
            }
            double[] rhs = new double[N];
            Vector2d[] q = new Vector2d[3];
            for (int t = 0; t < T.TriangleCount; ++t) {
                T.GetTriangleLayoutU(t, out q[0], out q[1], out q[2]);
                Index3i tv = T.GetTriangleIndices(t);
                double um = Math.Max(u[tv.a], Math.Max(u[tv.b], u[tv.c]));
                if (!(um > 0)) continue;
                // direction of -grad u (the heat is scaled by its maximum in the triangle)
                Vector2d g = Vector2d.Zero;
                for (int k = 0; k < 3; ++k) {
                    Vector2d e = q[(k + 2) % 3] - q[(k + 1) % 3];
                    g += (u[tv[k]] / um) * new Vector2d(-e.y, e.x);
                }
                double gl = g.Length;
                if (!(gl > 0)) continue;
                Vector2d X = -g / gl;
                for (int k = 0; k < 3; ++k) {
                    // integral of X . grad(hat function) over the triangle = 1/2 X . J (q_k+2 - q_k+1)
                    Vector2d e = q[(k + 2) % 3] - q[(k + 1) % 3];
                    rhs[tv[k]] += 0.5 * X.Dot(new Vector2d(-e.y, e.x));
                }
            }
            foreach (int p in pinned) rhs[p] = 0;
            double[] r = new double[N];
            poisson.Solve(rhs, r);
            double r0 = r[x];
            for (int i = 0; i < N; ++i) r[i] = Math.Max(0, r[i] - r0);
            return r;
        }

        bool hasBoundary;
        bool[] isBoundary;

        SparseCholesky dirichlet_heat()
        {
            if (ops.Dirichlet != null)
                return ops.Dirichlet;
            double t = diffusionTimeU;
            var s = new List<KeyValuePair<Index2i, double>>();
            for (int i = 0; i < N; ++i)
                s.Add(entry(i, i, isBoundary[i] ? 1 : mass[i]));
            add_laplacian(s, h => t * heatWeight[h], isBoundary);
            ops.Dirichlet = factor(N, s, "Dirichlet heat operator");
            return ops.Dirichlet;
        }
    }
}
