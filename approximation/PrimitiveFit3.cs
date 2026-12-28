// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Robust fit of a plane, sphere, cylinder or cone to points (eg scan points or mesh vertices), with
    /// optional normals. Two stages:
    ///   1. RANSAC (Fischler and Bolles, "Random sample consensus", CACM 1981) over minimal samples, with
    ///      the minimal sets of Schnabel, Wahl and Klein, "Efficient RANSAC for point-cloud shape detection"
    ///      (Computer Graphics Forum 2007): plane from 3 points, sphere from 2 points with normals (4 points
    ///      without normals), cylinder from 2 points
    ///      with normals, cone from 3 points with normals. (Their localized sampling is not used: it finds
    ///      some small part quickly, which suits detecting many shapes, but stops before the largest one.) Candidates are scored with the truncated quadratic
    ///      loss of MSAC (Torr and Zisserman, "MLESAC", CVIU 2000); a point counts as inlier when it is within
    ///      InlierDistance and, if normals are known, its normal is within MaxNormalAngle of the surface
    ///      normal (unoriented). The number of samples adapts to the inlier ratio (Confidence). Every new
    ///      best candidate is refined by least squares on its inliers and scored again (LO-RANSAC, Chum,
    ///      Matas and Kittler, "Locally optimized RANSAC", DAGM 2003; LocalOptimization).
    ///   2. Least squares on the inliers: orthogonal regression (PCA) for the plane, Levenberg-Marquardt on
    ///      the geometric (orthogonal) distances for the other primitives, then the inliers are selected again;
    ///      repeated until the inlier set no longer changes (at most RefineIterations).
    /// Without RANSAC (UseRansac = false) all points are fitted by least squares, starting from closed form
    /// estimates: the algebraic sphere fit (Kasa 1976), and for cylinder and cone the axis and apex from the
    /// normals (every cylinder normal is orthogonal to the axis; every tangent plane of a cone passes through
    /// the apex, and the directions from the apex make the same angle with the axis).
    /// Cylinder and cone need normals; if none are given they are estimated by PCA of the NormalNeighbors
    /// nearest points (Hoppe et al., "Surface reconstruction from unorganized points", SIGGRAPH 1992),
    /// iteratively reweighted (Cauchy weights of the plane distances) so that outliers among the neighbors
    /// do not tilt them; where the weighted neighborhood is not flat the normal is unknown, and such points
    /// are judged by their distance only.
    /// A RANSAC fit of a cylinder or cone can settle on one of several shapes, or on a wrong one that looks good,
    /// above all with estimated normals. So it is run a second time with another random sequence, and the closer
    /// of the two shapes (lower truncated squared residual) is the result. If the other one differs and fits
    /// nearly as well (see Ambiguous), Ambiguous is set and Alternative holds it. Without RANSAC the second run
    /// only checks the result. The second run stops on its own: cylinder and cone fits take about twice as long,
    /// several times where the first run found its shape after a few samples. Planes and spheres are fitted once.
    /// Deterministic for a given Seed.
    /// </summary>
    public class PrimitiveFit3
    {
        public enum Primitives { Plane, Sphere, Cylinder, Cone }
        /// <summary> RejectedByLimits: no model, and candidates were rejected by MaxRadius / MaxConeAngle (raise them for very flat shapes) </summary>
        public enum Results { NotComputed, Success, TooFewPoints, NoNormals, Failed, RejectedByLimits }

        public Vector3d[] Points;
        /// <summary> optional unit normals per point (orientation does not matter; zero = unknown) </summary>
        public Vector3d[] Normals;

        public Primitives Primitive = Primitives.Plane;
        public bool UseRansac = true;
        /// <summary> inlier threshold on the distance to the surface; 0 = 1% of the bounding box diagonal </summary>
        public double InlierDistance = 0;
        /// <summary> inlier threshold on the angle between the point normal and the surface normal (degrees), if normals are known </summary>
        public double MaxNormalAngle = 30;
        public int MaxIterations = 10000;
        /// <summary> RANSAC stops when a better model is found with at most this probability </summary>
        public double Confidence = 0.9999;
        public int Seed = 1;
        public int RefineIterations = 5;
        /// <summary>
        /// largest sphere / cylinder radius, and the distance of a cone apex from the points; 0 = 10 times the
        /// bounding box diagonal. Larger shapes would only imitate a plane (a sphere of radius R deviates from
        /// a plane by D^2/(8R) over an extent D). Behaviour change against the first version (limit 100 times
        /// the diagonal, cone angle below 89.94 degrees): a genuinely flat cap, eg a lens surface with R above
        /// 10 times its extent, needs a larger MaxRadius (Result is RejectedByLimits if nothing else fits).
        /// </summary>
        public double MaxRadius = 0;
        /// <summary> largest half opening angle of a cone (degrees); flatter cones imitate a plane </summary>
        public double MaxConeAngle = 88;
        /// <summary>
        /// LO-RANSAC: refine every new best candidate by least squares on (at most 2000 of) its inliers. On the
        /// 400 Thingi10K meshes of benchmarks/MeshRepairBenchmark, at about the same median time (-13 % to
        /// +7 % per primitive): somewhat better models
        /// (better / worse by more than 1 % of the points on 32/15 meshes for spheres, 46/42 cylinders, 52/44
        /// cones), but a rotated input reaches another quality slightly more often (27/29/23 instead of
        /// 21/16/16 meshes). false = plain RANSAC with the same bail-out pre-test.
        /// </summary>
        public bool LocalOptimization = true;
        /// <summary> estimate normals (if Normals is null) for cylinder and cone </summary>
        public bool EstimateNormals = true;
        public int NormalNeighbors = 12;

        // outputs
        public Results Result = Results.NotComputed;
        public Plane3d Plane;
        /// <summary> plane: centroid of the inliers </summary>
        public Vector3d PlaneOrigin;
        public Vector3d SphereCenter;
        public double SphereRadius;
        /// <summary> cylinder: axis origin at the middle of the inliers' extent along the axis, height = that extent </summary>
        public Cylinder3d Cylinder;
        /// <summary> cone: height = largest distance of an inlier along the axis </summary>
        public Cone3d Cone;
        public bool[] IsInlier;
        public int InlierCount;
        /// <summary> root mean square and largest distance of the inliers to the surface </summary>
        public double RMSError = double.NaN, MaxError = double.NaN;
        /// <summary> number of RANSAC samples drawn (of the first run, also where the second run gave the result)</summary>
        public int Iterations;
        /// <summary> RANSAC candidates rejected by MaxRadius / MaxConeAngle </summary>
        public int RejectedByLimits;
        /// <summary>
        /// Cylinder or cone: the second RANSAC run ended with nothing, or on another shape that fits nearly as well.
        /// Another shape: the two inlier sets share less than 90 % of their union. Nearly as well: its sum of
        /// squared distances over all points, each at most the squared inlier distance, is at most twice that of
        /// the result. Check the outputs, or look at Alternative. Often both are real shapes of the cloud, eg two
        /// cylinders in it; cut them apart or give Normals. Alternative.InlierCount against InlierCount tells how
        /// much of the cloud each explains. False does not prove the fit right: a wrong shape that scores best is
        /// found by both runs, and one that fits much worse than the result does not set this.
        /// </summary>
        public bool Ambiguous;
        /// <summary>
        /// if Ambiguous: the other shape, with its outputs (Cylinder or Cone, IsInlier, InlierCount,
        /// RMSError, MaxError). Null otherwise, and if the second run found none.
        /// </summary>
        public PrimitiveFit3 Alternative;


        public PrimitiveFit3(IEnumerable<Vector3d> points, IEnumerable<Vector3d> normals = null)
        {
            Points = new List<Vector3d>(points).ToArray();
            if (normals != null)
                Normals = new List<Vector3d>(normals).ToArray();
        }

        /// <summary> fit to the vertices of mesh (all, or the given ones), with the vertex normals </summary>
        public PrimitiveFit3(DMesh3 mesh, IEnumerable<int> vertices = null)
        {
            var pts = new List<Vector3d>();
            var nrm = new List<Vector3d>();
            foreach (int vid in (vertices ?? mesh.VertexIndices())) {
                if (mesh.IsVertex(vid) == false || mesh.GetVtxEdgeCount(vid) == 0) continue;
                pts.Add(mesh.GetVertex(vid));
                nrm.Add(gs.MeshAnalysisNormals.VertexNormal(mesh, vid));
            }
            Points = pts.ToArray();
            Normals = nrm.ToArray();
        }


        public bool Compute()
        {
            Result = Results.NotComputed;
            IsInlier = null; InlierCount = 0; RMSError = MaxError = double.NaN; Iterations = 0; RejectedByLimits = 0;
            Ambiguous = false; Alternative = null;
            int n = (Points == null) ? 0 : Points.Length;
            int minSample = minimal_sample_size(Primitive);
            if (n < Math.Max(minSample, least_squares_size(Primitive))) {
                Result = Results.TooFewPoints;
                return false;
            }
            AxisAlignedBox3d box = BoundsUtil.Bounds(Points);
            scale = Math.Max(box.DiagonalLength, MathUtil.Epsilon);
            eps = (InlierDistance > 0) ? InlierDistance : 0.01 * scale;
            maxRadius = (MaxRadius > 0) ? MaxRadius : 10 * scale;
            cosNormal = Math.Cos(MathUtil.Clamp(MaxNormalAngle, 0, 90) * MathUtil.Deg2Rad);

            normals = Normals;
            if (normals != null && normals.Length != n)
                normals = null;
            bool estimated = false;
            bool needNormals = Primitive == Primitives.Cylinder || Primitive == Primitives.Cone;
            if (normals == null && needNormals) {
                if (EstimateNormals == false) {
                    Result = Results.NoNormals;
                    return false;
                }
                normals = estimate_normals(Points, Math.Max(3, NormalNeighbors));
                estimated = true;
            }
            if (normals != null) {
                Vector3d[] unit = new Vector3d[n];
                for (int i = 0; i < n; ++i) unit[i] = (normals[i].Length > 0) ? normals[i].Normalized : Vector3d.Zero;
                normals = unit;
            }

            Model model;
            bool[] inl;
            if (UseRansac) {
                if (ransac(Seed, out model) == false) {
                    Result = (RejectedByLimits > 0) ? Results.RejectedByLimits : Results.Failed;
                    return false;
                }
                inl = inliers(model);
            } else {
                inl = new bool[n];
                for (int i = 0; i < n; ++i) inl[i] = true;
                if (initial_estimate(inl, out model) == false) {
                    Result = Results.Failed;
                    return false;
                }
            }

            refine(ref model, ref inl);

            if (Primitive == Primitives.Cylinder || Primitive == Primitives.Cone)
                run_again(ref model, ref inl);

            set_outputs(model, inl);
            Result = Results.Success;
            return true;
        }


        // least squares and reselection of the inliers until they no longer change
        void refine(ref Model model, ref bool[] inl)
        {
            int n = Points.Length;
            for (int iter = 0; iter < Math.Max(1, RefineIterations); ++iter) {
                Model refined;
                if (least_squares(model, inl, out refined) == false)
                    break;
                model = refined;
                if (UseRansac == false)
                    break;
                bool[] next = inliers(model);
                bool same = true;
                for (int i = 0; i < n && same; ++i) same = (next[i] == inl[i]);
                if (count(next) < least_squares_size(Primitive))
                    break;
                inl = next;
                if (same) break;
            }
        }


        // A second RANSAC run with another random sequence, compared with the fit so far. With UseRansac the closer
        // of the two (lower truncated squared residual) becomes the fit; without, the fit is only checked. Sets
        // Ambiguous and Alternative. Iterations and RejectedByLimits keep the first run.
        void run_again(ref Model model, ref bool[] inl)
        {
            int iterations = Iterations, rejected = RejectedByLimits;
            Model other;
            bool found = ransac(unchecked(Seed + 7919), out other);
            Iterations = iterations; RejectedByLimits = rejected;
            if (found == false) {
                Ambiguous = true;
                return;
            }
            bool[] otherInl = inliers(other);
            refine(ref other, ref otherInl);
            int both = 0, either = 0;
            for (int i = 0; i < inl.Length; ++i) {
                if (inl[i] && otherInl[i]) both++;
                if (inl[i] || otherInl[i]) either++;
            }
            int cnt;
            double cost = msac_cost(model, out cnt), otherCost = msac_cost(other, out cnt);
            int otherSeed = unchecked(Seed + 7919);
            if (UseRansac && otherCost < cost) {
                otherSeed = Seed;
                Model m = model; model = other; other = m;
                bool[] b = inl; inl = otherInl; otherInl = b;
                double c = cost; cost = otherCost; otherCost = c;
            }
            if (10L * both >= 9L * either || otherCost > 2 * cost)
                return;
            Ambiguous = true;
            // (with the settings of this fit, and no Normals: Compute() on it would estimate them again)
            Alternative = new PrimitiveFit3(Points) {
                Primitive = Primitive, Result = Results.Success, InlierDistance = InlierDistance, MaxNormalAngle = MaxNormalAngle,
                MaxIterations = MaxIterations, Confidence = Confidence, Seed = otherSeed, RefineIterations = RefineIterations,
                MaxRadius = MaxRadius, MaxConeAngle = MaxConeAngle, LocalOptimization = LocalOptimization, NormalNeighbors = NormalNeighbors
            };
            Alternative.set_outputs(other, otherInl);
        }


        /// <summary> signed distance of p to the fitted surface (negative inside / below the plane) </summary>
        public double SignedDistance(Vector3d p)
        {
            return distance(fitted, p);
        }

        /// <summary>
        /// unit normal of the fitted surface at its point nearest to p. Where many points are nearest (p on the axis of a cylinder or inside a cone on its axis, or the
        /// center of a sphere) the normal at one of them; at the apex of a cone the direction of the axis that leads out of it
        /// </summary>
        public Vector3d SurfaceNormal(Vector3d p)
        {
            if (Primitive == Primitives.Plane)
                return normal(fitted, p);
            Vector3d w = p - fitted.a, d = fitted.d;
            if (Primitive == Primitives.Sphere)
                return w == Vector3d.Zero ? Vector3d.AxisZ : normal(fitted, p);
            double h = w.Dot(d);
            if ((w - h * d).Length > 8 * MathUtil.Epsilon * (w.Length + p.Length + fitted.a.Length))      // (else what is left beside the axis is rounding)
                return normal(fitted, p);
            Vector3d radial, other;
            Vector3d.MakePerpVectors(ref d, out radial, out other);
            if (Primitive == Primitives.Cylinder)
                return radial;
            return h > 0 ? (Math.Cos(fitted.r) * radial - Math.Sin(fitted.r) * d).Normalized : -d;
        }



        // a primitive: point a (plane point, sphere center, cylinder axis point, cone apex), unit direction
        // d (plane normal, axis), scalar r (sphere / cylinder radius, cone half angle)
        struct Model
        {
            public Vector3d a, d;
            public double r;
            public Model(Vector3d a, Vector3d d, double r) { this.a = a; this.d = d; this.r = r; }
        }

        Model fitted;
        double scale, eps, cosNormal, maxRadius;
        Vector3d[] normals;


        static int minimal_sample_size(Primitives p)
        {
            switch (p) {
                case Primitives.Plane: return 3;
                case Primitives.Sphere: return 4;
                case Primitives.Cylinder: return 2;
                default: return 3;
            }
        }

        // points needed for a determined least squares problem (parameters + 1)
        static int least_squares_size(Primitives p)
        {
            switch (p) {
                case Primitives.Plane: return 3;
                case Primitives.Sphere: return 5;
                case Primitives.Cylinder: return 6;
                default: return 7;
            }
        }


        double distance(Model m, Vector3d p)
        {
            switch (Primitive) {
                case Primitives.Plane:
                    return (p - m.a).Dot(m.d);
                case Primitives.Sphere:
                    return (p - m.a).Length - m.r;
                case Primitives.Cylinder: {
                        Vector3d w = p - m.a;
                        return (w - w.Dot(m.d) * m.d).Length - m.r;
                    }
                default: {
                        Vector3d w = p - m.a;
                        double h = w.Dot(m.d);
                        double rho = (w - h * m.d).Length;
                        double sin = Math.Sin(m.r), cos = Math.Cos(m.r);
                        if (h * cos + rho * sin < 0)
                            return w.Length;
                        return rho * cos - h * sin;
                    }
            }
        }

        Vector3d normal(Model m, Vector3d p)
        {
            switch (Primitive) {
                case Primitives.Plane:
                    return m.d;
                case Primitives.Sphere:
                    return unit(p - m.a);
                case Primitives.Cylinder: {
                        Vector3d w = p - m.a;
                        return unit(w - w.Dot(m.d) * m.d);
                    }
                default: {
                        Vector3d w = p - m.a;
                        Vector3d radial = unit(w - w.Dot(m.d) * m.d);
                        return (Math.Cos(m.r) * radial - Math.Sin(m.r) * m.d).Normalized;
                    }
            }
        }

        bool is_inlier(Model m, int i, out double dist)
        {
            dist = distance(m, Points[i]);
            if (!(Math.Abs(dist) <= eps))
                return false;
            if (normals != null && normals[i] != Vector3d.Zero) {
                Vector3d sn = normal(m, Points[i]);
                if (Math.Abs(sn.Dot(normals[i])) < cosNormal)
                    return false;
            }
            return true;
        }

        bool[] inliers(Model m)
        {
            bool[] inl = new bool[Points.Length];
            double d;
            for (int i = 0; i < Points.Length; ++i)
                inl[i] = is_inlier(m, i, out d);
            return inl;
        }

        // scale-free normalization (positions differences can be tiny in meters)
        static Vector3d unit(Vector3d v)
        {
            return gs.MeshAnalysisNormals.Unit(v);
        }

        static int count(bool[] b)
        {
            int c = 0;
            foreach (bool x in b) if (x) c++;
            return c;
        }

        // finite, but beyond MaxRadius / MaxConeAngle
        bool exceeds_limits(Model m)
        {
            switch (Primitive) {
                case Primitives.Sphere:
                case Primitives.Cylinder:
                    return m.r > maxRadius && !double.IsInfinity(m.r);
                case Primitives.Cone:
                    return m.r > MathUtil.Clamp(MaxConeAngle, 1, 89.9) * MathUtil.Deg2Rad && m.r < 0.5 * Math.PI
                        || (m.a - Points[0]).Length > maxRadius && m.a.IsFinite;
                default:
                    return false;
            }
        }

        bool valid(Model m)
        {
            // (each component: a sum of them overflows for finite large values)
            if (!m.a.IsFinite || !MathUtil.IsFinite(m.r) || double.IsNaN(m.d.x + m.d.y + m.d.z))
                return false;
            if (Math.Abs(m.d.Length - 1) > 1e-6)
                return false;
            switch (Primitive) {
                case Primitives.Sphere:
                case Primitives.Cylinder:
                    return m.r > 0 && m.r <= maxRadius;
                case Primitives.Cone:
                    return m.r > 1e-3 && m.r <= MathUtil.Clamp(MaxConeAngle, 1, 89.9) * MathUtil.Deg2Rad && (m.a - Points[0]).Length <= maxRadius;
                default:
                    return true;
            }
        }


        bool ransac(int seed, out Model best)
        {
            int n = Points.Length;
            int k = minimal_sample_size(Primitive);
            // with normals, every other sphere sample is 2 points with normals (Schnabel et al.): found at a
            // low inlier ratio, where 4-point samples are rare, while 4 points do not suffer from noisy normals
            bool sphereFromNormals = Primitive == Primitives.Sphere && normals != null;
            var rnd = new Random(seed);
            int[] sample = new int[k], sample2 = new int[2];

            // a fixed random subset for a quick pre-test of every candidate, a bail-out test as in Capel, "An
            // effective bail-out test for RANSAC consensus scoring" (BMVC 2005): only candidates whose inlier
            // count there is within about two standard deviations of the best one's are scored on all points
            int[] perm = new int[n];
            for (int i = 0; i < n; ++i) perm[i] = i;
            var prnd = new Random(unchecked(seed + 7919));
            for (int i = n - 1; i > 0; --i) { int j = prnd.Next(i + 1); int t = perm[i]; perm[i] = perm[j]; perm[j] = t; }
            int m = Math.Min(n, 500);

            best = new Model();
            double bestCost = double.MaxValue;
            int bestCount = 0, bestSub = 0;
            long needed = MaxIterations;
            double eps2 = eps * eps;
            for (Iterations = 0; Iterations < Math.Min(needed, MaxIterations); ) {
                Iterations++;
                int[] smp = (sphereFromNormals && (Iterations & 1) == 1) ? sample2 : sample;
                for (int j = 0; j < smp.Length; ++j) {
                    int s;
                    do { s = rnd.Next(n); } while (Array.IndexOf(smp, s, 0, j) >= 0);
                    smp[j] = s;
                }
                bool known = true;
                if (Primitive == Primitives.Cylinder || Primitive == Primitives.Cone || smp == sample2)
                    for (int j = 0; j < smp.Length && known; ++j) known = normals[smp[j]] != Vector3d.Zero;
                Model cand;
                if (known == false || minimal_model(smp, out cand) == false)
                    continue;
                if (valid(cand) == false) {
                    if (exceeds_limits(cand)) RejectedByLimits++;
                    continue;
                }
                // no consistency test of the sample's own points: a rough candidate from noisy normals is
                // still a good start for the local optimization below
                double d;
                if (bestCount > 0) {
                    int sub = 0;
                    for (int i = 0; i < m; ++i)
                        if (is_inlier(cand, perm[i], out d)) sub++;
                    if (sub < bestSub - 2 * Math.Sqrt(bestSub) - 1)
                        continue;
                }
                double cost = 0;
                int cnt = 0;
                for (int i = 0; i < n && cost < bestCost; ++i) {
                    if (is_inlier(cand, i, out d)) {
                        cost += d * d; cnt++;
                    } else cost += eps2;
                }
                if (cost < bestCost) {
                    bestCost = cost; best = cand; bestCount = cnt;
                    // local optimization: least squares on (at most 2000 of) the inliers of the new best model,
                    // while that lowers the cost, so that nearly equal candidates end at the same model
                    for (int lo = 0; lo < (LocalOptimization ? 4 : 0); ++lo) {
                        bool[] inl = cap(inliers(best), 2000);
                        Model refined;
                        if (least_squares(best, inl, out refined) == false)
                            break;
                        int rc;
                        double rcost = msac_cost(refined, out rc);
                        if (!(rcost < bestCost * (1 - 1e-12)))
                            break;
                        bestCost = rcost; best = refined; bestCount = rc;
                    }
                    bestSub = 0;
                    for (int i = 0; i < m; ++i)
                        if (is_inlier(best, perm[i], out d)) bestSub++;
                    // the stopping rule assumes the larger (4-point) sample for mixed sphere sampling
                    double w = (double)bestCount / n;
                    double pk = Math.Pow(w, k);
                    if (pk >= 1 - 1e-12)
                        needed = Iterations;
                    else if (pk > 0) {
                        // log(1 - pk) rounds to 0 for pk < 1e-16 (few inliers in a large cloud): use -pk.
                        // Confidence >= 1 or NaN: never confident enough. Compared as doubles, a cast of
                        // +-infinity or of more than long.MaxValue is undefined (long.MinValue on .NET Framework)
                        double l1 = (pk < 1e-8) ? -pk : Math.Log(1 - pk);
                        double iters = Math.Ceiling(Math.Log(1 - Confidence) / l1);
                        if (iters < MaxIterations)
                            needed = MathUtil.ToLongSaturating(iters);
                    }
                }
            }
            return bestCount >= least_squares_size(Primitive);
        }

        // at most max of the set flags, evenly spread
        static bool[] cap(bool[] inl, int max)
        {
            int c = count(inl);
            if (c <= max)
                return inl;
            bool[] r = new bool[inl.Length];
            long seen = 0, kept = 0;
            for (int i = 0; i < inl.Length; ++i) {
                if (!inl[i]) continue;
                if ((seen++ * max) / c >= kept) { r[i] = true; kept++; }
            }
            return r;
        }


        double msac_cost(Model m, out int cnt)
        {
            double cost = 0, d;
            cnt = 0;
            for (int i = 0; i < Points.Length; ++i) {
                if (is_inlier(m, i, out d)) {
                    cost += d * d; cnt++;
                } else cost += eps * eps;
            }
            return cost;
        }


        bool minimal_model(int[] s, out Model m)
        {
            m = new Model();
            switch (Primitive) {
                case Primitives.Plane: {
                        Vector3d p0 = Points[s[0]], p1 = Points[s[1]], p2 = Points[s[2]];
                        Vector3d nn = (p1 - p0).Cross(p2 - p0);
                        if (nn.Length < MathUtil.ZeroTolerance * scale * scale) return false;
                        m = new Model(p0, nn.Normalized, 0);
                        return true;
                    }
                case Primitives.Sphere: {
                        if (s.Length == 2) {
                            // center: closest point of the two normal lines, radius: mean distance to it
                            Vector3d c2;
                            if (line_line(Points[s[0]], normals[s[0]], Points[s[1]], normals[s[1]], out c2) == false) return false;
                            m = new Model(c2, Vector3d.AxisZ, 0.5 * (Points[s[0]].Distance(c2) + Points[s[1]].Distance(c2)));
                            return true;
                        }
                        // 2 (p_i - p_0) . c = |p_i|^2 - |p_0|^2, relative to p_0 for accuracy
                        Vector3d p0 = Points[s[0]];
                        double[] A = new double[9], b = new double[3];
                        for (int i = 1; i < 4; ++i) {
                            Vector3d q = Points[s[i]] - p0;
                            A[3 * (i - 1)] = 2 * q.x; A[3 * (i - 1) + 1] = 2 * q.y; A[3 * (i - 1) + 2] = 2 * q.z;
                            b[i - 1] = q.LengthSquared;
                        }
                        double[] c;
                        if (solve(A, b, 3, out c) == false) return false;
                        Vector3d cc = new Vector3d(c[0], c[1], c[2]);
                        m = new Model(p0 + cc, Vector3d.AxisZ, cc.Length);
                        return true;
                    }
                case Primitives.Cylinder: {
                        Vector3d p1 = Points[s[0]], p2 = Points[s[1]], n1 = normals[s[0]], n2 = normals[s[1]];
                        Vector3d d = n1.Cross(n2);
                        if (d.Length < 1e-3) return false;
                        d.Normalize();
                        // closest points of the lines p1 + t n1 and p2 + u n2 (both orthogonal to d)
                        Vector3d c;
                        if (line_line(p1, n1, p2, n2, out c) == false) return false;
                        Vector3d w = p1 - c;
                        double r = (w - w.Dot(d) * d).Length;
                        m = new Model(c, d, r);
                        return true;
                    }
                default: {
                        // apex = intersection of the three tangent planes
                        double[] A = new double[9], b = new double[3];
                        for (int i = 0; i < 3; ++i) {
                            Vector3d nn = normals[s[i]];
                            A[3 * i] = nn.x; A[3 * i + 1] = nn.y; A[3 * i + 2] = nn.z;
                            b[i] = nn.Dot(Points[s[i]] - Points[s[0]]);
                        }
                        double[] x;
                        if (solve(A, b, 3, out x) == false) return false;
                        Vector3d apex = Points[s[0]] + new Vector3d(x[0], x[1], x[2]);
                        // the unit directions to the points lie on a circle around the axis
                        Vector3d u0 = unit(Points[s[0]] - apex), u1 = unit(Points[s[1]] - apex), u2 = unit(Points[s[2]] - apex);
                        Vector3d d = (u1 - u0).Cross(u2 - u0);
                        if (d.Length < MathUtil.ZeroTolerance) return false;
                        d.Normalize();
                        if (d.Dot(u0 + u1 + u2) < 0) d = -d;
                        double angle = (Math.Acos(MathUtil.Clamp(u0.Dot(d), -1, 1)) + Math.Acos(MathUtil.Clamp(u1.Dot(d), -1, 1))
                            + Math.Acos(MathUtil.Clamp(u2.Dot(d), -1, 1))) / 3;
                        m = new Model(apex, d, angle);
                        return true;
                    }
            }
        }


        // closed form estimate from the given points (no RANSAC)
        bool initial_estimate(bool[] inl, out Model m)
        {
            m = new Model();
            int n = Points.Length;
            switch (Primitive) {
                case Primitives.Plane:
                    return least_squares(m, inl, out m);
                case Primitives.Sphere: {
                        // Kasa: |p|^2 = 2 p.c + k, linear least squares relative to the centroid
                        Vector3d mean = centroid(inl);
                        double[] AtA = new double[16], Atb = new double[4];
                        for (int i = 0; i < n; ++i) {
                            if (!inl[i]) continue;
                            // (in units of the cloud's size: the columns 2q and 1 differ by the scale, which made the
                            // pivot test of solve reject the system for clouds smaller than about 1e-7)
                            Vector3d q = (Points[i] - mean) / scale;
                            double[] row = { 2 * q.x, 2 * q.y, 2 * q.z, 1 };
                            double rhs = q.LengthSquared;
                            for (int r = 0; r < 4; ++r) {
                                Atb[r] += row[r] * rhs;
                                for (int c = 0; c < 4; ++c) AtA[4 * r + c] += row[r] * row[c];
                            }
                        }
                        double[] x;
                        if (solve(AtA, Atb, 4, out x) == false) return false;
                        Vector3d cc = new Vector3d(x[0], x[1], x[2]);
                        double r2 = x[3] + cc.LengthSquared;
                        if (!(r2 > 0)) return false;
                        m = new Model(mean + scale * cc, Vector3d.AxisZ, scale * Math.Sqrt(r2));
                        return valid(m);
                    }
                case Primitives.Cylinder: {
                        // axis: the direction least present in the normals
                        double[] S = new double[9];
                        for (int i = 0; i < n; ++i) {
                            if (!inl[i]) continue;
                            add_outer(S, normals[i], normals[i]);
                        }
                        Vector3d d = smallest_eigenvector(S);
                        // circle fit (Kasa) in the plane orthogonal to the axis
                        Vector3d b1, b2;
                        Vector3d.MakePerpVectors(ref d, out b1, out b2);
                        Vector3d mean = centroid(inl);
                        double[] AtA = new double[9], Atb = new double[3];
                        for (int i = 0; i < n; ++i) {
                            if (!inl[i]) continue;
                            Vector3d q = (Points[i] - mean) / scale;
                            double x = q.Dot(b1), y = q.Dot(b2);
                            double[] row = { 2 * x, 2 * y, 1 };
                            double rhs = x * x + y * y;
                            for (int r = 0; r < 3; ++r) {
                                Atb[r] += row[r] * rhs;
                                for (int c = 0; c < 3; ++c) AtA[3 * r + c] += row[r] * row[c];
                            }
                        }
                        double[] sol;
                        if (solve(AtA, Atb, 3, out sol) == false) return false;
                        double r2 = sol[2] + sol[0] * sol[0] + sol[1] * sol[1];
                        if (!(r2 > 0)) return false;
                        m = new Model(mean + scale * (sol[0] * b1 + sol[1] * b2), d, scale * Math.Sqrt(r2));
                        return valid(m);
                    }
                default: {
                        // apex: least squares point on all tangent planes, sum n n^T (v - p) = 0
                        double[] S = new double[9], rhs = new double[3];
                        Vector3d mean = centroid(inl);
                        for (int i = 0; i < n; ++i) {
                            if (!inl[i]) continue;
                            Vector3d nn = normals[i];
                            add_outer(S, nn, nn);
                            double t = nn.Dot(Points[i] - mean);
                            rhs[0] += nn.x * t; rhs[1] += nn.y * t; rhs[2] += nn.z * t;
                        }
                        double[] x;
                        if (solve(S, rhs, 3, out x) == false) return false;
                        Vector3d apex = mean + new Vector3d(x[0], x[1], x[2]);
                        // axis: the unit directions from the apex have a constant component along it
                        Vector3d umean = Vector3d.Zero;
                        int cnt = 0;
                        for (int i = 0; i < n; ++i)
                            if (inl[i]) { umean += unit(Points[i] - apex); cnt++; }
                        umean /= cnt;
                        double[] C = new double[9];
                        for (int i = 0; i < n; ++i) {
                            if (!inl[i]) continue;
                            Vector3d u = unit(Points[i] - apex) - umean;
                            add_outer(C, u, u);
                        }
                        Vector3d d = smallest_eigenvector(C);
                        if (d.Dot(umean) < 0) d = -d;
                        double angle = Math.Acos(MathUtil.Clamp(umean.Dot(d), -1, 1));
                        m = new Model(apex, d, angle);
                        return valid(m);
                    }
            }
        }


        // least squares fit to the inliers, from the start model
        bool least_squares(Model start, bool[] inl, out Model m)
        {
            m = start;
            int cnt = count(inl);
            if (cnt < least_squares_size(Primitive))
                return false;
            if (Primitive == Primitives.Plane) {
                var pts = new List<Vector3d>(cnt);
                for (int i = 0; i < Points.Length; ++i)
                    if (inl[i]) pts.Add(Points[i]);
                var fit = new OrthogonalPlaneFit3(pts);
                if (fit.ResultValid == false) return false;
                Vector3d nn = fit.Normal.Normalized;
                if (start.d != Vector3d.Zero && nn.Dot(start.d) < 0) nn = -nn;
                m = new Model(fit.Origin, nn, 0);
                return true;
            }

            int[] idx = new int[cnt];
            for (int i = 0, j = 0; i < Points.Length; ++i)
                if (inl[i]) idx[j++] = i;
            Model result;
            if (levenberg_marquardt(start, idx, out result) == false || valid(result) == false)
                return false;
            m = result;
            return true;
        }


        // the model for parameters x around the base model (local parameterization, x = 0 is base). All parameters are
        // lengths: an axis tilt or a change of the cone angle is its length x divided by the size of the fitted points.
        // So the columns of the Jacobian have no unit; with angles as parameters they grew with the cloud against the
        // others, and a large cloud failed the pivot test of solve, a small one the floor of the damping. The size
        // is that of the fitted points, not of the whole cloud, where one far outlier would shrink those columns.
        Model local_model(Model b, Vector3d b1, Vector3d b2, double[] x, double size)
        {
            switch (Primitive) {
                case Primitives.Sphere:
                    return new Model(b.a + new Vector3d(x[0], x[1], x[2]), b.d, b.r + x[3]);
                case Primitives.Cylinder:
                    return new Model(b.a + x[0] * b1 + x[1] * b2, (b.d + (x[2] / size) * b1 + (x[3] / size) * b2).Normalized, b.r + x[4]);
                default:
                    return new Model(b.a + x[0] * b1 + x[1] * b2 + x[2] * b.d, (b.d + (x[3] / size) * b1 + (x[4] / size) * b2).Normalized, b.r + x[5] / size);
            }
        }

        static int parameter_count(Primitives p)
        {
            return (p == Primitives.Sphere) ? 4 : (p == Primitives.Cylinder) ? 5 : 6;
        }

        // Levenberg-Marquardt on the orthogonal distances, numerical Jacobian
        bool levenberg_marquardt(Model start, int[] idx, out Model result)
        {
            int np = parameter_count(Primitive);
            int m = idx.Length;
            // cylinders and cones are fitted in coordinates relative to one of the points: far from the origin, a
            // step of the axis or apex position would otherwise be lost in the rounding of the coordinates
            Vector3d origin = (Primitive == Primitives.Sphere) ? Vector3d.Zero : Points[idx[0]];
            Vector3d[] q = new Vector3d[m];
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int k = 0; k < m; ++k) { q[k] = Points[idx[k]] - origin; box.Contain(q[k]); }
            // the step of the numerical derivative: a sphere has no angle, its step follows the whole cloud
            double size = Math.Max(box.DiagonalLength, MathUtil.Epsilon);
            double h = ((Primitive == Primitives.Sphere) ? scale : size) * 1e-7;
            Model cur = new Model(start.a - origin, start.d, start.r);
            bool moved = false;
            double cost = 0;
            foreach (Vector3d p in q) { double d = distance(cur, p); cost += d * d; }
            double lambda = 1e-3;
            double[] r = new double[m];
            double[] J = new double[m * np];
            for (int iter = 0; iter < 100; ++iter) {
                Vector3d b1, b2;
                Vector3d.MakePerpVectors(ref cur.d, out b1, out b2);
                double[] zero = new double[np];
                for (int k = 0; k < m; ++k) r[k] = distance(cur, q[k]);
                for (int p = 0; p < np; ++p) {
                    double[] xp = new double[np], xm = new double[np];
                    xp[p] = h; xm[p] = -h;
                    Model mp = local_model(cur, b1, b2, xp, size), mm = local_model(cur, b1, b2, xm, size);
                    for (int k = 0; k < m; ++k)
                        J[k * np + p] = (distance(mp, q[k]) - distance(mm, q[k])) / (2 * h);
                }
                double[] JtJ = new double[np * np], Jtr = new double[np];
                for (int k = 0; k < m; ++k) {
                    for (int a = 0; a < np; ++a) {
                        double ja = J[k * np + a];
                        Jtr[a] += ja * r[k];
                        for (int c = 0; c < np; ++c) JtJ[a * np + c] += ja * J[k * np + c];
                    }
                }
                bool improved = false;
                for (int attempt = 0; attempt < 20; ++attempt) {
                    double[] A = (double[])JtJ.Clone();
                    double[] g = new double[np];
                    for (int a = 0; a < np; ++a) {
                        A[a * np + a] += lambda * Math.Max(JtJ[a * np + a], 1e-12);
                        g[a] = -Jtr[a];
                    }
                    double[] dx;
                    if (solve(A, g, np, out dx)) {
                        Model cand = local_model(cur, b1, b2, dx, size);
                        if (valid(new Model(cand.a + origin, cand.d, cand.r))) {
                            double c2 = 0;
                            foreach (Vector3d p in q) { double d = distance(cand, p); c2 += d * d; }
                            if (c2 < cost) {
                                double rel = (cost - c2) / Math.Max(cost, 1e-300);
                                cur = cand; cost = c2; moved = true;
                                lambda = Math.Max(lambda * 0.1, 1e-12);
                                improved = true;
                                if (rel < 1e-14) { result = new Model(cur.a + origin, cur.d, cur.r); return true; }
                                break;
                            }
                        }
                    }
                    lambda *= 10;
                }
                if (improved == false)
                    break;
            }
            result = moved ? new Model(cur.a + origin, cur.d, cur.r) : start;
            return true;
        }

        void set_outputs(Model m, bool[] inl)
        {
            fitted = m;
            IsInlier = inl;
            InlierCount = count(inl);
            double sum = 0, max = 0;
            double hmin = double.MaxValue, hmax = double.MinValue;
            Vector3d mean = Vector3d.Zero;
            for (int i = 0; i < Points.Length; ++i) {
                if (!inl[i]) continue;
                double d = distance(m, Points[i]);
                sum += d * d; max = Math.Max(max, Math.Abs(d));
                double h = (Points[i] - m.a).Dot(m.d);
                hmin = Math.Min(hmin, h); hmax = Math.Max(hmax, h);
                mean += Points[i];
            }
            if (InlierCount > 0) {
                RMSError = Math.Sqrt(sum / InlierCount);
                MaxError = max;
                mean /= InlierCount;
            }
            switch (Primitive) {
                case Primitives.Plane:
                    PlaneOrigin = mean;
                    Plane = new Plane3d(m.d, m.a);
                    break;
                case Primitives.Sphere:
                    SphereCenter = m.a; SphereRadius = m.r;
                    break;
                case Primitives.Cylinder:
                    Cylinder = new Cylinder3d(m.a + 0.5 * (hmin + hmax) * m.d, m.d, m.r, hmax - hmin);
                    break;
                default:
                    Cone = new Cone3d(m.a, m.d, m.r, hmax);
                    break;
            }
        }


        Vector3d centroid(bool[] inl)
        {
            Vector3d c = Vector3d.Zero;
            int cnt = 0;
            for (int i = 0; i < Points.Length; ++i)
                if (inl[i]) { c += Points[i]; cnt++; }
            return (cnt > 0) ? c / cnt : c;
        }

        static void add_outer(double[] S, Vector3d u, Vector3d v)
        {
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    S[3 * r + c] += u[r] * v[c];
        }

        static Vector3d smallest_eigenvector(double[] S)
        {
            var solver = new SymmetricEigenSolver(3, 4096);
            solver.Solve((double[])S.Clone(), SymmetricEigenSolver.SortType.Decreasing);
            return new Vector3d(solver.GetEigenvector(2)).Normalized;
        }

        // point closest to both lines p1 + t d1 and p2 + u d2 (midpoint of the closest points)
        static bool line_line(Vector3d p1, Vector3d d1, Vector3d p2, Vector3d d2, out Vector3d c)
        {
            c = Vector3d.Zero;
            Vector3d w = p1 - p2;
            double a = d1.Dot(d1), b = d1.Dot(d2), cc = d2.Dot(d2), d = d1.Dot(w), e = d2.Dot(w);
            double den = a * cc - b * b;
            if (Math.Abs(den) < 1e-12)
                return false;
            double t = (b * e - cc * d) / den, u = (a * e - b * d) / den;
            c = 0.5 * ((p1 + t * d1) + (p2 + u * d2));
            return true;
        }

        // Gaussian elimination with partial pivoting of the n x n system A x = b (row major)
        static bool solve(double[] A, double[] b, int n, out double[] x)
        {
            double[] M = (double[])A.Clone();
            x = (double[])b.Clone();
            double maxAbs = 0;
            foreach (double v in M) maxAbs = Math.Max(maxAbs, Math.Abs(v));
            if (!(maxAbs > 0))
                return false;
            for (int col = 0; col < n; ++col) {
                int piv = col;
                for (int r = col + 1; r < n; ++r)
                    if (Math.Abs(M[r * n + col]) > Math.Abs(M[piv * n + col])) piv = r;
                if (Math.Abs(M[piv * n + col]) <= 1e-14 * maxAbs)
                    return false;
                if (piv != col) {
                    for (int c = 0; c < n; ++c) { double t = M[col * n + c]; M[col * n + c] = M[piv * n + c]; M[piv * n + c] = t; }
                    double tb = x[col]; x[col] = x[piv]; x[piv] = tb;
                }
                for (int r = col + 1; r < n; ++r) {
                    double f = M[r * n + col] / M[col * n + col];
                    if (f == 0) continue;
                    for (int c = col; c < n; ++c) M[r * n + c] -= f * M[col * n + c];
                    x[r] -= f * x[col];
                }
            }
            for (int r = n - 1; r >= 0; --r) {
                double s = x[r];
                for (int c = r + 1; c < n; ++c) s -= M[r * n + c] * x[c];
                x[r] = s / M[r * n + r];
            }
            foreach (double v in x)
                if (double.IsNaN(v) || double.IsInfinity(v)) return false;
            return true;
        }


        // normal of the plane through the neighborhood nb (nb[0] is the point itself): PCA, then iteratively
        // reweighted with Cauchy weights of the distances to the plane (scale: median absolute distance), so
        // that a few outliers among the neighbors do not tilt it. Zero (unknown) if the weighted points are
        // not flat (smallest eigenvalue not well below the middle one), eg at outliers or creases.
        static Vector3d robust_normal(Vector3d[] nb)
        {
            int m = nb.Length;
            double[] w = new double[m];
            for (int j = 0; j < m; ++j) w[j] = 1;
            Vector3d normal = Vector3d.Zero, mean = Vector3d.Zero;
            double[] evals = null;
            for (int iter = 0; iter < 5; ++iter) {
                double wsum = 0;
                mean = Vector3d.Zero;
                for (int j = 0; j < m; ++j) { mean += w[j] * nb[j]; wsum += w[j]; }
                mean /= wsum;
                double[] C = new double[9];
                for (int j = 0; j < m; ++j) {
                    Vector3d q = nb[j] - mean;
                    add_outer(C, w[j] * q, q);
                }
                var solver = new SymmetricEigenSolver(3, 4096);
                solver.Solve(C, SymmetricEigenSolver.SortType.Decreasing);
                normal = new Vector3d(solver.GetEigenvector(2)).Normalized;
                evals = solver.GetEigenvalues();
                double[] r = new double[m];
                for (int j = 0; j < m; ++j) r[j] = Math.Abs((nb[j] - mean).Dot(normal));
                double[] sorted = (double[])r.Clone();
                Array.Sort(sorted);
                double extent = Math.Sqrt(Math.Max(evals[0], 0));
                double sigma = Math.Max(1.4826 * sorted[m / 2], 1e-6 * extent);
                if (!(sigma > 0)) break;
                for (int j = 0; j < m; ++j) {
                    double u = r[j] / sigma;
                    w[j] = 1.0 / (1.0 + u * u);
                }
            }
            if (evals == null || !(evals[2] < 0.25 * evals[1]))
                return Vector3d.Zero;
            return normal;
        }

        // unoriented normals by robust PCA of the k nearest points (uniform grid search)
        static Vector3d[] estimate_normals(Vector3d[] pts, int k)
        {
            int n = pts.Length;
            k = Math.Min(k, n - 1);
            AxisAlignedBox3d box = BoundsUtil.Bounds(pts);
            double cell = Math.Max(box.MaxDim / Math.Max(1, Math.Pow(n / 4.0, 1.0 / 3.0)), MathUtil.Epsilon);
            var grid = new Dictionary<Vector3i, List<int>>();
            Func<Vector3d, Vector3i> key = (p) => new Vector3i(MathUtil.FloorToIntSaturating((p.x - box.Min.x) / cell),
                MathUtil.FloorToIntSaturating((p.y - box.Min.y) / cell), MathUtil.FloorToIntSaturating((p.z - box.Min.z) / cell));
            for (int i = 0; i < n; ++i) {
                Vector3i kk = key(pts[i]);
                List<int> list;
                if (grid.TryGetValue(kk, out list) == false) grid[kk] = list = new List<int>();
                list.Add(i);
            }
            int maxRing = MathUtil.ToIntSaturating(Math.Ceiling(box.MaxDim / cell)) + 1;
            Vector3d[] result = new Vector3d[n];
            gParallel.ForEach(Interval1i.Range(n), (i) => {
                Vector3i c = key(pts[i]);
                var cand = new List<KeyValuePair<double, int>>();
                for (int ring = 0; ring <= maxRing; ++ring) {
                    for (int x = -ring; x <= ring; ++x)
                        for (int y = -ring; y <= ring; ++y)
                            for (int z = -ring; z <= ring; ++z) {
                                if (Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z))) != ring) continue;
                                List<int> list;
                                if (grid.TryGetValue(new Vector3i(c.x + x, c.y + y, c.z + z), out list) == false) continue;
                                foreach (int j in list)
                                    if (j != i) cand.Add(new KeyValuePair<double, int>(pts[j].DistanceSquared(pts[i]), j));
                            }
                    // every point outside the searched rings is farther than ring * cell
                    if (cand.Count >= k) {
                        cand.Sort((a, b) => a.Key.CompareTo(b.Key));
                        if (cand[k - 1].Key <= (ring * cell) * (ring * cell)) break;
                    }
                }
                cand.Sort((a, b) => a.Key.CompareTo(b.Key));
                int m = Math.Min(k, cand.Count);
                Vector3d[] nb = new Vector3d[m + 1];
                nb[0] = pts[i];
                for (int j = 0; j < m; ++j) nb[j + 1] = pts[cand[j].Value];
                result[i] = robust_normal(nb);
            });
            return result;
        }
    }
}
