// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;

// TerrainSafetyLines: the Guaranteed mode, its certificate mesh and the upper bounds of the distance along the surface
namespace gs
{
    public partial class TerrainSafetyLines
    {
        // the most seeds a pass of certify makes (one per step of the densified source lines and per source point; a seed whose triangle is not
        // found is skipped), set before the first pass
        double seedBound;
        /// <summary> (tests) build the certificate's AABB tree in every pass, as before #2068: the tree is the same in every pass and is built once </summary>
        internal bool RebuildCertifyTreePerPassForTests;
        /// <summary> (tests, measurements) the certificate on RefinedTerrain, as before #2068; and the mesh it ran on and the time of building M </summary>
        internal bool CertifyOnRefinedTerrainForTests;
        /// <summary> (tests) a smaller radius of the certificate mesh, so that it does not cover the lines: their points get no bound (+infinity) </summary>
        internal double CertificateMeshRadiusForTests;
        /// <summary> (tests) no second run on the refined terrain where the certificate mesh did not certify </summary>
        internal bool SkipRefinedTerrainFallbackForTests;
        internal DMesh3 CertificateMesh;
        internal double CertificateMeshMilliseconds;

        // The certificate mesh M (#2068): the triangles of Terrain within radius (3D) of the sources, each triangulated in its own plane: its edges
        // divided uniformly into ceil(len / h) parts (Lerp from the lower vertex id, so both triangles of an edge get the same points, bit for
        // bit), a triangular lattice of spacing h inside (points at least h / 2 from the edges), constrained Delaunay of that ring and those
        // points (exact predicates, deterministic). M is a conforming subdivision of those triangles of Terrain: every point lies on its terrain
        // triangle (up to the rounding of Lerp and of the lift a + x e1 + y e2, as the Steiner points of certify), shared edges have the same
        // vertices, and each CDT stays inside its ring. So M is the same surface as Terrain and RefinedTerrain there, and the argument of
        // certify holds on it unchanged: a graph edge is a segment inside one convex triangle of M, a path on the surface; the seed's closest
        // point and a line point's location are points of the same surface (see certify and docs: issue #2068, the proof note). Triangles
        // farther than radius cannot hold a node within certify's cutoff (U is at least the 3D distance), so they are left out: fewer paths, an
        // upper bound still. Null (the certificate then runs on RefinedTerrain) where a triangle of Terrain is degenerate or its CDT fails.
        // Under a scaling by 2^k every step scales exactly (the counts ceil(len / h), the unit frame, the lattice in units of h, the exact CDT)
        DMesh3 build_certificate_mesh(double h, double radius)
        {
            try {
                return build_certificate_mesh_or_throw(h, radius);
            } catch (Exception e) when (e is ArgumentException || e is InvalidOperationException || e is CertificateMeshException) {
                return null;
            }
        }
        sealed class CertificateMeshException : Exception { public CertificateMeshException(string m) : base(m) { } }

        DMesh3 build_certificate_mesh_or_throw(double h, double radius)
        {
            DMesh3 T0 = Terrain;
            var M = DMesh3.WithoutNormals();
            var vmap = new Dictionary<int, int>();
            var emap = new Dictionary<int, int[]>();
            Func<int, int> vert = (v) => { int id; if (!vmap.TryGetValue(v, out id)) { id = M.AppendVertex(T0.GetVertex(v)); vmap[v] = id; } return id; };
            Func<int, int[]> edgePoints = (e) => {
                int[] pts;
                if (emap.TryGetValue(e, out pts)) return pts;
                Index2i ev = T0.GetEdgeV(e);
                int u = Math.Min(ev.a, ev.b), w = Math.Max(ev.a, ev.b);
                Vector3d A = T0.GetVertex(u), B = T0.GetVertex(w);
                int n = Math.Max(1, MathUtil.ToIntSaturating(Math.Ceiling(A.Distance(B) / h)));
                pts = new int[n + 1];
                pts[0] = vert(u); pts[n] = vert(w);
                for (int i = 1; i < n; ++i) pts[i] = M.AppendVertex(Vector3d.Lerp(A, B, (double)i / n));
                emap[e] = pts;
                return pts;
            };
            // the terrain triangles within radius: a box query per source piece (near_triangles), not every triangle against every source
            List<int> near = near_triangles(T0, new DMeshAABBTree3(T0, true), radius);
            // whole terrain triangles are meshed at spacing h: a terrain of large triangles (a few big flat ones) or of long thin ones would give far
            // more triangles than the refined terrain, which is split near the sources only; then the certificate runs on the refined terrain.
            // The estimate per triangle: a triangulation of nb boundary and ni inner points has 2 ni + nb - 2 triangles; nb = the sum of ceil(len / h)
            // over the edges, ni = the lattice points (one per 0.866 h^2) in the triangle inset by h/2, which is the triangle scaled by
            // (1 - h / (2 r)), r its inradius. A thin triangle (a needle) has no inner points but many boundary points: they count
            CertificateLatticeCandidates = 0;
            double estimate = 0;
            foreach (int t in near) {
                Index3i tv = T0.GetTriangle(t);
                Vector3d a = T0.GetVertex(tv.a), b = T0.GetVertex(tv.b), c = T0.GetVertex(tv.c);
                double lab = a.Distance(b), lbc = b.Distance(c), lca = c.Distance(a), area = T0.GetTriArea(t);
                double r = 2 * area / (lab + lbc + lca), f = r > 0 ? Math.Max(0, 1 - h / (2 * r)) : 0;      // (a degenerate triangle: no inner points)
                estimate += 2 * f * f * (area / h) / h / 0.8660254037844386 + Math.Ceiling(lab / h) + Math.Ceiling(lbc / h) + Math.Ceiling(lca / h);
            }
            if (!(estimate <= RefinedTerrain.TriangleCount)) return null;
            foreach (int t in near) {
                Index3i tv = T0.GetTriangle(t);
                Vector3d a = T0.GetVertex(tv.a), b = T0.GetVertex(tv.b), c = T0.GetVertex(tv.c);
                // (a degenerate terrain triangle is left out: fewer paths, a bound still; a line point on it lies on its edges, the edges of its
                // neighbours, or gets no bound)
                double lab = (b - a).Length, lac = (c - a).Length;
                if (!((b - a).Cross(c - a).Length > 1e-12 * lab * lac)) continue;
                // the boundary, counterclockwise a -> b -> c, as global ids
                var ring = new List<int>();
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k) {
                    int v0 = vs[k], v1 = vs[(k + 1) % 3];
                    int e = T0.FindEdge(v0, v1);
                    int[] pts = edgePoints(e);
                    bool forward = Math.Min(v0, v1) == v0;
                    for (int i = 0; i < pts.Length - 1; ++i) ring.Add(forward ? pts[i] : pts[pts.Length - 1 - i]);
                }
                // (the unit frame by exact divisions, not Normalized, whose absolute epsilon would fail at small scales)
                Vector3d e1 = (b - a) / lab, o = (c - a) - (c - a).Dot(e1) * e1;
                Vector3d e2 = o / o.Length;
                Func<Vector3d, Vector2d> to2 = (P) => new Vector2d((P - a).Dot(e1), (P - a).Dot(e2));
                var input = new ConstrainedMesh2Input();
                var ids = new List<int>();
                foreach (int g in ring) { input.Points.Add(to2(M.GetVertex(g))); ids.Add(g); }
                input.Rings.Add(new Mesh2Ring(Enumerable.Range(0, ring.Count).ToArray(), false, 1));
                Vector2d A2 = to2(a), B2 = to2(b), C2 = to2(c);
                foreach (Vector2d P in certificate_lattice(A2, B2, C2, h, ref CertificateLatticeCandidates)) {
                    input.Points.Add(P);
                    ids.Add(M.AppendVertex(a + P.x * e1 + P.y * e2));
                }
                var res = new ConstrainedDelaunayMesh2().Compute(input);
                if (res.Status != Triangulation2Status.Success) throw new CertificateMeshException("certificate mesh: " + res.FailureDetail);
                var cm = res.Mesh;
                var outToGlobal = new int[cm.Vertices.Count];
                for (int k = 0; k < outToGlobal.Length; ++k) outToGlobal[k] = -1;
                for (int k = 0; k < cm.InputCount; ++k) outToGlobal[cm.InputToVertex[k]] = ids[k];
                foreach (Index3i ct in cm.Triangles) {
                    if (outToGlobal[ct.a] < 0 || outToGlobal[ct.b] < 0 || outToGlobal[ct.c] < 0) throw new CertificateMeshException("certificate mesh: a new vertex");
                    if (M.AppendTriangle(outToGlobal[ct.a], outToGlobal[ct.b], outToGlobal[ct.c]) < 0) throw new CertificateMeshException("certificate mesh: a triangle not appended");
                }
            }
            if (M.TriangleCount == 0) throw new CertificateMeshException("certificate mesh: no terrain triangle within reach");
            return M;
        }
        // the lattice points of spacing h (rows 0.866 h apart, odd rows shifted by h / 2) inside the triangle A2 = 0, B2 on the x axis up to
        // rounding, C2.y > 0, at least h / 2 from its edges, in the order of the rows. Each row is clipped to the triangle's x-interval at its
        // height: a scan of the bounding box visited about (bounding box / area) more candidates on a needle. The inside test and the margin
        // decide, so the points are those of the scan of the bounding box (any C2.x: obtuse at A2 or at B2 too); the index of slack on each
        // side is defensive (an accepted point lies at least h/2 from every edge, far more than the rounding of the interval). Long indices
        // (no wrap). candidates counts the lattice points tested (tests)
        internal static List<Vector2d> certificate_lattice(Vector2d A2, Vector2d B2, Vector2d C2, double h, ref long candidates)
        {
            var points = new List<Vector2d>();
            Func<Vector2d, Vector2d, Vector2d, double> dline = (P, U, W) => { Vector2d d = W - U; return Math.Abs(d.x * (P.y - U.y) - d.y * (P.x - U.x)) / d.Length; };
            double ymax = C2.y, dy = h * 0.8660254037844386;
            for (long j = 1; j * dy < ymax; ++j) {
                double y = j * dy, off = (j % 2 == 1) ? 0.5 * h : 0;
                double xl = C2.x * (y / C2.y), xr = B2.x + (C2.x - B2.x) * (y / C2.y);
                long i0 = (long)Math.Floor((Math.Min(xl, xr) - off) / h) - 1, i1 = (long)Math.Ceiling((Math.Max(xl, xr) - off) / h) + 1;
                for (long i = i0; i <= i1; ++i) {
                    ++candidates;
                    var P = new Vector2d(i * h + off, y);
                    double s1 = (B2 - A2).Perp.Dot(P - A2), s2 = (C2 - B2).Perp.Dot(P - B2), s3 = (A2 - C2).Perp.Dot(P - C2);
                    bool inside = (s1 <= 0 && s2 <= 0 && s3 <= 0) || (s1 >= 0 && s2 >= 0 && s3 >= 0);
                    if (!inside) continue;
                    if (dline(P, A2, B2) < 0.5 * h || dline(P, B2, C2) < 0.5 * h || dline(P, C2, A2) < 0.5 * h) continue;
                    points.Add(P);
                }
            }
            return points;
        }
        /// <summary> (tests) the lattice points the last certificate mesh build tested (its work on the insides of the triangles) </summary>
        internal long CertificateLatticeCandidates;
        /// <summary> (tests) the triangles within reach of the certificate's passes, the T of relaxation_bound, of the last Compute </summary>
        internal int ReachableTriangles;

        /// <summary>
        /// the longest chord of a circle of radius d whose sagitta (the distance of its middle inside the circle) is at most tol,
        /// and at most d: 2 sqrt(tol (2 d - tol)) below d, d from tol = d on (+infinity: d); the edge length the Horizontal mode refines to
        /// </summary>
        internal static double MaxChordLength(double d, double tol)
        {
            if (!(tol < d)) return d;
            // in units of d: no underflow or overflow of tol (2 d - tol) at extreme scales, and exact under a scaling by 2^k
            double t = tol / d;
            return d * Math.Min(2 * Math.Sqrt(t * (2 - t)), 1);
        }

        bool compute_guaranteed()
        {
            build_segments();
            if (segments.Count == 0) return fail(Statuses.InvalidInput, "no sources");
            if (positive_finite(tol) == false) return fail(Statuses.InvalidInput, "Tolerance must be positive and finite (Guaranteed)");
            if (!(excessTol > 0)) return fail(Statuses.InvalidInput, "ExcessTolerance must be positive (Guaranteed)");
            if (!(MaxCertifyRelaxations >= 0)) return fail(Statuses.InvalidInput, "MaxCertifyRelaxations must not be NaN or negative (Guaranteed)");
            // as Horizontal, with the 3D distance (a lower bound of the distance along the terrain); the
            // chords between the line points lie at most Tolerance inside the level, so outside SafetyDistance
            // (the exact chord length, #2028: the first-order sqrt(8 level tol) let them dip below it)
            double level = SafetyDistance + tol;
            // (a sagitta 1e-6 Tolerances short of the Tolerance: the chords of the full length reach the level - Tolerance = SafetyDistance
            // exactly, and the rounding of the line points must not put a correct line inside it, which the guard below refuses)
            double maxLength = MaxChordLength(level, tol * (1 - 1e-6));
            if (has_outliers(level))
                return false;
            if (refinement_too_large(level, maxLength))
                return false;
            if (!(source_steps(0.25 * maxLength) <= MaxCertifySteps))
                return fail(Statuses.TooLarge, "the certificate would need more than MaxCertifySteps steps along the sources");
            MinLineDistance = double.MaxValue;
            RefinedTerrain = refine_near_sources(maxLength, level, reach3d: true, marginRule: true, longestFirst: !RefineInQueueOrder);
            Func<Vector3d, double> field = (p) => Math.Min(distance_3d(p, 2 * level), 2 * level) - level;
            var iso = new MeshIsoCurves(RefinedTerrain, field) {
                RootMode = MeshIsoCurves.RootfindingModes.Bisection, RootModeSteps = 40, WantGraphEdgeInfo = true
            };
            iso.Compute();
            drop_touching_edges(iso, field);
            chain_graph(iso.Graph);
            // (only now are the lines known)
            if (!(certify_samples() <= MaxCertifySteps)) {
                clear_outputs();
                return fail(Statuses.TooLarge, "the certificate would need more than MaxCertifySteps samples along the lines");
            }
            // safe side, for the whole line: the smallest 3D distance of its segments to the sources (exact)
            foreach (var line in Lines)
                for (int i = 0; i + 1 < line.Count; ++i)
                    MinLineDistance = Math.Min(MinLineDistance, segment_distance_3d(line[i], line[i + 1], 2 * level));
            // the safe side is the promise of this mode, also without the certificate: a line inside SafetyDistance is refused,
            // whatever RequireCertified says (the refinement makes it unreachable, #2037; this guards the invariant). The lines
            // stay, for inspection
            if (!(MinLineDistance >= SafetyDistance)) {
                set_nothing_bounded();
                string cause = unsplitEdges.Count > 0
                    ? ": " + unsplitEdges.Count + " terrain edge(s) near the sources could not be split (" + format_unsplit_reasons() + ")"
                    : ": the safe side of Guaranteed mode does not hold (an internal error)";
                return fail(Statuses.NotCertified, "a line lies inside SafetyDistance (MinLineDistance " + MinLineDistance.ToString("R", CultureInfo.InvariantCulture)
                    + " < " + SafetyDistance.ToString("R", CultureInfo.InvariantCulture) + ")" + cause);
            }
            if (unsplitEdges.Count > 0 && safe_part_violates_distance(RefinedTerrain, maxLength, field, SafetyDistance, in3d: true)) {
                set_nothing_bounded();
                return fail(Statuses.NotCertified, "the safety distance cannot be kept (a contour near the sources may be missed): "
                    + unsplitEdges.Count + " terrain edge(s) near the sources could not be split (" + format_unsplit_reasons() + ")");
            }
            // excess: upper bounds of the distance along the terrain, for the whole lines. The graph paths
            // zigzag (eg 0.4 m too long on flat ground with 3 points per edge, where the line lies 0.01 m
            // beyond the distance): more points per edge while not certified
            // the graph has MaxVertexID + MaxEdgeID * S nodes: counted in double (the int sum overflowed for a large SteinerPoints and threw,
            // Failed instead of TooLarge, #1786); a doubling that would exceed MaxCertifySteps nodes is not made
            // the certificate's graph runs on a well-shaped subdivision of the terrain near the sources (#2068), not on RefinedTerrain:
            // the same surface (see build_certificate_mesh), so its paths bound the same distance; R is made of slivers on steep
            // terrain (3.0M triangles at slope 100, a median smallest angle of 4.6 degrees), whose graph needed many more points and passes
            var swM = System.Diagnostics.Stopwatch.StartNew();
            DMesh3 certMesh = CertifyOnRefinedTerrainForTests ? null : build_certificate_mesh(maxLength, CertificateMeshRadiusForTests > 0 ? CertificateMeshRadiusForTests : SafetyDistance + 2 * excessTol + 2 * maxLength);
            CertificateMeshMilliseconds = swM.Elapsed.TotalMilliseconds;
            CertificateMesh = certMesh ?? RefinedTerrain;
            certMesh = CertificateMesh;
            Func<int, bool> fits = (S) => (double)certMesh.MaxVertexID + (double)certMesh.MaxEdgeID * S <= certify_steps_limit;
            int S0 = Math.Max(1, SteinerPoints);
            if (!fits(S0)) {
                clear_outputs();
                return fail(Statuses.TooLarge, "SteinerPoints " + S0 + " would give more than MaxCertifySteps graph nodes");
            }
            // the work of the passes is bounded too (#2044, #2068): a pass, the first one included, is not made when the relaxations so far plus the
            // most it can make (relaxation_bound) would exceed MaxCertifyRelaxations; the result then stays uncertified (Success, or NotCertified
            // with RequireCertified). Without a first pass nothing is bounded: every line point uncertified, the excess +infinity
            CertifyRelaxations = 0; CertifyBudgetExhausted = false;
            // (an empty polyline counts one seed it does not make: an over-count, safe for a bound)
            seedBound = source_steps(0.25 * maxLength) + (polyLines != null ? polyLines.Count : 0) + SourcePoints.Count;
            // the passes on one mesh (the budget counts the relaxations of every mesh the certificate ran on)
            // (a second mesh whose first pass the budget does not allow keeps the result of the first mesh)
            var mMaxByS = new Dictionary<int, double>();
            var mUncertByS = new Dictionary<int, int>();
            Action<DMesh3, bool> run = (mesh, second) => {
                Func<int, bool> fitsMesh = (S) => (double)mesh.MaxVertexID + (double)mesh.MaxEdgeID * S <= certify_steps_limit;
                // (one tree for every pass and for the count of the triangles a pass can reach: it depends on the mesh only)
                var tree = new DMeshAABBTree3(mesh, true);
                int reach = reachable_triangles(mesh, tree, SafetyDistance + 2 * excessTol + maxLength);
                int reachBefore = ReachableTriangles;
                ReachableTriangles = reach;
                if (!(CertifyRelaxations + relaxation_bound(S0) <= MaxCertifyRelaxations)) {
                    CertifyBudgetExhausted = true;
                    if (second) ReachableTriangles = reachBefore;
                    else set_nothing_bounded();
                    return;
                }
                CertificateMesh = mesh;
                for (int S = S0; ; S *= 2) {
                    certify(mesh, maxLength, S, RebuildCertifyTreePerPassForTests ? new DMeshAABBTree3(mesh, true) : tree);
                    if (!second) { mMaxByS[S] = MaxExcess; mUncertByS[S] = UncertifiedSegments; }
                    if (Certified || 2L * S > MaxSteinerPoints || !fitsMesh(2 * S)) break;
                    // Heuristic (#2101): on steep terrain RefinedTerrain has slivers and is already worse than M at the
                    // same Steiner density (e.g. slope 30 at S=3: 0.294 vs 0.188); stop doubling the fallback instead of
                    // spending S=6,12 on a sliver graph whose result will be discarded. Do not stop while M's MaxExcess
                    // at S is +Infinity (clamped at cutoff): the comparison says nothing there even if R has slightly
                    // more uncertified segments at S.
                    if (second && mMaxByS.TryGetValue(S, out double mMaxAtS)
                        && MathUtil.IsFinite(mMaxAtS)
                        && !(MaxExcess < mMaxAtS) && UncertifiedSegments >= mUncertByS[S]) break;
                    if (!(CertifyRelaxations + relaxation_bound(2 * S) <= MaxCertifyRelaxations)) { CertifyBudgetExhausted = true; break; }
                }
            };
            run(certMesh, false);
            // the certificate mesh can certify less than the refined terrain at a tight ExcessTolerance (its triangles are larger where the
            // refined terrain is split near the sources: a coarser graph at the same points per edge): if M did not certify and the budget did
            // not stop it, the certificate runs again on the refined terrain, and that result is reported (#2068)
            // R's result replaces M's only if it is certified or better (fewer uncertified segments, or as many and a lower MaxExcess): a budget
            // can stop R's doubling below the points M reached, and its coarser result must not replace a better one
            bool secondRunStopped = false;
            // (where the refined terrain's graph would exceed MaxCertifySteps nodes the second run is not made: RefinedTerrainRunSkippedForSize)
            bool secondRunWanted = !Certified && !CertifyBudgetExhausted && !ReferenceEquals(certMesh, RefinedTerrain) && !SkipRefinedTerrainFallbackForTests;
            bool secondRunFits = (double)RefinedTerrain.MaxVertexID + (double)RefinedTerrain.MaxEdgeID * S0 <= certify_steps_limit;
            RefinedTerrainRunSkippedForSize = secondRunWanted && !secondRunFits;
            if (secondRunWanted && secondRunFits) {
                var mExcess = Excess.Select(e => e.ToList()).ToList();
                double mMax = MaxExcess;
                int mUncertified = UncertifiedSegments, mUsed = UsedSteinerPoints, mReach = ReachableTriangles;
                run(RefinedTerrain, true);
                secondRunStopped = CertifyBudgetExhausted;
                if (!Certified && ReferenceEquals(CertificateMesh, RefinedTerrain)
                    && !(UncertifiedSegments < mUncertified || (UncertifiedSegments == mUncertified && MaxExcess < mMax))) {
                    Excess.Clear(); Excess.AddRange(mExcess);
                    MaxExcess = mMax; UncertifiedSegments = mUncertified; UsedSteinerPoints = mUsed; ReachableTriangles = mReach;
                    CertificateMesh = certMesh;
                }
            }
            // (MinLineDistance >= SafetyDistance here: the guard above)
            if (Certified == false && RequireCertified)
                fail(Statuses.NotCertified, "a line point is not certified (RequireCertified): MaxExcess " + MaxExcess + " above ExcessTolerance"
                    + (secondRunStopped ? " (the certificate's work budget stopped its second run, on the refined terrain)"
                    : RefinedTerrainRunSkippedForSize ? " (the refined terrain's graph would exceed MaxCertifySteps nodes, so the certificate did not run a second time on it)"
                    : CertifyBudgetExhausted ? (UsedSteinerPoints == 0 ? " (the certificate's work budget would be exceeded by its first pass)"
                        : " (the certificate's work budget ran out at SteinerPoints " + UsedSteinerPoints + ")") : ""));
            return Certified || RequireCertified == false;
        }

        // (nothing is bounded: every line point uncertified, the excess unknown)
        void set_nothing_bounded()
        {
            Excess.Clear();
            foreach (var line in Lines) Excess.Add(Enumerable.Repeat(double.PositiveInfinity, line.Count).ToList());
            MaxExcess = double.PositiveInfinity;
            UncertifiedSegments = Lines.Sum(l => Math.Max(0, l.Count - 1));
        }

        // the most relaxations a pass of certify with S points per edge makes: a node is settled once and relaxes the 3 + 3 S nodes of each
        // triangle it lies on. A settled node has U <= cutoff, and U is at least its 3D distance to a source sample (a straight path from it),
        // so it lies on a triangle within 3D distance cutoff of the sources (ReachableTriangles, T). Their vertices lie on at most 3 T of them, the S
        // points of an edge on its (at most 2) triangles, at most 3 T S in all: 9 T (1 + S)^2, and the seeds, 3 (1 + S) each (at most
        // seedBound: the same points for every S)
        internal double relaxation_bound(int S)
        {
            return 9.0 * ReachableTriangles * (1.0 + S) * (1.0 + S) + 3.0 * (1.0 + S) * seedBound;
        }

        // the triangles of m within 3D distance cutoff of the source segments and points, counted once each: a box query per source in the tree,
        // then the exact distance in a frame centred on the source (no cancellation at large coordinates), with a margin of 1e-6 of the cutoff
        // and the segment's length: it only absorbs rounding (of the distance and of the pieces below) and only counts more; the count bounds
        // the work budget, not the certificate. A segment is queried in pieces of at most cutoff: the box of a long diagonal segment covers
        // about its length squared of terrain
        int reachable_triangles(DMesh3 m, DMeshAABBTree3 tree, double cutoff)
        {
            return near_triangles(m, tree, cutoff).Count;
        }

        // the triangles of m within 3D distance cutoff of the sources (see reachable_triangles), in ascending order of their ids
        List<int> near_triangles(DMesh3 m, DMeshAABBTree3 tree, double cutoff)
        {
            var seen = new bool[m.MaxTriangleID];
            var ids = new List<int>();
            Action<Vector3d, Vector3d, double> visit = (p0, p1, r) => {
                var box = new AxisAlignedBox3d(p0); box.Contain(p1); box.Expand(r);
                var traversal = new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => b.Intersects(box),
                    NextTriangleF = (t) => {
                        if (seen[t]) return;
                        Index3i tv = m.GetTriangle(t);
                        var tri = new Triangle3d(m.GetVertex(tv.a) - p0, m.GetVertex(tv.b) - p0, m.GetVertex(tv.c) - p0);
                        double d;
                        if (p0 == p1) {
                            var dq = new DistPoint3Triangle3(Vector3d.Zero, tri);
                            dq.GetSquared();
                            d = dq.TriangleClosest.Length;
                        } else
                            d = new DistSegment3Triangle3(new Segment3d(Vector3d.Zero, p1 - p0), tri).Get();
                        if (d <= r) { seen[t] = true; ids.Add(t); }
                    }
                };
                tree.DoTraversal(traversal);
            };
            Action<Vector3d, Vector3d> segment = (a, b) => {
                double len = a.Distance(b), r = cutoff + 1e-6 * (cutoff + len);
                int n = (int)Math.Max(1, Math.Min(1 << 20, Math.Ceiling(len / cutoff)));
                for (int i = 0; i < n; ++i)
                    visit(i == 0 ? a : Vector3d.Lerp(a, b, (double)i / n), i + 1 == n ? b : Vector3d.Lerp(a, b, (double)(i + 1) / n), r);
            };
            double rp = cutoff + 1e-6 * cutoff;
            if (polyLines != null)
                foreach (var line in polyLines) {
                    for (int i = 0; i + 1 < line.Count; ++i) segment(line[i], line[i + 1]);
                    if (line.Count == 1) visit(line[0], line[0], rp);
                }
            foreach (Vector3d p in SourcePoints) visit(p, p, rp);
            ids.Sort();
            return ids;
        }

        // samples of one pass of certify along the lines
        double certify_samples()
        {
            double h = excessTol / 8, samples = 0;
            foreach (var line in Lines)
                for (int i = 0; i + 1 < line.Count; ++i)
                    samples += Math.Max(1, Math.Ceiling(line[i].Distance(line[i + 1]) / h));
            return samples;
        }

        // smallest 3D distance of the segment pq to the source segments (if below radius, else MaxValue)
        double segment_distance_3d(Vector3d p, Vector3d q, double radius)
        {
            Vector3d m = 0.5 * (p + q);
            double half = 0.5 * p.Distance(q);
            var near = segmentGrid.FindNearestInRadius(m.xy, radius + half + 0.5 * maxSegLength + MathUtil.Epsilon,
                (k) => segment_segment_distance(p, q, segments3[k].P0, segments3[k].P1));
            return (near.Key >= 0) ? near.Value : double.MaxValue;
        }

        // distance between the segments p1q1 and p2q2 (Ericson, Real-Time Collision Detection 5.1.9)
        static double segment_segment_distance(Vector3d p1, Vector3d q1, Vector3d p2, Vector3d q2)
        {
            Vector3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
            double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
            double s, t;
            if (a <= 1e-300 && e <= 1e-300) return p1.Distance(p2);
            if (a <= 1e-300) {
                s = 0; t = MathUtil.Clamp(f / e, 0, 1);
            } else {
                double c = d1.Dot(r);
                if (e <= 1e-300) {
                    t = 0; s = MathUtil.Clamp(-c / a, 0, 1);
                } else {
                    double b = d1.Dot(d2), denom = a * e - b * b;
                    s = (denom > 0) ? MathUtil.Clamp((b * f - c * e) / denom, 0, 1) : 0;
                    t = (b * s + f) / e;
                    if (t < 0) { t = 0; s = MathUtil.Clamp(-c / a, 0, 1); }
                    else if (t > 1) { t = 1; s = MathUtil.Clamp((b - c) / a, 0, 1); }
                }
            }
            return (p1 + s * d1).Distance(p2 + t * d2);
        }

        // Upper bounds of the distance along the mesh (the refined terrain, same surface): Dijkstra over the
        // vertices and SteinerPoints points on each edge, linked straight through each triangle (paths on
        // the surface), from the densified sources (straight to the nodes of the triangles they lie in).
        // Every line segment lies in one triangle; it is sampled every ExcessTolerance / 8, and between
        // samples a and b (distance h) the bound is (U(a) + U(b) + h) / 2 (the distance is 1-Lipschitz along
        // the surface), so the whole segment is certified.
        void certify(DMesh3 m, double maxLength, int S, DMeshAABBTree3 spatial)
        {
            const double MinNormal = 2.2250738585072014e-308; // 2^-1022
            // (Certified is set at the end: the allocations below can throw, see S26 in ROBUSTNESS_SWEEP.md)
            bool certified = true;
            Excess.Clear(); MaxExcess = 0; UncertifiedSegments = 0;
            UsedSteinerPoints = S;
            int V = m.MaxVertexID;
            int E = m.MaxEdgeID;
            int T = m.MaxTriangleID;
            int N = V + E * S;
            double cutoff = SafetyDistance + 2 * excessTol + maxLength;
            double cutoffUp = ExactInterval.Up(cutoff);
            var U = new double[N];
            for (int k = 0; k < N; ++k) U[k] = double.PositiveInfinity;

            // Cache vertex positions and lazily cache each touched edge's S contiguous Steiner positions,
            // edge-triangle adjacency, and each touched triangle's vertex/edge triples. Uses the exact same
            // Lerp formula as before so every node position and distance is bit-identical.
            var vpos = new Vector3d[V];
            foreach (int vid in m.VertexIndices()) vpos[vid] = m.GetVertex(vid);
            var fracs = new double[S];
            for (int k = 0; k < S; ++k) fracs[k] = (k + 1.0) / (S + 1);
            var edgeOff = new int[E];       // 0 = uncached, otherwise (offset + 1) into edgePos
            var edgeT = new Index2i[E];
            var edgeV = new Index2i[E];
            int edgePosCount = 0;
            int initCap = (int)Math.Min(Math.Max((long)S * 1024, (long)Math.Min(E, 4096) * S), Math.Max(1L, (long)N - V));
            var edgePos = new Vector3d[Math.Max(S, initCap)];
            var triV = new Index3i[T];
            var triE = new Index3i[T];
            var triCached = new bool[T];

            var pq = new IndexedMinHeap(N);
            long relaxations = 0;
            int nodesPerTri = 3 + 3 * S;

            // sources: the densified source lines, projected onto the terrain (+ their distance to it)
            var lines = new List<List<Vector3d>>();
            if (polyLines != null) lines.AddRange(polyLines);
            foreach (Vector3d p in SourcePoints) lines.Add(new List<Vector3d>() { p });
            foreach (var line in lines)
                for (int i = 0; i < line.Count; ++i) {
                    int steps = (i + 1 < line.Count) ? Math.Max(1, MathUtil.ToIntSaturating(Math.Ceiling(line[i].Distance(line[i + 1]) / (0.25 * maxLength)))) : 1;
                    for (int k = 0; k < steps; ++k) {
                        Vector3d s = (i + 1 < line.Count) ? Vector3d.Lerp(line[i], line[i + 1], (double)k / steps) : line[i];
                        // (the radius is a distance to the surface, the same on any subdivision of it: the closest point of the surface does not
                        // depend on its triangles, #2068; a source farther than maxLength from the terrain gets no seed, as before)
                        int tid = spatial.FindNearestTriangle(s, maxLength);
                        if (tid < 0) continue;
                        Vector3d sp = MeshQueries.TriangleDistance(m, tid, s).TriangleClosest;
                        double off = s.Distance(sp);
                        if (!triCached[tid])
                            cache_certify_tri(m, tid, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E, triV, triE, triCached);
                        relaxations += nodesPerTri;
                        Index3i tv = triV[tid], te = triE[tid];
                        for (int j = 0; j < 3; ++j) {
                            int q = tv[j];
                            double d = off + sp.Distance(vpos[q]);
                            if (d < U[q] && d <= cutoff) { U[q] = d; pq.EnqueueOrDecrease(q, d); }
                        }
                        for (int j = 0; j < 3; ++j) {
                            int e = te[j];
                            int qBase = V + e * S, pBase = edgeOff[e] - 1;
                            for (int r = 0; r < S; ++r) {
                                int q = qBase + r;
                                double d = off + sp.Distance(edgePos[pBase + r]);
                                if (d < U[q] && d <= cutoff) { U[q] = d; pq.EnqueueOrDecrease(q, d); }
                            }
                        }
                    }
                }
            var done = new bool[N];
            var incident = new List<int>();
            while (pq.Count > 0) {
                int id; double d;
                pq.TryDequeue(out id, out d);
                if (done[id] || d > U[id]) continue;
                done[id] = true;
                if (d > cutoff) break;
                double maxLim = cutoffUp - d;
                double maxLimUp = maxLim * 1.000000000001;
                double maxLim2 = maxLimUp * maxLimUp;
                if (id < V) {
                    Vector3d vp = vpos[id];
                    double px = vp.x, py = vp.y, pz = vp.z;
                    foreach (int t in m.VtxTrianglesItr(id)) {
                        if (!triCached[t])
                            cache_certify_tri(m, t, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E, triV, triE, triCached);
                        relaxations += nodesPerTri;
                        relax_certify_tri(t, V, S, d, px, py, pz, cutoff, maxLim2, MinNormal, U, vpos, edgeOff, edgePos, triV, triE, pq, -1, -1, -1);
                    }
                } else {
                    int rel = id - V;
                    int e = rel / S;
                    int eOff = edgeOff[e] - 1;
                    if (eOff < 0)
                        eOff = cache_certify_edge(m, e, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E);
                    Vector3d ep = edgePos[eOff + (rel - e * S)];
                    double px = ep.x, py = ep.y, pz = ep.z;
                    Index2i et = edgeT[e];
                    int t0 = et.a;
                    if (!triCached[t0])
                        cache_certify_tri(m, t0, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E, triV, triE, triCached);
                    relaxations += nodesPerTri;
                    relax_certify_tri(t0, V, S, d, px, py, pz, cutoff, maxLim2, MinNormal, U, vpos, edgeOff, edgePos, triV, triE, pq, -1, -1, -1);
                    int t1 = et.b;
                    if (t1 >= 0) {
                        if (!triCached[t1])
                            cache_certify_tri(m, t1, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E, triV, triE, triCached);
                        relaxations += nodesPerTri;
                        // t0 already relaxed edge e and its two endpoint vertices from the exact same (px, py, pz, d)
                        Index2i ev = edgeV[e];
                        relax_certify_tri(t1, V, S, d, px, py, pz, cutoff, maxLim2, MinNormal, U, vpos, edgeOff, edgePos, triV, triE, pq, e, ev.a, ev.b);
                    }
                }
            }
            // a point on the surface: through the triangle it lies in (and the one across the edge it lies on)
            Func<Vector3d, double> bound = (p) => {
                double best = double.PositiveInfinity;
                int tid = spatial.FindNearestTriangle(p);
                if (tid < 0) return best;
                // p must lie on that triangle (up to the rounding of the coordinates, as for the edges below): the straight |p q| is a path
                // on the surface only from a point of the triangle. A point off the mesh (a mesh that does not cover the line, #2068) has no
                // bound here (+infinity, uncertified), not a bound below its distance
                {
                    Index3i tv = m.GetTriangle(tid);
                    Vector3d ta = vpos[tv.a], tb = vpos[tv.b], tc = vpos[tv.c];
                    // (64 ulps of the coordinates, or of the triangle's size over the square of the sine of its smallest angle, whichever is larger:
                    // the closest point of a thin triangle is computed with that error, in its plane)
                    double sin2 = min_sine_squared(ta, tb, tc);
                    double size = Math.Max(ta.Distance(tb), Math.Max(tb.Distance(tc), tc.Distance(ta)));
                    double tol = Math.Max(Math.Max(ta.MaxAbs, Math.Max(tb.MaxAbs, tc.MaxAbs)), sin2 > 0 ? size / sin2 : double.PositiveInfinity) * 1.4210854715202004e-14;
                    // (the distance to the closest point: the squared distance of DistPoint3Triangle3 cancelled to about eps |p|^2 until #3898 for a point in
                    // the plane, 1e-8 here, far above the rounding of the coordinates)
                    var dq = new DistPoint3Triangle3(p, new Triangle3d(ta, tb, tc));
                    dq.GetSquared();
                    if (!(p.DistanceSquared(dq.TriangleClosest) <= tol * tol)) return best;
                }
                incident.Clear();
                incident.Add(tid);
                Index3i te0 = m.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i ev = m.GetEdgeV(te0[j]);
                    // on the edge up to rounding: 64 ulps of the edge's coordinates (2^-46 of their magnitude). Treating a point as off the
                    // edge is safe (the bound then goes through its own triangle only); treating it as on the edge when it is not lets a chord
                    // cut across the fold, below any path on the surface. The tolerance 1e-18 * (1 + |p|^2) was 5.7 mm at UTM coordinates
                    // and made the upper bound up to 7 mm too low there (#1786)
                    if (OnEdgeUpToRounding(vpos[ev.a], vpos[ev.b], p)) {
                        Index2i et = m.GetEdgeT(te0[j]);
                        int other = (et.a == tid) ? et.b : et.a;
                        if (other >= 0) incident.Add(other);
                    }
                }
                for (int ti = 0; ti < incident.Count; ++ti) {
                    int t = incident[ti];
                    if (!triCached[t])
                        cache_certify_tri(m, t, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E, triV, triE, triCached);
                    Index3i tv = triV[t], te = triE[t];
                    for (int j = 0; j < 3; ++j) {
                        int q = tv[j];
                        if (done[q]) best = Math.Min(best, U[q] + p.Distance(vpos[q]));
                    }
                    for (int j = 0; j < 3; ++j) {
                        int e = te[j];
                        int qBase = V + e * S, pBase = edgeOff[e] - 1;
                        for (int r = 0; r < S; ++r) {
                            int q = qBase + r;
                            if (done[q]) best = Math.Min(best, U[q] + p.Distance(edgePos[pBase + r]));
                        }
                    }
                }
                return (best <= cutoff) ? best : double.PositiveInfinity;
            };
            double h = excessTol / 8;
            foreach (var line in Lines) {
                var ex = new List<double>(line.Count);
                double prev = bound(line[0]);
                ex.Add(prev - SafetyDistance);
                for (int i = 0; i + 1 < line.Count; ++i) {
                    int n = Math.Max(1, MathUtil.ToIntSaturating(Math.Ceiling(line[i].Distance(line[i + 1]) / h)));
                    double step = line[i].Distance(line[i + 1]) / n;
                    double segMax = 0;
                    for (int k = 1; k <= n; ++k) {
                        double next = bound(Vector3d.Lerp(line[i], line[i + 1], (double)k / n));
                        segMax = Math.Max(segMax, 0.5 * (prev + next + step) - SafetyDistance);
                        prev = next;
                    }
                    ex.Add(prev - SafetyDistance);
                    MaxExcess = Math.Max(MaxExcess, segMax);
                    if (!(segMax <= excessTol)) {
                        UncertifiedSegments++;
                        certified = false;
                    }
                }
                Excess.Add(ex);
            }
            Certified = certified;
            CertifyRelaxations += relaxations;
        }

        static int cache_certify_edge(DMesh3 m, int e, int S, Vector3d[] vpos, double[] fracs,
            int[] edgeOff, Index2i[] edgeT, Index2i[] edgeV, ref Vector3d[] edgePos, ref int edgePosCount, int E)
        {
            int off1 = edgeOff[e];
            if (off1 != 0) return off1 - 1;
            int off = edgePosCount;
            int need = off + S;
            if (need > edgePos.Length) {
                long cap = Math.Max((long)need, (long)edgePos.Length * 2);
                if (cap > (long)E * S) cap = (long)E * S;
                Array.Resize(ref edgePos, (int)cap);
            }
            Index2i ev = m.GetEdgeV(e);
            edgeV[e] = ev;
            edgeT[e] = m.GetEdgeT(e);
            Vector3d ea = vpos[ev.a], eb = vpos[ev.b];
            for (int k = 0; k < S; ++k)
                edgePos[off + k] = Vector3d.Lerp(ea, eb, fracs[k]);
            edgePosCount = need;
            edgeOff[e] = off + 1;
            return off;
        }

        static void cache_certify_tri(DMesh3 m, int tid, int S, Vector3d[] vpos, double[] fracs,
            int[] edgeOff, Index2i[] edgeT, Index2i[] edgeV, ref Vector3d[] edgePos, ref int edgePosCount, int E,
            Index3i[] triV, Index3i[] triE, bool[] triCached)
        {
            triV[tid] = m.GetTriangle(tid);
            Index3i te = m.GetTriEdges(tid);
            triE[tid] = te;
            if (edgeOff[te.a] == 0) cache_certify_edge(m, te.a, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E);
            if (edgeOff[te.b] == 0) cache_certify_edge(m, te.b, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E);
            if (edgeOff[te.c] == 0) cache_certify_edge(m, te.c, S, vpos, fracs, edgeOff, edgeT, edgeV, ref edgePos, ref edgePosCount, E);
            triCached[tid] = true;
        }

        // Relax all 3 + 3*S nodes of triangle t from settled node (px, py, pz) at distance d,
        // skipping skipEdge and its endpoints (skipV0, skipV1) when already relaxed via the twin triangle.
        // Checking uq <= d subsumes done[q] (every settled node already has U[q] <= d) with one array read.
        static void relax_certify_tri(int t, int V, int S, double d, double px, double py, double pz,
            double cutoff, double maxLim2, double minNormal, double[] U, Vector3d[] vpos,
            int[] edgeOff, Vector3d[] edgePos, Index3i[] triV, Index3i[] triE, IndexedMinHeap pq,
            int skipEdge, int skipV0, int skipV1)
        {
            Index3i tv = triV[t];
            for (int j = 0; j < 3; ++j) {
                int q = tv[j];
                if (q == skipV0 || q == skipV1) continue;
                double uq = U[q];
                if (uq <= d) continue;
                double lim2;
                if (uq < double.PositiveInfinity) {
                    double lim = uq - d;
                    if (!(lim > 0)) continue;
                    double limUp = lim * 1.000000000001;
                    lim2 = limUp * limUp;
                } else {
                    lim2 = maxLim2;
                }
                Vector3d qp = vpos[q];
                double dx = qp.x - px, dy = qp.y - py, dz = qp.z - pz;
                double d2 = dx * dx + dy * dy + dz * dz;
                if (lim2 >= minNormal && d2 > lim2) continue;
                double nd = d + Math.Sqrt(d2);
                if (nd < uq && nd <= cutoff) { U[q] = nd; pq.EnqueueOrDecrease(q, nd); }
            }
            Index3i te = triE[t];
            for (int j = 0; j < 3; ++j) {
                int e = te[j];
                if (e == skipEdge) continue;
                int qBase = V + e * S;
                int pBase = edgeOff[e] - 1;
                for (int r = 0; r < S; ++r) {
                    int q = qBase + r;
                    double uq = U[q];
                    if (uq <= d) continue;
                    double lim2;
                    if (uq < double.PositiveInfinity) {
                        double lim = uq - d;
                        if (!(lim > 0)) continue;
                        double limUp = lim * 1.000000000001;
                        lim2 = limUp * limUp;
                    } else {
                        lim2 = maxLim2;
                    }
                    Vector3d qp = edgePos[pBase + r];
                    double dx = qp.x - px, dy = qp.y - py, dz = qp.z - pz;
                    double d2 = dx * dx + dy * dy + dz * dz;
                    if (lim2 >= minNormal && d2 > lim2) continue;
                    double nd = d + Math.Sqrt(d2);
                    if (nd < uq && nd <= cutoff) { U[q] = nd; pq.EnqueueOrDecrease(q, nd); }
                }
            }
        }

        // the square of the sine of the smallest angle of the triangle abc (0 if degenerate)
        static double min_sine_squared(Vector3d a, Vector3d b, Vector3d c)
        {
            double ab = a.DistanceSquared(b), bc = b.DistanceSquared(c), ca = c.DistanceSquared(a);
            double cross2 = (b - a).Cross(c - a).LengthSquared;       // (4 area^2: sin^2 at a vertex = cross2 / (product of its two sides squared))
            double m = Math.Max(ab * ca, Math.Max(ab * bc, bc * ca));
            return m > 0 ? cross2 / m : 0;
        }

        // 4-ary indexed min-heap of (key, id) with in-place decrease-key (zero duplicate entries) and deterministic
        // tie-breaking by smaller id, matching MinHeap's exact dequeue order. Packing (Key, Id) into one 16-byte
        // struct keeps all four children contiguous in a single 64-byte cache line.
        class IndexedMinHeap
        {
            struct Entry { public double Key; public int Id; }
            Entry[] entries = new Entry[256];
            readonly int[] pos;     // 0 = not in heap, otherwise (heap index + 1)
            int count;
            public IndexedMinHeap(int maxId) { pos = new int[maxId]; }
            public int Count { get { return count; } }
            public void EnqueueOrDecrease(int id, double key)
            {
                int i;
                int p1 = pos[id];
                if (p1 != 0) {
                    i = p1 - 1;
                    if (!(key < entries[i].Key)) return;
                } else {
                    if (count == entries.Length) {
                        long next = Math.Min((long)entries.Length * 2, pos.Length);
                        Array.Resize(ref entries, (int)next);
                    }
                    i = count++;
                }
                while (i > 0) {
                    int p = (i - 1) >> 2;
                    Entry pe = entries[p];
                    if (!(key < pe.Key || (key == pe.Key && id < pe.Id))) break;
                    entries[i] = pe;
                    pos[pe.Id] = i + 1;
                    i = p;
                }
                entries[i] = new Entry { Key = key, Id = id };
                pos[id] = i + 1;
            }
            public bool TryDequeue(out int id, out double key)
            {
                Entry top = entries[0];
                id = top.Id; key = top.Key;
                pos[id] = 0;
                int n = --count;
                if (n > 0) {
                    Entry last = entries[n];
                    double lk = last.Key; int lid = last.Id;
                    int i = 0;
                    while (true) {
                        long c0L = ((long)i << 2) + 1;
                        if (c0L >= n) break;
                        int c0 = (int)c0L;
                        int m = c0;
                        Entry me = entries[c0];
                        int cEnd = (int)Math.Min(c0L + 4, n);
                        for (int c = c0 + 1; c < cEnd; ++c) {
                            Entry ce = entries[c];
                            if (ce.Key < me.Key || (ce.Key == me.Key && ce.Id < me.Id)) { m = c; me = ce; }
                        }
                        if (!(me.Key < lk || (me.Key == lk && me.Id < lid))) break;
                        entries[i] = me;
                        pos[me.Id] = i + 1;
                        i = m;
                    }
                    entries[i] = last;
                    pos[lid] = i + 1;
                }
                return true;
            }
        }

        // binary min-heap of (key, id) with lazy deletion (netstandard2.0 has no PriorityQueue); equal keys by the smaller id, so the order
        // of the dequeued pairs does not depend on the heap's history (the refinement's order; certify's distances do not depend on it)
        class MinHeap
        {
            double[] keys = new double[64];
            int[] ids = new int[64];
            int count;
            public int Count { get { return count; } }
            public void Enqueue(int id, double key)
            {
                if (count == keys.Length) {
                    long next = Math.Min((long)keys.Length * 2, int.MaxValue);
                    Array.Resize(ref keys, (int)next);
                    Array.Resize(ref ids, (int)next);
                }
                int i = count++;
                while (i > 0) {
                    int p = (i - 1) >> 1;
                    double pk = keys[p];
                    if (!(key < pk || (key == pk && id < ids[p]))) break;
                    keys[i] = pk; ids[i] = ids[p];
                    i = p;
                }
                keys[i] = key; ids[i] = id;
            }
            public bool TryDequeue(out int id, out double key)
            {
                id = ids[0]; key = keys[0];
                int n = --count;
                if (n > 0) {
                    double lk = keys[n]; int lid = ids[n];
                    int i = 0;
                    while (true) {
                        long lL = ((long)i << 1) + 1;
                        if (lL >= n) break;
                        int l = (int)lL;
                        int m = l;
                        double mk = keys[l]; int mid = ids[l];
                        long rL = lL + 1;
                        if (rL < n) {
                            int r = (int)rL;
                            double rk = keys[r]; int rid = ids[r];
                            if (rk < mk || (rk == mk && rid < mid)) { m = r; mk = rk; mid = rid; }
                        }
                        if (!(mk < lk || (mk == lk && mid < lid))) break;
                        keys[i] = mk; ids[i] = mid;
                        i = m;
                    }
                    keys[i] = lk; ids[i] = lid;
                }
                return true;
            }
        }
    }
}
