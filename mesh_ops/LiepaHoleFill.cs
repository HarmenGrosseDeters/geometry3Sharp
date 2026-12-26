// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Fills a hole with the O(n^3) dynamic programme of P. Liepa (Filling Holes in Meshes, SGP 2003, section 3; the
    /// sub-polygon DP of G. Barequet and M. Sharir, Filling Gaps in the Boundary of a Polyhedron, CAGD 12(2), 1995),
    /// weighing each sub-triangulation by its largest dihedral angle first and its total area second. No vertex is added:
    /// the fill uses the loop vertices only (Liepa's refinement and fairing steps are not part of this class).
    ///
    /// The dihedral angle of a candidate triangle is taken against the stored boundary triangle of each sub-polygon inside
    /// the fill and, at the loop edges, against the triangle of the mesh on the other side. Because the O(n^3) table stores
    /// one triangle per chord, this is exact for minimum area (and for planar loops) and a per-chord heuristic for 3D
    /// minimax dihedral angle (on non-planar loops it can miss the global minimax dihedral optimum and depend on the loop's
    /// start vertex). Ties (angles within <c>AngleTolerance</c> = 1e-9 rad, areas within a relative
    /// <c>RelativeTolerance</c> = 1e-9) are decided by the worst triangle shape (largest squared longest edge over area),
    /// then by the first candidate in loop order, so that symmetric holes (a planar convex polygon, where every
    /// triangulation has the same area) get well-shaped triangles. Exact ties give the same triangulation under scalings
    /// by powers of two; a rotation or a large offset rounds the weights and may pick another of the tied triangulations
    /// (with the same weights within the tolerances). Candidate triangles thinner than <c>ThinTolerance</c> = 1e-8 (eg
    /// three collinear loop vertices) are skipped. A chord that is already an edge of the mesh is never used (the fill
    /// would make it non-manifold).
    ///
    /// Cost: O(n^3) time and O(n^2) memory (~28 bytes per table entry) for a loop of n vertices; loops above
    /// <see cref="MaxLoopVertices"/> (or above the internal int-indexing limit of 46340, which only prevents int
    /// overflow — raising MaxLoopVertices near 46340 would allocate ~50 GB) are refused. With <see cref="CheckFill"/>
    /// (default) the fill is checked exactly as SmoothedHoleFill's constrained mode does: no fill triangle intersects
    /// another triangle of the mesh and none folds back over its neighbour across the loop. That check scans all
    /// triangles of the mesh per hole (O(M)). If the check fails, the fill is removed again.
    ///
    /// The mesh is modified in place. A false Apply() leaves the mesh's existing triangles and vertices intact (metadata
    /// such as MaxTriangleID, MaxEdgeID, IsCompact, Timestamp, ShapeTimestamp, and an allocated triangle group id may
    /// change if triangles were added and rolled back); <see cref="FailureReason"/> says why.
    /// </summary>
    public class LiepaHoleFill
    {
        /// <summary> the mesh to fill, modified in place </summary>
        public DMesh3 Mesh;
        /// <summary> the boundary loop to fill, oriented as from MeshBoundaryLoops </summary>
        public EdgeLoop FillLoop;

        /// <summary>
        /// Loops with more vertices are refused (the DP is O(n^3) time and O(n^2) memory; raising this to
        /// thousands of vertices allocates large tables, up to ~50 GB at the internal int-indexing cap of 46340).
        /// </summary>
        public int MaxLoopVertices = 500;
        /// <summary> check the fill exactly for intersections with the mesh and folds over the loop; remove it if it fails </summary>
        public bool CheckFill = true;
        /// <summary>
        /// never choose a candidate triangle that intersects a triangle of the mesh (exact test; a triangle that shares a vertex or an
        /// edge with a mesh triangle meets it only there): the DP then finds the best triangulation among those that do not cut the
        /// surround, where the check alone refuses the best one (#2657). A hole whose best triangulation does not meet the mesh gets
        /// a fill of the same weight as without (a tie within the tolerances may pick another triangulation). Cost: a few exact tests per DP cell (the candidates that would become its best), against the
        /// mesh triangles inside the loop's box.
        /// </summary>
        public bool AvoidMeshIntersections = true;
        /// <summary>
        /// bound on the work of AvoidMeshIntersections (box tests and exact tests, counted, so the same on every machine): where a very large
        /// loop would exceed it the avoidance stops at that point of the DP (<see cref="AvoidanceStopped"/>) and the rest of the DP runs
        /// without it, as with AvoidMeshIntersections off; the check of the finished fill (CheckFill) still decides, so a true fill never intersects
        /// </summary>
        public long MaxAvoidanceWork = 150000000;
        /// <summary> true if the last Apply() stopped the avoidance at MaxAvoidanceWork </summary>
        public bool AvoidanceStopped;
        /// <summary> the counted work of the avoidance in the last Apply() (box tests, exact tests count 20; 0 with AvoidMeshIntersections off): deterministic, for tests of the cost </summary>
        internal long AvoidanceWork;
        /// <summary> how many candidates of the last Apply() needed their exact angles (the others provably could not win): for tests of the cost </summary>
        internal long ExactAngles;

        internal const double AngleTolerance = 1e-9;
        internal const double RelativeTolerance = 1e-9;
        internal const double ThinTolerance = 1e-8;

        // floor(sqrt(int.MaxValue)): only prevents n * n int32 overflow (allocating at this cap would take ~50 GB)
        const int HardMaxLoopVertices = 46340;

        /*
         *  Outputs
         */

        internal const string NoCleanTriangulation = "every triangulation of the loop has a degenerate triangle";
        // MeshAutoRepair: any triangulation, it cleans up later
        internal bool AllowDegenerate;
        // avoid degenerate triangles also with CheckFill off (the last attempt of SmoothedHoleFill, which checks the fill itself)
        internal bool AvoidDegenerate;

        /// <summary> the new triangles (ids in Mesh) after a successful Apply(), otherwise empty </summary>
        public int[] FillTriangles = new int[0];
        /// <summary> the largest dihedral angle of the chosen triangulation in radians, including the loop edges (NaN before Apply()) </summary>
        public double MaxDihedralAngle = double.NaN;
        /// <summary> why Apply() returned false, "" otherwise </summary>
        public string FailureReason = "";

        /// <summary> fillLoop must be a boundary loop of mesh, oriented as from MeshBoundaryLoops </summary>
        public LiepaHoleFill(DMesh3 mesh, EdgeLoop fillLoop)
        {
            Mesh = mesh;
            FillLoop = fillLoop;
        }

        /// <summary>
        /// Fill the hole. Afterwards the loop edges are interior edges and FillTriangles holds the new triangles.
        /// </summary>
        /// <remarks>With CheckFill, on a mesh without a triangle below the degenerate area of MeshRobustRepair.NotCleanReason
        /// (1e-12 of the squared diagonal of the mesh), no new triangle is below it: where the best triangulation has one, the
        /// best one without is taken, and Apply() is false where every triangulation has one.</remarks>
        /// <returns>false if the loop is not a simple, boundary-oriented boundary loop, too long, has no valid
        /// triangulation, the triangles could not be added, or the check failed (existing triangles and vertices are
        /// then unchanged); true otherwise</returns>
        public bool Apply()
        {
            if (AllowDegenerate || (CheckFill == false && AvoidDegenerate == false))
                return apply(false);
            // the triangulation as always; only where it has a degenerate triangle, again without such triangles
            // (so a fill that had none is what it was)
            if (apply(false) == false)
                return false;
            if (HoleFillDegenerate.Spoils(Mesh, FillTriangles) == false)
                return true;
            remove(new List<int>(FillTriangles));
            return apply(true);
        }

        bool apply(bool avoidDegenerate)
        {
            FillTriangles = new int[0];
            FailureReason = "";
            MaxDihedralAngle = double.NaN;
            AvoidanceStopped = false;
            AvoidanceWork = 0;
            ExactAngles = 0;

            if (Mesh == null)
                return fail("mesh is null");
            int[] V = FillLoop?.Vertices;
            if (V == null || V.Length < 3)
                return fail("loop has fewer than 3 vertices");
            int n = V.Length;
            if (n > MaxLoopVertices || n > HardMaxLoopVertices)
                return fail("loop has more than MaxLoopVertices vertices");
            HashSet<int> seen = new HashSet<int>();
            foreach (int v in V)
                if (Mesh.IsVertex(v) == false || seen.Add(v) == false)
                    return fail("loop vertex is repeated or not a vertex");

            Vector3d[] P = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                P[i] = Mesh.GetVertex(V[i]);
                if (P[i].IsFinite == false)
                    return fail("loop vertex is not finite");
            }

            // shift to P[0] and scale by an exact power of two so extreme scales (eg 2^+/-300) cannot overflow
            // or underflow while power-of-two scalings keep the exact same bits
            Vector3d origin = P[0];
            double maxExtent = 0;
            for (int i = 1; i < n; ++i) {
                Vector3d d = P[i] - origin;
                if (d.IsFinite == false)
                    return fail("loop extent overflows");
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > maxExtent) maxExtent = m;
            }
            if (maxExtent == 0)
                return fail("degenerate loop");
            double invScale = pow2_inv(maxExtent);
            P[0] = Vector3d.Zero;
            for (int i = 1; i < n; ++i)
                P[i] = (P[i] - origin) * invScale;

            // unit normal of the mesh triangle on the other side of loop edge k = (V[k], V[k+1]);
            // check boundary orientation so reversed or inconsistent loops cannot produce inverted fills
            Vector3d[] ext = new Vector3d[n];
            for (int k = 0; k < n; ++k) {
                int v0 = V[k], v1 = V[(k + 1) % n];
                int eid = Mesh.FindEdge(v0, v1);
                if (eid == DMesh3.InvalidID || Mesh.IsBoundaryEdge(eid) == false)
                    return fail("loop edge is not a boundary edge");
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eid);
                if (ev.a != v0 || ev.b != v1)
                    return fail("loop edge is not in boundary orientation");
                ext[k] = UnitTriNormal(Mesh, Mesh.GetEdgeT(eid).a);
            }

            // dp over the sub-polygons V[i..j] (i < j), closed by the chord (i, j)
            int N = n * n;
            double[] cAngle = new double[N], cArea = new double[N], cShape = new double[N];
            int[] choice = new int[N];
            Vector3d[] nrm = new Vector3d[N];
            for (int k = 0; k < N; ++k) choice[k] = -1;
            double[] cCos = new double[N];      // the cosine of cAngle, up to rounding
            var cands = new Candidate[n];
            var sorted = new int[n];
            var sortKeys = new double[n];

            OldTriangles old = AvoidMeshIntersections ? OldTriangles.TryBuild(Mesh, V) : null;
            OldTriangles oldUsed = old;
            bool skippedCandidate = false, skippedDegenerate = false;
            HoleFillDegenerate degenerate = avoidDegenerate ? HoleFillDegenerate.Of(Mesh) : default(HoleFillDegenerate);
            // what the tests found, for the next rounds
            var tested = new Dictionary<long, byte>(g3.EdgeKeyComparer.Instance);
            var chord = new byte[N];
            // the parts (i, m) that have a triangulation, m ascending for each i, and the parts (m, j) by their end
            var starts = new int[N];
            var startCount = new int[n];
            var ends = new bool[N];
            void add_part(int i, int j) { starts[i * n + startCount[i]++] = j; ends[j * n + i] = true; }

            // the triangle on the chord (i, j) is not below the degenerate area, where that counts, and meets no triangle of the mesh
            bool usable(ref Candidate c, int i, int j)
            {
                if (c.Usable) return true;
                int ij = i * n + j;
                long key = ((long)ij << 32) | (uint)c.M;
                if (tested.TryGetValue(key, out byte known)) {
                    if (known == Degenerate) skippedDegenerate = true;
                    if (known == Meets) skippedCandidate = true;
                    c.Usable = known == Clear;
                    c.Unusable = !c.Usable;
                    return c.Usable;
                }
                if (avoidDegenerate && degenerate.Below(Mesh.GetVertex(V[i]), Mesh.GetVertex(V[j]), Mesh.GetVertex(V[c.M]))) {
                    skippedDegenerate = true;
                    c.Unusable = true;
                    tested[key] = Degenerate;
                    return false;
                }
                bool stopped = false;
                if (old != null && old.Intersects(V[i], V[j], V[c.M], MaxAvoidanceWork, out stopped)) {
                    skippedCandidate = true;
                    c.Unusable = true;
                    // most often it is the chord that meets the mesh, and then every triangle on it does: not one test for each
                    if (chord[ij] == 0) chord[ij] = old.ChordMeets(V[i], V[j]) ? Meets : Clear;
                    tested[key] = Meets;
                    return false;
                }
                if (stopped) { AvoidanceStopped = true; old = null; }
                c.Usable = true;
                tested[key] = Clear;
                return true;
            }

            // In rounds: the table without the triangulations whose largest angle is above a limit. If that finds one well below the limit it is the best of all,
            // as every part of it is then what it is in the whole table (a part above the limit can only be in a worse one; see LimitMargin). Most parts
            // are above the largest angle of the best one, and need no triangles, exact angles or tests against the mesh
            double least = n < LimitFrom ? 0 : least_angle(P, ext), margin = LimitMargin * n * n, limit = 0;
            int top = 0 * n + (n - 1);
            for (int round = 0; ; ++round) {
                double done = limit - margin;           // the parts up to here are final
                limit = least + margin + FirstLimit + round * LimitStep;
                if (n < LimitFrom || !(limit < Math.PI)) limit = double.PositiveInfinity;
                double lowestCos = cos_limit(limit);
                skippedCandidate = skippedDegenerate = false;
                Array.Clear(startCount, 0, n);
                Array.Clear(ends, 0, N);
                for (int i = 0; i + 1 < n; ++i) add_part(i, i + 1);
                for (int d = 2; d < n; ++d) {
                    for (int i = 0; i + d < n; ++i) {
                        int j = i + d;
                        int ij = i * n + j;
                        if (choice[ij] >= 0 && cAngle[ij] <= done) {
                            add_part(i, j);
                            continue;
                        }
                        choice[ij] = -1;
                        if (chord[ij] == Meets) {
                            skippedCandidate = true;
                            continue;
                        }
                        // a chord that is an edge of the mesh already (the closing chord (0, n-1) is the loop edge itself)
                        if (d < n - 1 && Mesh.FindEdge(V[i], V[j]) != DMesh3.InvalidID)
                            continue;
                        // every triangle (i, j, m) on the chord, with the cosine of its largest angle, inside the two parts included
                        int count = 0;
                        for (int s = i * n, last = s + startCount[i]; s < last; ++s) {
                            int m = starts[s];
                            if (ends[j * n + m] == false) continue;
                            int im = i * n + m, mj = m * n + j;
                            if (triangle(P[i], P[j], P[m], out Vector3d normal, out double area, out double shape) == false) continue;
                            double cos = Math.Min(cos_between(normal, m - i == 1 ? ext[i] : nrm[im]), cos_between(normal, j - m == 1 ? ext[m] : nrm[mj]));
                            if (d == n - 1)     // the whole loop: the closing chord is the loop edge (V[n-1], V[0])
                                cos = Math.Min(cos, cos_between(normal, ext[n - 1]));
                            double inner = 0;   // the largest angle inside the two parts
                            if (m - i > 1) { area += cArea[im]; shape = Math.Max(shape, cShape[im]); inner = cAngle[im]; cos = Math.Min(cos, cCos[im]); }
                            if (j - m > 1) { area += cArea[mj]; shape = Math.Max(shape, cShape[mj]); inner = Math.Max(inner, cAngle[mj]); cos = Math.Min(cos, cCos[mj]); }
                            if (cos < lowestCos) continue;
                            cands[count++] = new Candidate() { M = m, Cos = cos, Inner = inner, Area = area, Shape = shape, Normal = normal };
                        }

                        // The best one that may be used, by the cosines alone. The others need no exact angle and no test against the mesh, unless
                        // their angle is close to its: the tolerance of better() then decides
                        int best = -1;
                        for (int rejected = 0; best < 0; ++rejected) {
                            int k = -1;
                            if (rejected < SortAfter) {
                                for (int q = 0; q < count; ++q)
                                    if (cands[q].Unusable == false && (k < 0 || cands[q].Cos > cands[k].Cos)) k = q;
                            } else {
                                if (rejected == SortAfter) {        // (many are rejected: not a search among all each time)
                                    for (int q = 0; q < count; ++q) { sorted[q] = q; sortKeys[q] = cands[q].Unusable ? double.PositiveInfinity : -cands[q].Cos; }
                                    Array.Sort(sortKeys, sorted, 0, count);
                                }
                                int next = rejected - SortAfter;
                                if (next < count && double.IsPositiveInfinity(sortKeys[next]) == false) k = sorted[next];
                            }
                            if (k < 0) break;
                            if (usable(ref cands[k], i, j)) best = k;
                            else if (chord[ij] == Meets) break;
                        }
                        if (best < 0) continue;
                        // all others whose angle is less than twice the tolerance above that of the last one taken in: a candidate beyond that gap
                        // would lose against each of these, and each of these would win against it
                        double worst = cands[best].Cos;
                        for (; ; ) {
                            double close = cos_limit(g3.CoreMathPort.CoreMath.Acos(Math.Max(-1, Math.Min(1, worst) - CosineMargin)) + 2 * AngleTolerance), w = worst;
                            for (int q = 0; q < count; ++q)
                                if (cands[q].Unusable == false && cands[q].Cos >= close && cands[q].Cos < w) w = cands[q].Cos;
                            if (w == worst) break;
                            worst = w;
                        }

                        bool found = false;
                        double bA = 0, bR = 0, bS = 0;
                        int bK = -1;
                        double cosLimit = 0;
                        for (int q = 0; q < count; ++q) {
                            if (cands[q].Unusable || cands[q].Cos < worst) continue;
                            double inner = cands[q].Inner, area = cands[q].Area, shape = cands[q].Shape;
                            // Most candidates cannot win: their angle is not below the best one, and they are not better in area and shape. The cosines
                            // show the first without the (correctly rounded, slow) arc tangents. Only what is certain is skipped, so the choice is the
                            // one of better() for every candidate
                            if (found && (inner >= bA - AngleTolerance || cands[q].Cos < cosLimit) && better(bA, area, shape, bA, bR, bS) == false)
                                continue;
                            ++ExactAngles;
                            int m = cands[q].M;
                            double cosMax = cands[q].Cos + CosineMargin;        // (a normal with a cosine above it has a smaller angle than the largest)
                            double ang = Math.Max(inner, Math.Max(angle_if_largest(cands[q].Normal, m - i == 1 ? ext[i] : nrm[i * n + m], cosMax),
                                                                  angle_if_largest(cands[q].Normal, j - m == 1 ? ext[m] : nrm[m * n + j], cosMax)));
                            if (d == n - 1)
                                ang = Math.Max(ang, angle_if_largest(cands[q].Normal, ext[n - 1], cosMax));
                            // (only a candidate that would become the best is tested: the best valid one is the same as testing all)
                            if ((found == false || better(ang, area, shape, bA, bR, bS)) && usable(ref cands[q], i, j)) {
                                found = true;
                                bA = ang; bR = area; bS = shape; bK = q;
                                cosLimit = cos_limit(bA - AngleTolerance);
                            }
                        }
                        if (found) {
                            cAngle[ij] = bA; cArea[ij] = bR; cShape[ij] = bS; nrm[ij] = cands[bK].Normal; choice[ij] = cands[bK].M; cCos[ij] = cands[bK].Cos;
                            add_part(i, j);
                        }
                    }
                }

                if (double.IsPositiveInfinity(limit) || (choice[top] >= 0 && cAngle[top] <= limit - margin)) break;
            }

            if (oldUsed != null) AvoidanceWork = oldUsed.Work;
            if (choice[top] < 0)
                return fail(skippedCandidate ? "the fill intersects the mesh or folds over the loop" :
                    skippedDegenerate ? NoCleanTriangulation : "no valid triangulation of the loop");

            // collect the triangles of the optimum
            List<Index3i> tris = new List<Index3i>(n - 2);
            Stack<Index2i> stack = new Stack<Index2i>();
            stack.Push(new Index2i(0, n - 1));
            while (stack.Count > 0) {
                Index2i s = stack.Pop();
                if (s.b - s.a < 2)
                    continue;
                int m = choice[s.a * n + s.b];
                tris.Add(new Index3i(V[s.a], V[s.b], V[m]));
                stack.Push(new Index2i(s.a, m));
                stack.Push(new Index2i(m, s.b));
            }

            int gid = Mesh.AllocateTriangleGroup();
            List<int> added = new List<int>(tris.Count);
            foreach (Index3i t in tris) {
                int tid = Mesh.AppendTriangle(t, gid);
                if (tid < 0) {
                    remove(added);
                    return fail("a fill triangle could not be added (non-manifold edge or valence limit)");
                }
                added.Add(tid);
            }

            if (CheckFill && SmoothedHoleFill.FillIsSound(Mesh, added.ToArray()) == false) {
                remove(added);
                return fail("the fill intersects the mesh or folds over the loop");
            }

            MaxDihedralAngle = cAngle[top];
            FillTriangles = added.ToArray();
            return true;
        }


        // The unit normal, area and shape of the triangle (a, b, c); false if it is degenerate, overflows or is so thin (twice the area below ThinTolerance
        // times the squared longest edge) that rounding decides its normal: collinear loop vertices are skipped in every frame
        static bool triangle(Vector3d a, Vector3d b, Vector3d c, out Vector3d normal, out double area, out double shape)
        {
            normal = Vector3d.Zero; area = shape = 0;
            // rescale its edges by a power of two so a small feature on a large loop cannot underflow its cross product
            Vector3d ab = b - a, ac = c - a;
            double cmax = Math.Max(Math.Max(Math.Abs(ab.x), Math.Abs(ab.y)), Math.Max(Math.Abs(ab.z),
                          Math.Max(Math.Abs(ac.x), Math.Max(Math.Abs(ac.y), Math.Abs(ac.z)))));
            if (cmax == 0)
                return false;
            double ts = pow2_inv(cmax);
            Vector3d abS = ab * ts, acS = ac * ts;
            Vector3d tn = abS.Cross(acS);
            double len2 = tn.LengthSquared;
            double e0 = abS.LengthSquared, e1 = (acS - abS).LengthSquared, e2 = acS.LengthSquared;
            double emax = Math.Max(e0, Math.Max(e1, e2));
            if (!(len2 > ThinTolerance * ThinTolerance * emax * emax) || double.IsInfinity(len2) || double.IsInfinity(emax))
                return false;
            double len = Math.Sqrt(len2);
            double areaScaled = 0.5 * len;
            area = (areaScaled / ts) / ts;
            shape = emax / areaScaled;
            normal = tn / len;
            return true;
        }

        // A lower bound of the largest angle of every triangulation: each loop edge has a triangle, and none is less steep to the mesh there than this
        static double least_angle(Vector3d[] P, Vector3d[] ext)
        {
            int n = P.Length;
            double least = 1;
            for (int k = 0; k < n; ++k) {
                double cos = -1;
                for (int m = 0; m < n; ++m) {
                    // (the corners in the order of the table)
                    int i, j, mid;
                    if (k == n - 1) { i = 0; j = n - 1; mid = m; if (m == 0 || m == n - 1) continue; }
                    else if (m > k + 1) { i = k; j = m; mid = k + 1; }
                    else if (m < k) { i = m; j = k + 1; mid = k; }
                    else continue;
                    if (triangle(P[i], P[j], P[mid], out Vector3d normal, out double area, out double shape))
                        cos = Math.Max(cos, cos_between(normal, ext[k]));
                }
                least = Math.Min(least, cos);
            }
            return g3.CoreMathPort.CoreMath.Acos(Math.Max(-1, least));
        }

        // lexicographic: dihedral angle, area, shape; within the tolerances a later candidate does not replace an earlier one
        static bool better(double ang, double area, double shape, double bAng, double bArea, double bShape)
        {
            if (ang < bAng - AngleTolerance) return true;
            if (ang > bAng + AngleTolerance) return false;
            if (area < bArea * (1 - RelativeTolerance)) return true;
            if (area > bArea * (1 + RelativeTolerance)) return false;
            return shape < bShape * (1 - RelativeTolerance);
        }

        // a triangle on the chord of a sub-polygon, with its two parts
        struct Candidate
        {
            public int M;                   // its third corner
            public double Cos, Inner;       // the cosine of the largest angle, up to rounding; the largest one inside the parts
            public double Area, Shape;
            public Vector3d Normal;
            public bool Usable, Unusable;   // tested
        }
        const int SortAfter = 8;
        const byte Clear = 1, Meets = 2, Degenerate = 3;        // what a test found

        // The limits of the rounds, above the lower bound of the largest angle, and the shortest loop that has any
        internal double FirstLimit = 0.05;
        const double LimitStep = 0.2;
        internal int LimitFrom = 32;
        // Times the squared number of loop vertices: how far below the limit an angle must be so that its part is the same as in the whole table. At each of up to
        // n levels, up to n candidates can be chained within the tolerance of better(), 2 * AngleTolerance each, in both tables
        const double LimitMargin = 4 * AngleTolerance;

        // the cosine of NormalAngleR
        static double cos_between(Vector3d a, Vector3d b)
        {
            double c = a.Dot(b);
            return c == 0 && b.LengthSquared == 0 ? 1 : c;
        }

        // the angle between two unit normals, 0 if its cosine is above cosMax
        static double angle_if_largest(Vector3d a, Vector3d b, double cosMax)
        {
            return cos_between(a, b) > cosMax ? 0 : NormalAngleR(a, b);
        }

        // The cosine of an angle, less a margin above the rounding errors of this cosine, of the unit normals and of their dot product (together
        // below 2e-15), so the comparison is certain. -2, below every dot product: nothing is above pi
        static double cos_limit(double angle)
        {
            return angle >= Math.PI ? -2 : g3.CoreMathPort.CoreMath.Cos(angle) - CosineMargin;
        }
        const double CosineMargin = 1e-14;

        // exact power of two 2^(-floor(log2(x))) for finite x > 0 (netstandard2.0 has no Math.ScaleB / Math.ILogB)
        internal static double pow2_inv(double x)
        {
            int shift = 0;
            if (x < 2.2250738585072014e-308) { x *= (1L << 54); shift = 54; }
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exp = (int)((bits >> 52) & 0x7FF) - 1023 - shift;
            int target = -exp;
            if (target < -1022) target = -1022;
            if (target > 1023) target = 1023;
            return BitConverter.Int64BitsToDouble((long)(target + 1023) << 52);
        }

        // angle in radians between two unit normals (0 for a zero normal: no information); CoreMath.Atan2 avoids libm drift
        internal static double NormalAngleR(Vector3d a, Vector3d b)
        {
            double s = a.Cross(b).Length, c = a.Dot(b);
            if (s == 0 && c == 0)
                return 0;
            return g3.CoreMathPort.CoreMath.Atan2(s, c);
        }

        // scale-safe unit normal of triangle tid; returns Zero if degenerate or non-finite
        internal static Vector3d UnitTriNormal(DMesh3 mesh, int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            Vector3d ab = b - a, ac = c - a;
            if (ab.IsFinite == false || ac.IsFinite == false)
                return Vector3d.Zero;
            double m = Math.Max(Math.Max(Math.Abs(ab.x), Math.Abs(ab.y)), Math.Max(Math.Abs(ab.z),
                       Math.Max(Math.Abs(ac.x), Math.Max(Math.Abs(ac.y), Math.Abs(ac.z)))));
            if (m == 0)
                return Vector3d.Zero;
            double s = pow2_inv(m);
            Vector3d nn = (ab * s).Cross(ac * s);
            double nm = Math.Max(Math.Abs(nn.x), Math.Max(Math.Abs(nn.y), Math.Abs(nn.z)));
            if (nm == 0 || double.IsInfinity(nm) || double.IsNaN(nm))
                return Vector3d.Zero;
            nn *= pow2_inv(nm);
            double len = nn.Length;
            if (len == 0 || double.IsInfinity(len) || double.IsNaN(len))
                return Vector3d.Zero;
            return nn / len;
        }

        // the triangles of the mesh inside the box of the loop, in a box tree, for the exact test of a candidate triangle
        internal sealed class OldTriangles
        {
            readonly DMesh3 mesh;
            readonly TriangleBoxTree tree;
            internal readonly Index3i[] ids;
            readonly Triangle3d[] tri;
            readonly List<int> near = new List<int>();
            readonly double[] axes = new double[TriangleSeparatingAxes.Stride];
            int lastHit = -1;
            internal long Work;

            // null where the exact tests cannot judge the triangles (coordinates beyond their range): the DP then runs without the avoidance and
            // the check of the finished fill decides, as before
            internal static OldTriangles TryBuild(DMesh3 mesh, int[] loop)
            {
                try { return new OldTriangles(mesh, loop); }
                catch (Exception) { return null; }
            }

            OldTriangles(DMesh3 mesh, int[] loop)
            {
                this.mesh = mesh;
                var box = AxisAlignedBox3d.Empty;
                foreach (int v in loop) box.Contain(mesh.GetVertex(v));
                var idList = new List<Index3i>(); var triList = new List<Triangle3d>(); var boxList = new List<AxisAlignedBox3d>();
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i it = mesh.GetTriangle(t);
                    var T = new Triangle3d(mesh.GetVertex(it.a), mesh.GetVertex(it.b), mesh.GetVertex(it.c));
                    var tb = new AxisAlignedBox3d(T.V0); tb.Contain(T.V1); tb.Contain(T.V2);
                    if (!tb.Min.IsFinite || !tb.Max.IsFinite) continue;     // (an input triangle with a non-finite vertex: the final check judges it)
                    if (!SmoothedHoleFill.BoxesTouch(tb, box) || ExactTriangleIntersection.IsDegenerate(ref T)) continue;
                    idList.Add(it); triList.Add(T); boxList.Add(tb);
                }
                ids = idList.ToArray(); tri = triList.ToArray();
                tree = new TriangleBoxTree(boxList);
            }

            /// <summary> the triangle (a, b, c) of mesh vertices intersects a mesh triangle (shared vertices and edges aside) </summary>
            internal bool Intersects(int a, int b, int c)
            {
                return Intersects(a, b, c, long.MaxValue, out bool unused);
            }

            // stopped: the counted work passed maxWork (the answer is then false: not judged)
            internal bool Intersects(int a, int b, int c, long maxWork, out bool stopped)
            {
                stopped = false;
                var T = new Triangle3d(mesh.GetVertex(a), mesh.GetVertex(b), mesh.GetVertex(c));
                try {
                    bool r = intersects(new Index3i(a, b, c), ref T);
                    if (Work > maxWork) { stopped = true; return false; }
                    return r;
                }
                catch (ArgumentException) { return false; }     // (beyond the range of the exact tests: the final check decides)
            }

            bool intersects(Index3i ia, ref Triangle3d T)
            {
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    return false;
                // the mesh triangle that the last candidate met: the next one often meets it too
                if (lastHit >= 0) {
                    Work += 20;     // (an exact test costs about as much as twenty box tests)
                    if (Remesher.pair_intersects(ia, ref T, ids[lastHit], ref tri[lastHit]))
                        return true;
                }
                var box = new AxisAlignedBox3d(T.V0); box.Contain(T.V1); box.Contain(T.V2);
                near.Clear();
                TriangleSeparatingAxes.Compute(T.V0, T.V1, T.V2, axes, 0);
                tree.QueryAgainstAxes(box, axes, 0, near);
                Work += 1 + near.Count;
                var planes = new SeparatingPlanes(ref T);
                foreach (int k in near) {
                    if (planes.Separate(ia, ids[k], ref tri[k])) continue;
                    Work += 20;
                    if (Remesher.pair_intersects(ia, ref T, ids[k], ref tri[k])) {
                        lastHit = k;
                        return true;
                    }
                }
                return false;
            }

            // The chord between two vertices of the loop meets a mesh triangle that has neither of them. Then every triangle on this chord meets it,
            // away from what the two may share: a third corner on the chord is none, as the DP skips collinear vertices
            internal bool ChordMeets(int a, int b)
            {
                Vector3d p = mesh.GetVertex(a), q = mesh.GetVertex(b);
                try {
                    var meets = new ChordVisitor() { Old = this, A = a, B = b, P = p, Q = q };
                    // (a pad above the rounding errors of the walk through the tree; a mesh triangle missed there only costs the shortcut)
                    tree.QuerySegment(p, q, 1e-12 * p.Distance(q), ref meets);
                    return meets.Found;
                }
                catch (ArgumentException) { }
                return false;
            }

            struct ChordVisitor : TriangleBoxTree.IIndexVisitor
            {
                public OldTriangles Old;
                public int A, B;
                public Vector3d P, Q;
                public bool Found;
                public void Visit(int k)
                {
                    if (Found) return;
                    Index3i t = Old.ids[k];
                    if (t.a == A || t.b == A || t.c == A || t.a == B || t.b == B || t.c == B) return;
                    Old.Work += 20;
                    Found = ExactTriangleIntersection.SegmentIntersectsTriangle(P, Q, ref Old.tri[k]);
                }
            }
        }

        // A quick certain answer for most mesh triangles near a candidate A: all corners that the two do not share lie strictly beyond a plane that A does not
        // cross, and those that they share lie on it, so the triangles meet at most in what they share. The planes are A's own (both sides) and the ones
        // through its edges, upright on it (the outer side), which decide the pairs in one plane. In floating point, with margins above the rounding errors:
        // with e the largest coordinate of the edges and d that of the corner from the plane's origin, the error of the first is below 1e-14 e^2 d, that of the
        // others below 1e-13 e^3 d
        internal struct SeparatingPlanes
        {
            Triangle3d A;
            readonly Vector3d n, n0, n1, n2;
            readonly double margin, edgeMargin;

            internal SeparatingPlanes(ref Triangle3d T)
            {
                A = T;
                Vector3d u = T.V1 - T.V0, v = T.V2 - T.V0, w = T.V2 - T.V1;
                n = u.Cross(v);
                n0 = u.Cross(n); n1 = w.Cross(n); n2 = -v.Cross(n);
                double e = Math.Max(u.MaxAbs, Math.Max(v.MaxAbs, w.MaxAbs));
                margin = 1e-13 * e * e;
                edgeMargin = 1e-12 * e * e * e;
            }

            internal bool Separate(Index3i ia, Index3i ib, ref Triangle3d B)
            {
                int none = DMesh3.InvalidID;
                int side = beyond(n, A.V0, margin, ia, none, ib, ref B);
                return side != 0
                    || beyond(n0, A.V0, edgeMargin, ia, ia.c, ib, ref B) > 0
                    || beyond(n1, A.V1, edgeMargin, ia, ia.a, ib, ref B) > 0
                    || beyond(n2, A.V2, edgeMargin, ia, ia.b, ib, ref B) > 0;
            }

            // 1 or -1: the corners of B that A does not have are all strictly on this side of the plane, and A's corner off the plane is none of B's
            static int beyond(Vector3d normal, Vector3d origin, double margin, Index3i ia, int off, Index3i ib, ref Triangle3d B)
            {
                int side = 0;
                for (int k = 0; k < 3; ++k) {
                    int v = ib[k];
                    if (v == ia.a || v == ia.b || v == ia.c) {
                        if (v == off) return 0;
                        continue;
                    }
                    Vector3d p = B[k] - origin;
                    double s = normal.Dot(p), m = margin * p.MaxAbs;
                    // (m not far above the smallest numbers: the products may have lost digits to underflow; a NaN fails every comparison)
                    if (!(m > 1e-290)) return 0;
                    int here = s > m ? 1 : (s < -m ? -1 : 0);
                    if (here == 0 || here == -side) return 0;
                    side = here;
                }
                return side;
            }
        }

        void remove(List<int> added)
        {
            foreach (int tid in added)
                if (Mesh.IsTriangle(tid))
                    Mesh.RemoveTriangle(tid, false, false);
        }

        bool fail(string reason)
        {
            FailureReason = reason;
            FillTriangles = new int[0];
            MaxDihedralAngle = double.NaN;
            return false;
        }
    }
}
