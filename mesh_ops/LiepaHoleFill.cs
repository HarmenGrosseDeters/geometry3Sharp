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

            OldTriangleGrid old = AvoidMeshIntersections ? OldTriangleGrid.TryBuild(Mesh, V) : null;
            OldTriangleGrid gridUsed = old;
            bool skippedCandidate = false, skippedDegenerate = false;
            HoleFillDegenerate degenerate = avoidDegenerate ? HoleFillDegenerate.Of(Mesh) : default(HoleFillDegenerate);

            for (int d = 2; d < n; ++d) {
                for (int i = 0; i + d < n; ++i) {
                    int j = i + d;
                    int ij = i * n + j;
                    // a chord that is an edge of the mesh already (the closing chord (0, n-1) is the loop edge itself)
                    if (d < n - 1 && Mesh.FindEdge(V[i], V[j]) != DMesh3.InvalidID)
                        continue;
                    bool found = false;
                    double bA = 0, bR = 0, bS = 0;
                    Vector3d bN = Vector3d.Zero;
                    int bM = -1;
                    double cosAbove = 0, cosNotBelow = 0;
                    for (int m = i + 1; m < j; ++m) {
                        int im = i * n + m, mj = m * n + j;
                        if (m - i > 1 && choice[im] < 0) continue;
                        if (j - m > 1 && choice[mj] < 0) continue;
                        // the largest angle inside the two parts: the candidate has at least that one
                        double inner = Math.Max(m - i > 1 ? cAngle[im] : 0, j - m > 1 ? cAngle[mj] : 0);
                        // (with avoidDegenerate the candidate has to be looked at until one was skipped: the failure reason needs it)
                        if (found && inner > bA + AngleTolerance && (avoidDegenerate == false || skippedDegenerate))
                            continue;
                        // the triangle runs against the loop: (i, j, m); rescale its edges by a power of two so a
                        // small feature on a large loop cannot underflow its cross product
                        Vector3d ab = P[j] - P[i], ac = P[m] - P[i];
                        double cmax = Math.Max(Math.Max(Math.Abs(ab.x), Math.Abs(ab.y)), Math.Max(Math.Abs(ab.z),
                                      Math.Max(Math.Abs(ac.x), Math.Max(Math.Abs(ac.y), Math.Abs(ac.z)))));
                        if (cmax == 0)
                            continue;
                        double ts = pow2_inv(cmax);
                        Vector3d abS = ab * ts, acS = ac * ts;
                        Vector3d tn = abS.Cross(acS);
                        double len2 = tn.LengthSquared;
                        double e0 = abS.LengthSquared, e1 = (acS - abS).LengthSquared, e2 = acS.LengthSquared;
                        double emax = Math.Max(e0, Math.Max(e1, e2));
                        // degenerate, overflowing or so thin (twice the area below ThinTolerance times the squared longest
                        // edge) that rounding decides its normal: collinear loop vertices are skipped in every frame
                        if (!(len2 > ThinTolerance * ThinTolerance * emax * emax) || double.IsInfinity(len2) || double.IsInfinity(emax))
                            continue;
                        if (avoidDegenerate && degenerate.Below(Mesh.GetVertex(V[i]), Mesh.GetVertex(V[j]), Mesh.GetVertex(V[m]))) {
                            skippedDegenerate = true;
                            continue;
                        }
                        double len = Math.Sqrt(len2);
                        double areaScaled = 0.5 * len;
                        double shape = emax / areaScaled;
                        double area = (areaScaled / ts) / ts;
                        Vector3d tUnit = tn / len;

                        Vector3d nIM = (m - i == 1) ? ext[i] : nrm[im];
                        Vector3d nMJ = (j - m == 1) ? ext[m] : nrm[mj];
                        double sumArea = area, maxShape = shape;
                        if (m - i > 1) { sumArea += cArea[im]; maxShape = Math.Max(maxShape, cShape[im]); }
                        if (j - m > 1) { sumArea += cArea[mj]; maxShape = Math.Max(maxShape, cShape[mj]); }
                        if (found) {
                            // most candidates cannot win, which the cosines of the two angles show without the (correctly rounded, slow) arc tangents.
                            // Only what is certain is skipped, so the choice is the one of better() for every candidate
                            double c0 = tUnit.Dot(nIM), c1 = tUnit.Dot(nMJ);
                            if (inner > bA + AngleTolerance || surely_above(c0, cosAbove) || surely_above(c1, cosAbove))
                                continue;
                            if ((inner >= bA - AngleTolerance || surely_above(c0, cosNotBelow) || surely_above(c1, cosNotBelow))
                                && better(bA, sumArea, maxShape, bA, bR, bS) == false)
                                continue;
                        }
                        ++ExactAngles;
                        double ang = Math.Max(Math.Max(NormalAngleR(tUnit, nIM), NormalAngleR(tUnit, nMJ)), inner);
                        if (d == n - 1)     // the whole loop: the closing chord is the loop edge (V[n-1], V[0])
                            ang = Math.Max(ang, NormalAngleR(tUnit, ext[n - 1]));

                        if (found == false || better(ang, sumArea, maxShape, bA, bR, bS)) {
                            // (only a candidate that would become the best is tested: the best valid one is the same as testing all)
                            bool stopped = false;
                            if (old != null && old.Intersects(V[i], V[j], V[m], MaxAvoidanceWork, out stopped)) {
                                skippedCandidate = true;
                                continue;
                            }
                            if (stopped) { AvoidanceStopped = true; old = null; }
                            found = true;
                            bA = ang; bR = sumArea; bS = maxShape; bN = tUnit; bM = m;
                            cosAbove = cos_limit(bA + AngleTolerance);
                            cosNotBelow = cos_limit(bA - AngleTolerance);
                        }
                    }
                    if (found) {
                        cAngle[ij] = bA; cArea[ij] = bR; cShape[ij] = bS; nrm[ij] = bN; choice[ij] = bM;
                    }
                }
            }

            if (gridUsed != null) AvoidanceWork = gridUsed.Work;
            int top = 0 * n + (n - 1);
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


        // lexicographic: dihedral angle, area, shape; within the tolerances a later candidate does not replace an earlier one
        static bool better(double ang, double area, double shape, double bAng, double bArea, double bShape)
        {
            if (ang < bAng - AngleTolerance) return true;
            if (ang > bAng + AngleTolerance) return false;
            if (area < bArea * (1 - RelativeTolerance)) return true;
            if (area > bArea * (1 + RelativeTolerance)) return false;
            return shape < bShape * (1 - RelativeTolerance);
        }

        // the angle between two unit normals with the dot product c is surely larger than the angle that cosLimit = cos_limit(angle) stands for.
        // (c is 0 also for a zero normal, whose angle counts as 0: not judged here)
        static bool surely_above(double c, double cosLimit)
        {
            return c < cosLimit && c != 0;
        }

        // The cosine of an angle, less a margin above the rounding errors of this cosine, of the unit normals and of their dot product (together
        // below 2e-15), so the comparison is certain. -2, below every dot product: nothing is above pi
        static double cos_limit(double angle)
        {
            return angle >= Math.PI ? -2 : g3.CoreMathPort.CoreMath.Cos(angle) - CosineMargin;
        }
        const double CosineMargin = 1e-14;

        // exact power of two 2^(-floor(log2(x))) for finite x > 0 (netstandard2.0 has no Math.ScaleB / Math.ILogB)
        static double pow2_inv(double x)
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

        // the triangles of the mesh inside the box of the loop, in a uniform grid, for the exact test of a candidate triangle
        internal sealed class OldTriangleGrid
        {
            readonly DMesh3 mesh;
            readonly AxisAlignedBox3d box;
            readonly int cells;
            readonly List<int>[] cell;
            readonly Index3i[] ids;
            readonly Triangle3d[] tri;
            readonly AxisAlignedBox3d[] tboxes;
            readonly int[] stamp;
            int stampNow;
            internal long Work;

            // null where the exact tests cannot judge the triangles (coordinates beyond their range): the DP then runs without the avoidance and
            // the check of the finished fill decides, as before
            internal static OldTriangleGrid TryBuild(DMesh3 mesh, int[] loop)
            {
                try { return new OldTriangleGrid(mesh, loop); }
                catch (Exception) { return null; }
            }

            OldTriangleGrid(DMesh3 mesh, int[] loop)
            {
                this.mesh = mesh;
                var b = AxisAlignedBox3d.Empty;
                foreach (int v in loop) b.Contain(mesh.GetVertex(v));
                box = b;
                var idList = new List<Index3i>(); var triList = new List<Triangle3d>(); var boxList = new List<AxisAlignedBox3d>();
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i it = mesh.GetTriangle(t);
                    var T = new Triangle3d(mesh.GetVertex(it.a), mesh.GetVertex(it.b), mesh.GetVertex(it.c));
                    var tb = new AxisAlignedBox3d(T.V0); tb.Contain(T.V1); tb.Contain(T.V2);
                    if (!tb.Min.IsFinite || !tb.Max.IsFinite) continue;     // (an input triangle with a non-finite vertex: the final check judges it)
                    if (!SmoothedHoleFill.BoxesTouch(tb, box) || ExactTriangleIntersection.IsDegenerate(ref T)) continue;
                    idList.Add(it); triList.Add(T); boxList.Add(tb);
                }
                ids = idList.ToArray(); tri = triList.ToArray(); tboxes = boxList.ToArray();
                stamp = new int[ids.Length];
                cells = Math.Max(1, Math.Min(64, (int)Math.Round(Math.Pow(ids.Length, 1.0 / 3.0))));
                cell = new List<int>[cells * cells * cells];
                for (int k = 0; k < ids.Length; ++k) {
                    Range(tboxes[k], out int x0, out int x1, out int y0, out int y1, out int z0, out int z1);
                    for (int x = x0; x <= x1; ++x)
                        for (int y = y0; y <= y1; ++y)
                            for (int z = z0; z <= z1; ++z)
                                (cell[(x * cells + y) * cells + z] ?? (cell[(x * cells + y) * cells + z] = new List<int>())).Add(k);
                }
            }

            int clampc(double v, double lo, double ext)
            {
                if (!(ext > 0)) return 0;
                int c = (int)Math.Floor((v - lo) / ext * cells);
                return c < 0 ? 0 : (c >= cells ? cells - 1 : c);
            }

            void Range(AxisAlignedBox3d b, out int x0, out int x1, out int y0, out int y1, out int z0, out int z1)
            {
                Vector3d e = box.Max - box.Min;
                x0 = clampc(b.Min.x, box.Min.x, e.x); x1 = clampc(b.Max.x, box.Min.x, e.x);
                y0 = clampc(b.Min.y, box.Min.y, e.y); y1 = clampc(b.Max.y, box.Min.y, e.y);
                z0 = clampc(b.Min.z, box.Min.z, e.z); z1 = clampc(b.Max.z, box.Min.z, e.z);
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
                    bool r = intersects(a, b, c, ref T, maxWork);
                    if (Work > maxWork) { stopped = true; return false; }
                    return r;
                }
                catch (ArgumentException) { return false; }     // (beyond the range of the exact tests: the final check decides)
            }

            bool intersects(int a, int b, int c, ref Triangle3d T, long maxWork)
            {
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    return false;
                var tb = new AxisAlignedBox3d(T.V0); tb.Contain(T.V1); tb.Contain(T.V2);
                var ia = new Index3i(a, b, c);
                ++stampNow;
                Range(tb, out int x0, out int x1, out int y0, out int y1, out int z0, out int z1);
                for (int x = x0; x <= x1; ++x)
                    for (int y = y0; y <= y1; ++y)
                        for (int z = z0; z <= z1; ++z) {
                            List<int> l = cell[(x * cells + y) * cells + z];
                            if (l == null) continue;
                            foreach (int k in l) {
                                if (stamp[k] == stampNow) continue;
                                stamp[k] = stampNow;
                                if (++Work > maxWork) return false;
                                if (!SmoothedHoleFill.BoxesTouch(tboxes[k], tb)) continue;
                                Work += 20;     // (an exact test costs about as much as twenty box tests)
                                if (Remesher.pair_intersects(ia, ref T, ids[k], ref tri[k]))
                                    return true;
                            }
                        }
                return false;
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
