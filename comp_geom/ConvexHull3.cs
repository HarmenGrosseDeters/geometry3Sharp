// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Exact 3D convex hull via Quickhull with conflict lists (Barber, Dobkin &amp; Huhdanpaa 1996)
    /// and exact orientation predicates (Shewchuk 1997, <see cref="ExactPredicates"/>).
    /// Produces a deterministic, closed, outward-oriented manifold hull with optional exact coplanar
    /// facet merging and collinear boundary-vertex removal. Expected runtime is <c>O(n log r)</c> with
    /// <c>O(n^2)</c> worst case on coplanar/degenerate clouds (use <see cref="MaxOrient3dCalls"/> and
    /// <see cref="Cancellation"/> on untrusted inputs); <see cref="PointLocation"/> is <c>O(|F|)</c>.
    /// </summary>
    public sealed partial class ConvexHull3
    {
        /// <summary>Outcome status of <see cref="Compute()"/>.</summary>
        public enum HullStatus
        {
            /// <summary><see cref="Compute()"/> has not been called yet.</summary>
            NotComputed = 0,
            /// <summary>A full 3D convex hull with strictly positive volume was computed.</summary>
            Success = 1,
            /// <summary>Input was null, empty, had no triangles, or contained non-finite coordinates.</summary>
            InvalidInput = 2,
            /// <summary>Input had affine dimension 0, 1, or 2 (single point, collinear, or coplanar).</summary>
            Degenerate = 3,
            /// <summary>An input-size or predicate-call budget (<see cref="MaxInputPoints"/> or <see cref="MaxOrient3dCalls"/>) was exceeded.</summary>
            BudgetExceeded = 4,
            /// <summary>Execution was cancelled via <see cref="Cancellation"/>.</summary>
            Cancelled = 5
        }

        /// <summary>Input point list (when constructed from points).</summary>
        public IReadOnlyList<Vector3d> Points;

        /// <summary>Input mesh (when constructed from a <see cref="DMesh3"/>).</summary>
        public DMesh3 SourceMesh;

        /// <summary>When true (default), merge adjacent coplanar hull triangles into convex polygonal facets and drop collinear boundary vertices.</summary>
        public bool MergeCoplanarFaces = true;

        /// <summary>When true (default), populate <see cref="Result"/> with a closed outward-oriented <see cref="DMesh3"/>.</summary>
        public bool BuildMesh = true;

        /// <summary>Optional cap on input points (0 = unlimited). For <see cref="SourceMesh"/>, counts triangle-referenced vertices.</summary>
        public int MaxInputPoints = 0;

        /// <summary>Optional cap on orientation tests, those decided by the plane filter included (0 = unlimited).</summary>
        public long MaxOrient3dCalls = 0;

        /// <summary>Optional cooperative cancellation token checked during initial simplex search, Quickhull iterations, and facet merging.</summary>
        public CancellationToken Cancellation = default(CancellationToken);

        /// <summary>Status produced by the most recent <see cref="Compute()"/> call.</summary>
        public HullStatus Status { get; private set; } = HullStatus.NotComputed;

        /// <summary>Human-readable failure or degeneracy message when <see cref="Status"/> is not <see cref="HullStatus.Success"/>.</summary>
        public string Error { get; private set; } = string.Empty;

        /// <summary>Exact affine dimension of the input points (-1 if not computed or invalid, else 0, 1, 2, or 3).</summary>
        public int Dimension { get; private set; } = -1;

        /// <summary>Resulting closed outward-oriented hull mesh when <see cref="BuildMesh"/> is true and <see cref="Status"/> is <see cref="HullStatus.Success"/>.</summary>
        public DMesh3 Result { get; private set; }

        /// <summary>Canonical lexicographically sorted hull vertices (with <c>-0.0</c> normalized to <c>+0.0</c>).</summary>
        public Vector3d[] HullVertices { get; private set; } = EmptyVectors;

        /// <summary>Smallest original input index (or mesh vertex id for <see cref="SourceMesh"/>) corresponding to each entry of <see cref="HullVertices"/>.</summary>
        public int[] HullVertexIndices { get; private set; } = EmptyInts;

        /// <summary>Canonical outward-oriented triangles indexed into <see cref="HullVertices"/>.</summary>
        public Index3i[] HullTriangles { get; private set; } = EmptyTris;

        /// <summary>Canonical outward-oriented CCW polygonal facets (or 3-vertex triangles when <see cref="MergeCoplanarFaces"/> is false) indexed into <see cref="HullVertices"/>.</summary>
        public int[][] HullFacets { get; private set; } = EmptyFacets;

        /// <summary>
        /// Exact hull volume rounded once to nearest IEEE-754 double via <see cref="ExactPoint3.ToDouble"/>. Computed on first access
        /// (as <see cref="ComputeExactVolume"/>), outside <see cref="Cancellation"/>: it can take longer than <see cref="Compute()"/>.
        /// </summary>
        public double Volume => exactVolume()?.Value ?? 0.0;

        // the hull as computed (the public arrays belong to the caller) and, once asked for, its volume
        Vector3d[] volumeVertices;
        Index3i[] volumeTriangles;
        volatile ExactVolume volume;   // immutable, published whole

        sealed class ExactVolume
        {
            public BigInteger Numerator, Denominator;
            public double Value;
        }

        ExactVolume exactVolume()
        {
            ExactVolume v = volume;
            if (v == null && Status == HullStatus.Success) {
                v = new ExactVolume();
                computeExactVolume(volumeVertices, volumeTriangles, out v.Numerator, out v.Denominator);
                v.Value = ExactPoint3.ToDouble(v.Numerator, v.Denominator, 0);
                volume = v;
            }
            return v;
        }

        /// <summary>The hull volume summed in double precision, for callers that build many hulls and only compare them.</summary>
        internal double FastVolume()
        {
            double sum = 0.0;
            if (HullVertices.Length == 0)
                return sum;
            Vector3d o = HullVertices[0];
            for (int i = 0; i < HullTriangles.Length; ++i) {
                Index3i t = HullTriangles[i];
                if (t.a != 0)       // (the vertex 0 is the smallest index, first after RotateTriMin)
                    sum += (HullVertices[t.a] - o).Dot((HullVertices[t.b] - o).Cross(HullVertices[t.c] - o));
            }
            return sum / 6.0;
        }

        // SurfaceArea in plain double precision: triangles without area give rounding noise instead of an exact zero. For callers
        // that only compare sizes; not cached.
        internal double FastSurfaceArea()
        {
            double sum = 0.0;
            for (int i = 0; i < HullTriangles.Length; ++i) {
                Index3i t = HullTriangles[i];
                Vector3d a = HullVertices[t.a];
                sum += (HullVertices[t.b] - a).Cross(HullVertices[t.c] - a).Length;
            }
            return 0.5 * sum;
        }

        /// <summary>
        /// Surface area summed over <see cref="HullTriangles"/> in double precision. Computed on first access:
        /// it costs more than the exact volume, and callers that build many hulls mostly never read it.
        /// </summary>
        public double SurfaceArea {
            get {
                if (!hasSurfaceArea && Status == HullStatus.Success) {
                    surfaceArea = computeArea(HullVertices, HullTriangles);
                    hasSurfaceArea = true;   // volatile: published after the value
                }
                return surfaceArea;
            }
        }
        double surfaceArea;
        volatile bool hasSurfaceArea;

        /// <summary>Number of orientation tests, those decided by the plane filter included, during the most recent <see cref="Compute()"/> call.</summary>
        public long Orient3dCalls { get; private set; }

        /// <summary>Number of arbitrary-precision <see cref="BigInteger"/> fallback evaluations (always 0 for double-precision hulls).</summary>
        public long BigIntFallbackCalls { get; private set; }

        static readonly Vector3d[] EmptyVectors = new Vector3d[0];
        static readonly int[] EmptyInts = new int[0];
        static readonly Index3i[] EmptyTris = new Index3i[0];
        static readonly int[][] EmptyFacets = new int[0][];

        /// <summary>Construct a 3D convex hull builder for a list of 3D points.</summary>
        public ConvexHull3(IReadOnlyList<Vector3d> points)
        {
            Points = points;
        }

        /// <summary>Construct a 3D convex hull builder for the triangle-referenced vertices of a mesh. Finiteness is validated on all vertices of the mesh.</summary>
        public ConvexHull3(DMesh3 mesh)
        {
            SourceMesh = mesh;
        }

        /// <summary>Compute and return the 3D convex hull mesh for <paramref name="points"/>, or throw <see cref="InvalidOperationException"/> if computation fails.</summary>
        public static DMesh3 Compute(IReadOnlyList<Vector3d> points)
        {
            var hull = new ConvexHull3(points);
            if (!hull.Compute())
                throw new InvalidOperationException("ConvexHull3.Compute failed (" + hull.Status + "): " + hull.Error);
            return hull.Result;
        }

        /// <summary>Compute and return the 3D convex hull mesh for <paramref name="mesh"/>, or throw <see cref="InvalidOperationException"/> if computation fails.</summary>
        public static DMesh3 Compute(DMesh3 mesh)
        {
            var hull = new ConvexHull3(mesh);
            if (!hull.Compute())
                throw new InvalidOperationException("ConvexHull3.Compute failed (" + hull.Status + "): " + hull.Error);
            return hull.Result;
        }

        /// <summary>
        /// Execute exact 3D Quickhull on the configured <see cref="Points"/> or <see cref="SourceMesh"/>.
        /// Safe to call repeatedly on the same instance; all previous output state is reset at the start of every call.
        /// Returns true iff <see cref="Status"/> is <see cref="HullStatus.Success"/>.
        /// </summary>
        public bool Compute()
        {
            reset();
            try {
                Cancellation.ThrowIfCancellationRequested();

                Vector3d[] uniquePts;
                int[] uniqueOrigIdx;
                if (SourceMesh != null) {
                    if (Points != null)
                        return fail(HullStatus.InvalidInput, "both Points and SourceMesh are set");
                    if (!collectFromMesh(SourceMesh, out uniquePts, out uniqueOrigIdx, out HullStatus errStatus, out string errMsg))
                        return fail(errStatus, errMsg);
                } else {
                    if (Points == null)
                        return fail(HullStatus.InvalidInput, "Points is null");
                    if (!collectFromPoints(Points, out uniquePts, out uniqueOrigIdx, out HullStatus errStatus, out string errMsg))
                        return fail(errStatus, errMsg);
                }

                if (uniquePts.Length == 0)
                    return fail(HullStatus.InvalidInput, "input has no vertices");

                var kernel = new DoubleKernel(uniquePts, MaxOrient3dCalls, Cancellation);
                try {
                    RawHull raw = RunQuickhull(ref kernel, MergeCoplanarFaces, Cancellation);
                    Orient3dCalls = kernel.Orient3dCalls;
                    BigIntFallbackCalls = kernel.BigIntCalls;
                    Dimension = raw.Dimension;

                    if (raw.Dimension < 3) {
                        Status = HullStatus.Degenerate;
                        Error = "input points have affine dimension " + raw.Dimension + " (expected 3)";
                        return false;
                    }

                    int vCount = raw.CompactToInput.Length;
                    var hullVerts = new Vector3d[vCount];
                    var hullOrigIdx = new int[vCount];
                    for (int i = 0; i < vCount; ++i) {
                        int ui = raw.CompactToInput[i];
                        hullVerts[i] = uniquePts[ui];
                        hullOrigIdx[i] = uniqueOrigIdx[ui];
                    }

                    HullVertices = hullVerts;
                    HullVertexIndices = hullOrigIdx;
                    HullTriangles = raw.Triangles;
                    HullFacets = raw.Facets;

                    volumeVertices = (Vector3d[])hullVerts.Clone();
                    volumeTriangles = (Index3i[])raw.Triangles.Clone();

                    if (BuildMesh)
                        Result = buildMeshFromArrays(hullVerts, raw.Triangles);

                    Status = HullStatus.Success;
                    return true;
                } catch (OperationCanceledException) {
                    Orient3dCalls = kernel.Orient3dCalls;
                    BigIntFallbackCalls = kernel.BigIntCalls;
                    return fail(HullStatus.Cancelled, "convex hull computation cancelled");
                } catch (BudgetExceededException ex) {
                    Orient3dCalls = kernel.Orient3dCalls;
                    BigIntFallbackCalls = kernel.BigIntCalls;
                    return fail(HullStatus.BudgetExceeded, ex.Message);
                }
            } catch (OperationCanceledException) {
                return fail(HullStatus.Cancelled, "convex hull computation cancelled");
            } catch (BudgetExceededException ex) {
                return fail(HullStatus.BudgetExceeded, ex.Message);
            }
        }

        /// <summary>Build and return a fresh closed outward-oriented <see cref="DMesh3"/> from the last successful hull, or null if <see cref="Status"/> is not <see cref="HullStatus.Success"/>.</summary>
        public DMesh3 ToDMesh()
        {
            if (Status != HullStatus.Success)
                return null;
            return buildMeshFromArrays(HullVertices, HullTriangles);
        }

        /// <summary>
        /// Output the exact reduced rational volume <c>numerator / denominator</c> (<c>denominator &gt; 0</c>, <c>gcd = 1</c>)
        /// of the last successful hull. Returns false and outputs <c>0 / 1</c> if <see cref="Status"/> is not <see cref="HullStatus.Success"/>.
        /// </summary>
        public bool ComputeExactVolume(out BigInteger numerator, out BigInteger denominator)
        {
            ExactVolume v = exactVolume();
            if (v == null) {
                numerator = BigInteger.Zero;
                denominator = BigInteger.One;
                return false;
            }
            numerator = v.Numerator;
            denominator = v.Denominator;
            return true;
        }

        /// <summary>
        /// Exact point-versus-hull classification: returns <c>-1</c> if strictly inside all hull faces,
        /// <c>0</c> if on the boundary (coplanar with at least one face and behind/on all others),
        /// or <c>+1</c> if strictly outside at least one face. Uses exact <see cref="ExactPredicates.Orient3d"/>.
        /// </summary>
        public int PointLocation(Vector3d p)
        {
            if (Status != HullStatus.Success)
                throw new InvalidOperationException("ConvexHull3.PointLocation requires Status == Success (got " + Status + ")");
            if (!isFinite(p.x) || !isFinite(p.y) || !isFinite(p.z))
                throw new ArgumentException("ConvexHull3.PointLocation: point contains non-finite coordinates", nameof(p));
            Vector3d pn = normalizeVector(p);
            bool onBoundary = false;
            for (int i = 0; i < HullFacets.Length; ++i) {
                int[] f = HullFacets[i];
                int s = ExactPredicates.Orient3d(HullVertices[f[0]], HullVertices[f[1]], HullVertices[f[2]], pn);
                if (s > 0)
                    return 1;
                if (s == 0)
                    onBoundary = true;
            }
            return onBoundary ? 0 : -1;
        }

        /// <summary>
        /// Return the index into <see cref="HullVertices"/> (and <see cref="HullVertexIndices"/>) maximizing
        /// <c>dir.Dot(HullVertices[i])</c>. Ties are broken deterministically by smallest index.
        /// </summary>
        public int SupportIndex(Vector3d dir)
        {
            if (Status != HullStatus.Success)
                throw new InvalidOperationException("ConvexHull3.SupportIndex requires Status == Success (got " + Status + ")");
            if (!isFinite(dir.x) || !isFinite(dir.y) || !isFinite(dir.z))
                throw new ArgumentException("ConvexHull3.SupportIndex: direction contains non-finite coordinates", nameof(dir));
            Vector3d dn = normalizeVector(dir);
            if (dn.x == 0.0 && dn.y == 0.0 && dn.z == 0.0)
                return 0;

            int eDir = int.MinValue;
            int minDir = int.MaxValue;
            updateExpRange(dn.x, ref minDir, ref eDir);
            updateExpRange(dn.y, ref minDir, ref eDir);
            updateExpRange(dn.z, ref minDir, ref eDir);

            int eVert = int.MinValue;
            int minVert = int.MaxValue;
            for (int i = 0; i < HullVertices.Length; ++i) {
                Vector3d v = HullVertices[i];
                updateExpRange(v.x, ref minVert, ref eVert);
                updateExpRange(v.y, ref minVert, ref eVert);
                updateExpRange(v.z, ref minVert, ref eVert);
            }
            if (eVert == int.MinValue)
                return 0;

            bool extremeRange = (minDir - eDir < -1022) || (minVert - eVert < -1022);
            if (extremeRange) {
                int bestExact = 0;
                for (int i = 1; i < HullVertices.Length; ++i) {
                    if (compareDotExact(HullVertices[i], HullVertices[bestExact], dn) > 0)
                        bestExact = i;
                }
                return bestExact;
            }

            Vector3d dS = scaleVector(dn, -eDir);
            Vector3d v0S = scaleVector(HullVertices[0], -eVert);
            double bestDot = v0S.x * dS.x + v0S.y * dS.y + v0S.z * dS.z;
            double bestAbs = Math.Abs(v0S.x * dS.x) + Math.Abs(v0S.y * dS.y) + Math.Abs(v0S.z * dS.z);
            bool bestSub = isProductSubnormal(v0S.x, dS.x) || isProductSubnormal(v0S.y, dS.y) || isProductSubnormal(v0S.z, dS.z);
            int bestIdx = 0;
            for (int i = 1; i < HullVertices.Length; ++i) {
                Vector3d vS = scaleVector(HullVertices[i], -eVert);
                double tx = vS.x * dS.x;
                double ty = vS.y * dS.y;
                double tz = vS.z * dS.z;
                double d = tx + ty + tz;
                double absSum = Math.Abs(tx) + Math.Abs(ty) + Math.Abs(tz);
                bool sub = isProductSubnormal(vS.x, dS.x) || isProductSubnormal(vS.y, dS.y) || isProductSubnormal(vS.z, dS.z);
                if (bestSub || sub) {
                    if (compareDotExact(HullVertices[i], HullVertices[bestIdx], dn) > 0) {
                        bestIdx = i;
                        bestDot = d;
                        bestAbs = absSum;
                        bestSub = sub;
                    }
                    continue;
                }
                double err = 16.0 * ExactPredicates.Epsilon * (absSum + bestAbs);
                if (d > bestDot + err) {
                    bestIdx = i;
                    bestDot = d;
                    bestAbs = absSum;
                    bestSub = false;
                } else if (d >= bestDot - err) {
                    if (compareDotExact(HullVertices[i], HullVertices[bestIdx], dn) > 0) {
                        bestIdx = i;
                        bestDot = d;
                        bestAbs = absSum;
                        bestSub = false;
                    }
                }
            }
            return bestIdx;
        }

        static bool isProductSubnormal(double a, double b)
        {
            if (a == 0.0 || b == 0.0)
                return false;
            double p = a * b;
            return p == 0.0 || Math.Abs(p) < 1e-200;
        }

        static void updateExpRange(double v, ref int eMin, ref int eMax)
        {
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero)
                return;
            if (e < eMin)
                eMin = e;
            int top = e + (int)ExactPoint3.BitLength(m);
            if (top > eMax)
                eMax = top;
        }

        static int compareDotExact(Vector3d a, Vector3d b, Vector3d dir)
        {
            ExactPoint3.Decompose(dir.x, out BigInteger dxm, out int dxe);
            ExactPoint3.Decompose(dir.y, out BigInteger dym, out int dye);
            ExactPoint3.Decompose(dir.z, out BigInteger dzm, out int dze);

            ExactPoint3.Decompose(a.x, out BigInteger axm, out int axe);
            ExactPoint3.Decompose(a.y, out BigInteger aym, out int aye);
            ExactPoint3.Decompose(a.z, out BigInteger azm, out int aze);

            ExactPoint3.Decompose(b.x, out BigInteger bxm, out int bxe);
            ExactPoint3.Decompose(b.y, out BigInteger bym, out int bye);
            ExactPoint3.Decompose(b.z, out BigInteger bzm, out int bze);

            BigInteger t0 = dxm * axm; int e0 = dxe + axe;
            BigInteger t1 = -(dxm * bxm); int e1 = dxe + bxe;
            BigInteger t2 = dym * aym; int e2 = dye + aye;
            BigInteger t3 = -(dym * bym); int e3 = dye + bye;
            BigInteger t4 = dzm * azm; int e4 = dze + aze;
            BigInteger t5 = -(dzm * bzm); int e5 = dze + bze;

            int minE = int.MaxValue;
            if (!t0.IsZero && e0 < minE) minE = e0;
            if (!t1.IsZero && e1 < minE) minE = e1;
            if (!t2.IsZero && e2 < minE) minE = e2;
            if (!t3.IsZero && e3 < minE) minE = e3;
            if (!t4.IsZero && e4 < minE) minE = e4;
            if (!t5.IsZero && e5 < minE) minE = e5;
            if (minE == int.MaxValue)
                return 0;

            BigInteger sum = BigInteger.Zero;
            if (!t0.IsZero) sum += t0 << (e0 - minE);
            if (!t1.IsZero) sum += t1 << (e1 - minE);
            if (!t2.IsZero) sum += t2 << (e2 - minE);
            if (!t3.IsZero) sum += t3 << (e3 - minE);
            if (!t4.IsZero) sum += t4 << (e4 - minE);
            if (!t5.IsZero) sum += t5 << (e5 - minE);
            return sum.Sign;
        }

        /// <summary>Return the hull vertex maximizing <c>dir.Dot(v)</c>.</summary>
        public Vector3d Support(Vector3d dir)
        {
            return HullVertices[SupportIndex(dir)];
        }

        /// <summary>
        /// Exact test deciding whether <paramref name="mesh"/> is a closed, consistently outward-oriented,
        /// strictly positive-volume, manifold convex polyhedral boundary with finite vertices.
        /// Returns false if invalid, non-convex, degenerate, or cancelled.
        /// </summary>
        public static bool IsClosedMeshConvex(DMesh3 mesh, CancellationToken cancellation = default(CancellationToken))
        {
            return IsClosedMeshConvex(mesh, out _, cancellation);
        }

        /// <summary>
        /// Exact test deciding whether <paramref name="mesh"/> is a closed, consistently outward-oriented,
        /// strictly positive-volume, manifold convex polyhedral boundary with finite vertices.
        /// When the check reaches the hull step, <paramref name="hull"/> receives the computed <see cref="ConvexHull3"/>
        /// instance (with <see cref="BuildMesh"/> set to false); on earlier topological, finiteness, or dihedral
        /// rejections <paramref name="hull"/> is null.
        /// </summary>
        public static bool IsClosedMeshConvex(DMesh3 mesh, out ConvexHull3 hull, CancellationToken cancellation = default(CancellationToken))
        {
            hull = null;
            if (mesh == null || mesh.TriangleCount < 4)
                return false;
            if (cancellation.IsCancellationRequested)
                return false;

            int finIter = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if ((finIter++ & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                Vector3d v = mesh.GetVertex(vid);
                if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z))
                    return false;
            }

            // Weld exact duplicate triangle-referenced vertices (normalizing -0.0 to +0.0).
            var coordToLocal = new Dictionary<Vector3dExactKey, int>();
            var uniquePts = new List<Vector3d>();
            var vidToLocal = new int[mesh.MaxVertexID];
            var usedVid = new bool[mesh.MaxVertexID];
            var activeTris = new List<Index3i>(mesh.TriangleCount);

            int triIter = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if ((triIter++ & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                Index3i f = mesh.GetTriangle(tid);
                int a = mapOrAddLocal(mesh, f.a, usedVid, vidToLocal, coordToLocal, uniquePts);
                int b = mapOrAddLocal(mesh, f.b, usedVid, vidToLocal, coordToLocal, uniquePts);
                int c = mapOrAddLocal(mesh, f.c, usedVid, vidToLocal, coordToLocal, uniquePts);
                if (a == b || b == c || c == a)
                    return false;
                activeTris.Add(RotateTriMin(new Index3i(a, b, c)));
            }

            if (activeTris.Count < 4 || uniquePts.Count < 4)
                return false;

            // Require closed manifold edges (exact count 2, opposite half-edge orientations) with no duplicate identical triangles.
            var seenTris = new HashSet<Index3i>();
            var edgeAdj = new Dictionary<long, DihedralEdge>(EdgeKeyComparer.Instance);
            for (int i = 0; i < activeTris.Count; ++i) {
                if ((i & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                Index3i f = activeTris[i];
                if (!seenTris.Add(f))
                    return false;
                if (!recordDihedralEdge(edgeAdj, f.a, f.b, f.c, i) ||
                    !recordDihedralEdge(edgeAdj, f.b, f.c, f.a, i) ||
                    !recordDihedralEdge(edgeAdj, f.c, f.a, f.b, i))
                    return false;
            }

            // Require genus-0 closed sphere Euler characteristic V - E + F = 2.
            if (uniquePts.Count - edgeAdj.Count + activeTris.Count != 2)
                return false;

            // Require consistent outward orientation and no strictly reflex dihedral edges.
            int edgeIter = 0;
            foreach (var kv in edgeAdj) {
                if ((edgeIter++ & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                DihedralEdge e = kv.Value;
                if (e.Count != 2 || e.FwdOpp < 0 || e.RevOpp < 0 || e.FwdTri < 0 || e.RevTri < 0)
                    return false;
                int u = (int)(kv.Key >> 32);
                int v = (int)(kv.Key & 0xFFFFFFFFL);
                if (ExactPredicates.Orient3d(uniquePts[u], uniquePts[v], uniquePts[e.FwdOpp], uniquePts[e.RevOpp]) > 0)
                    return false;
            }

            // Require a single edge-connected component (rejects disjoint shells and bowtie-attached degenerate components).
            var visitedTri = new bool[activeTris.Count];
            var triQueue = new Queue<int>();
            visitedTri[0] = true;
            triQueue.Enqueue(0);
            int visitedCount = 0;
            while (triQueue.Count > 0) {
                if ((visitedCount & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                int tidx = triQueue.Dequeue();
                visitedCount++;
                Index3i f = activeTris[tidx];
                enqueueTwinTri(edgeAdj, f.a, f.b, tidx, visitedTri, triQueue);
                enqueueTwinTri(edgeAdj, f.b, f.c, tidx, visitedTri, triQueue);
                enqueueTwinTri(edgeAdj, f.c, f.a, tidx, visitedTri, triQueue);
            }
            if (visitedCount != activeTris.Count)
                return false;

            // Require every vertex link to be a single triangle fan cycle (rejects bowtie vertices).
            var vTriCount = new int[uniquePts.Count];
            var vAnyTri = new int[uniquePts.Count];
            for (int i = 0; i < vAnyTri.Length; ++i)
                vAnyTri[i] = -1;
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                vTriCount[f.a]++; if (vAnyTri[f.a] < 0) vAnyTri[f.a] = i;
                vTriCount[f.b]++; if (vAnyTri[f.b] < 0) vAnyTri[f.b] = i;
                vTriCount[f.c]++; if (vAnyTri[f.c] < 0) vAnyTri[f.c] = i;
            }
            for (int v = 0; v < uniquePts.Count; ++v) {
                if ((v & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                int startTri = vAnyTri[v];
                int curTri = startTri;
                int steps = 0;
                while (true) {
                    Index3i f = activeTris[curTri];
                    int nextV = (f.a == v) ? f.b : ((f.b == v) ? f.c : f.a);
                    long key = v < nextV ? ((long)v << 32) | (uint)nextV : ((long)nextV << 32) | (uint)v;
                    DihedralEdge e = edgeAdj[key];
                    curTri = (e.FwdTri == curTri) ? e.RevTri : e.FwdTri;
                    steps++;
                    if (steps > vTriCount[v])
                        return false;
                    if (curTri == startTri)
                        break;
                }
                if (steps != vTriCount[v])
                    return false;
            }

            // Build exact common 2^eMin integer grid over uniquePts (shifted by gridPts[0]).
            ExactInt3[] gridPts = buildShiftedIntegerGrid(uniquePts, out _);
            BigInteger vol6Mesh = computeVolume6(gridPts, activeTris);
            if (vol6Mesh.Sign <= 0)
                return false;

            // Compute exact convex hull over the input mesh so out hull exposes SourceMesh and real vertex IDs.
            var candidate = new ConvexHull3(mesh) {
                MergeCoplanarFaces = true,
                BuildMesh = false,
                Cancellation = cancellation
            };
            bool ok = candidate.Compute();
            hull = candidate;
            if (!ok)
                return false;

            // Require exact volume equality (rejects double-wrapped shells with edge midpoints, interior cavities, etc.).
            var hullTrisMapped = new Index3i[candidate.HullTriangles.Length];
            for (int i = 0; i < hullTrisMapped.Length; ++i) {
                Index3i ht = candidate.HullTriangles[i];
                hullTrisMapped[i] = new Index3i(
                    vidToLocal[candidate.HullVertexIndices[ht.a]],
                    vidToLocal[candidate.HullVertexIndices[ht.b]],
                    vidToLocal[candidate.HullVertexIndices[ht.c]]);
            }
            BigInteger vol6Hull = computeVolume6(gridPts, hullTrisMapped);
            if (vol6Mesh != vol6Hull)
                return false;

            // Require every mesh triangle to lie on one of the hull facet supporting planes.
            var hullPlanes = new HashSet<ExactPlaneKey>();
            for (int i = 0; i < candidate.HullFacets.Length; ++i) {
                int[] facet = candidate.HullFacets[i];
                ExactInt3 a = gridPts[vidToLocal[candidate.HullVertexIndices[facet[0]]]];
                ExactInt3 b = gridPts[vidToLocal[candidate.HullVertexIndices[facet[1]]]];
                ExactInt3 c = gridPts[vidToLocal[candidate.HullVertexIndices[facet[2]]]];
                ExactInt3 n = ExactInt3.Cross(b - a, c - a);
                if (!n.IsZero)
                    hullPlanes.Add(ExactPlaneKey.Create(n.X, n.Y, n.Z, ExactInt3.Dot(n, a)));
            }

            for (int i = 0; i < activeTris.Count; ++i) {
                if ((i & 255) == 0 && cancellation.IsCancellationRequested)
                    return false;
                Index3i f = activeTris[i];
                ExactInt3 a = gridPts[f.a];
                ExactInt3 b = gridPts[f.b];
                ExactInt3 c = gridPts[f.c];
                ExactInt3 n = ExactInt3.Cross(b - a, c - a);
                if (n.IsZero) {
                    bool onPlane = false;
                    foreach (ExactPlaneKey pk in hullPlanes) {
                        if (pk.NX * a.X + pk.NY * a.Y + pk.NZ * a.Z == pk.D &&
                            pk.NX * b.X + pk.NY * b.Y + pk.NZ * b.Z == pk.D &&
                            pk.NX * c.X + pk.NY * c.Y + pk.NZ * c.Z == pk.D) {
                            onPlane = true;
                            break;
                        }
                    }
                    if (!onPlane)
                        return false;
                    continue;
                }
                ExactPlaneKey key = ExactPlaneKey.Create(n.X, n.Y, n.Z, ExactInt3.Dot(n, a));
                if (!hullPlanes.Contains(key))
                    return false;
            }

            return true;
        }

        void reset()
        {
            Status = HullStatus.NotComputed;
            Error = string.Empty;
            Dimension = -1;
            Result = null;
            HullVertices = EmptyVectors;
            HullVertexIndices = EmptyInts;
            HullTriangles = EmptyTris;
            HullFacets = EmptyFacets;
            surfaceArea = 0.0;
            hasSurfaceArea = false;
            Orient3dCalls = 0;
            BigIntFallbackCalls = 0;
            volumeVertices = null;
            volumeTriangles = null;
            volume = null;
        }

        bool fail(HullStatus status, string message)
        {
            Status = status;
            Error = message;
            return false;
        }

        bool collectFromPoints(IReadOnlyList<Vector3d> pts, out Vector3d[] uniquePts, out int[] uniqueOrigIdx, out HullStatus errStatus, out string errMsg)
        {
            uniquePts = EmptyVectors;
            uniqueOrigIdx = EmptyInts;
            errStatus = HullStatus.InvalidInput;
            errMsg = string.Empty;

            int count = pts.Count;
            if (count == 0) {
                errMsg = "Points is empty";
                return false;
            }
            if (MaxInputPoints > 0 && count > MaxInputPoints) {
                errStatus = HullStatus.BudgetExceeded;
                errMsg = "input point count " + count + " exceeds MaxInputPoints " + MaxInputPoints;
                return false;
            }

            var items = new IndexedPoint[count];
            for (int i = 0; i < count; ++i) {
                if ((i & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Vector3d v = pts[i];
                if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z)) {
                    errMsg = "point " + i + " contains non-finite coordinates";
                    return false;
                }
                items[i] = new IndexedPoint(normalizeVector(v), i);
            }

            deduplicateAndSort(items, out uniquePts, out uniqueOrigIdx);
            return true;
        }

        bool collectFromMesh(DMesh3 mesh, out Vector3d[] uniquePts, out int[] uniqueOrigIdx, out HullStatus errStatus, out string errMsg)
        {
            uniquePts = EmptyVectors;
            uniqueOrigIdx = EmptyInts;
            errStatus = HullStatus.InvalidInput;
            errMsg = string.Empty;

            // Validate finiteness on ALL vertices of the mesh (including unreferenced ones).
            int vi = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if ((vi++ & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Vector3d v = mesh.GetVertex(vid);
                if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z)) {
                    errMsg = "mesh vertex " + vid + " contains non-finite coordinates";
                    return false;
                }
            }

            if (mesh.TriangleCount == 0) {
                errMsg = "SourceMesh has no triangles";
                return false;
            }

            // Collect ONLY triangle-referenced vertices.
            var used = new bool[mesh.MaxVertexID];
            var items = new List<IndexedPoint>(mesh.VertexCount);
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if ((ti++ & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Index3i f = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int vid = f[k];
                    if (used[vid]) continue;
                    used[vid] = true;
                    items.Add(new IndexedPoint(normalizeVector(mesh.GetVertex(vid)), vid));
                }
            }

            if (MaxInputPoints > 0 && items.Count > MaxInputPoints) {
                errStatus = HullStatus.BudgetExceeded;
                errMsg = "referenced vertex count " + items.Count + " exceeds MaxInputPoints " + MaxInputPoints;
                return false;
            }

            deduplicateAndSort(items.ToArray(), out uniquePts, out uniqueOrigIdx);
            return true;
        }

        static void deduplicateAndSort(IndexedPoint[] items, out Vector3d[] uniquePts, out int[] uniqueOrigIdx)
        {
            // By x first (the sort of doubles is much faster than one with a comparison), then the runs of equal x.
            int n = items.Length;
            var xs = new double[n];
            for (int i = 0; i < n; ++i)
                xs[i] = items[i].P.x;
            Array.Sort(xs, items);
            for (int i = 0; i < n; ) {
                int end = i + 1;
                while (end < n && xs[end] == xs[i])
                    end++;
                if (end - i > 1)
                    Array.Sort(items, i, end - i, IndexedPointOrder);
                i = end;
            }
            var pts = new List<Vector3d>(n);
            var idxs = new List<int>(n);
            for (int i = 0; i < n; ++i) {
                if (i == 0 || compareVectorExact(items[i].P, items[i - 1].P) != 0) {
                    pts.Add(items[i].P);
                    idxs.Add(items[i].OrigIndex);
                }
            }
            uniquePts = pts.ToArray();
            uniqueOrigIdx = idxs.ToArray();
        }

        static readonly IComparer<IndexedPoint> IndexedPointOrder = Comparer<IndexedPoint>.Create(compareIndexedPoint);

        static int compareIndexedPoint(IndexedPoint a, IndexedPoint b)
        {
            int c = compareVectorExact(a.P, b.P);
            if (c != 0) return c;
            return a.OrigIndex.CompareTo(b.OrigIndex);
        }

        static int compareVectorExact(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }

        static bool isFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        static Vector3d normalizeVector(Vector3d v)
        {
            return new Vector3d(v.x == 0.0 ? 0.0 : v.x, v.y == 0.0 ? 0.0 : v.y, v.z == 0.0 ? 0.0 : v.z);
        }

        static int mapOrAddLocal(
            DMesh3 mesh,
            int vid,
            bool[] usedVid,
            int[] vidToLocal,
            Dictionary<Vector3dExactKey, int> coordToLocal,
            List<Vector3d> uniquePts)
        {
            if (usedVid[vid])
                return vidToLocal[vid];
            usedVid[vid] = true;
            Vector3d v = normalizeVector(mesh.GetVertex(vid));
            var key = new Vector3dExactKey(v);
            if (!coordToLocal.TryGetValue(key, out int localId)) {
                localId = uniquePts.Count;
                coordToLocal[key] = localId;
                uniquePts.Add(v);
            }
            vidToLocal[vid] = localId;
            return localId;
        }

        static bool recordDihedralEdge(Dictionary<long, DihedralEdge> adj, int u, int v, int opp, int triIdx)
        {
            long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
            if (!adj.TryGetValue(key, out DihedralEdge e))
                e = new DihedralEdge(-1, -1, -1, -1, 0);
            if (e.Count >= 2)
                return false;
            if (u < v) {
                if (e.FwdOpp >= 0) return false;
                e.FwdOpp = opp;
                e.FwdTri = triIdx;
            } else {
                if (e.RevOpp >= 0) return false;
                e.RevOpp = opp;
                e.RevTri = triIdx;
            }
            e.Count++;
            adj[key] = e;
            return true;
        }

        static void enqueueTwinTri(Dictionary<long, DihedralEdge> adj, int u, int v, int curTri, bool[] visited, Queue<int> queue)
        {
            long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
            DihedralEdge e = adj[key];
            int twin = (e.FwdTri == curTri) ? e.RevTri : e.FwdTri;
            if (twin >= 0 && !visited[twin]) {
                visited[twin] = true;
                queue.Enqueue(twin);
            }
        }

        static DMesh3 buildMeshFromArrays(Vector3d[] verts, Index3i[] tris)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < verts.Length; ++i)
                mesh.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                int tid = mesh.AppendTriangle(t.a, t.b, t.c);
                if (tid < 0)
                    throw new InvalidOperationException("ConvexHull3: failed to append hull triangle " + i + " (code " + tid + ")");
            }
            return mesh;
        }

        static void computeExactVolume(
            Vector3d[] verts,
            Index3i[] tris,
            out BigInteger num,
            out BigInteger den)
        {
            ExactInt3[] gridPts = buildShiftedIntegerGrid(verts, out int eMin);
            BigInteger vol6 = computeVolume6(gridPts, tris);
            BigInteger rawNum;
            BigInteger rawDen;
            if (eMin >= 0) {
                rawNum = vol6 << (3 * eMin);
                rawDen = new BigInteger(6);
            } else {
                rawNum = vol6;
                rawDen = new BigInteger(6) << (-3 * eMin);
            }
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(rawNum), rawDen);
            if (!g.IsOne && !g.IsZero) {
                rawNum /= g;
                rawDen /= g;
            }
            num = rawNum;
            den = rawDen;
        }

        static double computeArea(Vector3d[] verts, Index3i[] tris)
        {
            // Compute each triangle's area scale-safely (with exact BigInteger cross product on wide/cancelling triangles),
            // normalize each term to (m in [0.5, 1), exp), and sum relative to maxExp for 2^k bit-identity.
            var triMant = new double[tris.Length];
            var triExp = new int[tris.Length];
            int maxExp = int.MinValue;
            for (int i = 0; i < tris.Length; ++i) {
                Index3i f = tris[i];
                computeTriangleAreaTerm(verts[f.a], verts[f.b], verts[f.c], out double tm, out int te);
                triMant[i] = tm;
                triExp[i] = te;
                if (tm > 0.0 && te > maxExp)
                    maxExp = te;
            }
            if (maxExp == int.MinValue)
                return 0.0;
            double sum = 0.0;
            for (int i = 0; i < tris.Length; ++i) {
                if (triMant[i] > 0.0)
                    sum += ExactPoint3.ScaleB(triMant[i], triExp[i] - maxExp);
            }
            return ExactPoint3.ScaleB(sum, maxExp);
        }

        static void computeTriangleAreaTerm(Vector3d va, Vector3d vb, Vector3d vc, out double normMant, out int exp)
        {
            int eMinT = int.MaxValue;
            int eMaxT = int.MinValue;
            updateExpRange(va.x, ref eMinT, ref eMaxT);
            updateExpRange(va.y, ref eMinT, ref eMaxT);
            updateExpRange(va.z, ref eMinT, ref eMaxT);
            updateExpRange(vb.x, ref eMinT, ref eMaxT);
            updateExpRange(vb.y, ref eMinT, ref eMaxT);
            updateExpRange(vb.z, ref eMinT, ref eMaxT);
            updateExpRange(vc.x, ref eMinT, ref eMaxT);
            updateExpRange(vc.y, ref eMinT, ref eMaxT);
            updateExpRange(vc.z, ref eMinT, ref eMaxT);
            if (eMaxT == int.MinValue) {
                normMant = 0.0;
                exp = 0;
                return;
            }

            if (eMaxT - eMinT <= 40) {
                Vector3d a = scaleVector(va, -eMaxT);
                Vector3d b = scaleVector(vb, -eMaxT);
                Vector3d c = scaleVector(vc, -eMaxT);
                Vector3d u = b - a;
                Vector3d v = c - a;
                double clen = u.Cross(v).Length;
                double ul = u.Length;
                double vl = v.Length;
                if (clen > 1e-6 * ul * vl) {
                    normalizeDoublePow2(0.5 * clen, 2 * eMaxT, out normMant, out exp);
                    return;
                }
            }

            // Exact BigInteger cross product on the triangle's local 2^eMinT grid (no overflow or cancellation).
            BigInteger ax = toGridInt(va.x, eMinT), ay = toGridInt(va.y, eMinT), az = toGridInt(va.z, eMinT);
            BigInteger ux = toGridInt(vb.x, eMinT) - ax, uy = toGridInt(vb.y, eMinT) - ay, uz = toGridInt(vb.z, eMinT) - az;
            BigInteger vx = toGridInt(vc.x, eMinT) - ax, vy = toGridInt(vc.y, eMinT) - ay, vz = toGridInt(vc.z, eMinT) - az;
            BigInteger cx = uy * vz - uz * vy;
            BigInteger cy = uz * vx - ux * vz;
            BigInteger cz = ux * vy - uy * vx;

            long bx = ExactPoint3.BitLength(cx);
            long by = ExactPoint3.BitLength(cy);
            long bz = ExactPoint3.BitLength(cz);
            long maxB = bx > by ? (bx > bz ? bx : bz) : (by > bz ? by : bz);
            if (maxB == 0) {
                normMant = 0.0;
                exp = 0;
                return;
            }
            int drop = maxB > 500 ? (int)(maxB - 500) : 0;
            double fx = ExactPoint3.ToDoubleNearest(drop > 0 ? cx >> drop : cx);
            double fy = ExactPoint3.ToDoubleNearest(drop > 0 ? cy >> drop : cy);
            double fz = ExactPoint3.ToDoubleNearest(drop > 0 ? cz >> drop : cz);
            double maxF = Math.Max(Math.Abs(fx), Math.Max(Math.Abs(fy), Math.Abs(fz)));
            double nx = fx / maxF, ny = fy / maxF, nz = fz / maxF;
            double areaScaled = 0.5 * maxF * Math.Sqrt(nx * nx + ny * ny + nz * nz);
            normalizeDoublePow2(areaScaled, drop + 2 * eMinT, out normMant, out exp);
        }

        static void normalizeDoublePow2(double v, int baseExp, out double normMant, out int exp)
        {
            if (v == 0.0) {
                normMant = 0.0;
                exp = 0;
                return;
            }
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            int top = e + (int)ExactPoint3.BitLength(m);
            normMant = ExactPoint3.ScaleB(v, -top);
            exp = baseExp + top;
        }

        static void updateMaxTopExp(double v, ref int eScale)
        {
            // |v| < 2^top; a normal double has it in its exponent bits.
            int biased = (int)((BitConverter.DoubleToInt64Bits(v) >> 52) & 0x7FF);
            int top = biased - 1022;
            if (biased == 0) {
                ExactPoint3.Decompose(v, out BigInteger m, out int e);
                if (m.IsZero)
                    return;
                top = e + (int)ExactPoint3.BitLength(m);
            }
            if (top > eScale)
                eScale = top;
        }

        static Vector3d scaleVector(Vector3d v, int exp)
        {
            return new Vector3d(
                ExactPoint3.ScaleB(v.x, exp),
                ExactPoint3.ScaleB(v.y, exp),
                ExactPoint3.ScaleB(v.z, exp));
        }

        static ExactInt3[] buildShiftedIntegerGrid(IReadOnlyList<Vector3d> verts, out int eMin)
        {
            eMin = int.MaxValue;
            for (int i = 0; i < verts.Count; ++i) {
                Vector3d v = verts[i];
                updateMinExp(v.x, ref eMin);
                updateMinExp(v.y, ref eMin);
                updateMinExp(v.z, ref eMin);
            }
            if (eMin == int.MaxValue)
                eMin = 0;

            var grid = new ExactInt3[verts.Count];
            ExactInt3 p0 = new ExactInt3(
                toGridInt(verts[0].x, eMin),
                toGridInt(verts[0].y, eMin),
                toGridInt(verts[0].z, eMin));
            grid[0] = ExactInt3.Zero;
            for (int i = 1; i < verts.Count; ++i) {
                Vector3d v = verts[i];
                grid[i] = new ExactInt3(
                    toGridInt(v.x, eMin) - p0.X,
                    toGridInt(v.y, eMin) - p0.Y,
                    toGridInt(v.z, eMin) - p0.Z);
            }
            return grid;
        }

        static void updateMinExp(double v, ref int eMin)
        {
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero && e < eMin)
                eMin = e;
        }

        static BigInteger toGridInt(double v, int eMin)
        {
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero)
                return BigInteger.Zero;
            return m << (e - eMin);
        }

        static BigInteger computeVolume6(ExactInt3[] pts, IReadOnlyList<Index3i> tris)
        {
            BigInteger sum = BigInteger.Zero;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = tris[i];
                ExactInt3 a = pts[f.a];
                ExactInt3 b = pts[f.b];
                ExactInt3 c = pts[f.c];
                sum += ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
            }
            return sum;
        }

        internal static Index3i RotateTriMin(Index3i f)
        {
            if (f.a <= f.b && f.a <= f.c) return f;
            if (f.b <= f.a && f.b <= f.c) return new Index3i(f.b, f.c, f.a);
            return new Index3i(f.c, f.a, f.b);
        }

        static long directedEdgeKey(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        static void addOrCancelDirectedEdge(HashSet<long> edges, int u, int v)
        {
            long rev = directedEdgeKey(v, u);
            if (edges.Contains(rev))
                edges.Remove(rev);
            else
                edges.Add(directedEdgeKey(u, v));
        }

        readonly struct IndexedPoint
        {
            public readonly Vector3d P;
            public readonly int OrigIndex;

            public IndexedPoint(Vector3d p, int origIndex)
            {
                P = p;
                OrigIndex = origIndex;
            }
        }

        readonly struct Vector3dExactKey : IEquatable<Vector3dExactKey>
        {
            readonly long bx, by, bz;

            public Vector3dExactKey(Vector3d v)
            {
                bx = BitConverter.DoubleToInt64Bits(v.x);
                by = BitConverter.DoubleToInt64Bits(v.y);
                bz = BitConverter.DoubleToInt64Bits(v.z);
            }

            public bool Equals(Vector3dExactKey other) => bx == other.bx && by == other.by && bz == other.bz;
            public override bool Equals(object obj) => obj is Vector3dExactKey && Equals((Vector3dExactKey)obj);

            public override int GetHashCode()
            {
                unchecked {
                    int h = bx.GetHashCode();
                    h = h * 31 + by.GetHashCode();
                    return h * 31 + bz.GetHashCode();
                }
            }
        }

        struct DihedralEdge
        {
            public int FwdOpp;
            public int RevOpp;
            public int FwdTri;
            public int RevTri;
            public int Count;

            public DihedralEdge(int fwdOpp, int revOpp, int fwdTri, int revTri, int count)
            {
                FwdOpp = fwdOpp;
                RevOpp = revOpp;
                FwdTri = fwdTri;
                RevTri = revTri;
                Count = count;
            }
        }

        internal sealed class BudgetExceededException : Exception
        {
            public BudgetExceededException(string message) : base(message) { }
        }

        internal interface IHullKernel
        {
            int Count { get; }
            long Orient3dCalls { get; }
            long BigIntCalls { get; }
            int Orient3d(int a, int b, int c, int d);
            int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3);
            // The plane of a face and the side of a point against it: the sign of Orient3d(a, b, c, p), counted as one call.
            void MakePlane(int a, int b, int c, out FacePlane plane);
            int Side(ref FacePlane plane, int a, int b, int c, int p);
            // The farthest of the points head, next[head], ... (-1 ends), all of them strictly outside of the face; ties: the lowest index.
            int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next);
        }

        // Plane of a face in doubles: n . (p - a) has the sign of Orient3d(a, b, c, p) where it is larger than Bound in absolute value.
        internal struct FacePlane
        {
            public double Nx, Ny, Nz, Ax, Ay, Az, Bound;
        }

        internal struct DoubleKernel : IHullKernel
        {
            readonly Vector3d[] pts;
            readonly Vector3d[] scaled;
            readonly double extent;
            readonly long maxOrient3dCalls;
            readonly CancellationToken ct;
            long orient3dCalls;

            public int Count => pts.Length;
            public long Orient3dCalls => orient3dCalls;
            public long BigIntCalls => 0;

            public DoubleKernel(Vector3d[] uniqueSortedPts, long maxOrient3dCalls, CancellationToken ct)
            {
                pts = uniqueSortedPts;
                this.maxOrient3dCalls = maxOrient3dCalls;
                this.ct = ct;
                orient3dCalls = 0;

                // Scale heuristics by 2^-eScale so |scaled| < 1.0 (zero overflow and exact 2^k scaling invariance).
                int eScale = int.MinValue;
                for (int i = 0; i < pts.Length; ++i) {
                    Vector3d v = pts[i];
                    updateMaxTopExp(v.x, ref eScale);
                    updateMaxTopExp(v.y, ref eScale);
                    updateMaxTopExp(v.z, ref eScale);
                }
                if (eScale == int.MinValue)
                    eScale = 0;

                scaled = new Vector3d[pts.Length];
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int i = 0; i < pts.Length; ++i) {
                    scaled[i] = scaleVector(pts[i], -eScale);
                    box.Contain(scaled[i]);
                }
                extent = pts.Length == 0 ? 0.0 : Math.Max(box.Max.x - box.Min.x, Math.Max(box.Max.y - box.Min.y, box.Max.z - box.Min.z));
            }

            void countCall()
            {
                orient3dCalls++;
                if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                    throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
            }

            public int Orient3d(int a, int b, int c, int d)
            {
                countCall();
                return ExactPredicates.Orient3d(pts[a], pts[b], pts[c], pts[d]);
            }

            bool isNonCollinear(int a, int b, int c)
            {
                Vector3d pa = pts[a];
                Vector3d pb = pts[b];
                Vector3d pc = pts[c];
                return ExactPredicates.Orient2d(new Vector2d(pa.x, pa.y), new Vector2d(pb.x, pb.y), new Vector2d(pc.x, pc.y)) != 0
                    || ExactPredicates.Orient2d(new Vector2d(pa.y, pa.z), new Vector2d(pb.y, pb.z), new Vector2d(pc.y, pc.z)) != 0
                    || ExactPredicates.Orient2d(new Vector2d(pa.z, pa.x), new Vector2d(pb.z, pb.x), new Vector2d(pc.z, pc.x)) != 0;
            }

            public int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3)
            {
                int n = pts.Length;
                i0 = 0;
                i1 = n - 1;
                i2 = -1;
                i3 = -1;
                if (n <= 1)
                    return 0;

                // Points are canonically sorted, so i0 = 0 and i1 = n - 1 are distinct exact extremes.
                Vector3d s0 = scaled[i0];
                Vector3d e01 = scaled[i1] - s0;
                double bestArea2 = -1.0;
                for (int i = 0; i < n; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1) continue;
                    Vector3d cross = e01.Cross(scaled[i] - s0);
                    double a2 = cross.LengthSquared;
                    if (a2 > bestArea2 && isNonCollinear(i0, i1, i)) {
                        bestArea2 = a2;
                        i2 = i;
                    }
                }
                if (i2 < 0)
                    return 1;

                Vector3d n012 = e01.Cross(scaled[i2] - s0);
                double bestVol = -1.0;
                for (int i = 0; i < n; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1 || i == i2) continue;
                    double vol = Math.Abs(n012.Dot(scaled[i] - s0));
                    if (vol > bestVol && Orient3d(i0, i1, i2, i) != 0) {
                        bestVol = vol;
                        i3 = i;
                    }
                }
                if (i3 < 0)
                    return 2;

                if (Orient3d(i0, i1, i2, i3) > 0) {
                    int tmp = i1; i1 = i2; i2 = tmp;
                }
                return 3;
            }

            // Error of n . (p - a) in doubles, u = 2^-53, m1 and m2 the largest components of b - a and c - a, E = extent (the largest
            // component of p - a): each component of n has two products with three rounding errors each and one subtraction, 8 u m1 m2;
            // over the three terms that is 24 u m1 m2 E, the differences p - a add 6 u, the products 6 u and the two sums 10 u, together
            // 46 u m1 m2 E up to second-order terms. Bound is 64 u m1 m2 E. Underflow is an absolute error of a few 2^-1074 (the
            // scaled coordinates are below 1), below 18 u m1 m2 E if m1 m2 E > 1e-280; otherwise every test is exact.
            public void MakePlane(int a, int b, int c, out FacePlane plane)
            {
                Vector3d pa = scaled[a], pb = scaled[b], pc = scaled[c];
                double ux = pb.x - pa.x, uy = pb.y - pa.y, uz = pb.z - pa.z;
                double vx = pc.x - pa.x, vy = pc.y - pa.y, vz = pc.z - pa.z;
                plane.Ax = pa.x; plane.Ay = pa.y; plane.Az = pa.z;
                plane.Nx = uy * vz - uz * vy;
                plane.Ny = uz * vx - ux * vz;
                plane.Nz = ux * vy - uy * vx;
                double m1 = Math.Max(Math.Abs(ux), Math.Max(Math.Abs(uy), Math.Abs(uz)));
                double m2 = Math.Max(Math.Abs(vx), Math.Max(Math.Abs(vy), Math.Abs(vz)));
                double size = m1 * m2 * extent;
                plane.Bound = size > 1e-280 ? 64.0 * ExactPredicates.Epsilon * size : double.PositiveInfinity;
            }

            public int Side(ref FacePlane plane, int a, int b, int c, int p)
            {
                double d = Height(ref plane, p);
                if (Math.Abs(d) > plane.Bound) {
                    countCall();
                    return d > 0.0 ? 1 : -1;
                }
                return Orient3d(a, b, c, p);
            }

            double Height(ref FacePlane plane, int p)
            {
                Vector3d q = scaled[p];
                return plane.Nx * (q.x - plane.Ax) + plane.Ny * (q.y - plane.Ay) + plane.Nz * (q.z - plane.Az);
            }

            public int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next)
            {
                int apex = -1;
                double bestDist = -1.0;
                for (int pi = head; pi >= 0; pi = next[pi]) {
                    double score = Math.Max(Height(ref plane, pi), 0.0);
                    if (score > bestDist || (score == bestDist && pi < apex)) {
                        bestDist = score;
                        apex = pi;
                    }
                }
                return apex;
            }
        }

        // The faces of a hull under construction, in arrays: three corners, three twin half-edges (3 * face + edge) and a plane per
        // face, and the points outside of each face as a list through NextPoint. Kept per thread, so that a small hull allocates little.
        sealed class HullFaces
        {
            const int MaxKeptFaces = 1 << 15;
            [ThreadStatic] static HullFaces kept;

            public int Count;
            public int[] Corners = new int[3 * 64];
            public int[] Twins = new int[3 * 64];
            public FacePlane[] Planes = new FacePlane[64];
            public int[] FirstPoint = new int[64];      // -1: no point outside
            public int[] VisibleStamp = new int[64];    // apex step (1-based) that found this face visible; 0 = none
            public bool[] Alive = new bool[64];
            public int[] NextPoint = new int[64];
            public int[] HorizonStamp = new int[64], HorizonEdge = new int[64];  // per point: the horizon edge that starts there, valid for one step

            public static HullFaces Take(int points)
            {
                HullFaces f = kept ?? new HullFaces();
                kept = null;
                f.Count = 0;
                if (f.NextPoint.Length < points) {
                    f.NextPoint = new int[2 * points];
                    f.HorizonStamp = new int[2 * points];
                    f.HorizonEdge = new int[2 * points];
                } else {
                    Array.Clear(f.HorizonStamp, 0, points);
                }
                return f;
            }

            public void Return()
            {
                if (Alive.Length <= MaxKeptFaces && NextPoint.Length <= MaxKeptFaces)
                    kept = this;
            }

            public int Add<TKernel>(ref TKernel kernel, int a, int b, int c) where TKernel : struct, IHullKernel
            {
                int f = Count++;
                if (f == Alive.Length) {
                    int n = 2 * f;
                    Array.Resize(ref Corners, 3 * n);
                    Array.Resize(ref Twins, 3 * n);
                    Array.Resize(ref Planes, n);
                    Array.Resize(ref FirstPoint, n);
                    Array.Resize(ref VisibleStamp, n);
                    Array.Resize(ref Alive, n);
                }
                Corners[3 * f] = a; Corners[3 * f + 1] = b; Corners[3 * f + 2] = c;
                FirstPoint[f] = -1;
                VisibleStamp[f] = 0;
                Alive[f] = true;
                kernel.MakePlane(a, b, c, out Planes[f]);
                return f;
            }

            public void Link(int halfEdge, int twin)
            {
                Twins[halfEdge] = twin;
                Twins[twin] = halfEdge;
            }

            public int Side<TKernel>(ref TKernel kernel, int f, int p) where TKernel : struct, IHullKernel
                => kernel.Side(ref Planes[f], Corners[3 * f], Corners[3 * f + 1], Corners[3 * f + 2], p);

            public void AddPoint(int f, int p)
            {
                NextPoint[p] = FirstPoint[f];
                FirstPoint[f] = p;
            }
        }

        internal sealed class RawHull
        {
            public int Dimension;
            public int[] CompactToInput;
            public Index3i[] Triangles;
            public int[][] Facets;
        }

        // Exact 3D Quickhull with conflict lists (Barber, Dobkin & Huhdanpaa 1996),
        // shared by DoubleKernel and GridIntKernel. Input points must be deduplicated and canonically sorted.
        internal static RawHull RunQuickhull<TKernel>(ref TKernel kernel, bool mergeCoplanarFaces, CancellationToken ct)
            where TKernel : struct, IHullKernel
        {
            int n = kernel.Count;
            int dim = kernel.SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3);
            if (dim < 3) {
                return new RawHull {
                    Dimension = dim,
                    CompactToInput = EmptyInts,
                    Triangles = EmptyTris,
                    Facets = EmptyFacets
                };
            }

            HullFaces faces = HullFaces.Take(n);
            faces.Add(ref kernel, i0, i1, i2);
            faces.Add(ref kernel, i0, i3, i1);
            faces.Add(ref kernel, i1, i3, i2);
            faces.Add(ref kernel, i2, i3, i0);
            faces.Link(3 * 0 + 0, 3 * 1 + 2);
            faces.Link(3 * 0 + 1, 3 * 2 + 2);
            faces.Link(3 * 0 + 2, 3 * 3 + 2);
            faces.Link(3 * 1 + 0, 3 * 3 + 1);
            faces.Link(3 * 1 + 1, 3 * 2 + 0);
            faces.Link(3 * 2 + 1, 3 * 3 + 0);

            for (int pi = 0; pi < n; ++pi) {
                if ((pi & 255) == 0)
                    ct.ThrowIfCancellationRequested();
                if (pi == i0 || pi == i1 || pi == i2 || pi == i3) continue;
                for (int f = 0; f < 4; ++f) {
                    if (faces.Side(ref kernel, f, pi) > 0) {
                        faces.AddPoint(f, pi);
                        break;
                    }
                }
            }

            var activeWithOutside = new Queue<int>();
            for (int f = 0; f < 4; ++f) {
                if (faces.FirstPoint[f] >= 0)
                    activeWithOutside.Enqueue(f);
            }

            var visibleList = new List<int>();
            var horizonEdges = new List<int>();     // half-edges of visible faces whose twin is not visible
            int step = 0;

            while (activeWithOutside.Count > 0) {
                ct.ThrowIfCancellationRequested();
                int seed = activeWithOutside.Dequeue();
                if (!faces.Alive[seed] || faces.FirstPoint[seed] < 0)
                    continue;

                int apex = kernel.PickFarthestPoint(ref faces.Planes[seed],
                    faces.Corners[3 * seed], faces.Corners[3 * seed + 1], faces.Corners[3 * seed + 2], faces.FirstPoint[seed], faces.NextPoint);

                // Flood-fill all faces strictly visible from apex (visibleList is also the queue).
                ++step;
                visibleList.Clear();
                horizonEdges.Clear();
                visibleList.Add(seed);
                faces.VisibleStamp[seed] = step;
                for (int k = 0; k < visibleList.Count; ++k) {
                    int f = visibleList[k];
                    for (int e = 0; e < 3; ++e) {
                        int nf = faces.Twins[3 * f + e] / 3;
                        if (faces.VisibleStamp[nf] == step) continue;
                        if (faces.Side(ref kernel, nf, apex) > 0) {
                            faces.VisibleStamp[nf] = step;
                            visibleList.Add(nf);
                        }
                    }
                }

                // Collect horizon edges (u, v) whose twin is not visible, by their first vertex.
                int start = -1;
                for (int k = 0; k < visibleList.Count; ++k) {
                    int f = visibleList[k];
                    for (int h = 3 * f; h < 3 * f + 3; ++h) {
                        if (faces.VisibleStamp[faces.Twins[h] / 3] == step) continue;
                        int u = faces.Corners[h];
                        if (faces.HorizonStamp[u] == step)
                            throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                        faces.HorizonStamp[u] = step;
                        faces.HorizonEdge[u] = h;
                        horizonEdges.Add(h);
                        if (start < 0 || u < start)
                            start = u;
                    }
                }
                int m = horizonEdges.Count;
                if (m < 3)
                    throw new InvalidOperationException("ConvexHull3: horizon loop has fewer than 3 edges");

                // One new face per horizon edge, in the order of the loop.
                int baseFace = faces.Count;
                int cur = start;
                for (int k = 0; k < m; ++k) {
                    if (faces.HorizonStamp[cur] != step)
                        throw new InvalidOperationException("ConvexHull3: broken horizon loop");
                    int h = faces.HorizonEdge[cur];
                    int v = faces.Corners[h % 3 == 2 ? h - 2 : h + 1];
                    int f = faces.Add(ref kernel, cur, v, apex);
                    faces.Link(3 * f, faces.Twins[h]);
                    if (k > 0)
                        faces.Link(3 * (f - 1) + 1, 3 * f + 2);
                    cur = v;
                }
                if (cur != start)
                    throw new InvalidOperationException("ConvexHull3: horizon did not close into one cycle");
                faces.Link(3 * (baseFace + m - 1) + 1, 3 * baseFace + 2);

                // The points of the removed faces go to the first new face they are outside of.
                int moved = 0;
                for (int k = 0; k < visibleList.Count; ++k) {
                    int dead = visibleList[k];
                    faces.Alive[dead] = false;
                    for (int pi = faces.FirstPoint[dead], next; pi >= 0; pi = next) {
                        next = faces.NextPoint[pi];
                        if (pi == apex) continue;
                        if ((++moved & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        for (int f = baseFace; f < baseFace + m; ++f) {
                            if (faces.Side(ref kernel, f, pi) > 0) {
                                faces.AddPoint(f, pi);
                                break;
                            }
                        }
                    }
                    faces.FirstPoint[dead] = -1;
                }
                for (int f = baseFace; f < baseFace + m; ++f) {
                    if (faces.FirstPoint[f] >= 0)
                        activeWithOutside.Enqueue(f);
                }
            }

            RawHull result = mergeCoplanarAndCanonicalize(ref kernel, faces, i0, i1, i2, i3, mergeCoplanarFaces, ct);
            faces.Return();
            return result;
        }

        static RawHull mergeCoplanarAndCanonicalize<TKernel>(
            ref TKernel kernel,
            HullFaces faces,
            int i0, int i1, int i2, int i3,
            bool mergeCoplanarFaces,
            CancellationToken ct)
            where TKernel : struct, IHullKernel
        {
            int alive = 0;
            for (int i = 0; i < faces.Count; ++i)
                if (faces.Alive[i]) alive++;
            var rawFacets = new List<int[]>(alive);
            if (mergeCoplanarFaces) {
                var patchOf = new int[faces.Count];     // 1 + the first face of the patch of a face; 0 = none yet
                var patchFaces = new List<int>();
                int[] refCandidates = new int[4] { i0, i1, i2, i3 };

                for (int i = 0; i < faces.Count; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (!faces.Alive[i] || patchOf[i] != 0) continue;

                    // BFS across twin edges whose opposite vertex is exactly coplanar with the seed triangle.
                    patchFaces.Clear();
                    patchOf[i] = i + 1;
                    patchFaces.Add(i);
                    for (int k = 0; k < patchFaces.Count; ++k) {
                        if ((k & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        int f = patchFaces[k];
                        for (int e = 0; e < 3; ++e) {
                            int t = faces.Twins[3 * f + e];
                            int nf = t / 3;
                            if (patchOf[nf] != 0) continue;
                            int opp = faces.Corners[3 * nf + (t - 3 * nf + 2) % 3];
                            if (faces.Side(ref kernel, i, opp) == 0) {
                                patchOf[nf] = i + 1;
                                patchFaces.Add(nf);
                            }
                        }
                    }
                    if (patchFaces.Count == 1) {
                        rawFacets.Add(new int[3] { faces.Corners[3 * i], faces.Corners[3 * i + 1], faces.Corners[3 * i + 2] });
                        continue;
                    }

                    // The boundary of the patch: the edges whose twin is outside of it.
                    var nextOf = new Dictionary<int, int>(patchFaces.Count + 2);
                    int firstU = int.MaxValue;
                    for (int k = 0; k < patchFaces.Count; ++k) {
                        int f = patchFaces[k];
                        for (int e = 0; e < 3; ++e) {
                            if (patchOf[faces.Twins[3 * f + e] / 3] == i + 1)
                                continue;
                            int u = faces.Corners[3 * f + e];
                            if (nextOf.ContainsKey(u))
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            nextOf[u] = faces.Corners[3 * f + (e + 1) % 3];
                            if (u < firstU) firstU = u;
                        }
                    }
                    if (nextOf.Count < 3)
                        throw new InvalidOperationException("ConvexHull3: coplanar facet boundary has fewer than 3 vertices");

                    var loop = new List<int>(nextOf.Count);
                    int cur = firstU;
                    for (int k = 0; k < nextOf.Count; ++k) {
                        loop.Add(cur);
                        if (!nextOf.TryGetValue(cur, out cur))
                            throw new InvalidOperationException("ConvexHull3: broken coplanar facet loop");
                    }
                    if (cur != firstU)
                        throw new InvalidOperationException("ConvexHull3: coplanar facet boundary has multiple loops");

                    // Pick an initial simplex vertex strictly behind the facet plane so Orient3d(prev, curr, next, refVert) == 0 iff collinear.
                    int refVert = -1;
                    for (int r = 0; r < 4; ++r) {
                        if (faces.Side(ref kernel, i, refCandidates[r]) < 0) {
                            refVert = refCandidates[r];
                            break;
                        }
                    }
                    if (refVert < 0)
                        throw new InvalidOperationException("ConvexHull3: failed to locate off-plane reference vertex");

                    bool dropped;
                    do {
                        ct.ThrowIfCancellationRequested();
                        dropped = false;
                        if (loop.Count <= 3) break;
                        int count = loop.Count;
                        var kept = new List<int>(count);
                        for (int k = 0; k < count; ++k) {
                            int prev = loop[(k + count - 1) % count];
                            int curr = loop[k];
                            int next = loop[(k + 1) % count];
                            if (kernel.Orient3d(prev, curr, next, refVert) == 0) {
                                dropped = true;
                                continue;
                            }
                            kept.Add(curr);
                        }
                        if (kept.Count >= 3)
                            loop = kept;
                        else
                            dropped = false;
                    } while (dropped);

                    rawFacets.Add(loop.ToArray());
                }
            } else {
                for (int i = 0; i < faces.Count; ++i) {
                    if (!faces.Alive[i]) continue;
                    rawFacets.Add(new int[3] { faces.Corners[3 * i], faces.Corners[3 * i + 1], faces.Corners[3 * i + 2] });
                }
            }

            // Collect unique surviving input indices in ascending canonical order.
            var used = new bool[kernel.Count];
            for (int i = 0; i < rawFacets.Count; ++i) {
                int[] loop = rawFacets[i];
                for (int k = 0; k < loop.Length; ++k)
                    used[loop[k]] = true;
            }
            var inputToCompact = new int[kernel.Count];
            var compactToInputList = new List<int>();
            for (int i = 0; i < used.Length; ++i) {
                if (used[i]) {
                    inputToCompact[i] = compactToInputList.Count;
                    compactToInputList.Add(i);
                } else {
                    inputToCompact[i] = -1;
                }
            }

            var facets = new int[rawFacets.Count][];
            var tris = new List<Index3i>(rawFacets.Count * 2);
            for (int i = 0; i < rawFacets.Count; ++i) {
                int[] loop = rawFacets[i];
                int count = loop.Length;
                int minIdx = 0;
                for (int k = 1; k < count; ++k) {
                    if (loop[k] < loop[minIdx])
                        minIdx = k;
                }
                var fArr = new int[count];
                for (int k = 0; k < count; ++k)
                    fArr[k] = inputToCompact[loop[(minIdx + k) % count]];
                facets[i] = fArr;

                int v0 = fArr[0];
                for (int k = 1; k < count - 1; ++k)
                    tris.Add(RotateTriMin(new Index3i(v0, fArr[k], fArr[k + 1])));
            }

            Array.Sort(facets, compareFacetArrays);
            Index3i[] triArr = tris.ToArray();
            Array.Sort(triArr, compareTris);

            return new RawHull {
                Dimension = 3,
                CompactToInput = compactToInputList.ToArray(),
                Triangles = triArr,
                Facets = facets
            };
        }

        static int compareFacetArrays(int[] a, int[] b)
        {
            int len = a.Length < b.Length ? a.Length : b.Length;
            for (int i = 0; i < len; ++i) {
                int c = a[i].CompareTo(b[i]);
                if (c != 0) return c;
            }
            return a.Length.CompareTo(b.Length);
        }

        static int compareTris(Index3i x, Index3i y)
        {
            int c = x.a.CompareTo(y.a);
            if (c != 0) return c;
            c = x.b.CompareTo(y.b);
            if (c != 0) return c;
            return x.c.CompareTo(y.c);
        }
    }
}
