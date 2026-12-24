// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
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
        public int[][] HullFacets {
            get {
                int[][] f = Volatile.Read(ref hullFacets);
                if (f != null)
                    return f;
                if (Status != HullStatus.Success)
                    return EmptyFacets;
                Index3i[] tris = volumeTriangles;
                var built = new int[tris.Length][];
                for (int i = 0; i < tris.Length; ++i) {
                    Index3i t = tris[i];
                    built[i] = new int[3] { t.a, t.b, t.c };
                }
                Interlocked.CompareExchange(ref hullFacets, built, null);
                return Volatile.Read(ref hullFacets);
            }
        }
        int[][] hullFacets;   // null until materialized when all facets are triangles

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
            HullScratch scratch = HullScratch.Take();
            try {
                Cancellation.ThrowIfCancellationRequested();

                int rawCount;
                int eScale;
                bool hasOrigIdx;
                if (SourceMesh != null) {
                    if (Points != null)
                        return fail(HullStatus.InvalidInput, "both Points and SourceMesh are set");
                    if (!collectFromMesh(SourceMesh, scratch, out rawCount, out eScale, out HullStatus errStatus, out string errMsg))
                        return fail(errStatus, errMsg);
                    hasOrigIdx = true;
                } else {
                    if (Points == null)
                        return fail(HullStatus.InvalidInput, "Points is null");
                    if (!collectFromPoints(Points, scratch, out rawCount, out eScale, out HullStatus errStatus, out string errMsg))
                        return fail(errStatus, errMsg);
                    hasOrigIdx = false;
                }

                if (rawCount == 0)
                    return fail(HullStatus.InvalidInput, "input has no vertices");

                Vector3d[] workPts;
                int[] workOrigIdx;
                int workCount;
                bool preSorted;
                if (rawCount <= SmallPreSortLimit) {
                    deduplicateAndSortSmall(scratch, rawCount, hasOrigIdx, out workPts, out workOrigIdx, out workCount);
                    preSorted = true;
                } else {
                    workPts = scratch.Pts;
                    workCount = removeRepeated(scratch, rawCount, ref hasOrigIdx);
                    workOrigIdx = hasOrigIdx ? scratch.OrigIdx : null;
                    preSorted = false;
                }

                if (workCount == 0)
                    return fail(HullStatus.InvalidInput, "input has no vertices");

                var kernel = new DoubleKernel(workPts, workOrigIdx, workCount, scratch.EnsureScaled(workCount), eScale, preSorted, MaxOrient3dCalls, Cancellation);
                try {
                    RawHull raw = RunQuickhull(ref kernel, MergeCoplanarFaces, Cancellation, materializeTriFacets: false);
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
                        hullVerts[i] = workPts[ui];
                        hullOrigIdx[i] = workOrigIdx != null ? workOrigIdx[ui] : ui;
                    }

                    HullVertices = hullVerts;
                    HullVertexIndices = hullOrigIdx;
                    HullTriangles = raw.Triangles;
                    hullFacets = raw.Facets;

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
            } finally {
                scratch.Return();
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
            int[][] facets = Volatile.Read(ref hullFacets);
            if (facets != null) {
                for (int i = 0; i < facets.Length; ++i) {
                    int[] f = facets[i];
                    int s = ExactPredicates.Orient3d(HullVertices[f[0]], HullVertices[f[1]], HullVertices[f[2]], pn);
                    if (s > 0)
                        return 1;
                    if (s == 0)
                        onBoundary = true;
                }
            } else {
                Index3i[] tris = volumeTriangles;
                for (int i = 0; i < tris.Length; ++i) {
                    Index3i t = tris[i];
                    int s = ExactPredicates.Orient3d(HullVertices[t.a], HullVertices[t.b], HullVertices[t.c], pn);
                    if (s > 0)
                        return 1;
                    if (s == 0)
                        onBoundary = true;
                }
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
            hullFacets = null;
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

        // Small point sets (<= 64) keep the exact pre-sorted path so small hulls and pinned Orient3d call counts
        // are preserved verbatim; larger inputs skip full O(N log N) sorting and canonicalize only the R hull vertices.
        const int SmallPreSortLimit = 64;

        sealed class HullScratch
        {
            const int MaxKeptPoints = 1 << 15;
            [ThreadStatic] static HullScratch kept;

            public Vector3d[] Pts = new Vector3d[64];
            public int[] OrigIdx = new int[64];
            public Vector3d[] Scaled = new Vector3d[64];
            public bool[] Used = new bool[64];
            public int[] Table = new int[256];
            public readonly IndexedPoint[] SmallItems = new IndexedPoint[SmallPreSortLimit];
            public readonly double[] SmallXs = new double[SmallPreSortLimit];

            public static HullScratch Take()
            {
                HullScratch s = kept ?? new HullScratch();
                kept = null;
                return s;
            }

            public void Return()
            {
                if (Pts.Length <= MaxKeptPoints && OrigIdx.Length <= MaxKeptPoints &&
                    Scaled.Length <= MaxKeptPoints && Used.Length <= MaxKeptPoints)
                    kept = this;
            }

            public Vector3d[] EnsurePts(int n)
            {
                if (Pts.Length < n)
                    Pts = new Vector3d[growSize(Pts.Length, n)];
                return Pts;
            }

            public int[] EnsureOrigIdx(int n)
            {
                if (OrigIdx.Length < n)
                    OrigIdx = new int[growSize(OrigIdx.Length, n)];
                return OrigIdx;
            }

            public Vector3d[] EnsureScaled(int n)
            {
                if (Scaled.Length < n)
                    Scaled = new Vector3d[growSize(Scaled.Length, n)];
                return Scaled;
            }

            public bool[] EnsureUsed(int n)
            {
                if (Used.Length < n)
                    Used = new bool[growSize(Used.Length, n)];
                else if (n > 0)
                    Array.Clear(Used, 0, n);
                return Used;
            }

            // Zeroed hash table of a power of two size, at least twice n; not kept above 4 MaxKeptPoints.
            public int[] TakeTable(int n)
            {
                int size = 256;
                while (size < 2L * n && size < (1 << 30))
                    size <<= 1;
                if (size > 4 * MaxKeptPoints)
                    return new int[size];
                if (Table.Length < size)
                    Table = new int[size];
                else
                    Array.Clear(Table, 0, size);
                return Table;
            }

            static int growSize(int current, int needed)
            {
                int cap = current < 64 ? 64 : current;
                while (cap < needed && cap < (1 << 29))
                    cap <<= 1;
                return cap < needed ? needed : cap;
            }
        }

        bool collectFromPoints(IReadOnlyList<Vector3d> pts, HullScratch scratch, out int rawCount, out int eScale, out HullStatus errStatus, out string errMsg)
        {
            rawCount = 0;
            eScale = int.MinValue;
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

            Vector3d[] dst = scratch.EnsurePts(count);
            double maxAbs = 0.0;
            double finCheck = 0.0;
            if (pts is Vector3d[] arr) {
                for (int i = 0; i < count; ++i) {
                    if ((i & 1023) == 0)
                        Cancellation.ThrowIfCancellationRequested();
                    Vector3d v = arr[i];
                    double x = v.x == 0.0 ? 0.0 : v.x;
                    double y = v.y == 0.0 ? 0.0 : v.y;
                    double z = v.z == 0.0 ? 0.0 : v.z;
                    finCheck += (x - x) + (y - y) + (z - z);
                    double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                    dst[i] = new Vector3d(x, y, z);
                }
            } else if (pts is List<Vector3d> list) {
                for (int i = 0; i < count; ++i) {
                    if ((i & 1023) == 0)
                        Cancellation.ThrowIfCancellationRequested();
                    Vector3d v = list[i];
                    double x = v.x == 0.0 ? 0.0 : v.x;
                    double y = v.y == 0.0 ? 0.0 : v.y;
                    double z = v.z == 0.0 ? 0.0 : v.z;
                    finCheck += (x - x) + (y - y) + (z - z);
                    double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                    dst[i] = new Vector3d(x, y, z);
                }
            } else {
                for (int i = 0; i < count; ++i) {
                    if ((i & 1023) == 0)
                        Cancellation.ThrowIfCancellationRequested();
                    Vector3d v = pts[i];
                    double x = v.x == 0.0 ? 0.0 : v.x;
                    double y = v.y == 0.0 ? 0.0 : v.y;
                    double z = v.z == 0.0 ? 0.0 : v.z;
                    finCheck += (x - x) + (y - y) + (z - z);
                    double ax = Math.Abs(x), ay = Math.Abs(y), az = Math.Abs(z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                    dst[i] = new Vector3d(x, y, z);
                }
            }

            if (double.IsNaN(finCheck)) {
                for (int i = 0; i < count; ++i) {
                    Vector3d v = pts[i];
                    if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z)) {
                        errMsg = "point " + i + " contains non-finite coordinates";
                        return false;
                    }
                }
            }

            int maxExp = int.MinValue;
            updateMaxTopExp(maxAbs, ref maxExp);
            rawCount = count;
            eScale = maxExp == int.MinValue ? 0 : maxExp;
            return true;
        }

        bool collectFromMesh(DMesh3 mesh, HullScratch scratch, out int rawCount, out int eScale, out HullStatus errStatus, out string errMsg)
        {
            rawCount = 0;
            eScale = int.MinValue;
            errStatus = HullStatus.InvalidInput;
            errMsg = string.Empty;

            // Validate finiteness on ALL vertices of the mesh (including unreferenced ones).
            double finCheck = 0.0;
            int vi = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if ((vi++ & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Vector3d v = mesh.GetVertex(vid);
                finCheck += (v.x - v.x) + (v.y - v.y) + (v.z - v.z);
            }
            if (double.IsNaN(finCheck)) {
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    if (!isFinite(v.x) || !isFinite(v.y) || !isFinite(v.z)) {
                        errMsg = "mesh vertex " + vid + " contains non-finite coordinates";
                        return false;
                    }
                }
            }

            if (mesh.TriangleCount == 0) {
                errMsg = "SourceMesh has no triangles";
                return false;
            }

            // Collect ONLY triangle-referenced vertices.
            bool[] used = scratch.EnsureUsed(mesh.MaxVertexID);
            Vector3d[] dst = scratch.EnsurePts(mesh.VertexCount);
            int[] origIdx = scratch.EnsureOrigIdx(mesh.VertexCount);
            int count = 0;
            double maxAbs = 0.0;
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if ((ti++ & 1023) == 0)
                    Cancellation.ThrowIfCancellationRequested();
                Index3i f = mesh.GetTriangle(tid);
                int a = f.a, b = f.b, c = f.c;
                if (!used[a]) {
                    used[a] = true;
                    Vector3d nv = normalizeVector(mesh.GetVertex(a));
                    dst[count] = nv;
                    origIdx[count++] = a;
                    double ax = Math.Abs(nv.x), ay = Math.Abs(nv.y), az = Math.Abs(nv.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
                if (!used[b]) {
                    used[b] = true;
                    Vector3d nv = normalizeVector(mesh.GetVertex(b));
                    dst[count] = nv;
                    origIdx[count++] = b;
                    double ax = Math.Abs(nv.x), ay = Math.Abs(nv.y), az = Math.Abs(nv.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
                if (!used[c]) {
                    used[c] = true;
                    Vector3d nv = normalizeVector(mesh.GetVertex(c));
                    dst[count] = nv;
                    origIdx[count++] = c;
                    double ax = Math.Abs(nv.x), ay = Math.Abs(nv.y), az = Math.Abs(nv.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
            }

            if (MaxInputPoints > 0 && count > MaxInputPoints) {
                errStatus = HullStatus.BudgetExceeded;
                errMsg = "referenced vertex count " + count + " exceeds MaxInputPoints " + MaxInputPoints;
                return false;
            }

            int maxExp = int.MinValue;
            updateMaxTopExp(maxAbs, ref maxExp);
            rawCount = count;
            eScale = maxExp == int.MinValue ? 0 : maxExp;
            return true;
        }

        // Removes repeated points in place and keeps the smallest original index of each, so that they cost no orientation tests.
        // The order of the others stays. Returns the number of points left.
        // The steps through the table are limited: on points made to collide the rest is kept as it is. A repeated point that
        // stays costs orientation tests (which MaxOrient3dCalls and Cancellation bound) but changes no result.
        static int removeRepeated(HullScratch scratch, int n, ref bool hasOrigIdx)
        {
            Vector3d[] pts = scratch.Pts;
            int[] idx = scratch.OrigIdx;
            int[] table = scratch.TakeTable(n);     // position + 1 of the point, 0: free
            int mask = 255;
            while (mask + 1 < 2L * n && mask + 1 < (1 << 30))
                mask = 2 * mask + 1;
            bool given = hasOrigIdx;
            long stepsLeft = 1024 + 16L * n;
            int u = 0;
            for (int i = 0; i < n; ++i) {
                Vector3d p = pts[i];
                ulong h, zBits = (ulong)BitConverter.DoubleToInt64Bits(p.z);
                unchecked {
                    h = (ulong)BitConverter.DoubleToInt64Bits(p.x) * 0x9E3779B97F4A7C15UL;
                    h = (h ^ (h >> 32) ^ (ulong)BitConverter.DoubleToInt64Bits(p.y)) * 0xC2B2AE3D27D4EB4FUL;
                    h = (h ^ (h >> 32) ^ zBits ^ (zBits >> 32)) * 0x9E3779B97F4A7C15UL;     // (short z values have only high bits)
                }
                int slot = (int)(h >> 33) & mask;
                int q = 0;
                while (stepsLeft > 0 && (q = table[slot]) != 0) {
                    Vector3d o = pts[q - 1];
                    if (o.x == p.x && o.y == p.y && o.z == p.z)
                        break;
                    slot = (slot + 1) & mask;
                    if (--stepsLeft == 0)
                        q = 0;
                }
                if (q != 0) {
                    if (!hasOrigIdx) {
                        idx = scratch.EnsureOrigIdx(n);
                        for (int k = 0; k < u; ++k)
                            idx[k] = k;
                        hasOrigIdx = true;
                    }
                    if (given && idx[i] < idx[q - 1])
                        idx[q - 1] = idx[i];
                    continue;
                }
                if (stepsLeft > 0)
                    table[slot] = u + 1;
                if (u != i)
                    pts[u] = p;
                if (hasOrigIdx)
                    idx[u] = given ? idx[i] : i;
                u++;
            }
            return u;
        }

        static void deduplicateAndSortSmall(
            HullScratch scratch,
            int n,
            bool hasOrigIdx,
            out Vector3d[] uniquePts,
            out int[] uniqueOrigIdx,
            out int uniqueCount)
        {
            Vector3d[] pts = scratch.Pts;
            int[] origIdx = scratch.EnsureOrigIdx(n);
            if (n <= 1) {
                if (n == 1 && !hasOrigIdx)
                    origIdx[0] = 0;
                uniquePts = pts;
                uniqueOrigIdx = origIdx;
                uniqueCount = n;
                return;
            }

            IndexedPoint[] items = scratch.SmallItems;
            double[] xs = scratch.SmallXs;
            if (hasOrigIdx) {
                for (int i = 0; i < n; ++i) {
                    Vector3d p = pts[i];
                    items[i] = new IndexedPoint(p, origIdx[i]);
                    xs[i] = p.x;
                }
            } else {
                for (int i = 0; i < n; ++i) {
                    Vector3d p = pts[i];
                    items[i] = new IndexedPoint(p, i);
                    xs[i] = p.x;
                }
            }

            Array.Sort(xs, items, 0, n);
            for (int i = 0; i < n; ) {
                int end = i + 1;
                while (end < n && xs[end] == xs[i])
                    end++;
                int runLen = end - i;
                if (runLen == 2) {
                    if (compareIndexedPoint(items[i], items[i + 1]) > 0) {
                        IndexedPoint tmp = items[i];
                        items[i] = items[i + 1];
                        items[i + 1] = tmp;
                    }
                } else if (runLen > 2) {
                    Array.Sort(items, i, runLen, default(IndexedPointComparer));
                }
                i = end;
            }

            pts[0] = items[0].P;
            origIdx[0] = items[0].OrigIndex;
            int u = 1;
            for (int i = 1; i < n; ++i) {
                Vector3d cur = items[i].P;
                Vector3d prev = pts[u - 1];
                if (cur.x != prev.x || cur.y != prev.y || cur.z != prev.z) {
                    pts[u] = cur;
                    origIdx[u++] = items[i].OrigIndex;
                }
            }
            uniquePts = pts;
            uniqueOrigIdx = origIdx;
            uniqueCount = u;
        }

        readonly struct IndexedPointComparer : IComparer<IndexedPoint>
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int Compare(IndexedPoint a, IndexedPoint b) => compareIndexedPoint(a, b);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int compareIndexedPoint(IndexedPoint a, IndexedPoint b)
        {
            int c = compareVectorExact(a.P, b.P);
            if (c != 0) return c;
            return a.OrigIndex.CompareTo(b.OrigIndex);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int compareVectorExact(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool isFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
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

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void updateMaxTopExp(double v, ref int eScale)
        {
            if (v == 0.0)
                return;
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
            bool HasCachedFarthest { get; }
            bool IsPreSorted { get; }
            bool IsBefore(int a, int b);
            void SortCompactVertices(int[] indices, int count, double[] keys);
            Vector3d GetScaled(int p);
            int Orient3d(int a, int b, int c, int d);
            int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3);
            // The plane of a face and the side of a point against it: the sign of Orient3d(a, b, c, p), counted as one call.
            void MakePlane(int a, int b, int c, out FacePlane plane);
            void MakePlanePts(Vector3d pa, Vector3d pb, Vector3d pc, out FacePlane plane);
            int SidePt(ref FacePlane plane, int a, int b, int c, int p, Vector3d q, out double score);
            // The farthest of the points head, next[head], ... (-1 ends), all of them strictly outside of the face; ties: canonical IsBefore.
            int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next);
        }

        // Plane of a face in doubles: n . (p - a) has the sign of Orient3d(a, b, c, p) where it is larger than Bound in absolute value.
        internal struct FacePlane
        {
            public double Nx, Ny, Nz, Ax, Ay, Az, Bound;
        }

        // Error of n . (p - a) in doubles, u = 2^-53, m1 and m2 the largest components of b - a and c - a, E = extent (the largest
        // component of p - a): each component of n has two products with three rounding errors each and one subtraction, 8 u m1 m2;
        // over the three terms that is 24 u m1 m2 E, the differences p - a add 6 u, the products 6 u and the two sums 10 u, together
        // 46 u m1 m2 E up to second-order terms. Bound is 64 u m1 m2 E. Underflow is an absolute error of a few 2^-1074 (the
        // scaled coordinates are below 1), below 18 u m1 m2 E if m1 m2 E > 1e-280; otherwise every test is exact.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void makeFacePlane(Vector3d pa, Vector3d pb, Vector3d pc, double extent, out FacePlane plane)
        {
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

        internal struct DoubleKernel : IHullKernel
        {
            readonly Vector3d[] pts;
            readonly int[] origIdx;
            readonly int count;
            readonly Vector3d[] scaled;
            readonly double extent;
            readonly bool preSorted;
            readonly int initI0;
            readonly int initI1;
            readonly long maxOrient3dCalls;
            readonly CancellationToken ct;
            long orient3dCalls;

            public int Count => count;
            public long Orient3dCalls => orient3dCalls;
            public long BigIntCalls => 0;
            public bool HasCachedFarthest => true;
            public bool IsPreSorted => preSorted;

            public DoubleKernel(Vector3d[] uniqueSortedPts, long maxOrient3dCalls, CancellationToken ct)
            {
                double maxAbs = 0.0;
                for (int i = 0; i < uniqueSortedPts.Length; ++i) {
                    Vector3d v = uniqueSortedPts[i];
                    double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
                int eScale = int.MinValue;
                updateMaxTopExp(maxAbs, ref eScale);
                if (eScale == int.MinValue)
                    eScale = 0;
                this = new DoubleKernel(uniqueSortedPts, null, uniqueSortedPts.Length, null, eScale, true, maxOrient3dCalls, ct);
            }

            internal DoubleKernel(
                Vector3d[] pts,
                int[] origIdx,
                int count,
                Vector3d[] scaledBuf,
                int eScale,
                bool preSorted,
                long maxOrient3dCalls,
                CancellationToken ct)
            {
                this.pts = pts;
                this.origIdx = origIdx;
                this.count = count;
                this.preSorted = preSorted;
                this.maxOrient3dCalls = maxOrient3dCalls;
                this.ct = ct;
                orient3dCalls = 0;

                // Scale heuristics by 2^-eScale so |scaled| < 1.0 (zero overflow and exact 2^k scaling invariance).
                scaled = scaledBuf != null && scaledBuf.Length >= count ? scaledBuf : new Vector3d[count];
                if (count == 0) {
                    extent = 0.0;
                    initI0 = 0;
                    initI1 = 0;
                    return;
                }

                bool fastScale = eScale >= -1023 && eScale <= 1022;
                double invScale = fastScale ? ExactPoint3.ScaleB(1.0, -eScale) : 0.0;
                if (preSorted) {
                    initI0 = 0;
                    initI1 = count - 1;
                    double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
                    double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
                    double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
                    if (fastScale) {
                        for (int i = 0; i < count; ++i) {
                            Vector3d v = pts[i];
                            double sx = v.x * invScale;
                            double sy = v.y * invScale;
                            double sz = v.z * invScale;
                            scaled[i] = new Vector3d(sx, sy, sz);
                            if (sx < minX) minX = sx; if (sx > maxX) maxX = sx;
                            if (sy < minY) minY = sy; if (sy > maxY) maxY = sy;
                            if (sz < minZ) minZ = sz; if (sz > maxZ) maxZ = sz;
                        }
                    } else {
                        for (int i = 0; i < count; ++i) {
                            Vector3d s = scaleVector(pts[i], -eScale);
                            scaled[i] = s;
                            if (s.x < minX) minX = s.x; if (s.x > maxX) maxX = s.x;
                            if (s.y < minY) minY = s.y; if (s.y > maxY) maxY = s.y;
                            if (s.z < minZ) minZ = s.z; if (s.z > maxZ) maxZ = s.z;
                        }
                    }
                    extent = Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ));
                    return;
                }

                // Unsorted path: fuse exact lex min/max (initI0/initI1) search into the scaling pass.
                Vector3d v0 = pts[0];
                Vector3d s0 = fastScale
                    ? new Vector3d(v0.x * invScale, v0.y * invScale, v0.z * invScale)
                    : scaleVector(v0, -eScale);
                scaled[0] = s0;
                double uMinX = s0.x, uMaxX = s0.x, uMinY = s0.y, uMaxY = s0.y, uMinZ = s0.z, uMaxZ = s0.z;
                Vector3d pMin = v0, pMax = v0;
                int minIdx = 0, maxIdx = 0;
                if (fastScale) {
                    for (int i = 1; i < count; ++i) {
                        if ((i & 1023) == 0)
                            ct.ThrowIfCancellationRequested();
                        Vector3d v = pts[i];
                        if (v.x < pMin.x || (v.x == pMin.x && isBeforeMin(v, i, pMin, minIdx, origIdx))) {
                            pMin = v;
                            minIdx = i;
                        }
                        if (v.x > pMax.x || (v.x == pMax.x && isBetterMax(v, i, pMax, maxIdx, origIdx))) {
                            pMax = v;
                            maxIdx = i;
                        }
                        double sx = v.x * invScale;
                        double sy = v.y * invScale;
                        double sz = v.z * invScale;
                        scaled[i] = new Vector3d(sx, sy, sz);
                        if (sx < uMinX) uMinX = sx; if (sx > uMaxX) uMaxX = sx;
                        if (sy < uMinY) uMinY = sy; if (sy > uMaxY) uMaxY = sy;
                        if (sz < uMinZ) uMinZ = sz; if (sz > uMaxZ) uMaxZ = sz;
                    }
                } else {
                    for (int i = 1; i < count; ++i) {
                        if ((i & 1023) == 0)
                            ct.ThrowIfCancellationRequested();
                        Vector3d v = pts[i];
                        if (v.x < pMin.x || (v.x == pMin.x && isBeforeMin(v, i, pMin, minIdx, origIdx))) {
                            pMin = v;
                            minIdx = i;
                        }
                        if (v.x > pMax.x || (v.x == pMax.x && isBetterMax(v, i, pMax, maxIdx, origIdx))) {
                            pMax = v;
                            maxIdx = i;
                        }
                        Vector3d s = scaleVector(v, -eScale);
                        scaled[i] = s;
                        if (s.x < uMinX) uMinX = s.x; if (s.x > uMaxX) uMaxX = s.x;
                        if (s.y < uMinY) uMinY = s.y; if (s.y > uMaxY) uMaxY = s.y;
                        if (s.z < uMinZ) uMinZ = s.z; if (s.z > uMaxZ) uMaxZ = s.z;
                    }
                }
                initI0 = minIdx;
                initI1 = maxIdx;
                extent = Math.Max(uMaxX - uMinX, Math.Max(uMaxY - uMinY, uMaxZ - uMinZ));
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector3d GetScaled(int p) => scaled[p];

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool IsBefore(int a, int b)
            {
                if (preSorted)
                    return a < b;
                int c = compareVectorExact(pts[a], pts[b]);
                if (c != 0)
                    return c < 0;
                return origIdx != null ? origIdx[a] < origIdx[b] : a < b;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool isBeforeMin(Vector3d p, int i, Vector3d cur, int curIdx, int[] origIdx)
            {
                int c = p.y.CompareTo(cur.y);
                if (c != 0) return c < 0;
                c = p.z.CompareTo(cur.z);
                if (c != 0) return c < 0;
                return origIdx != null ? origIdx[i] < origIdx[curIdx] : i < curIdx;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool isBetterMax(Vector3d p, int i, Vector3d cur, int curIdx, int[] origIdx)
            {
                int c = p.y.CompareTo(cur.y);
                if (c != 0) return c > 0;
                c = p.z.CompareTo(cur.z);
                if (c != 0) return c > 0;
                return origIdx != null ? origIdx[i] < origIdx[curIdx] : i < curIdx;
            }

            public void SortCompactVertices(int[] indices, int vCount, double[] keys)
            {
                if (preSorted || vCount <= 1)
                    return;
                if (vCount <= 32) {
                    for (int i = 1; i < vCount; ++i) {
                        int key = indices[i];
                        int j = i - 1;
                        while (j >= 0 && IsBefore(key, indices[j])) {
                            indices[j + 1] = indices[j];
                            j--;
                        }
                        indices[j + 1] = key;
                    }
                    return;
                }

                for (int i = 0; i < vCount; ++i)
                    keys[i] = pts[indices[i]].x;
                Array.Sort(keys, indices, 0, vCount);
                for (int i = 0; i < vCount; ) {
                    int end = i + 1;
                    while (end < vCount && keys[end] == keys[i])
                        end++;
                    int runLen = end - i;
                    if (runLen == 2) {
                        if (IsBefore(indices[i + 1], indices[i])) {
                            int tmp = indices[i];
                            indices[i] = indices[i + 1];
                            indices[i + 1] = tmp;
                        }
                    } else if (runLen <= 16) {
                        for (int p = i + 1; p < end; ++p) {
                            int key = indices[p];
                            int q = p - 1;
                            while (q >= i && IsBefore(key, indices[q])) {
                                indices[q + 1] = indices[q];
                                q--;
                            }
                            indices[q + 1] = key;
                        }
                    } else {
                        Array.Sort(indices, i, runLen, new CompactVertexComparer(pts, origIdx));
                    }
                    i = end;
                }
            }

            readonly struct CompactVertexComparer : IComparer<int>
            {
                readonly Vector3d[] pts;
                readonly int[] origIdx;

                public CompactVertexComparer(Vector3d[] pts, int[] origIdx)
                {
                    this.pts = pts;
                    this.origIdx = origIdx;
                }

                [MethodImpl(MethodImplOptions.AggressiveInlining)]
                public int Compare(int a, int b)
                {
                    int c = compareVectorExact(pts[a], pts[b]);
                    if (c != 0) return c;
                    return origIdx != null ? origIdx[a].CompareTo(origIdx[b]) : a.CompareTo(b);
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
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
                int n = count;
                i0 = initI0;
                i1 = initI1;
                i2 = -1;
                i3 = -1;
                if (n <= 1)
                    return 0;

                if (preSorted) {
                    // Points are canonically sorted, so i0 = 0 and i1 = n - 1 are distinct exact extremes.
                    Vector3d ps0 = scaled[i0];
                    Vector3d pe01 = scaled[i1] - ps0;
                    double pBestArea2 = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1) continue;
                        Vector3d cross = pe01.Cross(scaled[i] - ps0);
                        double a2 = cross.LengthSquared;
                        if (a2 > pBestArea2 && isNonCollinear(i0, i1, i)) {
                            pBestArea2 = a2;
                            i2 = i;
                        }
                    }
                    if (i2 < 0)
                        return 1;

                    Vector3d pn012 = pe01.Cross(scaled[i2] - ps0);
                    double pBestVol = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1 || i == i2) continue;
                        double vol = Math.Abs(pn012.Dot(scaled[i] - ps0));
                        if (vol > pBestVol && Orient3d(i0, i1, i2, i) != 0) {
                            pBestVol = vol;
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

                // Unsorted path: initI0 / initI1 were computed during the scaling pass.
                if (compareVectorExact(pts[i0], pts[i1]) == 0)
                    return 0;

                Vector3d s0 = scaled[i0];
                Vector3d e01 = scaled[i1] - s0;
                double e01x = e01.x, e01y = e01.y, e01z = e01.z;
                double bestArea2 = -1.0;
                int cand2 = -1;
                for (int i = 0; i < n; ++i) {
                    if ((i & 1023) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1) continue;
                    Vector3d s = scaled[i];
                    double dx = s.x - s0.x, dy = s.y - s0.y, dz = s.z - s0.z;
                    double cx = e01y * dz - e01z * dy;
                    double cy = e01z * dx - e01x * dz;
                    double cz = e01x * dy - e01y * dx;
                    double a2 = cx * cx + cy * cy + cz * cz;
                    if (a2 > bestArea2 || (a2 == bestArea2 && (cand2 < 0 || IsBefore(i, cand2)))) {
                        bestArea2 = a2;
                        cand2 = i;
                    }
                }
                if (cand2 >= 0 && isNonCollinear(i0, i1, cand2)) {
                    i2 = cand2;
                } else {
                    bestArea2 = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1 || i == cand2) continue;
                        Vector3d s = scaled[i];
                        double dx = s.x - s0.x, dy = s.y - s0.y, dz = s.z - s0.z;
                        double cx = e01y * dz - e01z * dy;
                        double cy = e01z * dx - e01x * dz;
                        double cz = e01x * dy - e01y * dx;
                        double a2 = cx * cx + cy * cy + cz * cz;
                        if ((a2 > bestArea2 || (a2 == bestArea2 && (i2 < 0 || IsBefore(i, i2)))) && isNonCollinear(i0, i1, i)) {
                            bestArea2 = a2;
                            i2 = i;
                        }
                    }
                    if (i2 < 0)
                        return 1;
                }

                Vector3d n012 = e01.Cross(scaled[i2] - s0);
                double nx = n012.x, ny = n012.y, nz = n012.z;
                double bestVol = -1.0;
                int cand3 = -1;
                for (int i = 0; i < n; ++i) {
                    if ((i & 1023) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1 || i == i2) continue;
                    Vector3d s = scaled[i];
                    double vol = Math.Abs(nx * (s.x - s0.x) + ny * (s.y - s0.y) + nz * (s.z - s0.z));
                    if (vol > bestVol || (vol == bestVol && (cand3 < 0 || IsBefore(i, cand3)))) {
                        bestVol = vol;
                        cand3 = i;
                    }
                }
                int s3 = 0;
                if (cand3 >= 0) {
                    s3 = Orient3d(i0, i1, i2, cand3);
                    if (s3 != 0)
                        i3 = cand3;
                }
                if (i3 < 0) {
                    bestVol = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1 || i == i2 || i == cand3) continue;
                        Vector3d s = scaled[i];
                        double vol = Math.Abs(nx * (s.x - s0.x) + ny * (s.y - s0.y) + nz * (s.z - s0.z));
                        if (vol > bestVol || (vol == bestVol && (i3 < 0 || IsBefore(i, i3)))) {
                            int sgn = Orient3d(i0, i1, i2, i);
                            if (sgn != 0) {
                                bestVol = vol;
                                i3 = i;
                                s3 = sgn;
                            }
                        }
                    }
                    if (i3 < 0)
                        return 2;
                }

                if (s3 > 0) {
                    int tmp = i1; i1 = i2; i2 = tmp;
                }
                return 3;
            }

            public void MakePlane(int a, int b, int c, out FacePlane plane)
            {
                makeFacePlane(scaled[a], scaled[b], scaled[c], extent, out plane);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void MakePlanePts(Vector3d pa, Vector3d pb, Vector3d pc, out FacePlane plane)
            {
                makeFacePlane(pa, pb, pc, extent, out plane);
            }

            // Direct face-side entry point retained for unit testing (SideOfAFace_EqualsOrient3d).
            public int Side(ref FacePlane plane, int a, int b, int c, int p)
            {
                return SidePt(ref plane, a, b, c, p, scaled[p], out _);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int SidePt(ref FacePlane plane, int a, int b, int c, int p, Vector3d q, out double score)
            {
                double d = plane.Nx * (q.x - plane.Ax) + plane.Ny * (q.y - plane.Ay) + plane.Nz * (q.z - plane.Az);
                if (d < -plane.Bound) {
                    countCall();
                    score = 0.0;
                    return -1;
                }
                if (d > plane.Bound) {
                    countCall();
                    score = d;
                    return 1;
                }
                int s = Orient3d(a, b, c, p);
                score = d > 0.0 ? d : 0.0;
                return s;
            }

            // Required by IHullKernel (used by GridIntKernel where HasCachedFarthest is false);
            // unreachable for DoubleKernel because RunQuickhull tracks the cached farthest point per face.
            public int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next)
            {
                throw new InvalidOperationException("DoubleKernel tracks cached farthest points; PickFarthestPoint is unreachable.");
            }
        }

        // Cache-aligned 104-byte AoS face record: Plane + VisibleStamp + FaceGen fit in the first 64-byte cache line
        // so visibility flood-fill, horizon checks, face creation, and coplanar BFS hit 1-2 lines instead of 10 arrays.
        // Half-edges are encoded as (face << 2) | edge (edge in 0..2).
        // FaceGen > 0 means alive at generation FaceGen; FaceGen < 0 means dead (last generation -FaceGen).
        struct HullFace
        {
            public FacePlane Plane;      // 56 B
            public int VisibleStamp;     // 4 B  (visibility step in Quickhull; reused as PatchOf >= patchBase in merge)
            public int FaceGen;          // 4 B  (> 0 alive, < 0 dead)
            public int C0, C1, C2;       // 12 B
            public int T0, T1, T2;       // 12 B ((twinFace << 2) | twinEdge)
            public int FirstPoint;       // 4 B  (-1: no point outside)
            public int BestPoint;        // 4 B  (cached farthest outside point)
            public double BestDist;      // 8 B  (cached farthest outside score)

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void SetTwin(int e, int twin)
            {
                if (e == 0) T0 = twin;
                else if (e == 1) T1 = twin;
                else T2 = twin;
            }
        }

        struct HorizonSlot
        {
            public int Stamp;
            public int NextVert;
            public int Twin;
        }

        // The faces of a hull under construction, packed as an AoS HullFace[] pool with per-point conflict lists.
        // Kept per thread so small hulls allocate nothing. Dead face slots are reused above ReuseFaceThreshold to keep
        // peak memory near 2R faces on large hulls; FaceGen packed into ActiveQueue skips stale entries while keeping
        // exact FIFO order. New-cone arrays keep OrphanReassign L1-hot even when recycled slots are non-contiguous.
        sealed class HullFaces
        {
            const int MaxKeptFaces = 1 << 15;
            internal const int ReuseFaceThreshold = 512;
            [ThreadStatic] static HullFaces kept;

            public int Count;
            public HullFace[] Faces = new HullFace[64];

            public int[] FreeFaces = new int[64];
            public int FreeCount;

            public int[] NextPoint = new int[64];
            public HorizonSlot[] Horizon = new HorizonSlot[64];
            public int[] VertexMap = new int[64];
            public int[] CompactScratch = new int[64];
            public int[] BucketCounts = new int[65];
            public double[] SortKeys = new double[64];

            public int[] NewFaces = new int[32];
            public FacePlane[] NewPlanes = new FacePlane[32];
            public int[] NewCorners = new int[3 * 32];
            public int[] NewFirst = new int[32];
            public int[] NewBestPt = new int[32];
            public double[] NewBestDist = new double[32];

            public readonly Queue<long> ActiveQueue = new Queue<long>(64);
            public readonly List<int> VisibleList = new List<int>(64);
            public readonly List<int> PatchFaces = new List<int>(32);
            public readonly List<Index3i> TriFacets = new List<Index3i>(64);
            public readonly List<int[]> PolyFacets = new List<int[]>(16);
            public readonly List<int> LoopA = new List<int>(32);
            public readonly List<int> LoopB = new List<int>(32);

            public static HullFaces Take(int points)
            {
                HullFaces f = kept ?? new HullFaces();
                kept = null;
                f.Count = 0;
                f.FreeCount = 0;
                f.ActiveQueue.Clear();
                f.VisibleList.Clear();
                f.PatchFaces.Clear();
                f.TriFacets.Clear();
                f.PolyFacets.Clear();
                f.LoopA.Clear();
                f.LoopB.Clear();
                if (f.NextPoint.Length < points) {
                    int cap = 2 * points;
                    if (cap < 64) cap = 64;
                    f.NextPoint = new int[cap];
                    f.Horizon = new HorizonSlot[cap];
                    f.VertexMap = new int[cap];
                    f.CompactScratch = new int[cap];
                } else {
                    Array.Clear(f.Horizon, 0, points);
                }
                return f;
            }

            public void Return()
            {
                PolyFacets.Clear();
                ActiveQueue.Clear();
                if (Faces.Length <= MaxKeptFaces && NextPoint.Length <= MaxKeptFaces &&
                    FreeFaces.Length <= MaxKeptFaces && TriFacets.Capacity <= MaxKeptFaces &&
                    NewFaces.Length <= MaxKeptFaces && BucketCounts.Length <= MaxKeptFaces &&
                    SortKeys.Length <= MaxKeptFaces)
                    kept = this;
            }

            public int[] EnsureNewFaces(int m)
            {
                if (NewFaces.Length < m) {
                    int cap = NewFaces.Length;
                    while (cap < m) cap <<= 1;
                    NewFaces = new int[cap];
                    NewPlanes = new FacePlane[cap];
                    NewCorners = new int[3 * cap];
                    NewFirst = new int[cap];
                    NewBestPt = new int[cap];
                    NewBestDist = new double[cap];
                }
                return NewFaces;
            }

            public int[] EnsureBucket(int size)
            {
                if (BucketCounts.Length < size) {
                    int cap = BucketCounts.Length;
                    while (cap < size) cap <<= 1;
                    BucketCounts = new int[cap];
                }
                Array.Clear(BucketCounts, 0, size);
                return BucketCounts;
            }

            public double[] EnsureSortKeys(int size)
            {
                if (SortKeys.Length < size) {
                    int cap = SortKeys.Length;
                    while (cap < size) cap <<= 1;
                    SortKeys = new double[cap];
                }
                return SortKeys;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            int allocSlot()
            {
                int f;
                if (FreeCount > 0) {
                    f = FreeFaces[--FreeCount];
                    Faces[f].FaceGen = -Faces[f].FaceGen + 1;
                } else {
                    f = Count++;
                    if (f == Faces.Length)
                        Array.Resize(ref Faces, 2 * f);
                    Faces[f].FaceGen = 1;
                }
                return f;
            }

            public int Add<TKernel>(ref TKernel kernel, int a, int b, int c) where TKernel : struct, IHullKernel
            {
                int f = allocSlot();
                ref HullFace face = ref Faces[f];
                face.C0 = a; face.C1 = b; face.C2 = c;
                face.FirstPoint = -1;
                face.BestPoint = -1;
                face.BestDist = -1.0;
                face.VisibleStamp = 0;
                kernel.MakePlane(a, b, c, out face.Plane);
                return f;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int AddPts<TKernel>(ref TKernel kernel, int a, int b, int c, Vector3d pa, Vector3d pb, Vector3d pc) where TKernel : struct, IHullKernel
            {
                int f = allocSlot();
                ref HullFace face = ref Faces[f];
                face.C0 = a; face.C1 = b; face.C2 = c;
                face.FirstPoint = -1;
                face.BestPoint = -1;
                face.BestDist = -1.0;
                face.VisibleStamp = 0;
                kernel.MakePlanePts(pa, pb, pc, out face.Plane);
                return f;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Free(int f)
            {
                if (FreeCount == FreeFaces.Length)
                    Array.Resize(ref FreeFaces, 2 * FreeFaces.Length);
                FreeFaces[FreeCount++] = f;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Link(int halfEdge, int twin)
            {
                Faces[halfEdge >> 2].SetTwin(halfEdge & 3, twin);
                Faces[twin >> 2].SetTwin(twin & 3, halfEdge);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void AddPoint<TKernel>(ref TKernel kernel, ref HullFace face, int p, double score, bool trackFarthest) where TKernel : struct, IHullKernel
            {
                NextPoint[p] = face.FirstPoint;
                face.FirstPoint = p;
                if (trackFarthest) {
                    double best = face.BestDist;
                    if (score > best || (score == best && kernel.IsBefore(p, face.BestPoint))) {
                        face.BestDist = score;
                        face.BestPoint = p;
                    }
                }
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
        // shared by DoubleKernel and GridIntKernel. Canonical order is maintained via kernel.IsBefore
        // and surviving vertices are sorted at output so large point sets avoid full O(N log N) pre-sorting.
        internal static RawHull RunQuickhull<TKernel>(
            ref TKernel kernel,
            bool mergeCoplanarFaces,
            CancellationToken ct,
            bool materializeTriFacets = true)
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
            try {
                bool cachedFarthest = kernel.HasCachedFarthest;
                faces.Add(ref kernel, i0, i1, i2);
                faces.Add(ref kernel, i0, i3, i1);
                faces.Add(ref kernel, i1, i3, i2);
                faces.Add(ref kernel, i2, i3, i0);
                faces.Link((0 << 2) | 0, (1 << 2) | 2);
                faces.Link((0 << 2) | 1, (2 << 2) | 2);
                faces.Link((0 << 2) | 2, (3 << 2) | 2);
                faces.Link((1 << 2) | 0, (3 << 2) | 1);
                faces.Link((1 << 2) | 1, (2 << 2) | 0);
                faces.Link((2 << 2) | 1, (3 << 2) | 0);

                HullFace[] faceArr = faces.Faces;
                for (int pi = 0; pi < n; ++pi) {
                    if ((pi & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (pi == i0 || pi == i1 || pi == i2 || pi == i3) continue;
                    Vector3d qp = kernel.GetScaled(pi);
                    for (int f = 0; f < 4; ++f) {
                        ref HullFace face = ref faceArr[f];
                        if (kernel.SidePt(ref face.Plane, face.C0, face.C1, face.C2, pi, qp, out double score) > 0) {
                            faces.AddPoint(ref kernel, ref face, pi, score, cachedFarthest);
                            break;
                        }
                    }
                }

                Queue<long> activeWithOutside = faces.ActiveQueue;
                for (int f = 0; f < 4; ++f) {
                    if (faceArr[f].FirstPoint >= 0)
                        activeWithOutside.Enqueue(((long)faceArr[f].FaceGen << 32) | (uint)f);
                }

                List<int> visibleList = faces.VisibleList;
                int[] nextPoint = faces.NextPoint;
                HorizonSlot[] horizon = faces.Horizon;
                int step = 0;

                while (activeWithOutside.Count > 0) {
                    ct.ThrowIfCancellationRequested();
                    long entry = activeWithOutside.Dequeue();
                    int seed = (int)(uint)entry;
                    int gen = (int)(entry >> 32);
                    ref HullFace seedFace = ref faceArr[seed];
                    if (seedFace.FaceGen != gen || seedFace.FirstPoint < 0)
                        continue;

                    int apex = cachedFarthest
                        ? seedFace.BestPoint
                        : kernel.PickFarthestPoint(ref seedFace.Plane,
                            seedFace.C0, seedFace.C1, seedFace.C2, seedFace.FirstPoint, nextPoint);

                    // Flood-fill all faces strictly visible from apex (visibleList is also the queue).
                    ++step;
                    visibleList.Clear();
                    visibleList.Add(seed);
                    seedFace.VisibleStamp = step;
                    Vector3d qApex = kernel.GetScaled(apex);
                    for (int k = 0; k < visibleList.Count; ++k) {
                        int f = visibleList[k];
                        int t0 = faceArr[f].T0, t1 = faceArr[f].T1, t2 = faceArr[f].T2;
                        {
                            int nf = t0 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp != step && kernel.SidePt(ref nface.Plane, nface.C0, nface.C1, nface.C2, apex, qApex, out _) > 0) {
                                nface.VisibleStamp = step;
                                visibleList.Add(nf);
                            }
                        }
                        {
                            int nf = t1 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp != step && kernel.SidePt(ref nface.Plane, nface.C0, nface.C1, nface.C2, apex, qApex, out _) > 0) {
                                nface.VisibleStamp = step;
                                visibleList.Add(nf);
                            }
                        }
                        {
                            int nf = t2 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp != step && kernel.SidePt(ref nface.Plane, nface.C0, nface.C1, nface.C2, apex, qApex, out _) > 0) {
                                nface.VisibleStamp = step;
                                visibleList.Add(nf);
                            }
                        }
                    }

                    // Collect horizon edges (u -> v) whose twin is not visible, storing v and twin directly per u.
                    int start = -1;
                    int m = 0;
                    for (int k = 0; k < visibleList.Count; ++k) {
                        int f = visibleList[k];
                        ref HullFace vf = ref faceArr[f];
                        int c0 = vf.C0, c1 = vf.C1, c2 = vf.C2;
                        int t0 = vf.T0, t1 = vf.T1, t2 = vf.T2;
                        if (faceArr[t0 >> 2].VisibleStamp != step) {
                            if (horizon[c0].Stamp == step)
                                throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                            horizon[c0].Stamp = step;
                            horizon[c0].NextVert = c1;
                            horizon[c0].Twin = t0;
                            m++;
                            if (start < 0 || kernel.IsBefore(c0, start))
                                start = c0;
                        }
                        if (faceArr[t1 >> 2].VisibleStamp != step) {
                            if (horizon[c1].Stamp == step)
                                throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                            horizon[c1].Stamp = step;
                            horizon[c1].NextVert = c2;
                            horizon[c1].Twin = t1;
                            m++;
                            if (start < 0 || kernel.IsBefore(c1, start))
                                start = c1;
                        }
                        if (faceArr[t2 >> 2].VisibleStamp != step) {
                            if (horizon[c2].Stamp == step)
                                throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                            horizon[c2].Stamp = step;
                            horizon[c2].NextVert = c0;
                            horizon[c2].Twin = t2;
                            m++;
                            if (start < 0 || kernel.IsBefore(c2, start))
                                start = c2;
                        }
                    }
                    if (m < 3)
                        throw new InvalidOperationException("ConvexHull3: horizon loop has fewer than 3 edges");

                    // One new face per horizon edge, in loop order; mirror into dense L1-hot cone arrays.
                    int[] newFaces = faces.EnsureNewFaces(m);
                    FacePlane[] newPlanes = faces.NewPlanes;
                    int[] newCorners = faces.NewCorners;
                    int[] newFirst = faces.NewFirst;
                    int[] newBestPt = faces.NewBestPt;
                    double[] newBestDist = faces.NewBestDist;
                    int cur = start;
                    Vector3d pCur = kernel.GetScaled(cur);
                    for (int k = 0; k < m; ++k) {
                        HorizonSlot hs = horizon[cur];
                        if (hs.Stamp != step)
                            throw new InvalidOperationException("ConvexHull3: broken horizon loop");
                        int v = hs.NextVert;
                        int twin = hs.Twin;
                        Vector3d pNext = kernel.GetScaled(v);
                        int f = faces.AddPts(ref kernel, cur, v, apex, pCur, pNext, qApex);
                        faceArr = faces.Faces;
                        newFaces[k] = f;
                        newPlanes[k] = faceArr[f].Plane;
                        int k3 = 3 * k;
                        newCorners[k3] = cur;
                        newCorners[k3 + 1] = v;
                        newCorners[k3 + 2] = apex;
                        newFirst[k] = -1;
                        newBestPt[k] = -1;
                        newBestDist[k] = -1.0;
                        faceArr[f].T0 = twin;
                        faceArr[twin >> 2].SetTwin(twin & 3, f << 2);
                        if (k > 0) {
                            int prevF = newFaces[k - 1];
                            faceArr[prevF].T1 = (f << 2) | 2;
                            faceArr[f].T2 = (prevF << 2) | 1;
                        }
                        cur = v;
                        pCur = pNext;
                    }
                    if (cur != start)
                        throw new InvalidOperationException("ConvexHull3: horizon did not close into one cycle");
                    {
                        int lastF = newFaces[m - 1];
                        int firstF = newFaces[0];
                        faceArr[lastF].T1 = (firstF << 2) | 2;
                        faceArr[firstF].T2 = (lastF << 2) | 1;
                    }

                    // The points of the removed faces go to the first new face they are outside of.
                    int moved = 0;
                    for (int k = 0; k < visibleList.Count; ++k) {
                        int dead = visibleList[k];
                        ref HullFace df = ref faceArr[dead];
                        df.FaceGen = -df.FaceGen;
                        int pi = df.FirstPoint;
                        df.FirstPoint = -1;
                        for (int next; pi >= 0; pi = next) {
                            next = nextPoint[pi];
                            if (pi == apex) continue;
                            if ((++moved & 255) == 0)
                                ct.ThrowIfCancellationRequested();
                            Vector3d qp = kernel.GetScaled(pi);
                            for (int j = 0; j < m; ++j) {
                                int j3 = 3 * j;
                                if (kernel.SidePt(ref newPlanes[j], newCorners[j3], newCorners[j3 + 1], newCorners[j3 + 2], pi, qp, out double score) > 0) {
                                    nextPoint[pi] = newFirst[j];
                                    newFirst[j] = pi;
                                    if (cachedFarthest) {
                                        double best = newBestDist[j];
                                        if (score > best || (score == best && kernel.IsBefore(pi, newBestPt[j]))) {
                                            newBestDist[j] = score;
                                            newBestPt[j] = pi;
                                        }
                                    }
                                    break;
                                }
                            }
                        }
                    }
                    if (faces.Count >= HullFaces.ReuseFaceThreshold) {
                        for (int k = 0; k < visibleList.Count; ++k)
                            faces.Free(visibleList[k]);
                    }
                    for (int j = 0; j < m; ++j) {
                        int first = newFirst[j];
                        if (first >= 0) {
                            int f = newFaces[j];
                            ref HullFace nf = ref faceArr[f];
                            nf.FirstPoint = first;
                            if (cachedFarthest) {
                                nf.BestPoint = newBestPt[j];
                                nf.BestDist = newBestDist[j];
                            }
                            activeWithOutside.Enqueue(((long)nf.FaceGen << 32) | (uint)f);
                        }
                    }
                }

                return mergeCoplanarAndCanonicalize(ref kernel, faces, step, i0, i1, i2, i3, mergeCoplanarFaces, materializeTriFacets, ct);
            } finally {
                faces.Return();
            }
        }

        static RawHull mergeCoplanarAndCanonicalize<TKernel>(
            ref TKernel kernel,
            HullFaces faces,
            int lastStep,
            int i0, int i1, int i2, int i3,
            bool mergeCoplanarFaces,
            bool materializeTriFacets,
            CancellationToken ct)
            where TKernel : struct, IHullKernel
        {
            int fCount = faces.Count;
            int nPts = kernel.Count;
            HullFace[] faceArr = faces.Faces;
            List<Index3i> triFacets = faces.TriFacets;
            List<int[]> polyFacets = faces.PolyFacets;
            triFacets.Clear();
            polyFacets.Clear();

            if (mergeCoplanarFaces) {
                // Reuse HullFace.VisibleStamp as PatchOf with offset patchBase = lastStep + 1 (zero clear on normal hulls).
                int patchBase = lastStep + 1;
                if ((long)patchBase + fCount >= int.MaxValue) {
                    for (int i = 0; i < fCount; ++i)
                        faceArr[i].VisibleStamp = 0;
                    patchBase = 1;
                }
                HorizonSlot[] horizon = faces.Horizon;
                int patchStep = lastStep;
                if ((long)patchStep + fCount >= int.MaxValue) {
                    Array.Clear(horizon, 0, nPts);
                    patchStep = 0;
                }

                List<int> patchFaces = faces.PatchFaces;
                List<int> loop = faces.LoopA;
                List<int> kept = faces.LoopB;
                int[] refCandidates = new int[4] { i0, i1, i2, i3 };

                for (int i = 0; i < fCount; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    ref HullFace seedFace = ref faceArr[i];
                    if (seedFace.FaceGen <= 0 || seedFace.VisibleStamp >= patchBase) continue;

                    // BFS across twin edges whose opposite vertex is exactly coplanar with the seed triangle.
                    int patchId = patchBase + i;
                    int sc0 = seedFace.C0, sc1 = seedFace.C1, sc2 = seedFace.C2;
                    patchFaces.Clear();
                    seedFace.VisibleStamp = patchId;
                    patchFaces.Add(i);
                    for (int k = 0; k < patchFaces.Count; ++k) {
                        if ((k & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        int f = patchFaces[k];
                        int t0 = faceArr[f].T0, t1 = faceArr[f].T1, t2 = faceArr[f].T2;
                        {
                            int nf = t0 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp < patchBase) {
                                int ne = t0 & 3;
                                int opp = ne == 0 ? nface.C2 : (ne == 1 ? nface.C0 : nface.C1);
                                if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, opp, kernel.GetScaled(opp), out _) == 0) {
                                    nface.VisibleStamp = patchId;
                                    patchFaces.Add(nf);
                                }
                            }
                        }
                        {
                            int nf = t1 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp < patchBase) {
                                int ne = t1 & 3;
                                int opp = ne == 0 ? nface.C2 : (ne == 1 ? nface.C0 : nface.C1);
                                if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, opp, kernel.GetScaled(opp), out _) == 0) {
                                    nface.VisibleStamp = patchId;
                                    patchFaces.Add(nf);
                                }
                            }
                        }
                        {
                            int nf = t2 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp < patchBase) {
                                int ne = t2 & 3;
                                int opp = ne == 0 ? nface.C2 : (ne == 1 ? nface.C0 : nface.C1);
                                if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, opp, kernel.GetScaled(opp), out _) == 0) {
                                    nface.VisibleStamp = patchId;
                                    patchFaces.Add(nf);
                                }
                            }
                        }
                    }
                    if (patchFaces.Count == 1) {
                        triFacets.Add(new Index3i(sc0, sc1, sc2));
                        continue;
                    }

                    // The boundary of the patch: the edges whose twin is outside of it.
                    ++patchStep;
                    int edgeCount = 0;
                    int firstU = int.MaxValue;
                    for (int k = 0; k < patchFaces.Count; ++k) {
                        int f = patchFaces[k];
                        ref HullFace pf = ref faceArr[f];
                        int c0 = pf.C0, c1 = pf.C1, c2 = pf.C2;
                        if (faceArr[pf.T0 >> 2].VisibleStamp != patchId) {
                            if (horizon[c0].Stamp == patchStep)
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            horizon[c0].Stamp = patchStep;
                            horizon[c0].NextVert = c1;
                            edgeCount++;
                            if (c0 < firstU) firstU = c0;
                        }
                        if (faceArr[pf.T1 >> 2].VisibleStamp != patchId) {
                            if (horizon[c1].Stamp == patchStep)
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            horizon[c1].Stamp = patchStep;
                            horizon[c1].NextVert = c2;
                            edgeCount++;
                            if (c1 < firstU) firstU = c1;
                        }
                        if (faceArr[pf.T2 >> 2].VisibleStamp != patchId) {
                            if (horizon[c2].Stamp == patchStep)
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            horizon[c2].Stamp = patchStep;
                            horizon[c2].NextVert = c0;
                            edgeCount++;
                            if (c2 < firstU) firstU = c2;
                        }
                    }
                    if (edgeCount < 3)
                        throw new InvalidOperationException("ConvexHull3: coplanar facet boundary has fewer than 3 vertices");

                    loop.Clear();
                    int cur = firstU;
                    for (int k = 0; k < edgeCount; ++k) {
                        loop.Add(cur);
                        if (horizon[cur].Stamp != patchStep)
                            throw new InvalidOperationException("ConvexHull3: broken coplanar facet loop");
                        cur = horizon[cur].NextVert;
                    }
                    if (cur != firstU)
                        throw new InvalidOperationException("ConvexHull3: coplanar facet boundary has multiple loops");

                    // Pick an initial simplex vertex strictly behind the facet plane so Orient3d(prev, curr, next, refVert) == 0 iff collinear.
                    int refVert = -1;
                    for (int r = 0; r < 4; ++r) {
                        int rc = refCandidates[r];
                        if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, rc, kernel.GetScaled(rc), out _) < 0) {
                            refVert = rc;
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
                        kept.Clear();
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
                        if (kept.Count >= 3) {
                            List<int> tmp = loop;
                            loop = kept;
                            kept = tmp;
                        } else {
                            dropped = false;
                        }
                    } while (dropped);

                    if (loop.Count == 3)
                        triFacets.Add(new Index3i(loop[0], loop[1], loop[2]));
                    else
                        polyFacets.Add(loop.ToArray());
                }
            } else {
                for (int i = 0; i < fCount; ++i) {
                    ref HullFace face = ref faceArr[i];
                    if (face.FaceGen <= 0) continue;
                    triFacets.Add(new Index3i(face.C0, face.C1, face.C2));
                }
            }

            // Collect unique surviving input indices in ascending canonical order.
            int[] map = faces.VertexMap;
            int[] compactBuf = faces.CompactScratch;
            Array.Clear(map, 0, nPts);
            int triCount = triFacets.Count;
            int polyCount = polyFacets.Count;
            int vCount = 0;
            if (kernel.IsPreSorted) {
                for (int i = 0; i < triCount; ++i) {
                    Index3i t = triFacets[i];
                    map[t.a] = 1;
                    map[t.b] = 1;
                    map[t.c] = 1;
                }
                for (int i = 0; i < polyCount; ++i) {
                    int[] lp = polyFacets[i];
                    for (int k = 0; k < lp.Length; ++k)
                        map[lp[k]] = 1;
                }
                for (int i = 0; i < nPts; ++i) {
                    if (map[i] != 0) {
                        map[i] = vCount;
                        compactBuf[vCount++] = i;
                    }
                }
            } else {
                for (int i = 0; i < triCount; ++i) {
                    Index3i t = triFacets[i];
                    if (map[t.a] == 0) { map[t.a] = 1; compactBuf[vCount++] = t.a; }
                    if (map[t.b] == 0) { map[t.b] = 1; compactBuf[vCount++] = t.b; }
                    if (map[t.c] == 0) { map[t.c] = 1; compactBuf[vCount++] = t.c; }
                }
                for (int i = 0; i < polyCount; ++i) {
                    int[] lp = polyFacets[i];
                    for (int k = 0; k < lp.Length; ++k) {
                        int v = lp[k];
                        if (map[v] == 0) { map[v] = 1; compactBuf[vCount++] = v; }
                    }
                }
                kernel.SortCompactVertices(compactBuf, vCount, faces.EnsureSortKeys(vCount));
                for (int c = 0; c < vCount; ++c)
                    map[compactBuf[c]] = c;
            }
            var compactToInput = new int[vCount];
            Array.Copy(compactBuf, compactToInput, vCount);

            // Fast path when every facet is a triangle: fuse remap + bucket counting into one pass.
            if (polyCount == 0) {
                Index3i[] triArr;
                if (triCount <= 32) {
                    triArr = new Index3i[triCount];
                    for (int i = 0; i < triCount; ++i) {
                        Index3i t = triFacets[i];
                        triArr[i] = RotateTriMin(new Index3i(map[t.a], map[t.b], map[t.c]));
                    }
                    Array.Sort(triArr, default(TriComparer));
                } else {
                    int[] counts = faces.EnsureBucket(vCount + 1);
                    for (int i = 0; i < triCount; ++i) {
                        Index3i t = triFacets[i];
                        Index3i rt = RotateTriMin(new Index3i(map[t.a], map[t.b], map[t.c]));
                        triFacets[i] = rt;
                        counts[rt.a + 1]++;
                    }
                    triArr = bucketSortTrisPreCounted(triFacets, vCount, counts, faces);
                }

                int[][] facets = null;
                if (materializeTriFacets) {
                    facets = new int[triCount][];
                    for (int i = 0; i < triCount; ++i) {
                        Index3i t = triArr[i];
                        facets[i] = new int[3] { t.a, t.b, t.c };
                    }
                }
                return new RawHull {
                    Dimension = 3,
                    CompactToInput = compactToInput,
                    Triangles = triArr,
                    Facets = facets
                };
            }

            int totalFacets = triCount + polyCount;
            var allFacets = new int[totalFacets][];
            for (int i = 0; i < triCount; ++i) {
                Index3i t = triFacets[i];
                Index3i rt = RotateTriMin(new Index3i(map[t.a], map[t.b], map[t.c]));
                triFacets[i] = rt;
                allFacets[i] = new int[3] { rt.a, rt.b, rt.c };
            }
            for (int i = 0; i < polyCount; ++i) {
                int[] lp = polyFacets[i];
                int count = lp.Length;
                int minIdx = 0;
                int minVert = map[lp[0]];
                for (int k = 1; k < count; ++k) {
                    int mv = map[lp[k]];
                    if (mv < minVert) {
                        minVert = mv;
                        minIdx = k;
                    }
                }
                var fArr = new int[count];
                for (int k = 0; k < count; ++k)
                    fArr[k] = map[lp[(minIdx + k) % count]];
                allFacets[triCount + i] = fArr;

                int v0 = fArr[0];
                for (int k = 1; k < count - 1; ++k)
                    triFacets.Add(RotateTriMin(new Index3i(v0, fArr[k], fArr[k + 1])));
            }

            Index3i[] allTris = bucketSortTris(triFacets, vCount, faces);
            if (totalFacets <= 32)
                Array.Sort(allFacets, default(FacetArrayComparer));
            else
                allFacets = bucketSortFacets(allFacets, vCount, faces);

            return new RawHull {
                Dimension = 3,
                CompactToInput = compactToInput,
                Triangles = allTris,
                Facets = allFacets
            };
        }

        // O(V + F) 1-pass bucket sort by rotated minimum vertex rt.a (0 <= rt.a < vCount), then exact (b, c) order per bucket.
        static Index3i[] bucketSortTris(List<Index3i> tris, int vCount, HullFaces faces)
        {
            int triCount = tris.Count;
            if (triCount <= 32) {
                var triArr = new Index3i[triCount];
                for (int i = 0; i < triCount; ++i)
                    triArr[i] = tris[i];
                Array.Sort(triArr, default(TriComparer));
                return triArr;
            }
            int[] counts = faces.EnsureBucket(vCount + 1);
            for (int i = 0; i < triCount; ++i)
                counts[tris[i].a + 1]++;
            return bucketSortTrisPreCounted(tris, vCount, counts, faces);
        }

        static Index3i[] bucketSortTrisPreCounted(List<Index3i> tris, int vCount, int[] counts, HullFaces faces)
        {
            int triCount = tris.Count;
            for (int v = 1; v <= vCount; ++v)
                counts[v] += counts[v - 1];

            int[] writePos = faces.CompactScratch;
            Array.Copy(counts, writePos, vCount);
            var triArr = new Index3i[triCount];
            for (int i = 0; i < triCount; ++i) {
                Index3i rt = tris[i];
                triArr[writePos[rt.a]++] = rt;
            }

            for (int v = 0; v < vCount; ++v) {
                int s = counts[v], e = counts[v + 1];
                int len = e - s;
                if (len == 2) {
                    Index3i x = triArr[s], y = triArr[s + 1];
                    if (x.b > y.b || (x.b == y.b && x.c > y.c)) {
                        triArr[s] = y;
                        triArr[s + 1] = x;
                    }
                } else if (len > 2) {
                    if (len <= 16) {
                        for (int p = s + 1; p < e; ++p) {
                            Index3i key = triArr[p];
                            int q = p - 1;
                            while (q >= s && (triArr[q].b > key.b || (triArr[q].b == key.b && triArr[q].c > key.c))) {
                                triArr[q + 1] = triArr[q];
                                q--;
                            }
                            triArr[q + 1] = key;
                        }
                    } else {
                        Array.Sort(triArr, s, len, default(TriComparer));
                    }
                }
            }
            return triArr;
        }

        static int[][] bucketSortFacets(int[][] facets, int vCount, HullFaces faces)
        {
            int total = facets.Length;
            int[] counts = faces.EnsureBucket(vCount + 1);
            for (int i = 0; i < total; ++i)
                counts[facets[i][0] + 1]++;
            for (int v = 1; v <= vCount; ++v)
                counts[v] += counts[v - 1];

            int[] writePos = faces.CompactScratch;
            Array.Copy(counts, writePos, vCount);
            var sorted = new int[total][];
            for (int i = 0; i < total; ++i) {
                int[] f = facets[i];
                sorted[writePos[f[0]]++] = f;
            }

            for (int v = 0; v < vCount; ++v) {
                int s = counts[v], e = counts[v + 1];
                int len = e - s;
                if (len == 2) {
                    if (default(FacetArrayComparer).Compare(sorted[s], sorted[s + 1]) > 0) {
                        int[] tmp = sorted[s];
                        sorted[s] = sorted[s + 1];
                        sorted[s + 1] = tmp;
                    }
                } else if (len > 2) {
                    Array.Sort(sorted, s, len, default(FacetArrayComparer));
                }
            }
            return sorted;
        }

        readonly struct FacetArrayComparer : IComparer<int[]>
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int Compare(int[] a, int[] b)
            {
                int len = a.Length < b.Length ? a.Length : b.Length;
                for (int i = 0; i < len; ++i) {
                    int c = a[i].CompareTo(b[i]);
                    if (c != 0) return c;
                }
                return a.Length.CompareTo(b.Length);
            }
        }

        readonly struct TriComparer : IComparer<Index3i>
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int Compare(Index3i x, Index3i y)
            {
                int c = x.a.CompareTo(y.a);
                if (c != 0) return c;
                c = x.b.CompareTo(y.b);
                if (c != 0) return c;
                return x.c.CompareTo(y.c);
            }
        }
    }
}
