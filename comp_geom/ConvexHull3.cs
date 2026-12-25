// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// ConvexHull3: this file holds the public options, results and queries. Further parts (ConvexHull3.ExactGrid.cs: the hull on an integer grid):
//   ConvexHull3.Input.cs: collecting, deduplicating and mapping the input points, building the output mesh, and helper types
//   ConvexHull3.Measures.cs: exact volume, area and the shifted integer grid
//   ConvexHull3.Kernel.cs: the double-filtered orientation kernel and the face records
//   ConvexHull3.Quickhull.cs: Quickhull with conflict lists, coplanar face merging and canonical order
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
    }
}
