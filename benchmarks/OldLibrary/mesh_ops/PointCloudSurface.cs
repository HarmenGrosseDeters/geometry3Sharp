using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using System.Diagnostics.CodeAnalysis;

namespace gs
{
    /// <summary>
    /// A surface through an unoriented point cloud with more detail than the alpha wrap (docs/internal/design/POINT_CLOUD_RECONSTRUCTION.md,
    /// step C1). The normals come from <see cref="PointCloudNormals"/> (PCA axes oriented with an alpha wrap); the surface is
    /// the 0.5 iso-surface of the fast winding number of the oriented points (Barill et al. 2018: PointAABBTree3.FastWindingNumber),
    /// each point weighted with the area it stands for (PointCloudNormals.PointArea, from the density of its neighbours), extracted
    /// by marching cubes on a grid of CubeSize.
    ///
    /// Where the cloud has no data the alpha wrap is used instead of the winding number: a grid node whose nearest point is
    /// farther than HoleFactor times the local spacing of that point (a hole, a gap in the sampling, or the empty space far from the
    /// cloud) takes the signed distance to the wrap, blended over half that distance into the winding number field. So a hole is
    /// bridged by the wrap and not by the sagging winding number field, and the winding number is evaluated only within
    /// about 1.5 * HoleFactor local spacings of the points (the narrow band). The result is therefore not guaranteed to enclose the
    /// points (the guarantee of the wrap): it is the iso-surface of a blended field. When ScannerPositions is set, PointCloudNormals
    /// does not escalate Alpha, so the wrap can enter a gap instead of enclosing the oriented solid; when sampled points just inside
    /// the winding surface fall outside the wrap, the winding number is used throughout. If over 5 % of the bypassed surface area
    /// has its triangle centroid farther than 3.7 * Spacing from the nearest point, the surface is rebuilt with the wrap;
    /// WrapBypassed reports whether the final result bypassed the wrap, and WrapAreaFraction is computed in both cases.
    ///
    /// The result is cleaned of small closed components (bubbles of the winding number field of noisy data): components with less
    /// than MinComponentAreaFraction of the area of the largest are removed, and the number removed and their share of the area are
    /// reported (ComponentsRemoved, RemovedAreaFraction). Nothing is removed silently, and a removal must not take data with it: if more
    /// than MaxUncoveredFraction of the points are then farther than CoverFactor local spacings from the result (a small separate object
    /// is not a bubble), the status is DataDropped. The Status is Success only for a single closed, manifold component that covers the data.
    ///
    /// Limits: the surface follows the data to about CubeSize; sharp features are rounded; the normals are only as good as
    /// PointCloudNormals (an open sheet or thin walls have no orientation, the status says so); the cost is that of the grid
    /// (about (extent / CubeSize)^3 nodes with a nearest-point query and, near the data, a winding number evaluation each; the
    /// grid is evaluated in parallel). Compute() can be called again; parallel and serial runs give the same mesh.
    /// </summary>
    [Experimental("G3EXP001")]
    public class PointCloudSurface
    {
        public enum SurfaceStatus
        {
            Success = 0,
            /// <summary> the normals stage failed or is not reliable (see NormalsStatus): no surface is built </summary>
            NormalsFailed = 1,
            /// <summary> the iso-surface is empty </summary>
            EmptyResult = 2,
            /// <summary> the result is not a single clean component (closed, manifold, finite, no bowtie, consistently oriented, not inside out: MeshRobustRepair.FindDefects without the self-intersection and degenerate-triangle tests; see Error); Result is set for diagnostics </summary>
            NotClean = 3,
            /// <summary> the grid would have more nodes than MaxGridNodes </summary>
            GridTooLarge = 4,
            /// <summary> more than MaxUncoveredFraction of the points are farther than CoverFactor local spacings from the result: a part of the input is not in it (a small separate object was removed as a bubble, or the field lost a part); Result is set </summary>
            DataDropped = 5,
            /// <summary> an option is out of range (see Error) </summary>
            InvalidOptions = 6
        }

        public IList<Vector3d> Points;

        /// <summary> grid cell size; not positive: Spacing / 2.5 </summary>
        public double CubeSize = 0;
        /// <summary>
        /// the data zone around a point is HoleFactor local spacings; beyond it (blended over the next half) the wrap is used.
        /// Measured on a torus with a removed patch (6000 points): 2.5 let the winding number sag into the hole (max deviation
        /// 0.242 against 0.141 of the wrap), 1.5 gave 0.171, 1.0 gave 0.141 but 4 % of the surface of a clean cloud then comes from
        /// the wrap and 2-3 times as many bubble components appear on noisy data
        /// </summary>
        public double HoleFactor = 1.5;
        /// <summary> components with less than this fraction of the area of the largest are removed (and reported); a surface with no point near it is not built at all, see ComponentsRemoved </summary>
        public double MinComponentAreaFraction = 0.05;
        /// <summary>
        /// stop (GridTooLarge) if the grid has more nodes. The value of every node of the grid is remembered in a dense array of 8 bytes per
        /// node (#1842: marching cubes asks for each node up to four times), allocated for the grid of the run only: 8 bytes times the nodes
        /// with a margin of one layer on each axis, about 162 MB for a cubic grid at the default limit of 20 million nodes (plus about 2 bytes per node while the cells near the surface are
        /// followed, and the values at the edge points of the surface) and up to 1.5 times
        /// that for a flat one (the remembered winding numbers of the band took about 50 bytes per band node before, so a grid with less than
        /// about 16 % of its nodes in the band needs more memory now; a sphere of 8000 points, 23 % in the band: 23 MB against 32 MB). Above
        /// 2^27 nodes (a raised limit), or if the array cannot be allocated, only the band is remembered, as before: slower, the same result
        /// </summary>
        public long MaxGridNodes = 20000000;
        /// <summary> Success needs at most this fraction of the points farther than CoverFactor local spacings from the result (else DataDropped) </summary>
        public double MaxUncoveredFraction = 0.01;
        public double CoverFactor = 4;
        /// <summary> options of the normals stage (0: chosen by it) </summary>
        public double Alpha = 0, Offset = 0;
        public bool Parallel = true;

        // results
        public SurfaceStatus Status;
        public string Error = "";
        public DMesh3 Result;
        /// <summary> optional, null by default: see PointCloudNormals.ScannerPositions (one per point) </summary>
        public IList<Vector3d> ScannerPositions;
        /// <summary> the normals stage with its results (Normals, Confident, Wrap, Spacing, ...) </summary>
        public PointCloudNormals NormalsStage;
        public double Spacing, UsedCubeSize;
        public long GridNodes;
        /// <summary> evaluations of the winding number (near the points and along the surface, #3412; marching cubes asks for a node up to 4 times, the evaluations are remembered). Approximate: two threads may evaluate the same node, so it differs a little from run to run (the mesh does not) </summary>
        public long BandNodes;
        /// <summary> the fraction of the points farther than CoverFactor local spacings from the result </summary>
        public double UncoveredFraction;
        /// <summary>
        /// small components removed. A surface of the field that no point is near (and that does not reach the first cell layer in x) is not
        /// built at all and not counted, whatever its size and whatever MinComponentAreaFraction; a cloud that was NotClean only because of
        /// such a surface is a Success
        /// </summary>
        public int ComponentsRemoved;
        /// <summary> removed area as a fraction of the area before the cleanup </summary>
        public double RemovedAreaFraction;
        /// <summary> the part of the result area away from the points (holes, gaps), computed both with the wrap and when the wrap is bypassed </summary>
        public double WrapAreaFraction;
        /// <summary> true if the final result bypassed the alpha wrap (pure winding number); false if the wrap was used (including after a fallback rebuild) </summary>
        public bool WrapBypassed { get; private set; }
        /// <summary> time of the phases in milliseconds: normals, trees, grid, cleanup </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();

        public PointCloudSurface(IList<Vector3d> points)
        {
            Points = points;
        }

        public bool Compute()
        {
            Result = null; NormalsStage = null; Spacing = UsedCubeSize = 0; GridNodes = 0; BandNodes = 0; DenseNodeCache = false; LatticeNodes = LatticeEvaluations = 0;
            ComponentsRemoved = 0; RemovedAreaFraction = 0; WrapAreaFraction = 0; WrapBypassed = false; Error = "";
            PhaseMilliseconds = new Dictionary<string, long>();
            var timer = System.Diagnostics.Stopwatch.StartNew();
            UncoveredFraction = 0;
            Status = SurfaceStatus.NotClean;          // (an exception leaves a status that is not Success)
            string invalid = InvalidOption();
            if (invalid != null) {
                Status = SurfaceStatus.InvalidOptions;
                Error = invalid;        // (one message for all options named only four of the six, #1786)
                return false;
            }

            NormalsStage = new PointCloudNormals(Points) { Alpha = Alpha, Offset = Offset, Parallel = Parallel, ScannerPositions = ScannerPositions };
            bool ok = NormalsStage.Compute();
            Spacing = NormalsStage.Spacing;
            PhaseMilliseconds["normals"] = timer.ElapsedMilliseconds; timer.Restart();
            if (!ok) {
                Status = SurfaceStatus.NormalsFailed;
                Error = "normals: " + NormalsStage.Status + " " + NormalsStage.Error;
                return false;
            }

            // unique points with their oriented normals and areas (exact duplicates are one point)
            int n = Points.Count;
            var seen = new Dictionary<Vector3d, int>();
            var ps = new DMesh3(true, false, false, false);
            var area = new List<double>();
            for (int i = 0; i < n; ++i) {
                Vector3d p = Points[i];
                Vector3d key = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);        // (-0.0 + 0.0 is +0.0: the same point as PointCloudNormals merges)
                if (seen.ContainsKey(key)) continue;
                seen[key] = i;
                ps.AppendVertex(new NewVertexInfo(p, new Vector3f(NormalsStage.Normals[i])));
                area.Add(NormalsStage.PointArea[i]);
            }
            int m = ps.VertexCount;
            double[] pointSpacing = new double[m];
            for (int i = 0; i < m; ++i) pointSpacing[i] = Math.Sqrt(area[i]);
            var pointTree = new PointAABBTree3(ps, true);
            pointTree.FWNAreaEstimateF = (vid) => area[vid];
            pointTree.FastWindingNumber(ps.GetVertex(0));         // (build the cache before the parallel part)
            DMesh3 wrap = NormalsStage.Wrap;
            var wrapTree = new DMeshAABBTree3(wrap, true);
            wrapTree.FindNearestTriangle(ps.GetVertex(0));
            bool useWrap = !AllowWrapBypass || ScannerPositions == null || WrapEnclosesSolid(ps, pointSpacing, pointTree, wrapTree, HoleFactor, Parallel);

            PhaseMilliseconds["trees"] = timer.ElapsedMilliseconds; timer.Restart();
            UsedCubeSize = CubeSize > 0 ? CubeSize : Spacing / 2.5;
            AxisAlignedBox3d bounds = wrap.CachedBounds;
            bounds.Expand(2 * UsedCubeSize);
            double cells = (Math.Floor(bounds.Width / UsedCubeSize) + 2) * (Math.Floor(bounds.Height / UsedCubeSize) + 2) * (Math.Floor(bounds.Depth / UsedCubeSize) + 2);
            if (!(cells <= MaxGridNodes)) {
                Status = SurfaceStatus.GridTooLarge;
                Error = "the grid has about " + cells.ToString("0") + " nodes";
                return false;
            }

            double hole = HoleFactor;
            // marching cubes asks for every node up to four times (once per cell around it): remember the values of all nodes, those in the
            // band and those the wrap decides (#1842: the wrap-only nodes were evaluated four times, 70 % of the time). A value is a pure function
            // of the node, so the order of the queries does not matter and two threads that compute the same node store the same bits. The
            // values are stored as their bits in a long, written and read with Volatile (atomic for a long also on 32-bit runtimes, where a double store is not);
            // the bits of a value that is not yet known are a NaN with a payload that arithmetic does not make (a field value with these bits would
            // only be computed again at each query, never be wrong). A grid of more than DenseNodeLimit nodes (raised MaxGridNodes), or one whose
            // array cannot be allocated, keeps the band-only memo of before (the same values: slower, less memory)
            double ox = bounds.Min.x, oy = bounds.Min.y, oz = bounds.Min.z, cs = UsedCubeSize;
            long nodesX = MathUtil.FloorToLongSaturating(bounds.Width / cs) + 3, nodesY = MathUtil.FloorToLongSaturating(bounds.Height / cs) + 3;
            long nodesZ = MathUtil.FloorToLongSaturating(bounds.Depth / cs) + 3;
            double denseNodes = (double)nodesX * nodesY * nodesZ;             // (in double: the product of a raised MaxGridNodes can overflow a long)
            long gridMs = 0, cleanupMs = 0;

            DMesh3 buildSurface(bool withWrap)
            {
                long band = 0, latticeEvaluations = 0;
                long[] memo = null;
                if (denseNodes <= DenseNodeLimit) {
                    try { memo = new long[(long)denseNodes]; } catch (OutOfMemoryException) { memo = null; }
                    if (memo != null)
                        for (long i = 0; i < memo.LongLength; ++i) memo[i] = UnknownNodeBits;
                }
                DenseNodeCache = memo != null;
                var bandMemo = memo == null ? new System.Collections.Concurrent.ConcurrentDictionary<long, double>(EdgeKeyComparer.Instance) : null;
                RawFieldF rawField = null;
                // marching cubes finds the root of an edge once per cell around it, with the same points each time (#3412)
                var rootMemo = new System.Collections.Concurrent.ConcurrentDictionary<Vector3d, double>();
                Func<Vector3d, double> offLatticeField = (p) => rawField(p, out bool offLattice);
                Func<Vector3d, double> field = (p) => {
                    // (the root finder of marching cubes also asks for points between the nodes: those are not remembered)
                    double fx = (p.x - ox) / cs, fy = (p.y - oy) / cs, fz = (p.z - oz) / cs;
                    double rx = Math.Round(fx), ry = Math.Round(fy), rz = Math.Round(fz);
                    // a lattice node is Min + cs * index, so it is off by the rounding of the coordinate only; the points of the root finder
                    // are at least 1e-5 of an edge away from a node
                    double tx = Math.Min(1e-6, 1e-9 + 8 * 2.3e-16 * Math.Max(Math.Abs(p.x), Math.Abs(ox)) / cs);
                    double ty = Math.Min(1e-6, 1e-9 + 8 * 2.3e-16 * Math.Max(Math.Abs(p.y), Math.Abs(oy)) / cs);
                    double tz = Math.Min(1e-6, 1e-9 + 8 * 2.3e-16 * Math.Max(Math.Abs(p.z), Math.Abs(oz)) / cs);
                    if (Math.Abs(fx - rx) > tx || Math.Abs(fy - ry) > ty || Math.Abs(fz - rz) > tz)
                        return rootMemo.GetOrAdd(p, offLatticeField);
                    long ix = MathUtil.ToLongSaturating(rx), iy = MathUtil.ToLongSaturating(ry), iz = MathUtil.ToLongSaturating(rz);
                    if (ix < 0 || iy < 0 || iz < 0 || ix >= nodesX || iy >= nodesY || iz >= nodesZ)
                        return rawField(p, out bool outside);          // (not a node of the grid: not remembered)
                    long key = (iz * nodesY + iy) * nodesX + ix;
                    double v;
                    if (memo == null) {
                        // the band-only memo (a wrap-only node is not remembered)
                        if (bandMemo.TryGetValue(key, out v)) return v;
                        System.Threading.Interlocked.Increment(ref latticeEvaluations);
                        v = rawField(p, out bool inBandOnly);
                        if (inBandOnly) bandMemo[key] = v;
                        return v;
                    }
                    long bits = System.Threading.Volatile.Read(ref memo[key]);         // (atomic for a long also on 32-bit runtimes)
                    if (bits != UnknownNodeBits) return BitConverter.Int64BitsToDouble(bits);
                    System.Threading.Interlocked.Increment(ref latticeEvaluations);
                    v = rawField(p, out bool inBand);
                    System.Threading.Volatile.Write(ref memo[key], BitConverter.DoubleToInt64Bits(v));
                    return v;
                };
                rawField = (Vector3d p, out bool inBand) => {
                    inBand = false;
                    int j = pointTree.FindNearestPoint(p);
                    double s = pointSpacing[j];
                    double d = ps.GetVertex(j).Distance(p);
                    double r = hole * s;
                    double mask = d <= r ? 0 : (d >= 1.5 * r ? 1 : Smooth((d - r) / (0.5 * r)));
                    double wrapField = 0;
                    if (withWrap && mask > 0) {
                        double sqr;
                        int t = wrapTree.FindNearestTriangle(p, out sqr);
                        double dist = t == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(sqr);
                        wrapField = wrapTree.IsInside(p) ? -dist : dist;
                        if (mask >= 1) return wrapField;
                    }
                    inBand = true;
                    System.Threading.Interlocked.Increment(ref band);
                    double w = pointTree.FastWindingNumber(p);
                    double windField = (0.5 - w) * s;
                    return withWrap && mask > 0 ? (1 - mask) * windField + mask * wrapField : windField;
                };

                var mc = new MarchingCubes() {
                    Implicit = new FuncImplicit(field), Bounds = bounds, CubeSize = UsedCubeSize, IsoValue = 0,
                    RootMode = MarchingCubes.RootfindingModes.LerpSteps, ParallelCompute = Parallel
                };
                if (memo != null)
                    EvaluateNearSurfaceOnly(memo, field, ps, bounds, cs, nodesX, nodesY, nodesZ);
                mc.Generate();
                GridNodes = (long)mc.CellDimensions.x * mc.CellDimensions.y * mc.CellDimensions.z;
                LatticeNodes = (long)(mc.CellDimensions.x + 1) * (mc.CellDimensions.y + 1) * (mc.CellDimensions.z + 1);
                LatticeEvaluations = latticeEvaluations;
                BandNodes = band;
                gridMs += timer.ElapsedMilliseconds; timer.Restart();
                DMesh3 built = mc.Mesh;
                if (built == null || built.TriangleCount == 0)
                    return null;

                // small closed components (bubbles of the winding number field): removed, counted, reported
                var comps = new MeshConnectedComponents(built);
                comps.FindConnectedT();
                double[] areas = comps.Components.Select(c => c.Indices.Sum(t => built.GetTriArea(t))).ToArray();
                double total = areas.Sum(), biggest = areas.Max();
                double removed = 0;
                int removedCount = 0;
                for (int i = 0; i < areas.Length; ++i) {
                    if (areas[i] >= MinComponentAreaFraction * biggest) continue;
                    foreach (int t in comps.Components[i].Indices) built.RemoveTriangle(t, true);
                    removed += areas[i]; removedCount++;
                }
                ComponentsRemoved = removedCount;
                RemovedAreaFraction = total > 0 ? removed / total : 0;
                Result = built;
                return built;
            }

            DMesh3 mesh = buildSurface(useWrap);
            if (mesh == null) {
                PhaseMilliseconds["grid"] = gridMs;
                Status = SurfaceStatus.EmptyResult; Error = "the iso-surface is empty"; return false;
            }

            if (!useWrap) {
                double farArea = 0, totalArea = 0, farLimit = BypassFarFactor * Spacing;
                foreach (int t in mesh.TriangleIndices()) {
                    double a = mesh.GetTriArea(t);
                    totalArea += a;
                    Vector3d c = mesh.GetTriCentroid(t);
                    int j = pointTree.FindNearestPoint(c);
                    if (ps.GetVertex(j).Distance(c) > farLimit) farArea += a;
                }
                if (totalArea > 0 && farArea > BypassMaxFarAreaFraction * totalArea) {
                    cleanupMs += timer.ElapsedMilliseconds; timer.Restart();
                    useWrap = true;
                    mesh = buildSurface(true);
                    if (mesh == null) {
                        PhaseMilliseconds["grid"] = gridMs;
                        PhaseMilliseconds["cleanup"] = cleanupMs;
                        Status = SurfaceStatus.EmptyResult; Error = "the iso-surface is empty"; return false;
                    }
                }
            }
            WrapBypassed = !useWrap;

            // the part of the result away from the points (computed both with the wrap and when the wrap is bypassed)
            double wrapArea = 0, all = 0;
            foreach (int t in mesh.TriangleIndices()) {
                double a = mesh.GetTriArea(t);
                all += a;
                Vector3d c = mesh.GetTriCentroid(t);
                int j = pointTree.FindNearestPoint(c);
                if (ps.GetVertex(j).Distance(c) > hole * pointSpacing[j]) wrapArea += a;
            }
            WrapAreaFraction = all > 0 ? wrapArea / all : 0;

            cleanupMs += timer.ElapsedMilliseconds; timer.Restart();
            PhaseMilliseconds["grid"] = gridMs;
            PhaseMilliseconds["cleanup"] = cleanupMs;
            // every point should be near the result: a component removed as a bubble that holds data (a small separate object) is not a bubble
            var resultTree = new DMeshAABBTree3(mesh, true);
            int uncovered = 0;
            for (int i = 0; i < m; ++i) {
                double sqr;
                int tid = resultTree.FindNearestTriangle(ps.GetVertex(i), out sqr);
                if (tid == DMesh3.InvalidID || Math.Sqrt(sqr) > CoverFactor * pointSpacing[i]) uncovered++;
            }
            UncoveredFraction = (double)uncovered / m;
            // closed, finite, valid, and clean as MeshRobustRepair.FindDefects (no bowtie, consistently oriented, not inside out), one
            // component (the custom check did not test the orientation, #1786). Left out: the self-intersection test (its cost is that of a
            // Boolean) and the degenerate-triangle test (marching cubes makes slivers below 1e-12 of the squared diagonal where the surface
            // passes near a grid node; they are not a defect of the surface, and refusing them failed clean clouds)
            string reason = "";
            if (!mesh.IsClosed()) reason = "not closed";
            else if (mesh.Vertices().Any(v => !v.IsFinite)) reason = "non-finite vertices";
            else if (!mesh.CheckValidity(false, FailMode.ReturnOnly)) reason = "invalid mesh";
            else if ((reason = MeshRobustRepair.DescribeDefects(MeshRobustRepair.FindDefects(mesh, false) & ~MeshRobustRepair.Defects.DegenerateTriangles)) != "") { }
            else {
                var left = new MeshConnectedComponents(mesh);
                left.FindConnectedT();
                if (left.Count != 1) reason = left.Count + " components";
            }
            if (reason != "") {
                Status = SurfaceStatus.NotClean; Error = reason; return false;
            }
            if (UncoveredFraction > MaxUncoveredFraction) {
                Status = SurfaceStatus.DataDropped;
                Error = (100 * UncoveredFraction).ToString("0.##", System.Globalization.CultureInfo.InvariantCulture) + " % of the points are farther than "
                    + CoverFactor + " local spacings from the result (" + ComponentsRemoved + " components removed)";
                return false;
            }
            Status = SurfaceStatus.Success;
            return true;
        }

        // Marching cubes asks for every node of the box, but the surface crosses only a small share of the cells, and the nodes far from
        // it are the most expensive ones (#3412). So: evaluate the cells around the points, follow the surface from those that it
        // crosses, and give every node not reached the sign of the last evaluated node before it on its x row (each row starts
        // outside). Marching cubes then runs as before on the node values: a cell with a sign change has only evaluated corners
        // (checked; else nothing is filled and every node is evaluated as before), so its triangles are the same bit for bit. A
        // closed surface that passes no cell next to a point is not traced; such a component is a bubble of the field.
        void EvaluateNearSurfaceOnly(long[] memo, Func<Vector3d, double> field, DMesh3 points, AxisAlignedBox3d bounds, double cs,
            long nodesX, long nodesY, long nodesZ)
        {
            // cells as marching cubes visits them: 0 .. (int)(extent / cs)
            int nx = (int)(Math.Max(bounds.Width, 0) / cs) + 1, ny = (int)(Math.Max(bounds.Height, 0) / cs) + 1, nz = (int)(Math.Max(bounds.Depth, 0) / cs) + 1;
            var visited = new bool[(long)nx * ny * nz];
            var frontier = new List<Vector3i>();
            Action<int, int, int> visit = (x, y, z) => {
                if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) return;
                long c = ((long)z * ny + y) * nx + x;
                if (visited[c]) return;
                visited[c] = true;
                frontier.Add(new Vector3i(x, y, z));
            };
            foreach (int vid in points.VertexIndices()) {
                Vector3d p = points.GetVertex(vid);
                int x = (int)((p.x - bounds.Min.x) / cs), y = (int)((p.y - bounds.Min.y) / cs), z = (int)((p.z - bounds.Min.z) / cs);
                for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx)
                            visit(x + dx, y + dy, z + dz);
            }

            // the first cell layer in x too: with outliers the surface can leave the grid, and then a row does not start outside
            for (int z = 0; z < nz; ++z)
                for (int y = 0; y < ny; ++y)
                    visit(0, y, z);

            while (frontier.Count > 0) {
                List<Vector3i> cells = frontier;
                frontier = new List<Vector3i>();
                var crossing = new bool[cells.Count];
                Action<int> evaluate = (i) => {
                    Vector3i c = cells[i];
                    int below = 0;
                    for (int k = 0; k < 8; ++k) {
                        var q = new Vector3d(bounds.Min.x + cs * (c.x + (k & 1)), bounds.Min.y + cs * (c.y + ((k >> 1) & 1)),
                            bounds.Min.z + cs * (c.z + (k >> 2)));
                        if (field(q) < 0) ++below;
                    }
                    crossing[i] = below > 0 && below < 8;
                };
                if (Parallel) gParallel.ForRange(cells.Count, evaluate);
                else for (int i = 0; i < cells.Count; ++i) evaluate(i);
                for (int i = 0; i < cells.Count; ++i) {
                    if (!crossing[i]) continue;
                    Vector3i c = cells[i];
                    visit(c.x - 1, c.y, c.z); visit(c.x + 1, c.y, c.z);
                    visit(c.x, c.y - 1, c.z); visit(c.x, c.y + 1, c.z);
                    visit(c.x, c.y, c.z - 1); visit(c.x, c.y, c.z + 1);
                }
            }

            // sign of every node: its own if evaluated, else that of the last evaluated node before it on the row
            var below0 = new System.Collections.BitArray((int)memo.LongLength);
            var filled = new System.Collections.BitArray((int)memo.LongLength);
            for (long row = 0; row < nodesY * nodesZ; ++row) {
                bool inside = false;
                for (long x = 0; x < nodesX; ++x) {
                    int key = (int)(row * nodesX + x);
                    if (memo[key] != UnknownNodeBits) inside = BitConverter.Int64BitsToDouble(memo[key]) < 0;
                    else filled[key] = true;
                    below0[key] = inside;
                }
            }
            // a cell with a filled corner must not have a sign change
            for (int z = 0; z < nz; ++z)
                for (int y = 0; y < ny; ++y)
                    for (int x = 0; x < nx; ++x) {
                        int below = 0;
                        bool anyFilled = false;
                        for (int k = 0; k < 8; ++k) {
                            int key = (int)(((z + (k >> 2)) * nodesY + y + ((k >> 1) & 1)) * nodesX + x + (k & 1));
                            if (below0[key]) ++below;
                            anyFilled |= filled[key];
                        }
                        if (anyFilled && below > 0 && below < 8) return;
                    }
            for (int key = 0; key < memo.Length; ++key)
                if (filled[key]) memo[key] = BitConverter.DoubleToInt64Bits(below0[key] ? -cs : cs);
        }

        // the first option out of range, or null
        string InvalidOption()
        {
            if (!(HoleFactor > 0) || double.IsInfinity(HoleFactor)) return "HoleFactor must be positive and finite";
            if (!(MinComponentAreaFraction >= 0 && MinComponentAreaFraction <= 1)) return "MinComponentAreaFraction must be in [0, 1]";
            if (!(CubeSize >= 0) || double.IsInfinity(CubeSize)) return "CubeSize must be finite and not negative";
            if (!(MaxGridNodes > 0)) return "MaxGridNodes must be positive";
            if (!(MaxUncoveredFraction >= 0)) return "MaxUncoveredFraction must not be negative";
            if (!(CoverFactor > 0)) return "CoverFactor must be positive";
            return null;
        }

        delegate double RawFieldF(Vector3d p, out bool inBand);

        // the bits of a node value that is not yet known: a NaN with a payload that no arithmetic makes (a computed NaN is the default quiet NaN)
        const long UnknownNodeBits = 0x7FF4C0FFEE15BAD0L;

        /// <summary>
        /// a grid with more nodes keeps the band-only memo (2^27 nodes, 1 GB of the dense array; on .NET Framework an array is limited to 2 GB).
        /// Internal so that a test can compare the dense cache with the band-only memo on the same input
        /// </summary>
        internal long DenseNodeLimit = 1L << 27;
        /// <summary> of the last Compute(): the grid values were remembered in the dense array (false: the band-only memo) </summary>
        internal bool DenseNodeCache;
        /// <summary>
        /// of the last Compute(): the lattice nodes of marching cubes (cells + 1 per axis), and the evaluations of the field at lattice nodes
        /// (the root finder's points between the nodes are not counted): at most about one per node (two threads can evaluate the same node)
        /// </summary>
        internal long LatticeNodes, LatticeEvaluations;

        /// <summary> Internal test hook: false disables the scanner-mode hollow-wrap bypass so a fallback rebuild can be compared bit for bit. </summary>
        internal bool AllowWrapBypass = true;

        const int WrapCheckSamples = 2000;
        const double HollowWrapThreshold = 0.10;
        const double BypassFarFactor = 3.7;
        const double BypassMaxFarAreaFraction = 0.05;

        // With ScannerPositions, PointCloudNormals skips alpha escalation, so the wrap can enter a gap and form a thin hollow skin
        // around the points rather than enclosing the solid. Sample points just inside the oriented surface: if more than
        // HollowWrapThreshold of those inside the winding number (w > 0.5) lie outside the wrap, the wrap does not enclose the solid.
        // If no sample lies inside the winding number (e.g. a very thin solid where the probe overshoots), keep the wrap.
        private static bool WrapEnclosesSolid(DMesh3 ps, double[] pointSpacing, PointAABBTree3 pointTree, DMeshAABBTree3 wrapTree, double hole, bool parallel)
        {
            int m = ps.VertexCount;
            if (m == 0) return true;
            int step = Math.Max(1, m / WrapCheckSamples);
            int sampleCount = (m - 1) / step + 1;
            byte[] state = new byte[sampleCount];
            Action<int> body = (k) => {
                int i = k * step;
                Vector3d n = new Vector3d(ps.GetVertexNormal(i));
                double len2 = n.LengthSquared;
                if (len2 < 1e-20) return;
                n /= Math.Sqrt(len2);
                Vector3d q = ps.GetVertex(i) - hole * (1.5 * pointSpacing[i]) * n;
                if (!q.IsFinite) return;
                if (pointTree.FastWindingNumber(q) > 0.5)
                    state[k] = wrapTree.IsInside(q) ? (byte)1 : (byte)2;
            };
            if (parallel)
                gParallel.ForRange(sampleCount, body);
            else
                for (int k = 0; k < sampleCount; ++k) body(k);
            int insideWinding = 0, outsideWrap = 0;
            for (int k = 0; k < sampleCount; ++k) {
                if (state[k] != 0) insideWinding++;
                if (state[k] == 2) outsideWrap++;
            }
            return insideWinding == 0 || outsideWrap <= HollowWrapThreshold * insideWinding;
        }

        static double Smooth(double t)
        {
            t = Math.Min(1, Math.Max(0, t));
            return t * t * (3 - 2 * t);
        }

        class FuncImplicit : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public FuncImplicit(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d pt) { return f(pt); }
        }
    }
}
