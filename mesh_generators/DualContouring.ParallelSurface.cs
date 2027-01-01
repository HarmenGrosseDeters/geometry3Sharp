// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // Parallel surface building for unrefined sparse dual contouring with stored node values (F == 1,
    // NodeValuesAreStored == true, closed candidate cells, no hidden-edge predicates):
    //   1. candidate_crossings_fast: builds a flat sorted key array and (y,z)-row lookup, caches the 8-bit
    //      corner-inside mask per cell, counts crossings per block and fills crossings[] in parallel.
    //   2. try_generate_parallel_surface: resolves each active cell's 12 local edges from the 7 neighbour cells
    //      in parallel, runs zero-allocation cell_patches + QEF solves into flat arrays, plans dual polygons
    //      and counts triangles/edge-vertices per block, fills finished position/triangle arrays in parallel,
    //      and builds DMesh3 in one go via DMesh3.FromEdgeStructure (parallel half-edge pairing).
    // Any mesh with ambiguous faces (needing face vertices), non-manifold / duplicate edges, isolated vertices,
    // or valence > 32,766 falls back cleanly to the existing serial path, keeping every result bit-identical.
    public partial class DualContouring
    {
        /// <summary> (tests) true if the last Generate() built its mesh through the parallel surface path </summary>
        internal bool LastGenerateUsedParallelSurface { get; private set; }

        /// <summary> (tests) number of meshes built through the parallel surface path on this thread </summary>
        [ThreadStatic] internal static int ParallelSurfaceRunsForTests;

        /// <summary> (tests) block size for parallel surface passes on this thread (0: default 4096; smaller values stress block borders) </summary>
        [ThreadStatic] internal static int ParallelSurfaceBlockSizeForTests;

        /// <summary> (tests) disable the parallel surface path on this thread to compare against the serial path </summary>
        [ThreadStatic] internal static bool DisableParallelSurfaceForTests;

        // Flat candidate-cell structure produced by candidate_crossings_fast:
        // sorted unique cell keys, (y,z)-row index for O(log rowLen) lookup, per-cell 8-bit corner-inside mask,
        // per-cell 3-bit owned-crossing mask, and per-cell starting crossing index.
        sealed class FastCellGrid
        {
            public long[] AllKeys;           // sorted unique candidate cell keys
            public byte[] AllInside;         // 8-bit corner inside mask per candidate cell
            public byte[] OwnMask;           // bit a: edge along axis a from cell min crosses
            public int[] CellCrossStart;     // starting crossing index owned by each candidate cell
            public long[] RowKeys;           // distinct (y, z) row keys (key >> 21), sorted ascending
            public int[] RowStart;           // first index in AllKeys of each row (length RowKeys.Length + 1)
            public Dictionary<long, int> RowOf;
            public int[] ActiveToAll;        // indices into AllKeys of active cells (those with a crossing), sorted
            public int[] AllToActive;        // active cell index for each candidate cell (-1 if inactive)

            public int FindAll(int x, int y, int z)
            {
                long key = ((x + (long)KeyBias) & 0x1FFFFF) | (((y + (long)KeyBias) & 0x1FFFFF) << 21) | (((z + (long)KeyBias) & 0x1FFFFF) << 42);
                int r;
                if (!RowOf.TryGetValue(key >> 21, out r))
                    return -1;
                int lo = RowStart[r], hi = RowStart[r + 1] - 1;
                while (lo <= hi) {
                    int mid = (lo + hi) >> 1;
                    long mk = AllKeys[mid];
                    if (mk == key) return mid;
                    if (mk < key) lo = mid + 1;
                    else hi = mid - 1;
                }
                return -1;
            }
        }

        FastCellGrid fastGrid;

        static int parallel_block_size(int defaultSize)
        {
            int b = ParallelSurfaceBlockSizeForTests;
            return (b > 0 && b < defaultSize) ? b : defaultSize;
        }

        void run_blocks(int n, int blockSize, Action<int, int, int> body)
        {
            int nb = (n + blockSize - 1) / blockSize;
            if (nb <= 0) return;
            if (ParallelCompute && nb > 1) {
                gParallel.ForIndex(nb, (b) => {
                    int lo = b * blockSize;
                    int hi = Math.Min(n, lo + blockSize);
                    body(b, lo, hi);
                });
            } else {
                for (int b = 0; b < nb; ++b) {
                    int lo = b * blockSize;
                    int hi = Math.Min(n, lo + blockSize);
                    body(b, lo, hi);
                }
            }
        }

        // Fast candidate_crossings: avoids serial HashSet<long> + List<long> + keys.Sort() when CandidateCells
        // is an IList<Vector3i>, builds a compact (y,z)-row index, caches 8-bit corner-inside masks, and fills
        // crossings[] in parallel by count-per-block + prefix sum.
        bool candidate_crossings_fast(List<GridEdge> crossingsOut)
        {
            fastGrid = null;
            var candList = CandidateCells as IList<Vector3i>;
            if (candList == null)
                return candidate_crossings(crossingsOut);

            CrossingsFromCandidates = false;
            int rawN = candList.Count;
            if (rawN == 0) {
                CrossingsFromCandidates = true;
                fastGrid = new FastCellGrid {
                    AllKeys = new long[0], AllInside = new byte[0], OwnMask = new byte[0],
                    CellCrossStart = new int[0], RowKeys = new long[0], RowStart = new int[] { 0 },
                    RowOf = new Dictionary<long, int>(EdgeKeyComparer.Instance),
                    ActiveToAll = new int[0], AllToActive = new int[0]
                };
                return true;
            }

            int B = parallel_block_size(4096);
            long[] rawKeys = new long[rawN];
            int outOfRange = 0;
            int notStrict = 0;
            run_blocks(rawN, B, (b, lo, hi) => {
                if (is_cancelled_fast() || Volatile.Read(ref outOfRange) != 0) return;
                long prev = (lo > 0) ? node_key(candList[lo - 1]) : long.MinValue;
                for (int i = lo; i < hi; ++i) {
                    if ((i & 255) == 0 && is_cancelled()) return;
                    if (Volatile.Read(ref outOfRange) != 0) return;
                    Vector3i c = candList[i];
                    if (c.x <= -KeyBias || c.y <= -KeyBias || c.z <= -KeyBias || c.x >= KeyBias - 1 || c.y >= KeyBias - 1 || c.z >= KeyBias - 1) {
                        Volatile.Write(ref outOfRange, 1);
                        return;
                    }
                    long k = node_key(c);
                    rawKeys[i] = k;
                    if (k <= prev)
                        Volatile.Write(ref notStrict, 1);
                    prev = k;
                }
            });
            if (is_cancelled() || outOfRange != 0)
                return false;

            long[] allKeys;
            if (notStrict == 0) {
                allKeys = rawKeys;
            } else {
                Array.Sort(rawKeys);
                int unique = 0;
                for (int i = 0; i < rawN; ++i)
                    if (unique == 0 || rawKeys[i] != rawKeys[unique - 1])
                        rawKeys[unique++] = rawKeys[i];
                if (unique == rawN) allKeys = rawKeys;
                else {
                    allKeys = new long[unique];
                    Array.Copy(rawKeys, allKeys, unique);
                }
            }
            if (is_cancelled())
                return false;

            int n = allKeys.Length;
            int nb = (n + B - 1) / B;
            int[] blockRowCounts = new int[nb];
            run_blocks(n, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                int rc = 0;
                long prev = (lo > 0) ? (allKeys[lo - 1] >> 21) : -1;
                for (int i = lo; i < hi; ++i) {
                    long rk = allKeys[i] >> 21;
                    if (rk != prev) { rc++; prev = rk; }
                }
                blockRowCounts[b] = rc;
            });
            if (is_cancelled()) return false;
            int[] blockRowOff = new int[nb + 1];
            for (int b = 0; b < nb; ++b) blockRowOff[b + 1] = blockRowOff[b] + blockRowCounts[b];
            int totalRows = blockRowOff[nb];
            long[] rowKeys = new long[totalRows];
            int[] rowStart = new int[totalRows + 1];
            rowStart[totalRows] = n;
            run_blocks(n, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                int dst = blockRowOff[b];
                long prev = (lo > 0) ? (allKeys[lo - 1] >> 21) : -1;
                for (int i = lo; i < hi; ++i) {
                    long rk = allKeys[i] >> 21;
                    if (rk != prev) {
                        rowKeys[dst] = rk;
                        rowStart[dst] = i;
                        dst++;
                        prev = rk;
                    }
                }
            });
            if (is_cancelled()) return false;
            var rowOf = new Dictionary<long, int>(totalRows, EdgeKeyComparer.Instance);
            for (int r = 0; r < totalRows; ++r) rowOf[rowKeys[r]] = r;

            var grid = new FastCellGrid {
                AllKeys = allKeys,
                RowKeys = rowKeys,
                RowStart = rowStart,
                RowOf = rowOf
            };

            byte[] allInside = new byte[n];
            byte[] own = new byte[n];
            int[] blockCrossCounts = new int[nb];
            int[] blockActiveCounts = new int[nb];
            int open = 0;

            run_blocks(n, B, (b, lo, hi) => {
                int cc = 0, ac = 0;
                for (int idx = lo; idx < hi; ++idx) {
                    if (is_cancelled_fast() || ((idx & 63) == 0 && is_cancelled())) return;
                    if (Volatile.Read(ref open) != 0) return;
                    long ck = allKeys[idx];
                    int mx = (int)(ck & 0x1FFFFF) - KeyBias;
                    int my = (int)((ck >> 21) & 0x1FFFFF) - KeyBias;
                    int mz = (int)((ck >> 42) & 0x1FFFFF) - KeyBias;
                    int inside = 0;
                    for (int lc = 0; lc < 8; ++lc) {
                        if (is_inside(node_value(new Vector3i(mx + (lc & 1), my + ((lc >> 1) & 1), mz + ((lc >> 2) & 1)))))
                            inside |= 1 << lc;
                    }
                    allInside[idx] = (byte)inside;
                    if (inside == 0 || inside == 255)
                        continue;
                    ac++;
                    byte om = 0;
                    for (int le = 0; le < 12; ++le) {
                        Index2i ce = cube_edge_corners[le];
                        if (((inside >> ce.a) & 1) == ((inside >> ce.b) & 1))
                            continue;
                        int axis = le >> 2;
                        int sx = mx + (ce.a & 1), sy = my + ((ce.a >> 1) & 1), sz = mz + ((ce.a >> 2) & 1);
                        if (ce.a == 0) {
                            om |= (byte)(1 << axis);
                            cc++;
                        }
                        int u = (axis + 1) % 3, v = (axis + 2) % 3;
                        for (int q = 0; q < 4; ++q) {
                            int px = sx, py = sy, pz = sz;
                            int du = edge_du[q], dv = edge_dv[q];
                            if (u == 0) px += du; else if (u == 1) py += du; else pz += du;
                            if (v == 0) px += dv; else if (v == 1) py += dv; else pz += dv;
                            if (px != mx || py != my || pz != mz) {
                                if (py == my && pz == mz) {
                                    int adj = idx + (px - mx);
                                    if (adj >= 0 && adj < n && allKeys[adj] == (((px + (long)KeyBias) & 0x1FFFFF) | (((py + (long)KeyBias) & 0x1FFFFF) << 21) | (((pz + (long)KeyBias) & 0x1FFFFF) << 42)))
                                        continue;
                                }
                                if (grid.FindAll(px, py, pz) < 0) {
                                    Interlocked.Exchange(ref open, 1);
                                    return;
                                }
                            }
                        }
                    }
                    own[idx] = om;
                }
                blockCrossCounts[b] = cc;
                blockActiveCounts[b] = ac;
            });
            if (is_cancelled() || open != 0)
                return false;

            int[] blockCrossOff = new int[nb + 1];
            int[] blockActiveOff = new int[nb + 1];
            for (int b = 0; b < nb; ++b) {
                blockCrossOff[b + 1] = blockCrossOff[b] + blockCrossCounts[b];
                blockActiveOff[b + 1] = blockActiveOff[b] + blockActiveCounts[b];
            }
            int totalCrossings = blockCrossOff[nb];
            int totalActive = blockActiveOff[nb];

            GridEdge[] crossingArr = new GridEdge[totalCrossings];
            int[] cellCrossStart = new int[n];
            int[] activeToAll = new int[totalActive];
            int[] allToActive = new int[n];

            run_blocks(n, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                int ci = blockCrossOff[b];
                int ai = blockActiveOff[b];
                for (int idx = lo; idx < hi; ++idx) {
                    if ((idx & 255) == 0 && is_cancelled()) return;
                    cellCrossStart[idx] = ci;
                    byte ins = allInside[idx];
                    if (ins != 0 && ins != 255) {
                        allToActive[idx] = ai;
                        activeToAll[ai++] = idx;
                    } else {
                        allToActive[idx] = -1;
                    }
                    byte om = own[idx];
                    if (om == 0) continue;
                    Vector3i min = node_of(allKeys[idx]);
                    if ((om & 1) != 0) crossingArr[ci++] = new GridEdge(min, 0, true);
                    if ((om & 2) != 0) crossingArr[ci++] = new GridEdge(min, 1, true);
                    if ((om & 4) != 0) crossingArr[ci++] = new GridEdge(min, 2, true);
                }
            });
            if (is_cancelled())
                return false;

            crossingsOut.Capacity = Math.Max(crossingsOut.Capacity, crossingsOut.Count + totalCrossings);
            crossingsOut.AddRange(crossingArr);
            grid.AllInside = allInside;
            grid.OwnMask = own;
            grid.CellCrossStart = cellCrossStart;
            grid.ActiveToAll = activeToAll;
            grid.AllToActive = allToActive;
            fastGrid = grid;
            CrossingsFromCandidates = true;
            return true;
        }

        // Zero-allocation scratch for cell_patches_fast + solve_qef_fast
        sealed class FastCellScratch
        {
            public readonly SymmetricEigenSolver Solver = new SymmetricEigenSolver(3, 64);
            public readonly int[] Parent = new int[8];
            public readonly int[] Keys = new int[12];
            public readonly int[] Groups = new int[12];
            public readonly int[] EdgeIds = new int[12];
            public readonly int[] PatchEdges = new int[12];
            public readonly double[] A = new double[9];
            public readonly double[] Evals = new double[3];
            public readonly double[] Ev = new double[3];
            public readonly double[] Ev0 = new double[3];
            public readonly int[] FixedState = new int[3];
            public readonly int[] Free = new int[3];
            public readonly double[] R = new double[3];
        }

        // Bit-identical to cell_patches, using cached 8-bit inside mask and zero allocations
        static int cell_patches_fast(byte insideMask, int[] edgeCrossing, FastCellScratch scratch)
        {
            int[] parent = scratch.Parent;
            int[] keys = scratch.Keys;
            int keyCount = 0;
            for (int lc = 0; lc < 8; ++lc) parent[lc] = lc;
            for (int le = 0; le < 12; ++le) {
                Index2i ce = cube_edge_corners[le];
                if (((insideMask >> ce.a) & 1) == ((insideMask >> ce.b) & 1))
                    union(parent, ce.a, ce.b);
            }
            for (int f = 0; f < 6; ++f) {
                Index4i fc = cube_faces[f];
                int ia = (insideMask >> fc.a) & 1, ib = (insideMask >> fc.b) & 1, ic = (insideMask >> fc.c) & 1, id = (insideMask >> fc.d) & 1;
                if (ia == ic && ib == id && ia != ib) {
                    if (ia != 0) union(parent, fc.b, fc.d);
                    else union(parent, fc.a, fc.c);
                }
            }
            int[] groups = scratch.Groups;
            for (int le = 0; le < 12; ++le) {
                groups[le] = -1;
                if (edgeCrossing[le] < 0)
                    continue;
                Index2i ce = cube_edge_corners[le];
                bool aIn = ((insideMask >> ce.a) & 1) != 0;
                int cin = aIn ? ce.a : ce.b, cout = aIn ? ce.b : ce.a;
                int key = find(parent, cin) * 8 + find(parent, cout);
                int g = -1;
                for (int k = 0; k < keyCount; ++k) {
                    if (keys[k] == key) { g = k; break; }
                }
                if (g < 0) {
                    g = keyCount;
                    keys[keyCount++] = key;
                }
                groups[le] = g;
            }
            return keyCount;
        }

        // Bit-identical to solve_qef, using per-worker scratch buffers (zero per-cell heap allocations)
        Vector3d solve_qef_fast(FastCellScratch scratch, Vector3d cellMin, double cellSize, int[] edges, int edgeCount, Vector3d[] points, Vector3d[] normals, out Vector3d massPoint, out Vector3d planeNormal)
        {
            double marginBase = cellSize;
            Vector3d mass = Vector3d.Zero;
            for (int i = 0; i < edgeCount; ++i)
                mass += points[edges[i]];
            mass /= edgeCount;

            double[] A = scratch.A;
            Array.Clear(A, 0, 9);
            Vector3d b = Vector3d.Zero;
            for (int i = 0; i < edgeCount; ++i) {
                int ci = edges[i];
                Vector3d n = normals[ci];
                double d = n.Dot(points[ci] - mass);
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        A[3 * r + c] += n[r] * n[c];
                b += d * n;
            }

            SymmetricEigenSolver solver = scratch.Solver;
            solver.Solve(A, SymmetricEigenSolver.SortType.Decreasing);
            double[] evals = scratch.Evals;
            solver.GetEigenvalues(evals);
            double[] ev = scratch.Ev;
            double[] ev0 = scratch.Ev0;
            solver.GetEigenvector(0, ev0);

            Vector3d x = Vector3d.Zero;
            double maxEval = Math.Max(evals[0], MathUtil.Epsilon);
            for (int c = 0; c < 3; ++c) {
                if (evals[c] < QEFEigenTolerance * maxEval)
                    continue;
                Vector3d e;
                if (c == 0) {
                    e = new Vector3d(ev0[0], ev0[1], ev0[2]);
                } else {
                    solver.GetEigenvector(c, ev);
                    e = new Vector3d(ev[0], ev[1], ev[2]);
                }
                x += (e.Dot(b) / evals[c]) * e;
            }
            {
                Vector3d e0 = new Vector3d(ev0[0], ev0[1], ev0[2]);
                Vector3d x1 = (evals[0] > MathUtil.Epsilon) ? (e0.Dot(b) / evals[0]) * e0 : Vector3d.Zero;
                Vector3d cmin = cellMin + QEFCellMargin * marginBase * Vector3d.One;
                Vector3d cmax = cellMin + (1 - QEFCellMargin) * cellSize * Vector3d.One;
                massPoint = mass + x1;
                planeNormal = (evals[0] > MathUtil.Epsilon) ? e0.Normalized : Vector3d.Zero;
                for (int c = 0; c < 3; ++c)
                    massPoint[c] = MathUtil.Clamp(massPoint[c], cmin[c], cmax[c]);
            }

            double margin = QEFCellMargin * marginBase;
            Vector3d lo = cellMin - mass + margin * Vector3d.One, hi = lo + (cellSize - 2 * margin) * Vector3d.One;
            double eps = 1e-9 * cellSize;
            if (inside(x, lo, hi, eps))
                return mass + x;

            double evalTol = QEFEigenTolerance * maxEval;
            Vector3d best = Vector3d.Zero;
            double bestErr = double.MaxValue;
            int[] fixedState = scratch.FixedState;
            for (int code = 1; code < 27; ++code) {
                int t = code;
                for (int c = 0; c < 3; ++c) { fixedState[c] = (t % 3) - 1; t /= 3; }
                Vector3d y;
                if (solve_restricted_fast(A, b, fixedState, lo, hi, evalTol, scratch.Free, scratch.R, out y) == false || inside(y, lo, hi, eps) == false)
                    continue;
                double err = qef_error(A, b, y);
                double tie = 1e-12 * (cellSize * cellSize * edgeCount + Math.Abs(err));
                if (err < bestErr - tie || (Math.Abs(err - bestErr) <= tie && y.LengthSquared < best.LengthSquared)) {
                    bestErr = err; best = y;
                }
            }
            if (bestErr == double.MaxValue) {
                for (int c = 0; c < 3; ++c)
                    best[c] = MathUtil.Clamp(x[c], lo[c], hi[c]);
            }
            return mass + best;
        }

        static bool solve_restricted_fast(double[] A, Vector3d b, int[] fixedState, Vector3d lo, Vector3d hi, double evalTol, int[] free, double[] r, out Vector3d y)
        {
            y = Vector3d.Zero;
            int nf = 0;
            for (int c = 0; c < 3; ++c) {
                if (fixedState[c] < 0) free[nf++] = c;
                else y[c] = (fixedState[c] == 0) ? lo[c] : hi[c];
            }
            if (nf == 0)
                return true;
            for (int i = 0; i < nf; ++i) {
                int fi = free[i];
                double v = b[fi];
                for (int c = 0; c < 3; ++c)
                    if (fixedState[c] >= 0) v -= A[3 * fi + c] * y[c];
                r[i] = v;
            }
            if (nf == 1) {
                double a = A[3 * free[0] + free[0]];
                y[free[0]] = (a > evalTol) ? r[0] / a : 0;
                return true;
            }
            if (nf == 2) {
                double a = A[3 * free[0] + free[0]], c2 = A[3 * free[1] + free[1]], bb = A[3 * free[0] + free[1]];
                double tr = 0.5 * (a + c2), det = Math.Sqrt(Math.Max(0, 0.25 * (a - c2) * (a - c2) + bb * bb));
                double l1 = tr + det, l2 = tr - det;
                Vector2d e1 = (Math.Abs(bb) > 1e-300) ? new Vector2d(l1 - c2, bb).Normalized : (a >= c2 ? Vector2d.AxisX : Vector2d.AxisY);
                Vector2d e2 = new Vector2d(-e1.y, e1.x);
                Vector2d rv = new Vector2d(r[0], r[1]), sol = Vector2d.Zero;
                if (l1 > evalTol) sol += (e1.Dot(rv) / l1) * e1;
                if (l2 > evalTol) sol += (e2.Dot(rv) / l2) * e2;
                y[free[0]] = sol.x; y[free[1]] = sol.y;
                return true;
            }
            return false;
        }

        int envelope_case_pos(GridEdge e, int[] poly, Cell[] cells, int[] vertexPatches, double[] cellPos, Vector3d[] v)
        {
            for (int q = 0; q < 4; ++q) {
                int pq = poly[q];
                if (vertexPatches[pq] != 1) return EnvelopeNone;
                for (int r = q + 1; r < 4; ++r)
                    if (pq == poly[r]) return EnvelopeNone;
                Vector3d lo = node_pos(cells[q].Min), hi = node_pos(cells[q].Min + cell_size(cells[q]) * Vector3i.One);
                double px = cellPos[3 * pq], py = cellPos[3 * pq + 1], pz = cellPos[3 * pq + 2];
                if (!(px > lo.x && px < hi.x && py > lo.y && py < hi.y && pz > lo.z && pz < hi.z)) return EnvelopeNone;
                v[q] = new Vector3d(px, py, pz);
            }
            int concaveAt;
            bool onPlane;
            int concave = ConcaveEnvelopeVertices(v, node_pos(e.Start), node_pos(e.End(F)), out concaveAt, out onPlane);
            if (onPlane || concave >= 2) return EnvelopeEdgeVertex;
            return concave == 0 ? EnvelopeAny : concaveAt;
        }

        QuadSplit quad_split_pos(int v0, int v1, int v2, int v3, double[] cellPos)
        {
            Vector3d p0 = new Vector3d(cellPos[3 * v0], cellPos[3 * v0 + 1], cellPos[3 * v0 + 2]);
            Vector3d p1 = new Vector3d(cellPos[3 * v1], cellPos[3 * v1 + 1], cellPos[3 * v1 + 2]);
            Vector3d p2 = new Vector3d(cellPos[3 * v2], cellPos[3 * v2 + 1], cellPos[3 * v2 + 2]);
            Vector3d p3 = new Vector3d(cellPos[3 * v3], cellPos[3 * v3 + 1], cellPos[3 * v3 + 2]);
            bool degA = degenerate(p0, p1, p2) || degenerate(p0, p2, p3) || below_floor(p0, p1, p2) || below_floor(p0, p2, p3),
                degB = degenerate(p1, p2, p3) || degenerate(p1, p3, p0) || below_floor(p1, p2, p3) || below_floor(p1, p3, p0);
            double splitA = ExactHermite ? triangle_normal(p0, p1, p2).Dot(triangle_normal(p0, p2, p3)) : triangle_normal_before(p0, p1, p2).Dot(triangle_normal_before(p0, p2, p3));
            double splitB = ExactHermite ? triangle_normal(p1, p2, p3).Dot(triangle_normal(p1, p3, p0)) : triangle_normal_before(p1, p2, p3).Dot(triangle_normal_before(p1, p3, p0));
            bool byAgreement = splitA >= splitB;
            bool preferA = (degA != degB) ? degB : byAgreement;
            return new QuadSplit() { Made = true, PreferA = preferA, ByAgreement = byAgreement };
        }

        struct FastPolyPlan
        {
            public Index4i Poly;      // vertex ids in output orientation (already swapped if !StartInside)
            public sbyte Kind;        // 0=invalid, 1=dual quad (2 tris), 2=dual edge-vertex (4 tris, 1 aux vert)
            public byte Flags;        // bit0: covered
            public Vector3d AuxPos;   // for Kind==2: edge vertex position
        }

        // Build DMesh3 from finished (positions, tris) arrays in parallel via DMesh3.FromEdgeStructure.
        // Returns null if cancelled, if any triangle is degenerate/duplicate, any edge is non-manifold or
        // misoriented, any vertex is isolated, or any vertex exceeds DMesh3's short valence limit.
        internal DMesh3 build_dmesh_bulk(double[] positions, int nv, int[] tris, int nt)
        {
            if (positions == null || tris == null || positions.Length != 3 * nv || tris.Length != 3 * nt)
                return null;
            int slots = 3 * nt;
            if (slots == 0 || nv == 0) {
                DMesh3 empty = DMesh3.WithoutNormals();
                for (int v = 0; v < nv; ++v)
                    empty.AppendVertex(new Vector3d(positions[3 * v], positions[3 * v + 1], positions[3 * v + 2]));
                return empty;
            }
            if (4L * slots > int.MaxValue) return null;

            int triBlock = parallel_block_size(8192);
            int vtxBlock = parallel_block_size(8192);
            int slotBlock = parallel_block_size(16384);

            // 1. Count half-edges bucketed by min(a, b) in parallel
            int[] vCount = new int[nv];
            int bad = 0;
            run_blocks(nt, triBlock, (b, lo, hi) => {
                for (int t = lo; t < hi; ++t) {
                    if ((t & 1023) == 0 && is_cancelled()) return;
                    if (Volatile.Read(ref bad) != 0) return;
                    int s = 3 * t;
                    int a = tris[s], c1 = tris[s + 1], c2 = tris[s + 2];
                    if (a < 0 || a >= nv || c1 < 0 || c1 >= nv || c2 < 0 || c2 >= nv || a == c1 || c1 == c2 || a == c2) {
                        Volatile.Write(ref bad, 1);
                        return;
                    }
                    Interlocked.Increment(ref vCount[a < c1 ? a : c1]);
                    Interlocked.Increment(ref vCount[c1 < c2 ? c1 : c2]);
                    Interlocked.Increment(ref vCount[c2 < a ? c2 : a]);
                }
            });
            if (is_cancelled() || bad != 0) return null;

            int[] vStart = new int[nv + 1];
            int[] vCursor = new int[nv];
            for (int v = 0; v < nv; ++v) {
                vStart[v + 1] = vStart[v] + vCount[v];
                vCursor[v] = vStart[v];
            }

            // 2. Scatter half-edges (otherV, halfSlot) into per-vertex buckets in parallel
            int[] otherV = new int[slots];
            int[] halfSlot = new int[slots];
            run_blocks(nt, triBlock, (b, lo, hi) => {
                for (int t = lo; t < hi; ++t) {
                    if ((t & 1023) == 0 && is_cancelled()) return;
                    int s = 3 * t;
                    int v0 = tris[s], v1 = tris[s + 1], v2 = tris[s + 2];
                    int u0 = v0 < v1 ? v0 : v1, w0 = v0 < v1 ? v1 : v0;
                    int p0 = Interlocked.Increment(ref vCursor[u0]) - 1;
                    otherV[p0] = w0; halfSlot[p0] = s;

                    int u1 = v1 < v2 ? v1 : v2, w1 = v1 < v2 ? v2 : v1;
                    int p1 = Interlocked.Increment(ref vCursor[u1]) - 1;
                    otherV[p1] = w1; halfSlot[p1] = s + 1;

                    int u2 = v2 < v0 ? v2 : v0, w2 = v2 < v0 ? v0 : v2;
                    int p2 = Interlocked.Increment(ref vCursor[u2]) - 1;
                    otherV[p2] = w2; halfSlot[p2] = s + 2;
                }
            });
            if (is_cancelled()) return null;

            // 3. Pair half-edges per vertex in parallel (sort each tiny bucket by (otherV, halfSlot) for determinism)
            int[] partner = new int[slots];
            run_blocks(nv, vtxBlock, (b, lo, hi) => {
                long[] sortBuf = null;
                for (int u = lo; u < hi; ++u) {
                    if ((u & 1023) == 0 && is_cancelled()) return;
                    if (Volatile.Read(ref bad) != 0) return;
                    int start = vStart[u], end = vStart[u + 1];
                    int len = end - start;
                    if (len == 0) continue;
                    if (len <= 16) {
                        for (int i = start + 1; i < end; ++i) {
                            int ov = otherV[i], hs = halfSlot[i];
                            int j = i - 1;
                            while (j >= start && (otherV[j] > ov || (otherV[j] == ov && halfSlot[j] > hs))) {
                                otherV[j + 1] = otherV[j];
                                halfSlot[j + 1] = halfSlot[j];
                                --j;
                            }
                            otherV[j + 1] = ov;
                            halfSlot[j + 1] = hs;
                        }
                    } else {
                        if (sortBuf == null || sortBuf.Length < len) sortBuf = new long[len];
                        for (int i = 0; i < len; ++i) {
                            int p = start + i;
                            sortBuf[i] = ((long)(uint)otherV[p] << 32) | (uint)halfSlot[p];
                        }
                        Array.Sort(sortBuf, 0, len);
                        for (int i = 0; i < len; ++i) {
                            int p = start + i;
                            long k = sortBuf[i];
                            otherV[p] = (int)(k >> 32);
                            halfSlot[p] = (int)(uint)k;
                        }
                    }
                    int g0 = start;
                    while (g0 < end) {
                        int w = otherV[g0];
                        int g1 = g0 + 1;
                        while (g1 < end && otherV[g1] == w) g1++;
                        if (g1 - g0 > 2) {
                            Volatile.Write(ref bad, 1);
                            return;
                        }
                        if (g1 - g0 == 1) {
                            partner[halfSlot[g0]] = -1;
                        } else {
                            int s1 = halfSlot[g0], s2 = halfSlot[g0 + 1];
                            if ((tris[s1] == u) == (tris[s2] == u)) {
                                Volatile.Write(ref bad, 1);
                                return;
                            }
                            // Reject duplicate / antipodal triangles sharing the same 3 vertices
                            int t1 = s1 / 3, t2 = s2 / 3;
                            int k1 = s1 - 3 * t1, k2 = s2 - 3 * t2;
                            int opp1 = 3 * t1 + (k1 == 0 ? 2 : k1 - 1);
                            int opp2 = 3 * t2 + (k2 == 0 ? 2 : k2 - 1);
                            if (t1 == t2 || tris[opp1] == tris[opp2]) {
                                Volatile.Write(ref bad, 1);
                                return;
                            }
                            partner[s1] = s2;
                            partner[s2] = -2;
                        }
                        g0 = g1;
                    }
                }
            });
            if (is_cancelled() || bad != 0) return null;
            otherV = null; halfSlot = null;

            // 4. Count first-corner slots per block -> prefix sum -> exact edge IDs in AppendTriangle order
            int nsb = (slots + slotBlock - 1) / slotBlock;
            int[] blockEdgeCounts = new int[nsb];
            run_blocks(slots, slotBlock, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                int c = 0;
                for (int s = lo; s < hi; ++s)
                    if (partner[s] != -2) c++;
                blockEdgeCounts[b] = c;
            });
            if (is_cancelled()) return null;
            int[] blockEdgeOff = new int[nsb + 1];
            for (int b = 0; b < nsb; ++b) blockEdgeOff[b + 1] = blockEdgeOff[b] + blockEdgeCounts[b];
            int ne = blockEdgeOff[nsb];
            if (4L * ne > int.MaxValue || 2L * ne > int.MaxValue) return null;

            // 5. Fill edges[] and triEdges[] in parallel, and count vertex edge degrees
            int[] edges = new int[4 * ne];
            int[] triEdges = new int[slots];
            Array.Clear(vCount, 0, nv);
            run_blocks(slots, slotBlock, (b, lo, hi) => {
                int e = blockEdgeOff[b];
                for (int s = lo; s < hi; ++s) {
                    if ((s & 4095) == 0 && is_cancelled()) return;
                    int p = partner[s];
                    if (p == -2) continue;
                    int t1 = s / 3;
                    int nextS = (s - 3 * t1 == 2) ? s - 2 : s + 1;
                    int a = tris[s], c = tris[nextS];
                    int u = a < c ? a : c;
                    int w = a < c ? c : a;
                    int e4 = 4 * e;
                    edges[e4] = u;
                    edges[e4 + 1] = w;
                    edges[e4 + 2] = t1;
                    triEdges[s] = e;
                    if (p < 0) {
                        edges[e4 + 3] = DMesh3.InvalidID;
                    } else {
                        edges[e4 + 3] = p / 3;
                        triEdges[p] = e;
                    }
                    Interlocked.Increment(ref vCount[u]);
                    Interlocked.Increment(ref vCount[w]);
                    e++;
                }
            });
            if (is_cancelled()) return null;
            partner = null;

            // 6. Build vertexEdgeBegin[] and vertexEdges[] in increasing edge-id order; reject isolated vertices
            int[] begin = new int[nv + 1];
            for (int v = 0; v < nv; ++v) {
                if (vCount[v] == 0) return null;
                begin[v + 1] = begin[v] + vCount[v];
                vCursor[v] = begin[v];
            }
            int[] vertexEdges = new int[2 * ne];
            run_blocks(ne, slotBlock, (b, lo, hi) => {
                for (int e = lo; e < hi; ++e) {
                    if ((e & 4095) == 0 && is_cancelled()) return;
                    int u = edges[4 * e], w = edges[4 * e + 1];
                    vertexEdges[Interlocked.Increment(ref vCursor[u]) - 1] = e;
                    vertexEdges[Interlocked.Increment(ref vCursor[w]) - 1] = e;
                }
            });
            if (is_cancelled()) return null;

            // Sort each vertex's edge IDs ascending so vertex_edges matches serial AppendTriangle order bit for bit
            run_blocks(nv, vtxBlock, (b, lo, hi) => {
                for (int v = lo; v < hi; ++v) {
                    if ((v & 1023) == 0 && is_cancelled()) return;
                    int start = begin[v], end = begin[v + 1];
                    int len = end - start;
                    if (len <= 1) continue;
                    if (len <= 16) {
                        for (int i = start + 1; i < end; ++i) {
                            int val = vertexEdges[i];
                            int j = i - 1;
                            while (j >= start && vertexEdges[j] > val) {
                                vertexEdges[j + 1] = vertexEdges[j];
                                --j;
                            }
                            vertexEdges[j + 1] = val;
                        }
                    } else {
                        Array.Sort(vertexEdges, start, len);
                    }
                }
            });
            if (is_cancelled()) return null;

            if (!ParallelCompute) {
                bool prevSerial = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try {
                    return DMesh3.FromEdgeStructure(positions, tris, edges, triEdges, begin, vertexEdges, bWantNormals: false);
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }
            return DMesh3.FromEdgeStructure(positions, tris, edges, triEdges, begin, vertexEdges, bWantNormals: false);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void set_cov_bit(long[] bits, int t, int firstWord, int lastWord)
        {
            int k = t >> 6;
            long mask = 1L << (t & 63);
            if (k != firstWord && k != lastWord) {
                bits[k] |= mask;
            } else {
                long cur, next;
                do {
                    cur = Volatile.Read(ref bits[k]);
                    next = cur | mask;
                    if (next == cur) return;
                } while (Interlocked.CompareExchange(ref bits[k], next, cur) != cur);
            }
        }

        bool face_may_need_vertex_fast(GridEdge e, bool startInside, Cell A, Cell B, int vA, int vB, int[] patchCounts)
        {
            if (patchCounts[vA] != 1 || patchCounts[vB] != 1) return false;
            int w = -1;
            for (int k = 0; k < 3; ++k) {
                if (k == e.Axis) continue;
                if (A.Min[k] == B.Min[k]) { w = k; break; }
            }
            if (w < 0) return true;
            int d = (A.Min[w] < e.Start[w]) ? -1 : 1;
            Vector3i s0 = e.Start, s1 = e.End(1), t1 = s1, t0 = s0;
            t1[w] += d; t0[w] += d;
            bool i0 = startInside, i1 = !startInside;
            return is_inside(node_value(t1)) == i0 && is_inside(node_value(t0)) == i1;
        }

        // Parallel surface pipeline from crossings + fastGrid through bulk DMesh3 build.
        // Returns true if completed (caller jumps directly to resolve_self_intersections), false to fall back
        // (or on cancellation, which caller checks with is_cancelled() first).
        bool try_generate_parallel_surface(int NC, Vector3d[] hpoints, Vector3d[] hnormals, Vector3d[] edgePoints, bool[] hasEdgePoint, Stopwatch phaseTimer)
        {
            if (DisableParallelSurfaceForTests || fastGrid == null || F != 1 || Diagnostics != null || certificate != null || RecordVertexCrossings || (sparse && !NodeValuesAreStored))
                return false;

            FastCellGrid grid = fastGrid;
            int cellCount = grid.ActiveToAll.Length;
            int[] activeToAll = grid.ActiveToAll;
            int[] allToActive = grid.AllToActive;
            long[] allKeys = grid.AllKeys;
            byte[] allInside = grid.AllInside;
            byte[] ownMask = grid.OwnMask;
            int[] cellCrossStart = grid.CellCrossStart;

            int B = parallel_block_size(4096);
            Cell[] keptCells = new Cell[cellCount];
            run_blocks(cellCount, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                for (int idx = lo; idx < hi; ++idx) {
                    if ((idx & 255) == 0 && is_cancelled()) return;
                    keptCells[idx] = new Cell(node_of(allKeys[activeToAll[idx]]), true);
                }
            });
            if (is_cancelled()) return false;

            int[] quadCellIdx = new int[4 * NC];
            run_blocks(NC, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                for (int ci = lo; ci < hi; ++ci) {
                    if ((ci & 255) == 0 && is_cancelled()) return;
                    GridEdge e = crossings[ci];
                    int u = (e.Axis + 1) % 3, v = (e.Axis + 2) % 3;
                    int sx = e.Start.x, sy = e.Start.y, sz = e.Start.z;
                    for (int q = 0; q < 4; ++q) {
                        int px = sx, py = sy, pz = sz;
                        int du = edge_du[q], dv = edge_dv[q];
                        if (u == 0) px += du; else if (u == 1) py += du; else pz += du;
                        if (v == 0) px += dv; else if (v == 1) py += dv; else pz += dv;
                        int ai = grid.FindAll(px, py, pz);
                        quadCellIdx[4 * ci + q] = (ai >= 0) ? allToActive[ai] : -1;
                    }
                }
            });
            if (is_cancelled()) return false;

            // Parallel place_vertices: cell_patches_fast + solve_qef_fast into flat arrays
            PatchVertex[] patch0 = new PatchVertex[cellCount];
            PatchVertex[][] extraPatches = null;
            byte[] cellPatchCount = new byte[cellCount];
            sbyte[] cellEdgeGroupFlat = new sbyte[12 * cellCount];

            Action<int, FastCellScratch> place_one = (idx, sc) => {
                if (is_cancelled_fast() || ((idx & 63) == 0 && is_cancelled())) return;
                int allIdx = activeToAll[idx];
                long ck = allKeys[allIdx];
                int mx = (int)(ck & 0x1FFFFF) - KeyBias;
                int my = (int)((ck >> 21) & 0x1FFFFF) - KeyBias;
                int mz = (int)((ck >> 42) & 0x1FFFFF) - KeyBias;

                int[] eids = sc.EdgeIds;
                for (int le = 0; le < 12; ++le) eids[le] = -1;

                fill_owner_edges(allIdx, ownMask, cellCrossStart, eids, 0, 4, 8);
                int n100 = (allIdx + 1 < allKeys.Length && allKeys[allIdx + 1] == ck + 1) ? (allIdx + 1) : -1;
                if (n100 >= 0) fill_owner_edges(n100, ownMask, cellCrossStart, eids, -1, 6, 9);
                int n010 = grid.FindAll(mx, my + 1, mz);
                if (n010 >= 0) fill_owner_edges(n010, ownMask, cellCrossStart, eids, 1, -1, 10);
                int n001 = grid.FindAll(mx, my, mz + 1);
                if (n001 >= 0) fill_owner_edges(n001, ownMask, cellCrossStart, eids, 2, 5, -1);
                int n011 = grid.FindAll(mx, my + 1, mz + 1);
                if (n011 >= 0) fill_owner_edges(n011, ownMask, cellCrossStart, eids, 3, -1, -1);
                int n101 = (n001 >= 0 && n001 + 1 < allKeys.Length && allKeys[n001 + 1] == allKeys[n001] + 1) ? (n001 + 1) : grid.FindAll(mx + 1, my, mz + 1);
                if (n101 >= 0) fill_owner_edges(n101, ownMask, cellCrossStart, eids, -1, 7, -1);
                int n110 = (n010 >= 0 && n010 + 1 < allKeys.Length && allKeys[n010 + 1] == allKeys[n010] + 1) ? (n010 + 1) : grid.FindAll(mx + 1, my + 1, mz);
                if (n110 >= 0) fill_owner_edges(n110, ownMask, cellCrossStart, eids, -1, -1, 11);

                int nGroups = cell_patches_fast(allInside[allIdx], eids, sc);
                cellPatchCount[idx] = (byte)nGroups;
                int baseOff = 12 * idx;
                for (int le = 0; le < 12; ++le) cellEdgeGroupFlat[baseOff + le] = (sbyte)sc.Groups[le];

                Vector3d cmin = node_pos(new Vector3i(mx, my, mz));
                double csize = h;
                int[] pedges = sc.PatchEdges;
                PatchVertex[] extra = null;
                if (nGroups > 1) extra = new PatchVertex[nGroups - 1];

                for (int g = 0; g < nGroups; ++g) {
                    int ec = 0;
                    for (int le = 0; le < 12; ++le)
                        if (eids[le] >= 0 && sc.Groups[le] == g) pedges[ec++] = eids[le];
                    PatchVertex pv = default(PatchVertex);
                    if (SearchWithinF != null && ec == 0) {
                        pv.Pos = pv.Mass = pv.Centroid = pv.EdgeCentroid = cmin + 0.5 * csize * Vector3d.One;
                    } else {
                        pv.Pos = solve_qef_fast(sc, cmin, csize, pedges, ec, hpoints, hnormals, out pv.Mass, out pv.Plane);
                        for (int i = 0; i < ec; ++i) {
                            int ci = pedges[i];
                            pv.Centroid += hpoints[ci];
                            if (nGroups > 1) {
                                Vector3d ep;
                                if (hasEdgePoint == null || hasEdgePoint[ci]) {
                                    ep = edgePoints[ci];
                                } else {
                                    GridEdge ge = crossings[ci];
                                    Vector3i nb = ge.End(1);
                                    double fa = unpropagated_node_value(ge.Start), fb = unpropagated_node_value(nb);
                                    double t = values_differ(fa, fb) ? MathUtil.Clamp((IsoValue - fa) / (fb - fa), 0, 1) : 0.5;
                                    ep = Vector3d.Lerp(node_pos(ge.Start), node_pos(nb), t);
                                }
                                pv.EdgeCentroid += ep;
                            }
                        }
                        int denom = Math.Max(ec, 1);
                        pv.Centroid /= denom;
                        if (nGroups > 1) pv.EdgeCentroid /= denom;
                    }
                    if (g == 0) patch0[idx] = pv;
                    else extra[g - 1] = pv;
                }
                if (extra != null) {
                    if (Volatile.Read(ref extraPatches) == null)
                        Interlocked.CompareExchange(ref extraPatches, new PatchVertex[cellCount][], null);
                    extraPatches[idx] = extra;
                }
            };

            if (ParallelCompute)
                gParallel.ForRange(cellCount, () => new FastCellScratch(), place_one);
            else {
                var sc = new FastCellScratch();
                for (int idx = 0; idx < cellCount; ++idx) {
                    if (is_cancelled_fast() || ((idx & 63) == 0 && is_cancelled())) break;
                    place_one(idx, sc);
                }
            }
            if (is_cancelled()) return false;
            long verticesMs = phaseTimer.ElapsedMilliseconds;

            // Prefix sum firstVertex and fill flat vertex arrays + cellPositions in parallel
            int[] firstVertex = new int[cellCount];
            int vertexCount = 0;
            for (int idx = 0; idx < cellCount; ++idx) {
                firstVertex[idx] = vertexCount;
                vertexCount += cellPatchCount[idx];
            }

            double[] cellPositions = new double[3 * vertexCount];
            var masses = new Vector3d[vertexCount];
            var planes = new Vector3d[vertexCount];
            var ofCell = new Cell[vertexCount];
            var lasts = new Vector3d[vertexCount];
            var patchCounts = new int[vertexCount];

            run_blocks(cellCount, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                for (int idx = lo; idx < hi; ++idx) {
                    if ((idx & 255) == 0 && is_cancelled()) return;
                    int nGroups = cellPatchCount[idx];
                    int first = firstVertex[idx];
                    Cell vc = keptCells[idx];
                    Vector3d vcmin = node_pos(vc.Min);
                    double vcsize = h;
                    Vector3d vcenter = vcmin + 0.5 * vcsize * Vector3d.One;
                    Vector3d vlo = vcmin + QEFCellMargin * vcsize * Vector3d.One;
                    Vector3d vhi = vcmin + (1 - QEFCellMargin) * vcsize * Vector3d.One;
                    for (int g = 0; g < nGroups; ++g) {
                        PatchVertex pv = (g == 0) ? patch0[idx] : extraPatches[idx][g - 1];
                        int vid = first + g;
                        cellPositions[3 * vid] = pv.Pos.x;
                        cellPositions[3 * vid + 1] = pv.Pos.y;
                        cellPositions[3 * vid + 2] = pv.Pos.z;
                        masses[vid] = pv.Mass;
                        planes[vid] = pv.Plane;
                        ofCell[vid] = vc;
                        patchCounts[vid] = nGroups;
                        Vector3d last = (nGroups == 1) ? vcenter : Vector3d.Lerp(pv.EdgeCentroid, vcenter, 0.5);
                        for (int c = 0; c < 3; ++c)
                            last[c] = (vlo[c] <= vhi[c] && !double.IsNaN(last[c])) ? MathUtil.Clamp(last[c], vlo[c], vhi[c]) : vcenter[c];
                        lasts[vid] = last;
                    }
                }
            });
            patch0 = null; extraPatches = null; cellPatchCount = null;
            if (is_cancelled()) return false;

            // Release fastGrid references before polygon & bulk DMesh3 allocations (lowers peak RSS)
            grid = null; activeToAll = null; allToActive = null; allKeys = null; allInside = null; ownMask = null; cellCrossStart = null;
            fastGrid = null;

            // Pass 1: plan dual polygons and count triangles / auxiliary edge vertices per block
            int nb = (NC + B - 1) / B;
            FastPolyPlan[] plans = new FastPolyPlan[NC];
            int[] blockTris = new int[nb];
            int[] blockAux = new int[nb];
            int[] blockForced = new int[nb];
            int[] blockDegAvoid = new int[nb];
            int[] blockEdgeVerts = new int[nb];
            int anyNonDual = 0;

            run_blocks(NC, B, (b, lo, hi) => {
                Cell[] cells = new Cell[4];
                int[] poly = new int[4];
                Vector3d[] corners = new Vector3d[4];
                int bt = 0, ba = 0, bf = 0, bd = 0, bev = 0;
                for (int ci = lo; ci < hi; ++ci) {
                    if (is_cancelled_fast() || ((ci & 255) == 0 && is_cancelled())) return;
                    if (Volatile.Read(ref anyNonDual) != 0) return;
                    GridEdge e = crossings[ci];
                    bool valid = true;
                    for (int q = 0; q < 4; ++q) {
                        int aidx = quadCellIdx[4 * ci + q];
                        if (aidx < 0) { valid = false; break; }
                        cells[q] = keptCells[aidx];
                        int le = edge_local_index(e.Axis, q);
                        int grp = cellEdgeGroupFlat[12 * aidx + le];
                        if (grp < 0) { valid = false; break; }
                        poly[q] = firstVertex[aidx] + grp;
                    }
                    if (!valid) {
                        plans[ci].Kind = 0;
                        continue;
                    }
                    bool startInside = is_inside(node_value(e.Start));
                    for (int q = 0; q < 4; ++q) {
                        if (face_may_need_vertex_fast(e, startInside, cells[q], cells[(q + 1) & 3], poly[q], poly[(q + 1) & 3], patchCounts)) {
                            Volatile.Write(ref anyNonDual, 1);
                            return;
                        }
                    }
                    int env = envelope_case_pos(e, poly, cells, patchCounts, cellPositions, corners);
                    int p0 = poly[0], p1 = poly[1], p2 = poly[2], p3 = poly[3];
                    int forcedV = (env >= 0 && env < 4) ? poly[env] : -1;
                    if (!startInside) { int tmp = p1; p1 = p3; p3 = tmp; }

                    FastPolyPlan pl = default(FastPolyPlan);
                    if (env == EnvelopeNone || env == EnvelopeAny) {
                        QuadSplit sp = quad_split_pos(p0, p1, p2, p3, cellPositions);
                        if (sp.PreferA) pl.Poly = new Index4i(p0, p1, p2, p3);
                        else pl.Poly = new Index4i(p1, p2, p3, p0);
                        pl.Kind = 1;
                        if (env == EnvelopeAny) pl.Flags |= 1;
                        if (sp.PreferA != sp.ByAgreement) bd++;
                        bt += 2;
                    } else if (env != EnvelopeEdgeVertex) {
                        int j = (p0 == forcedV) ? 0 : (p1 == forcedV) ? 1 : (p2 == forcedV) ? 2 : 3;
                        if (j == 0) pl.Poly = new Index4i(p0, p1, p2, p3);
                        else if (j == 1) pl.Poly = new Index4i(p1, p2, p3, p0);
                        else if (j == 2) pl.Poly = new Index4i(p2, p3, p0, p1);
                        else pl.Poly = new Index4i(p3, p0, p1, p2);
                        pl.Kind = 1;
                        pl.Flags |= 1;
                        bf++;
                        bt += 2;
                    } else {
                        Vector3d ve;
                        if (edge_point(e, edge_surface_t(e, hpoints[ci], hnormals != null ? hnormals[ci] : Vector3d.Zero), out ve)) {
                            pl.Poly = new Index4i(p0, p1, p2, p3);
                            pl.Kind = 2;
                            pl.Flags |= 1;
                            pl.AuxPos = ve;
                            ba += 1;
                            bev += 1;
                            bt += 4;
                        } else {
                            QuadSplit sp = quad_split_pos(p0, p1, p2, p3, cellPositions);
                            if (sp.PreferA) pl.Poly = new Index4i(p0, p1, p2, p3);
                            else pl.Poly = new Index4i(p1, p2, p3, p0);
                            pl.Kind = 1;
                            if (sp.PreferA != sp.ByAgreement) bd++;
                            bt += 2;
                        }
                    }
                    plans[ci] = pl;
                }
                blockTris[b] = bt;
                blockAux[b] = ba;
                blockForced[b] = bf;
                blockDegAvoid[b] = bd;
                blockEdgeVerts[b] = bev;
            });

            if (is_cancelled() || anyNonDual != 0)
                return false;

            int[] blockTriOff = new int[nb + 1];
            int[] blockAuxOff = new int[nb + 1];
            int totalForced = 0, totalDegAvoid = 0, totalEdgeVerts = 0;
            for (int b = 0; b < nb; ++b) {
                blockTriOff[b + 1] = blockTriOff[b] + blockTris[b];
                blockAuxOff[b + 1] = blockAuxOff[b] + blockAux[b];
                totalForced += blockForced[b];
                totalDegAvoid += blockDegAvoid[b];
                totalEdgeVerts += blockEdgeVerts[b];
            }
            int totalTris = blockTriOff[nb];
            int totalAux = blockAuxOff[nb];
            int totalVerts = vertexCount + totalAux;

            // Pass 2: fill finished vertex, triangle, and covered-bit arrays in parallel
            double[] allPos;
            if (totalAux == 0) {
                allPos = cellPositions;
            } else {
                allPos = new double[3 * totalVerts];
                Array.Copy(cellPositions, allPos, 3 * vertexCount);
                cellPositions = null;
            }
            int[] tris = new int[3 * totalTris];
            long[] covBitsLong = new long[(totalTris + 63) >> 6];
            int[] blockCovCount = new int[nb];
            int[] auxVids = totalAux > 0 ? new int[totalAux] : null;

            Vector3d[] allMass = totalAux > 0 ? new Vector3d[totalVerts] : masses;
            Vector3d[] allPlane = totalAux > 0 ? new Vector3d[totalVerts] : planes;
            Cell[] allCell = totalAux > 0 ? new Cell[totalVerts] : ofCell;
            Vector3d[] allLast = totalAux > 0 ? new Vector3d[totalVerts] : lasts;
            int[] allPatch = totalAux > 0 ? new int[totalVerts] : patchCounts;
            if (totalAux > 0) {
                Array.Copy(masses, allMass, vertexCount);
                Array.Copy(planes, allPlane, vertexCount);
                Array.Copy(ofCell, allCell, vertexCount);
                Array.Copy(lasts, allLast, vertexCount);
                Array.Copy(patchCounts, allPatch, vertexCount);
            }

            run_blocks(NC, B, (b, lo, hi) => {
                if (is_cancelled_fast()) return;
                int ti = blockTriOff[b];
                int ai = blockAuxOff[b];
                int cov = 0;
                int firstWord = ti >> 6;
                int lastWord = (blockTriOff[b + 1] > ti) ? ((blockTriOff[b + 1] - 1) >> 6) : firstWord;
                for (int ci = lo; ci < hi; ++ci) {
                    if ((ci & 255) == 0 && is_cancelled()) return;
                    FastPolyPlan pl = plans[ci];
                    if (pl.Kind == 0) continue;
                    bool isCov = (pl.Flags & 1) != 0;
                    if (pl.Kind == 1) {
                        int t3 = 3 * ti;
                        tris[t3] = pl.Poly.a; tris[t3 + 1] = pl.Poly.b; tris[t3 + 2] = pl.Poly.c;
                        tris[t3 + 3] = pl.Poly.a; tris[t3 + 4] = pl.Poly.c; tris[t3 + 5] = pl.Poly.d;
                        if (isCov) {
                            set_cov_bit(covBitsLong, ti, firstWord, lastWord);
                            set_cov_bit(covBitsLong, ti + 1, firstWord, lastWord);
                            cov += 2;
                        }
                        ti += 2;
                    } else if (pl.Kind == 2) {
                        int vid = vertexCount + ai;
                        auxVids[ai] = vid;
                        allPos[3 * vid] = pl.AuxPos.x;
                        allPos[3 * vid + 1] = pl.AuxPos.y;
                        allPos[3 * vid + 2] = pl.AuxPos.z;
                        allMass[vid] = pl.AuxPos;
                        allPlane[vid] = Vector3d.Zero;
                        allCell[vid] = keptCells[quadCellIdx[4 * ci]];
                        allLast[vid] = pl.AuxPos;
                        allPatch[vid] = 0;
                        ai++;

                        int t3 = 3 * ti;
                        tris[t3] = pl.Poly.a; tris[t3 + 1] = pl.Poly.b; tris[t3 + 2] = vid;
                        tris[t3 + 3] = pl.Poly.b; tris[t3 + 4] = pl.Poly.c; tris[t3 + 5] = vid;
                        tris[t3 + 6] = pl.Poly.c; tris[t3 + 7] = pl.Poly.d; tris[t3 + 8] = vid;
                        tris[t3 + 9] = pl.Poly.d; tris[t3 + 10] = pl.Poly.a; tris[t3 + 11] = vid;
                        if (isCov) {
                            set_cov_bit(covBitsLong, ti, firstWord, lastWord);
                            set_cov_bit(covBitsLong, ti + 1, firstWord, lastWord);
                            set_cov_bit(covBitsLong, ti + 2, firstWord, lastWord);
                            set_cov_bit(covBitsLong, ti + 3, firstWord, lastWord);
                            cov += 4;
                        }
                        ti += 4;
                    }
                }
                blockCovCount[b] = cov;
            });
            plans = null; quadCellIdx = null; cellEdgeGroupFlat = null; firstVertex = null;
            if (is_cancelled()) return false;

            // Pass 3: build DMesh3 in one go from finished arrays
            DMesh3 built = build_dmesh_bulk(allPos, totalVerts, tris, totalTris);
            if (built == null || is_cancelled())
                return false;

            // Commit outputs atomically only after bulk build succeeded
            long buildMs = Math.Max(0, phaseTimer.ElapsedMilliseconds - verticesMs);
            add_phase("vertices", verticesMs);
            add_phase("intersections", buildMs);
            phaseTimer.Restart();
            lastCellList = keptCells;
            TransitionErrors = 0;
            Mesh = built;
            ulong[] covBits = new ulong[covBitsLong.Length];
            for (int i = 0; i < covBitsLong.Length; ++i) covBits[i] = (ulong)covBitsLong[i];
            int totalCov = 0;
            for (int b = 0; b < nb; ++b) totalCov += blockCovCount[b];
            coveredTriangles.AdoptBits(covBits, totalCov);
            CoveredTriangles = totalCov;
            ForcedDiagonals = totalForced;
            DegenerateSplitsAvoided = totalDegAvoid;
            EdgeVertices = totalEdgeVerts;
            if (auxVids != null) {
                for (int i = 0; i < auxVids.Length; ++i)
                    edgeVertexIds.Add(auxVids[i]);
            }
            faceVertices = new Dictionary<EdgeKey, int>();
            builtCrossingIndex = null;
            genPoints = hpoints; genNormals = hnormals;
            genMass = new List<Vector3d>(allMass);
            genPlane = new List<Vector3d>(allPlane);
            genCell = new List<Cell>(allCell);
            genLast = new List<Vector3d>(allLast);
            genPatches = new List<int>(allPatch);
            NonManifoldTriangles = 0;
            NonManifoldCells = new List<Vector3i>();
            LastGenerateUsedParallelSurface = true;
            ParallelSurfaceRunsForTests++;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void fill_owner_edges(int allIdx, byte[] ownMask, int[] cellCrossStart, int[] eids, int le0, int le1, int le2)
        {
            byte om = ownMask[allIdx];
            if (om == 0) return;
            int ci = cellCrossStart[allIdx];
            if ((om & 1) != 0) { if (le0 >= 0) eids[le0] = ci; ci++; }
            if ((om & 2) != 0) { if (le1 >= 0) eids[le1] = ci; ci++; }
            if ((om & 4) != 0) { if (le2 >= 0) eids[le2] = ci; }
        }
    }
}
