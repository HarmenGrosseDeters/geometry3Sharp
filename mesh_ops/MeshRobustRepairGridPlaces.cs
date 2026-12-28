// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// Where the grid step lost or filled a piece that is about as thick as one of its cells (a bar, a tip, a gap), it runs once more, with cells four times as fine around those places only. The second result stands if it is clean and
        /// loses at most half as much. false: one run of the grid, as before; what it lost is not looked for, and GridLostLength and GridFilledLength are not measured
        /// </summary>
        public bool RefineLostPlaces = true;
        /// <summary>
        /// (RefineLostPlaces with MarkLostSurface) the longest connected piece of the solid's surface that the grid step of the result lost, more than a quarter of a cell from the result: the diagonal of its bounds, as a share of the diagonal of
        /// the input. The cell is 1 / SolidifyResolution of the diagonal. A piece that is one cell long, or half a cell deep, sets Losses.OuterSurface. 0 for none, NaN if the result is not one of the grid step, or not measured
        /// </summary>
        public double GridLostLength { get; private set; } = double.NaN;
        /// <summary> as GridLostLength, for surface that the grid step filled, where the input has free space of at least a quarter of a cell. Sets Losses.NarrowSpace </summary>
        public double GridFilledLength { get; private set; } = double.NaN;
        /// <summary> (tests, benchmarks) the largest distance of such a place from the result, as a share of the diagonal of the input </summary>
        internal double GridLostDepth = double.NaN, GridFilledDepth = double.NaN;
        /// <summary> (tests, benchmarks) the places that the last grid step lost before and after its second run (-1: there was none), and why that one was not taken ("" if it was) </summary>
        internal int GridPlacesBefore, GridPlacesAfter = -1;
        internal string GridSecondReason = "";
        // what the grid step of the result in Mesh lost; one entry for each cluster. null: not looked for
        List<MeshRobustRepairGridPlaces> gridPlaces;

        // false if cancelled. from: what the grid step read; the result in Solidify is clean
        bool refine_lost_places(DMesh3 from, bool stopIfSelfIntersecting)
        {
            // (the coarse cell, also where the grid step refined its whole grid: UsedCellSize is a fine one then)
            double cell = MeshRepairMetrics.TriangleBounds(from).DiagonalLength / SolidifyResolution;
            var places = new MeshRobustRepairGridPlaces(from, cell);
            gridPlaces = new List<MeshRobustRepairGridPlaces>() { places };
            GridPlacesAfter = -1;
            GridSecondReason = "";
            bool looked = refine_lost_places(from, stopIfSelfIntersecting, places);
            // (the samples are all that the mark needs)
            gridPlaces[0].Release();
            return looked;
        }
        bool refine_lost_places(DMesh3 from, bool stopIfSelfIntersecting, MeshRobustRepairGridPlaces places)
        {
            if (places.Look(Solidify.Result, CancelF) == false)
                return false;
            GridPlacesBefore = places.Points.Count;
            // (where so much is lost, the other reading of the input runs next, and its result is refined)
            if (places.Points.Count == 0 || (readings != null && readings.Differ && places.Share > MeshRobustRepairLoss.MaxShare))
                return true;
            var second = new MeshWindingNumberSolidify(from) {
                GridResolution = SolidifyResolution, Adaptive = true, CancelF = CancelF, StopIfSelfIntersecting = stopIfSelfIntersecting, NestingCheck = false, RetryOnSelfIntersections = false, SkipFinalGapCheck = true,
                RefineAround = places.Points
            };
            bool made = second.Compute() && second.Result != null && second.Result.TriangleCount > 0;
            if (CancelF())
                return false;
            GridSecondReason = made == false ? "solidify failed" : second.StoppedOnSelfIntersections ? "self-intersections" : NotCleanReason(second.Result, CheckSelfIntersections);
            if (GridSecondReason != "")
                return true;
            var left = new MeshRobustRepairGridPlaces(places);
            if (left.Look(second.Result, CancelF) == false)
                return false;
            GridPlacesAfter = left.Points.Count;
            // (a piece that is too thin for the fine cells too comes back in crumbs)
            if (2 * left.Points.Count > places.Points.Count)
                GridSecondReason = "loses too much too";
            else if (places.AddsSurface(Solidify.Result, second.Result))
                GridSecondReason = "new surface";
            else {
                Solidify = second;
                gridPlaces[0] = left;
            }
            return CancelF() == false;
        }

        // the mark for what is still lost, asked of the result as it is now: later steps can have put a part back
        void mark_grid_places(DMesh3 given)
        {
            if (gridPlaces == null || UsedSolidify == false || Mesh.TriangleCount == 0)
                return;
            phase_timer.Restart();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            var tree = new DMeshAABBTree3(Mesh, true);
            GridLostLength = GridFilledLength = GridLostDepth = GridFilledDepth = 0;
            foreach (MeshRobustRepairGridPlaces places in gridPlaces)
                foreach (bool filled in new[] { false, true }) {
                    double depth, length;
                    if (places.Largest(Mesh, tree, filled, out depth, out length))
                        ResultLosses |= filled ? Losses.NarrowSpace : Losses.OuterSurface;
                    if (filled) {
                        GridFilledLength = Math.Max(GridFilledLength, length / diagonal);
                        GridFilledDepth = Math.Max(GridFilledDepth, depth / diagonal);
                    } else {
                        GridLostLength = Math.Max(GridLostLength, length / diagonal);
                        GridLostDepth = Math.Max(GridLostDepth, depth / diagonal);
                    }
                }
            end_phase("grid_places");
        }
    }

    // Where the grid step of MeshRobustRepair lost or filled something: a piece that is not much thicker than a cell passes between the nodes of the grid, and two pieces with less than about a cell between them come out as one.
    // MeshWindingNumberSolidify refines around walls and gaps that an edge of its grid meets, not around these. The surface of the file is sampled in steps of Spacing; a sample counts if it bounds the solid that the grid read (a
    // winding number above 1/2 on one side only: an open sheet and a wall between two bodies don't, the grid never keeps them) and lies more than Far from the result. All lengths are shares of the cell
    internal sealed class MeshRobustRepairGridPlaces
    {
        internal const double Far = 0.25, Spacing = 0.25, MarkDepth = 0.5, MarkLength = 1;
        // (a long thin triangle has one row of samples; this is only for one that is huge beside the cell)
        const int maxRow = 2000, batch = 4096;

        /// <summary> the samples that count, and which of them lie inside the result </summary>
        public readonly List<Vector3d> Points = new List<Vector3d>();
        readonly List<bool> filled = new List<bool>();
        /// <summary> the share of the file's surface that they stand for </summary>
        public double Share { get; private set; }

        DMesh3 file;
        DMeshAABBTree3 tree;
        readonly double cell;
        // of each triangle with a sample far from a result, what the file is beside each of its samples (0: not asked): the second result asks much the same ones, and a file of loose triangles answers slowly
        sbyte[][] beside;
        const sbyte noBound = 1, solidBehind = 2, solidBefore = 3;

        public MeshRobustRepairGridPlaces(DMesh3 file, double cell)
        {
            this.file = file;
            this.cell = cell;
            tree = new DMeshAABBTree3(file, true);
            tree.FastWindingNumber(Vector3d.Zero);      // (its caches, before the parallel queries)
            beside = new sbyte[file.MaxTriangleID][];
        }

        /// <summary> the same file and cell, for another result </summary>
        public MeshRobustRepairGridPlaces(MeshRobustRepairGridPlaces of)
        {
            file = of.file;
            cell = of.cell;
            tree = of.tree;
            beside = of.beside;
        }

        /// <summary> keep the samples only: no Look or AddsSurface after this </summary>
        public void Release()
        {
            file = null;
            tree = null;
            beside = null;
        }

        sealed class Found
        {
            public readonly List<Vector3d> Points = new List<Vector3d>();
            public readonly List<bool> Filled = new List<bool>();
            public double Area;
        }

        /// <summary> once for each instance. false if cancelled </summary>
        public bool Look(DMesh3 result, Func<bool> cancelF, bool parallel = true)
        {
            var ids = new List<int>(file.TriangleIndices());
            var found = new Found[ids.Count];
            var made = new DMeshAABBTree3(result, true);
            made.FastWindingNumber(Vector3d.Zero);
            Action<int> look = i => { found[i] = look_at(ids[i], made); };
            for (int first = 0; first < ids.Count; first += batch) {
                if (cancelF())
                    return false;
                int end = Math.Min(ids.Count, first + batch);
                if (parallel)
                    gParallel.ForEach(new Interval1i(first, end - 1), look);
                else
                    for (int i = first; i < end; ++i)
                        look(i);
            }
            double lost = 0, all = 0;
            for (int i = 0; i < ids.Count; ++i) {
                all += file.GetTriArea(ids[i]);
                if (found[i] == null)
                    continue;
                lost += found[i].Area;
                Points.AddRange(found[i].Points);
                filled.AddRange(found[i].Filled);
            }
            Share = all > 0 ? lost / all : 0;
            return cancelF() == false;
        }

        Found look_at(int t, DMeshAABBTree3 made)
        {
            Vector3d a = file.GetTriVertex(t, 0), b = file.GetTriVertex(t, 1), c = file.GetTriVertex(t, 2), normal = file.GetTriNormal(t);
            double ab = a.Distance(b), bc = b.Distance(c), ca = c.Distance(a), area = file.GetTriArea(t);
            if (!(area > 0) || !(normal.LengthSquared > 0.5))
                return null;
            // (a-b the longest edge: rows along it)
            if (bc >= ab && bc >= ca) {
                Vector3d first = a;
                a = b;
                b = c;
                c = first;
                ab = bc;
            } else if (ca >= ab) {
                Vector3d last = b;
                b = a;
                a = c;
                c = last;
                ab = ca;
            }
            double far = Far * cell, spacing = Spacing * cell, step = 0.01 * far;
            Found found = null;
            int rows = (int)Math.Min(maxRow, Math.Ceiling(2 * area / ab / spacing));
            int at = -1, count = 0;
            for (int r = 0; r < rows; ++r)
                count += (int)Math.Min(maxRow, Math.Ceiling((1 - (r + 0.5) / rows) * ab / spacing));
            for (int r = 0; r < rows; ++r) {
                double v = (r + 0.5) / rows;
                Vector3d p = a + v * (c - a), along = (1 - v) * (b - a);
                int n = (int)Math.Min(maxRow, Math.Ceiling((1 - v) * ab / spacing));
                for (int k = 0; k < n; ++k) {
                    ++at;
                    Vector3d x = p + (k + 0.5) / n * along;
                    if (made.FindNearestTriangle(x, far) != DMesh3.InvalidID)
                        continue;
                    sbyte[] known = beside[t] ?? (beside[t] = new sbyte[count]);
                    if (known[at] == 0) {
                        bool behind = solid(tree, x - step * normal);
                        known[at] = behind == solid(tree, x + step * normal) ? noBound : behind ? solidBehind : solidBefore;
                    }
                    if (known[at] == noBound)
                        continue;
                    bool inside = solid(made, x);
                    // (a crack or slit where no ball of that width fits is closed on purpose. The ball touches the sample, so a little less is asked)
                    if (inside && tree.FindNearestTriangle(x + (known[at] == solidBehind ? 0.5 * far : -0.5 * far) * normal, 0.45 * far) != DMesh3.InvalidID)
                        continue;
                    found = found ?? new Found();
                    found.Points.Add(x);
                    found.Filled.Add(inside);
                    // (the row is a strip of this area)
                    found.Area += (1 - v) * 2 * area / rows / n;
                }
            }
            return found;
        }

        static bool solid(DMeshAABBTree3 of, Vector3d p) { return of.FastWindingFor(p, 0.5) > 0.5; }

        /// <summary> has the second result a vertex more than a cell from both the file and the first result? The lid of a hole can lie far from the file, but both have it </summary>
        public bool AddsSurface(DMesh3 first, DMesh3 second)
        {
            DMeshAABBTree3 ofFirst = null;
            foreach (int v in second.VertexIndices()) {
                Vector3d p = second.GetVertex(v);
                if (tree.FindNearestTriangle(p, cell) != DMesh3.InvalidID)
                    continue;
                ofFirst = ofFirst ?? new DMeshAABBTree3(first, true);
                if (ofFirst.FindNearestTriangle(p, cell) == DMesh3.InvalidID)
                    return true;
            }
            return false;
        }

        /// <summary>
        /// of the lost or the filled samples that are still far from the result: the largest distance, and the diagonal of the largest group of neighbours (0 for a single sample). true if one of the two is large enough for a mark
        /// </summary>
        public bool Largest(DMesh3 result, DMeshAABBTree3 ofResult, bool ofFilled, out double depth, out double length)
        {
            depth = length = 0;
            var cells = new Dictionary<Vector3i, AxisAlignedBox3d>();
            var order = new List<Vector3i>();
            double wide = 2 * Spacing * cell;
            for (int i = 0; i < Points.Count; ++i) {
                if (filled[i] != ofFilled)
                    continue;
                Vector3d p = Points[i];
                double d = MeshQueries.NearestPointDistance(result, ofResult, p);
                if (!(d > Far * cell))
                    continue;
                depth = Math.Max(depth, d);
                var at = new Vector3i((int)Math.Floor(p.x / wide), (int)Math.Floor(p.y / wide), (int)Math.Floor(p.z / wide));
                AxisAlignedBox3d box;
                if (cells.TryGetValue(at, out box) == false) {
                    box = AxisAlignedBox3d.Empty;
                    order.Add(at);
                }
                box.Contain(p);
                cells[at] = box;
            }
            var next = new Stack<Vector3i>();
            var seen = new HashSet<Vector3i>();
            foreach (Vector3i start in order) {
                if (seen.Add(start) == false)
                    continue;
                AxisAlignedBox3d group = AxisAlignedBox3d.Empty;
                next.Push(start);
                while (next.Count > 0) {
                    Vector3i u = next.Pop();
                    group.Contain(cells[u]);
                    for (int i = 0; i < 27; ++i) {
                        var v = new Vector3i(u.x + i % 3 - 1, u.y + i / 3 % 3 - 1, u.z + i / 9 - 1);
                        if (cells.ContainsKey(v) && seen.Add(v))
                            next.Push(v);
                    }
                }
                length = Math.Max(length, group.DiagonalLength);
            }
            return depth >= MarkDepth * cell || length >= MarkLength * cell;
        }
    }
}
