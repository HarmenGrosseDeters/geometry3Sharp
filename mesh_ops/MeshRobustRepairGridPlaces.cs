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
        /// the input. The cell is 1 / SolidifyResolution of the diagonal. A piece that is one cell long or deep sets Losses.OuterSurface. 0 for none, NaN if the result is not one of the grid step, or not measured
        /// </summary>
        public double GridLostLength { get; private set; } = double.NaN;
        /// <summary> as GridLostLength, for surface that the grid step filled, where the input has free space of at least a quarter of a cell. Sets Losses.NarrowSpace </summary>
        public double GridFilledLength { get; private set; } = double.NaN;
        /// <summary>
        /// MarkLostSurface: as GridLostLength, of any result but a wrap, against the file as given: a step before the grid step can lose a piece too, eg a hole fill that runs through a corner. Where the file is open only surface
        /// that clearly bounds a solid counts (winding numbers above 3/4 and below 1/4 beside it). A piece that is 1 / SolidifyResolution of the diagonal long or deep sets Losses.OuterSurface, or Losses.OpenSurface if all such pieces
        /// lie on open sheets that only read like the wall of a solid because of a hole or turned triangles of a body near them. NaN if not measured
        /// </summary>
        public double LostSolidLength { get; private set; } = double.NaN;
        /// <summary> (tests, benchmarks) the largest distance of such a place from the result, as a share of the diagonal of the input </summary>
        internal double GridLostDepth = double.NaN, GridFilledDepth = double.NaN, LostSolidDepth = double.NaN;
        /// <summary> (tests, benchmarks) the places that the last grid step lost before and after its second run (-1: there was none), and why that one was not taken ("" if it was) </summary>
        internal int GridPlacesBefore, GridPlacesAfter = -1;
        internal string GridSecondReason = "";
        // what the grid step of the result in Mesh lost; one entry for each cluster. null: not looked for
        List<MeshRobustRepairGridPlaces> gridPlaces;
        // the result of the second run was taken; it is not to be made again, as the repair refused it
        bool secondGridTaken, noSecondGrid;
        // left out, as another reading of the input came next
        bool secondGridWaits;

        // would apply_two_readings repair another mesh after a loss in this reading?
        bool other_reading_differs()
        {
            return readings != null && (readings.Repeats || inputTouching)
                && (readings.Unlike || MeshRobustRepairLoss.RunsInward(readings.Given) || (readings.Repeats && MeshRobustRepairRepeats.Drop(new DMesh3(readings.Given)) > 0));
        }

        // the first reading stands after all: once more, with the second run of the grid. false for a cancel only
        bool apply_with_second_grid(DMesh3 given)
        {
            var before = (MeshRobustRepair)MemberwiseClone();
            Mesh = new DMesh3(given);
            reset_outputs_keeping_attempt();
            if (apply_one_reading_as_set() == false) {
                string reason = ResultReason;
                copy_fields(before);
                GridSecondReason = reason;
            }
            if (CancelF() == false)
                return true;
            Mesh = new DMesh3(given);
            return false;
        }

        // loss_before of the grid's result, as if it stood as it is
        double loss_of_grid(DMesh3 given)
        {
            return MeshRobustRepairLoss.Share(given, Solidify.Result, lost_area_tolerance(given, stage_term(ResultPaths.Solidify)), CancelF, true, null, near_layer(given));
        }

        // Is the result of the grid refused for something large that it lost? Finer cells around thin pieces don't bring that back, and take as long as the grid. (A later step can put a part back; then the first result stands)
        bool refused_anyway()
        {
            DMesh3 given = wholeGiven, mesh = Mesh;
            if (given == null)
                return false;
            Mesh = Solidify.Result;
            try {
                if (MaxLostSurfaceShare < 1 && gone_share(given, stage_term(ResultPaths.Solidify)) > MaxLostSurfaceShare)
                    return true;
                return FullReading && givenWelded != null && (inputTouching || RepeatedTrianglesDropped > 0) && MinVolumeIoU > 0 && CancelF() == false && lacks_inside_out(given);
            } finally {
                Mesh = mesh;
            }
        }

        // One reading of the input. Where the repair refuses the second result of the grid (eg a hollow space came back in crumbs, and its own wall cannot be put back then), it runs again with the first one:
        // nothing is refused for the refinement alone
        bool apply_one_reading()
        {
            DMesh3 given = RefineLostPlaces && noSecondGrid == false && completing == null ? copy_to_read() : null;
            secondGridTaken = secondGridWaits = false;
            bool ok = apply_one_reading_as_set();
            if (ok || given == null || secondGridTaken == false || CancelF())
                return ok;
            string reason = ResultReason;
            Mesh = new DMesh3(given);
            reset_outputs_keeping_attempt();
            secondGridTaken = false;
            noSecondGrid = true;
            try {
                ok = apply_one_reading_as_set();
            } finally {
                noSecondGrid = false;
            }
            GridSecondReason = reason;
            return ok;
        }

        // false if cancelled. from: what the grid step read; the result in Solidify is clean
        bool refine_lost_places(DMesh3 from, bool stopIfSelfIntersecting, MeshRobustRepairSolidifyGuard.Input parts)
        {
            // (the coarse cell, also where the grid step refined its whole grid: UsedCellSize is a fine one then)
            double cell = MeshRepairMetrics.TriangleBounds(from).DiagonalLength / SolidifyResolution;
            var places = new MeshRobustRepairGridPlaces(from, cell);
            gridPlaces = new List<MeshRobustRepairGridPlaces>() { places };
            GridPlacesAfter = -1;
            GridSecondReason = "";
            bool looked = refine_lost_places(from, stopIfSelfIntersecting, parts, places);
            // (the samples are all that the mark needs)
            gridPlaces[0].Release();
            return looked;
        }
        bool refine_lost_places(DMesh3 from, bool stopIfSelfIntersecting, MeshRobustRepairSolidifyGuard.Input parts, MeshRobustRepairGridPlaces places)
        {
            // (where much of the file is far from the result, the repair may refuse it anyway. Asked before the winding numbers of all that surface: for 47,000 loose pieces they took longer than the whole repair)
            bool refused = false, askedRefused = false;
            Func<double, bool> goOn = far => {
                if (far > MaxLostSurfaceShare && noSecondGrid == false) {
                    askedRefused = true;
                    refused = refused_anyway();
                }
                return refused == false;
            };
            if (places.Look(Solidify.Result, CancelF, true, goOn) == false)
                return false;
            if (refused) {
                GridSecondReason = "refused anyway";
                return CancelF() == false;
            }
            GridPlacesBefore = places.Sought.Count;
            // (a result that the guard refuses: the wrap or the clusters, each with cells of its own size, do better than a quarter of a cell that is far too large)
            if (parts != null && MeshRobustRepairSolidifyGuard.TooCoarse(parts, Solidify.Result, guard_cell(Solidify)))
                return true;
            if (noSecondGrid || places.Sought.Count == 0)
                return true;
            // (the first run refined its whole grid as far as the second would)
            if (Solidify.RefinedCells == 0 && Solidify.UsedCellSize <= 1.001 * places.Cell * Math.Pow(0.5, Solidify.MaxRefineLevels)) {
                GridSecondReason = "refined everywhere";
                return true;
            }
            // (KeepExactOnLoss chooses between an exact result and that of the grid by what the latter lost: decided on the first one)
            if (KeepExactOnLoss && asGivenCandidates.Count > 0)
                return true;
            // (where so much is lost, the other reading of the input runs next. A better result of this one must not keep it from that: apply_two_readings goes on)
            if (other_reading_differs() && loss_of_grid(readings.Given) > MeshRobustRepairLoss.MaxShare) {
                secondGridWaits = true;
                return CancelF() == false;
            }
            if (askedRefused == false && refused_anyway()) {
                GridSecondReason = "refused anyway";
                return CancelF() == false;
            }
            var second = new MeshWindingNumberSolidify(from) {
                GridResolution = SolidifyResolution, Adaptive = true, CancelF = CancelF, StopIfSelfIntersecting = stopIfSelfIntersecting, NestingCheck = false, RetryOnSelfIntersections = false, SkipFinalGapCheck = true,
                RefineAround = places.Sought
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
            GridPlacesAfter = left.Sought.Count;
            // (a piece that is too thin for the fine cells too comes back in crumbs)
            if (2 * left.Sought.Count > places.Sought.Count)
                GridSecondReason = "loses too much too";
            else if (places.AddsSurface(Solidify.Result, second.Result))
                GridSecondReason = "new surface";
            else if (parts != null && MeshRobustRepairSolidifyGuard.TooCoarse(parts, second.Result, guard_cell(second)))
                GridSecondReason = SolidifyTooCoarse;
            else {
                secondGridTaken = true;
                Solidify = second;
                gridPlaces[0] = left;
            }
            return CancelF() == false;
        }

        // the mark for what any step lost
        void mark_lost_solid(DMesh3 given)
        {
            phase_timer.Restart();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            var places = new MeshRobustRepairGridPlaces(given, diagonal / SolidifyResolution, 0.75);
            if (diagonal > 0 && places.Look(Mesh, CancelF)) {
                double depth, length;
                var tree = new DMeshAABBTree3(Mesh, true);
                if (places.Largest(Mesh, tree, false, out depth, out length)) {
                    double depthOfSolid, lengthOfSolid;
                    if (places.LeaveOutSheets(CancelF) == false)
                        ResultLosses |= Losses.OuterSurface;
                    else if (places.Largest(Mesh, tree, false, out depthOfSolid, out lengthOfSolid)) {
                        ResultLosses |= Losses.OuterSurface;
                        depth = depthOfSolid;
                        length = lengthOfSolid;
                    } else
                        ResultLosses |= Losses.OpenSurface;
                }
                LostSolidLength = length / diagonal;
                LostSolidDepth = depth / diagonal;
            }
            end_phase("lost_solid");
        }

        // the mark for what is still lost, asked of the result as it is now: later steps can have put a part back
        void mark_grid_places(DMesh3 given)
        {
            if (Mesh.TriangleCount == 0)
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
        internal const double Far = 0.25, Spacing = 0.25, MarkDepth = 1, MarkLength = 1;
        // (a long thin triangle has one row of samples; this is only for one that is huge beside the cell)
        const int maxRow = 2000, batch = 4096;

        /// <summary> the samples that count, and which of them lie inside the result </summary>
        public readonly List<Vector3d> Points = new List<Vector3d>();
        readonly List<bool> filled = new List<bool>(), ofGoneShell = new List<bool>();
        readonly List<int> ofTriangle = new List<int>();
        /// <summary>
        /// the Points in groups that are large enough for a mark, without those of a closed shell that is gone as a whole: a small body, or the wall of a small hollow space. Later steps put it back as the file has it,
        /// which is better than what cells make of it
        /// </summary>
        public readonly List<Vector3d> Sought = new List<Vector3d>();
        /// <summary> the share of the file's surface that they stand for </summary>
        public double Share { get; private set; }

        DMesh3 file;
        DMeshAABBTree3 tree;
        readonly double cell, sure;
        internal double Cell { get { return cell; } }
        // of each triangle with a sample far from a result, what the file is beside each of its samples (0: not asked): the second result asks much the same ones, and a file of loose triangles answers slowly
        sbyte[][] beside;
        // the triangles of such shells, found for the first result
        HashSet<int> goneShells;
        // (LeaveOutSheets) the Points left out
        bool[] onSheet;
        const sbyte noBound = 1, solidBehind = 2, solidBefore = 3;

        /// <summary> sure: surface bounds a solid if the winding number is above it on one side and not above 1 - sure on the other </summary>
        public MeshRobustRepairGridPlaces(DMesh3 file, double cell, double sure = 0.5)
        {
            this.file = file;
            this.sure = sure;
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
            sure = of.sure;
            tree = of.tree;
            beside = of.beside;
            goneShells = of.goneShells;
        }

        /// <summary> keep the samples only: no Look or AddsSurface after this </summary>
        public void Release()
        {
            file = null;
            tree = null;
            beside = null;
            goneShells = null;
        }

        sealed class Found
        {
            public readonly List<Vector3d> Points = new List<Vector3d>();
            public readonly List<bool> Filled = new List<bool>();
            public double Area;
        }

        /// <summary>
        /// once for each instance. false if cancelled. goOnF, if any, gets the share of the file's surface that is far from the result (also where it bounds no solid or lies deep in one) before the slow part;
        /// where it says no, there are no Points
        /// </summary>
        public bool Look(DMesh3 result, Func<bool> cancelF, bool parallel = true, Func<double, bool> goOnF = null)
        {
            var ids = new List<int>(file.TriangleIndices());
            var found = new Found[ids.Count];
            var gone = new bool[file.MaxTriangleID];
            var made = new DMeshAABBTree3(result, true);
            made.FastWindingNumber(Vector3d.Zero);
            var away = new List<Sample>[ids.Count];
            var asked = new List<int>();
            if (for_each(ids.Count, i => { away[i] = far_samples(ids[i], made, out gone[ids[i]]); }, cancelF, parallel) == false)
                return false;
            double all = 0, far = 0;
            for (int i = 0; i < ids.Count; ++i) {
                all += file.GetTriArea(ids[i]);
                if (away[i] == null)
                    continue;
                asked.Add(i);
                foreach (Sample s in away[i])
                    far += s.Area;
            }
            if (goOnF != null && goOnF(all > 0 ? far / all : 0) == false)
                return cancelF() == false;
            if (for_each(asked.Count, k => { found[asked[k]] = look_at(ids[asked[k]], away[asked[k]], made, ref gone[ids[asked[k]]]); }, cancelF, parallel) == false)
                return false;
            goneShells = goneShells ?? gone_shells(ids, found, gone);
            double lost = 0;
            for (int i = 0; i < ids.Count; ++i) {
                if (found[i] == null)
                    continue;
                lost += found[i].Area;
                Points.AddRange(found[i].Points);
                filled.AddRange(found[i].Filled);
                foreach (Vector3d _ in found[i].Points) {
                    ofGoneShell.Add(goneShells.Contains(ids[i]));
                    ofTriangle.Add(ids[i]);
                }
            }
            Share = all > 0 ? lost / all : 0;
            foreach (bool ofFilled in new[] { false, true })
                foreach (Group g in groups(result, made, ofFilled, false))
                    if (g.IsLarge(cell))
                        foreach (int i in g.Points)
                            Sought.Add(Points[i]);
            return cancelF() == false;
        }

        // false if cancelled
        static bool for_each(int count, Action<int> f, Func<bool> cancelF, bool parallel)
        {
            for (int first = 0; first < count; first += batch) {
                if (cancelF())
                    return false;
                int end = Math.Min(count, first + batch);
                if (parallel)
                    gParallel.ForEach(new Interval1i(first, end - 1), f);
                else
                    for (int i = first; i < end; ++i)
                        f(i);
            }
            return true;
        }

        HashSet<int> gone_shells(List<int> ids, Found[] found, bool[] gone)
        {
            var shells = new HashSet<int>();
            var seen = new HashSet<int>();
            var next = new Stack<int>();
            var shell = new List<int>();
            for (int i = 0; i < ids.Count; ++i) {
                if (found[i] == null || seen.Add(ids[i]) == false)
                    continue;
                shell.Clear();
                bool whole = true;
                next.Push(ids[i]);
                while (next.Count > 0) {
                    int t = next.Pop();
                    shell.Add(t);
                    whole &= gone[t];
                    Index3i around = file.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k) {
                        if (around[k] == DMesh3.InvalidID)
                            whole = false;
                        else if (seen.Add(around[k]))
                            next.Push(around[k]);
                    }
                }
                if (whole)
                    shells.UnionWith(shell);
            }
            return shells;
        }

        struct Sample
        {
            public int At;
            public Vector3d X;
            public double Area;
        }

        // the samples of a triangle that are far from the result, null if there are none. gone: all of them are
        List<Sample> far_samples(int t, DMeshAABBTree3 made, out bool gone)
        {
            gone = true;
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
            double far = Far * cell, spacing = Spacing * cell;
            int rows = (int)Math.Min(maxRow, Math.Ceiling(2 * area / ab / spacing));
            // every second row backwards, so that samples that follow each other are neighbours
            int at = 0, near = DMesh3.InvalidID;
            List<Sample> away = null;
            for (int r = 0; r < rows; ++r) {
                double v = (r + 0.5) / rows;
                Vector3d p = a + v * (c - a), along = (1 - v) * (b - a);
                int n = (int)Math.Min(maxRow, Math.Ceiling((1 - v) * ab / spacing));
                for (int k = 0; k < n; ++k, ++at) {
                    Vector3d x = p + ((r % 2 == 0 ? k : n - 1 - k) + 0.5) / n * along;
                    // (mostly the triangle near the sample before is near this one too)
                    if (near == DMesh3.InvalidID || !(MeshQueries.TriDistanceSqr(made.Mesh, near, x) < far * far))
                        near = made.FindNearestTriangle(x, far);
                    // (the row is a strip of this area)
                    if (near == DMesh3.InvalidID)
                        (away = away ?? new List<Sample>()).Add(new Sample() { At = at, X = x, Area = (1 - v) * 2 * area / rows / n });
                    else
                        gone = false;
                }
            }
            if (away != null && beside[t] == null)
                beside[t] = new sbyte[at];
            return away;
        }

        // what those samples say. gone: false if one of them bounds no solid
        Found look_at(int t, List<Sample> away, DMeshAABBTree3 made, ref bool gone)
        {
            Vector3d normal = file.GetTriNormal(t);
            double far = Far * cell;
            sbyte[] known = beside[t];
            Func<Sample, sbyte> ask = s => {
                if (known[s.At] == 0)
                    known[s.At] = beside_of(tree, s.X, normal);
                return known[s.At];
            };
            // Surface deep inside the solid is far from the result too, and winding numbers take most of the time: every fourth sample first, then those between where one of the two bounds the solid. (A piece between two of them
            // is shorter than a cell)
            for (int first = 0, last; first < away.Count; first = last) {
                last = first + 1;
                while (last < away.Count && last < first + 4 && away[last].At == away[last - 1].At + 1)
                    ++last;
                bool goesOn = last < away.Count && away[last].At == away[last - 1].At + 1;
                bool none = ask(away[first]) == noBound && ask(away[goesOn ? last : last - 1]) == noBound;
                for (int i = first + 1; i < last; ++i)
                    if (none == false)
                        ask(away[i]);
                    else if (known[away[i].At] == 0)
                        known[away[i].At] = noBound;
            }
            Found found = null;
            foreach (Sample s in away) {
                sbyte side = known[s.At];
                if (side == noBound) {
                    gone = false;
                    continue;
                }
                bool inside = solid(made, s.X);
                // (a crack or slit where no ball of that width fits is closed on purpose. The ball touches the sample, so a little less is asked; a body that lies closer than that little has the whole ball inside)
                if (inside) {
                    Vector3d middle = s.X + (side == solidBehind ? 0.5 * far : -0.5 * far) * normal;
                    if (tree.FindNearestTriangle(middle, 0.45 * far) != DMesh3.InvalidID || solid(tree, middle))
                        continue;
                }
                found = found ?? new Found();
                found.Points.Add(s.X);
                found.Filled.Add(inside);
                found.Area += s.Area;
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

        // neighbours among the samples
        sealed class Group
        {
            public readonly List<int> Points = new List<int>();
            public double Depth, Length;
            public bool IsLarge(double cell) { return Depth >= MarkDepth * cell || Length >= MarkLength * cell; }
        }

        // of the lost or the filled samples that are far from the result, with those of whole shells or not
        List<Group> groups(DMesh3 result, DMeshAABBTree3 ofResult, bool ofFilled, bool shells)
        {
            var cells = new Dictionary<Vector3i, List<int>>();
            var depth = new Dictionary<int, double>();
            var order = new List<Vector3i>();
            double wide = 2 * Spacing * cell;
            for (int i = 0; i < Points.Count; ++i) {
                if (filled[i] != ofFilled || (shells == false && ofGoneShell[i]) || (onSheet != null && onSheet[i]))
                    continue;
                Vector3d p = Points[i];
                double d = MeshQueries.NearestPointDistance(result, ofResult, p);
                if (!(d > Far * cell))
                    continue;
                depth[i] = d;
                var at = new Vector3i((int)Math.Floor(p.x / wide), (int)Math.Floor(p.y / wide), (int)Math.Floor(p.z / wide));
                List<int> here;
                if (cells.TryGetValue(at, out here) == false) {
                    cells[at] = here = new List<int>();
                    order.Add(at);
                }
                here.Add(i);
            }
            var all = new List<Group>();
            var next = new Stack<Vector3i>();
            var seen = new HashSet<Vector3i>();
            foreach (Vector3i start in order) {
                if (seen.Add(start) == false)
                    continue;
                var group = new Group();
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                next.Push(start);
                while (next.Count > 0) {
                    Vector3i u = next.Pop();
                    foreach (int i in cells[u]) {
                        group.Points.Add(i);
                        group.Depth = Math.Max(group.Depth, depth[i]);
                        box.Contain(Points[i]);
                    }
                    for (int i = 0; i < 27; ++i) {
                        var v = new Vector3i(u.x + i % 3 - 1, u.y + i / 3 % 3 - 1, u.z + i / 9 - 1);
                        if (cells.ContainsKey(v) && seen.Add(v))
                            next.Push(v);
                    }
                }
                group.Length = box.DiagonalLength;
                all.Add(group);
            }
            return all;
        }

        /// <summary>
        /// of the lost or the filled samples that are still far from the result: the largest distance, and the diagonal of the largest group of neighbours (0 for a single sample). true if one of the two is large enough
        /// for a mark
        /// </summary>
        public bool Largest(DMesh3 result, DMeshAABBTree3 ofResult, bool ofFilled, out double depth, out double length)
        {
            depth = length = 0;
            bool large = false;
            foreach (Group g in groups(result, ofResult, ofFilled, true)) {
                depth = Math.Max(depth, g.Depth);
                length = Math.Max(length, g.Length);
                large |= g.IsLarge(cell);
            }
            return large;
        }

        /// <summary>
        /// from now on Largest passes over the lost samples on open sheets. The winding number always differs by 1 between the two sides of a sheet; next to holes or turned triangles of a body beside it the two values can be those
        /// of a solid and of free space. So it is asked again of the sample's own part alone: triangles that meet at their edges (by position), and a part of whose border at least half lies next to others with those, eg the loose walls of a body.
        /// false if there are none, or cancelled
        /// </summary>
        public bool LeaveOutSheets(Func<bool> cancelF, bool parallel = true)
        {
            var ids = new List<int>(file.TriangleIndices());
            var part = new int[file.MaxTriangleID];
            for (int t = 0; t < part.Length; ++t)
                part[t] = t;
            int root(int t) { while (part[t] != t) t = part[t] = part[part[t]]; return t; }
            // (the first triangle at each edge, -1 - it once there is a second one)
            var at = new Dictionary<(Vector3d, Vector3d), int>();
            foreach (int t in ids)
                for (int k = 0; k < 3; ++k) {
                    (Vector3d, Vector3d) edge = edge_of(t, k);
                    int first;
                    if (at.TryGetValue(edge, out first) == false)
                        at[edge] = t;
                    else {
                        part[root(t)] = root(first < 0 ? -1 - first : first);
                        at[edge] = first < 0 ? first : -1 - first;
                    }
                }
            Func<int, bool> before = tree.TriangleFilterF;
            try {
                int own = -1, asked = 0;
                var edges = new int[part.Length];
                foreach (int t in ids)
                    edges[t] = root(t);
                var border = new double[part.Length];
                var beside = new double[part.Length];
                var next = new List<Index2i>();
                tree.TriangleFilterF = t => edges[t] != own;
                foreach (int t in ids)
                    for (int k = 0; k < 3; ++k) {
                        (Vector3d a, Vector3d b) = edge_of(t, k);
                        if (at[(a, b)] < 0)
                            continue;
                        if ((++asked & 255) == 0 && cancelF())
                            return false;
                        own = edges[t];
                        border[own] += a.Distance(b);
                        int near = tree.FindNearestTriangle(0.5 * (a + b), Far * cell);
                        if (near != DMesh3.InvalidID) {
                            beside[own] += a.Distance(b);
                            next.Add(new Index2i(own, near));
                        }
                    }
                foreach (Index2i n in next)
                    if (2 * beside[n.a] >= border[n.a])
                        part[root(n.a)] = root(n.b);
            } finally {
                tree.TriangleFilterF = before;
            }
            var partsAsked = new Dictionary<int, DMesh3>();
            for (int i = 0; i < Points.Count; ++i)
                if (filled[i] == false)
                    partsAsked[root(ofTriangle[i])] = null;
            foreach (int t in ids) {
                int p = root(t);
                DMesh3 m;
                if (partsAsked.TryGetValue(p, out m) == false)
                    continue;
                if (m == null)
                    partsAsked[p] = m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(file.GetTriVertex(t, 0)), m.AppendVertex(file.GetTriVertex(t, 1)), m.AppendVertex(file.GetTriVertex(t, 2)));
            }
            var trees = new Dictionary<int, DMeshAABBTree3>();
            foreach (var p in partsAsked)
                if (p.Value.TriangleCount < ids.Count) {
                    trees[p.Key] = new DMeshAABBTree3(p.Value, true);
                    trees[p.Key].FastWindingNumber(Vector3d.Zero);
                }
            var of = new DMeshAABBTree3[Points.Count];
            for (int i = 0; i < of.Length; ++i)
                if (filled[i] == false)
                    trees.TryGetValue(root(ofTriangle[i]), out of[i]);
            onSheet = new bool[Points.Count];
            if (for_each(of.Length, i => { onSheet[i] = of[i] != null && beside_of(of[i], Points[i], file.GetTriNormal(ofTriangle[i])) == noBound; }, cancelF, parallel) == false)
                return false;
            return Array.IndexOf(onSheet, true) >= 0;
        }

        // Does the surface at x bound a solid? The winding number is asked a little beside it
        sbyte beside_of(DMeshAABBTree3 surface, Vector3d x, Vector3d normal)
        {
            double step = 0.01 * Far * cell;
            double behind = surface.FastWindingFor(x - step * normal, sure, 1 - sure), before = surface.FastWindingFor(x + step * normal, sure, 1 - sure);
            return behind > sure && !(before > 1 - sure) ? solidBehind : before > sure && !(behind > 1 - sure) ? solidBefore : noBound;
        }

        // the ends of an edge, the smaller one first
        (Vector3d, Vector3d) edge_of(int t, int k)
        {
            Vector3d a = file.GetTriVertex(t, k) + Vector3d.Zero, b = file.GetTriVertex(t, (k + 1) % 3) + Vector3d.Zero;     // (+ 0: the hash of -0 is another one)
            return a.CompareTo(b) <= 0 ? (a, b) : (b, a);
        }
    }
}
