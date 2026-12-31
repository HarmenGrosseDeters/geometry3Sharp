using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        // The self-intersecting pairs of a repaired copy (exact) if the input as given has none, else 0 (the input is used as before: its
        // self-intersections are its own); -1 if cancelled. The input is asked only if the copy has some, and only for one.
        int repairSelfIntersections(DMesh3 input, DMesh3 repaired)
        {
            int copy = selfIntersectingPairs(repaired);
            if (copy <= 0)
                return copy;
            int own = selfIntersectingPairs(input, 0);
            return own < 0 ? -1 : own == 0 ? copy : 0;
        }

        // (stops above limit)
        int selfIntersectingPairs(DMesh3 mesh, int limit = int.MaxValue)
        {
            RepairCheckObserverForTests?.Invoke(mesh.TriangleCount);
            return MeshRepairMetrics.SelfIntersectionsByPosition(mesh, limit, Cancellation);
        }

        // the cheapest allowed repair that makes input i closed (on a copy), or null
        SolidBooleanInputRepair repair(int i, DMesh3 input, out DMesh3 repaired)
        {
            repaired = null;
            robustRefusal = null;
            hollowsMade = 0;
            sheetsTwice = 0;
            var clock = Stopwatch.StartNew();
            if (InputRepair == InputRepairModes.ThickenOpenSheet) {
#pragma warning disable G3EXP005
                MeshMiteredOffset.SplitClosedAndOpenComponents(input, out DMesh3 closedPart, out DMesh3 openPart, out sheetsTwice);
                DMesh3 sheetInput = openPart.TriangleCount > 0 ? openPart : input;
                double halfThick = OpenSheetHalfThickness;
                if (halfThick == 0) {
                    AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                    bool hasTri = false;
                    foreach (int tid in sheetInput.TriangleIndices()) {
                        Index3i t = sheetInput.GetTriangle(tid);
                        Vector3d va = sheetInput.GetVertex(t.a);
                        Vector3d vb = sheetInput.GetVertex(t.b);
                        Vector3d vc = sheetInput.GetVertex(t.c);
                        if (va == vb || vb == vc || vc == va)
                            continue;
                        b.Contain(va);
                        b.Contain(vb);
                        b.Contain(vc);
                        hasTri = true;
                    }
                    double diag = 0;
                    if (hasTri) {
                        double wx = b.Width, wy = b.Height, wz = b.Depth;
                        double m = Math.Max(wx, Math.Max(wy, wz));
                        if (m > 0 && MathUtil.IsFinite(m)) {
                            double rx = wx / m, ry = wy / m, rz = wz / m;
                            diag = m * Math.Sqrt(rx * rx + ry * ry + rz * rz);
                        }
                    }
                    halfThick = RelativeOpenSheetHalfThickness * diag;
                }
                var miter = new MeshMiteredOffset {
                    Mesh = sheetInput,
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = halfThick,
                    MiterLimit = OpenSheetMiterLimit,
                    SafeRounding = true,
                    SkipConflictRun = !conflictRun,
                    Cancellation = Cancellation
                };
                SheetOffsetSetupForTests?.Invoke(miter);
                if (!miter.Compute() || miter.Result == null || miter.Result.TriangleCount == 0 || !ExactMeshBoolean.IsWindingClosed(miter.Result)) {
                    robustRefusal = "MeshMiteredOffset " + miter.Status + (string.IsNullOrEmpty(miter.Error) ? "" : ": " + miter.Error);
                    return null;
                }
                // (a surface that is open to the outside encloses nothing: a hollow space means that it was as good as closed)
                hollowsMade = HollowSpacesOf(miter.Result);
                // (both copies of a sheet that is stored twice are thickened together, wider at the rim than one)
                Report.RepairVolumeNotConfirmed |= hollowsMade > 0 || sheetsTwice > 0;
                // (the nesting of the bodies among themselves, before the thickened sheets that may cross them: a mesh that crosses itself has none)
                if (Orientation == ExactMeshBoolean.OrientationModes.ByNesting && closedPart.TriangleCount > 0)
                    closedPart = ExactMeshBoolean.OrientedByNesting(closedPart, Cancellation);
                repaired = (openPart.TriangleCount > 0 && closedPart.TriangleCount > 0)
                    ? MeshMiteredOffset.CombinePreservingAll(closedPart, miter.Result)
                    : miter.Result;
#pragma warning restore G3EXP005
                return new SolidBooleanInputRepair { Index = i, Copy = repaired, Method = "MeshMiteredOffset", TrianglesBefore = input.TriangleCount, TrianglesAfter = repaired.TriangleCount, Milliseconds = clock.ElapsedMilliseconds };
            }
            // (cracks wider than the weld distance are closed only in part, and the repair then throws away what it left loose (#3414): a wider weld is tried where the copy is open or lost the solid)
            DMesh3 passed = null;       // the first copy that passes; one of a wider weld that intersects itself (cracks welded in part) only if no later one is better
            int unclear = 0;
            DMesh3 lossy = null;        // the closed copy that differs least from the input, where none passes
            int lossyUnclear = 0, lossyDoubtful = 0, doubtful = 0;
            double lossyShare = double.MaxValue;
            for (int k = 0; k < WeldDistances.Length && !lossyInputs.Contains(i) && !SkipAutoRepairForTests && !Cancellation.IsCancellationRequested; ++k) {
                if (k > 0 && !HasNearBoundary(input, WeldDistances[k - 1], 4 * WeldDistances[k]))
                    continue;
                // (check off: the pipeline checks each copy itself, #3423)
                var auto = new MeshAutoRepair(new DMesh3(input)) { KeepIntersectingFills = true, CheckSelfIntersections = false };
                if (k > 0)
                    auto.RelativeRepairTolerance = WeldDistances[k];
                auto.Apply();
                if (auto.Mesh.TriangleCount == 0 || !ExactMeshBoolean.IsWindingClosed(auto.Mesh))
                    continue;
                int filled = auto.UnclearHollowSpaces;
                ResultCheck check = ResultCheck.Run(new List<DMesh3> { input }, ExactMeshBoolean.Operations.Union, auto.Mesh, RepairOnRefusalMaxResultError, Cancellation, shareOnly: true);
                if (check == null)
                    return null;
                if (check.ClearlyExceeds(RepairOnRefusalMaxResultError)) {
                    if (check.ClearShare < lossyShare) {
                        lossy = auto.Mesh;
                        lossyShare = check.ClearShare;
                        lossyUnclear = filled;
                        lossyDoubtful = auto.DoubtfulHollowSpaces;
                    }
                    continue;
                }
                int pairs = k == 0 ? 0 : selfIntersectingPairs(auto.Mesh, 0);
                if (pairs < 0)
                    return null;
                if (passed == null || pairs == 0) {
                    passed = auto.Mesh;
                    unclear = filled;
                    doubtful = auto.DoubtfulHollowSpaces;
                }
                if (pairs == 0)
                    break;
            }
            if (Cancellation.IsCancellationRequested)
                return null;
            if (passed != null) {
                Report.RepairVolumeNotConfirmed |= unclear > 0;
                if (lossyCopy == null)
                    lastClosedInput = i;
                repaired = passed;
                return new SolidBooleanInputRepair { Index = i, Copy = repaired, Method = "MeshAutoRepair", UnclearHollowSpaces = unclear, DoubtfulHollowSpaces = doubtful, TrianglesBefore = input.TriangleCount, TrianglesAfter = repaired.TriangleCount, Milliseconds = clock.ElapsedMilliseconds };
            }
            if (lossy != null && !Cancellation.IsCancellationRequested) {
                // (what it lost may lie where the operation does not look: the result decides, see lossyCopyRefused)
                lastClosedInput = i;
                lossyInputs.Add(i);
                lossyCopy = "every closed copy of MeshAutoRepair is another solid than the input: " + (100 * lossyShare).ToString("G3", CultureInfo.InvariantCulture) + " % of it is missing or added";
                repaired = lossy;
                return new SolidBooleanInputRepair { Index = i, Copy = repaired, Method = "MeshAutoRepair", UnclearHollowSpaces = lossyUnclear, DoubtfulHollowSpaces = lossyDoubtful, TrianglesBefore = input.TriangleCount, TrianglesAfter = repaired.TriangleCount, Milliseconds = clock.ElapsedMilliseconds };
            }
            if (Cancellation.IsCancellationRequested || InputRepair != InputRepairModes.AutoRepairThenRobust || !(robustCopy(i, input, clock, out repaired) is SolidBooleanInputRepair r))
                return null;
            if (lossyCopy == null)
                lastClosedInput = i;
            newSurface = true;
            return r;
        }

        // of the last input that ThickenOpenSheet thickened: the hollow spaces in the thickened surface, and the parts with a sheet stored twice the same way round
        int hollowsMade, sheetsTwice;

        // the shells of a closed, consistently oriented mesh that enclose a negative volume (exact sign): the walls of its hollow spaces
        internal static int HollowSpacesOf(DMesh3 mesh)
        {
            var parts = new MeshConnectedComponents(mesh);
            parts.FindConnectedT();
            int hollows = 0;
            long work = 0;
            foreach (MeshConnectedComponents.Component c in parts.Components)
                if (exactVolumeSignOf(new DSubmesh3(mesh, c.Indices).SubMesh, ref work) < 0)
                    hollows++;
            return hollows;
        }

        // InputRepair closed an input: the result is compared with the inputs as given (lossyCopyRefused). The last closed one, or -1; before it one of which every closed copy
        // of MeshAutoRepair lost or added more than RepairOnRefusalMaxResultError of the solid (lossyCopy says how much, else it is null). newSurface: a copy of MeshRobustRepair is used
        int lastClosedInput;
        string lossyCopy;
        bool newSurface;
        // the inputs with such a lossy copy whose run failed, so that this run takes MeshRobustRepair (AutoRepairThenRobust)
        readonly HashSet<int> lossyInputs = new HashSet<int>();

        // One run. With AutoRepairThenRobust a lossy copy of MeshAutoRepair is tried first (it is exact where it lost nothing, and fast), and only if that run fails MeshRobustRepair
        bool compute(Stopwatch total, bool sheetRoute)
        {
            lossyInputs.Clear();
            bool ok = computeOnce(total, sheetRoute);
            if (ok || lossyCopy == null || InputRepair != InputRepairModes.AutoRepairThenRobust || Cancellation.IsCancellationRequested)
                return ok;
            step("InputRepair", lastClosedInput, "the run with the copy of MeshAutoRepair failed: " + Error, "the run is done again with MeshRobustRepair for that input");
            return computeOnce(total, sheetRoute);
        }

        // Compares the result of an operation with closed copies with the inputs as given, and marks it unless the two agree: a part too small to show in the comparison of the copy can be all that
        // the operation takes. Returns whether the result is refused: more than RepairOnRefusalMaxResultError of the solid that they should give is clearly wrong in it. (With a copy of
        // MeshRobustRepair only if a part of the inputs is missing too, or if a copy of MeshAutoRepair failed before: it makes a new surface, which may differ by more than that. Else it is
        // marked.) A sheet has no solid that a point can be in: nothing speaks for a copy there
        bool lossyCopyRefused(List<DMesh3> given, List<int> active, DMesh3 result)
        {
            if (active.Exists(i => isSheet(i))) {
                Report.RepairVolumeNotConfirmed = true;
                return lossyCopy != null;
            }
            bool lenient = newSurface && lossyInputs.Count == 0;
            ResultCheck check = ResultCheck.Run(active.ConvertAll(i => given[i]), Operation, result, RepairOnRefusalMaxResultError, Cancellation, false, !lenient, true);
            if (check == null || check.ClearlyExceeds(RepairOnRefusalMaxResultError) && (!lenient || check.LostParts > 0))
                return true;
            Report.RepairVolumeNotConfirmed |= lossyCopy != null || check.Exceeds(RepairOnRefusalMaxResultError) || check.LostParts > 0;
            return false;
        }

        // whether two boundary vertices are farther apart than from and at most to (relative to the diagonal): only then can a wider weld close more. (The repair welds up to twice its distance)
        internal static bool HasNearBoundary(DMesh3 mesh, double from, double to)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(mesh);
            double size = box.DiagonalLength;
            var ends = new List<int>();
            foreach (int v in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(v))
                    ends.Add(v);
            if (ends.Count == 0 || !(size > 0))
                return false;
            var grid = new PointHashGrid3d<int>(to * size, DMesh3.InvalidID);
            foreach (int v in ends)
                grid.InsertPointUnsafe(v, mesh.GetVertex(v) - box.Min);      // (relative to the box: the cells are tiny, and their numbers are ints)
            foreach (int v in ends) {
                Vector3d p = mesh.GetVertex(v);
                Func<int, double> distance = u => mesh.GetVertex(u).Distance(p);
                if (grid.FindNearestInRadius(p - box.Min, to * size, distance, u => distance(u) <= from * size).Key != DMesh3.InvalidID)
                    return true;
            }
            return false;
        }

        // the copy of MeshRobustRepair, or null (robustRefusal says why)
        SolidBooleanInputRepair robustCopy(int i, DMesh3 input, Stopwatch clock, out DMesh3 repaired)
        {
            repaired = null;
            // (a wrap of the file as given has added thickness and is no solid to calculate with; the marks only report: ResolveLostParts would exchange a marked result, MaxLostSurfaceShare refuse one)
            var robust = new MeshRobustRepair(new DMesh3(input)) { ResolveLostParts = false, MaxLostSurfaceShare = 1, NoLostPieces = true, WrapInput = MeshRobustRepair.InputWraps.None };
            robust.CancelF = () => Cancellation.IsCancellationRequested;
            robust.Cancellation = Cancellation;
            RobustRepairSetupForTests?.Invoke(robust);
            // Apply() false: the mesh in robust.Mesh is not a repair of the input (a thin shell around a solid, a part lost, ambiguous nesting, a
            // scale it does not handle, cancelled: see MeshRobustRepair.Apply), even where it is closed. It is not used; the run is refused and
            // names the reason
            if (robust.Apply() == false) {
                robustRefusal = robust.ResultReason != "" ? robust.ResultReason : "Apply() returned false";
                return null;
            }
            robust.CloseContacts();       // (as for RepairOnRefusal: what touches in the solid touches in the copy)
            if (ExactMeshBoolean.IsWindingClosed(robust.Mesh) && robust.Mesh.TriangleCount > 0) {
                repaired = robust.Mesh;
                var r = new SolidBooleanInputRepair { Index = i, Copy = repaired, Method = "MeshRobustRepair", TrianglesBefore = input.TriangleCount, TrianglesAfter = repaired.TriangleCount, Milliseconds = clock.ElapsedMilliseconds, ResultReason = robust.ResultReason, UnclearShellsFilled = robust.UnclearShellsFilled, WallsAcrossBodies = robust.WallsAcrossBodies, WallsUnderAHole = robust.WallsUnderAHole, DoubtfulHollowSpaces = robust.DoubtfulHollowSpaces, HollowSpacesPutBack = robust.HollowSpacesPutBack };
                r.SetLosses(new SolidBooleanInputRepair.LossesOfRepair(robust));
                return r;
            }
            return null;
        }

        /// <summary>
        /// MeshAutoRepair (KeepHollowSpaces) orients every component outward first, so the wall of a hollow space becomes a second solid inside the first and the space is filled (nonzero rule). This turns components back
        /// so that the winding number is the absolute value of the one of the input as given: the same solid by the nonzero rule, and never negative where components do not cross. Which way a
        /// component runs in the input is taken from its triangles that the repair kept, by position or (moved by a weld) within KeptDistance of the diagonal; one without such triangles stays outward
        /// and does not count for those inside it. A component that crosses or touches another one is in it if most of its area is. Turned is only a component that is one of the input:
        /// more than 3/4 of its area is kept, or more than half and it is no sliver. Returns the number of components turned; left: those that run against the solid around them in the input, enclose
        /// something, and stay outward although they may be hollow spaces
        /// </summary>
        internal static int TurnCavitiesBack(DMesh3 given, DMesh3 repaired, out int left) => TurnCavitiesBack(given, repaired, out left, out _, out _);

        // mixed: components that nothing is around run both ways in the input, so some of them are turned wrong there, and a part inside another one may be too. Asked only if something is turned
        // reaching: those of the turned ones of which more than a hundredth of the area lies outside the solid around them: a hollow space open to the outside, or a solid turned wrong that sticks out
        internal static int TurnCavitiesBack(DMesh3 given, DMesh3 repaired, out int left, out bool mixed, out int reaching)
        {
            reaching = 0;
            left = 0;
            mixed = false;
            var parts = new MeshConnectedComponents(repaired);
            parts.FindConnectedT();
            if (parts.Count < 2)
                return 0;
            Dictionary<(Vector3d, Vector3d, Vector3d), int> kept = trianglesByPosition(given), now = trianglesByPosition(repaired);
            int count = parts.Count;
            var way = new double[count];
            double[] area = new double[count], found = new double[count], round = new double[count];
            // the triangles in places where some of the components run as in the input and some do not: they do not say by themselves which
            var some = new List<((Vector3d, Vector3d, Vector3d) place, int flips, double size)>[count];
            // the walls that the input and the repaired mesh have both ways, and the components that have them: two solids or two hollow spaces that meet there
            var walls = new List<((Vector3d, Vector3d, Vector3d) other, double size)>[count];
            var owners = new Dictionary<(Vector3d, Vector3d, Vector3d), List<int>>();
            var hollow = new bool[count];       // may be a hollow space: it is a component of the input and encloses something
            var unclear = new bool[count];      // too little of it is kept to say so
            var flat = new bool[count];         // the same, but so flat that it is mostly a sliver that the repair made. It counts where it takes a visible share of the solid around it
            var box = new AxisAlignedBox3d[count];
            double near = KeptDistance * MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            DMeshAABBTree3 givenTree = null;
            for (int k = 0; k < count; ++k) {
                box[k] = AxisAlignedBox3d.Empty;
                double volume = 0, moved = 0, against = 0;
                Vector3d origin = repaired.GetTriCentroid(parts[k].Indices[0]);
                foreach (int t in parts[k].Indices) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    repaired.GetTriVertices(t, ref a, ref b, ref c);
                    box[k].Contain(a);
                    box[k].Contain(b);
                    box[k].Contain(c);
                    double size = repaired.GetTriArea(t);
                    area[k] += size;
                    volume += (a - origin).Dot((b - origin).Cross(c - origin));
                    kept.TryGetValue(FromTheLeast(a, b, c), out int same);
                    kept.TryGetValue(FromTheLeast(a, c, b), out int turned);
                    if (same + turned == 0) {
                        if (givenTree == null)
                            givenTree = new DMeshAABBTree3(given, true);
                        int u = givenTree.FindNearestTriangle((a + b + c) / 3, near);
                        if (u == DMesh3.InvalidID)
                            continue;
                        double cos = given.GetTriNormal(u).Dot(repaired.GetTriNormal(t));
                        moved += cos > 0.9 ? size : 0;
                        against += cos < -0.9 ? size : 0;
                        continue;
                    }
                    found[k] += size;
                    // (more triangles in this place than the input has: the repair made one of them, eg the lid of an insert that lies in the wall of the hollow space around it. It says nothing about the direction)
                    now.TryGetValue(FromTheLeast(a, b, c), out int sameNow);
                    now.TryGetValue(FromTheLeast(a, c, b), out int turnedNow);
                    if (sameNow + turnedNow > same + turned)
                        continue;
                    // (so many of those that run this way must run the other way, as the input has fewer)
                    int flips = sameNow - same;
                    if (flips == 0 && turnedNow > 0) {
                        if (walls[k] == null)
                            walls[k] = new List<((Vector3d, Vector3d, Vector3d), double)>();
                        walls[k].Add((FromTheLeast(a, c, b), size));
                        if (owners.TryGetValue(FromTheLeast(a, b, c), out List<int> own) == false)
                            owners[FromTheLeast(a, b, c)] = own = new List<int>();
                        own.Add(k);
                        continue;
                    }
                    if (flips > 0 && flips < sameNow) {
                        if (some[k] == null)
                            some[k] = new List<((Vector3d, Vector3d, Vector3d), int, double)>();
                        some[k].Add((FromTheLeast(a, b, c), flips, size));
                    } else
                        way[k] += flips > 0 ? -size : size;
                }
                way[k] += moved - against;
                found[k] += moved + against;
                round[k] = volume / (area[k] * Math.Sqrt(area[k]));       // 0.4 for a cube, 1e-6 for the slivers that the repair makes of loose triangles, rounding errors for a flat piece stored two-sided
            }
            // Which of the components in such a place: first those whose other triangles say so (a solid that fills a part of a hollow space), then the first ones in the
            // mesh (a solid that fills all of it, a part stored more than once: they are the same)
            var taken = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            for (int pass = 0; pass < 2; ++pass)
                for (int k = 0; k < count; ++k) {
                    if (some[k] == null || pass == 0 && Math.Abs(way[k]) <= 0.01 * area[k])
                        continue;
                    double sum = 0;
                    foreach (var x in some[k]) {
                        taken.TryGetValue(x.place, out int used);
                        bool against = pass == 0 ? way[k] < 0 : used < x.flips;
                        if (against)
                            taken[x.place] = used + 1;
                        sum += against ? -x.size : x.size;
                    }
                    way[k] += sum;
                    some[k] = null;
                }
            // The components on the two sides of a wall that is there both ways are alike, both as in the input or both not. One without another vote takes the way of its neighbour
            var todo = new Queue<int>();
            var known = new bool[count];
            for (int k = 0; k < count; ++k) {
                known[k] = Math.Abs(way[k]) > 0.01 * area[k];
                if (known[k])
                    todo.Enqueue(k);
            }
            while (todo.Count > 0) {
                int k = todo.Dequeue();
                if (walls[k] == null)
                    continue;
                foreach (var x in walls[k]) {
                    way[k] += Math.Sign(way[k]) * x.size;
                    if (owners.TryGetValue(x.other, out List<int> next) == false)
                        continue;
                    foreach (int j in next)
                        if (!known[j]) {
                            known[j] = true;
                            way[j] = Math.Sign(way[k]) * 0.02 * area[j];
                            todo.Enqueue(j);
                        }
                    owners.Remove(x.other);
                }
            }
            for (int k = 0; k < count; ++k) {
                bool encloses = round[k] > 1e-10 && Math.Abs(way[k]) > 0.01 * area[k];       // (what the repair fills across a thin sliver lies near its other side: both ways)
                hollow[k] = encloses && (found[k] > 0.75 * area[k] || found[k] > 0.5 * area[k] && round[k] > 0.01);
                unclear[k] = encloses && !hollow[k] && round[k] > 1e-4;
                flat[k] = encloses && !hollow[k] && !unclear[k];
            }
            if (Array.TrueForAll(way, w => w >= 0) || Array.TrueForAll(way, w => w <= 0))
                return 0;
            Func<int, double> volumeOf = k => round[k] * area[k] * Math.Sqrt(area[k]);
            var trees = new DMeshAABBTree3[count];
            var places = new Dictionary<(Vector3d, Vector3d, Vector3d), int>[count];
            var turn = new List<int>();
            Func<int, int, int> aroundBy = (k, j) => {
                if (j == k || way[j] == 0 || !box[j].Intersects(box[k]))
                    return 0;
                if (trees[j] == null) {
                    trees[j] = new DMeshAABBTree3(new DSubmesh3(repaired, parts[j].Indices).SubMesh, true);
                    places[j] = trianglesByPosition(trees[j].Mesh);
                }
                return timesAround(trees[j], places[j], repaired, parts[k].Indices, way[j] > 0 == way[k] > 0);
            };
            for (int k = 0; k < count; ++k) {
                int around = 0;     // the winding number of the input in front of component k
                bool seen = hollow[k] || unclear[k];
                for (int j = 0; j < count && (hollow[k] || unclear[k] || flat[k]); ++j) {
                    int times = Math.Sign(way[j]) * aroundBy(k, j);
                    around += times;
                    seen |= times != 0 && volumeOf(k) > MaxFilledShare * volumeOf(j);
                }
                if (!seen)
                    continue;
                if (Math.Abs(around + Math.Sign(way[k])) >= Math.Abs(around))
                    continue;
                if (hollow[k])
                    turn.Add(k);
                else
                    left++;
            }
            bool outward = false, inward = false;
            for (int k = 0; k < count && turn.Count > 0 && !(outward && inward); ++k) {
                if (!hollow[k] || round[k] <= 1e-4 || (way[k] > 0 ? outward : inward))
                    continue;
                bool free = true;
                for (int j = 0; j < count && free; ++j)
                    free = aroundBy(k, j) == 0;
                outward |= free && way[k] > 0;
                inward |= free && way[k] < 0;
            }
            mixed = outward && inward;
            foreach (int k in turn)
                if (reachesOut(k, parts[k].Indices, repaired, way, box, trees, Math.Min(1e-4 * box[k].DiagonalLength, round[k] * Math.Sqrt(area[k]) / 24)))
                    reaching++;
            foreach (int k in turn)
                foreach (int t in parts[k].Indices)
                    repaired.ReverseTriOrientation(t);
            return turn.Count;
        }

        // a flat part inside another one that may be a hollow space is reported from this share of the volume around it
        const double MaxFilledShare = 1e-4;

        // the weld distances of MeshAutoRepair that are tried, relative to the diagonal of the input; the first is its default
        static readonly double[] WeldDistances = { 1e-8, 1e-7, 1e-6 };

        // how far the repair may move a triangle that counts as kept, relative to the diagonal of the input: not less than the widest of WeldDistances (a weld moves a corner by at most half of the 2 x that it joins)
        internal const double KeptDistance = 1e-6;

        static Dictionary<(Vector3d, Vector3d, Vector3d), int> trianglesByPosition(DMesh3 mesh)
        {
            var count = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            foreach (int t in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                count.TryGetValue(FromTheLeast(a, b, c), out int n);
                count[FromTheLeast(a, b, c)] = n + 1;
            }
            return count;
        }

        // how often a closed component goes around most of the area of some triangles, read at up to 64 of them. Those that lie on it do not count. Two that run the same way (alike) and cross are not
        // in each other: of two crossing hollow spaces each would be in the other one, and neither in the solid around them
        static int timesAround(DMeshAABBTree3 closed, Dictionary<(Vector3d, Vector3d, Vector3d), int> places, DMesh3 mesh, int[] triangles, bool alike)
        {
            var areas = new Dictionary<int, double>();
            double all = 0;
            int step = Math.Max(1, triangles.Length / 64);
            for (int i = 0; i < triangles.Length; i += step) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(triangles[i], ref a, ref b, ref c);
                // (the winding number at a point of the surface is any value from 0 to 1 by rounding)
                if (places.ContainsKey(FromTheLeast(a, b, c)) || places.ContainsKey(FromTheLeast(a, c, b)))
                    continue;
                double w = closed.WindingNumber((a + b + c) / 3);
                int here = (int)Math.Round(w);
                if (Math.Abs(w - here) > 0.25)
                    continue;
                double area = mesh.GetTriArea(triangles[i]);
                areas.TryGetValue(here, out double sum);
                areas[here] = sum + area;
                all += area;
            }
            if (alike && areas.Count > 1)
                return 0;
            foreach (var x in areas)
                if (x.Value > 0.5 * all)
                    return x.Key;
            return 0;
        }

        // more than a hundredth of the area of component k lies where the others enclose nothing that it could be cut out of (by the centroids of up to 64 triangles, moved in by depth: a wall on the skin of another one does not reach out)
        static bool reachesOut(int k, int[] triangles, DMesh3 mesh, double[] way, AxisAlignedBox3d[] box, DMeshAABBTree3[] trees, double depth)
        {
            double all = 0, outside = 0;
            var near = new List<int>();
            for (int j = 0; j < trees.Length; ++j)
                if (j != k && way[j] != 0 && trees[j] != null && box[j].Intersects(box[k]))
                    near.Add(j);
            int step = Math.Max(1, triangles.Length / 64);
            for (int i = 0; i < triangles.Length; i += step) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(triangles[i], ref a, ref b, ref c);
                Vector3d p = (a + b + c) / 3 - depth * mesh.GetTriNormal(triangles[i]);
                int around = 0;
                bool on = false;
                foreach (int j in near) {
                    if (on)
                        break;
                    if (!box[j].Contains(p))
                        continue;
                    double w = trees[j].WindingNumber(p);
                    int here = (int)Math.Round(w);
                    on = Math.Abs(w - here) > 0.25;
                    around += Math.Sign(way[j]) * here;
                }
                if (on)
                    continue;
                double area = mesh.GetTriArea(triangles[i]);
                all += area;
                if (Math.Abs(around + Math.Sign(way[k])) >= Math.Abs(around))
                    outside += area;
            }
            return outside > 0.01 * all;
        }

        // the corners of a triangle in their cyclic order, the least first
        static (Vector3d, Vector3d, Vector3d) FromTheLeast(Vector3d a, Vector3d b, Vector3d c)
        {
            Func<Vector3d, Vector3d, bool> less = (p, q) => p.x != q.x ? p.x < q.x : p.y != q.y ? p.y < q.y : p.z < q.z;
            return less(b, a) && !less(c, b) ? (b, c, a) : less(c, a) && less(c, b) ? (c, a, b) : (a, b, c);
        }

        // why MeshRobustRepair or MeshMiteredOffset was refused by the last repair(), else null
        string robustRefusal;
        // tests: skip MeshAutoRepair so that an input reaches MeshRobustRepair (MeshAutoRepair closes nearly every open surface)
        internal bool SkipAutoRepairForTests;
        // tests: settings of the MeshRobustRepair of the repair (a cheaper grid and wrap than the defaults)
        internal Action<MeshRobustRepair> RobustRepairSetupForTests;
        // for tests (#2978): sees the offset that thickens an open sheet before it runs
#pragma warning disable G3EXP005
        internal Action<MeshMiteredOffset> SheetOffsetSetupForTests;
#pragma warning restore G3EXP005

        string refusalSuffix()
        {
            if (robustRefusal == null)
                return "";
            if (InputRepair == InputRepairModes.ThickenOpenSheet)
                return ": " + robustRefusal;
            return ": MeshRobustRepair did not repair it (Apply() was false, ResultReason: " + robustRefusal + ")";
        }

        // Reducer that keeps the last refusal of each edge (ProcessResult is the Reducer's protected enum): the edges left at the
        // end and why they were not collapsed
        sealed class CountingReducer : Reducer
        {
            readonly Dictionary<int, ProcessResult> last = new Dictionary<int, ProcessResult>();

            public CountingReducer(DMesh3 m) : base(m) { }

            protected override ProcessResult CollapseEdge(int edgeID, Vector3d vNewPos, out int collapseToV)
            {
                ProcessResult r = base.CollapseEdge(edgeID, vNewPos, out collapseToV);
                if (r == ProcessResult.Ok_Collapsed)
                    last.Remove(edgeID);
                else
                    last[edgeID] = r;
                return r;
            }

            // the edges of the mesh now with a refusal as their last result: (guard, deviation, quality, topology), and the
            // numbers of these at a vertex of contactVertices (by cause as well: guardAtContacts, all)
            public void Blocked(HashSet<int> contactVertices, out int guard, out int deviation, out int quality, out int topology, out int guardAtContacts, out int allAtContacts)
            {
                guard = deviation = quality = topology = guardAtContacts = allAtContacts = 0;
                foreach (int eid in mesh.EdgeIndices()) {
                    ProcessResult r;
                    if (last.TryGetValue(eid, out r) == false)
                        continue;
                    Index2i ev = mesh.GetEdgeV(eid);
                    bool atContact = contactVertices.Contains(ev.a) || contactVertices.Contains(ev.b);
                    switch (r) {
                        case ProcessResult.Ignored_CreatesIntersection: guard++; if (atContact) guardAtContacts++; break;
                        case ProcessResult.Ignored_ExceedsDeviation: deviation++; break;
                        case ProcessResult.Ignored_CreatesFlip: quality++; break;
                        case ProcessResult.Ignored_CannotCollapse:
                        case ProcessResult.Failed_OpNotSuccessful: topology++; break;
                        default: continue;
                    }
                    if (atContact) allAtContacts++;
                }
            }
        }

        static bool hasGroupBoundaries(DMesh3 mesh)
        {
            if (!mesh.HasTriangleGroups)
                return false;
            foreach (int eid in mesh.EdgeIndices())
                if (mesh.IsGroupBoundaryEdge(eid))
                    return true;
            return false;
        }

        void reduce(DMesh3 mesh, bool pair)
        {
            bool byCount = TargetTriangleCount > 0 || TargetFraction > 0;
            if (mesh.TriangleCount == 0) {
                Report.StopReason = SolidBooleanStopReason.EmptyResult;
                Report.StopDetail = Report.RemovedThinSolids.Count > 0 && Report.BooleanTriangles > 0
                    ? "MinThickness removed every solid of the boolean result" : "the boolean result has no triangles";
                return;
            }
            if (byCount == false && MinEdgeLength <= 0 && MaxQuadricError <= 0) {
                Report.StopReason = SolidBooleanStopReason.NotReduced;
                Report.StopDetail = "no reduction criterion set";
                return;
            }
            MeshConstraints groupCons = null;
            if (PreserveTriangleGroups && mesh.HasTriangleGroups) {
                foreach (int eid in mesh.EdgeIndices()) {
                    if (mesh.IsGroupBoundaryEdge(eid)) {
                        if (groupCons == null)
                            groupCons = new MeshConstraints();
                        groupCons.SetOrUpdateEdgeConstraint(eid, EdgeConstraint.FullyConstrained);
                        Index2i ev = mesh.GetEdgeV(eid);
                        groupCons.SetOrUpdateVertexConstraint(ev.a, VertexConstraint.Pinned);
                        groupCons.SetOrUpdateVertexConstraint(ev.b, VertexConstraint.Pinned);
                    }
                }
            }
            var reducer = new CountingReducer(mesh) {
                KeepShape = false,
                PreventSelfIntersections = PreventSelfIntersections,
                MaxDeviation = MaxDeviation,
                MaxDeviationTwoSided = MaxDeviation > 0 && MaxDeviationTwoSided,
                MinCollapseTriangleQuality = MinTriangleQuality,
                MinCollapseTriangleAreaRelative = MinTriangleQuality > 0 ? 1e-12 : 0,    // (0 switches both guards off: the plain Reducer, #3108)
                PairCoincidentVertices = pair && groupCons == null,
                Progress = new ProgressCancel(() => Cancellation.IsCancellationRequested)
            };
            if (groupCons != null)
                reducer.SetExternalConstraints(groupCons);
            int target = 0;
            if (TargetTriangleCount > 0)
                target = TargetTriangleCount;
            else if (TargetFraction > 0)
                target = Math.Max(4, (int)Math.Ceiling(TargetFraction * mesh.TriangleCount));
            Report.TargetTriangles = target;
            if (target > 0) reducer.ReduceToTriangleCount(target);
            else if (MaxQuadricError > 0) reducer.ReduceToMaxQuadricError(MaxQuadricError);
            else reducer.ReduceToEdgeLength(MinEdgeLength);
            Report.PairedCollapses = (int)reducer.PairedCollapses;

            bool reached;
            if (target > 0) reached = mesh.TriangleCount <= target;
            else if (MinEdgeLength > 0) reached = shortestEdgeAtLeast(mesh, MinEdgeLength);
            else reached = true;      // (MaxQuadricError: the budget is the criterion; blocked edges are not diagnosed)
            if (reached) {
                Report.StopReason = SolidBooleanStopReason.TargetReached;
                Report.StopDetail = target > 0 ? "reached " + mesh.TriangleCount + " triangles (target " + target + ")" : "criterion reached";
                return;
            }

            // why the edges that are left were not collapsed (their last result), and which of them are at contacts
            var contactVertices = new HashSet<int>();
            int contacts = countContacts(mesh, contactVertices);
            int guardAtContacts;
            reducer.Blocked(contactVertices, out Report.BlockedByGuard, out Report.BlockedByDeviation, out Report.BlockedByQuality, out Report.BlockedByTopology, out guardAtContacts, out Report.BlockedAtContacts);
            int cg = Report.BlockedByGuard, cd = Report.BlockedByDeviation, cq = Report.BlockedByQuality, ct = Report.BlockedByTopology;
            int max = Math.Max(Math.Max(cg, cd), Math.Max(cq, ct));
            string what = target > 0 ? "target " + target + " triangles" : "edge length " + MinEdgeLength;
            string counts = "stopped at " + mesh.TriangleCount + " triangles (" + what + "); edges left and blocked: " + cg + " by the self-intersection guard (" + guardAtContacts
                + " at contacts), " + cd + " by MaxDeviation, " + cq + " by flip / fold-over / quality, " + ct + " by the topology; " + contacts + " contacts left, "
                + Report.BlockedAtContacts + " blocked edges at them";
            Report.StopDetail = counts;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            if (max == 0 || mesh.TriangleCount <= 4 * comps.Count)
                Report.StopReason = SolidBooleanStopReason.Exhausted;
            else if (max == cg)
                Report.StopReason = contacts > 0 && 2 * guardAtContacts >= cg ? SolidBooleanStopReason.Contacts : SolidBooleanStopReason.SelfIntersectionGuard;
            else if (max == cd)
                Report.StopReason = SolidBooleanStopReason.DeviationBound;
            else if (max == cq)
                Report.StopReason = SolidBooleanStopReason.TriangleQuality;
            else
                Report.StopReason = SolidBooleanStopReason.Topology;
        }

        static bool shortestEdgeAtLeast(DMesh3 mesh, double length)
        {
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                if (mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)) < length)
                    return false;
            }
            return true;
        }

        /// <summary> the most intersecting triangle pairs (raw ids, contacts included) for which the final check counts the crossing triangles; above it SelfIntersectingTriangles is -1 </summary>
        internal const int FinalCheckPairCap = 20000;

        /// <summary> for tests: FinalCheck also runs the self-intersection search where the rounding certificate skips it, and throws on a difference </summary>
        [ThreadStatic] internal static bool CheckRoundingCertificateOnThisThread;
        /// <summary> for tests and benchmarks: how often FinalCheck used the rounding certificate on this thread </summary>
        [ThreadStatic] internal static long RoundingCertificateUsesOnThisThread;
        /// <summary> for the benchmark's A/B: the rounding certificate is not used on this thread </summary>
        [ThreadStatic] internal static bool NoRoundingCertificateOnThisThread;

        /// <summary>
        /// whether mesh is the rounded result of op as its rounding certified it: op succeeded, mesh is op.Result (the mesh its rounding
        /// repaired, MeshRoundingRepair.Mesh) and the rounding is clean (MeshRoundingRepair.IsClean). A success whose rounding is not clean
        /// (AcceptThinRemovedThickness accepted removed components) certifies nothing. Whether mesh was edited after the boolean is the caller's
        /// to decide
        /// </summary>
        internal static bool RoundingCertifies(ExactMeshBoolean op, DMesh3 mesh)
        {
            return op != null && mesh != null && op.Status == ExactMeshBoolean.BooleanStatus.Success && op.Rounding != null && op.Rounding.IsClean
                && ReferenceEquals(op.Result, mesh) && ReferenceEquals(op.Rounding.Mesh, mesh);
        }

        /// <summary>
        /// the final check of a result into the report: ContactsResult, NotCleanReason, and for "self-intersections" the exact
        /// SelfIntersectingTriangles (CrossingTriangles over all vertices) and OnlyContacts; the three others are reset.
        /// countCrossings false: the two are left at 0 / false without the (more expensive) count of the crossing pairs, which
        /// is the full enumeration of the intersecting pairs (no cap, no cancellation check: its cost grows with their number).
        /// roundingCertified: the mesh is the boolean's rounded result, certified clean by its rounding (MeshRoundingRepair.IsClean: no two
        /// triangles intersect beyond what they share, vertices at one position counting as one; no degenerate triangle) and not edited
        /// since. Without contacts (no two vertices at one position) canonical and raw vertex ids are the same, so the rounding's
        /// criterion is the one of MeshRepairMetrics.HasSelfIntersections, and the self-intersection search is skipped: the result is
        /// the same (CheckRoundingCertificateOnThisThread runs both and throws on a difference). With contacts it runs as before.
        /// Note: a clean final check is what SelfIntersectionCertificate issues on, so the rounding's soundness now carries into the
        /// certified inputs of later booleans too (a defect of the rounding's search would no longer be caught here)
        /// </summary>
        internal static void FinalCheck(DMesh3 mesh, SolidBooleanReport report, bool countCrossings = true, int pairCap = FinalCheckPairCap, bool roundingCertified = false)
        {
            report.ContactsResult = countContacts(mesh, null);
            if (roundingCertified && report.ContactsResult == 0 && !NoRoundingCertificateOnThisThread) {
                report.NotCleanReason = MeshRobustRepair.NotCleanReason(mesh, false);
                RoundingCertificateUsesOnThisThread++;
                if (CheckRoundingCertificateOnThisThread) {
                    string full = MeshRobustRepair.NotCleanReason(mesh);
                    if (full != report.NotCleanReason)
                        throw new InvalidOperationException("SolidBooleanPipeline: the rounding certificate differs from the final check (" + full + ")");
                }
            } else
                report.NotCleanReason = MeshRobustRepair.NotCleanReason(mesh);
            report.SelfIntersectingTriangles = 0;
            report.OnlyContacts = false;
            if (countCrossings && report.NotCleanReason == "self-intersections") {
                if (MeshRepairMetrics.SelfIntersectionsAtMost(mesh, pairCap) > pairCap) {
                    // (more intersecting pairs than the cap: crossings are not counted, so that a heavily self-intersecting result does not make the check expensive. Whether there is
                    // one at all is still asked, with the vertices at one position as one, as below: it stops at the first. A solid of many parts that touch has that many pairs too)
                    report.OnlyContacts = report.ContactsResult > 0 && MeshRepairMetrics.SelfIntersectionsByPosition(mesh, 0) == 0;
                    report.SelfIntersectingTriangles = report.OnlyContacts ? 0 : -1;
                    return;
                }
                report.SelfIntersectingTriangles = CrossingTrianglesOfAll(mesh).Count;
                report.OnlyContacts = report.ContactsResult > 0 && report.SelfIntersectingTriangles == 0;
            }
        }

        /// <summary>
        /// The same set as CrossingTriangles(mesh, all vertices) for a mesh without degenerate triangles (the final check has
        /// passed those), at a cost proportional to the intersecting pairs instead of to every candidate pair of every triangle:
        /// the intersecting pairs come from MeshRepairMetrics.SelfIntersectionPairs (exact, parallel, raw ids, a touch at
        /// coincident positions included), and only those get the test with canonical ids (IntersectsBeyondShared, vertices at one
        /// position count as one); a pair that intersects only at shared positions is a contact and counts for neither triangle.
        /// A triangle that crosses another beyond what they share intersects it, so every such pair is among the candidates
        /// </summary>
        internal static HashSet<int> CrossingTrianglesOfAll(DMesh3 mesh)
        {
            var crossing = new HashSet<int>();
            List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(mesh);
            if (pairs.Count == 0)
                return crossing;
            var canon = new Dictionary<Vector3d, int>();
            Func<int, int> id = (v) => {
                Vector3d p = mesh.GetVertex(v);
                var key = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                int c;
                if (!canon.TryGetValue(key, out c))
                    canon[key] = c = v;
                return c;
            };
            foreach (Index2i pr in pairs) {
                if (crossing.Contains(pr.a) && crossing.Contains(pr.b))
                    continue;
                var A = new Triangle3d();
                var B = new Triangle3d();
                mesh.GetTriVertices(pr.a, ref A.V0, ref A.V1, ref A.V2);
                mesh.GetTriVertices(pr.b, ref B.V0, ref B.V1, ref B.V2);
                Index3i ta = mesh.GetTriangle(pr.a), tb = mesh.GetTriangle(pr.b);
                var ia = new Index3i(id(ta.a), id(ta.b), id(ta.c));
                var ib = new Index3i(id(tb.a), id(tb.b), id(tb.c));
                if (ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B)) {
                    crossing.Add(pr.a);
                    crossing.Add(pr.b);
                }
            }
            return crossing;
        }

        // the number of positions with two or more vertices (the vertices of those, if a set is given)
        static int countContacts(DMesh3 mesh, HashSet<int> vertices)
        {
            var first = new Dictionary<(double, double, double), int>();
            var multiple = new HashSet<(double, double, double)>();
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                var key = (p.x == 0 ? 0 : p.x, p.y == 0 ? 0 : p.y, p.z == 0 ? 0 : p.z);
                if (first.ContainsKey(key)) {
                    multiple.Add(key);
                } else
                    first[key] = vid;
            }
            if (vertices != null && multiple.Count > 0)
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(vid);
                    if (multiple.Contains((p.x == 0 ? 0 : p.x, p.y == 0 ? 0 : p.y, p.z == 0 ? 0 : p.z)))
                        vertices.Add(vid);
                }
            return multiple.Count;
        }

        // ---- Stage 5A/5B: Shared option validation, O(V + T) input diagnosis, and typed remediations ----

        bool validateOptions(Stopwatch total)
        {
            int criteria = (TargetTriangleCount > 0 ? 1 : 0) + (TargetFraction > 0 ? 1 : 0) + (MinEdgeLength > 0 ? 1 : 0) + (MaxQuadricError > 0 ? 1 : 0);
            if (criteria > 1) {
                invalidOptionTag = "multiple_reduction_criteria";
                return fail(PipelineStatus.InvalidInput, "more than one reduction criterion (TargetTriangleCount, TargetFraction, MinEdgeLength, MaxQuadricError)", total);
            }
            if (TargetFraction < 0 || TargetFraction >= 1 || double.IsNaN(TargetFraction) || MinEdgeLength < 0 || double.IsNaN(MinEdgeLength)
                || MaxQuadricError < 0 || double.IsNaN(MaxQuadricError) || MaxDeviation < 0 || double.IsNaN(MaxDeviation) || double.IsInfinity(MaxDeviation)
                || double.IsInfinity(MinEdgeLength) || double.IsInfinity(MaxQuadricError) || TargetTriangleCount < 0 || !(MinTriangleQuality >= 0 && MinTriangleQuality <= 1)) {
                invalidOptionTag = "reduction_out_of_range";
                return fail(PipelineStatus.InvalidInput, "a reduction setting is out of range (TargetFraction in [0, 1), MinTriangleQuality in [0, 1], the others finite and not negative)", total);
            }
            if (PairContactsMode == PairContactsModes.On && MaxDeviation > 0 && MaxDeviationTwoSided) {
                invalidOptionTag = "pair_contacts_two_sided";
                return fail(PipelineStatus.InvalidInput, "PairContactsMode On is not supported with MaxDeviationTwoSided", total);
            }
            if (PairContactsMode < PairContactsModes.Off || PairContactsMode > PairContactsModes.Auto) {
                invalidOptionTag = "PairContactsMode";
                return fail(PipelineStatus.InvalidInput, "PairContactsMode is not a defined value", total);
            }
            if (!(InputGrid == 0 || IsPowerOfTwo(InputGrid))) {
                invalidOptionTag = "InputGrid";
                return fail(PipelineStatus.InvalidInput, "InputGrid must be 0 or a positive power of two", total);
            }
            if ((AutomaticSteps & ~(AutomaticStepModes.Grid | AutomaticStepModes.GridBeforeFallback | AutomaticStepModes.GridAfterRoundingNotClean)) != 0) {
                invalidOptionTag = "AutomaticSteps";
                return fail(PipelineStatus.InvalidInput, "AutomaticSteps is not a defined value", total);
            }
            const VerificationModes allVerification = VerificationModes.NoInventedSurface | VerificationModes.RoundingVolume
                | VerificationModes.ExactQuantities | VerificationModes.TopologyPreservation | VerificationModes.InputIntentGuard;
            if ((Verification & ~allVerification) != 0) {
                invalidOptionTag = "Verification";
                return fail(PipelineStatus.InvalidInput, "Verification is not a defined value", total);
            }
            if (SheetExtension < SheetExtensionModes.Off || SheetExtension > SheetExtensionModes.StatedSheets) {
                invalidOptionTag = "SheetExtension";
                return fail(PipelineStatus.InvalidInput, "SheetExtension is not a defined value", total);
            }
            if (BatchUnion < BatchUnionModes.Off || BatchUnion > BatchUnionModes.ForceBatched) {
                invalidOptionTag = "BatchUnion";
                return fail(PipelineStatus.InvalidInput, "BatchUnion is not a defined value", total);
            }
            if (!(MaxInventedSurfaceShare >= 0) || !(MaxRoundingVolumeChange >= 0)) {
                invalidOptionTag = "verification_limits";
                return fail(PipelineStatus.InvalidInput, "MaxInventedSurfaceShare and MaxRoundingVolumeChange must not be negative or NaN", total);
            }
            if (!(MinThickness >= 0) || double.IsInfinity(MinThickness)) {
                invalidOptionTag = "MinThickness";
                return fail(PipelineStatus.InvalidInput, "MinThickness must be finite and not negative", total);
            }
            if (!(SeparateSelfContacts >= 0) || double.IsInfinity(SeparateSelfContacts)) {
                invalidOptionTag = "SeparateSelfContacts";
                return fail(PipelineStatus.InvalidInput, "SeparateSelfContacts must be finite and not negative", total);
            }
            if (!(RepairOnRefusalMaxOpenShare >= 0)) {
                invalidOptionTag = "RepairOnRefusalMaxOpenShare";
                return fail(PipelineStatus.InvalidInput, "RepairOnRefusalMaxOpenShare must not be negative or NaN", total);
            }
            if (!(RepairOnRefusalMarkOpenShare >= 0)) {
                invalidOptionTag = "RepairOnRefusalMarkOpenShare";
                return fail(PipelineStatus.InvalidInput, "RepairOnRefusalMarkOpenShare must not be negative or NaN", total);
            }
            if (ThinInputs < ThinInputModes.Keep || ThinInputs > ThinInputModes.Refuse) {
                invalidOptionTag = "ThinInputs";
                return fail(PipelineStatus.InvalidInput, "ThinInputs is not a defined value", total);
            }
            if (Inputs == null || Inputs.Count == 0) {
                invalidOptionTag = "no_inputs";
                return fail(PipelineStatus.InvalidInput, "no input meshes", total);
            }
            for (int i = 0; i < Inputs.Count; ++i) {
                if (Inputs[i] == null) {
                    invalidOptionTag = "null_input";
                    invalidInputSlot = i;
                    return fail(PipelineStatus.InvalidInput, "input " + i + " is null", total);
                }
            }
            if (InputRoles != null && InputRoles.Count > Inputs.Count) {
                invalidOptionTag = "InputRoles";
                return fail(PipelineStatus.InvalidInput, "more InputRoles than inputs", total);
            }
            if (UncutSide < ExactMeshBoolean.SheetUncutSides.Refuse || UncutSide > ExactMeshBoolean.SheetUncutSides.Inside) {
                invalidOptionTag = "UncutSide";
                return fail(PipelineStatus.InvalidInput, "UncutSide is not a defined value", total);
            }
            if (InputRepair < InputRepairModes.Refuse || InputRepair > InputRepairModes.ThickenOpenSheet) {
                invalidOptionTag = "InputRepair";
                return fail(PipelineStatus.InvalidInput, "InputRepair is not a defined value", total);
            }
            if (InputRepair == InputRepairModes.ThickenOpenSheet) {
                if (!MathUtil.IsFinite(OpenSheetHalfThickness) || OpenSheetHalfThickness < 0) {
                    invalidOptionTag = "OpenSheetHalfThickness";
                    return fail(PipelineStatus.InvalidInput, "OpenSheetHalfThickness must be finite and >= 0", total);
                }
                if (OpenSheetHalfThickness == 0 && (!MathUtil.IsFinite(RelativeOpenSheetHalfThickness) || !(RelativeOpenSheetHalfThickness > 0))) {
                    invalidOptionTag = "RelativeOpenSheetHalfThickness";
                    return fail(PipelineStatus.InvalidInput, "RelativeOpenSheetHalfThickness must be finite and > 0", total);
                }
                if (!MathUtil.IsFinite(OpenSheetMiterLimit) || !(OpenSheetMiterLimit >= 1.0) || OpenSheetMiterLimit > 1e4) {
                    invalidOptionTag = "OpenSheetMiterLimit";
                    return fail(PipelineStatus.InvalidInput, "OpenSheetMiterLimit must be finite and in [1, 1e4]", total);
                }
            }
            return true;
        }

        internal static int FindFirstNonFiniteVertex(DMesh3 mesh)
        {
            if (mesh == null)
                return -1;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (!IsFinite(v.x) || !IsFinite(v.y) || !IsFinite(v.z))
                    return vid;
            }
            return -1;
        }

        static bool triRuns(Index3i t, int u, int v)
        {
            return (t.a == u && t.b == v) || (t.b == u && t.c == v) || (t.c == u && t.a == v);
        }

        // Certified volume sign of a closed mesh via ExactPredicates.VolumeSign (proven floating-point filter + exact BigInteger fallback).
        static int exactVolumeSignOf(DMesh3 mesh, ref long workSteps)
        {
            int maxV = mesh.MaxVertexID;
            var map = new int[maxV];
            for (int i = 0; i < maxV; ++i)
                map[i] = -1;
            var xyz = new double[mesh.VertexCount * 3];
            var corners = new int[mesh.TriangleCount * 3];
            int ci = 0;
            int nextV = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int vid = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    int mapped = map[vid];
                    if (mapped < 0) {
                        mapped = nextV++;
                        map[vid] = mapped;
                        Vector3d p = mesh.GetVertex(vid);
                        int o = 3 * mapped;
                        xyz[o] = p.x; xyz[o + 1] = p.y; xyz[o + 2] = p.z;
                    }
                    corners[ci++] = mapped;
                }
            }
            if (nextV * 3 < xyz.Length)
                Array.Resize(ref xyz, nextV * 3);
            workSteps += mesh.TriangleCount;
            return ExactPredicates.VolumeSign(xyz, corners);
        }
    }
}
