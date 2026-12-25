using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        // The tolerance of NoInventedSurface: what the pipeline itself may legitimately move a point of the result away from the inputs as passed.
        //  - the rounding repair moves a point by at most the bound it applied (MaxLength, read from the repair: it is MaxDisplacement times the diagonal of the
        //    largest component of the mesh BEFORE the repair, the same for all components; the result's box after MinThickness or after the repair removed
        //    that component can be smaller, so the result's own diagonal is not that bound). The pipeline's boolean is strict (no ulp term of its own)
        //  - rounding the boolean's exact points to doubles moves a point by ulps of the coordinates: 256 ulp (the repair's own ulp term) of the largest
        //    coordinate. The distance of a sample to a reference triangle is computed at the magnitude of the reference's coordinates, so that is the larger
        //    of the result's and the inputs' largest used coordinate
        //  - a snap to a grid (InputGrid, or the cell of the Grid step) moves an input vertex by at most half a cell per coordinate, the result lies on the
        //    snapped surfaces and a triangle of one is within the largest vertex move of the original: a half diagonal of the cell. The diagonal (twice
        //    that) is taken
        //  - the reduction is not included: it runs after the check, on the result that was measured (MaxDeviation guards it); MinThickness removes
        //    whole solids and moves nothing; the input repair is the thing to detect, not a move to allow; a reorientation flips triangles only
        // The sum is multiplied by InventedSurfaceSafety. Every term scales with the inputs by a power of two exactly (the bound by its definition, the ulp
        // by its exponent, the cell is a power of two), so the tolerance and the share do not change under scaling by 2^k
        internal static double InventedSurfaceToleranceOf(double roundingBound, double largestCoordinate, double cell)
        {
            double rounding = Math.Max(roundingBound, InventedSurfaceUlps * ulpOf(largestCoordinate));
            double snap = cell > 0 ? cell * Math.Sqrt(3) : 0;
            return InventedSurfaceSafety * (rounding + snap);
        }

        // the largest absolute finite coordinate of the vertices that triangles use, over the meshes
        static double LargestUsedCoordinate(IEnumerable<DMesh3> meshes)
        {
            double max = 0;
            foreach (DMesh3 m in meshes)
                foreach (Vector3d p in UsedVertices(m)) {
                    max = largerFinite(max, p.x);
                    max = largerFinite(max, p.y);
                    max = largerFinite(max, p.z);
                }
            return max;
        }

        // the rounding unit of x: a power of two (2^-52 times the power of two at or below |x|); 0 for 0 and a value that is not finite or too small
        static double ulpOf(double x)
        {
            double a = Math.Abs(x);
            if (!(a > 0) || double.IsInfinity(a))
                return 0;
            long field = (BitConverter.DoubleToInt64Bits(a) >> 52) - 52;
            return field < 1 ? 0 : BitConverter.Int64BitsToDouble(field << 52);
        }

        /// <summary> what InventedSurfaceOf measured </summary>
        internal sealed class InventedSurfaceMeasure
        {
            /// <summary> the area of the invented triangles over the area of the mesh (0 for a mesh without area) </summary>
            public double Share;
            /// <summary> the area and the number of the invented triangles </summary>
            public double Area;
            public int Triangles;
            /// <summary> the largest distance of a sample to the nearest reference </summary>
            public double MaxDistance;
            /// <summary> the samples taken, and those that needed the exact search over all references (NearestInputDistance) </summary>
            public long Samples, Fallbacks;
        }

        // Samples every triangle of the mesh (see InventedSurfaceOf) against the inputs as passed and fills the Report. False: cancelled
        bool measureInventedSurface(DMesh3 mesh)
        {
            if (mesh.TriangleCount == 0)
                return true;
            // (the references are the inputs as passed. The repair and the snap work on copies; the run of RepairOnRefusal has its copies in Inputs, so its given meshes are asked. With SheetExtension the
            // extended sheets are references too: the strip is a surface that the caller's sheet was continued by, not one that a repair made up)
            List<DMesh3> passed = refusalGiven ?? Inputs;
            double largest = Math.Max(LargestUsedCoordinate(new[] { mesh }), LargestUsedCoordinate(passed));
            IList<DMesh3> references = passed;
            if (extended != null && extended.Count > 0) {
                var all = new List<DMesh3>(passed);
                all.AddRange(extended.Values);
                references = all;
                largest = Math.Max(largest, LargestUsedCoordinate(extended.Values));
            }
            Report.InventedSurfaceTolerance = InventedSurfaceToleranceOf(roundingBound, largest, grid);
            InventedSurfaceMeasure m = InventedSurfaceOf(mesh, references, Report.InventedSurfaceTolerance, Cancellation);
            if (m == null)
                return false;
            Report.InventedSurfaceShare = m.Share;
            Report.InventedSurfaceArea = m.Area;
            Report.InventedTriangles = m.Triangles;
            Report.InventedSurfaceMaxDistance = m.MaxDistance;
            VerificationSamples = m.Samples;
            VerificationFallbacks = m.Fallbacks;
            return true;
        }

        /// <summary>
        /// The share of the area of mesh in triangles that have a sample farther than tolerance from every reference mesh (0 for a mesh without area), the
        /// area and number of those triangles, and the largest distance of a sample to the nearest reference. The samples of a triangle are its three
        /// vertices, its centroid and its three edge midpoints; the distance is that to the nearest point of a reference triangle (DistPoint3Triangle3),
        /// found with one AABB tree per reference (NearestInputDistance). Null: cancelled
        /// </summary>
        internal static InventedSurfaceMeasure InventedSurfaceOf(DMesh3 mesh, IList<DMesh3> references, double tolerance, CancellationToken cancellation)
        {
            var result = new InventedSurfaceMeasure();
            var trees = new List<DMeshAABBTree3>(references.Count);
            foreach (DMesh3 m in references)
                if (m.TriangleCount > 0)
                    trees.Add(new DMeshAABBTree3(m, true));
            double total = 0;
            int count = 0;
            var samples = new Vector3d[7];
            // (the search of a sample prunes with this bound; the decision is made on the exact distance, so the widening only keeps a distance that
            // equals the tolerance in the search)
            double bound = tolerance * (1 + 1e-6);
            foreach (int t in mesh.TriangleIndices()) {
                if ((++count & 1023) == 0 && cancellation.IsCancellationRequested)
                    return null;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                samples[0] = a; samples[1] = b; samples[2] = c;
                samples[3] = (a + b + c) / 3;
                samples[4] = (a + b) / 2; samples[5] = (b + c) / 2; samples[6] = (c + a) / 2;
                double far = 0;
                foreach (Vector3d p in samples) {
                    bool exact;
                    double nearest = NearestInputDistance(trees, p, bound, tolerance, out exact);
                    result.Samples++;
                    if (exact)
                        result.Fallbacks++;
                    if (nearest > far)
                        far = nearest;
                }
                double area = triangleArea(a, b, c);
                total += area;
                if (far > result.MaxDistance)
                    result.MaxDistance = far;
                if (far > tolerance) {
                    result.Area += area;
                    result.Triangles++;
                }
            }
            result.Share = total > 0 ? result.Area / total : 0;
            return result;
        }

        // The distance of p to the nearest triangle of the trees (|p - closest point|, DistPoint3Triangle3).
        // Fast path: a search bounded by `bound`, which prunes the tree for a point on an input (the usual sample). The tree ranks triangles by the squared
        // form of the distance (MeshQueries.TriDistanceSqr), whose absolute error was, until #3898, about eps E^2 for a triangle of size E: for a triangle much larger than
        // the tolerance that ranking is noise, and the search may return a triangle that is far from p, or miss the near one. So the fast path decides only
        // what it can prove: a triangle that it returns and whose EXACT distance is at most `tolerance` shows that p is within the tolerance of an input
        // (that distance is returned, an upper bound of the nearest; the exact decision is not changed by it).
        // Exact path (exact = true): every other sample (nothing found, or a triangle found that is farther than the tolerance by its exact distance) is
        // decided by the search that ranks by the exact closest point (DMeshAABBTree3.FindNearestTriangleByClosestPoint) in every tree: only far samples
        // pay for it
        static double NearestInputDistance(List<DMeshAABBTree3> trees, Vector3d p, double bound, double tolerance, out bool exact)
        {
            double nearest = double.MaxValue;
            foreach (DMeshAABBTree3 tree in trees) {
                double d2;
                int t = tree.FindNearestTriangle(p, out d2, Math.Min(bound, nearest));
                if (t == DMesh3.InvalidID)
                    continue;
                var tri = new Triangle3d();
                tree.Mesh.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                Vector3d closest, bary;
                DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out closest, out bary);
                double d = p.Distance(closest);
                if (d < nearest)
                    nearest = d;
            }
            exact = false;
            if (nearest <= tolerance)
                return nearest;
            exact = true;
            nearest = double.MaxValue;
            foreach (DMeshAABBTree3 tree in trees) {
                double d;
                tree.FindNearestTriangleByClosestPoint(p, out d);
                if (d < nearest)
                    nearest = d;
            }
            return nearest;
        }

        static double triangleArea(Vector3d a, Vector3d b, Vector3d c)
        {
            return (b - a).Cross(c - a).Length / 2;
        }

        /// <summary>
        /// The verdict of RoundingVolume. change: |after - before| / |before| (0 if dV is 0, +infinity if before is 0 and dV is not); fails when dV is more
        /// than limit times |before| (before 0: any dV) and more than floor; never with an infinite limit. A volume, a dV or a floor that is not finite
        /// (coordinates whose volume overflows) cannot be compared: it fails, also with an infinite limit (like a tolerance that is not finite)
        /// </summary>
        internal static bool RoundingVolumeExceeds(double before, double after, double limit, double floor, out double change)
        {
            return RoundingVolumeExceeds(before, after, 0, limit, floor, out change);
        }

        /// <summary>
        /// The same with explained, the signed change of the thin parts (RoundingVolumeThinChangeOf): change is of the whole result, the verdict is of
        /// dV = |after - before - explained|, the change of the other parts
        /// </summary>
        internal static bool RoundingVolumeExceeds(double before, double after, double explained, double limit, double floor, out double change)
        {
            double all = Math.Abs(after - before);
            change = before != 0 ? all / Math.Abs(before) : (all > 0 ? double.PositiveInfinity : 0);
            double dV = Math.Abs(after - before - explained);
            if (!IsFinite(before) || !IsFinite(after) || !IsFinite(explained) || !IsFinite(dV) || !IsFinite(floor))
                return true;
            if (double.IsPositiveInfinity(limit))
                return false;
            return (before != 0 ? dV > limit * Math.Abs(before) : dV > 0) && dV > floor;
        }

        static bool IsFinite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }

        // The checks of Verification on the result of the run that is the result. False: Status VerificationFailed (Result null)
        bool verify(Stopwatch total)
        {
            var clock = Stopwatch.StartNew();
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            Func<double, string> r = x => x.ToString("R", inv);
            var text = new List<string>();
            var failures = new List<string>();
            failedVerificationChecks = VerificationModes.None;
            failedIntentEmptyAfterRounding = false;
            if ((Verification & VerificationModes.NoInventedSurface) != 0) {
                int fBefore = failures.Count;
                double tol = Report.InventedSurfaceTolerance;
                if (Result.TriangleCount == 0 || Report.BooleanTriangles == 0)
                    text.Add("NoInventedSurface: the result has no surface, share 0");
                else {
                    text.Add("NoInventedSurface: invented share " + r(Report.InventedSurfaceShare) + " of the area (" + Report.InventedTriangles + " triangles, area "
                        + r(Report.InventedSurfaceArea) + "; limit " + r(MaxInventedSurfaceShare) + "), largest distance of a sample to an input "
                        + r(Report.InventedSurfaceMaxDistance) + ", tolerance " + r(tol));
                    if (double.IsNaN(tol) || double.IsInfinity(tol))
                        failures.Add("NoInventedSurface: the tolerance is not finite (" + r(tol) + "), so the result cannot be compared with the inputs (non-finite coordinates, or a rounding bound that overflowed)");
                    else if (Report.InventedSurfaceShare > MaxInventedSurfaceShare) {
                        var ran = new List<string>();
                        foreach (SolidBooleanInputRepair x in Report.RepairedInputs)
                            ran.Add("input " + x.Index + " by " + x.Method);
                        string repairs = ran.Count == 0 ? "no input repair ran" : "input repair ran: " + string.Join(", ", ran);
                        failures.Add("NoInventedSurface: " + r(Report.InventedSurfaceShare) + " of the result's area (" + Report.InventedTriangles + " triangles, area " + r(Report.InventedSurfaceArea)
                            + ") lies farther than " + r(tol) + " from every input as passed (the largest distance of a sample is " + r(Report.InventedSurfaceMaxDistance)
                            + "), more than MaxInventedSurfaceShare " + r(MaxInventedSurfaceShare) + ": the result contains surface that is on no input (" + repairs + ")");
                    }
                }
                if (failures.Count > fBefore)
                    failedVerificationChecks |= VerificationModes.NoInventedSurface;
            }
            if ((Verification & VerificationModes.RoundingVolume) != 0) {
                int fBefore = failures.Count;
                double before = Report.RoundingVolumeBefore, after = Report.RoundingVolumeAfter;
                double dV = Math.Abs(after - before);
                double rest = Math.Abs(after - before - roundingExplained);
                Report.VerificationMilliseconds += roundingMeasureMs;
                if (!roundingRan) {
                    Report.RoundingVolumeChange = 0;
                    text.Add("RoundingVolume: no rounding, change 0");
                } else {
                    double share = RoundingVolumeFloor();
                    double floor = share;
                    bool exceeds = RoundingVolumeExceeds(before, after, roundingExplained, MaxRoundingVolumeChange, floor, out Report.RoundingVolumeChange);
                    string basis = before == 0 ? "Before = 0, relative change " + r(Report.RoundingVolumeChange) : "relative change " + r(Report.RoundingVolumeChange);
                    text.Add("RoundingVolume: the rounding moved " + r(dV) + " of the volume " + r(before) + ", " + basis + " (limit " + r(MaxRoundingVolumeChange) + ", floor " + r(floor) + " of the inputs; " + roundingThinParts + " parts thinner than their rounding length changed by " + r(roundingExplained) + ", the rest by " + r(rest) + ")");
                    if (exceeds && (!IsFinite(before) || !IsFinite(after) || !IsFinite(dV) || !IsFinite(rest) || !IsFinite(roundingExplained) || !IsFinite(floor)))
                        failures.Add("RoundingVolume: the volume is not finite (before " + r(before) + ", after " + r(after) + ", floor " + r(floor) + "), so the change cannot be compared with MaxRoundingVolumeChange (coordinates whose volume overflows)");
                    else if (exceeds)
                        failures.Add("RoundingVolume: the rounding repair moved " + r(dV) + " of the volume " + r(before) + " (" + basis + "; the parts that are not thin moved " + r(rest) + "), more than MaxRoundingVolumeChange "
                            + r(MaxRoundingVolumeChange) + " and the floor " + r(floor));
                }
                if (failures.Count > fBefore)
                    failedVerificationChecks |= VerificationModes.RoundingVolume;
            }
            if ((Verification & VerificationModes.ExactQuantities) != 0) {
                int fBefore = failures.Count;
                Report.VerificationMilliseconds += exactQtyMeasureMs;
                if ((Verification & VerificationModes.RoundingVolume) == 0)
                    Report.VerificationMilliseconds += roundingMeasureMs;
                if (!exactQtyMeasured) {
                    if (Result.TriangleCount > 0)
                        failures.Add("ExactQuantities: exact boolean surface was not recorded for a non-empty result");
                    else
                        text.Add("ExactQuantities: no boolean surface, volume [0, 0], area [0, 0]");
                } else {
                    double vLo = Report.ExactVolumeMin, vHi = Report.ExactVolumeMax;
                    double aLo = Report.ExactAreaMin, aHi = Report.ExactAreaMax;
                    double floor = RoundingVolumeFloor();
                    double exactExplained = batchRootRoundingRemoved >= 0 ? batchRootRoundingExplained : roundingExplained;
                    double adjusted = exactRoundedVolume - exactExplained;
                    double dV = adjusted < vLo ? vLo - adjusted : (adjusted > vHi ? adjusted - vHi : 0.0);
                    double basis = Math.Max(Math.Abs(vLo), Math.Abs(vHi));
                    text.Add("ExactQuantities: exact volume [" + r(vLo) + ", " + r(vHi) + "], exact area [" + r(aLo) + ", " + r(aHi)
                        + "], rounded volume " + r(exactRoundedVolume) + ", distance to interval " + r(dV) + " (limit " + r(MaxRoundingVolumeChange) + ", floor " + r(floor) + ")");
                    if (!IsFinite(vLo) || !IsFinite(vHi) || !IsFinite(aLo) || !IsFinite(aHi) || !IsFinite(exactRoundedVolume) || !IsFinite(exactExplained) || !IsFinite(dV) || !IsFinite(floor))
                        failures.Add("ExactQuantities: exact or rounded quantity is not finite (volume [" + r(vLo) + ", " + r(vHi) + "], area [" + r(aLo) + ", " + r(aHi) + "], rounded " + r(exactRoundedVolume) + ")");
                    else if (!double.IsPositiveInfinity(MaxRoundingVolumeChange) && (basis > 0 ? dV > MaxRoundingVolumeChange * basis : dV > 0) && dV > floor)
                        failures.Add("ExactQuantities: rounded volume " + r(exactRoundedVolume) + " (adjusted " + r(adjusted) + ") differs from exact volume interval [" + r(vLo) + ", " + r(vHi)
                            + "] by " + r(dV) + ", more than MaxRoundingVolumeChange " + r(MaxRoundingVolumeChange) + " and floor " + r(floor));
                }
                if (failures.Count > fBefore)
                    failedVerificationChecks |= VerificationModes.ExactQuantities;
            }
            if ((Verification & VerificationModes.TopologyPreservation) != 0) {
                int fBefore = failures.Count;
                Report.VerificationMilliseconds += topoMeasureMs;
                if (!topoMeasured) {
                    if (Result.TriangleCount > 0)
                        failures.Add("TopologyPreservation: exact boolean surface was not recorded for a non-empty result");
                    else
                        text.Add("TopologyPreservation: no boolean surface (0 components, Euler 0)");
                } else {
                    text.Add("TopologyPreservation: exact (" + Report.ExactComponents + " comp, Euler " + Report.ExactEulerCharacteristic
                        + ") -> rounded (" + Report.RoundedComponents + " comp, Euler " + Report.RoundedEulerCharacteristic
                        + ") -> reduced (" + Report.ReducedComponents + " comp, Euler " + Report.ReducedEulerCharacteristic + ")");
                    string why;
                    int topoRemoved = batchRootRoundingRemoved >= 0 ? batchRootRoundingRemoved : Report.RoundingRemoved.Count;
                    if (!TopologyMatches(exactTopo, roundedTopo, topoRemoved, out why))
                        failures.Add("TopologyPreservation (exact -> rounded): " + why);
                    if (Report.RemovedThinSolids.Count > 0) {
                        int removedShells = 0;
                        foreach (SolidBooleanThinSolid s in Report.RemovedThinSolids)
                            removedShells += s.Shells;
                        if (!TopologyMatches(roundedTopo, preReduceTopo, removedShells, out why))
                            failures.Add("TopologyPreservation (rounded -> post-MinThickness): " + why);
                    }
                    if (!TopologyMatches(preReduceTopo, reducedTopo, 0, out why))
                        failures.Add("TopologyPreservation (pre-reduction -> reduced): " + why);
                }
                if (failures.Count > fBefore)
                    failedVerificationChecks |= VerificationModes.TopologyPreservation;
            }
            if ((Verification & VerificationModes.InputIntentGuard) != 0) {
                bool intentFail = false;
                if (Report.InputsWithWindingOutsideZeroOne.Count > 0) {
                    intentFail = true;
                    failures.Add("InputIntentGuard: closed input(s) [" + string.Join(", ", Report.InputsWithWindingOutsideZeroOne)
                        + "] have winding number outside {0, 1} (outward cavity wall or self-overlapping input)");
                }
                if (KindOf(Status, Result, Report, ThinInputs, Operation) == SolidBooleanResultKind.EmptyAfterRounding) {
                    intentFail = true;
                    failedIntentEmptyAfterRounding = true;
                    failures.Add("InputIntentGuard: result is EmptyAfterRounding (non-empty exact boolean result was emptied by rounding, thin-solid removal, or ThinInputs.TreatAsEmpty)");
                }
                if (intentFail)
                    failedVerificationChecks |= VerificationModes.InputIntentGuard;
                text.Add(intentFail ? "InputIntentGuard: refused" : "InputIntentGuard: ok");
            }
            if (Report.SheetExtensions.Exists(x => x.InResult) && (Verification & VerificationModes.NoInventedSurface) != 0) {
                double added = 0;
                foreach (SolidBooleanSheetExtension x in Report.SheetExtensions)
                    if (x.InResult)
                        added += x.AddedArea;
                text.Add("SheetExtension: the strip of the extended sheet(s) is a reference surface of NoInventedSurface; it adds " + r(added) + " of area inside the workpiece (Report.SheetExtensions)");
            }
            if (batchVerificationFailures != null && batchVerificationFailures.Count > 0) {
                failures.AddRange(batchVerificationFailures);
                text.Add("BatchUnion levels: " + batchVerificationFailures.Count + " verification mismatch(es)");
                foreach (string bf in batchVerificationFailures) {
                    if (bf.StartsWith("ExactQuantities", StringComparison.Ordinal))
                        failedVerificationChecks |= VerificationModes.ExactQuantities;
                    else if (bf.StartsWith("TopologyPreservation", StringComparison.Ordinal))
                        failedVerificationChecks |= VerificationModes.TopologyPreservation;
                }
            }
            step("Verification", -1, "Verification = " + Verification, string.Join("; ", text) + (failures.Count > 0 ? "; refused" : "; passed"));
            Report.VerificationMilliseconds += clock.ElapsedMilliseconds;
            if (failures.Count == 0) {
                Report.TotalMilliseconds = total.ElapsedMilliseconds;
                return true;
            }
            return fail(PipelineStatus.VerificationFailed, string.Join("; ", failures), total);
        }

        // ---- ExactQuantities (sound ExactInterval volume & area enclosure on exact E_s) ----

        struct ExactInterval3
        {
            public readonly ExactInterval X, Y, Z;
            public ExactInterval3(ExactInterval x, ExactInterval y, ExactInterval z) { X = x; Y = y; Z = z; }
            public static ExactInterval3 operator -(ExactInterval3 a, ExactInterval3 b) => new ExactInterval3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public ExactInterval3 Cross(ExactInterval3 b) => new ExactInterval3(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
            public ExactInterval Dot(ExactInterval3 b) => X * b.X + Y * b.Y + Z * b.Z;
        }

        // Power-of-two exponent S with 2^S >= x for strictly positive finite double x (so ScaleB(x, -S) lies in [0.5, 1) for normal x)
        internal static int CeilLog2(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int rawExp = (int)((bits >> 52) & 0x7FF);
            if (rawExp == 0) {
                // subnormal: scale up by 2^54 into the normal range
                double scaled = ExactPoint3.ScaleB(x, 54);
                int sExp = (int)((BitConverter.DoubleToInt64Bits(scaled) >> 52) & 0x7FF) - 1023;
                return sExp - 54 + 1;
            }
            return rawExp - 1023 + 1;
        }

        internal static int ClampExp(long exp) => exp < -4096 ? -4096 : (exp > 4096 ? 4096 : (int)exp);

        /// <summary>
        /// Signed volume of a mesh computed per connected component shifted to each component's first triangle-referenced vertex
        /// using (p - o) . ((q - p) x (r - p)) / 6. Ignores unreferenced vertices and avoids catastrophic cancellation on
        /// UTM / distant multi-component results.
        /// </summary>
        internal static double ComponentShiftedVolume(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return 0;
            var visited = new bool[mesh.MaxTriangleID];
            var queue = new Queue<int>();
            double total = 0;
            foreach (int seed in mesh.TriangleIndices()) {
                if (visited[seed]) continue;
                visited[seed] = true;
                queue.Enqueue(seed);
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(seed).a);
                double compV6 = 0;
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    Index3i tv = mesh.GetTriangle(t);
                    Vector3d p = mesh.GetVertex(tv.a), q = mesh.GetVertex(tv.b), r = mesh.GetVertex(tv.c);
                    compV6 += (p - o).Dot((q - p).Cross(r - p));
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k) {
                        int nt = nbrs[k];
                        if (nt != DMesh3.InvalidID && !visited[nt]) {
                            visited[nt] = true;
                            queue.Enqueue(nt);
                        }
                    }
                }
                total += compV6 / 6.0;
            }
            return total;
        }

        static bool isClosedMesh(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0)
                return false;
            foreach (int eid in m.EdgeIndices())
                if (m.GetEdgeT(eid).b == DMesh3.InvalidID)
                    return false;
            return true;
        }

        /// <summary>
        /// Computes sound double interval enclosures [volMin, volMax] and [areaMin, areaMax] of the exact unrounded surface E_s
        /// (op.Arrangement kept pieces, before rounding and before reduction), in caller input units. Arrangement grid points are
        /// already relative to arr.Center; for closed surfaces an additional local shift is applied (per component in the exact
        /// fallback). Input vertices use deterministic Approx ± ApproxError (zero BigInteger work); implicit seam vertices use
        /// deterministic ExactPoint3 enclosures so interval endpoints are independent of parallel thread schedules. Falls back to
        /// per-component exact BigInteger enclosures whenever any point overflows double range or relative width exceeds 1e-11.
        /// Serial, deterministic, scales bit-for-bit under exact 2^k coordinate scaling.
        /// </summary>
        internal static bool ComputeExactQuantities(ExactMeshBoolean op, out double volMin, out double volMax, out double areaMin, out double areaMax, bool forceExactFallback = false)
        {
            volMin = volMax = areaMin = areaMax = 0;
            ExactMeshArrangement arr = op != null ? op.Arrangement : null;
            bool[] keep = op != null ? op.CertificateKeep : null;
            bool[] flip = op != null ? op.CertificateFlip : null;
            if (arr == null || keep == null || flip == null || keep.Length != arr.Output.Count)
                return false;
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int firstKeptPoint = -1;
            for (int i = 0; i < output.Count; ++i)
                if (keep[i]) { firstKeptPoint = output[i].A; break; }
            if (firstKeptPoint < 0)
                return true;
            bool canShift = isClosedMesh(op.CertificateAssembled);
            if (!forceExactFallback && tryFastExactQuantities(arr, keep, flip, firstKeptPoint, canShift, out volMin, out volMax, out areaMin, out areaMax)) {
                double vMag = Math.Max(Math.Abs(volMin), Math.Abs(volMax));
                double aMag = Math.Max(Math.Abs(areaMin), Math.Abs(areaMax));
                bool tightV = IsFinite(volMin) && IsFinite(volMax) && (vMag == 0 ? (volMax - volMin) == 0 : (volMax - volMin) <= 1e-11 * vMag);
                bool tightA = IsFinite(areaMin) && IsFinite(areaMax) && (aMag == 0 ? (areaMax - areaMin) == 0 : (areaMax - areaMin) <= 1e-11 * aMag);
                if (tightV && tightA)
                    return true;
            }
            exactFallbackQuantities(arr, keep, flip, canShift, out volMin, out volMax, out areaMin, out areaMax);
            return true;
        }

        static bool tryFastExactQuantities(ExactMeshArrangement arr, bool[] keep, bool[] flip, int firstKeptPoint, bool canShift,
            out double volMin, out double volMax, out double areaMin, out double areaMax)
        {
            volMin = volMax = areaMin = areaMax = 0;
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            var exactImpl = new Dictionary<int, ExactPoint3>();
            double maxAbs = 0;
            for (int i = 0; i < output.Count; ++i) {
                if (!keep[i]) continue;
                var ot = output[i];
                for (int k = 0; k < 3; ++k) {
                    int id = k == 0 ? ot.A : k == 1 ? ot.B : ot.C;
                    if (arr.KindOf(id) == ExactMeshArrangement.PointKind.Input) {
                        Vector3d a = arr.Approx(id);
                        double err = arr.ApproxError(id);
                        if (!IsFinite(a.x) || !IsFinite(a.y) || !IsFinite(a.z) || !IsFinite(err) || err < 0)
                            return false;
                        // include err so maxAbs == 0 strictly implies exact (0,0,0) with zero error
                        double m = Math.Max(err, Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z))));
                        if (m > maxAbs) maxAbs = m;
                    } else {
                        ExactPoint3 ep;
                        if (!exactImpl.TryGetValue(id, out ep))
                            exactImpl[id] = ep = arr.Exact(id);
                        double dx = ExactPoint3.ToDouble(ep.X, ep.W, 0);
                        double dy = ExactPoint3.ToDouble(ep.Y, ep.W, 0);
                        double dz = ExactPoint3.ToDouble(ep.Z, ep.W, 0);
                        if (!IsFinite(dx) || !IsFinite(dy) || !IsFinite(dz))
                            return false;
                        double m = Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz)));
                        if (m == 0 && (!ep.X.IsZero || !ep.Y.IsZero || !ep.Z.IsZero))
                            return false; // sub-double non-zero rational: use exact fallback
                        if (m > maxAbs) maxAbs = m;
                    }
                }
            }
            if (maxAbs == 0)
                return true;
            int S = CeilLog2(maxAbs);
            Vector3d shift = Vector3d.Zero;
            if (canShift) {
                if (arr.KindOf(firstKeptPoint) == ExactMeshArrangement.PointKind.Input) {
                    Vector3d a0 = arr.Approx(firstKeptPoint);
                    shift = new Vector3d(ExactPoint3.ScaleB(a0.x, -S), ExactPoint3.ScaleB(a0.y, -S), ExactPoint3.ScaleB(a0.z, -S));
                } else {
                    ExactPoint3 ep0 = exactImpl[firstKeptPoint];
                    shift = new Vector3d(ExactPoint3.ToDouble(ep0.X, ep0.W, -S), ExactPoint3.ToDouble(ep0.Y, ep0.W, -S), ExactPoint3.ToDouble(ep0.Z, ep0.W, -S));
                }
            }
            var cache = new ExactInterval3[arr.PointCount];
            var hasCache = new bool[arr.PointCount];
            ExactInterval v6 = ExactInterval.Of(0), a2 = ExactInterval.Of(0);
            for (int i = 0; i < output.Count; ++i) {
                if (!keep[i]) continue;
                var ot = output[i];
                int i0 = ot.A, i1 = flip[i] ? ot.C : ot.B, i2 = flip[i] ? ot.B : ot.C;
                if (!hasCache[i0]) { cache[i0] = makeFastInterval3(arr, exactImpl, i0, S, canShift, shift); hasCache[i0] = true; }
                if (!hasCache[i1]) { cache[i1] = makeFastInterval3(arr, exactImpl, i1, S, canShift, shift); hasCache[i1] = true; }
                if (!hasCache[i2]) { cache[i2] = makeFastInterval3(arr, exactImpl, i2, S, canShift, shift); hasCache[i2] = true; }
                ExactInterval3 p0 = cache[i0], p1 = cache[i1], p2 = cache[i2];
                ExactInterval3 cross = (p1 - p0).Cross(p2 - p0);
                v6 = v6 + p0.Dot(cross);
                a2 = a2 + ExactInterval.Sqrt(ExactInterval.Square(cross.X) + ExactInterval.Square(cross.Y) + ExactInterval.Square(cross.Z));
            }
            ExactInterval vol = BooleanVolumeGradient.scale(v6 / ExactInterval.Of(6.0), ClampExp(3L * ((long)S + arr.ScaleExp)));
            ExactInterval area = BooleanVolumeGradient.scale(a2 * ExactInterval.Of(0.5), ClampExp(2L * ((long)S + arr.ScaleExp)));
            volMin = vol.Lo;
            volMax = vol.Hi;
            areaMin = Math.Max(0.0, area.Lo);
            areaMax = area.Hi;
            return true;
        }

        static ExactInterval3 makeFastInterval3(ExactMeshArrangement arr, Dictionary<int, ExactPoint3> exactImpl, int id, int S, bool canShift, Vector3d shift)
        {
            ExactInterval sx, sy, sz;
            ExactPoint3 ep;
            if (exactImpl.TryGetValue(id, out ep)) {
                sx = BooleanVolumeGradient.enclose(ep.X, ep.W, -S);
                sy = BooleanVolumeGradient.enclose(ep.Y, ep.W, -S);
                sz = BooleanVolumeGradient.enclose(ep.Z, ep.W, -S);
            } else {
                Vector3d a = arr.Approx(id);
                double err = arr.ApproxError(id);
                sx = BooleanVolumeGradient.scale(ExactInterval.Of(a.x), -S);
                sy = BooleanVolumeGradient.scale(ExactInterval.Of(a.y), -S);
                sz = BooleanVolumeGradient.scale(ExactInterval.Of(a.z), -S);
                if (err > 0) {
                    ExactInterval se = BooleanVolumeGradient.scale(ExactInterval.Of(err), -S);
                    ExactInterval eIv = new ExactInterval(-se.Hi, se.Hi);
                    sx = sx + eIv; sy = sy + eIv; sz = sz + eIv;
                }
            }
            if (canShift) {
                sx = sx - ExactInterval.Of(shift.x);
                sy = sy - ExactInterval.Of(shift.y);
                sz = sz - ExactInterval.Of(shift.z);
            }
            return new ExactInterval3(sx, sy, sz);
        }

        static int ufFind(int[] parent, int x)
        {
            while (parent[x] != x) x = parent[x] = parent[parent[x]];
            return x;
        }

        static void ufUnion(int[] parent, int a, int b)
        {
            a = ufFind(parent, a); b = ufFind(parent, b);
            if (a < b) parent[b] = a;
            else if (b < a) parent[a] = b;
        }

        static void exactFallbackQuantities(ExactMeshArrangement arr, bool[] keep, bool[] flip, bool canShift,
            out double volMin, out double volMax, out double areaMin, out double areaMax)
        {
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            // Group kept pieces by shared arrangement points so distant disconnected closed components each get their own exact local origin
            var parent = new int[arr.PointCount];
            for (int p = 0; p < parent.Length; ++p) parent[p] = p;
            if (canShift) {
                for (int i = 0; i < output.Count; ++i) {
                    if (!keep[i]) continue;
                    var ot = output[i];
                    ufUnion(parent, ot.A, ot.B);
                    ufUnion(parent, ot.A, ot.C);
                }
            }
            var compIndices = new Dictionary<int, List<int>>();
            var compOrder = new List<int>();
            for (int i = 0; i < output.Count; ++i) {
                if (!keep[i]) continue;
                int root = canShift ? ufFind(parent, output[i].A) : 0;
                List<int> list;
                if (!compIndices.TryGetValue(root, out list)) {
                    compIndices[root] = list = new List<int>();
                    compOrder.Add(root);
                }
                list.Add(i);
            }
            var exactPts = new Dictionary<int, ExactPoint3>();
            Func<int, ExactPoint3> getExact = id => {
                ExactPoint3 p;
                if (!exactPts.TryGetValue(id, out p))
                    exactPts[id] = p = arr.Exact(id);
                return p;
            };
            ExactPoint3 zeroPt = ExactPoint3.FromInteger(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero);
            ExactInterval totalVol = ExactInterval.Of(0), totalArea = ExactInterval.Of(0);
            for (int c = 0; c < compOrder.Count; ++c) {
                List<int> tris = compIndices[compOrder[c]];
                ExactPoint3 origin = canShift ? getExact(output[tris[0]].A) : zeroPt;
                long top = long.MinValue;
                for (int ti = 0; ti < tris.Count; ++ti) {
                    var ot = output[tris[ti]];
                    for (int k = 0; k < 3; ++k) {
                        ExactPoint3 p = getExact(k == 0 ? ot.A : k == 1 ? ot.B : ot.C);
                        BigInteger dx = p.X * origin.W - origin.X * p.W;
                        BigInteger dy = p.Y * origin.W - origin.Y * p.W;
                        BigInteger dz = p.Z * origin.W - origin.Z * p.W;
                        if (!dx.IsZero || !dy.IsZero || !dz.IsZero) {
                            long mag = Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dx)),
                                Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dy)), ExactPoint3.BitLength(BigInteger.Abs(dz))))
                                - ExactPoint3.BitLength(BigInteger.Abs(p.W * origin.W)) + 1;
                            if (mag > top) top = mag;
                        }
                    }
                }
                if (top == long.MinValue)
                    continue;
                int S = (int)Math.Max(int.MinValue / 4, Math.Min(int.MaxValue / 4, top));
                var cache = new Dictionary<int, ExactInterval3>();
                Func<int, ExactInterval3> getPt = id => {
                    ExactInterval3 iv;
                    if (cache.TryGetValue(id, out iv)) return iv;
                    ExactPoint3 p = getExact(id);
                    BigInteger den = p.W * origin.W;
                    iv = new ExactInterval3(
                        BooleanVolumeGradient.enclose(p.X * origin.W - origin.X * p.W, den, -S),
                        BooleanVolumeGradient.enclose(p.Y * origin.W - origin.Y * p.W, den, -S),
                        BooleanVolumeGradient.enclose(p.Z * origin.W - origin.Z * p.W, den, -S));
                    cache[id] = iv;
                    return iv;
                };
                ExactInterval v6 = ExactInterval.Of(0), a2 = ExactInterval.Of(0);
                for (int ti = 0; ti < tris.Count; ++ti) {
                    int i = tris[ti];
                    var ot = output[i];
                    ExactInterval3 p0 = getPt(ot.A);
                    ExactInterval3 p1 = getPt(flip[i] ? ot.C : ot.B);
                    ExactInterval3 p2 = getPt(flip[i] ? ot.B : ot.C);
                    ExactInterval3 cross = (p1 - p0).Cross(p2 - p0);
                    v6 = v6 + p0.Dot(cross);
                    a2 = a2 + ExactInterval.Sqrt(ExactInterval.Square(cross.X) + ExactInterval.Square(cross.Y) + ExactInterval.Square(cross.Z));
                }
                totalVol = totalVol + BooleanVolumeGradient.scale(v6 / ExactInterval.Of(6.0), ClampExp(3L * ((long)S + arr.ScaleExp)));
                totalArea = totalArea + BooleanVolumeGradient.scale(a2 * ExactInterval.Of(0.5), ClampExp(2L * ((long)S + arr.ScaleExp)));
            }
            volMin = totalVol.Lo;
            volMax = totalVol.Hi;
            areaMin = Math.Max(0.0, totalArea.Lo);
            areaMax = totalArea.Hi;
        }

        // ---- TopologyPreservation (components, Euler characteristic V - E + F, per-component exact VolumeSign) ----

        internal struct TopologyComponent : IComparable<TopologyComponent>
        {
            public int Vertices, Edges, Triangles, Euler, VolumeSign;
            public bool Closed;

            public int CompareTo(TopologyComponent other)
            {
                int c = Closed.CompareTo(other.Closed); if (c != 0) return c;
                c = Euler.CompareTo(other.Euler); if (c != 0) return c;
                return VolumeSign.CompareTo(other.VolumeSign);
            }
        }

        internal struct TopologySnapshot
        {
            public int Components, Euler;
            public TopologyComponent[] Parts;
        }

        /// <summary>
        /// Connected components (triangle edge adjacency), per-component Euler characteristic (V - E + F), closedness, and
        /// exact VolumeSign (ExactPredicates.VolumeSign). Serial and deterministic.
        /// </summary>
        internal static TopologySnapshot MeasureTopology(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return new TopologySnapshot { Components = 0, Euler = 0, Parts = new TopologyComponent[0] };
            var visited = new bool[mesh.MaxTriangleID];
            var vertStamp = new int[mesh.MaxVertexID];
            var vertLocal = new int[mesh.MaxVertexID];
            var edgeStamp = new int[mesh.MaxEdgeID];
            var queue = new Queue<int>();
            var compTris = new List<int>();
            var compVerts = new List<int>();
            var parts = new List<TopologyComponent>();
            int totalEuler = 0, stamp = 0;
            foreach (int seed in mesh.TriangleIndices()) {
                if (visited[seed]) continue;
                stamp++;
                visited[seed] = true;
                queue.Enqueue(seed);
                compTris.Clear();
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    compTris.Add(t);
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k) {
                        int nt = nbrs[k];
                        if (nt != DMesh3.InvalidID && !visited[nt]) {
                            visited[nt] = true;
                            queue.Enqueue(nt);
                        }
                    }
                }
                compVerts.Clear();
                int edgeCount = 0;
                bool closed = true;
                bool allFinite = true;
                var corners = new int[3 * compTris.Count];
                for (int i = 0; i < compTris.Count; ++i) {
                    int t = compTris[i];
                    Index3i tv = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k) {
                        int v = tv[k];
                        if (vertStamp[v] != stamp) {
                            vertStamp[v] = stamp;
                            vertLocal[v] = compVerts.Count;
                            compVerts.Add(v);
                            Vector3d p = mesh.GetVertex(v);
                            if (!IsFinite(p.x) || !IsFinite(p.y) || !IsFinite(p.z))
                                allFinite = false;
                        }
                        corners[3 * i + k] = vertLocal[v];
                    }
                    Index3i te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int eid = te[k];
                        if (edgeStamp[eid] != stamp) {
                            edgeStamp[eid] = stamp;
                            edgeCount++;
                            if (mesh.GetEdgeT(eid).b == DMesh3.InvalidID)
                                closed = false;
                        }
                    }
                }
                int volSign = 0;
                if (closed && allFinite) {
                    var xyz = new double[3 * compVerts.Count];
                    for (int i = 0; i < compVerts.Count; ++i) {
                        Vector3d p = mesh.GetVertex(compVerts[i]);
                        int o = 3 * i;
                        xyz[o] = p.x; xyz[o + 1] = p.y; xyz[o + 2] = p.z;
                    }
                    volSign = ExactPredicates.VolumeSign(xyz, corners);
                }
                int euler = compVerts.Count - edgeCount + compTris.Count;
                totalEuler += euler;
                parts.Add(new TopologyComponent {
                    Vertices = compVerts.Count, Edges = edgeCount, Triangles = compTris.Count,
                    Euler = euler, VolumeSign = volSign, Closed = closed
                });
            }
            return new TopologySnapshot { Components = parts.Count, Euler = totalEuler, Parts = parts.ToArray() };
        }

        /// <summary>
        /// Checks whether topology snapshot <paramref name="after"/> preserves <paramref name="before"/> up to
        /// <paramref name="allowedRemoved"/> documented removed components: exact component count, Euler characteristic,
        /// closedness, and per-component exact VolumeSign multiset (or sub-multiset when allowedRemoved > 0).
        /// </summary>
        internal static bool TopologyMatches(TopologySnapshot before, TopologySnapshot after, int allowedRemoved, out string reason)
        {
            reason = "";
            int expectedCount = before.Components - allowedRemoved;
            if (after.Components != expectedCount) {
                reason = "component count changed from " + before.Components + " to " + after.Components
                    + (allowedRemoved > 0 ? " (expected " + expectedCount + " after " + allowedRemoved + " documented removal(s))" : "");
                return false;
            }
            if (allowedRemoved == 0 && before.Euler != after.Euler) {
                reason = "Euler characteristic changed from " + before.Euler + " to " + after.Euler;
                return false;
            }
            var bSorted = before.Parts != null ? (TopologyComponent[])before.Parts.Clone() : new TopologyComponent[0];
            var aSorted = after.Parts != null ? (TopologyComponent[])after.Parts.Clone() : new TopologyComponent[0];
            Array.Sort(bSorted);
            Array.Sort(aSorted);
            if (allowedRemoved == 0) {
                for (int i = 0; i < bSorted.Length; ++i) {
                    if (bSorted[i].CompareTo(aSorted[i]) != 0) {
                        reason = "component topology changed: expected (closed=" + bSorted[i].Closed + ", Euler=" + bSorted[i].Euler
                            + ", volumeSign=" + bSorted[i].VolumeSign + "), got (closed=" + aSorted[i].Closed + ", Euler=" + aSorted[i].Euler
                            + ", volumeSign=" + aSorted[i].VolumeSign + ")";
                        return false;
                    }
                }
                return true;
            }
            // sub-multiset check: every surviving component in aSorted must match an unmatched component in bSorted
            int bi = 0;
            for (int ai = 0; ai < aSorted.Length; ++ai) {
                while (bi < bSorted.Length && bSorted[bi].CompareTo(aSorted[ai]) < 0)
                    bi++;
                if (bi >= bSorted.Length || bSorted[bi].CompareTo(aSorted[ai]) != 0) {
                    reason = "surviving component (closed=" + aSorted[ai].Closed + ", Euler=" + aSorted[ai].Euler
                        + ", volumeSign=" + aSorted[ai].VolumeSign + ") does not match any pre-removal component";
                    return false;
                }
                bi++;
            }
            return true;
        }

        /// <summary>
        /// The change of the volume that the rounding may make legitimately, part by part: the signed sum, over the closed components of the mesh as the
        /// rounding repair found it (MeshRoundingRepair.RecordComponents) that are thin before AND after, of (volume after - volume before). A part is thin
        /// when 2 |volume| / area is at most its own rounding length ell = max(MaxDisplacement x the diagonal of the part, InventedSurfaceUlps ulp(its largest
        /// coordinate)): the length that the repair's bound would have if the part were alone, so what is said of a part does not depend on the other parts. A
        /// rounding that moves every vertex by at most ell changes the volume of a component of area A by at most ell A, so such a part may lose or gain all of
        /// its volume legitimately: a slab that the repair removes (volume after 0; thin before) or that it moves. The parts of the mesh after are matched to
        /// the parts before by their vertices (the repair adds no vertex and edits within a component); a part after that names no single part before, or is
        /// open, or a mesh that is not the repair's: nothing is taken out (0), so the answer errs towards refusing. A part that is thicker than its length is
        /// never taken out, whatever the thin ones do. Serial, in the order of the components: the same on every run, every term scales by a power of two
        /// exactly. parts: how many parts were taken out
        /// </summary>
        internal static double RoundingVolumeThinChangeOf(MeshRoundingRepair rounding, DMesh3 mesh, out int parts)
        {
            parts = 0;
            List<MeshRoundingRepair.ComponentRecord> before = rounding.ComponentsBefore;
            int[] map = rounding.ComponentOfVertexBefore;
            if (before == null || map == null || !ReferenceEquals(rounding.Mesh, mesh))
                return 0;
            var afterVolume = new double[before.Count];
            var afterArea = new double[before.Count];
            var seen = new HashSet<int>();
            var stack = new Stack<int>();
            foreach (int first in mesh.TriangleIndices()) {
                if (seen.Contains(first))
                    continue;
                // (a component by shared edges; its volume about its first vertex, which keeps a thin one far from the origin well conditioned)
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(first).a);
                double v6 = 0, a2 = 0;
                bool closed = true;
                int found = -1;
                seen.Add(first);
                stack.Push(first);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    Index3i tv = mesh.GetTriangle(t);
                    Vector3d p = mesh.GetVertex(tv.a) - o, q = mesh.GetVertex(tv.b) - o, w = mesh.GetVertex(tv.c) - o;
                    v6 += p.Dot(q.Cross(w));
                    a2 += (q - p).Cross(w - p).Length;
                    for (int k = 0; k < 3; ++k) {
                        int b = tv[k] < map.Length ? map[tv[k]] : -1;
                        if (b == -2)
                            continue;
                        if (b == -1 || (found >= 0 && b != found))
                            return 0;
                        found = b;
                    }
                    Index3i nb = mesh.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k) {
                        int n = nb[k];
                        if (n == DMesh3.InvalidID)
                            closed = false;
                        else if (seen.Add(n))
                            stack.Push(n);
                    }
                }
                if (!closed || found < 0)
                    return 0;
                afterVolume[found] += v6 / 6;
                afterArea[found] += a2 / 2;
            }
            double explained = 0;
            for (int j = 0; j < before.Count; ++j) {
                MeshRoundingRepair.ComponentRecord b = before[j];
                double ell = Math.Max(rounding.MaxDisplacement * b.Diagonal, InventedSurfaceUlps * ulpOf(b.Largest));
                if (!b.Closed || !(b.Area > 0) || !(ell > 0) || double.IsInfinity(ell))
                    continue;
                bool thinBefore = 2 * Math.Abs(b.Volume) <= ell * b.Area;
                bool thinAfter = afterArea[j] == 0 || 2 * Math.Abs(afterVolume[j]) <= ell * afterArea[j];
                if (thinBefore && thinAfter) {
                    explained += afterVolume[j] - b.Volume;
                    ++parts;
                }
            }
            return explained;
        }

        // the smallest dV of RoundingVolume that can fail (RoundingVolumeFloorOf) for the inputs as passed: whether an input is closed is asked of the input
        // itself, not of the snapped copy that the check of a run with a grid saw
        double RoundingVolumeFloor()
        {
            return RoundingVolumeFloorOf(Inputs, i => ExactMeshBoolean.IsWindingClosed(Inputs[i]));
        }

        /// <summary>
        /// The floor of RoundingVolume: RoundingVolumeFloorShare of the smallest |volume| of the inputs that closed(i) calls closed (a closed input of
        /// volume 0, a sheet given twice, has no volume to take a share of and is skipped); without such an input RoundingVolumeFloorDiagonal of the
        /// cubed diagonal of the box of all inputs. Sizes and volumes are those of the vertices that triangles use (a vertex that no triangle uses is
        /// not part of the input)
        /// </summary>
        internal static double RoundingVolumeFloorOf(IList<DMesh3> inputs, Func<int, bool> closed)
        {
            double smallest = double.MaxValue;
            var all = AxisAlignedBox3d.Empty;
            for (int i = 0; i < inputs.Count; ++i) {
                DMesh3 m = inputs[i];
                if (m.TriangleCount == 0)
                    continue;
                var box = AxisAlignedBox3d.Empty;
                foreach (Vector3d p in UsedVertices(m))
                    box.Contain(p);
                all.Contain(box);
                if (!closed(i))
                    continue;
                // (volume and area relative to the centre of the used vertices' box)
                Vector3d o = box.Center;
                double v6 = 0, a2 = 0;
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d p = m.GetVertex(tv.a), q = m.GetVertex(tv.b), s = m.GetVertex(tv.c);
                    v6 += (p - o).Dot((q - o).Cross(s - o));
                    a2 += (q - p).Cross(s - p).Length;
                }
                double v = v6 / 6, a = a2 / 2;
                if (Math.Abs(v) <= 1e-13 * a * box.MaxDim)
                    continue;
                smallest = Math.Min(smallest, Math.Abs(v));
            }
            if (smallest < double.MaxValue)
                return RoundingVolumeFloorShare * smallest;
            double diag = all.Max.x >= all.Min.x ? all.DiagonalLength : 0;
            return RoundingVolumeFloorDiagonal * diag * diag * diag;
        }

        // tests: called with the triangle count of each mesh whose self-intersections the repair check computes (the copy, then the input)
        internal Action<int> RepairCheckObserverForTests;
    }
}
