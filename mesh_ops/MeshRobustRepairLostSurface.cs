using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // RepairLostSurface (#3248): further attempts for a result that is clean but lost surface of the input, and the comparison that picks one
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// opt-in (default false): where a successful Apply() lost surface of the input (ResultLosses, measured as with MarkLostSurface, which this option includes), two more attempts are made and
        /// the best result is taken: the exact result without the volume checks, and the alpha wrap of the input as given instead of its repaired copy (which can lack triangles already), with alpha x2 and x4
        /// where the wrap leaves out more than 5 % of the solid. An attempt replaces the result only if it is clean, loses at most half as much surface, and is not worse by more than
        /// 1 point in the solid that is missing, the empty space that is filled, the inner walls that are buried in the solid (a room, a bore), and the surface that is added,
        /// and if everything that the result has right stays where it is (within 3 alphas), solid behind and empty in front. Not seen: holes narrower than alpha in a plate
        /// thinner than about 1 % of the diagonal; and, where triangles are turned both ways, an emptied small part that the input holds twice and a filled hollow in a small part. Otherwise the result stays as it is, bit for bit, as does every result
        /// that lost nothing and every failed one. LostSurfaceAttempt says what was taken; ResultPath, ResultLosses and the shares describe the result in Mesh. Costs one to three times the time of the
        /// repair again, for the marked results only. A wrap has many more triangles than an exact result and closes gaps narrower than alpha (Losses.NarrowSpace)
        /// </summary>
        public bool RepairLostSurface = false;
        /// <summary> the attempt of RepairLostSurface that gave the result </summary>
        public enum LostSurfaceAttempts
        {
            /// <summary> none: the option is off, nothing was lost, or no attempt was better </summary>
            None,
            /// <summary> the repaired or exactly resolved mesh, without the volume checks </summary>
            WithoutVolumeCheck,
            /// <summary> the alpha wrap of the input as given </summary>
            WrapOfInput
        }
        /// <summary> RepairLostSurface: the attempt that gave the result in Mesh </summary>
        public LostSurfaceAttempts LostSurfaceAttempt { get; private set; }

        bool marks_lost_surface { get { return MarkLostSurface || RepairLostSurface || WrapInput == InputWraps.SurfaceFilesAndFailures; } }
        // the last question to a success (MaxLostSurfaceShare), in the working frame
        bool lost_too_much(DMesh3 given)
        {
            // (what is gone is part of what is lost, and most results lost nothing. The share of the file can be far smaller than that of what one sees of it)
            if (!(LostSurfaceShare > Math.Min(MaxLostSurfaceShare, LostSurfaceMarkShare)) || MaxLostSurfaceShare >= 1 || CancelF())
                return false;
            double share = gone_share(given, stage_term());
            end_phase("gone_surface");
            if (double.IsNaN(share))
                return false;
            GoneSurfaceShare = share;
            if (!(GoneSurfaceShare > MaxLostSurfaceShare))
                return false;
            ResultReason = SurfaceLost;
            return true;
        }
        // what of the input's surface is gone in Mesh; NaN for a cancel. term: stage_term of the step that made it
        double gone_share(DMesh3 given, double term)
        {
            double tol = Math.Max(GoneSurfaceTolerance * MeshRepairMetrics.LargestPartDiagonal(given), 0.5 * term);     // (a cell of the grid)
            // (the grid step asks for its result (refused_anyway), and the last question mostly for the same one, in copies)
            int stamp = Mesh.ShapeTimestamp;
            if (goneAsked != null && DisableApplyCacheOnThisThread == false && goneAsked.Term == term && goneAsked.Result.ShapeTimestamp == goneAsked.Stamp && goneAsked.Given.ShapeTimestamp == goneAsked.GivenStamp && same_triangles(goneAsked.Result, Mesh) && same_triangles(goneAsked.Given, given)) {
                GoneSharesReused++;
                return goneAsked.Share;
            }
            MeshRobustRepairLostArea.Report rep = MeshRobustRepairLostArea.Measure(without_copies(given), Mesh, tol, true, CancelF, true, Math.Max(tol, term), farthest: false, resultTree: kept_tree(Mesh));
            if (rep == null)
                return double.NaN;
            // (surface deep in the result's solid, eg a body inside another one, is no part of what one sees)
            double gone = rep.LostOutsideArea - rep.MovedArea, buried = rep.LostArea - rep.LostOutsideArea;
            double share = gone > 0 ? gone / (rep.InputArea - buried) : 0;
            goneAsked = new GoneAsked() { Given = given, Result = Mesh, Stamp = stamp, GivenStamp = given.ShapeTimestamp, Term = term, Share = share };
            return share;
        }

        sealed class GoneAsked
        {
            public DMesh3 Given, Result;
            public int Stamp, GivenStamp;
            public double Term, Share;
        }
        GoneAsked goneAsked;
        /// <summary> (tests) how often the share of the grid step was the answer to the last question too; counts over all Apply() </summary>
        internal int GoneSharesReused;

        // (positions and the order of the triangles)
        internal static bool same_triangles(DMesh3 a, DMesh3 b)
        {
            if (ReferenceEquals(a, b))
                return true;
            if (a.TriangleCount != b.TriangleCount || a.MaxTriangleID != b.MaxTriangleID)
                return false;
            Vector3d a0 = Vector3d.Zero, a1 = a0, a2 = a0, b0 = a0, b1 = a0, b2 = a0;
            foreach (int t in a.TriangleIndices()) {
                if (b.IsTriangle(t) == false)
                    return false;
                a.GetTriVertices(t, ref a0, ref a1, ref a2);
                b.GetTriVertices(t, ref b0, ref b1, ref b2);
                if (a0 != b0 || a1 != b1 || a2 != b2)
                    return false;
            }
            return true;
        }

        // each place once: files hold sheets with both sides, and whole bodies several times. Triangles with the same three corners, in any order; m itself if there are none
        static DMesh3 without_copies(DMesh3 m)
        {
            var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            var copies = new List<int>();
            var c = new Vector3d[3];
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref c[0], ref c[1], ref c[2]);
                Array.Sort(c);
                // (+ 0: no -0, whose hash code differs)
                if (seen.Add((c[0] + Vector3d.Zero, c[1] + Vector3d.Zero, c[2] + Vector3d.Zero)) == false)
                    copies.Add(t);
            }
            if (copies.Count == 0)
                return m;
            var once = new DMesh3(m);
            foreach (int t in copies)
                once.RemoveTriangle(t, false);
            return once;
        }
        // an attempt of RepairLostSurface: the stages up to the exact resolve only
        bool stopBeforeSolidify;
        // surface that the first result has right may lie this many alphas from the attempt's (a wrap rounds inner corners by up to one)
        internal const double KeptAlphas = 3;
        // Losses.NarrowSpace: the depth inside the solid from which on surface counts, as a share of the diagonal (more than the offset of the wrap)
        internal const double NarrowTolerance = 0.002;

        // how far a result is from the input, each a share (0 to 1)
        internal struct ShapeLoss
        {
            public double LostSurface, BuriedSurface, MissingSolid, FilledSpace, AddedSurface;
            public double Sum { get { return LostSurface + BuriedSurface + MissingSolid + FilledSpace + AddedSurface; } }
            // at most half the lost surface, also with what is buried in the solid counted as lost, nothing else worse by more than the noise of the samples
            public bool Improves(ShapeLoss than)
            {
                return LostSurface <= 0.5 * than.LostSurface && LostSurface + BuriedSurface <= 0.5 * (than.LostSurface + than.BuriedSurface)
                    && BuriedSurface <= than.BuriedSurface + MaxWorse && MissingSolid <= than.MissingSolid + MaxWorse
                    && FilledSpace <= than.FilledSpace + MaxWorse && AddedSurface <= than.AddedSurface + MaxWorse;
            }
            // improves today's result, and more than the best attempt so far
            public bool Wins(ShapeLoss today, ShapeLoss? best)
            {
                return Improves(today) && (best == null || Sum < best.Value.Sum);
            }
            const double MaxWorse = 0.01;
        }

        // the attempt of ResolveLostParts: an accepted exact result that lost surface is compared with the resolve by the nonzero rule, as with ResolveOpenInputs
        bool resolvesLostParts;

        // after a successful apply_reported, in the working frame. given, the input of that run, is used up
        void resolve_lost_parts(DMesh3 given)
        {
            if ((ResultLosses & Losses.OuterSurface) == 0 || ResultPath != ResultPaths.ExactResolve || ResolveOpenInputs || MinVolumeIoU <= 0 || CancelF())
                return;
            end_phase("loss");      // (what the first run has not booked, eg its second reading)
            // (the first result is that of the input without mistaken copies of triangles, apply_readings, and was measured against it)
            int dropped = FullReading || plainReadingOnly || KeepRepeatsForTests ? 0 : MeshRobustRepairRepeats.DropMistakes(given);
            MeshRobustRepair c = cluster_instance(new DMesh3(given));
            // (the reading of the result that it is to replace, and not the other one after it)
            c.FullReading = FullReading || UsedFullReading;
            c.plainReadingOnly = c.FullReading == false;
            c.resolvesLostParts = true;
            c.phase_timer.Start();
            bool ok = c.apply_reported();
            c.UsedFullReading = UsedFullReading;
            c.RepeatedTrianglesDropped += dropped;
            if (ok && c.ResolvedOpenInput && CancelF() == false) {
                c.mark_lost_surface(given, c.Mesh);
                // (resolve_with_more_surface has asked nearly the same of the share; here it is that of the whole report. Lost surface alone does not see a hollow that is filled)
                if (CancelF() == false && c.LostSurfaceShare <= 0.5 * LostSurfaceShare
                        && MeshRobustRepairPartSigns.FillsAHollowOfATurnedLobe(given, c.Mesh, CancelF) == false && CancelF() == false) {
                    take_attempt(c);
                    ResolvedOpenInput = true;
                    ExactResolveReason = c.ExactResolveReason;
                    ExactResolveRounding = c.ExactResolveRounding;
                    SeparatedRounding = c.SeparatedRounding;
                    ExactResolveRoundsUsed = c.ExactResolveRoundsUsed;
                    ExactResolveSelfIntersections = c.ExactResolveSelfIntersections;
                    ExactRoundingEdits = c.ExactRoundingEdits;
                    TopologyChanged = c.TopologyChanged;
                    GenusBefore = c.GenusBefore;
                    GenusAfter = c.GenusAfter;
                    HollowSpacesPutBack = c.HollowSpacesPutBack;
                    RepairVolumeIoU = c.RepairVolumeIoU;
                    if (measures_volume)
                        measure_result_volume(OrientedReference(given) ?? given, Mesh);
                    if (MeasureLostArea) {
                        LostTriangleIds.Clear();
                        measure_lost_area(given, Mesh);
                    }
                }
            }
            end_phase("lost_parts_resolve");
        }

        // after a success of apply_reported or its completion, in the working frame. false if cancelled
        bool repair_lost_surface(DMesh3 given)
        {
            if (ResultLosses == Losses.None)
                return true;
            DMesh3 reference = OrientedReference(given) ?? given;
            var space = MeshRobustRepairFilledSpace.Of(given, reference);
            ShapeLoss best;
            if (shape_loss(given, reference, space, Mesh, LostSurfaceShare, out best) == false)
                return false;
            ShapeLoss today = best;
            var kept = new MeshRobustRepairKeptSurface(space, Mesh, KeptAlphas / WrapRelativeAlpha);
            MeshRobustRepair taken = null;
            LostSurfaceAttempts attempt = LostSurfaceAttempts.None;
            for (int i = 0; i < 2; ++i) {
                MeshRobustRepair c = i == 0 ? without_volume_check(given) : wrap_of_input(given, reference);
                if (CancelF())
                    return false;
                if (c == null || not_clean_reason(c.Mesh, CheckSelfIntersections) != "")
                    continue;
                c.mark_lost_surface(given, c.Mesh);
                if (CancelF())
                    return false;
                ShapeLoss loss;
                // (the surface first: the other measures only where it can be taken)
                if (!(c.LostSurfaceShare <= 0.5 * today.LostSurface))
                    continue;
                if (shape_loss(given, reference, space, c.Mesh, c.LostSurfaceShare, out loss) == false)
                    return false;
                if (loss.Wins(today, taken == null ? (ShapeLoss?)null : best) && kept.Keeps(c.Mesh)) {
                    best = loss;
                    taken = c;
                    attempt = i == 0 ? LostSurfaceAttempts.WithoutVolumeCheck : LostSurfaceAttempts.WrapOfInput;
                }
            }
            end_phase("lost_surface.attempts");
            if (taken == null)
                return true;
            take_attempt(taken);
            LostSurfaceAttempt = attempt;
            if (space.BuriedShare(Mesh, NarrowTolerance) > LostSurfaceMarkShare)
                ResultLosses |= Losses.NarrowSpace;
            if (measures_volume)
                measure_result_volume(reference, Mesh);
            if (MeasureLostArea) {
                LostTriangleIds.Clear();
                if (measure_lost_area(given, Mesh) == false)
                    return false;
            }
            end_phase("lost_surface.taken");
            return true;
        }

        MeshRobustRepair without_volume_check(DMesh3 given)
        {
            if (ExactResolve == false || MinVolumeIoU <= 0)
                return null;
            // (a resolve that failed before its volume was compared fails again, and an attempt that finds no result is the slowest)
            if (UsedExactResolve == false && ResultPath != ResultPaths.Repair && ExactResolveReason != "" && refused_by_volume(ExactResolveReason) == false)
                return null;
            MeshRobustRepair c = cluster_instance(new DMesh3(given));
            c.FullReading = FullReading || UsedFullReading;     // (as the result that it is to replace)
            c.MinVolumeIoU = 0;
            c.AlphaWrapFallback = false;
            c.stopBeforeSolidify = true;
            c.phase_timer.Start();
            bool ok = c.apply_reported();
            c.UsedFullReading = UsedFullReading;
            return ok ? c : null;
        }

        internal static bool refused_by_volume(string exactReason)
        {
            return exactReason.Contains(VolumeDiffers) || exactReason.Contains(PartsLost) || exactReason.Contains(PartsLostFarReason);
        }

        MeshRobustRepair wrap_of_input(DMesh3 given, DMesh3 reference)
        {
            if (AlphaWrapFallback == false)
                return null;
            for (int factor = 1; factor <= 4; factor *= 2) {
                MeshRobustRepair c = cluster_instance(new DMesh3(given));
                c.RefuseWrapMissingVolume = true;
                // (the triangles of the file need not be connected: each would be a hole to fill)
                c.WrapFillLoopAlphas = 0;
                // (a file of few triangles gets a coarse alpha in the default wrap, which moves the surface by more than this option allows)
                c.SmallInputWrapTriangles = 0;
                c.wrapAlphaScale = factor;
                c.WrapAlphaEscalation = factor;
                // (the offset stays: scaled along, it would move all surface by more than the tolerance of the mark)
                c.WrapRelativeOffset = WrapRelativeOffset * factor;
                c.phase_timer.Start();
                if (c.wrap_stage(given, given, reference, null) == true) {
                    c.ResultPath = ResultPaths.AlphaWrap;
                    return c;
                }
                if (CancelF() || c.ResultReason != WrapMissingVolume)
                    return null;
            }
            return null;
        }

        void take_attempt(MeshRobustRepair c)
        {
            Mesh = c.Mesh;
            ResultReason = c.ResultReason;
            ResultPath = c.ResultPath;
            UsedInput = c.UsedInput;
            UsedSolidify = c.UsedSolidify;
            SolidifyResolved = c.SolidifyResolved;
            LostPartsPutBack = c.LostPartsPutBack;
            UsedExactResolve = c.UsedExactResolve;
            ExactKeptOnLoss = c.ExactKeptOnLoss;
            filledOpenSpace = c.filledOpenSpace;
            UsedAlphaWrap = c.UsedAlphaWrap;
            AlphaWrap = c.AlphaWrap;
            WrapReason = c.WrapReason;
            WrapAlphaEscalation = c.WrapAlphaEscalation;
            WrapMissingVolumeShare = c.WrapMissingVolumeShare;
            WrapFilledLoops = c.WrapFilledLoops;
            WrapFillCandidateLoops = c.WrapFillCandidateLoops;
            AlphaWrapTriangles = c.AlphaWrapTriangles;
            AlphaWrapCoarsening = c.AlphaWrapCoarsening;
            AlphaWrapSimplified = c.AlphaWrapSimplified;
            AlphaWrapTarget = c.AlphaWrapTarget;
            AlphaWrapTargetReached = c.AlphaWrapTargetReached;
            AlphaWrapTargetLimit = c.AlphaWrapTargetLimit;
            AlphaWrapQualityImproved = c.AlphaWrapQualityImproved;
            AlphaWrapSharpFeaturesApplied = c.AlphaWrapSharpFeaturesApplied;
            AlphaWrapMinAngleDegrees = c.AlphaWrapMinAngleDegrees;
            AlphaWrapMaxAngleDegrees = c.AlphaWrapMaxAngleDegrees;
            AlphaWrapShareAbove170 = c.AlphaWrapShareAbove170;
            ClusterCount = c.ClusterCount;
            PassedThroughTriangles = c.PassedThroughTriangles;
            LooseTrianglesLeftOut = c.LooseTrianglesLeftOut;
            clusterStageTerm = c.clusterStageTerm;
            UsedFullReading = c.UsedFullReading;            // (a wrap takes the triangles as they are)
            RepeatedTrianglesDropped = c.RepeatedTrianglesDropped;
            LostSurfaceShare = c.LostSurfaceShare;
            LostOpenSurfaceShare = c.LostOpenSurfaceShare;
            ResultLosses = c.ResultLosses;
            BodiesPutBack = c.BodiesPutBack;
            BodiesLost = c.BodiesLost;
            WallsUnderAHole = c.WallsUnderAHole;
        }

        // false if cancelled
        bool shape_loss(DMesh3 given, DMesh3 reference, MeshRobustRepairFilledSpace space, DMesh3 result, double lostSurface, out ShapeLoss loss)
        {
            loss = new ShapeLoss() { LostSurface = lostSurface };
            double missing = MeshRobustRepairWrapVolume.MissingShare(given, reference, result);
            loss.MissingSolid = missing > 0 ? missing : 0;      // (NaN: the input has no solid)
            if (CancelF())
                return false;
            loss.FilledSpace = space.FilledShare(result);
            if (CancelF())
                return false;
            double added = added_surface_share(given, result, space.Tolerance);
            if (double.IsNaN(added))
                return false;
            loss.BuriedSurface = space.BuriedShare(result);
            loss.AddedSurface = added;
            return true;
        }

        // the lost-area report the other way round: the share of the result's surface that is far from the input. NaN if cancelled
        double added_surface_share(DMesh3 given, DMesh3 result, double tolerance, DMeshAABBTree3 givenTree = null)
        {
            var added = MeshRobustRepairLostArea.Measure(result, given, tolerance, true, CancelF, outsideArea: false, farthest: false, resultTree: givenTree, unchanged: unchanged_of(given, result));
            unchangedPair = null;
            if (added == null)
                return double.NaN;
            return added.InputArea > 0 ? added.LostArea / added.InputArea : 0;
        }
    }

    /// <summary>
    /// The empty space of an input that a repair result fills, as a share of the result's solid (MeshRobustRepair.RepairLostSurface). The counterpart of MeshRobustRepairWrapVolume. A point is
    /// empty in the input if its |generalized winding number| is at most Winding in the file as given and in the oriented reference, either at least a quarter of the rays from it leave without a hit (open space) or at most a quarter of them cross
    /// the surface an odd number of times (a closed hollow), and it is farther than Tolerance from the surface (a wrap has a wall thickness, and gives a single sheet one). A hollow wound along with its body has the winding number 2: the file does not say that it is empty
    /// </summary>
    internal sealed class MeshRobustRepairFilledSpace
    {
        internal const double Winding = 0.25;
        internal const double RelativeTolerance = 0.005;
        const int Grid = 24, Directions = 32;

        internal readonly double Tolerance;
        internal readonly AxisAlignedBox3d box;
        internal readonly DMeshAABBTree3 tree, referenceTree;
        readonly sbyte[] empty = new sbyte[Grid * Grid * Grid];     // (0 not asked yet, 1 empty, -1 not)
        readonly Vector3d[] rays = MeshRobustRepairWrapVolume.directions();

        // (a welded input is its own reference: there parts that are inside out, but no cavities, are still to be turned)
        internal static MeshRobustRepairFilledSpace Of(DMesh3 given, DMesh3 reference)
        {
            return new MeshRobustRepairFilledSpace(given, ReferenceEquals(reference, given) ? WindingContouring.OrientedCopy(given) : reference);
        }

        internal MeshRobustRepairFilledSpace(DMesh3 given, DMesh3 reference)
        {
            box = MeshRepairMetrics.TriangleBounds(given);
            Tolerance = RelativeTolerance * box.DiagonalLength;
            tree = MeshRobustRepairWrapVolume.tree(given, box.Center);
            referenceTree = ReferenceEquals(given, reference) ? tree : MeshRobustRepairWrapVolume.tree(reference, box.Center);
        }

        internal double FilledShare(DMesh3 result)
        {
            if (result.TriangleCount == 0 || !(box.Volume > 0))
                return 0;
            var inside = MeshRobustRepairWrapVolume.tree(result, box.Center);
            const int n = Grid;
            var solid = new int[n];
            var filled = new int[n];
            // (counted per slab in parallel, summed in order: deterministic; each slab writes only its own cells)
            gParallel.ForEach(Interval1i.Range(n), (i) => {
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k) {
                        Vector3d q = new Vector3d(box.Min.x + (i + 0.5) * box.Width / n, box.Min.y + (j + 0.5) * box.Height / n, box.Min.z + (k + 0.5) * box.Depth / n);
                        if (!(inside.FastWindingFor(q, 0.5) > 0.5))
                            continue;
                        solid[i]++;
                        int c = (i * n + j) * n + k;
                        if (empty[c] == 0)
                            empty[c] = is_empty(q) ? (sbyte)1 : (sbyte)-1;
                        if (empty[c] > 0)
                            filled[i]++;
                    }
            });
            long s = 0, f = 0;
            for (int i = 0; i < n; ++i) {
                s += solid[i];
                f += filled[i];
            }
            return s == 0 ? 0 : f / (double)s;
        }

        // the surface of the input that has empty space on one side (low winding number, as above, right beside it) and lies farther than a distance inside the result's solid, as a share of
        // the input's area: the walls of a room or a bore that the result fills. (the winding number of a wall between two overlapping bodies is high on both sides: dropped by design)
        internal double BuriedShare(DMesh3 result, double relativeTolerance = RelativeTolerance)
        {
            if (result.TriangleCount == 0 || samples().Length == 0)
                return 0;
            var solid = MeshRobustRepairWrapVolume.tree(result, box.Center);
            var buried = new bool[points.Length];
            double depth = relativeTolerance * box.DiagonalLength;
            // (each writes only its own flags, summed in order: deterministic)
            gParallel.ForEach(Interval1i.Range(points.Length), (i) => {
                if (exposed[i] < 0)
                    return;
                double d2;
                if (solid.FindNearestTriangle(points[i], out d2, depth) != DMesh3.InvalidID || !(solid.FastWindingFor(points[i], 0.5) > 0.5))
                    return;
                if (exposed[i] == 0)
                    exposed[i] = is_exposed(i) ? (sbyte)1 : (sbyte)-1;
                buried[i] = exposed[i] > 0;
            });
            double sum = 0, all = 0;
            for (int i = 0; i < points.Length; ++i) {
                all += weights[i];
                if (buried[i])
                    sum += weights[i];
            }
            return all > 0 ? sum / all : 0;
        }

        Vector3d[] points, normals;
        double[] weights;
        sbyte[] exposed;        // (0 not asked yet, 1 exposed, -1 not)

        // centroids of equal sub-triangles, as in the lost-area report, with the triangle's normal and the area that each stands for
        internal static void Sample(DMesh3 mesh, out Vector3d[] points, out Vector3d[] normals, out double[] weights, out int[] triangles)
        {
            var p = new System.Collections.Generic.List<Vector3d>();
            var n = new System.Collections.Generic.List<Vector3d>();
            var w = new System.Collections.Generic.List<double>();
            var owner = new System.Collections.Generic.List<int>();
            int k = MeshRobustRepairLostArea.SubdivisionsFor(mesh.TriangleCount);
            double total = 0;
            foreach (int t in mesh.TriangleIndices())
                total += mesh.GetTriArea(t);
            foreach (int t in mesh.TriangleIndices()) {
                double area = mesh.GetTriArea(t);
                int kt = MeshRobustRepairLostArea.SubdivisionsOf(area, total / mesh.TriangleCount, k);
                if (kt == 0)
                    continue;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                var of = new Vector3d[kt * kt];
                MeshRobustRepairLostArea.Samples(a, b, c, kt, of, 0);
                Vector3d normal = mesh.GetTriNormal(t);
                foreach (Vector3d q in of) {
                    p.Add(q);
                    n.Add(normal);
                    w.Add(area / of.Length);
                    owner.Add(t);
                }
            }
            points = p.ToArray();
            normals = n.ToArray();
            weights = w.ToArray();
            triangles = owner.ToArray();
        }

        Vector3d[] samples()
        {
            if (points != null)
                return points;
            int[] ofTriangle;
            Sample(tree.Mesh, out points, out normals, out weights, out ofTriangle);
            exposed = new sbyte[points.Length];
            return points;
        }
        // (inside is above 1/2; a sheet inside a body has 1/2 on one side and is not exposed)
        internal const double ExposedWinding = 0.45;
        // the space at q is empty: in the file as given and in the oriented reference
        internal bool IsLow(Vector3d q, double limit)
        {
            return Math.Abs(tree.FastWindingFor(q, limit)) <= limit && (referenceTree == tree || Math.Abs(referenceTree.FastWindingFor(q, limit)) <= limit);
        }

        // most rays from q cross the input an odd number of times: solid, whatever way its triangles are turned
        internal bool IsLeftOddly(Vector3d q) { return MeshRobustRepairWrapVolume.crossed_oddly(tree, q, rays); }

        bool is_exposed(int i)
        {
            for (int side = -1; side <= 1; side += 2) {
                Vector3d q = points[i] + side * 0.02 * Tolerance * normals[i];
                if (IsLow(q, ExposedWinding))
                    return true;
            }
            return false;
        }

        bool is_empty(Vector3d q)
        {
            // (two bodies that overlap, one of them inside out, cancel in the file as given, not in the oriented reference)
            if (IsLow(q, Winding) == false)
                return false;
            double d2;
            if (tree.FindNearestTriangle(q, out d2, Tolerance) != DMesh3.InvalidID)
                return false;
            int free = 0, odd = 0;
            foreach (Vector3d r in rays) {
                int hits = tree.FindAllHitTriangles(new Ray3d(q, r));
                if (hits == 0)
                    free++;
                odd += hits & 1;
            }
            // (open to the outside, or a closed hollow: a solid whose parts are turned both ways can have the winding number 0 too, but is left by odd numbers)
            return 4 * free >= rays.Length || 4 * odd <= rays.Length;
        }
    }

    /// <summary>
    /// What a repair result has right, and whether another result keeps it (MeshRobustRepair.RepairLostSurface). Shares over the whole input do not see that a small part beside large ones was filled or
    /// emptied, so this is asked sample by sample. Surface is right if it lies on the input and has empty space of the input in front of it: it must be near the other result's surface, or that
    /// result has filled the space (or lost the part). Behind it, where both the first result and the input are solid, the other result must be solid too: a part of the first result is emptied
    /// if that fails for more than MaxChanged of its whole surface (not of the surface that is right: of a blob that is wrong nearly everywhere that is a few samples).
    /// In front of it, where the first result and the input are empty, the other result must be empty in the same sense: the wall of a small hollow is a part of its own
    /// </summary>
    internal sealed class MeshRobustRepairKeptSurface
    {
        const double OnInput = 0.001, Depth = 0.005, MaxChanged = 0.2;
        readonly Vector3d[] points, normals;
        readonly double[] weights;
        readonly int[] part;
        readonly bool[] right, open;
        readonly sbyte[] solid;         // (1 solid, -1 not, 0 not asked yet: solid if most rays leave the input by an odd number of triangles)
        readonly MeshRobustRepairFilledSpace input;
        readonly int parts;
        readonly double maxDistance, depth;
        readonly Vector3d center;

        // maxDistance: as a share of the input's diagonal
        internal MeshRobustRepairKeptSurface(MeshRobustRepairFilledSpace input, DMesh3 first, double maxDistance)
        {
            this.input = input;
            double diagonal = input.box.DiagonalLength;
            this.maxDistance = maxDistance * diagonal;
            // (a finer wrap gets into thinner solids: it empties what is thicker than about 2.4 alphas, so the points behind the surface lie at most 1.5 alphas deep)
            depth = Math.Min(Depth, 0.5 * maxDistance) * diagonal;
            center = input.box.Center;
            int[] triangles;
            MeshRobustRepairFilledSpace.Sample(first, out points, out normals, out weights, out triangles);
            var components = new MeshConnectedComponents(first);
            components.FindConnectedT();
            parts = components.Count;
            var of = new int[first.MaxTriangleID];
            for (int c = 0; c < parts; ++c)
                foreach (int t in components[c].Indices)
                    of[t] = c;
            part = new int[points.Length];
            for (int i = 0; i < part.Length; ++i)
                part[i] = of[triangles[i]];
            right = new bool[points.Length];
            solid = new sbyte[points.Length];
            open = new bool[points.Length];
            DMeshAABBTree3 tree = MeshRobustRepairWrapVolume.tree(first, center);
            // (each writes only its own flags)
            gParallel.ForEach(Interval1i.Range(points.Length), (i) => {
                double d2;
                solid[i] = -1;
                if (input.tree.FindNearestTriangle(points[i], out d2, OnInput * diagonal) == DMesh3.InvalidID)
                    return;
                right[i] = input.IsLow(points[i] + 1e-4 * diagonal * normals[i], MeshRobustRepairFilledSpace.Winding);
                Vector3d behind = points[i] - depth * normals[i];
                // (winding numbers say nothing where triangles are turned both ways: there the rays decide. They are slow, so Keeps asks them, and only where it matters)
                if (tree.FastWindingFor(behind, 0.5) > 0.5)
                    solid[i] = right[i] && !input.IsLow(behind, 0.5) ? (sbyte)1 : (sbyte)0;
                Vector3d before = points[i] + depth * normals[i];
                open[i] = right[i] && !(tree.FastWindingFor(before, 0.5) > 0.5) && input.IsLow(before, MeshRobustRepairFilledSpace.Winding);
            });
        }

        internal bool Keeps(DMesh3 result)
        {
            if (result.TriangleCount == 0)
                return false;
            DMeshAABBTree3 tree = MeshRobustRepairWrapVolume.tree(result, center);
            var gone = new bool[points.Length];
            var emptied = new bool[points.Length];
            var filled = new bool[points.Length];
            gParallel.ForEach(Interval1i.Range(points.Length), (i) => {
                double d2;
                gone[i] = right[i] && tree.FindNearestTriangle(points[i], out d2, maxDistance) == DMesh3.InvalidID;
                Vector3d behind = points[i] - depth * normals[i];
                if (solid[i] >= 0 && !(tree.FastWindingFor(behind, 0.5) > 0.5)) {
                    if (solid[i] == 0)
                        solid[i] = input.IsLeftOddly(behind) ? (sbyte)1 : (sbyte)-1;
                    emptied[i] = solid[i] > 0;
                }
                filled[i] = open[i] && tree.FastWindingFor(points[i] + depth * normals[i], 0.5) > 0.5;
            });
            var all = new double[parts];
            var lost = new double[parts];
            var full = new double[parts];
            for (int i = 0; i < points.Length; ++i) {
                if (gone[i])
                    return false;
                all[part[i]] += weights[i];
                if (emptied[i])
                    lost[part[i]] += weights[i];
                if (filled[i])
                    full[part[i]] += weights[i];
            }
            for (int c = 0; c < parts; ++c)
                if (lost[c] > MaxChanged * all[c] || full[c] > MaxChanged * all[c])
                    return false;
            return true;
        }
    }
}
