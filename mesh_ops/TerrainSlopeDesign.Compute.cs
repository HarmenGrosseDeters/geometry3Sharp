// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// TerrainSlopeDesign: the run (Compute), Direction Auto with its mixed composite, the checks of the outputs and the catch-line accuracy
namespace gs
{
    public partial class TerrainSlopeDesign
    {
        // the design in the frame of its inputs (Compute; LocalFrame runs it on the translated inputs)
        bool compute_here()
        {
            // (with a RequiredCatchLineAccuracy each round's catch lines set the Tolerance of the next one, so a round that the third mixed
            // run builds can lead to another end: that run is made only if the rounds without it are refused)
            thirdRunLeftOut = false;
            leaveOutThirdRun = double.IsNaN(RequiredCatchLineAccuracy) == false;
            try {
                bool built = compute_rounds();
                if (built || thirdRunLeftOut == false || Status == Statuses.NoDaylight || Status == Statuses.Cancelled) return built;
            } finally { leaveOutThirdRun = false; }
            bool surfaceKept = Status == Statuses.CompositeFailed;
            bool again = compute_rounds();
            if (again || surfaceKept == false || Status == Statuses.NoDaylight || Status == Statuses.CompositeFailed || Status == Statuses.Cancelled) return again;
            // (refused with the third run too: the slope surface and the catch lines that the rounds without it kept)
            leaveOutThirdRun = true;
            try { return compute_rounds(); } finally { leaveOutThirdRun = false; }
        }

        bool leaveOutThirdRun, thirdRunLeftOut;     // (see mixed_failed)

        bool compute_rounds()
        {
            Status = Statuses.InvalidInput; Message = "";
            SlopeSurface = null; SlopeRegion = null; Composite = null; IsComplete = false; CatchLines = new List<CatchLine>();
            Replacement = null; ReplacedTerrainTriangles = new List<int>(); CompositeTerrainVertices = null; TerrainCompositeVertices = null;
            Pieces = new List<SlopePiece>(); ToeProblems = new List<Index2i>(); ProblemTriangles = new List<int>();
            AttemptFailures = new List<string>(); composeThrown = null;
            CoordinateRatio = double.NaN;
            RampProblems = new List<Index2i>(); UsedRoadMargin = 0; rampNominal = new List<RampNominal>(); rampsIn = new List<RampIn>();
            MaxSlopeRatio = 0; UsedSlopeMargin = UsedToeLowering = UsedMinFeatureSize = FacetAngle = 0; FanTolerance = 0;
            CatchMove = 0; CatchLineBandSlack = 0;
            Volume = PlanArea = SlopeArea = 0; CutVolume = FillVolume = CutArea = FillArea = 0;
            lastOverlay = null; lastPieces = null; TerrainReuses = Measured = 0; TerrainLeftAtToe = new List<Vector3d>(); TerrainPockets = new List<TerrainPocket>(); SlopesAcrossToes = new List<Index2i>(); TargetHeightLines = new List<TargetHeightLine>(); AutoCut = AutoFill = null;
            PhaseSeconds = new Dictionary<string, double>(); Attempts = 0; Realizations = 0; PredicateCalls = ExactFallbacks = ExactConstructions = 0;
            MergedPositions = 0; MergeLambdaRequired = 0; NeedleFlips = 0; LastRealized = null; realizationMode = 0; crackAfterStrict = false;
            MaxMergeDistance = 0; BandMerges = 0; RegionNeedles = RegionNeedleHits = 0; SkippedTerrainCopies = 0; CompositeBuilds = 0; UsedMergeRadius = UsedBandMergeRadius = 0; AttemptProblemAltitudes = new List<List<double>>();
            // (a cancelled or failed run can leave them set)
            reachedCap = capMayGrow = false;
            undercutThroughDesign = false;
            RayCount = 0; CanonicalProblem = ""; UndercutCauses = new List<SlopeMap.UndercutCause>();
            ModeMapCacheHits = 0;
            UsedKernelOrigin = Vector2d.Zero;
            CapRounds = 0;
            IllConditionedCatchLine = new List<Index2i>(); TangentialContact = new List<Index2i>(); CatchLineBandWithoutLine = new List<AxisAlignedBox2d>();
            double givenTolerance = Tolerance;
            UsedTolerance = Tolerance;
            try {
                // (a smaller Tolerance until RequiredCatchLineAccuracy is met, at most 3 times)
                List<CatchLine> previous = null;
                double previousTolerance = Tolerance;
                for (int round = 0; ; ++round) {
                    Status = compute_named();
                    // (a smaller Tolerance refused for its cone facets (MaxFanDirections): the smallest that fits, if it is
                    // still smaller than the previous round's, in the same round)
                    if (round > 0 && Status == Statuses.InvalidInput && FanTolerance > 0 && FanTolerance < previousTolerance) {
                        Tolerance = FanTolerance; UsedTolerance = FanTolerance; FanTolerance = 0;
                        IllConditionedCatchLine = new List<Index2i>(); TangentialContact = new List<Index2i>();
                        Status = compute_named();
                    }
                    if (Status != Statuses.Success && Status != Statuses.NoDaylight && Status != Statuses.CompositeFailed) {
                        // (a smaller Tolerance that fails, eg below the numerical margins: the accuracy is not reached;
                        // the previous round's catch lines show where)
                        if (round > 0 && Status != Statuses.Cancelled) {
                            Message = FormattableString.Invariant($"the catch line's horizontal uncertainty exceeds RequiredCatchLineAccuracy; a smaller Tolerance ({Tolerance:G3}) failed: {Status}: {Message}");
                            Status = Statuses.CatchLineAccuracyNotReached;
                            CatchLines = previous;
                        }
                        break;
                    }
                    double next;
                    int verdict = catch_line_accuracy(out next);
                    if (verdict == 0) break;
                    if (verdict == 2 || round == 3) {
                        Status = fail(Statuses.CatchLineAccuracyNotReached, $"the catch line's horizontal uncertainty exceeds RequiredCatchLineAccuracy" +
                                      (verdict == 2 ? " (the terrain's vertical uncertainty or a tangential contact alone exceeds it)" : ""));
                        break;
                    }
                    previous = CatchLines; previousTolerance = Tolerance;
                    Message = "";     // (a failed composite of this round is not one of the next)
                    Tolerance = next; UsedTolerance = next;
                    IllConditionedCatchLine = new List<Index2i>(); TangentialContact = new List<Index2i>();
                }
            } catch (OperationCanceledException) {
                Status = Statuses.Cancelled;
            } catch (Exception e) when (e is InvalidOperationException || e is ArgumentException || e is OverflowException) {
                // (an internal inconsistency; never a result)
                Status = Statuses.Failed;
                Message = e.Message;
            } finally {
                Tolerance = givenTolerance;
                terrainUnder = null;
            }
            check_outputs();
            if (Status == Statuses.CatchLineAccuracyNotReached) {
                // (the catch lines are kept, with their uncertainties: they show where the accuracy is not reached)
                SlopeSurface = null; SlopeRegion = null; Composite = null; Pieces = new List<SlopePiece>();
                Volume = PlanArea = SlopeArea = 0; CutVolume = FillVolume = CutArea = FillArea = 0;
                Replacement = null; ReplacedTerrainTriangles = new List<int>(); CompositeTerrainVertices = null; TerrainCompositeVertices = null;
            } else if (Status != Statuses.Success && Status != Statuses.NoDaylight && Status != Statuses.CompositeFailed) {
                SlopeSurface = null; SlopeRegion = null; Composite = null; CatchLines = new List<CatchLine>();
                Volume = PlanArea = SlopeArea = 0; CutVolume = FillVolume = CutArea = FillArea = 0;
                Replacement = null; ReplacedTerrainTriangles = new List<int>(); CompositeTerrainVertices = null; TerrainCompositeVertices = null;
            }
            if (Direction != Directions.Auto) {
                bool fillRun = Direction == Directions.Fill;
                CutVolume = fillRun ? 0 : Volume; CutArea = fillRun ? 0 : PlanArea;
                FillVolume = fillRun ? Volume : 0; FillArea = fillRun ? PlanArea : 0;
            }
            // (a run of Direction Auto: said once, for the mixed result)
            if (TerrainLeftAtToe.Count > 0 && runOfAuto == false && (Status == Statuses.Success || Status == Statuses.NoDaylight || Status == Statuses.CompositeFailed))
                Message = (Message.Length > 0 ? Message + "; " : "") + "terrain next to the toe is beyond the slope and was left as it is at " + TerrainLeftAtToe.Count
                    + (TerrainLeftAtToe.Count == 1 ? " place" : " places") + " (TerrainLeftAtToe): there is a step steeper than specified";
            // (of the results that stay, so once and at the end)
            if (runOfAuto == false && (Status == Statuses.Success || Status == Statuses.NoDaylight || Status == Statuses.CompositeFailed)) {
                foreach (TerrainSlopeDesign run in Direction == Directions.Auto ? new[] { AutoCut, AutoFill } : new[] { this })
                    if (run != null && run.lastOverlay != null) TerrainPockets.AddRange(run.lastOverlay.LeftBehindStrip(Tolerance));
                if (TerrainPockets.Count > 0) {
                    double left = TerrainPockets.Sum(p => p.Volume);
                    Message = (Message.Length > 0 ? Message + "; " : "") + FormattableString.Invariant($"{TerrainPockets.Count} {(TerrainPockets.Count == 1 ? "pocket" : "pockets")} of terrain beyond the slope (volume {left:G3}) {(TerrainPockets.Count == 1 ? "is" : "are")} left as found, behind a strip within Tolerance of the slope (TerrainPockets)");
                }
            }

            if (TargetHeights != null && (Status == Statuses.Success || Status == Statuses.NoDaylight || Status == Statuses.CompositeFailed)) {
                DMesh3 m = SlopeRegion ?? SlopeSurface;
                if (m != null)
                    foreach (double h in TargetHeights)
                        TargetHeightLines.AddRange(TargetHeightLine.LevelLines(m, h));
            }
            // (the attempts that ended in an exception of the composite's build, on every path that ends without a result)
            if (AttemptFailures.Count > 0 && Status != Statuses.Success && Status != Statuses.NoDaylight)
                Message = (Message.Length > 0 ? Message + "; " : "") + "failed attempts: " + string.Join(" | ", AttemptFailures);
            if (Status != Statuses.Success && Status != Statuses.NoDaylight && Status != Statuses.CompositeFailed)
                SlopesAcrossToes = new List<Index2i>();
            else if (SlopesAcrossToes.Count > 0 && runOfAuto == false)
                // (a run of Direction Auto: said once, for the mixed result)
                Message = (Message.Length > 0 ? Message + "; " : "") + string.Join("; ", SlopesAcrossToes.Select(p => $"the slope of toe {p.a} runs across toe {p.b} onto its design side"));
            // (the resolution of the coordinates against the design: said where it cost attempts or the result; an explicit LocalFrame has priority)
            if (Toes != null) {
                CoordinateRatio = ComputeCoordinateRatio();
                bool failed = Status == Statuses.SlopeViolation || Status == Statuses.CompositeFailed || Status == Statuses.Failed;
                if (LocalFrame == false && Message.Contains("LocalFrame") == false && CoordinateRatio < CoordinateRatioNote && ((Status == Statuses.Success && Attempts > 1) || failed))
                    Message = (Message.Length > 0 ? Message + "; " : "") + FormattableString.Invariant(
                        $"the coordinates are large against the design (extent / ulp {CoordinateRatio:G3}, below 1e10): {(failed ? "the result could not be certified at this resolution" : Attempts + " attempts were needed")}; LocalFrame = true computes in a local frame near the toes (TERRAIN.md 5.8.1)");
                // (the composite's build failed at rounding: finer coordinates can avoid it, as for the bowtie vertices of invalid_output)
                else if (Status == Statuses.CompositeFailed && LocalFrame == false && runOfAuto == false && Message.Contains("LocalFrame") == false)
                    Message += LocalFrameHint;
            }
            IsComplete = Status == Statuses.Success;
            StatusKind = kind_of(Status, undercutThroughDesign);
            return Status == Statuses.Success;
        }

        // (#3896: a mesh with a bowtie vertex away from the toes is never returned as a result: in the surface it is Failed,
        // in the terrain with the slope in it CompositeFailed with the surface kept)
        void check_outputs()
        {
            // (a run of Direction Auto: the mixed result is checked, and a NoDaylight of the run must reach it)
            if (runOfAuto || (Status != Statuses.Success && Status != Statuses.NoDaylight && Status != Statuses.CompositeFailed))
                return;
            string problem = invalid_output(SlopeSurface, "SlopeSurface");
            if (problem != null) {
                Status = Statuses.Failed;
                Message = problem;
                return;
            }
            // (SlopeRegion and Replacement are parts of the terrain that may touch themselves in a point, eg where the ground only touches the
            // slope or two replaced triangles share a corner; what counts is the terrain with the part in it)
            problem = invalid_output(Composite, "Composite") ?? invalid_output(Replacement, "Replacement", bowtie_in_terrain());
            if (problem == null)
                return;
            Status = Statuses.CompositeFailed;
            Message = "composite: " + problem + (Message.Length > 0 ? "; " + Message : "");
            SlopeRegion = null; Composite = null; Replacement = null; ReplacedTerrainTriangles = new List<int>(); CompositeTerrainVertices = null; TerrainCompositeVertices = null;
        }

        // null if m has no bowtie vertex away from the toes (DMesh3 refuses the other non-manifold cases itself; linear,
        // about 3 % of Compute). Bowtie vertices that the given terrain already has are not the design's
        internal string invalid_output(DMesh3 m, string name, Func<int, bool> stays = null)
        {
            if (m == null)
                return null;
            HashSet<Vector2d> given = null;     // (XY: the design may move such a vertex in height)
            string at = null;
            int count = 0;
            foreach (int v in m.VertexIndices()) {
                if (m.IsBowtieVertex(v) == false)
                    continue;
                Vector3d p = m.GetVertex(v);
                if (on_toe(p.xy))
                    continue;
                if (given == null) {
                    given = new HashSet<Vector2d>();
                    if (Terrain != null)
                        foreach (int tv in Terrain.VertexIndices())
                            if (Terrain.IsBowtieVertex(tv)) given.Add(Terrain.GetVertex(tv).xy);
                }
                if (given.Contains(p.xy))
                    continue;
                if (stays != null && stays(v) == false)
                    continue;
                if (count++ == 0)
                    at = FormattableString.Invariant($"({p.x + UsedOrigin.x:R}, {p.y + UsedOrigin.y:R}, {p.z:R})");
            }
            if (count == 0)
                return null;
            return FormattableString.Invariant($"{name} is not a valid mesh: {count} bowtie vertex(es), the first at {at}") +
                (LocalFrame ? "" : LocalFrameHint);
        }

        const string LocalFrameHint = "; LocalFrame = true computes in a local frame near the toes and can avoid this (TERRAIN.md 5.8.1)";

        // whether a bowtie vertex of Replacement is still one when the terrain triangles that are not replaced are joined to it
        Func<int, bool> bowtie_in_terrain()
        {
            HashSet<int> replaced = null;
            ILookup<int, int> terrainOf = null;     // vertex of Replacement: the terrain vertices at its position
            return v => {
                if (replaced == null) {
                    replaced = new HashSet<int>(ReplacedTerrainTriangles);
                    terrainOf = Terrain.VertexIndices().Where(tv => TerrainCompositeVertices[tv] >= 0).ToLookup(tv => TerrainCompositeVertices[tv]);
                }
                // the triangles at v, each as its two other vertices (terrain vertices that are not in Replacement as -2 - id)
                var fan = new List<Index2i>();
                void add(Index3i t) { int k = t.a == v ? 0 : (t.b == v ? 1 : 2); fan.Add(new Index2i(t[(k + 1) % 3], t[(k + 2) % 3])); }
                foreach (int t in Replacement.VtxTrianglesItr(v)) add(Replacement.GetTriangle(t));
                foreach (int tv in terrainOf[v])
                    foreach (int t in Terrain.VtxTrianglesItr(tv)) {
                        if (replaced.Contains(t)) continue;
                        Index3i q = Terrain.GetTriangle(t);
                        for (int k = 0; k < 3; ++k) q[k] = TerrainCompositeVertices[q[k]] >= 0 ? TerrainCompositeVertices[q[k]] : -2 - q[k];
                        add(q);
                    }
                // (one fan: every triangle is reached from the first over shared edges at v)
                var reached = new HashSet<int> { fan[0].a, fan[0].b };
                for (int left = fan.Count; ; left = fan.Count) {
                    fan.RemoveAll(e => { if (reached.Contains(e.a) == false && reached.Contains(e.b) == false) return false; reached.Add(e.a); reached.Add(e.b); return true; });
                    if (fan.Count == 0) return false;
                    if (fan.Count == left) return true;
                }
            };
        }

        // where a toe meets the terrain, parts of a mesh may touch in a point; a bowtie within Tolerance of a toe (XY) is that
        bool on_toe(Vector2d p)
        {
            foreach (SlopeToe t in Toes) {
                int n = t.Points.Count;
                for (int i = 0; i < (t.Closed ? n : n - 1); ++i)
                    if (new Segment2d(t.Points[i].xy, t.Points[(i + 1) % n].xy).DistanceSquared(p) <= UsedTolerance * UsedTolerance)
                        return true;
            }
            return false;
        }

        Statuses fail(Statuses s, string message)
        {
            Message = message;
            return s;
        }

        /// <summary>
        /// compute, and for a refusal of the facets the named Tolerance as a fixed point of the whole run up to the facet
        /// check: with a cap from the terrain the cap's estimate (CapEstimateRounds) grows with the Tolerance by more than the
        /// shift that build's search counts, so the run is repeated at the named Tolerance, only up to the check, until its
        /// facets fit (Direction Auto: in compute_auto, over both runs)
        /// </summary>
        Statuses compute_named()
        {
            Statuses st = compute();
            if (st != Statuses.InvalidInput || !(FanTolerance > 0) || fanCheckOnly || Direction == Directions.Auto)
                return st;
            string head = Message.Substring(0, Message.IndexOf(FacetsFitFrom));
            double given = Tolerance, t = FanTolerance;
            int attempts0 = Attempts, capRounds0 = CapRounds;
            // (the runs of the search build again: the refused build's diagnostics are kept, the ramps' share among them)
            double road = RampShareRoad, width = RampShareWidth, rounding = RampShareRounding, xyPart = RampShareXY, used = UsedRampShare;
            double margin = UsedSlopeMargin, feature = UsedMinFeatureSize, lowering = UsedToeLowering, ez0 = lastEz, ratio = MaxSlopeRatio;
            int tooSmall = RampGradeTooSmall, realizations = Realizations;
            long predicates = PredicateCalls, fallbacks = ExactFallbacks, constructions = ExactConstructions;
            var phases = new Dictionary<string, double>(PhaseSeconds);
            bool fits = false;
            fanCheckOnly = true;
            try {
                for (int k = 0; k < 16; ++k) {
                    Tolerance = t; FanTolerance = 0;
                    Statuses s = compute();
                    if (s == Statuses.InvalidInput && Message == FacetsChecked) { fits = true; break; }
                    if (!(s == Statuses.InvalidInput && FanTolerance > t)) break;
                    t = FanTolerance;
                }
            } finally {
                fanCheckOnly = false; Tolerance = given; Attempts = attempts0; CapRounds = capRounds0;
                RampShareRoad = road; RampShareWidth = width; RampShareRounding = rounding; RampShareXY = xyPart; UsedRampShare = used;
                RampGradeTooSmall = tooSmall;
                UsedSlopeMargin = margin; UsedMinFeatureSize = feature; UsedToeLowering = lowering; lastEz = ez0; MaxSlopeRatio = ratio;
                Realizations = realizations; PredicateCalls = predicates; ExactFallbacks = fallbacks; ExactConstructions = constructions;
                PhaseSeconds = phases;
            }
            FanTolerance = fits ? t : 0;
            ToeProblems = new List<Index2i>();
            return fail(Statuses.InvalidInput, head + (fits ? FacetsFitFrom + t.ToString("R", System.Globalization.CultureInfo.InvariantCulture) : NoFit));
        }

        bool runOfAuto;

        // a run of one direction with this one's inputs (Direction Auto)
        TerrainSlopeDesign run_of(Directions dir)
        {
            return new TerrainSlopeDesign() {
                runOfAuto = true, wideToeBand = wideToeBand,
                Toes = Toes, Terrain = Terrain, Direction = dir, HeightLimit = HeightLimit, Tolerance = Tolerance,
                SlopeMargin = SlopeMargin, MaxFanDirections = MaxFanDirections, TerrainVerticalUncertainty = TerrainVerticalUncertainty,
                CatchLineWarningThreshold = CatchLineWarningThreshold, CancelF = CancelF,
                // (each run checks its own clipped region; the mixed composite is built and checked here)
                BuildComposite = BuildComposite, CompositeKind = CompositeKinds.Replacement,
                InsertionOrder = InsertionOrder, InsertionSeed = InsertionSeed, CheckCanonical = CheckCanonical,
                CompactDuringInsert = CompactDuringInsert, PartSectors = PartSectors, NoPrefilters = NoPrefilters, NoStraightRuns = NoStraightRuns, AfterSimplify = AfterSimplify,
                CapEstimateRounds = CapEstimateRounds, RebuildForEachLowering = RebuildForEachLowering, EnableModeMapCache = EnableModeMapCache,
                EnableKernelOriginShift = EnableKernelOriginShift && LocalFrame == false && UsedOrigin == Vector2d.Zero,
                ForceToeBand = ForceToeBand, DisableToeBand = DisableToeBand, inputOrigin = UsedOrigin + inputOrigin
            };
        }

        // (#3818: the mixed composite failed: both runs again with the toe band, then with a band wider than the lowering, #3870;
        // if that fails too, the first failure and its results stay)
        Statuses mixed_failed(Statuses st, string message)
        {
            if (ForceToeBand || DisableToeBand) return fail(st, message);
            var problems = ProblemTriangles;
            var results = keep_results();
            var kept = new Diagnostics(this);
            var runs = new[] { AutoCut, AutoFill };
            for (int wide = 0; wide < 2; ++wide) {
                if (wide == 1 && leaveOutThirdRun) { thirdRunLeftOut = true; break; }
                ForceToeBand = true; wideToeBand = wide == 1;
                ProblemTriangles = new List<int>(); Message = "";
                Statuses again;
                try { again = compute_auto(); }
                finally { ForceToeBand = false; wideToeBand = false; }
                if (again == Statuses.Success || again == Statuses.NoDaylight) return again;
            }
            results();
            kept.Restore(this);
            ProblemTriangles = problems; AutoCut = runs[0]; AutoFill = runs[1];
            return fail(st, message);
        }

        /// <summary> tests: the two runs of the last Direction Auto (cut, fill) </summary>
        internal TerrainSlopeDesign AutoCut, AutoFill;

        // Direction Auto (TERRAIN_1C_PLAN.md, section 10): cut and fill on the terrain, each a run of its own (pieces,
        // height limit, λ, checks); the final surface is the clamp max(S_fill, min(T, S_cut)): the cut region and the
        // fill region, disjoint where neither run fails its toe check, with one composite of both
        Statuses compute_auto()
        {
            if (Terrain == null)
                return fail(Statuses.InvalidInput, "Direction Auto (mixed cut and fill) needs a Terrain");
            if (double.IsNaN(HeightLimit) == false)
                return fail(Statuses.InvalidInput, "Direction Auto takes the height limits of its two runs from the terrain: HeightLimit must be NaN");
            TerrainSlopeDesign c = run_of(Directions.Cut), f = run_of(Directions.Fill);
            AutoCut = c; AutoFill = f;
            foreach (TerrainSlopeDesign r in new[] { c, f }) {
                checkCancel();
                r.Compute();
                if (UsedKernelOrigin == Vector2d.Zero && r.UsedKernelOrigin != Vector2d.Zero)
                    UsedKernelOrigin = r.UsedKernelOrigin;
                foreach (var kv in r.PhaseSeconds) {
                    double t0;
                    PhaseSeconds.TryGetValue(kv.Key, out t0);
                    PhaseSeconds[kv.Key] = t0 + kv.Value;
                }
                Attempts += r.Attempts; Realizations += r.Realizations; CapRounds += r.CapRounds; ModeMapCacheHits += r.ModeMapCacheHits;
                PredicateCalls += r.PredicateCalls; ExactFallbacks += r.ExactFallbacks; ExactConstructions += r.ExactConstructions;
                if (r.Status == Statuses.Cancelled) throw new OperationCanceledException();
                // (a run's own composite that fails does not stop the mixed one, which is built from both overlays)
                if (r.Status != Statuses.Success && r.Status != Statuses.NoDaylight && !(r.Status == Statuses.CompositeFailed && r.lastOverlay != null)) {
                    ToeProblems = r.ToeProblems; ProblemTriangles = r.ProblemTriangles;
                    undercutThroughDesign = r.undercutThroughDesign; UndercutCauses = r.UndercutCauses;
                    FanTolerance = r.FanTolerance;
                    if (r == f && r.Status == Statuses.ToeUndercut)
                        return fail(Statuses.ToeOvertopped, FormattableString.Invariant($"fill: {r.ToeProblems.Count} toe segments are overtopped by the fill cones of other parts of the toe"));
                    // (the cut's facets refused: the fill's at the cut's named Tolerance too, without building it, so the
                    // Tolerance named fits both runs; a refusal of the fill comes after a cut that fits, and a larger
                    // Tolerance has fewer facets)
                    if (r == c && r.Status == Statuses.InvalidInput && r.FanTolerance > 0) {
                        // (the cut's facets refused: the Tolerance named fits both runs, each checked only up to its facets,
                        // the larger need taken until both fit; a refusal of the fill comes after a cut that fits)
                        double t = r.FanTolerance;
                        bool fits = false;
                        for (int k = 0; k < 16 && !fits; ++k) {
                            fits = true;
                            foreach (Directions dir in new[] { Directions.Cut, Directions.Fill }) {
                                var probe = run_of(dir);
                                probe.Tolerance = t; probe.fanCheckOnly = true;
                                probe.Compute();
                                if (probe.Status == Statuses.InvalidInput && probe.Message == FacetsChecked) continue;
                                fits = false;
                                t = (probe.Status == Statuses.InvalidInput && probe.FanTolerance > t) ? probe.FanTolerance : double.NaN;
                                break;
                            }
                            if (double.IsNaN(t)) break;
                        }
                        FanTolerance = fits ? t : 0;
                        string head = r.Message.Substring(0, r.Message.IndexOf(FacetsFitFrom));
                        return fail(r.Status, "cut: " + head + (fits ? FacetsFitFrom + t.ToString("R", System.Globalization.CultureInfo.InvariantCulture) : NoFit));
                    }
                    return fail(r.Status, (r == c ? "cut: " : "fill: ") + r.Message);
                }
            }
            int nc = c.Pieces.Count;
            Pieces = c.Pieces.Concat(f.Pieces).ToList();
            SlopeSurface = new DMesh3(false, false, false, true);
            foreach (TerrainSlopeDesign r in new[] { c, f }) {
                int off = r == c ? 0 : nc;
                var map = new Dictionary<int, int>();
                foreach (int v in r.SlopeSurface.VertexIndices()) map[v] = SlopeSurface.AppendVertex(r.SlopeSurface.GetVertex(v));
                foreach (int t in r.SlopeSurface.TriangleIndices()) {
                    Index3i tv = r.SlopeSurface.GetTriangle(t);
                    SlopeSurface.AppendTriangle(map[tv.a], map[tv.b], map[tv.c], r.SlopeSurface.GetTriangleGroup(t) + off);
                }
            }
            // (the overlays' own lines: each run's follow its own composite, the mixed one's are set with it below. Their
            // reports, IllConditionedCatchLine and TangentialContact, are made of the final lines: catch_line_accuracy)
            CatchLines = c.lastOverlay.CatchLines.Concat(f.lastOverlay.CatchLines).ToList();
            CatchLineBandWithoutLine = c.CatchLineBandWithoutLine.Concat(f.CatchLineBandWithoutLine).ToList();
            TerrainLeftAtToe = c.TerrainLeftAtToe.Concat(f.TerrainLeftAtToe).ToList();
            SlopesAcrossToes = c.SlopesAcrossToes.Union(f.SlopesAcrossToes).OrderBy(p => p.a).ThenBy(p => p.b).ToList();
            CutVolume = c.Volume; CutArea = c.PlanArea; FillVolume = f.Volume; FillArea = f.PlanArea;
            Volume = c.Volume + f.Volume; PlanArea = c.PlanArea + f.PlanArea; SlopeArea = c.SlopeArea + f.SlopeArea;
            MaxSlopeRatio = MathUtil.MaxExact(c.MaxSlopeRatio, f.MaxSlopeRatio);
            UsedSlopeMargin = MathUtil.MaxExact(c.UsedSlopeMargin, f.UsedSlopeMargin);
            UsedToeLowering = MathUtil.MaxExact(c.UsedToeLowering, f.UsedToeLowering);
            UsedMinFeatureSize = MathUtil.MaxExact(c.UsedMinFeatureSize, f.UsedMinFeatureSize);
            CatchLineBandSlack = MathUtil.MaxExact(c.CatchLineBandSlack, f.CatchLineBandSlack);
            FacetAngle = MathUtil.MaxExact(c.FacetAngle, f.FacetAngle);
            MergedPositions = c.MergedPositions + f.MergedPositions; NeedleFlips = c.NeedleFlips + f.NeedleFlips; RegionNeedles = c.RegionNeedles + f.RegionNeedles; RegionNeedleHits = c.RegionNeedleHits + f.RegionNeedleHits;
            MergeLambdaRequired = MathUtil.MaxExact(c.MergeLambdaRequired, f.MergeLambdaRequired);
            RayCount = Math.Max(c.RayCount, f.RayCount);
            if (CheckCanonical) CanonicalProblem = c.CanonicalProblem != "" ? c.CanonicalProblem : f.CanonicalProblem;
            Statuses result = (c.Status == Statuses.NoDaylight || f.Status == Statuses.NoDaylight) ? Statuses.NoDaylight : Statuses.Success;
            if (result == Statuses.NoDaylight) Message = c.Status == Statuses.NoDaylight ? "cut: " + c.Message : "fill: " + f.Message;
            if (BuildComposite == false)
                return result;

            // the composite of both: the terrain triangles that both runs cut get one part (SlopeComposite.Partner)
            checkCancel();
            // (a toe crossing's two catch points: on one toe segment, within 1e-4 of the toes' size, each the other's nearest)
            var toeBox = AxisAlignedBox2d.Empty;
            foreach (var t in Toes) foreach (var p in t.Points) toeBox.Contain(p.xy);
            var comp = new SlopeComposite(c.lastOverlay, Pieces.Count, c.UsedMinFeatureSize, CancelF) {
                CopyTerrain = CompositeKind == CompositeKinds.Full,
                Partner = new SlopeComposite(f.lastOverlay, Pieces.Count, f.UsedMinFeatureSize, CancelF) { GroupOffset = nc },
                SegmentOfGroup = Pieces.Select(p => ((long)p.Toe << 20) + p.Segment).ToArray(),
                PartnerSnapRadius = 1e-4 * toeBox.DiagonalLength,
                JoinHeight = 4 * (c.UsedToeLowering + f.UsedToeLowering), EndsApart = wideToeBand
            };
            // (a slope triangle of the mixed composite against its run's piece, fill mirrored)
            Action<int, Vector3d, Vector3d, Vector3d, bool[]> check_mixed = (g, a, b, cc, ok) => {
                bool fillPiece = g >= nc;
                if (fillPiece) { a.z = -a.z; b.z = -b.z; cc.z = -cc.z; }
                check_piece(fillPiece ? f.lastPieces[g - nc] : c.lastPieces[g], a, b, cc, out ok[0], out ok[1]);
            };
            comp.JoinCheck = (g, a, b, cc) => { var ok = new bool[2]; check_mixed(g, a, b, cc, ok); return ok[0]; };
            if (comp.Build() == false)
                return mixed_failed(Statuses.CompositeFailed, "composite: " + comp.Problem);
            // the clipped slope triangles of both get the exact check (O1), each with its run's piece (fill mirrored)
            var bad = new List<int>();
            foreach (int tid in comp.Region.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero;
                comp.Region.GetTriVertices(tid, ref a, ref b, ref cc);
                var ok = new bool[2];
                check_mixed(comp.Region.GetTriangleGroup(tid), a, b, cc, ok);
                if (ok[0] == false || ok[1] == false) bad.Add(tid);
            }
            // (final: each run raised its margin and lowering for its own region; the mixed one does not build again)
            if (bad.Count > 0) {
                ProblemTriangles = bad;
                return mixed_failed(Statuses.SlopeViolation, FormattableString.Invariant($"{bad.Count} triangles of the mixed composite's slope region failed the exact check"));
            }
            // the snap certificate of the mixed composite (TERRAIN.md 5.5): the larger of the two runs' budgets, which each
            // reserved Tolerance / 4 for it
            {
                double budget = MathUtil.MaxExact(c.SnapBudget, f.SnapBudget);
                double dev = comp.SnapDeviation(Tolerance - budget - comp.MaxJoin);
                // (and the heights joined at the toe crossings)
                if (comp.MaxJoin > 0) dev = ExactInterval.Up(dev + comp.MaxJoin);
                CatchMove = CatchLineMove(comp);
                SnapBudget = budget; SnapCertificate = dev; SnapTriangles = comp.SnapTriangles; SnapTriangleBounds = comp.SnapTriangleBounds; SnapStep = comp.SnapStep; SnapMoves = comp.SnapMoves;
                if (!(ExactInterval.Up(budget + dev) <= Tolerance))
                    return mixed_failed(Statuses.SlopeViolation, cert_message(comp, dev, budget));
            }
            CatchLines = comp.PlacedCatchLines().Concat(comp.Partner.PlacedCatchLines()).ToList();
            SlopeRegion = comp.Region;
            Composite = CompositeKind == CompositeKinds.Full ? comp.Composite : null;
            Replacement = CompositeKind == CompositeKinds.Replacement ? comp.Composite : null;
            ReplacedTerrainTriangles = comp.Replaced.ToList();
            CompositeTerrainVertices = comp.TerrainVertexOf;
            TerrainCompositeVertices = comp.CompositeVertexOf;
            return result;
        }

        Statuses compute()
        {
            if (Ramps != null && Ramps.Count > 0 && Direction != Directions.Cut)
                return fail(Statuses.NotImplemented, "ramps are cut only in R1 (TERRAIN_RAMPS.md): Direction must be Cut");
            if (Direction == Directions.Auto)
                return compute_auto();
            bool fill = Direction == Directions.Fill;
            if (Toes == null || Toes.Count == 0)
                return fail(Statuses.InvalidInput, "no toes");
            if (!(Tolerance > 0) || double.IsInfinity(Tolerance))
                return fail(Statuses.InvalidInput, "Tolerance must be positive and finite (no default)");
            if (!(SlopeMargin > 0) || !(SlopeMargin <= 0.01))
                return fail(Statuses.InvalidInput, "SlopeMargin must be in (0, 0.01]");
            if (MaxFanDirections < 16 || MaxFanDirections > 4096)
                return fail(Statuses.InvalidInput, "MaxFanDirections must be in [16, 4096]");
            if (!(TerrainVerticalUncertainty >= 0) || double.IsInfinity(TerrainVerticalUncertainty))
                return fail(Statuses.InvalidInput, "TerrainVerticalUncertainty must be >= 0 and finite");
            if (double.IsNaN(RequiredCatchLineAccuracy) == false && !(RequiredCatchLineAccuracy > 0 && RequiredCatchLineAccuracy < double.PositiveInfinity))
                return fail(Statuses.InvalidInput, "RequiredCatchLineAccuracy must be positive and finite (or NaN: none)");
            if (double.IsNaN(CatchLineWarningThreshold) || !(CatchLineWarningThreshold > 0))
                return fail(Statuses.InvalidInput, "CatchLineWarningThreshold must be positive (+infinity: none)");
            double heightLimit = HeightLimit;
            bool localLimit = Terrain != null && double.IsNaN(HeightLimit);
            capShiftsWithTolerance = localLimit;
            if (Terrain != null) {
                var swt = System.Diagnostics.Stopwatch.StartNew();
                Statuses ts = check_terrain();
                PhaseSeconds["terrain"] = swt.Elapsed.TotalSeconds;
                if (ts != Statuses.Success)
                    return ts;
            }
            if (Terrain != null && double.IsNaN(heightLimit)) {
                // above the highest terrain vertex (cut) and the toe, by Tolerance: the level line of the cap, at H - λ, is
                // then above the terrain by Tolerance - λ > 0 (λ is at most its bound, which the budget keeps below
                // Tolerance), also after rounding, so the region cannot reach it
                double ext = fill ? terrainZMin : terrainZMax, toeExt = fill ? double.MaxValue : double.MinValue;
                foreach (var toe in Toes)
                    if (toe != null && toe.Points != null)
                        foreach (var p in toe.Points) toeExt = fill ? Math.Min(toeExt, p.z) : Math.Max(toeExt, p.z);
                heightLimit = fill ? Math.Min(ext, toeExt) - Tolerance : Math.Max(ext, toeExt) + Tolerance;
            }
            if (MathUtil.IsFinite(heightLimit) == false)
                return fail(Statuses.InvalidInput, "HeightLimit must be finite (it may be NaN only with a Terrain)");

            // pieces and their points, mirrored for fill (z -> -z, exact)
            var pieces = new List<InPiece>();
            var toePts = new List<List<Vector3d>>();
            for (int t = 0; t < Toes.Count; ++t) {
                SlopeToe toe = Toes[t];
                if (toe == null || toe.Points == null)
                    return problem(t, -1, "toe without points");
                int n = toe.Points.Count;
                if (toe.Closed ? n < 3 : n < 2)
                    return problem(t, -1, "too few toe points");
                bool sideOk = toe.Closed ? (toe.Side == SlopeToe.Sides.Inside || toe.Side == SlopeToe.Sides.Outside)
                                         : (toe.Side == SlopeToe.Sides.Left || toe.Side == SlopeToe.Sides.Right);
                if (sideOk == false)
                    return problem(t, -1, toe.Closed ? "a closed toe needs Side Inside or Outside" : "an open toe needs Side Left or Right");
                var pts = new List<Vector3d>();
                for (int i = 0; i < n; ++i) {
                    Vector3d p = toe.Points[i];
                    if (MathUtil.IsFinite(p.x) == false || MathUtil.IsFinite(p.y) == false || MathUtil.IsFinite(p.z) == false)
                        return problem(t, i, "toe point not finite");
                    pts.Add(fill ? new Vector3d(p.x, p.y, -p.z) : p);
                }
                toePts.Add(pts);
                SlopeSpec[] start = fill ? toe.FillStart : toe.CutStart, end = fill ? toe.FillEnd : toe.CutEnd;
                int segs = toe.SegmentCount;
                if (start == null || start.Length != segs || (end != null && end.Length != segs))
                    return problem(t, -1, "one slope per segment start and end is needed for the direction");
                for (int i = 0; i < segs; ++i) {
                    Vector3d a = pts[i], b = pts[(i + 1) % n];
                    if (a.x == b.x && a.y == b.y)
                        return problem(t, i, "zero-length or vertical toe segment (in XY)");
                    if (start[i].IsValid == false)
                        return problem(t, i, "invalid slope");
                    if (end != null && (end[i].Kind != start[i].Kind || end[i].Value != start[i].Value))
                        return fail(Statuses.NotImplemented, FormattableString.Invariant($"toe {t} segment {i}: a slope that changes along a segment is not in phase 1a"));
                    pieces.Add(new InPiece() { Toe = t, Segment = i, A = a, B = b, Spec = start[i], S = start[i].S });
                }
            }
            if (Ramps != null && Ramps.Count > 0) {
                // (the ramps' pieces; with a terrain's local limit the slope is built above the roads' tops too)
                Statuses rs = prepare_ramps(pieces, toePts);
                if (rs != Statuses.Success)
                    return rs;
                if (localLimit)
                    heightLimit = Math.Max(heightLimit, pieces.Max(p => Math.Max(p.A.z, p.B.z)) + Tolerance);
                else if (!(pieces.All(p => p.Kind == 0 || (p.A.z < heightLimit && p.B.z < heightLimit))))
                    return ramp_problem(Statuses.InvalidInput, pieces.First(p => p.Kind != 0 && !(p.A.z < heightLimit && p.B.z < heightLimit)).Ramp, -1,
                                        "HeightLimit must be above the ramp");
            }
            double H = fill ? -heightLimit : heightLimit;
            foreach (var pc in pieces)
                if (!(pc.A.z < H && pc.B.z < H))
                    return problem(pc.Toe, pc.Segment, fill ? "HeightLimit must be below the toe" : "HeightLimit must be above the toe");

            string why;
            Index2i where;
            if (ToeGeometry.Validate(toePts, Toes.Select(x => x.Closed).ToList(), out why, out where) == false)
                return problem(where.a, where.b, why);

            straight_runs(pieces, toePts);
            if (localLimit == false)
                return attempts(pieces, toePts, H, fill);
            // A local height limit (TERRAIN_1C_PLAN.md): the slope is built up to the highest terrain near the toe and
            // raised while the region reaches it, at most to the global limit. A region that does not reach the cap
            // is the region of any higher cap (it is bounded by the catch line and the toe), so the result is that of
            // the global limit up to Tolerance (not bit for bit: facets, margins and λ depend on the cap through D_max),
            // with a smaller slope surface.
            double zMin = pieces.Min(p => Math.Min(p.A.z, p.B.z)), sMin = pieces.Min(p => p.S);
            var toeBox = AxisAlignedBox2d.Empty;
            foreach (var pts in toePts) foreach (var p in pts) toeBox.Contain(p.xy);
            ramp_box(ref toeBox);
            // (with the estimate, one pass over the terrain gives both: the class of reach 0 is the box itself; the reach
            // from the specified toe, not from the ramps' built heights as the budget's D0 (#861): an estimate, the raise
            // below decides)
            Func<double, double> upTo = CapEstimateRounds > 0 ? terrain_max_by_reach(toeBox, (H - zMin) / sMin, fill) : null;
            double hLocal = (upTo != null ? upTo(0) : local_terrain_max(toeBox, 0, fill)) + Tolerance;
            double toeMax = pieces.Max(p => Math.Max(p.A.z, p.B.z)) + Tolerance;
            hLocal = Math.Max(hLocal, toeMax);
            // the start, without a build: a slope of the specified ratio reaches a height h within (h - zMin) / sMin of the
            // toe, so where all terrain within that reach is below h - Tolerance (a fixed point of this iteration) such a
            // slope cannot reach a cap at h. The built surface is a little flatter (the margin δ, the facets, the rise of
            // sloped toe segments: its gradient bound Slb is below S), so this is an estimate that usually saves the
            // raise, not a guarantee; the raise below decides
            if (upTo != null) {
                for (int k = 0; k < CapEstimateRounds && hLocal < H; ++k) {
                    double next = upTo((hLocal - zMin) / sMin) + Tolerance;
                    if (!(next > hLocal)) break;
                    hLocal = next;
                }
            }
            while (true) {
                if (!(hLocal < H)) hLocal = H;
                capMayGrow = hLocal < H;
                CapRounds++;
                Statuses st;
                try { st = attempts(pieces, toePts, hLocal, fill); } finally { capMayGrow = false; }
                if (st != Statuses.NoDaylight || reachedCap == false || hLocal >= H)
                    return st;
                // twice the reach of this cap, and at least twice the height range
                double reach = 2 * (hLocal - zMin) / sMin;
                double next = local_terrain_max(toeBox, reach, fill) + Tolerance;
                hLocal = Math.Max(next, hLocal + (hLocal - zMin));
            }
        }

        // in one pass over the terrain triangles: a function of reach (up to maxReach) that is at least the highest
        // terrain point (fill: the lowest, mirrored) within that reach of the box. A triangle counts with its highest
        // corner at the distance of its XY bounding box (a triangle that meets the expanded box has its bounding box
        // meet it), its distance class rounded up: never below. (Vertices alone are not a bound: a triangle that
        // reaches into the box from outside is higher inside it than any vertex there.)
        Func<double, double> terrain_max_by_reach(AxisAlignedBox2d box, double maxReach, bool fill)
        {
            const int bins = 4096;
            var top = new double[bins + 1];
            for (int i = 0; i <= bins; ++i) top[i] = double.MinValue;
            double w = maxReach / bins;
            if (!(w > 0) || MathUtil.IsFinite(w) == false) return (r) => double.MaxValue;
            foreach (int t in Terrain.TriangleIndices()) {
                Index3i tv = Terrain.GetTriangle(t);
                Vector3d a = Terrain.GetVertex(tv.a), b = Terrain.GetVertex(tv.b), c = Terrain.GetVertex(tv.c);
                double minX = Math.Min(a.x, Math.Min(b.x, c.x)), maxX = Math.Max(a.x, Math.Max(b.x, c.x));
                double minY = Math.Min(a.y, Math.Min(b.y, c.y)), maxY = Math.Max(a.y, Math.Max(b.y, c.y));
                double d = Math.Max(Math.Max(box.Min.x - maxX, minX - box.Max.x), Math.Max(box.Min.y - maxY, minY - box.Max.y));
                int i = BinOf(d, w, bins);
                double z = fill ? -Math.Min(a.z, Math.Min(b.z, c.z)) : Math.Max(a.z, Math.Max(b.z, c.z));
                top[i] = Math.Max(top[i], z);
            }
            for (int i = 1; i <= bins; ++i) top[i] = Math.Max(top[i], top[i - 1]);
            return (r) => r >= maxReach ? top[bins] : top[BinOf(r, w, bins)];
        }

        /// <summary> the bin of a distance d >= 0 in bins of width w, 0..bins: 0 for d &lt;= 0 and for NaN, on every runtime </summary>
        internal static int BinOf(double d, double w, int bins)
        {
            return !(d > 0) ? 0 : (int)Math.Min(bins, Math.Ceiling(d / w));
        }

        bool undercutThroughDesign;

        // TERRAIN.md 5.5: each catch-line segment's horizontal uncertainty, (Tolerance + TerrainVerticalUncertainty) over the
        // gradient of S - T on its face plus the move of the composite's snapping (MinFeatureSize); a local linearized
        // estimate, for the warning threshold. RequiredCatchLineAccuracy is checked against the proven bound plus that move.
        // Fills the reports; 0: fine, 1: RequiredCatchLineAccuracy needs a smaller Tolerance (next), 2: not reachable (the
        // vertical uncertainty or a tangential contact alone exceeds it)
        int catch_line_accuracy(out double next)
        {
            next = Tolerance;
            bool required = double.IsNaN(RequiredCatchLineAccuracy) == false;
            int verdict = 0;
            double eps = Tolerance + Math.Max(0, TerrainVerticalUncertainty);
            for (int li = 0; li < CatchLines.Count; ++li) {
                CatchLine l = CatchLines[li];
                l.Uncertainty.Clear(); l.ProvenUncertainty.Clear();
                for (int i = 0; i < l.Gradient.Count; ++i) {
                    double g = l.Gradient[i];
                    double u = g > 0 ? eps / g + UsedMinFeatureSize : double.PositiveInfinity;
                    l.Uncertainty.Add(u);
                    if (u > CatchLineWarningThreshold) IllConditionedCatchLine.Add(new Index2i(li, i));
                    if (l.Tangential[i]) TangentialContact.Add(new Index2i(li, i));
                    // (the proven bound plus the snap's move, rounded up)
                    // (the composite's largest move of a catch point, measured: its own snap and merge, which can add up to almost
                    // 2 MinFeatureSize, the nudge, and in a mixed run the partner snap; 0 without a composite, which moves none)
                    double move = CatchMove;
                    // (rounded up; 0 stays 0, which scales with 2^k)
                    double pu = i < l.ProvenBand.Count ? (l.ProvenBand[i] + move == 0 ? 0 : ExactInterval.Up(l.ProvenBand[i] + move)) : double.PositiveInfinity;
                    l.ProvenUncertainty.Add(pu);
                    if (required && !(pu <= RequiredCatchLineAccuracy)) {
                        // the Tolerance that meets it here (with 10 % to spare), if any: the band, and so the bound, shrinks with
                        // Tolerance + TerrainVerticalUncertainty (the estimate's 1 / gradient)
                        double room = RequiredCatchLineAccuracy - UsedMinFeatureSize;
                        double t = (g > 0 && room > 0 && pu > UsedMinFeatureSize) ? 0.9 * (room * eps / (pu - UsedMinFeatureSize) - Math.Max(0, TerrainVerticalUncertainty)) : 0;
                        if (!(t > 0)) verdict = 2;
                        else { next = Math.Min(next, t); if (verdict == 0) verdict = 1; }
                    }
                }
            }
            // (the band without a segment nearby: a possible contact the bound does not cover; a smaller Tolerance narrows it)
            if (required && CatchLineBandWithoutLine.Count > 0) {
                next = Math.Min(next, 0.5 * Tolerance);
                if (verdict == 0) verdict = 1;
            }
            return verdict;
        }

        internal static StatusKinds kind_of(Statuses st, bool undercutThroughDesign)
        {
            switch (st) {
                case Statuses.Success: case Statuses.NoDaylight: return StatusKinds.None;
                case Statuses.InvalidInput: case Statuses.NotHeightField: return StatusKinds.InvalidInput;
                case Statuses.NotImplemented: return StatusKinds.UnsupportedByMethod;
                case Statuses.ToeSteeperThanSlope: case Statuses.RampNotOnWall: return StatusKinds.GeometricallyInfeasible;
                case Statuses.ToeUndercut: case Statuses.ToeOvertopped:
                    return undercutThroughDesign ? StatusKinds.UnsupportedByMethod : StatusKinds.GeometricallyInfeasible;
                case Statuses.SlopeViolation: case Statuses.CatchLineAccuracyNotReached: return StatusKinds.NotCertified;
                case Statuses.Cancelled: return StatusKinds.Cancelled;
                default: return StatusKinds.Internal;
            }
        }

        // The cone of piece c.Cause passes below toe segment c.Piece at c.At; its value there comes from the point p of
        // the cause's segment nearest to At, along the straight path p -> At. Through the design area: the path leaves p
        // or reaches At from the design side of its segment, or crosses a toe segment on the way (the method's cones pass
        // through the design area; a surface restricted to the slope side need not undercut). Otherwise the path runs on
        // the slope side, where every surface within the slope would undercut: infeasible.
        bool through_design_area(List<InPiece> pieces, SlopeMap.UndercutCause c)
        {
            InPiece po = pieces[c.Cause], pk = pieces[c.Piece];
            // (a ramp's road below a toe: the road is designed below the toe, which no surface within the slope fixes)
            if (po.Kind != 0) return false;
            Vector2d q = c.At;
            Vector2d a = po.A.xy, b = po.B.xy, d = b - a;
            double t = MathUtil.Clamp((q - a).Dot(d) / d.LengthSquared, 0, 1);
            Vector2d p = a + t * d;
            if (p.Distance(q) == 0) return false;
            // the slope side of a piece: left of its direction or right
            Func<InPiece, bool> slopeLeft = (pc) => {
                SlopeToe toe = Toes[pc.Toe];
                if (toe.Closed == false) return toe.Side == SlopeToe.Sides.Left;
                // (the orientation of the simple polygon, exact: Orient2d at its lowest vertex, lexicographically)
                var pts = toe.Points;
                int m = 0;
                for (int i = 1; i < pts.Count; ++i)
                    if (pts[i].x < pts[m].x || (pts[i].x == pts[m].x && pts[i].y < pts[m].y)) m = i;
                int ccw = ExactPredicates.Orient2d(pts[(m + pts.Count - 1) % pts.Count].xy, pts[m].xy, pts[(m + 1) % pts.Count].xy);
                return (toe.Side == SlopeToe.Sides.Inside) == (ccw > 0);
            };
            // (exact: the side of the path's other end against the line of the segment it starts from; p is the rounded
            // nearest point, the decisions are exact on these doubles)
            Func<InPiece, Vector2d, bool> intoDesign = (pc, other) => {
                int side = ExactPredicates.Orient2d(pc.A.xy, pc.B.xy, other);
                return slopeLeft(pc) ? side < 0 : side > 0;
            };
            if (intoDesign(po, q) || intoDesign(pk, p)) return true;
            // at an end of the cause's segment (a toe vertex) the slope side is a wedge: the path must stay on the slope
            // side of the other segment there too (conservative: either one says design, it is the method's limit)
            if (t == 0 || t == 1) {
                Vector2d corner = t == 0 ? po.A.xy : po.B.xy;
                foreach (InPiece pc in pieces)
                    // (not the undercut segment itself: q lies on it, and its side is the test of p above)
                    if (pc != po && pc != pk && pc.Toe == po.Toe && (pc.A.xy == corner || pc.B.xy == corner) && intoDesign(pc, q)) return true;
            }
            // a crossing or a touch of another toe segment on the way (a touch counts as through: conservative)
            foreach (InPiece pc in pieces) {
                if (pc == po || pc == pk) continue;
                Vector2d u = pc.A.xy, w = pc.B.xy;
                if (u == p || w == p || u == q || w == q) continue;     // (a segment that only meets the path at its ends)
                int o1 = ExactPredicates.Orient2d(p, q, u), o2 = ExactPredicates.Orient2d(p, q, w);
                int o3 = ExactPredicates.Orient2d(u, w, p), o4 = ExactPredicates.Orient2d(u, w, q);
                if (o1 * o2 <= 0 && o3 * o4 <= 0 && (o1 != 0 || o2 != 0 || o3 != 0 || o4 != 0)) return true;
                if (o1 == 0 && o2 == 0 && o3 == 0 && o4 == 0 && overlap_collinear(p, q, u, w)) return true;
            }
            // (open toes: a straight path on the slope side can leave the strip between the lateral limits, where nothing
            // is specified; it still counts as infeasible here, as the method treats the slope side as unbounded)
            return false;
        }

        // collinear segments pq and uw overlap (exact on the doubles: along the dominant axis)
        static bool overlap_collinear(Vector2d p, Vector2d q, Vector2d u, Vector2d w)
        {
            bool xs = Math.Abs(q.x - p.x) >= Math.Abs(q.y - p.y);
            double a0 = xs ? Math.Min(p.x, q.x) : Math.Min(p.y, q.y), a1 = xs ? Math.Max(p.x, q.x) : Math.Max(p.y, q.y);
            double b0 = xs ? Math.Min(u.x, w.x) : Math.Min(u.y, w.y), b1 = xs ? Math.Max(u.x, w.x) : Math.Max(u.y, w.y);
            return a0 <= b1 && b0 <= a1;
        }

        // the highest terrain vertex (fill: the lowest, mirrored) within 'reach' of the box
        double local_terrain_max(AxisAlignedBox2d box, double reach, bool fill)
        {
            box.Expand(reach);
            double m = double.MinValue;
            foreach (Vector3d v in Terrain.Vertices())
                if (box.Contains(v.xy)) m = Math.Max(m, fill ? -v.z : v.z);
            return m;
        }
    }
}
