// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// TerrainSlopeDesign: the attempts and reruns of a run (realization modes, toe band, flip scale)
namespace gs
{
    public partial class TerrainSlopeDesign
    {
        bool reachedCap, capMayGrow;

        // how far the realizations of this run go (#1539): 0 the plain ones, then strict ones (SlopeMap strict: slivers that the
        // rounding turned over or laid over a neighbour are dropped and stitched), then zip ones (zip_strips) after a
        // NonManifoldRealization; 1 and 2 start there, for the reruns of attempts()
        int realizationMode;
        // set by a realization with strict (not zip) rounding that left a crack
        bool crackAfterStrict;

        static bool turned_over(DMesh3 mesh, int t)
        {
            if (mesh.IsTriangle(t) == false) return false;
            Index3i tv = mesh.GetTriangle(t);
            return ExactPredicates.Orient2d(mesh.GetVertex(tv.a).xy, mesh.GetVertex(tv.b).xy, mesh.GetVertex(tv.c).xy) <= 0;
        }

        // (#1539: where the plain attempts end in SlopeViolation with a triangle that the rounding turned over, left in the realization
        // (it fails every margin), the attempts run again from the strict realization on; where a strict realization left a crack,
        // from the zip one on. Only after such a failure: a design that passes, also after raising the margin, gives the result it
        // always gave. The counters of the run (Attempts, Realizations, PredicateCalls, ...) add up over the reruns: they count
        // the work done; the problem lists (ProblemTriangles, AttemptProblemAltitudes) hold the last run's; a refused rerun leaves the plain run's diagnostics)
        // (where a toe has points inside a straight stretch, a refused design runs once more with the other choice in make_strips: lowered
        // strips where they were not, and not lowered where they were, and if that is refused too with the planes of each segment, as if there were
        // no straight stretch: a design that is built with those is never lost. A refusal keeps the first run's results and diagnostics)
        Statuses attempts(List<InPiece> pieces, List<List<Vector3d>> toePts, double H, bool fill)
        {
            if (straightPoints.Count == 0) return attempts_of_strips(pieces, toePts, H, fill);
            Statuses st;
            try {
                st = attempts_of_strips(pieces, toePts, H, fill);
            } catch (InvalidOperationException e) {      // (eg SlopeMap.NonManifoldRealization, a refusal as well)
                st = fail(Statuses.Failed, e.Message);
            }
            if (st != Statuses.SlopeViolation && st != Statuses.Failed && st != Statuses.CompositeFailed) return st;
            var kept = new Diagnostics(this);
            var results = keep_results();
            bool drops = pieces.Any(pc => pc.RunDrop > 0), noRuns = NoStraightRuns;
            for (int run = drops ? 0 : 1; run < 2; ++run) {
                try {
                    otherStripDrop = run == 0;
                    if (run == 1) { NoStraightRuns = true; straight_runs(pieces, toePts); }
                    FanTolerance = 0;
                    Message = ""; ProblemTriangles = new List<int>(); AttemptProblemAltitudes = new List<List<double>>();
                    Statuses again = attempts_of_strips(pieces, toePts, H, fill);
                    if (again == Statuses.Success || again == Statuses.NoDaylight) return again;
                } catch (InvalidOperationException) {
                    // (refused again)
                } finally {
                    otherStripDrop = false;
                    // (a further round of RequiredCatchLineAccuracy starts with the stretches again)
                    if (run == 1) { NoStraightRuns = noRuns; straight_runs(pieces, toePts); }
                }
            }
            results();
            kept.Restore(this);
            return fail(st, kept.Message);
        }

        bool otherStripDrop;

        Statuses attempts_of_strips(List<InPiece> pieces, List<List<Vector3d>> toePts, double H, bool fill)
        {
            flipScale = 1; UsedFlipScale = 1; lastRefusedBound = 0;
            useToeBand = ForceToeBand; regionViolation = false; UsedToeBand = 0;
            try {
                Statuses st = attempts_modes(pieces, toePts, H, fill);
                st = rerun_with_toe_band(st, pieces, toePts, H, fill);
                // (#1539, angle 301: a needle whose flip changes the surface by more than the reserved flip share, 2 sMax (r + e_xy),
                // cannot be removed, and its plane fails every margin. Only after a final SlopeViolation whose last build refused such
                // a flip, the attempts run again with the flip share scaled by F (FlipScaleFor: the power of two above 2 times the
                // largest refused bound over the share, at least 2^10, at most 2^20 = MaxFlipScaleLog2), the budgets counting the
                // scaled share (FlipExtra: mergeShare, fan directions, the lowering the flips need, the room of the band merges).
                // At most MaxFlipReruns reruns (the second only if a flip is still refused, with a larger F). Where the scaled
                // budgets no longer fit Tolerance (build: InvalidInput) or no flip is refused any more, the original SlopeViolation
                // and its diagnostics stay. Every other design: unchanged)
                if (st != Statuses.SlopeViolation || lastRefusedBound <= 0 || DisableFlipRerun) return st;
                var kept = new Diagnostics(this);
                for (int rerun = 0; rerun < MaxFlipReruns; ++rerun) {
                    double next = FlipScaleFor(FlipRatioTestFactor * lastRefusedBound / lastBaseFlipShare, flipScale);
                    if (rerun > 0 && !(next > flipScale)) break;
                    flipScale = next;
                    UsedFlipScale = flipScale;
                    // (B, the largest refused bound, and the share are of the last realization and the last build; if that build
                    // refused before it realized, they come from different builds, which the factor 2 of FlipScaleFor covers)
                    lastRefusedBound = 0;
                    Message = ""; ProblemTriangles = new List<int>(); AttemptProblemAltitudes = new List<List<double>>();
                    Statuses again = attempts_modes(pieces, toePts, H, fill);
                    if (again != Statuses.SlopeViolation && again != Statuses.Failed && again != Statuses.InvalidInput) return again;
                    if (again != Statuses.SlopeViolation || lastRefusedBound <= 0 || flipScale >= MaxFlipScale) break;
                }
                kept.Restore(this);
                return fail(Statuses.SlopeViolation, kept.Message);
            } finally { flipScale = 1; }
        }

        // (#3818: where the terrain is within the lowering λ of the cut or the fill surface, the cut and the fill region
        // are narrower than the rounding, and with Direction Auto they overlap (S_fill > S_cut by 2λ along the toe): the exact
        // check refuses the slivers, or the composite cannot be built (Direction Auto: mixed_failed). Only after a refusal the attempts run again with
        // the terrain within ToeBand of the slope counted as no work, and if that is refused too with a band wider than λ: at map coordinates with
        // LocalFrame λ is above ToeBand (the measured rounding, the offsets of points on a straight stretch), so that ground at the toe's height
        // still lies outside the band. Every design that passed before: unchanged)
        Statuses rerun_with_toe_band(Statuses st, List<InPiece> pieces, List<List<Vector3d>> toePts, double H, bool fill)
        {
            if (useToeBand || toe_band_may_help(st) == false) return st;
            var kept = new Diagnostics(this);
            var results = keep_results();
            double refused = lastRefusedBound;
            useToeBand = true;
            try {
                for (int wide = 0; wide < 2; ++wide) {
                    wideToeBand = wide == 1;
                    FanTolerance = 0;
                    Message = ""; ProblemTriangles = new List<int>(); AttemptProblemAltitudes = new List<List<double>>();
                    Statuses again = attempts_modes(pieces, toePts, H, fill);
                    if (again == Statuses.Success || again == Statuses.NoDaylight) return again;
                }
            } finally { wideToeBand = false; }
            // (the failure, its results and its diagnostics are those of the run without the band)
            useToeBand = false;
            UsedToeBand = 0;
            lastRefusedBound = refused;
            results();
            kept.Restore(this);
            return fail(st, kept.Message);
        }

        bool toe_band_may_help(Statuses st)
        {
            if (Terrain == null || BuildComposite == false || DisableToeBand) return false;
            return st == Statuses.SlopeViolation && regionViolation;
        }

        // the results a failed run leaves (CompositeFailed keeps the slope surface and the catch lines); call to put them back
        Action keep_results()
        {
            var surface = SlopeSurface; var lines = CatchLines; var band = CatchLineBandWithoutLine; var overlay = lastOverlay;
            var inPieces = lastPieces; var pcs = Pieces; double v = Volume, pa = PlanArea, sa = SlopeArea;
            var region = SlopeRegion; var composite = Composite; var replacement = Replacement; var replaced = ReplacedTerrainTriangles;
            var tv = CompositeTerrainVertices; var cv = TerrainCompositeVertices;
            double vc = CutVolume, vf = FillVolume, ac = CutArea, af = FillArea, slack = CatchLineBandSlack;
            var ill = IllConditionedCatchLine; var tangential = TangentialContact; var toeProblems = ToeProblems; var left = TerrainLeftAtToe; var across = SlopesAcrossToes;
            return () => {
                CutVolume = vc; FillVolume = vf; CutArea = ac; FillArea = af; CatchLineBandSlack = slack;
                IllConditionedCatchLine = ill; TangentialContact = tangential; ToeProblems = toeProblems; TerrainLeftAtToe = left; SlopesAcrossToes = across;
                SlopeSurface = surface; CatchLines = lines; CatchLineBandWithoutLine = band; lastOverlay = overlay;
                lastPieces = inPieces; Pieces = pcs; Volume = v; PlanArea = pa; SlopeArea = sa;
                SlopeRegion = region; Composite = composite; Replacement = replacement; ReplacedTerrainTriangles = replaced;
                CompositeTerrainVertices = tv; TerrainCompositeVertices = cv;
            };
        }

        // the diagnostics of a run that a rerun of attempts() overwrites, copied (the lists are rebuilt per run, never shared)
        sealed class Diagnostics
        {
            readonly string message; readonly List<int> problems; readonly List<List<double>> altitudes;
            readonly double mergeLambdaRequired, maxMergeDistance, usedMergeRadius, usedBandMergeRadius;
            readonly double maxSlopeRatio, slopeMargin, toeLowering, minFeature, facetAngle, fanTolerance, rampShare;
            readonly int merged, flips, bandMerges;
            public string Message { get { return message; } }
            public Diagnostics(TerrainSlopeDesign d)
            {
                message = d.Message;
                problems = new List<int>(d.ProblemTriangles);
                altitudes = d.AttemptProblemAltitudes.Select(l => new List<double>(l)).ToList();
                mergeLambdaRequired = d.MergeLambdaRequired; maxMergeDistance = d.MaxMergeDistance;
                usedMergeRadius = d.UsedMergeRadius; usedBandMergeRadius = d.UsedBandMergeRadius;
                maxSlopeRatio = d.MaxSlopeRatio; slopeMargin = d.UsedSlopeMargin; toeLowering = d.UsedToeLowering; minFeature = d.UsedMinFeatureSize;
                facetAngle = d.FacetAngle; fanTolerance = d.FanTolerance; rampShare = d.UsedRampShare;
                merged = d.MergedPositions; flips = d.NeedleFlips; bandMerges = d.BandMerges;
            }
            public void Restore(TerrainSlopeDesign d)
            {
                d.ProblemTriangles = problems; d.AttemptProblemAltitudes = altitudes;
                d.MergeLambdaRequired = mergeLambdaRequired; d.MaxMergeDistance = maxMergeDistance;
                d.UsedMergeRadius = usedMergeRadius; d.UsedBandMergeRadius = usedBandMergeRadius;
                d.MaxSlopeRatio = maxSlopeRatio; d.UsedSlopeMargin = slopeMargin; d.UsedToeLowering = toeLowering; d.UsedMinFeatureSize = minFeature;
                d.FacetAngle = facetAngle; d.FanTolerance = fanTolerance; d.UsedRampShare = rampShare;
                d.MergedPositions = merged; d.NeedleFlips = flips; d.BandMerges = bandMerges;
            }
        }

        // the scale F of a rerun: a power of two with F >= 2 ratio (ratio: the largest refused bound over the base flip share, so the
        // scaled share F * share covers it with room for the bound's growth in the rerun), above the last scale, within [2^10, 2^20]
        internal static double FlipScaleFor(double ratio, double last)
        {
            int k = MinFlipScaleLog2;
            while (k < MaxFlipScaleLog2 && CoreMath.Ldexp(1, k) < 2 * ratio) ++k;
            double f = CoreMath.Ldexp(1, k);
            while (f <= last && f < MaxFlipScale) f *= 2;
            return f;
        }
        // the repair lowering of a build with a scaled flip share: the F - 1 further shares on top (0 extra: the lowering itself)
        internal static double WithFlipExtra(double lowering, double flipExtra) { return flipExtra > 0 ? ExactInterval.Up(lowering + flipExtra) : lowering; }
        // whether a build with a scaled flip share may merge and flip: both repairs and the F - 1 further shares fit under lambdaBound
        internal static bool MayMerge(double repairLambda2, double flipExtra, double lambdaBound) { return WithFlipExtra(repairLambda2, flipExtra) <= lambdaBound; }
        // the room of the band merges under lambdaBound with a scaled flip share
        internal static double BandRoom(double lambdaBound, double flipExtra) { return flipExtra > 0 ? ExactInterval.Down(lambdaBound - flipExtra) : lambdaBound; }
        // (rerun_with_toe_band: whether this run counts terrain within ToeBand of the slope as no work, and whether a
        // triangle of the composite's region failed the exact check)
        bool useToeBand, regionViolation;
        // (the runs of Direction Auto, again with the band after the mixed composite failed)
        internal bool ForceToeBand;
        // (#3870, a mixed run whose first rerun failed too) the band is at least twice the lowering λ: where the ground crosses the toe's
        // height the cut's region then starts beyond the crossing and the fill's ends before it. With a smaller one both reach across it
        // by (λ - band) / the ground's slope, and terrain points at the crossing lie in both (SlopeComposite.EndsApart)
        bool wideToeBand;
        /// <summary> tests: the toe band of the last build (0: none) </summary>
        internal double UsedToeBand;
        /// <summary> tests: no rerun with the toe band (the behaviour before #3818) </summary>
        internal bool DisableToeBand;
        /// <summary> tests: the flip share FlipShare of the last build (the unit of the scale) </summary>
        internal double BaseFlipShare { get { return lastBaseFlipShare; } }
        /// <summary> tests: no rerun with a scaled flip share (the behaviour before #1539 for angle 301) </summary>
        internal bool DisableFlipRerun;
        internal const int MinFlipScaleLog2 = 10, MaxFlipScaleLog2 = 20, MaxFlipReruns = 2;

        // cache key for the simplified SlopeMap across realizationMode reruns inside one attempts_modes call (#2344):
        // realizationMode is only read by realize_and_check, so the simplified map for a given (delta, flipScale) is identical
        internal readonly struct MapCacheKey : IEquatable<MapCacheKey>
        {
            public readonly double Delta, FlipScale;
            public MapCacheKey(double delta, double flipScale) { Delta = delta; FlipScale = flipScale; }
            public bool Equals(MapCacheKey o) { return Delta == o.Delta && FlipScale == o.FlipScale; }
            public override bool Equals(object obj) { return obj is MapCacheKey k && Equals(k); }
            public override int GetHashCode() { unchecked { return Delta.GetHashCode() * 31 + FlipScale.GetHashCode(); } }
        }

        struct PieceBuildState
        {
            public Vector3d A, B, A1, B1;
            public double Sb;
            public Vector3d[] Support;
        }

        sealed class CachedBuild
        {
            public SlopeMap Map;
            public ExactSlopeKernel Kernel;
            public int Cap;
            public long InsertSplits;
            public double UsedRoadMargin;
            public List<RampNominal> RampNominal;
            public PieceBuildState[] PieceStates;
        }

        Dictionary<MapCacheKey, CachedBuild> modeMapCache;

        // the plain, strict and zip realizations (see realizationMode)
        Statuses attempts_modes(List<InPiece> pieces, List<List<Vector3d>> toePts, double H, bool fill)
        {
            Statuses st;
            var cache = new Dictionary<MapCacheKey, CachedBuild>();
            modeMapCache = cache;
            try {
                realizationMode = 0;
                for (; ; ) {
                    sawTurnedOver = false; crackAfterStrict = false;
                    st = attempts_once(pieces, toePts, H, fill);
                    if (st != Statuses.SlopeViolation && st != Statuses.Failed) return st;
                    if (realizationMode <= 1 && crackAfterStrict) { realizationMode = 2; AttemptProblemAltitudes = new List<List<double>>(); ProblemTriangles = new List<int>(); continue; }
                    if (realizationMode == 0 && st == Statuses.SlopeViolation && sawTurnedOver) { realizationMode = 1; AttemptProblemAltitudes = new List<List<double>>(); ProblemTriangles = new List<int>(); continue; }
                    return st;
                }
            } finally {
                realizationMode = 0;
                cache.Clear();
                modeMapCache = null;
            }
        }

        // (a triangle with Orient2d <= 0 counts: a collinear one as well as a clockwise one)
        bool sawTurnedOver;

        Statuses attempts_once(List<InPiece> pieces, List<List<Vector3d>> toePts, double H, bool fill)
        {
            // margins (TERRAIN.md 5.4, plan "Departures" 1)
            // the check decides (5.4): a support failure (ii) raises the toe lowering λ to what the realized output
            // needs, measured; a slope or orientation failure raises the margin δ
            double delta = SlopeMargin, lambdaReq = -1;
            string certFail = null;
            bool threw = false;
            // (the region needles of this margin: a rebuild at the same margin, RebuildForEachLowering, keeps them)
            var regionNeedles = new HashSet<XYEdge>();
            for (int attempt = 0; ; ++attempt) {
                checkCancel();
                BuildResult br;
                composeThrown = null;
                bool prevThrew = threw; threw = false;
                Statuses st = build(pieces, toePts, H, delta, lambdaReq, fill, out br, regionNeedles);
                // (#2335: an exception of the composite's build in an attempt that has a larger margin left is a failed attempt, recorded: the margin
                // is raised and the next attempt runs; the last attempt's failure is the result)
                if (st == Statuses.CompositeFailed && composeThrown != null) {
                    // (numbered over the whole run: the strict and zip reruns of attempts_modes start their margins again, but Attempts goes on)
                    string mode = realizationMode == 1 ? " (strict realization)" : realizationMode == 2 ? " (zip realization)" : "";
                    AttemptFailures.Add(FormattableString.Invariant($"attempt {Attempts}{mode}, margin {delta:G3}: {composeThrown}"));
                    if (attempt < 7 && delta * 8 <= 1e-3) {
                        threw = true;
                        delta *= 8;
                        regionNeedles = new HashSet<XYEdge>();
                        lambdaReq = -1;
                        continue;
                    }
                }
                if (attempt > 0 && st == Statuses.InvalidInput && prevThrew) {
                    // (the attempts before ended in exceptions of the composite's build, not in failed checks: that is what failed)
                    string whyNot = FanTolerance > 0 ? FormattableString.Invariant($"a larger margin needs more than {MaxFanDirections} cone facets per turn (they fit from Tolerance {FanTolerance:R})") : "a larger margin does not fit into Tolerance";
                    return fail(Statuses.CompositeFailed, "composite: the attempts ended in exceptions of the build; " + whyNot);
                }
                if (attempt > 0 && st == Statuses.InvalidInput) {
                    // (a larger margin whose facets need more than MaxFanDirections: said so, with the Tolerance they fit from)
                    string why = FanTolerance > 0 ? FormattableString.Invariant($"; a larger margin needs more than {MaxFanDirections} cone facets per turn (they fit from Tolerance {FanTolerance:R})")
                                                  : "; a larger margin does not fit into Tolerance";
                    return fail(Statuses.SlopeViolation, (certFail ?? FormattableString.Invariant($"{ProblemTriangles.Count} triangles failed the exact check")) + why);
                }
                if (st != Statuses.SlopeViolation) {
                    if (st == Statuses.Success || st == Statuses.NoDaylight || st == Statuses.CompositeFailed) {
                        SlopeSurface = br.Mesh;
                        CatchLines = br.CatchLines;
                        CatchLineBandWithoutLine = br.BandWithoutLine;
                        TerrainLeftAtToe = br.LeftAtToe; SlopesAcrossToes = br.AcrossToes;
                        lastOverlay = br.Overlay; lastPieces = pieces;
                        SlopeRegion = br.Region;
                        Composite = CompositeKind == CompositeKinds.Full ? br.Composite : null;
                        Replacement = CompositeKind == CompositeKinds.Replacement ? br.Composite : null;
                        ReplacedTerrainTriangles = br.Replaced ?? new List<int>();
                        CompositeTerrainVertices = br.TerrainVertexOf;
                        TerrainCompositeVertices = br.CompositeVertexOf;
                        Pieces = pieces.Select(p => new SlopePiece() {
                            Toe = p.Toe, Segment = p.Segment, Spec = p.Spec, Direction = fill ? Directions.Fill : Directions.Cut,
                            Kind = p.Kind == 0 ? SlopePiece.Kinds.Slope : (p.Kind == 1 ? SlopePiece.Kinds.Road : SlopePiece.Kinds.RampWall),
                            Ramp = p.Ramp, Bend = p.Bend,
                            P0 = fill ? new Vector3d(p.A.x, p.A.y, -p.A.z) : p.A, P1 = fill ? new Vector3d(p.B.x, p.B.y, -p.B.z) : p.B
                        }).ToList();
                        // (assigned per build: a raised cap or another accuracy round builds again)
                        Volume = PlanArea = SlopeArea = 0;
                        if (br.Volumes != null)
                            for (int i = 0; i < Pieces.Count; ++i) {
                                Pieces[i].Volume = br.Volumes[i]; Pieces[i].PlanArea = br.PlanAreas[i]; Pieces[i].SlopeArea = br.SlopeAreas[i];
                                Volume += br.Volumes[i]; PlanArea += br.PlanAreas[i]; SlopeArea += br.SlopeAreas[i];
                            }
                    }
                    return st;
                }
                ProblemTriangles = br.Bad;
                certFail = br.CertFail;
                // (the altitudes on the mesh the ids are of: the realization, or the clipped region of the composite)
                if (br.BadMesh != null)
                    AttemptProblemAltitudes.Add(br.Bad.Select(t => SlopeMap.TriangleAltitude(br.BadMesh, t)).ToList());
                if (br.BadMesh != null && br.Bad.Any(t => turned_over(br.BadMesh, t))) sawTurnedOver = true;
                if (br.RebuildLambda > 0) {
                    lambdaReq = br.RebuildLambda;
                    continue;
                }
                // (the build raised λ itself, by realizing again; what is left needs a larger margin δ and a new build)
                if (attempt >= 7 || delta * 8 > 1e-3)
                    return fail(Statuses.SlopeViolation, br.CertFail ?? FormattableString.Invariant($"{br.Bad.Count} triangles failed the exact check"));
                delta *= 8;
                regionNeedles = new HashSet<XYEdge>();
                // (the measured lowering is kept; the next build caps it at its own bound)
                lambdaReq = Math.Max(br.Lambda, (br.MaxExcess > 0 && 4 * br.MaxExcess <= br.LambdaBound) ? Math.Max(2 * br.Lambda, 4 * br.MaxExcess) : -1);
            }
        }

        // the collapses of a build's first realization, made again by the later ones (TERRAIN.md 5.4)
        sealed class CollapseRecord
        {
            public List<Vector2d[]> Made;
            // the short edges (their ends in XY, XYEdge) of the realized triangles whose clipped parts in the composite's region
            // failed the exact check: the band merge takes a triangle with such an edge as failing on the later realizations
            // at this margin (TERRAIN.md 5.5). Owned by the margin's attempts, so a rebuild at the same margin keeps them
            public HashSet<XYEdge> RegionNeedles = new HashSet<XYEdge>();
        }

        // an edge in XY, independent of the order of its ends (-0 is +0)
        internal struct XYEdge : IEquatable<XYEdge>
        {
            readonly Vector2d a, b;
            public XYEdge(Vector2d p, Vector2d q)
            {
                p.x += 0.0; p.y += 0.0; q.x += 0.0; q.y += 0.0;
                if (q.CompareTo(p) < 0) { Vector2d t = p; p = q; q = t; }
                a = p; b = q;
            }
            public bool Equals(XYEdge o) { return a == o.a && b == o.b; }
            public override bool Equals(object obj) { return obj is XYEdge k && Equals(k); }
            public override int GetHashCode() { unchecked { return a.GetHashCode() * 31 + b.GetHashCode(); } }
        }

        sealed class BuildResult
        {
            public DMesh3 Mesh;
            public List<int> Bad = new List<int>();
            // the mesh Bad's triangle ids are of (the realization, or the composite's clipped region)
            public DMesh3 BadMesh;
            public int SlopeFailures;          // slope (i) or XY orientation
            public double MaxExcess;           // largest height of a failing triangle's plane above its toe ends (ii)
            public double Lambda, LambdaBound;
            public double MergeLambda;
            public int NewRegionNeedles;       // short edges of realized triangles newly taken as failing by the band merge (their region parts failed)
            public double RebuildLambda;       // RebuildForEachLowering: build again with this lowering         // > 0: build again with at least this lowering (the realization merged)
            public List<CatchLine> CatchLines = new List<CatchLine>();
            public List<AxisAlignedBox2d> BandWithoutLine = new List<AxisAlignedBox2d>();
            public List<Vector3d> LeftAtToe = new List<Vector3d>();
            public List<Index2i> AcrossToes = new List<Index2i>();
            public DMesh3 Region, Composite;
            public SlopeTerrainOverlay Overlay;
            public List<int> Replaced;
            public string CertFail;
            public int[] TerrainVertexOf, CompositeVertexOf;
            public double[] Volumes, PlanAreas, SlopeAreas;
        }

        double terrainZMin, terrainZMax;

        Statuses check_terrain()
        {
            terrainZMin = double.MaxValue; terrainZMax = double.MinValue;
            foreach (Vector3d v in Terrain.Vertices()) {
                if (MathUtil.IsFinite(v.x) == false || MathUtil.IsFinite(v.y) == false || MathUtil.IsFinite(v.z) == false)
                    return fail(Statuses.InvalidInput, "a terrain vertex is not finite");
                terrainZMin = Math.Min(terrainZMin, v.z); terrainZMax = Math.Max(terrainZMax, v.z);
            }
            if (Terrain.TriangleCount == 0)
                return fail(Statuses.InvalidInput, "the terrain has no triangles");
            // (degenerate and overlapping triangles are found by the overlay, under the slope surface, where they matter)
            return Statuses.Success;
        }

        Statuses problem(int toe, int segment, string message)
        {
            ToeProblems.Add(new Index2i(toe, segment));
            return fail(Statuses.InvalidInput, FormattableString.Invariant($"toe {toe}") + (segment >= 0 ? FormattableString.Invariant($" at {segment}") : "") + ": " + message);
        }

        void checkCancel()
        {
            if (CancelF != null && CancelF())
                throw new OperationCanceledException();
        }

        static double ulp(double x)
        {
            x = Math.Abs(x);
            return ExactInterval.Up(x) - x;
        }
    }
}
