// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// TerrainSlopeDesign: one build (frame, planes, domain, insertion) with the straight stretches, strips, fans and their reach
namespace gs
{
    public partial class TerrainSlopeDesign
    {
        // ---------------------------------------------------------------- one build

        Statuses build(List<InPiece> pieces, List<List<Vector3d>> toePts, double H, double delta, double lambdaReq, bool fill,
                       out BuildResult br, HashSet<XYEdge> regionNeedles)
        {
            br = new BuildResult();
            ToeProblems.Clear();
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Action<string> phase = (name) => {
                double t;
                PhaseSeconds.TryGetValue(name, out t);
                PhaseSeconds[name] = t + sw.Elapsed.TotalSeconds;
                sw.Restart();
            };

            // extent and numerical resolution of the output
            double sMin = pieces.Min(p => p.S), sMax = pieces.Max(p => p.S);
            double zMin = pieces.Min(p => Math.Min(p.A.z, p.B.z));
            var toeBox = AxisAlignedBox2d.Empty;
            foreach (var pts in toePts) foreach (var p in pts) toeBox.Contain(p.xy);
            ramp_box(ref toeBox);
            // (the output coordinates and heights are rounded to nearest from the exact values, ExactSlopeKernel.Rounded /
            // Height: half an ulp; one ulp is counted. Heights near the lowered toe can exceed maxZ a little: ulp(2 maxZ))
            double D0, maxXY, exy, eeval, rampShare, reachLowered;
            if (reach_and_resolution(pieces, toeBox, H, delta, out D0, out maxXY, out exy, out eeval, out rampShare, out reachLowered) == false)
                return MathUtil.IsFinite(rampShare) ? fail(Statuses.Failed, "the reach of the lowered ramps does not converge")
                                                    : fail(Statuses.InvalidInput, "the slopes are too gentle for the height: the reach is not finite");
            double minFeature = 2 * (8 * exy + 4 * eeval / sMin) / delta;
            double ez = 2 * sMax * exy + eeval;
            // (the realization error of a stored height, TERRAIN.md 5.4: the slack of the catch-line bound's band, 5.5)
            lastEz = ExactInterval.Up(ExactInterval.Up(2 * sMax * exy) + eeval);
            if (MathUtil.IsFinite(D0) == false || MathUtil.IsFinite(maxXY + 4 * D0) == false)
                return fail(Statuses.InvalidInput, "the slopes are too gentle for the height: the reach is not finite");
            // the bound of the toe lowering for triangles with altitudes of at least MinFeatureSize (plan, departure 1);
            // it is reserved in the tolerance budget, but the toe is lowered only by what the output needs (measured)
            double lambdaBound = 2 * ez * (1 + 4 * 1.1 * D0 / minFeature) + straightDrop;
            double lambda = (lambdaReq >= 0) ? lambdaReq : 4 * ez + straightDrop;     // (the rounding of one vertex; raised by measurement)
            if (lambda > lambdaBound) lambda = lambdaBound;
            br.Lambda = lambda; br.LambdaBound = lambdaBound;
            UsedSlopeMargin = delta; UsedMinFeatureSize = minFeature; UsedToeLowering = lambda;

            // tolerance budget: lowering, slope margin, cone facets (TERRAIN.md 5.1)
            // (and the vertices merged within 64 ulps by the realization: z, the lowest plane of all of them, is at most
            // sMax times the distance below the surface at the kept position)
            // (the triangles of a merged vertex leave their cells: below S̃ by at most 4 sMax (r + e_xy), above by at
            // most 2 sMax (r + e_xy) plus the rounding of a vertex, which the toe lowering covers, see MergeLambda;
            // r = 64 e_xy. Derivation, for a triangle whose vertex p moved to q with barycentric weight w at x: with
            // y = x - w (q - p), a point of the unmoved triangle, z_tri(x) - S̃(x) = [l_f(y) - S̃(y)] + w (z_q - l_f(p))
            // - (S̃(x) - S̃(y)), and |S̃(x) - S̃(y)| <= sMax w r; below, z_q - l_f(p) >= -3 sMax r - O(e_xy), above,
            // z_q <= S̃(q) + O(e_xy) (TERRAIN_1B_PLAN.md, reviews))
            double mergeRadius = MergeRadius(exy);
            // (a rerun with the flip share scaled by F, #1539: the budget counts the F - 1 further shares: the same sum as the check below
            // that the cone facets keep a positive share of Tolerance, so the total stays within Tolerance at every F, or the build refuses)
            double flipExtra = FlipExtra(exy, sMax, flipScale > 1 ? flipScale * FlipScaleTestFactor : 1);
            double mergeShare = WithFlipExtra(MergeShare(exy, sMax), flipExtra);
            lastBaseFlipShare = FlipShare(exy, sMax);
            // (on a terrain, Tolerance / 4 is reserved for the move of the composite's catch points, which its certificate
            // checks (TERRAIN.md 5.4); also without a composite, so the slope surface does not depend on BuildComposite)
            double snapShare = Terrain != null ? Tolerance / 4 : 0;
            // (a ramp's road is built flatter than its grade and its outer edge wider than Width: the road and the wall above
            // it lie below the specified ones by at most the ramp's share, TERRAIN_RAMPS.md, "Margins"; reach_and_resolution
            // computed it, and D0 from the lowest built height, #861)
            if (RampGradeTooSmall >= 0)
                return ramp_problem(Statuses.InvalidInput, RampGradeTooSmall, -1, FormattableString.Invariant($"the grade is too small for the slope margin (below {2 * RoadMargin(delta, sMin):G3})"));
            UsedRampShare = rampShare;
            double withoutRamps = lambdaBound + delta * sMax * 1.1 * D0 + mergeShare + snapShare;
            double facetShare = Tolerance - withoutRamps - rampShare;
            if (!(facetShare > 0)) {
                if (rampShare > 0 && Tolerance - withoutRamps > 0)
                    return fail(Statuses.InvalidInput, FormattableString.Invariant($"the ramp is too long or too wide for Tolerance {Tolerance}: its share is {rampShare:G3} (the road's grade margin {RampShareRoad:G3}, the outer edge's widening {RampShareWidth:G3}; TERRAIN_RAMPS.md, \"Margins\"), the numerical margins without it {withoutRamps:G3}"));
                return fail(Statuses.InvalidInput, FormattableString.Invariant($"Tolerance {Tolerance} is below the numerical margins ({withoutRamps + rampShare:G3})"));
            }
            // toe segments below the feature size at the largest margin (1e-3) cannot be realized
            double minFeatureMax = 2 * (8 * exy + 4 * eeval / sMin) / 1e-3;
            foreach (var pc in pieces)
                if (pc.Kind == 0 && pc.A.xy.Distance(pc.B.xy) < minFeatureMax) {
                    ToeProblems.Add(new Index2i(pc.Toe, pc.Segment));
                    return fail(Statuses.InvalidInput, FormattableString.Invariant($"toe {pc.Toe} segment {pc.Segment} is shorter than the smallest feature that can be realized ({minFeatureMax:G3})"));
                }
            // a direction is at most 3/4 theta from its nearest tangent plane (the grid is theta, and a grid direction
            // within theta / 2 of a strip direction is dropped), so the facet error is s D (1 - cos(3/4 theta))
            int nTheta = FanDirections(facetShare, sMax * 1.1 * D0, MaxFanDirections);
            // (the budget again, as the naming below computes it: the same expressions, so the same count)
            if (fan_directions_at(pieces, toePts, H, delta, Tolerance) != nTheta)
                throw new InvalidOperationException("the facet budget of the naming differs from the build's");
            if (nTheta < 0) {
                // (the facets need more than MaxFanDirections directions per cone: the insertion's time grows faster than
                // linearly in their number (#808), so the design is refused, naming a Tolerance t whose facets fit at this
                // margin. With a cap from the terrain (no HeightLimit) the cap is the terrain's height plus Tolerance, so
                // D0 and the margins grow with t: the budget is evaluated at the cap shifted by t - Tolerance, a fixed point
                // that the search reaches from the estimate at this build's D0. A later raise of the cap, where the region
                // reaches it, may need more: that build names its own)
                double margins = lambdaBound + delta * sMax * 1.1 * D0 + mergeShare + rampShare;
                double t = (margins + sMax * 1.1 * D0 * (1 - CoreMath.Cos(0.75 * 2 * Math.PI / MaxFanDirections))) / (Terrain != null ? 0.75 : 1);
                bool fits = false;
                for (int i = 0; i < 400 && MathUtil.IsFinite(t); ++i) {
                    if (fan_directions_at(pieces, toePts, capShiftsWithTolerance ? H - Tolerance + t : H, delta, t) >= 0) { fits = true; break; }
                    // (the step 2^(i / 8 - 30), exact: a growth from about 1e-9 to 2^20)
                    int e = i / 8 - 30;
                    t *= 1 + (e >= 0 ? (double)(1L << e) : 1.0 / (1L << -e));
                }
                // (none: with a cap from the terrain the facet share over the facets' scale tends to about
                // 0.75 sMin (1 - δ) / (1.1 sMax) - δ as t grows, which slopes far apart keep below what the bound needs)
                FanTolerance = fits ? t : 0;
                string head = FormattableString.Invariant($"Tolerance {Tolerance} needs more than {MaxFanDirections} cone facets per turn (the numerical margins are {margins + snapShare:G3})");
                return fail(Statuses.InvalidInput, head + (fits ? FacetsFitFrom + t.ToString("R", System.Globalization.CultureInfo.InvariantCulture) : NoFit));
            }
            if (fanCheckOnly)
                return fail(Statuses.InvalidInput, FacetsChecked);
            double theta = 2 * Math.PI / nTheta;
            FacetAngle = theta;
            // the band merge (TERRAIN.md 5.4, "Repair of the band") within the facet share's slack: the facets need
            // s D (1 - cos(3/4 theta)) at the rounded angle, at most their share; the rest takes the band merge's part
            // below S̃, 4 sMax (r + l + e_xy). A lower bound of the slack: 1 - cos is exact (Sterbenz, cos >= cos(3 pi / 32)
            // > 1/2); the cosine is counted as off by up to 2^-49 (8 ulps of 1; CoreMath.Cos is correctly rounded, within
            // 2^-54 here, the rest is margin, kept from the time of Math.Cos); each product and the difference are
            // rounded outwards. It scales with 2^k bit for bit (scale-free factor, exact power-of-two scaling of the rest)
            double oneMinusCos = ExactInterval.Up((1 - CoreMath.Cos(0.75 * theta)) + CoreMath.Ldexp(1, -49));
            double facetNeed = ExactInterval.Up(ExactInterval.Up(ExactInterval.Up(sMax * 1.1) * D0) * oneMinusCos);
            double facetSlack = ExactInterval.Down(facetShare - facetNeed);
            {
                double deltaTerm = ExactInterval.Up(ExactInterval.Up(ExactInterval.Up(delta * sMax) * 1.1) * D0);
                snapBaseWithoutRamps = ExactInterval.Up(ExactInterval.Up(ExactInterval.Up(lambdaBound + deltaTerm) + mergeShare) + facetNeed);
                snapBase = ExactInterval.Up(snapBaseWithoutRamps + rampShare);
                snapSMax = sMax; snapExy = exy; snapMergeRadius = mergeRadius;
            }
            // (#3818: the depth of a region as wide as the smallest feature that can be realized, so what is deeper than the
            // band is wide enough for the check; ulps and powers of two only, so it scales with 2^k)
            UsedToeBand = useToeBand ? ToeBand(sMax, minFeatureMax) : 0;
            double bandRadius = BandMergeRadius(exy, ez, sMax, minFeature, facetSlack, BandRoom(lambdaBound, flipExtra));
            UsedMergeRadius = mergeRadius; UsedBandMergeRadius = bandRadius;
            // (the reach does not depend on λ: the map is built once per margin δ)
            double dMax = (H - zMin + reachLowered + lambdaBound) / (sMin * (1 - delta) * CoreMath.Cos(theta)) * 1.01;

            // The toe lowering λ (TERRAIN_1C_PLAN.md, idea A). Lowering every plane by λ leaves the line of any two
            // planes unchanged (Nz_a D_b - Nz_b D_a does not change when both D grow by λ Nz), so the map is built once
            // from the specified toe and realized with z lowered by λ, exactly rounded; a larger λ costs a realization,
            // not a build. The cap is lowered with the planes (else the map's lines with the cap would move), so the surface
            // ends at H - λ, never above H. The checks at construction (slope, support of a plane at its piece's ends,
            // undercut against Tolerance) compare plane and toe heights, so they do not depend on λ either.

            ExactSlopeKernel kernel;
            SlopeMap builtMap;
            int cap;
            bool useCache = EnableModeMapCache && modeMapCache != null && RebuildForEachLowering == false
                            && AfterInsert == null && AfterSimplify == null && ReinsertAfterSimplify == false;
            var cacheKey = new MapCacheKey(delta, flipScale);
            CachedBuild cached = null;
            if (useCache && modeMapCache.TryGetValue(cacheKey, out cached)) {
                // (realizationMode == 2 is the final mode: evict on hit so no dead map lingers)
                if (realizationMode == 2)
                    modeMapCache.Remove(cacheKey);
                kernel = cached.Kernel;
                UsedKernelOrigin = kernel.Origin;
                builtMap = cached.Map;
                cap = cached.Cap;
                UsedRoadMargin = cached.UsedRoadMargin;
                rampNominal = cached.RampNominal != null ? new List<RampNominal>(cached.RampNominal) : null;
                for (int k = 0; k < pieces.Count; ++k) {
                    PieceBuildState ps = cached.PieceStates[k];
                    pieces[k].A = ps.A; pieces[k].B = ps.B; pieces[k].A1 = ps.A1; pieces[k].B1 = ps.B1;
                    pieces[k].Sb = ps.Sb; pieces[k].Support = ps.Support;
                }
                InsertSplits = cached.InsertSplits;
                RayCount = Math.Max(RayCount, builtMap.RayCount);
                UndercutCauses = new List<SlopeMap.UndercutCause>();
                ModeMapCacheHits++;
                sw.Restart();
            } else {
                var originBox = toeBox;
                originBox.Expand(1.05 * dMax + 1e-6 * toeBox.MaxDim);
                Vector2d kernelOrigin = kernel_origin(toeBox, originBox, toePts);
                UsedKernelOrigin = kernelOrigin;
                kernel = new ExactSlopeKernel(kernelOrigin);
                // planes of the pieces: the strips first, then the cone tangents, which know the strips at their apex
                double rFan = 1;
                while (rFan < dMax) rFan *= 2;
                while (rFan > 2 * dMax) rFan *= 0.5;
                var stripsAt = new Dictionary<Vector3d, List<StripRef>>();
                foreach (var pc in pieces) {
                    checkCancel();
                    if (pc.Kind != 0) continue;
                    // (a new build: no planes of an earlier attempt, whose kernel is gone)
                    pc.Strip.Clear(); pc.FanA.Clear(); pc.FanB.Clear(); pc.AngA.Clear(); pc.AngB.Clear();
                    pc.A1 = new Vector3d(pc.A.x, pc.A.y, pc.A.z - pc.DropA); pc.B1 = new Vector3d(pc.B.x, pc.B.y, pc.B.z - pc.DropB);
                    pc.Sb = pc.S * (1 - delta);
                    Statuses ps = make_strips(kernel, pc, stripsAt);
                    if (ps != Statuses.Success)
                        return ps;
                }
                if (rampNominal != null) rampNominal.Clear();
                if (pieces.Any(p => p.Kind != 0)) {
                    Statuses rs = build_ramps(kernel, pieces, delta, sMin, theta, nTheta, rFan, H, dMax, minFeatureMax);
                    if (rs != Statuses.Success)
                        return rs;
                }
                foreach (var pc in pieces) {
                    if (pc.Kind != 0) continue;
                    make_fans(kernel, pc, theta, nTheta, rFan, stripsAt);
                    double r = (H - Math.Min(pc.A1.z, pc.B1.z)) / pc.Slb * 1.01 + 1e-9 * dMax;
                    var box = new AxisAlignedBox2d(pc.A.xy, pc.A.xy);
                    box.Contain(pc.B.xy);
                    box.Expand(r);
                    pc.Reach = box;
                }

                phase("planes");
                // the domain, a planar map of convex faces
                var box2 = toeBox;
                box2.Expand(1.05 * dMax + 1e-6 * toeBox.MaxDim);
                var map = new SlopeMap(kernel) { StraightPoints = straightPoints, StraightEnds = straightEnds };
                // (where the planes at such a point meet the strip: within its drop over the slope of the flattest of them against the strip)
                foreach (var p in straightPoints) p.Radius = Math.Min(1e-4 * Tolerance, 16 * p.Drop / (sMin * CoreMath.Sin(0.5 * theta)));
                string why;
                Index2i where;
                if (map.BuildDomain(toePts, Toes.Select(t => t.Closed).ToList(), Toes.Select(t => t.Side).ToList(), box2, out why, out where, Tolerance) == false) {
                    ToeProblems.Add(where);
                    return fail(Statuses.InvalidInput, why);
                }
                cap = kernel.AddHorizontalPlane(H);
                map.LabelDomain(cap);
                map.Compacting = CompactDuringInsert;
                map.PartSectors = PartSectors;
                map.NoPrefilters = NoPrefilters;

                phase("domain");
                // insert the pieces, in a random order (the expected work of an incremental envelope; the result does not
                // depend on the order: ties go to the lower plane id, and Simplify makes the canonical partition)
                int[] order = InsertionOrder != null ? InsertionOrder(pieces.Count) : shuffled(pieces.Count, InsertionSeed);
                foreach (int k in order) {
                    checkCancel();
                    if (pieces[k].Kind == 2) continue;
                    if (pieces[k].Kind == 1) {
                        RampUnit u = pieces[k].Unit;
                        map.InsertPolygonPiece(k, k + 1, u.RoadPlane, u.Walls, u.Apexes, u.Fans, u.Angles, u.Box, u.ZMin, u.Slb, u.Reach, theta, u.Apexes);
                        if (CompactDuringInsert) map.Compact();
                        if (AfterInsert != null) AfterInsert(map);
                        continue;
                    }
                    map.InsertPiece(k, pieces[k].Strip, pieces[k].FanA, pieces[k].AngA, pieces[k].FanB, pieces[k].AngB,
                        pieces[k].A1, pieces[k].B1, Math.Min(pieces[k].A1.z, pieces[k].B1.z), pieces[k].Slb, pieces[k].Reach, theta, pieces[k].Toe);
                    if (CompactDuringInsert) map.Compact();
                    if (AfterInsert != null) AfterInsert(map);
                }

                InsertSplits = map.SplitCalls;
                phase("insert");
                map.Simplify();
                RayCount = Math.Max(RayCount, map.RayCount);
                if (CheckCanonical && CanonicalProblem == "") CanonicalProblem = map.CanonicalProblem();
                if (AfterSimplify != null) AfterSimplify(map);
                if (ReinsertAfterSimplify) {
                    // (the upper-bound probe of SLOPE_ENVELOPE_CANONICAL.md section 4: every piece again into the final map, the least
                    // work an incremental construction can do; the labels do not change)
                    long s0 = map.SplitCalls;
                    var reSw = System.Diagnostics.Stopwatch.StartNew();
                    foreach (int k in order) {
                        if (pieces[k].Kind != 0) continue;
                        map.InsertPiece(k, pieces[k].Strip, pieces[k].FanA, pieces[k].AngA, pieces[k].FanB, pieces[k].AngB,
                            pieces[k].A1, pieces[k].B1, Math.Min(pieces[k].A1.z, pieces[k].B1.z), pieces[k].Slb, pieces[k].Reach, theta, pieces[k].Toe);
                    }
                    ReinsertSeconds = reSw.Elapsed.TotalSeconds; ReinsertSplits = map.SplitCalls - s0;
                    map.Simplify();
                }
                phase("simplify");

                // toe undercut: a face on a toe segment labelled by another piece, lower than the toe by more than Tolerance
                List<SlopeMap.UndercutCause> causes;
                var undercut = map.Undercuts(pieces.Select(p => new Vector3d[] { p.A1, p.B1 }).ToList(), Tolerance, out causes);
                UndercutCauses = causes;
                if (undercut.Count > 0) {
                    foreach (int k in undercut) ToeProblems.Add(new Index2i(pieces[k].Toe, pieces[k].Segment));
                    // (UnsupportedByMethod if any of them is caused through the design area)
                    undercutThroughDesign = causes.Any(uc => through_design_area(pieces, uc));
                    return fail(Statuses.ToeUndercut, FormattableString.Invariant($"{undercut.Count} toe segments are undercut by the cones of other parts of the toe"));
                }

                // (the kernel's work of the build itself; each realization counts its own below)
                PredicateCalls += kernel.PredicateCalls; ExactFallbacks += kernel.ExactPredicates; ExactConstructions += kernel.ExactConstructions;
                builtMap = map;
            }

            // (store only on retryable failures in modes 0 and 1: mode 2 is final and Success/NoDaylight never rerun)
            bool saveCache = useCache && realizationMode < 2 && cached == null;
            void save_cache()
            {
                if (!saveCache) return;
                var states = new PieceBuildState[pieces.Count];
                for (int k = 0; k < pieces.Count; ++k)
                    states[k] = new PieceBuildState() {
                        A = pieces[k].A, B = pieces[k].B, A1 = pieces[k].A1, B1 = pieces[k].B1,
                        Sb = pieces[k].Sb, Support = pieces[k].Support
                    };
                modeMapCache[cacheKey] = new CachedBuild() {
                    Map = builtMap, Kernel = kernel, Cap = cap, InsertSplits = InsertSplits, UsedRoadMargin = UsedRoadMargin,
                    RampNominal = rampNominal != null ? new List<RampNominal>(rampNominal) : null,
                    PieceStates = states
                };
            }

            // realization and the exact check, raising λ by measurement without a new build
            Attempts++;
            var collapsesMade = new CollapseRecord() { RegionNeedles = regionNeedles };
            for (int realization = 0; ; ++realization) {
                br = new BuildResult() { Lambda = lambda, LambdaBound = lambdaBound };
                UsedToeLowering = lambda;
                Statuses st = realize_and_check(builtMap, kernel, cap, pieces, fill, lambda, lambdaBound, k => RepairLambda(ez, exy, sMax, k), WithFlipExtra(FlipShare(exy, sMax), flipExtra), minFeature, mergeRadius, bandRadius,
                                                (l, k) => BandRepairLambda(ez, exy, sMax, l, k), br, phase, collapsesMade, flipExtra);
                Realizations++;
                if (st != Statuses.SlopeViolation) {
                    if (st == Statuses.Failed || (st == Statuses.CompositeFailed && composeThrown != null))
                        save_cache();
                    return st;
                }
                double next = -1;
                // (realized needles whose clipped parts failed: realized again, where the band merge takes them)
                if (br.NewRegionNeedles > 0 && realization < 7)
                    next = lambda;
                // (a band merge's need stays under λ's bound by the band radius's caps; checked, so λ never passes it: a
                // need above it goes back to the caller, which raises δ)
                else if (br.MergeLambda > 0 && lambda < br.MergeLambda && (BandMerges == 0 || br.MergeLambda <= lambdaBound))
                    next = br.MergeLambda;
                // a support failure (ii) only: a larger lowering, measured on the output, while it fits under the bound;
                // anything else goes back to the caller, which raises the margin δ and builds again
                else if (realization < 7 && br.SlopeFailures == 0 && br.MaxExcess > 0 && 4 * br.MaxExcess <= lambdaBound && lambda < lambdaBound)
                    next = Math.Min(lambdaBound, Math.Max(2 * lambda, 4 * br.MaxExcess));
                if (next < 0) {
                    save_cache();
                    return st;
                }
                if (RebuildForEachLowering) {
                    // (the reference of the tests: a new map built at the new lowering; the map does not depend on λ, so
                    // the result must be the same bit for bit. Its builds count against the attempts of compute, and
                    // each build starts its realizations from 0, so on hard inputs the two paths may stop differently.
                    // Also, the realizations of one build replay the first one's collapses, which CollapseShortEdges
                    // decides by 3D length; the rebuild decides them at the new λ. The two differ only where an edge's
                    // 3D length lies within the rounding of z of MinFeatureSize, or where the order of two such
                    // lengths flips)
                    br.RebuildLambda = next;
                    return st;
                }
                lambda = next;
            }
        }

        // Internal exact XY origin for ExactSlopeKernel (docs/internal/design/TERRAIN.md 5.8): per axis, shifts by toeBox.Center
        // only when the entire domain box (and ramp corner reach, toe points, and ramp path points) lies in the Sterbenz
        // band [0.5 o, 2 o] (or [2 o, 0.5 o] for o < 0) and passes ExactDifference; otherwise uses 0. Never shifts when
        // LocalFrame is active so coordinates are never shifted twice.
        Vector2d kernel_origin(AxisAlignedBox2d toeBox, AxisAlignedBox2d box2, List<List<Vector3d>> toePts)
        {
            if (EnableKernelOriginShift == false || LocalFrame || UsedOrigin != Vector2d.Zero)
                return Vector2d.Zero;
            Vector2d c = toeBox.Center;
            double ox = axis_origin(c.x, box2.Min.x, box2.Max.x, toePts, true);
            double oy = axis_origin(c.y, box2.Min.y, box2.Max.y, toePts, false);
            return new Vector2d(ox, oy);
        }

        double axis_origin(double o, double lo, double hi, List<List<Vector3d>> toePts, bool isX)
        {
            if (o == 0 || MathUtil.IsFinite(o) == false || MathUtil.IsFinite(lo) == false || MathUtil.IsFinite(hi) == false)
                return 0;
            if (rampsIn != null) {
                foreach (RampIn ri in rampsIn) {
                    double grow = 1.1 * Math.Max(ri.R.Width * ri.MiterFactor, ri.Extend.Max());
                    if (MathUtil.IsFinite(grow) == false) return 0;
                    foreach (Vector2d p in ri.P) {
                        double v = isX ? p.x : p.y;
                        lo = Math.Min(lo, v - grow);
                        hi = Math.Max(hi, v + grow);
                    }
                }
                if (MathUtil.IsFinite(lo) == false || MathUtil.IsFinite(hi) == false)
                    return 0;
            }
            if (o > 0) {
                if (!(lo >= 0.5 * o && hi <= 2.0 * o)) return 0;
            } else {
                if (!(hi <= 0.5 * o && lo >= 2.0 * o)) return 0;
            }
            if (ExactSlopeKernel.ExactDifference(lo, o) == false || ExactSlopeKernel.ExactDifference(hi, o) == false)
                return 0;
            foreach (var pts in toePts)
                foreach (var p in pts)
                    if (ExactSlopeKernel.ExactDifference(isX ? p.x : p.y, o) == false) return 0;
            if (rampsIn != null)
                foreach (RampIn ri in rampsIn)
                    foreach (Vector2d p in ri.P)
                        if (ExactSlopeKernel.ExactDifference(isX ? p.x : p.y, o) == false) return 0;
            return o;
        }

        // a permutation of 0 .. n-1 (Fisher-Yates with SplitMix64: the same on every platform)
        internal static int[] shuffled(int n, ulong seed)
        {
            var p = new int[n];
            for (int i = 0; i < n; ++i) p[i] = i;
            ulong x = seed;
            for (int i = n - 1; i > 0; --i) {
                x += 0x9E3779B97F4A7C15UL;
                ulong z = x;
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                z ^= z >> 31;
                int j = (int)(z % (ulong)(i + 1));
                int t = p[i]; p[i] = p[j]; p[j] = t;
            }
            return p;
        }

        /// <summary>
        /// the facets per turn of a build at the cap H (internal frame: fill mirrored), margin delta and Tolerance t, by the
        /// budget of build (TERRAIN.md 5.1; -1: more than MaxFanDirections, or no facet share). The same expressions as build,
        /// which checks that both agree
        /// </summary>
        int fan_directions_at(List<InPiece> pieces, List<List<Vector3d>> toePts, double H, double delta, double t)
        {
            double sMin = pieces.Min(p => p.S), sMax = pieces.Max(p => p.S);
            var toeBox = AxisAlignedBox2d.Empty;
            foreach (var pts in toePts) foreach (var p in pts) toeBox.Contain(p.xy);
            ramp_box(ref toeBox);
            // (the ramps' share writes the build's diagnostics, RampShare* and RampGradeTooSmall: kept as the build's own)
            double road = RampShareRoad, width = RampShareWidth, rounding = RampShareRounding, xyPart = RampShareXY;
            int tooSmall = RampGradeTooSmall;
            double D0, maxXY, exy, eeval, rampShare, reachLowered;
            bool converged;
            try {
                converged = reach_and_resolution(pieces, toeBox, H, delta, out D0, out maxXY, out exy, out eeval, out rampShare, out reachLowered);
            } finally {
                RampShareRoad = road; RampShareWidth = width; RampShareRounding = rounding; RampShareXY = xyPart; RampGradeTooSmall = tooSmall;
            }
            if (converged == false) return -1;
            double minFeature = 2 * (8 * exy + 4 * eeval / sMin) / delta;
            double ez = 2 * sMax * exy + eeval;
            if (MathUtil.IsFinite(D0) == false || MathUtil.IsFinite(maxXY + 4 * D0) == false) return -1;
            double lambdaBound = 2 * ez * (1 + 4 * 1.1 * D0 / minFeature) + straightDrop;
            double flipExtra = FlipExtra(exy, sMax, flipScale > 1 ? flipScale * FlipScaleTestFactor : 1);
            double mergeShare = WithFlipExtra(MergeShare(exy, sMax), flipExtra);
            double snapShare = Terrain != null ? t / 4 : 0;
            double withoutRamps = lambdaBound + delta * sMax * 1.1 * D0 + mergeShare + snapShare;
            double facetShare = t - withoutRamps - rampShare;
            return FanDirections(facetShare, sMax * 1.1 * D0, MaxFanDirections);
        }

        /// <summary>
        /// the reach D0 of the cones (TERRAIN.md 5.1) and the numerical resolution of a build at the cap H and margin delta:
        /// the reach from the lowest built height. A ramp's road and the wall above it are built up to the ramp's share
        /// below the specified heights (TERRAIN_RAMPS.md, "Margins"), so their cones reach up to share / (sMin (1 - delta))
        /// further than from the specified toe; before #861 only the 1.1 of the budget's terms covered that (L up to about
        /// 0.2 D0 / delta). The share depends on e_xy, which depends on D0: a fixed point, D0 counted with a share at least
        /// the one computed at its e_xy (e_xy changes only at a power of 2 of maxXY, so it ends after one or two rounds).
        /// Without ramps the share is 0 and all is as before, bit for bit. reachLowered: the share D0 counts; rampShare:
        /// the share at the final e_xy (at most reachLowered; NaN with RampGradeTooSmall). Writes the RampShare*
        /// diagnostics (ramp_share). False if it does not settle (not seen)
        /// </summary>
        bool reach_and_resolution(List<InPiece> pieces, AxisAlignedBox2d toeBox, double H, double delta, out double D0,
                                  out double maxXY, out double exy, out double eeval, out double rampShare, out double reachLowered)
        {
            double sMin = pieces.Min(p => p.S);
            double zMin = pieces.Min(p => Math.Min(p.A.z, p.B.z));
            double maxZ0 = Math.Max(Math.Abs(H), pieces.Max(p => Math.Max(Math.Abs(p.A.z), Math.Abs(p.B.z))));
            reachLowered = 0;
            for (int k = 0; ; ++k) {
                D0 = (H - zMin + reachLowered) / (sMin * (1 - delta));
                maxXY = Math.Max(Math.Max(Math.Abs(toeBox.Min.x), Math.Abs(toeBox.Max.x)), Math.Max(Math.Abs(toeBox.Min.y), Math.Abs(toeBox.Max.y))) + 2 * D0;
                // (the lowest built height, which the heights' resolution counts too)
                double maxZ = reachLowered > 0 ? Math.Max(maxZ0, Math.Abs(zMin - reachLowered)) : maxZ0;
                exy = ulp(maxXY); eeval = ulp(2 * maxZ);
                rampShare = ramp_share(delta, sMin, exy);
                if (!(rampShare > reachLowered)) return true;     // (NaN: a grade too small, reported by the caller)
                if (k == 8 || MathUtil.IsFinite(rampShare) == false) return false;
                reachLowered = rampShare;
            }
        }

        /// <summary>
        /// the angle of a strip's slope to the plan direction, acos of the clamped ratio: the correctly rounded CoreMath.Acos
        /// (the same bits everywhere, monotone over neighbouring doubles; the composed AcosByAtan2 was neither exact nor monotone)
        /// </summary>
        internal static double FanAngle(double c) => CoreMath.Acos(c) / 0.75;

        internal static double SlopeAngle(double ratio) => CoreMath.Acos(Math.Max(-1, Math.Min(1, ratio)));

        /// <summary>
        /// the number of cone facets per turn for a facet share and the facets' scale sMax 1.1 D0 (TERRAIN.md 5.1): a direction is
        /// at most 3/4 theta from its nearest tangent plane, so the facet error is s D (1 - cos(3/4 theta)); -1 if more than
        /// max are needed (also when theta rounds to 0, where 2 pi / theta is infinite: #808)
        /// </summary>
        internal static int FanDirections(double facetShare, double scale, int max)
        {
            if (!(facetShare > 0)) return -1;
            double c = 1 - facetShare / scale;
            double theta = (c > CoreMath.Cos(3 * Math.PI / 32)) ? FanAngle(c) : Math.PI / 8;
            double n = Math.Ceiling(2 * Math.PI / theta);
            return n <= max ? (int)n : -1;
        }


        // Straight stretches of the toes: consecutive segments with one slope whose points lie on the line between the stretch's
        // ends up to the rounding of the coordinates (a point on a straight segment, turned, lies beside it by an ulp). Their
        // pieces share the strip planes of the whole stretch: planes of their own are nearly coplanar, pass through one point
        // and cross along arbitrary lines (as for the cones, make_fans). Sets straightPoints: the points inside the stretches.
        void straight_runs(List<InPiece> pieces, List<List<Vector3d>> toePts)
        {
            straightPoints = new List<SlopeMap.StraightPoint>();
            straightEnds = new Dictionary<Index2i, Vector2d>();
            straightDrop = 0;
            // (the rounding is that of the input's coordinates, also in a local frame)
            Vector2d o = UsedOrigin + inputOrigin;
            foreach (var pc in pieces) { pc.RunA = pc.A; pc.RunB = pc.B; pc.DropA = pc.DropB = pc.RunDrop = 0; }
            if (NoStraightRuns) return;
            var indexOf = new Dictionary<InPiece, int>();
            for (int k = 0; k < pieces.Count; ++k) indexOf[pieces[k]] = k;
            foreach (var toe in pieces.Where(p => p.Kind == 0).GroupBy(p => p.Toe)) {
                List<InPiece> l = toe.OrderBy(p => p.Segment).ToList();
                SlopeToe st = Toes[toe.Key];
                int side = st.Closed ? ((st.Side == SlopeToe.Sides.Inside) == SlopeMap.polygon_ccw(toePts[toe.Key]) ? 1 : -1) : st.Side == SlopeToe.Sides.Left ? 1 : -1;
                double m = 0, local = 0;
                foreach (var pc in l) {
                    foreach (Vector3d p in new[] { pc.A, pc.B }) {
                        local = Math.Max(local, Math.Max(Math.Abs(p.z), Math.Max(Math.Abs(p.x), Math.Abs(p.y))));
                        m = Math.Max(m, Math.Max(Math.Abs(p.z), Math.Max(Math.Abs(p.x) + Math.Abs(o.x), Math.Abs(p.y) + Math.Abs(o.y))));
                    }
                }
                double eps = 8 * ulp(m);
                Func<int, int, bool> joins = (i, j) => l[i].B == l[j].A && l[i].Spec.Kind == l[j].Spec.Kind && l[i].Spec.Value == l[j].Spec.Value;
                int n = l.Count, first = 0;
                // (a closed toe starts at a corner)
                if (n > 1 && joins(n - 1, 0))
                    while (first < n && joins((first + n - 1) % n, first) && on_chord(l, (first + n - 1) % n, 2, eps)) ++first;
                if (first == n) continue;
                for (int i = 0; i < n; ) {
                    int c = 1;
                    while (i + c < n && joins((first + i + c - 1) % n, (first + i + c) % n) && on_chord(l, first + i, c + 1, eps)) ++c;
                    var stretch = new HashSet<int>(Enumerable.Range(0, c).Select(k => indexOf[l[(first + i + k) % n]]));
                    for (int k = 0; k < c && c > 1; ++k) {
                        InPiece pc = l[(first + i + k) % n];
                        pc.RunA = l[(first + i) % n].A; pc.RunB = l[(first + i + c - 1) % n].B;
                        if (k == 0) continue;
                        // (the planes at the point: not lower than this; the toe lowering takes it, so that they stay below the toe)
                        Vector2d d = pc.RunB.xy - pc.RunA.xy, r = pc.A.xy - pc.RunA.xy;
                        double len = d.Length, off = Math.Abs(r.DotPerp(d)) / len, dz = Math.Abs(pc.A.z - (pc.RunA.z + r.Dot(d) / (len * len) * (pc.RunB.z - pc.RunA.z)));
                        // (0 for a point exactly on the line only; else at least the rounding of these numbers, so that a lowered height is lower)
                        double drop = on_line(pc.RunA, pc.RunB, pc.A) ? 0 : 1.01 * (pc.S * off + dz) + 4 * (1 + pc.S) * ulp(local);
                        pc.DropA = l[(first + i + k - 1) % n].DropB = drop;
                        straightDrop = Math.Max(straightDrop, pc.DropA);
                        straightPoints.Add(new SlopeMap.StraightPoint() { Toe = pc.Toe, Point = pc.Segment, Pieces = stretch });
                    }
                    double most = 0;
                    for (int k = 1; k < c; ++k) most = Math.Max(most, l[(first + i + k) % n].DropA);
                    for (int k = 1; k < c; ++k) straightPoints[straightPoints.Count - k].Drop = most;
                    // (the end lines of an open toe are across the whole stretch: a short last segment has the direction of its points' rounding)
                    if (st.Closed == false && c > 1 && i == 0) straightEnds[new Index2i(toe.Key, 0)] = l[0].RunB.xy - l[0].RunA.xy;
                    if (st.Closed == false && c > 1 && i + c == n) straightEnds[new Index2i(toe.Key, toePts[toe.Key].Count - 1)] = l[n - 1].RunB.xy - l[n - 1].RunA.xy;
                    SlopeSpec own = l[(first + i) % n].Spec, before = l[(first + i + n - 1) % n].Spec, after = l[(first + i + c) % n].Spec;
                    bool lowered = (st.Closed == false && i == 0 || before.Kind == own.Kind && before.Value == own.Value)
                                && (st.Closed == false && i + c == n || after.Kind == own.Kind && after.Value == own.Value);
                    for (int k = 0; k < c; ++k) {
                        InPiece pc = l[(first + i + k) % n];
                        pc.RunDrop = most; pc.SlopeSide = side; pc.RunLowered = lowered;
                    }
                    i += c;
                }
            }
        }
        double straightDrop;
        Vector2d inputOrigin;     // (of a direction's own run in an Auto design: the local frame's origin)

        // p is exactly on the line through a and b
        static bool on_line(Vector3d a, Vector3d b, Vector3d p)
        {
            if (ExactPredicates.Orient2d(a.xy, b.xy, p.xy) != 0) return false;
            Func<double, double, ExactDyadic> minus = (x, y) => ExactDyadic.Of(x) - ExactDyadic.Of(y);
            return (minus(p.z, a.z) * minus(b.x, a.x) - minus(b.z, a.z) * minus(p.x, a.x)).Sign == 0
                && (minus(p.z, a.z) * minus(b.y, a.y) - minus(b.z, a.z) * minus(p.y, a.y)).Sign == 0;
        }

        // the points between count consecutive pieces lie on the segment between their ends, in order, up to eps
        static bool on_chord(List<InPiece> l, int from, int count, double eps)
        {
            int n = l.Count;
            Vector3d a = l[from % n].A, b = l[(from + count - 1) % n].B;
            Vector2d d = b.xy - a.xy;
            double len = d.Length, at = 0;
            if (!(len > 0)) return false;
            for (int k = 1; k < count; ++k) {
                Vector3d p = l[(from + k) % n].A;
                double t = (p.xy - a.xy).Dot(d) / (len * len);
                if (!(t > at && t < 1) || Math.Abs((p.xy - a.xy).DotPerp(d)) > eps * len || Math.Abs(p.z - (a.z + t * (b.z - a.z))) > eps)
                    return false;
                at = t;
            }
            return true;
        }

        sealed class StripRef
        {
            public InPiece Piece;
            public Vector3d P, Q, R;      // the plane's points
            public double Angle;          // direction of its gradient
        }

        // The strip planes through both lowered end points, both sides, checked exactly: not steeper than the built
        // slope (they pass through both end points). Also ToeSteeperThanSlope.
        Statuses make_strips(ExactSlopeKernel kernel, InPiece pc, Dictionary<Vector3d, List<StripRef>> stripsAt)
        {
            Vector3d A = pc.RunA, B = pc.RunB;
            double dx = B.x - A.x, dy = B.y - A.y, L = Math.Sqrt(dx * dx + dy * dy);
            var sb = SlopeSpec.Rise(pc.Sb);
            // toe steeper than the built slope: dz^2 >= sb^2 (dx^2 + dy^2), exactly on the lowered points
            ExactDyadic edx = ExactDyadic.Of(B.x) - ExactDyadic.Of(A.x), edy = ExactDyadic.Of(B.y) - ExactDyadic.Of(A.y),
                edz = ExactDyadic.Of(B.z) - ExactDyadic.Of(A.z), es = ExactDyadic.Of(pc.Sb);
            if ((edz * edz - es * es * (edx * edx + edy * edy)).Sign >= 0) {
                ToeProblems.Add(new Index2i(pc.Toe, pc.Segment));
                return fail(Statuses.ToeSteeperThanSlope, FormattableString.Invariant($"toe {pc.Toe} segment {pc.Segment} is at least as steep as its slope"));
            }
            Vector2d u = new Vector2d(dx / L, dy / L), n = new Vector2d(-u.y, u.x);
            double g = (B.z - A.z) / L;
            double gn = Math.Sqrt(Math.Max(0, pc.Sb * pc.Sb - g * g));
            foreach (double sign in new[] { 1.0, -1.0 }) {
                double rise = gn * L;
                A = pc.RunA; B = pc.RunB;
                // (a stretch's points lie beside its line: the strip of the design side can be lowered so far that the two planes do not
                // cross on the slope side of the toe, where a facing toe's surface can reach this one's line. At a corner that strip is
                // part of the slope surface beside a neighbour of another slope, and the step there is steep: by default it is not
                // lowered there, and the other way round after a refusal, see attempts)
                if (pc.RunDrop > 0 && sign != pc.SlopeSide && pc.RunLowered != otherStripDrop) { A.z -= 4 * pc.RunDrop; B.z -= 4 * pc.RunDrop; }
                for (int tries = 0; ; ++tries) {
                    Vector3d Q = new Vector3d(B.x + sign * n.x * L, B.y + sign * n.y * L, B.z + rise);
                    if (Slope.IsNotSteeper(A, B, Q, sb)) {
                        pc.Strip.Add(kernel.AddPlane(A, B, Q));
                        Vector2d G = g * u + sign * gn * n;
                        var sr = new StripRef() { Piece = pc, P = A, Q = B, R = Q, Angle = CoreMath.Atan2(G.y, G.x) };
                        foreach (Vector3d apex in new[] { pc.A1, pc.B1 }) {
                            List<StripRef> l;
                            if (stripsAt.TryGetValue(apex, out l) == false) { l = new List<StripRef>(); stripsAt[apex] = l; }
                            l.Add(sr);
                        }
                        break;
                    }
                    rise *= 1 - 1e-12 * CoreMath.Ldexp(1, tries);     // (doubling steps: any rounding of Q is covered)
                    if (tries > 60) throw new InvalidOperationException("TerrainSlopeDesign: strip plane");
                }
            }
            // lower bound of the gradient away from the piece (prefilter of the insertion): at least
            // s (1 - g^2 / s^2) cos(2 theta) along any direction (the strip plane's component, or a cone tangent)
            pc.Slb = pc.Sb * (1 - g * g / (pc.Sb * pc.Sb));
            return Statuses.Success;
        }

        // The cone tangent planes: at B the directions d with d.u >= g / sb, at A those with d.u <= g / sb, on the global
        // angle grid, through the apex and two points at the distance rFan (the same points for the same apex,
        // direction and slope, whatever the piece). Each checked exactly: not steeper than the built slope, on or below
        // the other end point. A direction within theta / 2 of a strip plane at the same apex is replaced by a copy of
        // that strip plane if it passes the checks for this piece (else dropped): nearly coplanar planes through one
        // point would cross along arbitrary lines.
        void make_fans(ExactSlopeKernel kernel, InPiece pc, double theta, int nTheta, double rFan, Dictionary<Vector3d, List<StripRef>> stripsAt)
        {
            Vector3d A = pc.A1, B = pc.B1;
            double dx = B.x - A.x, dy = B.y - A.y, L = Math.Sqrt(dx * dx + dy * dy);
            double g = (B.z - A.z) / L;
            double phiU = CoreMath.Atan2(dy, dx);
            double betaB = SlopeAngle(g / pc.Sb);
            var sb = SlopeSpec.Rise(pc.Sb);
            fans(kernel, pc, B, A, phiU, betaB, theta, nTheta, rFan, sb, stripsAt[B], pc.FanB, pc.AngB, pc.DropB > 0 ? pc.SlopeSide : 0, pc.RunDrop);
            fans(kernel, pc, A, B, phiU + Math.PI, Math.PI - betaB, theta, nTheta, rFan, sb, stripsAt[A], pc.FanA, pc.AngA, pc.DropA > 0 ? -pc.SlopeSide : 0, pc.RunDrop);
            pc.Slb *= CoreMath.Cos(2 * theta) * (1 - 1e-6);
        }

        static void fans(ExactSlopeKernel kernel, InPiece pc, Vector3d apex, Vector3d other, double center, double half,
                         double theta, int nTheta, double R, SlopeSpec sb, List<StripRef> strips, List<int> planes, List<double> angles, int from, double drop)
        {
            // (saturating: a NaN half angle, from coordinates near the double range, gives the same steps on every runtime, #804)
            int m0 = MathUtil.FloorToIntSaturating(Math.Ceiling((center - half) / theta)), m1 = MathUtil.FloorToIntSaturating((center + half) / theta);
            var used = new HashSet<StripRef>();
            // (inside a straight stretch, from != 0: the plane next to the strip of the slope side, the first from the end 'from', separates
            // the segments there; the others start lower, so that they meet the strip beyond it, not in a tangle around the point)
            Vector3d top = apex;
            for (int i = 0; i <= m1 - m0; ++i) {
                int m = from > 0 ? m1 - i : m0 + i;
                if (from != 0 && planes.Count > 0) apex.z = top.z - 4 * drop;
                // (the angle of grid step m, the same double for every piece)
                int mm = ((m % nTheta) + nTheta) % nTheta;
                double a = mm * (2 * Math.PI / nTheta);
                StripRef near = null;
                foreach (var sr in strips)
                    if (Math.Abs(wrap(sr.Angle - a)) < 0.5 * theta) near = sr;
                if (near != null) {
                    if (near.Piece == pc || used.Contains(near)) continue;
                    used.Add(near);
                    if (Slope.IsNotSteeper(near.P, near.Q, near.R, sb) && Slope.IsPlaneOnOrBelow(near.P, near.Q, near.R, other)
                        && Slope.IsPlaneOnOrBelow(near.P, near.Q, near.R, apex)) {
                        planes.Add(kernel.AddPlane(near.P, near.Q, near.R));
                        angles.Add(near.Angle);
                    }
                    continue;
                }
                Vector2d d = new Vector2d(CoreMath.Cos(a), CoreMath.Sin(a));
                double rise = pc.Sb * R;
                Vector3d p1 = new Vector3d(apex.x - d.y * R, apex.y + d.x * R, apex.z);
                for (int tries = 0; tries < 60; ++tries) {
                    Vector3d p2 = new Vector3d(apex.x + d.x * R, apex.y + d.y * R, apex.z + rise);
                    if (Slope.IsNotSteeper(apex, p1, p2, sb)) {
                        if (Slope.IsPlaneOnOrBelow(apex, p1, p2, other)) {
                            planes.Add(kernel.AddPlane(apex, p1, p2));
                            angles.Add(a);
                        }
                        break;
                    }
                    rise *= 1 - 1e-12 * CoreMath.Ldexp(1, tries);     // (doubling steps: any rounding of Q is covered)
                }
            }
        }

        static double wrap(double a)
        {
            while (a > Math.PI) a -= 2 * Math.PI;
            while (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }
    }
}
