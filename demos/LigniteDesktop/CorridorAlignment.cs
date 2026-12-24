using System;
using System.Collections.Generic;
using System.Globalization;
using g3;

namespace LigniteDesktop
{
    public enum CorridorKind
    {
        HaulRoad,
        ConveyorBelt,
        Ramp
    }

    public sealed class CorridorStation
    {
        public double StationM { get; init; }
        public double X { get; init; }
        public double Y { get; init; }
        public double Tx { get; init; }
        public double Ty { get; init; }
        public double GroundZ { get; init; }
        public double ProfileZ { get; init; }
        public double GradeDeg { get; init; }
        /// <summary> Cross-sectional cut area (m²) at this station. </summary>
        public double CutAreaM2 { get; init; }
        /// <summary> Cross-sectional fill area (m²) at this station. </summary>
        public double FillAreaM2 { get; init; }
        /// <summary> Cumulative end-area cut volume (m³) up to this station. </summary>
        public double CumulativeCutM3 { get; init; }
        /// <summary> Cumulative end-area fill volume (m³) up to this station. </summary>
        public double CumulativeFillM3 { get; init; }
    }

    /// <summary>
    /// Stationed horizontal alignment with optional circular vertex fillets, forward-backward
    /// grade-limited vertical profile, and cut/fill batter template producing a <see cref="DesignSurface"/>.
    /// Reuses <see cref="TerrainPlanner"/> gradient and batter conventions.
    /// </summary>
    public sealed class CorridorAlignment
    {
        public const int MaxStations = 100_000;

        public string Name { get; init; } = "Corridor";
        public CorridorKind Kind { get; init; }
        public double CrownWidthM { get; init; }
        public double CutSlopeHperV { get; init; }
        public double FillSlopeHperV { get; init; }
        public double MaxGradeDeg { get; init; }
        public double MinBendRadiusM { get; init; }
        public double TotalLengthM { get; init; }
        public double TotalCutM3 { get; init; }
        public double TotalFillM3 { get; init; }
        public double AchievedMaxGradeDeg { get; init; }
        public IReadOnlyList<CorridorStation> Stations { get; init; }
        public Func<double, double, double> GroundZ { get; init; }

        /// <summary>
        /// Builds a corridor alignment along <paramref name="controlPoints"/> on <paramref name="groundZ"/>.
        /// Applies optional circular fillets of radius <paramref name="minBendRadiusM"/> at interior bends,
        /// samples at <paramref name="stationStepM"/>, enforces <c>|dz/ds| &lt;= tan(maxGradeDeg)</c> with a
        /// feasible grade envelope (optionally honoring <paramref name="startZ"/> and <paramref name="endZ"/>;
        /// when <paramref name="followGround"/> is false and both endpoints are fixed, uses a straight constant-grade line),
        /// and integrates cross-section cut/fill volumes by average-end-area rule.
        /// </summary>
        public static CorridorAlignment Build(
            IReadOnlyList<Vector2d> controlPoints,
            Func<double, double, double> groundZ,
            double crownWidthM,
            double maxGradeDeg,
            CorridorKind kind = CorridorKind.HaulRoad,
            double cutSlopeHperV = -1.0,
            double fillSlopeHperV = -1.0,
            double stationStepM = 10.0,
            double minBendRadiusM = 0.0,
            double? startZ = null,
            double? endZ = null,
            string name = "Corridor",
            bool followGround = true)
        {
            if (controlPoints == null || controlPoints.Count < 2)
                throw new ArgumentException("Alignment requires at least 2 control points.", nameof(controlPoints));
            if (groundZ == null) throw new ArgumentNullException(nameof(groundZ));
            if (!double.IsFinite(crownWidthM) || !(crownWidthM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(crownWidthM));
            if (!double.IsFinite(maxGradeDeg) || maxGradeDeg <= 0.0 || maxGradeDeg >= 85.0)
                throw new ArgumentOutOfRangeException(nameof(maxGradeDeg));
            if (!double.IsFinite(stationStepM) || !(stationStepM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(stationStepM));
            if (!double.IsFinite(minBendRadiusM) || minBendRadiusM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(minBendRadiusM));
            if (startZ.HasValue && !double.IsFinite(startZ.Value)) throw new ArgumentOutOfRangeException(nameof(startZ));
            if (endZ.HasValue && !double.IsFinite(endZ.Value)) throw new ArgumentOutOfRangeException(nameof(endZ));

            double defaultBatter = kind == CorridorKind.ConveyorBelt ? TerrainPlanner.BeltBatterHperV : TerrainPlanner.EarthworkBatterHperV;
            double cutH = cutSlopeHperV > 0.0 ? cutSlopeHperV : defaultBatter;
            double fillH = fillSlopeHperV > 0.0 ? fillSlopeHperV : defaultBatter;
            if (!double.IsFinite(cutH) || !(cutH > 0.0)) throw new ArgumentOutOfRangeException(nameof(cutSlopeHperV));
            if (!double.IsFinite(fillH) || !(fillH > 0.0)) throw new ArgumentOutOfRangeException(nameof(fillSlopeHperV));

            for (int i = 0; i < controlPoints.Count; ++i) {
                var p = controlPoints[i];
                if (!double.IsFinite(p.x) || !double.IsFinite(p.y))
                    throw new ArgumentException($"Control point {i} is not finite.", nameof(controlPoints));
                if (i > 0 && (p - controlPoints[i - 1]).Length <= 0.0)
                    throw new ArgumentException($"Control points {i - 1} and {i} coincide.", nameof(controlPoints));
            }
            if (!followGround && (!startZ.HasValue || !endZ.HasValue))
                throw new ArgumentException("followGround: false requires both startZ and endZ to be specified.");

            // 1. Horizontal centerline with optional circular vertex fillets (bounded before allocation so large radii cannot OOM or overflow int).
            var rawPts = ExpandWithFillets(controlPoints, minBendRadiusM, stationStepM * 0.25, MaxStations * 4L);

            // 2. Resample uniformly by station step.
            var cumLen = new double[rawPts.Count];
            for (int i = 1; i < rawPts.Count; ++i)
                cumLen[i] = cumLen[i - 1] + (rawPts[i] - rawPts[i - 1]).Length;
            double totalLen = cumLen[rawPts.Count - 1];
            if (!(totalLen > 0.0) || !double.IsFinite(totalLen))
                throw new ArgumentException("Alignment has zero or non-finite total length.");

            double nSegD = Math.Ceiling(totalLen / stationStepM);
            if (!double.IsFinite(nSegD) || nSegD < 1.0)
                throw new ArgumentOutOfRangeException(nameof(stationStepM), "Computed station count is invalid.");
            if (nSegD + 1.0 > MaxStations)
                throw new ArgumentOutOfRangeException(nameof(stationStepM), $"Station count {nSegD + 1.0:F0} exceeds MaxStations ({MaxStations}).");
            long nSegL = (long)nSegD;
            int nSt = (int)nSegL + 1;

            var sArr = new double[nSt];
            var xArr = new double[nSt];
            var yArr = new double[nSt];
            var txArr = new double[nSt];
            var tyArr = new double[nSt];
            var gzArr = new double[nSt];

            int seg = 0;
            for (int i = 0; i < nSt; ++i) {
                double s = i == nSt - 1 ? totalLen : totalLen * i / nSegL;
                while (seg + 1 < cumLen.Length - 1 && cumLen[seg + 1] < s) seg++;
                double s0 = cumLen[seg], s1 = cumLen[seg + 1];
                double t = s1 > s0 ? Math.Clamp((s - s0) / (s1 - s0), 0.0, 1.0) : 0.0;
                Vector2d a = rawPts[seg], b = rawPts[seg + 1];
                Vector2d d = b - a;
                double dl = d.Length;
                sArr[i] = s;
                xArr[i] = a.x + t * d.x;
                yArr[i] = a.y + t * d.y;
                txArr[i] = dl > 0.0 ? d.x / dl : 1.0;
                tyArr[i] = dl > 0.0 ? d.y / dl : 0.0;
                double gz = groundZ(xArr[i], yArr[i]);
                if (!double.IsFinite(gz))
                    throw new ArgumentException($"groundZ returned non-finite elevation {gz} at station {s:F2} m.", nameof(groundZ));
                gzArr[i] = gz;
            }

            // 3. Vertical profile: either straight constant grade between fixed endpoints, or symmetric feasible
            //    grade-envelope average enforcing |dz/ds| <= tan(maxGradeDeg) while preserving fixed startZ/endZ.
            double maxSlope = Math.Tan(maxGradeDeg * Math.PI / 180.0);
            if (startZ.HasValue && endZ.HasValue) {
                double requiredSlope = Math.Abs(endZ.Value - startZ.Value) / totalLen;
                if (requiredSlope > maxSlope + 1e-12)
                    throw new InvalidOperationException(
                        $"Fixed endpoints require grade {Math.Atan(requiredSlope) * 180.0 / Math.PI:F2} deg exceeding maxGradeDeg {maxGradeDeg:F2} deg.");
            }

            var pzArr = new double[nSt];
            if (!followGround) {
                for (int i = 0; i < nSt; ++i)
                    pzArr[i] = startZ.Value + (endZ.Value - startZ.Value) * (sArr[i] / totalLen);
            } else {
                var lo = new double[nSt];
                var hi = new double[nSt];
                Array.Fill(lo, double.NegativeInfinity);
                Array.Fill(hi, double.PositiveInfinity);
                if (startZ.HasValue) { lo[0] = hi[0] = startZ.Value; }
                if (endZ.HasValue) { lo[nSt - 1] = hi[nSt - 1] = endZ.Value; }

                // Propagate exact reachable cones from startZ (forward) and endZ (backward).
                for (int i = 1; i < nSt; ++i) {
                    double dzMax = maxSlope * (sArr[i] - sArr[i - 1]);
                    if (double.IsFinite(lo[i - 1])) lo[i] = Math.Max(lo[i], lo[i - 1] - dzMax);
                    if (double.IsFinite(hi[i - 1])) hi[i] = Math.Min(hi[i], hi[i - 1] + dzMax);
                }
                for (int i = nSt - 2; i >= 0; --i) {
                    double dzMax = maxSlope * (sArr[i + 1] - sArr[i]);
                    if (double.IsFinite(lo[i + 1])) lo[i] = Math.Max(lo[i], lo[i + 1] - dzMax);
                    if (double.IsFinite(hi[i + 1])) hi[i] = Math.Min(hi[i], hi[i + 1] + dzMax);
                }

                // Clamp ground profile into the feasible cone intersection, then average two independent
                // maxSlope-Lipschitz passes (forward and backward) so the result is symmetric under reversal
                // while remaining inside [lo, hi] and satisfying |dz/ds| <= maxSlope.
                var clamped = new double[nSt];
                for (int i = 0; i < nSt; ++i) {
                    double l = lo[i], h = hi[i];
                    if (l > h) { double mid = 0.5 * (l + h); l = h = mid; }
                    clamped[i] = Math.Clamp(gzArr[i], l, h);
                }
                var fwd = new double[nSt];
                var bwd = new double[nSt];
                fwd[0] = clamped[0];
                for (int i = 1; i < nSt; ++i) {
                    double dzMax = maxSlope * (sArr[i] - sArr[i - 1]);
                    double l = Math.Max(lo[i], fwd[i - 1] - dzMax);
                    double h = Math.Min(hi[i], fwd[i - 1] + dzMax);
                    if (l > h) { double mid = 0.5 * (l + h); l = h = mid; }
                    fwd[i] = Math.Clamp(clamped[i], l, h);
                }
                bwd[nSt - 1] = clamped[nSt - 1];
                for (int i = nSt - 2; i >= 0; --i) {
                    double dzMax = maxSlope * (sArr[i + 1] - sArr[i]);
                    double l = Math.Max(lo[i], bwd[i + 1] - dzMax);
                    double h = Math.Min(hi[i], bwd[i + 1] + dzMax);
                    if (l > h) { double mid = 0.5 * (l + h); l = h = mid; }
                    bwd[i] = Math.Clamp(clamped[i], l, h);
                }
                for (int i = 0; i < nSt; ++i)
                    pzArr[i] = 0.5 * (fwd[i] + bwd[i]);
            }

            // 4. Flat-cross-slope trapezoidal end areas (using centerline groundZ) and average-end-area volume integration.
            double maxAchSlope = 0.0;
            double cumCut = 0.0, cumFill = 0.0;
            var stations = new List<CorridorStation>(nSt);
            double prevCutA = 0.0, prevFillA = 0.0;

            for (int i = 0; i < nSt; ++i) {
                double gradeDeg = 0.0;
                if (i > 0) {
                    double ds = sArr[i] - sArr[i - 1];
                    double sl = ds > 0.0 ? Math.Abs(pzArr[i] - pzArr[i - 1]) / ds : 0.0;
                    if (sl > maxAchSlope) maxAchSlope = sl;
                    gradeDeg = Math.Atan(sl) * 180.0 / Math.PI;
                }

                // Integrate crown cut/fill area plus symmetric trapezoidal batter wings for local cross-section height dh.
                double dh = gzArr[i] - pzArr[i]; // >0 = cut, <0 = fill
                double cutA = 0.0, fillA = 0.0;
                if (dh > 0.0) {
                    // Crown width * dh + 2 * (0.5 * (dh * cutH) * dh)
                    cutA = crownWidthM * dh + cutH * dh * dh;
                } else if (dh < 0.0) {
                    double f = -dh;
                    fillA = crownWidthM * f + fillH * f * f;
                }
                if (i > 0) {
                    double ds = sArr[i] - sArr[i - 1];
                    cumCut += 0.5 * (prevCutA + cutA) * ds;
                    cumFill += 0.5 * (prevFillA + fillA) * ds;
                }
                prevCutA = cutA;
                prevFillA = fillA;

                stations.Add(new CorridorStation {
                    StationM = sArr[i],
                    X = xArr[i],
                    Y = yArr[i],
                    Tx = txArr[i],
                    Ty = tyArr[i],
                    GroundZ = gzArr[i],
                    ProfileZ = pzArr[i],
                    GradeDeg = gradeDeg,
                    CutAreaM2 = cutA,
                    FillAreaM2 = fillA,
                    CumulativeCutM3 = cumCut,
                    CumulativeFillM3 = cumFill
                });
            }

            return new CorridorAlignment {
                Name = name ?? "Corridor",
                Kind = kind,
                CrownWidthM = crownWidthM,
                CutSlopeHperV = cutH,
                FillSlopeHperV = fillH,
                MaxGradeDeg = maxGradeDeg,
                MinBendRadiusM = minBendRadiusM,
                TotalLengthM = totalLen,
                TotalCutM3 = cumCut,
                TotalFillM3 = cumFill,
                AchievedMaxGradeDeg = Math.Atan(maxAchSlope) * 180.0 / Math.PI,
                Stations = stations,
                GroundZ = groundZ
            };
        }

        /// <summary>
        /// Evaluates the corridor design surface elevation at (<paramref name="x"/>, <paramref name="y"/>):
        /// crown elevation inside <c>CrownWidthM / 2</c>, batter plane outside until catching <see cref="GroundZ"/>,
        /// and unchanged <see cref="GroundZ"/> beyond the daylight catch-line.
        /// Note: runs in <c>O(Stations.Count)</c> per query, and endpoint clamping (<c>t in [0, 1]</c>) produces
        /// semicircular end caps beyond stations 0 and <c>n - 1</c> (whereas <see cref="TotalCutM3"/> and
        /// <see cref="TotalFillM3"/> integrate flat end areas strictly between station 0 and station <c>n - 1</c>).
        /// </summary>
        public double TargetZ(double x, double y)
        {
            double gz = GroundZ(x, y);
            if (!double.IsFinite(gz) || Stations.Count < 2) return gz;

            double bestDist2 = double.PositiveInfinity;
            double bestProfZ = gz;
            for (int i = 0; i + 1 < Stations.Count; ++i) {
                var a = Stations[i];
                var b = Stations[i + 1];
                double dx = b.X - a.X, dy = b.Y - a.Y;
                double l2 = dx * dx + dy * dy;
                double t = l2 > 0.0 ? Math.Clamp(((x - a.X) * dx + (y - a.Y) * dy) / l2, 0.0, 1.0) : 0.0;
                double px = a.X + t * dx, py = a.Y + t * dy;
                double d2 = (x - px) * (x - px) + (y - py) * (y - py);
                if (d2 < bestDist2) {
                    bestDist2 = d2;
                    bestProfZ = a.ProfileZ + t * (b.ProfileZ - a.ProfileZ);
                }
            }

            double lat = Math.Sqrt(bestDist2);
            double halfCrown = 0.5 * CrownWidthM;
            if (lat <= halfCrown) return bestProfZ;
            double offset = lat - halfCrown;
            if (bestProfZ < gz) {
                // Cut template rises from crown at 1 : CutSlopeHperV until daylighting into ground.
                double batterZ = bestProfZ + offset / CutSlopeHperV;
                return Math.Min(gz, batterZ);
            }
            if (bestProfZ > gz) {
                // Fill template slopes down from crown at 1 : FillSlopeHperV until catching ground.
                double batterZ = bestProfZ - offset / FillSlopeHperV;
                return Math.Max(gz, batterZ);
            }
            return gz;
        }

        /// <summary>
        /// Wraps this corridor as a cut-and-fill <see cref="DesignSurface"/>.
        /// Uses <paramref name="floorZ"/> if provided, otherwise derives a datum below the lowest station profile/ground elevation
        /// (preserving vertical translation invariance and supporting sub-zero NHN pit elevations).
        /// </summary>
        public DesignSurface ToDesignSurface(string baseEpochName = "E0", double? floorZ = null)
        {
            double fz;
            if (floorZ.HasValue) {
                if (!double.IsFinite(floorZ.Value)) throw new ArgumentOutOfRangeException(nameof(floorZ));
                fz = floorZ.Value;
            } else {
                double minZ = double.PositiveInfinity;
                for (int i = 0; i < Stations.Count; ++i) {
                    if (Stations[i].ProfileZ < minZ) minZ = Stations[i].ProfileZ;
                    if (Stations[i].GroundZ < minZ) minZ = Stations[i].GroundZ;
                }
                fz = double.IsFinite(minZ) ? minZ - Math.Max(1.0, CrownWidthM) : 0.0;
            }
            return DesignSurface.FromFunction(TargetZ, DesignSurfaceKind.Mixed, GroundZ,
                name: Name, baseEpochName: baseEpochName, floorZ: fz);
        }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "Corridor '{0}' ({1}): len={2:F1} m, stations={3}, crown={4:F1} m, maxGrade={5:F2}/{6:F2} deg, cut={7:F0} m3, fill={8:F0} m3",
                Name, Kind, TotalLengthM, Stations.Count, CrownWidthM, AchievedMaxGradeDeg, MaxGradeDeg, TotalCutM3, TotalFillM3);

        static List<Vector2d> ExpandWithFillets(IReadOnlyList<Vector2d> pts, double radius, double arcStepM, long maxRawPoints)
        {
            var res = new List<Vector2d>(Math.Min(pts.Count * 4, 4096)) { pts[0] };
            if (!(radius > 0.0) || pts.Count < 3) {
                for (int i = 1; i < pts.Count; ++i) res.Add(pts[i]);
                return res;
            }
            for (int i = 1; i + 1 < pts.Count; ++i) {
                Vector2d prev = pts[i - 1], curr = pts[i], next = pts[i + 1];
                Vector2d v1 = prev - curr, v2 = next - curr;
                double l1 = v1.Length, l2 = v2.Length;
                if (!(l1 > 0.0) || !(l2 > 0.0)) { res.Add(curr); continue; }
                Vector2d u1 = v1 / l1, u2 = v2 / l2;
                double dot = Math.Clamp(u1.Dot(u2), -1.0, 1.0);
                double ang = Math.Acos(dot); // interior angle in [0, pi]
                if (ang > Math.PI - 1e-3 || ang < 1e-3) { res.Add(curr); continue; }

                double tanHalf = Math.Tan(0.5 * ang);
                double maxTanLen = 0.49 * Math.Min(l1, l2);
                double rEff = Math.Min(radius, maxTanLen * tanHalf);
                double tanLen = rEff / tanHalf;
                double coordScale = Math.Max(1.0, Math.Max(Math.Abs(curr.x), Math.Abs(curr.y)));
                double relEps = Math.Max(arcStepM * 1e-9, coordScale * 1e-12);
                if (!(rEff > relEps) || !(tanLen > relEps)) { res.Add(curr); continue; }

                Vector2d pA = curr + u1 * tanLen;
                Vector2d pB = curr + u2 * tanLen;
                Vector2d bis = (u1 + u2).Normalized;
                double cDist = rEff / Math.Sin(0.5 * ang);
                Vector2d center = curr + bis * cDist;
                double a0 = Math.Atan2(pA.y - center.y, pA.x - center.x);
                double a1 = Math.Atan2(pB.y - center.y, pB.x - center.x);
                double sweep = a1 - a0;
                while (sweep > Math.PI) sweep -= 2.0 * Math.PI;
                while (sweep < -Math.PI) sweep += 2.0 * Math.PI;
                double segsD = Math.Ceiling(Math.Abs(sweep) * rEff / arcStepM);
                long remainingBudget = maxRawPoints - res.Count - (pts.Count - i);
                if (!double.IsFinite(segsD) || segsD < 0.0 || segsD + 1.0 > remainingBudget)
                    throw new ArgumentOutOfRangeException(nameof(arcStepM),
                        $"Fillet arc at vertex {i} requires {segsD:F0} segments, exceeding raw point budget ({maxRawPoints}).");
                int segs = Math.Max(2, (int)segsD);
                for (int k = 0; k <= segs; ++k) {
                    double a = a0 + sweep * k / segs;
                    res.Add(new Vector2d(center.x + rEff * Math.Cos(a), center.y + rEff * Math.Sin(a)));
                }
            }
            res.Add(pts[pts.Count - 1]);
            return res;
        }
    }
}
