using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace LigniteDesktop
{
    public enum DumpMode
    {
        Tiefschuettung,  // low dump below track level into the pit floor
        Hochschuettung,  // high dump above track level (recultivation / dams)
        Schwenkbetrieb   // continuous slewing arc block dump along BSW rail
    }

    public enum SpreaderState
    {
        Idle,
        DumpingSlew,
        AdvancingAlongBelt
    }

    /// <summary>
    /// Simulates a 240,000 m3/d class 3-belt spreader (Absetzer)
    /// coupled to a 4-crawler belt tripper car (Bandschleifenwagen / BSW) on the dump bench conveyor.
    /// Uses a continuous state machine (DumpingSlew / AdvancingAlongBelt with Pendelbetrieb reversal)
    /// so the BSW and spreader never teleport along the conveyor.
    /// </summary>
    public sealed class SpreaderAgent
    {
        public const double SwellFactor = 1.25;
        public const double BoomLengthM = 100.0;
        /// <summary> Physical receiving bridge length from tripper car (BSW) to spreader crawler (#3146 Phase 2: 124.6-142.0 m across 2023/2025). </summary>
        public const double BridgeLengthM = 130.0;
        /// <summary> Pivot-dependent perpendicular offset of the spreader crawler track from the dump bench rail (#3146 Phase 2: 8-75 m range). </summary>
        public const double BridgePerpOffsetM = 45.0;
        /// <summary> Along-rail projection of the <see cref="BridgeLengthM"/> receiving bridge at <see cref="BridgePerpOffsetM"/> perpendicular offset. </summary>
        public static readonly double BridgeAlongOffsetM =
            Math.Sqrt(Math.Max(0.0, BridgeLengthM * BridgeLengthM - BridgePerpOffsetM * BridgePerpOffsetM));
        public const double CrestSetbackM = 28.0;
        /// <summary> Maximum traversable terrain slope for a 5,000 t crawler-mounted spreader (degrees). </summary>
        public const double MaxCrawlerSlopeDeg = 7.0;
        /// <summary> the one limit of a spreader crawler's grade (BSW rail and crawler path): the design slope plus the planner's grade tolerance; the move check and the audit (I1) both use it </summary>
        /// <summary> the baseline (m) over which a crawler grade is judged: the move check looks this far ahead and the audit measures over at least this travelled stretch, like the planner's grade baseline for the excavators </summary>
        public const double CrawlerGradeBaselineM = 8.0;
        public static double CrawlerGradeLimitDeg => MaxCrawlerSlopeDeg + TerrainPlanner.GradeToleranceDeg;
        /// <summary> steepest grade measured on the ground between the poses of the BSW and of the crawler over travelled stretches of at least <see cref="CrawlerGradeBaselineM"/> (independent audit of the moves) </summary>
        public double MaxBswGradeDeg { get; private set; }
        public double MaxCrawlerPathGradeDeg { get; private set; }
        Vector2? _auditBsw, _auditSp;
        void AuditMove(DgmTileStore store)
        {
            if (_auditBsw == null) { _auditBsw = BswPos; _auditSp = Pos; return; }
            // each reference point moves on only once its own pose has travelled the baseline, so a crawler that moves little is measured over a longer stretch, never skipped
            double d = Vector2.Distance(BswPos, _auditBsw.Value);
            if (d >= CrawlerGradeBaselineM) {
                MaxBswGradeDeg = Math.Max(MaxBswGradeDeg, Math.Atan(Math.Abs(store.SampleHeight(BswPos.X, BswPos.Y) - store.SampleHeight(_auditBsw.Value.X, _auditBsw.Value.Y)) / d) * 180.0 / Math.PI);
                _auditBsw = BswPos;
            }
            double ds = Vector2.Distance(Pos, _auditSp.Value);
            if (ds >= CrawlerGradeBaselineM) {
                MaxCrawlerPathGradeDeg = Math.Max(MaxCrawlerPathGradeDeg, Math.Atan(Math.Abs(store.SampleHeight(Pos.X, Pos.Y) - store.SampleHeight(_auditSp.Value.X, _auditSp.Value.Y)) / ds) * 180.0 / Math.PI);
                _auditSp = Pos;
            }
        }
        /// <summary> Dump capacity in bank m3 per hour: assumed equal to the 10,000 loose m3/h of the excavator class it is paired with (240,000 m3/day, en.wikipedia.org/wiki/Bagger_288); no published spreader figure was found </summary>
        public double CapacityBankM3PerHour { get; set; } = 10000.0 / SwellFactor;
        double _dumpBudgetM3;
        public const double ReposeAngleDeg = 24.0;   // geotechnical Kippe slope (18-28 deg, shallower than natural cut faces)
        public int LastMaterialClass { get; private set; } = 1;
        /// <summary> the outer slope of a dump is limited to the stable face angle of its height (invariant I10 for made ground); on by default </summary>
        public bool LimitToStableDumpFace { get; set; } = true;
        public double LastDumpFaceHeightM { get; private set; }
        public double LastDumpFaceDeg { get; private set; }
        public int DumpFaceLimitedSteps { get; private set; }

        /// <summary> I10 for made ground: the outer slope of a heap is at most the stable face angle of its own height (PitSlopeSizing.DumpFaceDeg; 0 = no angle holds, then the 10 degree floor, as for cut faces) </summary>
        public static double LimitReposeToStableFace(double reposeDeg, double faceHeightM)
            => double.IsNaN(faceHeightM) ? Math.Min(reposeDeg, 10.0) : Math.Min(reposeDeg, Math.Min(65.0, Math.Max(PitSlopeSizing.DumpFaceDeg(faceHeightM), 10.0)));   // no height known: the floor, never the steeper repose angle

        /// <summary> height of the dump face at the discharge point: the target level above the lowest ground within 160 m (the toe the outer slope runs down to) </summary>
        public static double DumpFaceHeightM(DgmTileStore store, double x, double y, double targetZ)
        {
            double low = store.SampleHeight(x, y);
            // the dump spreads up to 250 m (DumpTerrace), so the toe of the outer slope can lie well beyond 40 m: rings at 40, 80 and 160 m
            foreach (double ring in new[] { 40.0, 80.0, 160.0 })
                for (int k = 0; k < 8; ++k) {
                    double a = k * Math.PI / 4.0;
                    low = Math.Min(low, store.SampleHeight(Math.Clamp(x + ring * Math.Cos(a), 1.0, store.WidthMetres - 1.0), Math.Clamp(y + ring * Math.Sin(a), 1.0, store.HeightMetres - 1.0)));
                }
            return Math.Max(1.0, targetZ - low);
        }

        public static double ReposeAngleForClass(int materialClass) => materialClass switch {
            0 => 20.0,   // Loess / topsoil recultivation cap
            2 => 19.0,   // Clay / silt (flat slope for stability)
            _ => 26.0    // Sand / gravel Stuetzkoerper
        };

        public DumpMode Mode { get; set; } = DumpMode.Tiefschuettung;
        /// <summary> lift (m) above the bench planum an Auto Mode high-dump (Hochschuettung) spreader builds to; also the dump height its bench room is measured for </summary>
        public const double HighDumpLiftM = 10.0;
        public double TargetLiftM { get; set; } = -12.0;
        public float SlewHalfArcRad { get; set; } = 50f * MathF.PI / 180f;
        public float SlewRateRadPerSec { get; set; } = 0.045f;
        public bool DumpToRight { get; set; } = true;
        /// <summary> Real crawler travel speed along the Kippstrossenband (~8.4 m/min, within 2-10 m/min class speed). </summary>
        public double CrawlerSpeedMs { get; set; } = 0.14;
        /// <summary> Forward/reverse step length along the BSW rail between overlapping radial dump fans. </summary>
        public double AdvanceStepM { get; set; } = 7.5;
        /// <summary>
        /// R4 slewing blocks (concept doc 9.13): at a slew reversal the spreader advances only if the half arc just swept had no room anywhere, so it fills
        /// a block from one stand and travels on volume, not on time. False: advance after every half slew (before R4).
        /// </summary>
        public bool AdvanceOnlyWhenArcFull { get; set; } = true;
        bool _arcHadRoom;
        /// <summary> Diagnostics (no effect on the run): slew reversals that kept the stand / scheduled an advance; advances stopped because the next track point is not traversable; dumps tried and refused (placed under half the load), refused ones with the ground under the tip still below the target. </summary>
        public long DiagKept, DiagAdvances, DiagAdvanceBlocked, DiagDumps, DiagRefused, DiagRefusedTipLow;
        /// <summary> slew reversals at which the spreader stayed on its stand because the arc still had room (R4) </summary>
        public int StandsKept { get; private set; }

        public SpreaderState State { get; private set; } = SpreaderState.Idle;
        public int TravelDirection { get; private set; } = 1;
        public double BenchPlanumZ { get; private set; }
        bool _hasBenchPlanum;
        double _targetBswDistM;

        public double BswDistanceM { get; private set; }
        public Vector2 BswPos { get; private set; }
        public double BswZ { get; private set; }
        public float BswHeading { get; private set; }

        public Vector2 Pos { get; private set; }
        public double Z { get; private set; }
        public float Yaw { get; private set; }
        public float BoomSlew { get; private set; }
        public float BoomPitch { get; private set; }
        public int SlewDirection { get; private set; } = 1;

        public double PendingBankM3 { get; private set; }
        /// <summary> Seconds in which the terrain at the discharge tip took less than was asked (the volume stays in the buffer; the spreader slews on and advances). </summary>
        public double NoRoomSeconds { get; private set; }
        /// <summary> Seconds since the last dump that was placed completely; while it is above <see cref="StuckShiftAfterSeconds"/> the dump bench is moved even if the spreader has not finished a pass. </summary>
        public double NoRoomStreakSeconds { get; private set; }
        /// <summary> Loose m3 dumped since the dump bench was last moved; the planned move is due at <see cref="PlannedShiftFraction"/> of the strip capacity (<see cref="FaceAdvanceModel.DumpStripCapacityLooseM3"/>). </summary>
        public double LooseSinceShiftM3 { get; private set; }
        public void NoteDumpBenchMoved() { LooseSinceShiftM3 = 0.0; _auditBsw = null; _auditSp = null; }
        public const double PlannedShiftFraction = 0.9;
        /// <summary> Fill room (loose m3) of the dump strip measured along the bench when it was set up or last moved (<see cref="AutoMineCoordinator.DumpRoomM3"/>); NaN until measured. A deep dump into a pit holds far more than the 25 m strip model (concept doc 9.13i). </summary>
        public double MeasuredStripLooseM3 { get; set; } = double.NaN;
        public bool PlannedShiftDue(double stripCapacityLooseM3) => stripCapacityLooseM3 > 0 && LooseSinceShiftM3 >= PlannedShiftFraction * stripCapacityLooseM3;
        public const double StuckShiftAfterSeconds = 900.0;
        public bool IsStuckForShift => NoRoomStreakSeconds >= StuckShiftAfterSeconds;
        public void ResetStuckStreak() { NoRoomStreakSeconds = 0.0; }
        public double DumpedBankM3 { get; private set; }
        public double DumpedLooseM3 { get; private set; }
        /// <summary> bank m3 this spreader received from the belts (= dumped + pending) </summary>
        public double ReceivedBankM3 { get; private set; }
        /// <summary> loose m3 the terrain really received from this spreader (measured on the stored heights) </summary>
        public double PlacedLooseM3 { get; private set; }
        /// <summary> dumped (requested) minus placed loose volume: the part of the request that did not become geometry (positive) or overfill (negative) </summary>
        public double DumpDeviationLooseM3 => DumpedLooseM3 - PlacedLooseM3;
        bool _passWrapped;
        double _passDumpedBankM3;

        /// <summary>
        /// Size of the receiving buffer of the spreader (BSW bridge hopper plus discharge boom load) in bank m3. When <see cref="PendingBankM3"/> reaches it the
        /// belt in front holds its material (interlock). ASSUMED value; real hopper volumes are not published.
        /// </summary>
        public double BufferBankM3 { get; set; } = DefaultBufferBankM3;
        public const double DefaultBufferBankM3 = 400.0;
        /// <summary> true while the spreader can take another packet from the belt </summary>
        public bool CanReceive => PendingBankM3 < BufferBankM3;
        /// <summary> optional up/down process; while the machine is down it neither slews, travels nor dumps (null: always available) </summary>
        public MachineAvailability Availability { get; set; }
        /// <summary> seconds with material waiting that the spreader could not dump (down, or the envelope at the discharge point is full) </summary>
        public double StalledSeconds { get; private set; }
        /// <summary> loose m3 the terrain could not take at the discharge point and that went back into the buffer (it is dumped again after the spreader moved) </summary>
        public double ReturnedLooseM3 { get; private set; }
        int _failedAttemptsHere;
        Vector2 _lastFailedTip;
        double _failedCooldownS;
        int _endReversalsWithoutDump;

        public bool ConsumePassWrapped()
        {
            if (!_passWrapped) return false;
            _passWrapped = false;
            return true;
        }

        public Vector2 DischargeTip => new Vector2(
            Pos.X + (float)(BoomLengthM * Math.Cos(Yaw + BoomSlew)),
            Pos.Y + (float)(BoomLengthM * Math.Sin(Yaw + BoomSlew)));

        public void ResetToConveyor(DgmTileStore store, ConveyorSegment dumpBench)
        {
            PendingBankM3 = 0;
            DumpedBankM3 = 0;
            DumpedLooseM3 = 0;
            ReceivedBankM3 = 0;
            PlacedLooseM3 = 0;
            _passWrapped = false;
            _passDumpedBankM3 = 0;
            ReturnedLooseM3 = 0; StalledSeconds = 0; _failedCooldownS = 0; _endReversalsWithoutDump = 0; _failedAttemptsHere = 0;
            double minD = dumpBench != null ? Math.Min(40.0, dumpBench.LengthM * 0.2) : 40.0;
            BswDistanceM = minD;
            _targetBswDistM = minD;
            TravelDirection = 1;
            State = SpreaderState.Idle;
            BoomSlew = 0f;
            SlewDirection = 1;
            RefreshBenchPlanum(store, dumpBench);
            SyncPoseFromBsw(store, dumpBench);
        }

        /// <summary>
        /// Locks the horizontal Kippstrosse design elevation (<see cref="BenchPlanumZ"/>) from the median height
        /// along <paramref name="dumpBench"/> so target terrace elevation stays level rather than undulating with local BSW bumps.
        /// </summary>
        public void RefreshBenchPlanum(DgmTileStore store, ConveyorSegment dumpBench)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return;
            const int n = 9;
            var zs = new double[n];
            for (int i = 0; i < n; ++i) {
                Vector2 p = dumpBench.SamplePointAt(dumpBench.LengthM * i / (n - 1));
                zs[i] = store.SampleHeight(
                    Math.Clamp(p.X, 10.0, store.WidthMetres - 10.0),
                    Math.Clamp(p.Y, 10.0, store.HeightMetres - 10.0));
            }
            Array.Sort(zs);
            BenchPlanumZ = zs[n / 2];
            _hasBenchPlanum = true;
        }

        public double EffectiveTargetZ() => Mode == DumpMode.Hochschuettung
            ? BenchPlanumZ + Math.Clamp(Math.Abs(TargetLiftM), 3.0, 22.0)
            : BenchPlanumZ + Math.Clamp(TargetLiftM, -18.0, 0.0);

        /// <summary>
        /// Checks whether the newly filled terrace strip ahead of <paramref name="dumpBench"/> has risen close enough
        /// to <see cref="BenchPlanumZ"/> to safely advance the Kippstrossenband onto it (Tiefschuettung Bandruecken).
        /// </summary>
        public bool IsForwardStripReadyForShift(DgmTileStore store, ConveyorSegment dumpBench, float lateralShiftM)
        {
            LastShiftEarthworkM3 = 0.0;
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return false;
            if (!_hasBenchPlanum) RefreshBenchPlanum(store, dumpBench);
            Vector2 dir = dumpBench.Points[dumpBench.Points.Count - 1] - dumpBench.Points[0];
            if (dir.LengthSquared() < 1f) return false;
            dir = Vector2.Normalize(dir);
            Vector2 normal = new Vector2(-dir.Y, dir.X) * lateralShiftM;
            double reqZ = EffectiveTargetZ() - 3.5;
            int ready = 0;
            const int probes = 7;
            for (int i = 0; i < probes; ++i) {
                Vector2 p = dumpBench.SamplePointAt(dumpBench.LengthM * (0.12 + 0.76 * i / (probes - 1))) + normal;
                double z = store.SampleHeight(
                    Math.Clamp(p.X, 10.0, store.WidthMetres - 10.0),
                    Math.Clamp(p.Y, 10.0, store.HeightMetres - 10.0));
                if (z >= reqZ) ready++;
            }
            return ready >= 5;
        }

        /// <summary>
        /// Checks whether shifting <paramref name="dumpBench"/> laterally by <paramref name="lateralShiftM"/> keeps both
        /// the Kippstrossenband and the spreader crawler track on level traversable ground (no climbing/descending bench slopes).
        /// </summary>
        public bool IsShiftTrackLevel(DgmTileStore store, ConveyorSegment dumpBench, float lateralShiftM)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return false;
            if (!_hasBenchPlanum) RefreshBenchPlanum(store, dumpBench);
            Vector2 dir = dumpBench.Points[dumpBench.Points.Count - 1] - dumpBench.Points[0];
            if (dir.LengthSquared() < 1f) return false;
            dir = Vector2.Normalize(dir);
            Vector2 leftNormal = new Vector2(-dir.Y, dir.X);
            Vector2 shift = leftNormal * lateralShiftM;
            float sideSign = DumpToRight ? -1f : 1f;
            Vector2 crawlerOffset = leftNormal * (sideSign * (float)BridgePerpOffsetM);
            double maxTan = Math.Tan((MaxCrawlerSlopeDeg + 0.5) * Math.PI / 180.0);
            const int probes = 9;
            for (int i = 0; i < probes; ++i) {
                Vector2 pBelt = dumpBench.SamplePointAt(dumpBench.LengthM * i / (probes - 1)) + shift;
                if (pBelt.X < 60f || pBelt.Y < 60f || pBelt.X > store.WidthMetres - 60.0 || pBelt.Y > store.HeightMetres - 60.0)
                    return false;
                double zBelt = store.SampleHeight(pBelt.X, pBelt.Y);
                if (Math.Abs(zBelt - BenchPlanumZ) > 4.5) return false;
                if (store.Gradient(pBelt.X, pBelt.Y, 10.0) > maxTan) return false;

                Vector2 pSp = pBelt + crawlerOffset;
                if (pSp.X >= 30f && pSp.Y >= 30f && pSp.X <= store.WidthMetres - 30.0 && pSp.Y <= store.HeightMetres - 30.0) {
                    double zSp = store.SampleHeight(pSp.X, pSp.Y);
                    if (Math.Abs(zSp - BenchPlanumZ) > 6.0) return false;
                    if (store.Gradient(pSp.X, pSp.Y, 10.0) > maxTan * 1.25) return false;
                }
            }
            return true;
        }

        /// <summary>
        /// Makes the shifted track level when the ground does not allow the shift as it is: the dozer work of a real dump bench move. The shifted belt line and the crawler path beside it
        /// are graded to <see cref="BenchPlanumZ"/> (the earthwork is booked in the store). Refused (false, nothing carved) when the ground is more than
        /// <see cref="MaxPlanumDeviationM"/> away from the planum somewhere on the lines, or the earthwork estimate is above <see cref="MaxShiftEarthworkM3"/>.
        /// </summary>
        /// <summary> Allows the old way to make a moved dump bench track level: dozers regrade it (<see cref="TryPrepareShiftPlanum"/>, priced in dozer hours). Default off: the spreader builds its next track by dumping (<see cref="IsSelfBuiltTrackReady"/>) and dozers work on ramps and roads only. </summary>
        public bool DozerLevelledMoves { get; set; }
        /// <summary> Largest deviation (m) of the shifted belt line from the chord of its usable run (crawler path: 1.5 times) that still counts as a smooth self-built track (named parameter, ASSUMED: the dump tolerance is 0.35 m, the crawler tolerates a few degrees). </summary>
        public double SelfBuiltFlatnessM { get; set; } = 2.0;
        /// <summary> Why the last <see cref="IsSelfBuiltTrackReady"/> said no. </summary>
        public string SelfBuiltReason { get; private set; } = "";
        /// <summary> Shortest working stretch (m) of a dump bench that a self-built track must offer the spreader (named parameter, ASSUMED: the spreader pendulum needs room to slew and advance). </summary>
        public double MinUsableStretchM { get; set; } = 80.0;

        /// <summary>
        /// A dump bench move without dozers: the shifted belt line and crawler path lie on ground the spreader has built itself, so they are flat (height spread within
        /// <see cref="SelfBuiltFlatnessM"/> along both lines) and the crawler gradient limit holds. No earthwork is done; if the strip is not built yet the spreader keeps dumping.
        /// </summary>
        public bool IsSelfBuiltTrackReady(DgmTileStore store, ConveyorSegment dumpBench, float lateralShiftM)
        {
            SelfBuiltReason = "";
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return false;
            Vector2 dir = dumpBench.Points[dumpBench.Points.Count - 1] - dumpBench.Points[0];
            if (dir.LengthSquared() < 1f) return false;
            dir = Vector2.Normalize(dir);
            Vector2 leftNormal = new Vector2(-dir.Y, dir.X);
            Vector2 shift = leftNormal * lateralShiftM;
            Vector2 crawlerOffset = leftNormal * ((DumpToRight ? -1f : 1f) * (float)BridgePerpOffsetM);
            double maxTan = Math.Tan((MaxCrawlerSlopeDeg + 0.5) * Math.PI / 180.0);
            const int probes = 13;
            // the spreader does not need the whole bench level: it needs a usable stretch (slope within the crawler limit on the belt line and the crawler path) that holds its present position
            // and is long enough to work on; the belt ends and pit-edge flanks outside it are not used (the spreader reverses at steep ground, see IsBeltPointTraversable)
            double margin = Math.Min(20.0, dumpBench.LengthM * 0.1), workLo = margin, workHi = Math.Max(margin, dumpBench.LengthM - margin);
            var zb = new double[probes]; var zc = new double[probes]; var ok = new bool[probes];
            for (int i = 0; i < probes; ++i) {
                Vector2 pb = dumpBench.SamplePointAt(workLo + (workHi - workLo) * i / (probes - 1)) + shift, pc = pb + crawlerOffset;
                if (pb.X < 60f || pb.Y < 60f || pb.X > store.WidthMetres - 60.0 || pb.Y > store.HeightMetres - 60.0 || pc.X < 60f || pc.Y < 60f || pc.X > store.WidthMetres - 60.0 || pc.Y > store.HeightMetres - 60.0) continue;
                zb[i] = store.SampleHeight(pb.X, pb.Y); zc[i] = store.SampleHeight(pc.X, pc.Y);
                ok[i] = store.Gradient(pb.X, pb.Y, 10.0) <= maxTan && store.Gradient(pc.X, pc.Y, 10.0) <= maxTan * 1.25;
            }
            int here = (int)Math.Round((Math.Clamp(BswDistanceM, workLo, workHi) - workLo) / Math.Max(1e-6, workHi - workLo) * (probes - 1));
            if (!ok[here]) { SelfBuiltReason = "the spreader's position would be on a slope"; return false; }
            int lo = here, hi = here;
            while (lo > 0 && ok[lo - 1]) --lo;
            while (hi < probes - 1 && ok[hi + 1]) ++hi;
            double stretch = (hi - lo) * (workHi - workLo) / (probes - 1);
            double need = Math.Min(MinUsableStretchM, 0.5 * (workHi - workLo));   // a short bench needs half of its working stretch
            if (stretch < need) { SelfBuiltReason = $"usable stretch {stretch:F0} m"; return false; }
            // roughness, not absolute spread: a long track on a gentle natural slope is fine (the gradient gate above holds); what is not fine is a ridge or hollow against the chord of the run
            double bMin = double.MaxValue, bMax = double.MinValue, cMin = double.MaxValue, cMax = double.MinValue;
            double dbMax = 0.0, dcMax = 0.0; int span = Math.Max(1, hi - lo);
            for (int i = lo; i <= hi; ++i) {
                double t = (double)(i - lo) / span;
                dbMax = Math.Max(dbMax, Math.Abs(zb[i] - (zb[lo] + (zb[hi] - zb[lo]) * t)));
                dcMax = Math.Max(dcMax, Math.Abs(zc[i] - (zc[lo] + (zc[hi] - zc[lo]) * t)));
                bMin = Math.Min(bMin, zb[i]); bMax = Math.Max(bMax, zb[i]); cMin = Math.Min(cMin, zc[i]); cMax = Math.Max(cMax, zc[i]);
            }
            if (dbMax > SelfBuiltFlatnessM) { SelfBuiltReason = $"belt line roughness {dbMax:F1} m"; return false; }
            if (dcMax > SelfBuiltFlatnessM * 1.5) { SelfBuiltReason = $"crawler path roughness {dcMax:F1} m"; return false; }
            double off = Math.Abs((cMin + cMax) / 2 - (bMin + bMax) / 2);
            if (off > 6.0) { SelfBuiltReason = $"crawler path {off:F1} m off the belt line"; return false; }
            return true;
        }

        int _dryRunPause;
        /// <summary> Dozer regrading of a moved track follows the ground within the crawler's grade limit (default) instead of levelling it to the old planum height (the old way, kept for comparison). </summary>
        public bool ProfileGradedMoves { get; set; } = true;
        /// <summary> Dozers regrade the moved track: always when <see cref="DozerLevelledMoves"/> is on, and for the high dump (Hochschuettung), whose track has to be laid again on older ground behind the dump: it cannot be built by dumping. </summary>
        public bool UsesDozersForMoves => DozerLevelledMoves || Mode == DumpMode.Hochschuettung;
        /// <summary> The track of a dump bench move is usable: as it is, built by the spreader itself, or (where dozers are used) after regrading it, priced by <see cref="LastShiftEarthworkM3"/>. </summary>
        public bool MoveTrackReady(DgmTileStore store, ConveyorSegment bench, float shift, List<int> touched)
            => IsShiftTrackLevel(store, bench, shift) || IsSelfBuiltTrackReady(store, bench, shift)
               || (UsesDozersForMoves && PrepareThenCheck(store, bench, shift, touched));

        bool PrepareThenCheck(DgmTileStore store, ConveyorSegment bench, float shift, List<int> touched)
        {
            if (!TryPrepareShiftPlanum(store, bench, shift, touched)) return false;
            bool ok = ProfileGradedMoves ? IsSelfBuiltTrackReady(store, bench, shift) : IsShiftTrackLevel(store, bench, shift);
            if (!ok) { _dryRunPause = 600; }   // graded but still not usable (reason in SelfBuiltReason): not graded and priced again every step; the dozer time is charged with the next move
            return ok;
        }
        /// <summary> Earthwork (m3, cut + fill, from the dry run) of the last successful <see cref="TryPrepareShiftPlanum"/>; the caller turns it into dozer time. </summary>
        public double LastShiftEarthworkM3 { get; private set; }
        /// <summary> Seconds the spreader waits for the dozers after a dump bench move (earthwork / <see cref="TerrainPlanner.EarthworkRateM3PerHour"/>). </summary>
        public double DozerHoldSeconds { get; set; }
        public double TotalDozerHoldHours { get; private set; }
        /// <summary> Earthwork rate of the dump bench crew (m3/h): several dozers work on the spoil side in parallel (named parameter, ASSUMED 8,000; no public figure found). </summary>
        public static double DumpBenchEarthworkRateM3PerHour { get; set; } = 8000.0;
        /// <summary> Starts the dozer wait for the earthwork of the move just made (0 when the track was level already). </summary>
        public void HoldForDozers()
        {
            double h = LastShiftEarthworkM3 / Math.Max(1.0, DumpBenchEarthworkRateM3PerHour);
            LastShiftEarthworkM3 = 0.0;
            if (h <= 0.0) return;
            DozerHoldSeconds = h * 3600.0; TotalDozerHoldHours += h;
        }
        public bool TryPrepareShiftPlanum(DgmTileStore store, ConveyorSegment dumpBench, float lateralShiftM, List<int> touchedTiles)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return false;
            if (!_hasBenchPlanum) RefreshBenchPlanum(store, dumpBench);
            Vector2 dir = dumpBench.Points[dumpBench.Points.Count - 1] - dumpBench.Points[0];
            if (dir.LengthSquared() < 1f) return false;
            dir = Vector2.Normalize(dir);
            Vector2 leftNormal = new Vector2(-dir.Y, dir.X);
            Vector2 shift = leftNormal * lateralShiftM;
            Vector2 crawlerOffset = leftNormal * ((DumpToRight ? -1f : 1f) * (float)BridgePerpOffsetM);
            var belt = new List<Vector2>(); var crawler = new List<Vector2>();
            const int n = 13;
            if (ProfileGradedMoves) {
                // follow the ground within the crawler's grade limit instead of levelling to the old planum: far less earthwork on rugged spoil
                double w0 = store.WidthMetres, h0 = store.HeightMetres;
                for (int i = 0; i < n; ++i) {
                    Vector2 pb = dumpBench.SamplePointAt(dumpBench.LengthM * i / (n - 1)) + shift, pc = pb + crawlerOffset;
                    if (pb.X < 60f || pb.Y < 60f || pb.X > w0 - 60 || pb.Y > h0 - 60 || pc.X < 60f || pc.Y < 60f || pc.X > w0 - 60 || pc.Y > h0 - 60) return false;
                    belt.Add(pb); crawler.Add(pc);
                }
                if (_dryRunPause > 0) { --_dryRunPause; return false; }
                // graded to the same contract the move is judged by (grade limit AND roughness against the chord), on a copy first: the real ground is
                // graded only when the graded track is usable and its price within the bound, never graded for a move that is then refused (doc 9.14)
                double bandB = GradeToChord ? 0.4 * SelfBuiltFlatnessM : double.NaN, bandC = GradeToChord ? 0.4 * 1.5 * SelfBuiltFlatnessM : double.NaN;   // the check measures against the chord of any usable sub-stretch: 0.4 of the flatness each side keeps it within 0.8 of the flatness
                var dryP = store.Clone();
                TerrainPlanner.GradeProfileLine(dryP, belt, MaxCrawlerSlopeDeg, 8.0, "dumpshift", bandB, out double pcb, out double pfb);
                TerrainPlanner.GradeProfileLine(dryP, crawler, MaxCrawlerSlopeDeg, 12.0, "dumpshift", bandC, out double pcc, out double pfc);
                double priceP = pcb + pfb + pcc + pfc;
                if (!(priceP <= MaxShiftEarthworkM3)) { _dryRunPause = 600; ShiftsRefusedByBound++; LastRefusedShiftEarthworkM3 = priceP; return false; }
                if (GradeToChord && !IsSelfBuiltTrackReady(dryP, dumpBench, lateralShiftM)) { _dryRunPause = 600; ShiftsUnusableAfterGrading++; return false; }
                LastShiftEarthworkM3 = priceP;
                touchedTiles.AddRange(TerrainPlanner.GradeProfileLine(store, belt, MaxCrawlerSlopeDeg, 8.0, "dumpshift", bandB, out _, out _));
                touchedTiles.AddRange(TerrainPlanner.GradeProfileLine(store, crawler, MaxCrawlerSlopeDeg, 12.0, "dumpshift", bandC, out _, out _));
                return true;
            }
            double est = 0.0, w = store.WidthMetres, h = store.HeightMetres;
            for (int i = 0; i < n; ++i) {
                Vector2 pb = dumpBench.SamplePointAt(dumpBench.LengthM * i / (n - 1)) + shift, pc = pb + crawlerOffset;
                if (pb.X < 60f || pb.Y < 60f || pb.X > w - 60 || pb.Y > h - 60 || pc.X < 60f || pc.Y < 60f || pc.X > w - 60 || pc.Y > h - 60) return false;
                belt.Add(pb); crawler.Add(pc);
                foreach (var p in new[] { pb, pc }) {
                    double dz = Math.Abs(store.SampleHeight(p.X, p.Y) - BenchPlanumZ);
                    if (dz > MaxPlanumDeviationM) return false;
                    est += dz * (2.0 * 12.0 + dz * TerrainPlanner.EarthworkBatterHperV) * (dumpBench.LengthM / (n - 1));
                }
            }
            if (!(est <= MaxShiftEarthworkM3)) { ShiftsRefusedByBound++; LastRefusedShiftEarthworkM3 = est; return false; }   // same counters as the graded path (counted per attempt: this old path has no dry-run pause)
            var zs = Enumerable.Repeat(BenchPlanumZ, n).ToList();
            if (_dryRunPause > 0) { --_dryRunPause; return false; }   // a refused dry run is not repeated every step (about an hour of 6 s steps)
            {
                // the profile estimate above misses batters climbing spoil ridges (it was 2 to 3 times low on real runs): price the move by a dry run on a copy of the ground
                var dry = store.Clone();
                dry.GradeCorridor(belt, zs, 8.0, TerrainPlanner.EarthworkTanBatter, TerrainPlanner.EarthworkTanBatter, out double cb, out double fb);
                dry.GradeCorridor(crawler, zs, 12.0, TerrainPlanner.EarthworkTanBatter, TerrainPlanner.EarthworkTanBatter, out double cc, out double fc);
                if (cb + fb + cc + fc > MaxShiftEarthworkM3) { _dryRunPause = 600; ShiftsRefusedByBound++; LastRefusedShiftEarthworkM3 = cb + fb + cc + fc; return false; }
                LastShiftEarthworkM3 = cb + fb + cc + fc;
            }
            store.EarthworkTag = "dumpshift";
            touchedTiles.AddRange(store.GradeCorridor(belt, zs, 8.0, TerrainPlanner.EarthworkTanBatter, TerrainPlanner.EarthworkTanBatter, out _, out _));
            touchedTiles.AddRange(store.GradeCorridor(crawler, zs, 12.0, TerrainPlanner.EarthworkTanBatter, TerrainPlanner.EarthworkTanBatter, out _, out _));
            return true;
        }

        /// <summary> Largest distance (m) between the ground and the bench planum on the lines of a shifted dump bench that the dozers will still level (named parameter, assumed). </summary>
        public double MaxPlanumDeviationM { get; set; } = 20.0;
        /// <summary> Most earthwork (m3, estimated) one dump bench move may do (named parameter, ASSUMED: no public figure). Bounds the dozer work per move; with 20 m deviation and no bound the moves booked more fill than the mine excavated. </summary>
        public double MaxShiftEarthworkM3 { get; set; } = 400_000.0;
        /// <summary> Dump bench moves refused because their priced earthwork was above <see cref="MaxShiftEarthworkM3"/>, and the price of the last one (m3, cut + fill). </summary>
        public int ShiftsRefusedByBound { get; private set; }
        /// <summary> Dump bench moves refused because the track graded on a copy of the ground was still not usable (the real ground is left as it is). </summary>
        public int ShiftsUnusableAfterGrading { get; private set; }
        /// <summary> Doc 9.14: dozers grade a moved track to the roughness contract it is judged by and grade the real ground only for a usable move. False: grade to the grade limit only, on the real ground, even when the move is then refused (before 9.14). </summary>
        public bool GradeToChord { get; set; } = true;
        public double LastRefusedShiftEarthworkM3 { get; private set; }
        /// <summary> R3 (concept doc 9.14): a dump bench move may need at most this many hours of the dump bench crew's dozer work (ASSUMED one 8 h shift; no public figure); <see cref="ShiftEarthworkBoundM3"/> turns it into m3. </summary>
        public const double MaxShiftDozerHours = 8.0;
        public static double ShiftEarthworkBoundM3 => MaxShiftDozerHours * DumpBenchEarthworkRateM3PerHour;

        /// <summary> I2b: a move that would make the bridge between the BSW and the spreader steeper than the belt limit (plus tolerance) is refused, unless the bridge is already steeper than the new one would be. </summary>
        internal static bool BridgeMoveAllowed(double candSpZ, double candBswZ, double spZ, double bswZ)
        {
            double bridgeTan = Math.Tan((TerrainPlanner.BeltMaxGradeDeg + TerrainPlanner.GradeToleranceDeg) * Math.PI / 180.0);
            double incNew = Math.Abs(candSpZ - candBswZ) / Math.Max(1.0, BridgeLengthM), incCur = Math.Abs(spZ - bswZ) / Math.Max(1.0, BridgeLengthM);
            if (double.IsNaN(incNew)) return false;   // no height known: no move
            return !(incNew > bridgeTan && incNew > incCur);
        }

        /// <summary>
        /// The stretch [d0, d1] (m along the belt) of a straight dump bench from <paramref name="a"/> to <paramref name="b"/> that a spreader starting at
        /// <paramref name="startD"/> can reach by its own crawler travel: the same step test the spreader applies when it moves
        /// (<see cref="IsBeltPointTraversable"/>: belt-line grade, belt off the planum, crawler-line grade, bridge inclination), walked in
        /// <see cref="AdvanceStepM"/> steps both ways on the current ground. The dump plan's layout rule (docs/internal/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md
        /// section 9.2, amendment) lays the bench only over this stretch, so the spreader can always travel along all of it. (startD, startD) if it cannot move.
        /// </summary>
        public static (double d0, double d1) TraversableRange(DgmTileStore store, Vector2 a, Vector2 b, bool dumpRight, double startD, double stepM = 7.5)
        {
            double len = Vector2.Distance(a, b);
            if (store == null || len < 1.0) return (startD, startD);
            Vector2 dir = (b - a) / (float)len;
            float side = dumpRight ? -1f : 1f;
            Vector2 n = new Vector2(-dir.Y, dir.X) * side;
            double W = store.WidthMetres, H = store.HeightMetres;
            Vector2 Bsw(double d) { Vector2 p = a + dir * (float)Math.Clamp(d, 0.0, len); return new Vector2(Math.Clamp(p.X, 20f, (float)W - 20f), Math.Clamp(p.Y, 20f, (float)H - 20f)); }
            double Zb(double d) { Vector2 p = Bsw(d); return store.SampleHeight(p.X, p.Y); }
            double Zs(double d) { Vector2 p = Bsw(d) + n * (float)BridgePerpOffsetM; return store.SampleHeight(Math.Clamp(p.X, CrestSetbackM, W - CrestSetbackM), Math.Clamp(p.Y, CrestSetbackM, H - CrestSetbackM)); }
            var zs = new double[9];
            for (int i = 0; i < 9; ++i) zs[i] = Zb(len * i / 8.0);
            Array.Sort(zs);
            double planum = zs[4];
            double Walk(int sign)
            {
                double d = Math.Clamp(startD, 0.0, len);
                double margin = Math.Min(20.0, len * 0.1);   // the spreader's own end margin (ScheduleSmoothAdvance)
                double lim = sign > 0 ? Math.Max(margin, len - margin) : margin;
                while (sign > 0 ? d < lim - 1e-6 : d > lim + 1e-6) {
                    double next = sign > 0 ? Math.Min(lim, d + stepM) : Math.Max(lim, d - stepM);
                    double look = Math.Clamp(d + sign * Math.Max(CrawlerGradeBaselineM, Math.Abs(next - d)), 0.0, len);
                    if (!StepTraversable(Zb(look), Zs(look), Zb(d), Zs(d), Math.Max(1.0, Math.Abs(look - d)), planum)) break;
                    d = next;
                }
                return d;
            }
            return (Walk(-1), Walk(1));
        }

        /// <summary> the step test of <see cref="IsBeltPointTraversable"/> on heights: candidate belt and crawler heights against the current ones over the look-ahead </summary>
        internal static bool StepTraversable(double candBswZ, double candSpZ, double bswZ, double spZ, double lookDist, double planum)
        {
            double maxTan = Math.Tan(CrawlerGradeLimitDeg * Math.PI / 180.0);
            bool movingAwayFromPlanum = Math.Abs(candBswZ - planum) > Math.Abs(bswZ - planum) + 0.15;
            if (Math.Abs(candBswZ - bswZ) / lookDist > maxTan) return false;
            if (Math.Abs(candBswZ - planum) > 6.0 && movingAwayFromPlanum) return false;
            if (Math.Abs(candSpZ - spZ) / lookDist > maxTan) return false;
            // invariant I2b at the point of change: the bridge between the BSW and the spreader never gets steeper than the belt limit (a move that would make it steeper is refused)
            return BridgeMoveAllowed(candSpZ, candBswZ, spZ, bswZ);
        }

        bool IsBeltPointTraversable(DgmTileStore store, ConveyorSegment dumpBench, double candidateDistM)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return true;
            double delta = candidateDistM - BswDistanceM;
            if (Math.Abs(delta) < 1e-4) return true;
            // Probe over a real crawler-track lookahead (8 m) so tiny 1 m DGM bumps never stall the spreader,
            // while true steep walls/drop-offs along the Kippstrossenband are strictly blocked.
            double lookSign = Math.Sign(delta);
            double lookD = Math.Clamp(BswDistanceM + lookSign * Math.Max(CrawlerGradeBaselineM, Math.Abs(delta)), 0.0, dumpBench.LengthM);
            double lookDist = Math.Max(1.0, Math.Abs(lookD - BswDistanceM));

            Vector2 candBsw = dumpBench.SamplePointAt(lookD);
            double bx = Math.Clamp(candBsw.X, 20.0, store.WidthMetres - 20.0);
            double by = Math.Clamp(candBsw.Y, 20.0, store.HeightMetres - 20.0);
            double candBswZ = store.SampleHeight(bx, by);

            // the spreader's own crawler path at perpendicular offset BridgePerpOffsetM (consistent with DumpRoomM3, MaxBridgeInclineTan, and shift tracks)
            float sideSign = DumpToRight ? -1f : 1f;
            float dumpNormal = BswHeading + sideSign * MathF.PI * 0.5f;
            Vector2 candSp = candBsw + new Vector2(MathF.Cos(dumpNormal), MathF.Sin(dumpNormal)) * (float)BridgePerpOffsetM;
            double sx = Math.Clamp(candSp.X, 20.0, store.WidthMetres - 20.0);
            double sy = Math.Clamp(candSp.Y, 20.0, store.HeightMetres - 20.0);
            double candSpZ = store.SampleHeight(sx, sy);
            return StepTraversable(candBswZ, candSpZ, BswZ, Z, lookDist, BenchPlanumZ);
        }

        public void SyncPoseFromBsw(DgmTileStore store, ConveyorSegment dumpBench)
        {
            if (dumpBench == null || dumpBench.Points.Count < 2) return;
            BswDistanceM = Math.Clamp(BswDistanceM, 0.0, dumpBench.LengthM);
            BswPos = dumpBench.SamplePointAt(BswDistanceM);
            Vector2 ahead = dumpBench.SamplePointAt(Math.Min(dumpBench.LengthM, BswDistanceM + 5.0));
            Vector2 behind = dumpBench.SamplePointAt(Math.Max(0.0, BswDistanceM - 5.0));
            Vector2 dir = ahead - behind;
            BswHeading = dir.LengthSquared() > 1e-4f ? MathF.Atan2(dir.Y, dir.X) : 0f;

            // Live crawler simulation keeps the spreader perpendicular at BridgePerpOffsetM = 45 m
            // (matching DumpRoomM3, MaxBridgeInclineTan, RefreshBenchPlanum, and shift tracks; avoids bench-end overhang).
            // Physical BridgeLengthM = 130 m governs bridge incline limits and the initial pivot-angled network layouts.
            float sideSign = DumpToRight ? -1f : 1f;
            float dumpNormal = BswHeading + sideSign * MathF.PI * 0.5f;
            Pos = BswPos + new Vector2(MathF.Cos(dumpNormal), MathF.Sin(dumpNormal)) * (float)BridgePerpOffsetM;
            Yaw = dumpNormal;

            if (store != null) {
                BswPos = new Vector2(
                    Math.Clamp(BswPos.X, 20f, (float)store.WidthMetres - 20f),
                    Math.Clamp(BswPos.Y, 20f, (float)store.HeightMetres - 20f));
                Pos = new Vector2(
                    Math.Clamp(Pos.X, (float)CrestSetbackM, (float)store.WidthMetres - (float)CrestSetbackM),
                    Math.Clamp(Pos.Y, (float)CrestSetbackM, (float)store.HeightMetres - (float)CrestSetbackM));
                BswZ = store.SampleHeight(BswPos.X, BswPos.Y);
                Z = store.SampleHeight(Pos.X, Pos.Y);
                if (!_hasBenchPlanum) RefreshBenchPlanum(store, dumpBench);
            }

            // Negative Y-rotation lifts the boom UP (Hochschuettung); gentle positive dip lowers it for Tiefschuettung
            BoomPitch = Mode == DumpMode.Hochschuettung ? -0.22f : 0.08f;
        }

        public void ReceiveOverburden(int materialClass, double bankVolumeM3)
        {
            if (materialClass == 3 || bankVolumeM3 <= 0) return;
            LastMaterialClass = materialClass;
            PendingBankM3 += bankVolumeM3;
            ReceivedBankM3 += bankVolumeM3;
        }

        public void Step(double simDt, DgmTileStore store, ConveyorSegment dumpBench, out List<int> touchedTiles, bool flushAll = false)
        {
            touchedTiles = new List<int>();
            if (store == null || dumpBench == null) return;
            SyncPoseFromBsw(store, dumpBench);
            if (DozerHoldSeconds > 0.0) { DozerHoldSeconds -= simDt; return; }   // the dozers are levelling the moved track: the spreader does not dump meanwhile

            double targetZ = EffectiveTargetZ();
            bool down = Availability != null && simDt > 0 && !Availability.Advance(simDt);
            bool hasWork = PendingBankM3 > 0.01;
            if (down) {
                if (hasWork) StalledSeconds += simDt;
                return;
            }
            if (_failedCooldownS > 0) _failedCooldownS -= simDt;
            if (!hasWork) {
                State = SpreaderState.Idle;
            } else if (simDt > 0) {
                if (State == SpreaderState.Idle) State = SpreaderState.DumpingSlew;

                if (State == SpreaderState.AdvancingAlongBelt) {
                    // Smooth crawler travel along the Kippstrossenband (zero teleporting, never climbs/descends steep slopes)
                    double rem = _targetBswDistM - BswDistanceM;
                    double maxStep = Math.Max(0.01, CrawlerSpeedMs) * simDt;
                    double candDist = Math.Abs(rem) <= maxStep ? _targetBswDistM : BswDistanceM + Math.Sign(rem) * maxStep;
                    if (!IsBeltPointTraversable(store, dumpBench, candDist)) {
                        DiagAdvanceBlocked++;
                        // Safe stop before steep bench slope -> reverse cleanly along the level bench
                        TravelDirection = -TravelDirection;
                        _targetBswDistM = BswDistanceM;
                        State = SpreaderState.DumpingSlew;
                        // a pass also ends where the crawler cannot go on: a spreader that turns round between two blocked ends within a few metres has finished
                        // what the ground around it allows (the dump bench is then moved like at the end of the bench), it does not wait for the bench end it can never reach
                        if (_passDumpedBankM3 >= 25_000.0 || StalledPassComplete()) { _passWrapped = true; _passDumpedBankM3 = 0.0; }
                    } else if (Math.Abs(rem) <= maxStep) {
                        BswDistanceM = _targetBswDistM;
                        State = SpreaderState.DumpingSlew;
                    } else {
                        BswDistanceM = candDist;
                    }
                    SyncPoseFromBsw(store, dumpBench);
                    AuditMove(store);
                } else {
                    Vector2 curTip = DischargeTip;
                    double curTipZ = store.SampleHeight(
                        Math.Clamp(curTip.X, 10.0, store.WidthMetres - 10.0),
                        Math.Clamp(curTip.Y, 10.0, store.HeightMetres - 10.0));
                    bool hasRoomHere = curTipZ < targetZ - 0.35;
                    if (hasRoomHere) _arcHadRoom = true;

                    float baseRate = Mode == DumpMode.Schwenkbetrieb ? SlewRateRadPerSec : SlewRateRadPerSec * 0.65f;
                    float rate = hasRoomHere ? baseRate : baseRate * 2.2f;
                    BoomSlew += SlewDirection * rate * (float)simDt;
                    if (BoomSlew >= SlewHalfArcRad || BoomSlew <= -SlewHalfArcRad) {
                        BoomSlew = BoomSlew > 0 ? SlewHalfArcRad : -SlewHalfArcRad;
                        SlewDirection = BoomSlew > 0 ? -1 : 1;
                        if (AdvanceOnlyWhenArcFull && _arcHadRoom) { StandsKept++; DiagKept++; }   // R4: the block around this stand still has room: slew back over it
                        else { ScheduleSmoothAdvance(dumpBench, AdvanceStepM); DiagAdvances++; }
                        _arcHadRoom = false;
                    }
                }
            }

            double minBatch = flushAll ? 1.0 : 25.0;
            if (_failedCooldownS > 0 && !flushAll) {
                // the last dump found no room here: do not try again until the discharge point has moved (or a few minutes passed)
                if (Vector2.DistanceSquared(DischargeTip, _lastFailedTip) > 4f) _failedCooldownS = 0;
                else { if (hasWork) { StalledSeconds += simDt; NoRoomStreakSeconds += simDt; } return; }
            }
            _dumpBudgetM3 = Math.Min(_dumpBudgetM3 + CapacityBankM3PerHour * Math.Max(0.0, simDt) / 3600.0, 4.0 * minBatch);
            if (PendingBankM3 >= minBatch && (flushAll || _dumpBudgetM3 >= minBatch)) {
                double dumpBank = flushAll ? PendingBankM3 : Math.Min(PendingBankM3, _dumpBudgetM3);
                PendingBankM3 -= dumpBank;
                _dumpBudgetM3 = Math.Max(0.0, _dumpBudgetM3 - dumpBank);
                double looseVol = dumpBank * SwellFactor;

                Vector2 tip = DischargeTip;
                double tipX = Math.Clamp(tip.X, 10.0, store.WidthMetres - 10.0);
                double tipY = Math.Clamp(tip.Y, 10.0, store.HeightMetres - 10.0);

                LastDumpFaceHeightM = DumpFaceHeightM(store, tipX, tipY, targetZ);
                double reposeDeg = ReposeAngleForClass(LastMaterialClass);
                if (LimitToStableDumpFace) {
                    double limited = LimitReposeToStableFace(reposeDeg, LastDumpFaceHeightM);
                    if (limited < reposeDeg) { reposeDeg = limited; DumpFaceLimitedSteps++; }
                }
                LastDumpFaceDeg = reposeDeg;
                double tanRepose = Math.Tan(reposeDeg * Math.PI / 180.0);
                touchedTiles = store.DumpTerrace(tipX, tipY, targetZ, looseVol, tanRepose, out double placedLoose);
                // Causality: spoil the terrain did not take stays in the spreader's buffer (no "deviation" that silently vanishes). It is dumped again
                // once the discharge point has moved; while the buffer is full the belts in front hold and the excavators stop.
                double returnedLoose = Math.Max(0.0, looseVol - placedLoose);
                double returnedBank = returnedLoose / SwellFactor;
                if (returnedLoose > 1e-9) store.RetractSpoilRequest(returnedLoose);
                PendingBankM3 += returnedBank;
                _dumpBudgetM3 += returnedBank;
                ReturnedLooseM3 += returnedLoose;
                PlacedLooseM3 += placedLoose;
                DumpedBankM3 += dumpBank - returnedBank;
                DumpedLooseM3 += looseVol - returnedLoose;
                _passDumpedBankM3 += dumpBank - returnedBank;
                DiagDumps++;
                if (placedLoose < 0.5 * looseVol) { DiagRefused++; if (store.SampleHeight(tipX, tipY) < targetZ - 0.35) DiagRefusedTipLow++; }
                if (!flushAll && placedLoose < 0.5 * looseVol) {
                    _lastFailedTip = tip;
                    _failedCooldownS = 600.0;
                    ++_failedAttemptsHere;
                } else if (placedLoose > 1.0) {
                    NoRoomStreakSeconds = 0.0;
                    _failedAttemptsHere = 0;
                    _endReversalsWithoutDump = 0;
                }
            }
        }

        /// <summary>
        /// True when the spreader has run to the end of its belt twice with material waiting and nothing placed since: the bench is full along its
        /// whole length, so the track must be shifted to a new strip (otherwise the whole mine would stop on a bench that cannot take more).
        /// </summary>
        bool StalledPassComplete()
        {
            if (PendingBankM3 < 25.0 || _failedAttemptsHere == 0) return false;
            if (++_endReversalsWithoutDump < 2) return false;
            _endReversalsWithoutDump = 0;
            return true;
        }

        void ScheduleSmoothAdvance(ConveyorSegment dumpBench, double stepM)
        {
            if (dumpBench == null || dumpBench.LengthM <= 40.0) return;
            double margin = Math.Min(20.0, dumpBench.LengthM * 0.1);
            double minD = margin;
            double maxD = Math.Max(minD, dumpBench.LengthM - margin);
            double nextD = BswDistanceM + TravelDirection * stepM;

            if (nextD >= maxD) {
                _targetBswDistM = maxD;
                TravelDirection = -1;
                if (_passDumpedBankM3 >= 25_000.0 || StalledPassComplete()) {
                    _passWrapped = true;
                    _passDumpedBankM3 = 0.0;
                }
            } else if (nextD <= minD) {
                _targetBswDistM = minD;
                TravelDirection = 1;
                if (_passDumpedBankM3 >= 25_000.0 || StalledPassComplete()) {
                    _passWrapped = true;
                    _passDumpedBankM3 = 0.0;
                }
            } else {
                _targetBswDistM = nextD;
            }
            State = SpreaderState.AdvancingAlongBelt;
        }
    }

    /// <summary>
    /// Closed material balance of the demo, independent of WPF and DirectX. Three quantities are kept apart and never mixed:
    /// bank volume (m3 in the ground), loose volume (m3 after the swell factor) and tonnes (coal only, bunker books).
    /// Every line is either a measured quantity or a residual. A residual is not hidden: it is the deviation the UI and the tests show.
    /// <list type="bullet">
    /// <item>Mined = enqueued on the belts + removed without belt (manual carves, slope design cuts) + unbooked (class split rounding; a deviation).</item>
    /// <item>Enqueued = coal delivered + overburden delivered + on belts / in belt queues + dropped at topology rebuild + belt residual (should be 0).</item>
    /// <item>Overburden delivered = received by spreaders + routing loss (a packet whose spreader does not exist; should be 0).</item>
    /// <item>Received by spreaders = dumped + pending (still open buffer); dumped loose = placed in the terrain + deviation.</item>
    /// <item>Coal delivered (tonnes) = bunker stock + drawn by the plant + rejected by the full bunker.</item>
    /// </list>
    /// </summary>
    public sealed class MassBalanceBaseline
    {
        public double MinedBankM3 { get; private set; }
        public double RemovedWithoutBeltBankM3 { get; private set; }
        public double SpoilLooseM3 { get; private set; }
        public double SpoilRequestedLooseM3 { get; private set; }
        public static MassBalanceBaseline Capture(DgmTileStore s) => s == null ? new MassBalanceBaseline() : new MassBalanceBaseline {
            MinedBankM3 = s.ExcavatedM3, RemovedWithoutBeltBankM3 = s.RemovedWithoutBeltM3, SpoilLooseM3 = s.SpoilLooseM3, SpoilRequestedLooseM3 = s.SpoilRequestedLooseM3 };
    }

    public sealed class MassBalanceReport
    {
        // bank m3
        public double MinedBankM3 { get; set; }
        public double EnqueuedBankM3 { get; set; }
        /// <summary> removed by manual carves without the conveyor and by slope-design cuts: booked, not a deviation </summary>
        public double RemovedWithoutBeltBankM3 { get; set; }
        /// <summary> mined - enqueued - removed without belt: class-split rounding and anything unbooked; 0 when the books close </summary>
        public double MinedUnbookedBankM3 { get; set; }
        public double CoalDeliveredBankM3 { get; set; }
        public double OverburdenDeliveredBankM3 { get; set; }
        public double OnBeltsBankM3 { get; set; }
        public double DiscardedOnRebuildBankM3 { get; set; }
        public double BeltResidualBankM3 { get; set; }
        /// <summary> part of <see cref="OnBeltsBankM3"/> that waits in belt queues (hoppers, transfer buffers); bounded by the interlock </summary>
        public double QueuedBankM3 { get; set; }
        /// <summary> sum of the belt buffer sizes (bank m3), the bound the queues stay near </summary>
        public double BufferCapacityBankM3 { get; set; }
        /// <summary> largest amount by which one belt queue exceeds its buffer (bank m3); at most one cut of the feeding machine while the interlock works </summary>
        public double MaxQueueOverBufferBankM3 { get; set; }
        /// <summary> everything mined that is held in a bounded buffer now: queues, belts, spreader buffers </summary>
        public double BufferedBankM3 => OnBeltsBankM3 + SpreaderPendingBankM3;
        public double SpreaderReceivedBankM3 { get; set; }
        public double SpreaderRoutingLossBankM3 { get; set; }
        public double SpreaderPendingBankM3 { get; set; }
        public double SpreaderDumpedBankM3 { get; set; }
        public double SpreaderResidualBankM3 { get; set; }

        // loose m3
        public double SwellFactor { get; set; } = SpreaderAgent.SwellFactor;
        public double DumpRequestedLooseM3 { get; set; }
        public double DumpPlacedLooseM3 { get; set; }
        public double DumpDeviationLooseM3 { get; set; }
        public double DumpPendingLooseM3 { get; set; }
        /// <summary> received (bank) * swell - placed - pending - deviation; 0 when the books close </summary>
        public double DumpResidualLooseM3 { get; set; }
        /// <summary> loose volume the whole terrain received, from any source (spreaders, heaps, slope fills) </summary>
        public double TerrainSpoilLooseM3 { get; set; }
        /// <summary> loose volume that dump calls requested on the terrain, from any source </summary>
        public double TerrainSpoilRequestedLooseM3 { get; set; }

        // tonnes (coal)
        public double CoalDeliveredTonnes { get; set; }
        public double BunkerStoredTonnes { get; set; }
        public double PlantDrawnTonnes { get; set; }
        public double BunkerRejectedTonnes { get; set; }
        public double CoalResidualTonnes { get; set; }

        public static MassBalanceReport Build(DgmTileStore store, ConveyorNetwork net, IEnumerable<SpreaderAgent> spreaders, MassBalanceBaseline since = null)
        {
            since ??= new MassBalanceBaseline();
            var r = new MassBalanceReport();
            var sp = spreaders?.Where(s => s != null).ToList() ?? new List<SpreaderAgent>();
            if (store != null) {
                r.MinedBankM3 = store.ExcavatedM3 - since.MinedBankM3;
                r.TerrainSpoilLooseM3 = store.SpoilLooseM3 - since.SpoilLooseM3;
                r.TerrainSpoilRequestedLooseM3 = store.SpoilRequestedLooseM3 - since.SpoilRequestedLooseM3;
            }
            if (net != null) {
                r.EnqueuedBankM3 = net.TotalEnqueuedBankM3;
                r.CoalDeliveredBankM3 = net.CoalDeliveredBankM3;
                r.OverburdenDeliveredBankM3 = net.OverburdenDeliveredBankM3;
                r.OnBeltsBankM3 = net.OverburdenInTransitBankM3 + net.CoalInTransitBankM3;
                r.DiscardedOnRebuildBankM3 = net.DiscardedOnRebuildBankM3;
                r.QueuedBankM3 = net.QueuedBankM3;
                r.BufferCapacityBankM3 = net.BufferCapacityBankM3;
                r.MaxQueueOverBufferBankM3 = net.Segments.Count == 0 ? 0.0 : Math.Max(0.0, net.Segments.Max(sg => sg.QueueBankM3 - sg.BufferBankM3));
                r.BeltResidualBankM3 = r.EnqueuedBankM3 - r.CoalDeliveredBankM3 - r.OverburdenDeliveredBankM3 - r.OnBeltsBankM3 - r.DiscardedOnRebuildBankM3;
                r.CoalDeliveredTonnes = net.Bunker.TotalDeliveredTonnes;
                r.BunkerStoredTonnes = net.Bunker.StoredTonnes;
                r.PlantDrawnTonnes = net.Bunker.TotalPowerPlantDrawTonnes;
                r.BunkerRejectedTonnes = net.Bunker.RejectedTonnes;
                r.CoalResidualTonnes = r.CoalDeliveredTonnes - r.BunkerStoredTonnes - r.PlantDrawnTonnes - r.BunkerRejectedTonnes;
            }
            r.RemovedWithoutBeltBankM3 = (store?.RemovedWithoutBeltM3 ?? 0.0) - since.RemovedWithoutBeltBankM3;
            r.MinedUnbookedBankM3 = r.MinedBankM3 - r.EnqueuedBankM3 - r.RemovedWithoutBeltBankM3;

            foreach (var s in sp) {
                r.SpreaderReceivedBankM3 += s.ReceivedBankM3;
                r.SpreaderPendingBankM3 += s.PendingBankM3;
                r.SpreaderDumpedBankM3 += s.DumpedBankM3;
                r.DumpRequestedLooseM3 += s.DumpedLooseM3;
                r.DumpPlacedLooseM3 += s.PlacedLooseM3;
            }
            r.SpreaderRoutingLossBankM3 = r.OverburdenDeliveredBankM3 - r.SpreaderReceivedBankM3;
            r.SpreaderResidualBankM3 = r.SpreaderReceivedBankM3 - r.SpreaderPendingBankM3 - r.SpreaderDumpedBankM3;
            r.DumpDeviationLooseM3 = r.DumpRequestedLooseM3 - r.DumpPlacedLooseM3;
            r.DumpPendingLooseM3 = r.SpreaderPendingBankM3 * r.SwellFactor;
            r.DumpResidualLooseM3 = r.SpreaderReceivedBankM3 * r.SwellFactor - r.DumpPlacedLooseM3 - r.DumpPendingLooseM3 - r.DumpDeviationLooseM3;
            return r;
        }

        /// <summary> The identities that must hold exactly (up to rounding): belt, spreader and bunker books. Deviations (no belt, dump placement) are not residuals. </summary>
        public bool Closes(double tolerance = 1e-6)
            => Math.Abs(BeltResidualBankM3) <= tolerance * Math.Max(1.0, EnqueuedBankM3)
            && Math.Abs(SpreaderResidualBankM3) <= tolerance * Math.Max(1.0, SpreaderReceivedBankM3)
            && Math.Abs(DumpResidualLooseM3) <= tolerance * Math.Max(1.0, SpreaderReceivedBankM3 * SwellFactor)
            && Math.Abs(CoalResidualTonnes) <= tolerance * Math.Max(1.0, CoalDeliveredTonnes);

        /// <summary> Fixed-width lines for the material panel: measured parts first, then every deviation with its sign. </summary>
        public IReadOnlyList<string> Lines(bool de)
        {
            string m3 = "m³";
            var l = new List<string> {
                de ? "Massenbilanz (Bank-m³ · lose m³ · t getrennt)" : "Mass balance (bank m³ · loose m³ · t kept apart)",
                de ? $"Abgebaut {MinedBankM3:N0} = Band {EnqueuedBankM3:N0} + ohne Band {RemovedWithoutBeltBankM3:N0} + ungebucht {MinedUnbookedBankM3:+#,0;-#,0;0} {m3} (Bank)"
                   : $"Mined {MinedBankM3:N0} = belts {EnqueuedBankM3:N0} + removed without belt {RemovedWithoutBeltBankM3:N0} + unbooked {MinedUnbookedBankM3:+#,0;-#,0;0} {m3} (bank)",
                de ? $"Band {EnqueuedBankM3:N0} = Kohle {CoalDeliveredBankM3:N0} + Abraum {OverburdenDeliveredBankM3:N0} + unterwegs {OnBeltsBankM3:N0} + beim Umbau verworfen {DiscardedOnRebuildBankM3:N0} + Rest {BeltResidualBankM3:N0} {m3}"
                   : $"Belts {EnqueuedBankM3:N0} = coal {CoalDeliveredBankM3:N0} + OB {OverburdenDeliveredBankM3:N0} + on belts {OnBeltsBankM3:N0} + dropped at rebuild {DiscardedOnRebuildBankM3:N0} + residual {BeltResidualBankM3:N0} {m3}",
                de ? $"Puffer: Warteschlangen {QueuedBankM3:N0} von {BufferCapacityBankM3:N0} {m3} · auf Bändern {OnBeltsBankM3 - QueuedBankM3:N0}"
                   : $"Buffers: queues {QueuedBankM3:N0} of {BufferCapacityBankM3:N0} {m3} · on belts {OnBeltsBankM3 - QueuedBankM3:N0}",
                de ? $"Kippe: empfangen {SpreaderReceivedBankM3:N0} {m3} (Bank) · offen {SpreaderPendingBankM3:N0} · Fehlleitung {SpreaderRoutingLossBankM3:N0}"
                   : $"Dump: received {SpreaderReceivedBankM3:N0} {m3} (bank) · open {SpreaderPendingBankM3:N0} · misrouted {SpreaderRoutingLossBankM3:N0}",
                de ? $"Kippe lose: angefordert {DumpRequestedLooseM3:N0} · im Gelände {DumpPlacedLooseM3:N0} · Abweichung {DumpDeviationLooseM3:+#,0;-#,0;0} {m3}"
                   : $"Dump loose: requested {DumpRequestedLooseM3:N0} · placed in terrain {DumpPlacedLooseM3:N0} · deviation {DumpDeviationLooseM3:+#,0;-#,0;0} {m3}",
                de ? $"Kohle t: geliefert {CoalDeliveredTonnes:N0} = Bunker {BunkerStoredTonnes:N0} + Kraftwerk {PlantDrawnTonnes:N0} + abgewiesen {BunkerRejectedTonnes:N0}"
                   : $"Coal t: delivered {CoalDeliveredTonnes:N0} = bunker {BunkerStoredTonnes:N0} + plant {PlantDrawnTonnes:N0} + rejected {BunkerRejectedTonnes:N0}",
            };
            return l;
        }

        /// <summary> Anonymous object for the MCP telemetry. </summary>
        public object ToTelemetry() => new {
            bankM3 = new { mined = MinedBankM3, enqueued = EnqueuedBankM3, removedWithoutBelt = RemovedWithoutBeltBankM3, minedUnbooked = MinedUnbookedBankM3, coalDelivered = CoalDeliveredBankM3,
                overburdenDelivered = OverburdenDeliveredBankM3, onBelts = OnBeltsBankM3, queued = QueuedBankM3, bufferCapacity = BufferCapacityBankM3, maxQueueOverBuffer = MaxQueueOverBufferBankM3, discardedOnRebuild = DiscardedOnRebuildBankM3, beltResidual = BeltResidualBankM3, spreaderReceived = SpreaderReceivedBankM3,
                spreaderPending = SpreaderPendingBankM3, spreaderDumped = SpreaderDumpedBankM3, routingLoss = SpreaderRoutingLossBankM3, spreaderResidual = SpreaderResidualBankM3 },
            looseM3 = new { swellFactor = SwellFactor, requested = DumpRequestedLooseM3, placed = DumpPlacedLooseM3, deviation = DumpDeviationLooseM3,
                pending = DumpPendingLooseM3, residual = DumpResidualLooseM3, terrainReceived = TerrainSpoilLooseM3, terrainRequested = TerrainSpoilRequestedLooseM3 },
            tonnesCoal = new { delivered = CoalDeliveredTonnes, bunkerStored = BunkerStoredTonnes, plantDrawn = PlantDrawnTonnes, bunkerRejected = BunkerRejectedTonnes, residual = CoalResidualTonnes },
            closes = Closes()
        };
    }
}
