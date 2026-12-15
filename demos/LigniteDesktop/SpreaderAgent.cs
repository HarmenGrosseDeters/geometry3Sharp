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
        public const double BridgeLengthM = 45.0;
        public const double CrestSetbackM = 28.0;
        /// <summary> Maximum traversable terrain slope for a 5,000 t crawler-mounted spreader (degrees). </summary>
        public const double MaxCrawlerSlopeDeg = 7.0;
        /// <summary> Dump capacity in bank m3 per hour: assumed equal to the 10,000 loose m3/h of the excavator class it is paired with (240,000 m3/day, en.wikipedia.org/wiki/Bagger_288); no published spreader figure was found </summary>
        public double CapacityBankM3PerHour { get; set; } = 10000.0 / SwellFactor;
        double _dumpBudgetM3;
        public const double ReposeAngleDeg = 24.0;   // geotechnical Kippe slope (18-28 deg, shallower than natural cut faces)
        public int LastMaterialClass { get; private set; } = 1;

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
        double _passMinDistM = double.MaxValue;
        double _passMaxDistM = double.MinValue;
        /// <summary> Fraction [0, 1] of the dump bench's usable length covered during the last completed pass. </summary>
        public double LastPassCoverageFraction { get; private set; }
        /// <summary> True when the last pass wrapped because the bench had no remaining room (stalled end reversals). </summary>
        public bool LastPassStalled { get; private set; }
        /// <summary> Cumulative min/max BSW distance (m) reached along the current dump bench since reset. </summary>
        public double MinObservedBswDistM { get; private set; } = double.MaxValue;
        public double MaxObservedBswDistM { get; private set; } = double.MinValue;
        /// <summary> Planned target dump height (m) locked when the spreader was initialised on its bench. </summary>
        public double PlannedTargetZ { get; private set; }
        bool _hasPlannedTargetZ;

        /// <summary>
        /// Lateral Bandruecken shift distance (m) derived from the repose-slope overlap of adjacent dump passes:
        /// two cones of lift <paramref name="liftM"/> and slope tan(repose) spaced by delta intersect at height
        /// <c>h - 0.5 * delta * tan(repose)</c>. Using <c>0.60 * h / tan(repose)</c> keeps the overlap saddle at
        /// >= 70% of lift height (before flat-top rounding), merging consecutive passes into a continuous terrace
        /// without parallel stripes.
        /// </summary>
        public static double ComputeRetreatShiftM(double liftM, int materialClass)
        {
            double h = Math.Clamp(Math.Abs(liftM), 3.0, 22.0);
            double tanR = Math.Tan(ReposeAngleForClass(materialClass) * Math.PI / 180.0);
            double skirtM = h / Math.Max(0.15, tanR);
            return Math.Clamp(0.60 * skirtM, 6.0, 20.0);
        }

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
            _passMinDistM = double.MaxValue;
            _passMaxDistM = double.MinValue;
            LastPassCoverageFraction = 0.0;
            LastPassStalled = false;
            ReturnedLooseM3 = 0; StalledSeconds = 0; _failedCooldownS = 0; _endReversalsWithoutDump = 0; _failedAttemptsHere = 0;
            double minD = dumpBench != null ? Math.Min(40.0, dumpBench.LengthM * 0.2) : 40.0;
            BswDistanceM = minD;
            _targetBswDistM = minD;
            _passMinDistM = minD;
            _passMaxDistM = minD;
            MinObservedBswDistM = minD;
            MaxObservedBswDistM = minD;
            TravelDirection = 1;
            State = SpreaderState.Idle;
            BoomSlew = 0f;
            SlewDirection = 1;
            _hasPlannedTargetZ = false;
            RefreshBenchPlanum(store, dumpBench);
            PlannedTargetZ = EffectiveTargetZ();
            _hasPlannedTargetZ = true;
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

        public double EffectiveTargetZ()
        {
            double z = Mode == DumpMode.Hochschuettung
                ? BenchPlanumZ + Math.Clamp(Math.Abs(TargetLiftM), 3.0, 22.0)
                : BenchPlanumZ + Math.Clamp(TargetLiftM, -18.0, 0.0);
            // Keep dumped mounds at or below the initial planned dump height even after lateral bench shifts.
            return _hasPlannedTargetZ ? Math.Min(z, PlannedTargetZ) : z;
        }

        /// <summary>
        /// Checks whether the newly filled terrace strip ahead of <paramref name="dumpBench"/> has risen close enough
        /// to <see cref="BenchPlanumZ"/> to safely advance the Kippstrossenband onto it (Tiefschuettung Bandruecken).
        /// </summary>
        public bool IsForwardStripReadyForShift(DgmTileStore store, ConveyorSegment dumpBench, float lateralShiftM)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return false;
            if (!_hasBenchPlanum) RefreshBenchPlanum(store, dumpBench);
            Vector2 dir = dumpBench.Points[dumpBench.Points.Count - 1] - dumpBench.Points[0];
            if (dir.LengthSquared() < 1f) return false;
            dir = Vector2.Normalize(dir);
            Vector2 leftNormal = new Vector2(-dir.Y, dir.X);
            Vector2 normal = leftNormal * lateralShiftM;
            float sideSign = DumpToRight ? -1f : 1f;
            Vector2 crawlerOffset = leftNormal * (sideSign * (float)BridgeLengthM);
            double reqBeltZ = EffectiveTargetZ() - 4.0;
            double reqSpZ = EffectiveTargetZ() - 8.0;
            int ready = 0;
            const int probes = 7;
            for (int i = 0; i < probes; ++i) {
                Vector2 p = dumpBench.SamplePointAt(dumpBench.LengthM * (0.12 + 0.76 * i / (probes - 1))) + normal;
                double z = store.SampleHeight(
                    Math.Clamp(p.X, 10.0, store.WidthMetres - 10.0),
                    Math.Clamp(p.Y, 10.0, store.HeightMetres - 10.0));
                Vector2 pSp = p + crawlerOffset;
                double zSp = store.SampleHeight(
                    Math.Clamp(pSp.X, 10.0, store.WidthMetres - 10.0),
                    Math.Clamp(pSp.Y, 10.0, store.HeightMetres - 10.0));
                if (z >= reqBeltZ && zSp >= reqSpZ) ready++;
            }
            return ready >= 5;
        }

        /// <summary>
        /// Checks whether shifting <paramref name="dumpBench"/> laterally by <paramref name="lateralShiftM"/> keeps both
        /// the Kippstrossenband and the spreader crawler track on level traversable ground (no climbing/descending bench slopes).
        /// Tolerates up to 2 local 1 m DGM ditch/berm probes out of 9 while strictly rejecting bench walls.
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
            Vector2 crawlerOffset = leftNormal * (sideSign * (float)BridgeLengthM);
            double maxTan = Math.Tan((MaxCrawlerSlopeDeg + 0.5) * Math.PI / 180.0);
            const int probes = 9;
            int softViolations = 0;
            for (int i = 0; i < probes; ++i) {
                Vector2 pBelt = dumpBench.SamplePointAt(dumpBench.LengthM * i / (probes - 1)) + shift;
                if (pBelt.X < 60f || pBelt.Y < 60f || pBelt.X > store.WidthMetres - 60.0 || pBelt.Y > store.HeightMetres - 60.0)
                    return false;
                double zBelt = store.SampleHeight(pBelt.X, pBelt.Y);
                double beltDz = Math.Abs(zBelt - BenchPlanumZ);
                if (beltDz > 9.0) return false; // hard wall / cliff rejection
                bool beltSoftBad = beltDz > 4.5 || store.Gradient(pBelt.X, pBelt.Y, 10.0) > maxTan;

                bool spSoftBad = false;
                Vector2 pSp = pBelt + crawlerOffset;
                if (pSp.X >= 30f && pSp.Y >= 30f && pSp.X <= store.WidthMetres - 30.0 && pSp.Y <= store.HeightMetres - 30.0) {
                    double zSp = store.SampleHeight(pSp.X, pSp.Y);
                    double spDz = Math.Abs(zSp - BenchPlanumZ);
                    if (spDz > 11.0) return false; // hard wall / drop-off rejection
                    spSoftBad = spDz > 6.5 || store.Gradient(pSp.X, pSp.Y, 10.0) > maxTan * 1.35;
                }
                if (beltSoftBad || spSoftBad) {
                    if (++softViolations > 2) return false;
                }
            }
            return true;
        }

        /// <summary>
        /// Verifies that the BSW rail and spreader crawler corridor are traversable along the full usable span
        /// of <paramref name="dumpBench"/> without hitting an impassable mid-bench wall or drop-off.
        /// </summary>
        public bool IsBenchTraversable(DgmTileStore store, ConveyorSegment dumpBench)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2 || dumpBench.LengthM < 60.0) return false;
            RefreshBenchPlanum(store, dumpBench);
            double margin = Math.Min(20.0, dumpBench.LengthM * 0.1);
            double minD = margin;
            double maxD = Math.Max(minD + 20.0, dumpBench.LengthM - margin);
            double savedDist = BswDistanceM;
            try {
                for (double d = minD; d < maxD; d += 15.0) {
                    BswDistanceM = d;
                    SyncPoseFromBsw(store, dumpBench);
                    double nextD = Math.Min(maxD, d + 15.0);
                    if (!IsBeltPointTraversable(store, dumpBench, nextD))
                        return false;
                }
                return true;
            } finally {
                BswDistanceM = savedDist;
                SyncPoseFromBsw(store, dumpBench);
            }
        }

        bool IsBeltPointTraversable(DgmTileStore store, ConveyorSegment dumpBench, double candidateDistM)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return true;
            double delta = candidateDistM - BswDistanceM;
            if (Math.Abs(delta) < 1e-4) return true;
            // Probe over an undercarriage-scale 20 m span (matching the BSW / spreader crawler bridge footprint)
            // so 1 m drainage ditches, cable ramps, or local spoil-skirt toes on real NRW DGM1 benches do not
            // trap the spreader mid-bench, while genuine bench walls and cliffs (> 7.5 m / 10 deg on BSW rail,
            // or > 11 m / 22 deg on crawler track) strictly stop and reverse travel.
            double lookSign = Math.Sign(delta);
            double lookD = Math.Clamp(BswDistanceM + lookSign * Math.Max(20.0, Math.Abs(delta)), 0.0, dumpBench.LengthM);
            double lookDist = Math.Max(1.0, Math.Abs(lookD - BswDistanceM));

            Vector2 candBsw = dumpBench.SamplePointAt(lookD);
            double bx = Math.Clamp(candBsw.X, 20.0, store.WidthMetres - 20.0);
            double by = Math.Clamp(candBsw.Y, 20.0, store.HeightMetres - 20.0);
            double candBswZ = store.SampleHeight(bx, by);
            double maxBswTan = Math.Tan(10.0 * Math.PI / 180.0);

            bool movingAwayFromPlanum = Math.Abs(candBswZ - BenchPlanumZ) > Math.Abs(BswZ - BenchPlanumZ) + 0.25;
            if (Math.Abs(candBswZ - BswZ) / lookDist > maxBswTan && Math.Abs(candBswZ - BenchPlanumZ) > Math.Max(Math.Abs(BswZ - BenchPlanumZ) + 0.5, 4.5))
                return false;
            if (Math.Abs(candBswZ - BenchPlanumZ) > 7.5 && movingAwayFromPlanum)
                return false;

            // Spreader crawlers sit BridgeLengthM (45 m) on the dump side near the crest or dump skirt:
            // reject genuine steep bench walls / cliffs without halting on the spreader's own repose skirt.
            float sideSign = DumpToRight ? -1f : 1f;
            float dumpNormal = BswHeading + sideSign * MathF.PI * 0.5f;
            Vector2 candSp = candBsw + new Vector2(MathF.Cos(dumpNormal), MathF.Sin(dumpNormal)) * (float)BridgeLengthM;
            double sx = Math.Clamp(candSp.X, 20.0, store.WidthMetres - 20.0);
            double sy = Math.Clamp(candSp.Y, 20.0, store.HeightMetres - 20.0);
            double candSpZ = store.SampleHeight(sx, sy);
            double maxSpTan = Math.Tan(22.0 * Math.PI / 180.0);
            if (Math.Abs(candSpZ - Z) / lookDist > maxSpTan && Math.Abs(candSpZ - BenchPlanumZ) > Math.Max(Math.Abs(Z - BenchPlanumZ) + 1.5, 11.0))
                return false;
            return true;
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

            // Spreader stands offset from the BSW rail by BridgeLengthM on the dump side
            float sideSign = DumpToRight ? -1f : 1f;
            float dumpNormal = BswHeading + sideSign * MathF.PI * 0.5f;
            Pos = BswPos + new Vector2(MathF.Cos(dumpNormal), MathF.Sin(dumpNormal)) * (float)BridgeLengthM;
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
                        // Safe stop before steep bench slope -> reverse cleanly along the level bench
                        TravelDirection = -TravelDirection;
                        _targetBswDistM = BswDistanceM;
                        State = SpreaderState.DumpingSlew;
                        if (StalledPassComplete()) {
                            RecordPassWrap(dumpBench, stalled: true);
                        }
                    } else if (Math.Abs(rem) <= maxStep) {
                        BswDistanceM = _targetBswDistM;
                        State = SpreaderState.DumpingSlew;
                    } else {
                        BswDistanceM = candDist;
                    }
                    if (BswDistanceM < _passMinDistM) _passMinDistM = BswDistanceM;
                    if (BswDistanceM > _passMaxDistM) _passMaxDistM = BswDistanceM;
                    if (BswDistanceM < MinObservedBswDistM) MinObservedBswDistM = BswDistanceM;
                    if (BswDistanceM > MaxObservedBswDistM) MaxObservedBswDistM = BswDistanceM;
                    SyncPoseFromBsw(store, dumpBench);
                } else {
                    Vector2 curTip = DischargeTip;
                    double curTipZ = store.SampleHeight(
                        Math.Clamp(curTip.X, 10.0, store.WidthMetres - 10.0),
                        Math.Clamp(curTip.Y, 10.0, store.HeightMetres - 10.0));
                    bool hasRoomHere = curTipZ < targetZ - 0.35;

                    float baseRate = Mode == DumpMode.Schwenkbetrieb ? SlewRateRadPerSec : SlewRateRadPerSec * 0.65f;
                    float rate = hasRoomHere ? baseRate : baseRate * 2.2f;
                    BoomSlew += SlewDirection * rate * (float)simDt;
                    if (BoomSlew >= SlewHalfArcRad) {
                        BoomSlew = SlewHalfArcRad;
                        SlewDirection = -1;
                        ScheduleSmoothAdvance(dumpBench, AdvanceStepM);
                    } else if (BoomSlew <= -SlewHalfArcRad) {
                        BoomSlew = -SlewHalfArcRad;
                        SlewDirection = 1;
                        ScheduleSmoothAdvance(dumpBench, AdvanceStepM);
                    }
                }
            }

            double minBatch = flushAll ? 1.0 : 25.0;
            if (_failedCooldownS > 0 && !flushAll) {
                // the last dump found no room here: do not try again until the discharge point has moved (or a few minutes passed)
                if (Vector2.DistanceSquared(DischargeTip, _lastFailedTip) > 4f) _failedCooldownS = 0;
                else { if (hasWork) StalledSeconds += simDt; return; }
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

                double tanRepose = Math.Tan(ReposeAngleForClass(LastMaterialClass) * Math.PI / 180.0);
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
                if (!flushAll && placedLoose < 0.5 * looseVol) {
                    _lastFailedTip = tip;
                    _failedCooldownS = 180.0;
                    ++_failedAttemptsHere;
                    // If this spot has no remaining fill room, immediately advance along the Kippstrosse to open void
                    // instead of burning hours stalled over an already-full terrace.
                    if (_failedAttemptsHere >= 2 && State != SpreaderState.AdvancingAlongBelt)
                        ScheduleSmoothAdvance(dumpBench, AdvanceStepM * 1.5);
                } else if (placedLoose > 1.0) {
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

        void RecordPassWrap(ConveyorSegment dumpBench, bool stalled)
        {
            double margin = dumpBench != null ? Math.Min(20.0, dumpBench.LengthM * 0.1) : 0.0;
            double usable = dumpBench != null ? Math.Max(1.0, dumpBench.LengthM - 2.0 * margin) : 1.0;
            double covered = _passMaxDistM >= _passMinDistM ? (_passMaxDistM - _passMinDistM) : 0.0;
            LastPassCoverageFraction = Math.Clamp(covered / usable, 0.0, 1.0);
            LastPassStalled = stalled;
            _passWrapped = true;
            _passDumpedBankM3 = 0.0;
            _passMinDistM = BswDistanceM;
            _passMaxDistM = BswDistanceM;
        }

        void ScheduleSmoothAdvance(ConveyorSegment dumpBench, double stepM)
        {
            if (dumpBench == null || dumpBench.LengthM <= 40.0) return;
            double margin = Math.Min(20.0, dumpBench.LengthM * 0.1);
            double minD = margin;
            double maxD = Math.Max(minD, dumpBench.LengthM - margin);
            double usable = Math.Max(1.0, maxD - minD);
            double nextD = BswDistanceM + TravelDirection * stepM;
            double coveredFrac = _passMaxDistM >= _passMinDistM ? Math.Clamp((_passMaxDistM - _passMinDistM) / usable, 0.0, 1.0) : 0.0;
            double passThresholdBank = Mode == DumpMode.Hochschuettung ? 14_000.0 : 25_000.0;

            if (nextD >= maxD) {
                _targetBswDistM = maxD;
                TravelDirection = -1;
                if ((_passDumpedBankM3 >= passThresholdBank && coveredFrac >= 0.70) || StalledPassComplete()) {
                    RecordPassWrap(dumpBench, stalled: _passDumpedBankM3 < passThresholdBank);
                }
            } else if (nextD <= minD) {
                _targetBswDistM = minD;
                TravelDirection = 1;
                if ((_passDumpedBankM3 >= passThresholdBank && coveredFrac >= 0.70) || StalledPassComplete()) {
                    RecordPassWrap(dumpBench, stalled: _passDumpedBankM3 < passThresholdBank);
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
