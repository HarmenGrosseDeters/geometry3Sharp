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

        /// <summary>
        /// Dump plan (docs/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md section 9): spoil is never placed on the belt side or on the spreader's own crawler track.
        /// Off: the old behaviour, in which a skirt can reach the track and the spreader reverses at its own spoil (section 9.1).
        /// </summary>
        public bool KeepClear { get; set; } = true;
        /// <summary> half width of the crawler keep-clear band around the spreader's stand line: half the crawler footprint (assumed 15 m) plus a 5 m margin </summary>
        public const double TrackHalfWidthM = 20.0;

        /// <summary>
        /// Signed distance (m) of (x, y) from the belt polyline: positive on the dump side, negative behind the belt. The spreader's stand line is at
        /// <see cref="BridgeLengthM"/>.
        /// </summary>
        public double DumpSideOffset(ConveyorSegment dumpBench, double x, double y)
        {
            var pts = dumpBench.Points;
            double best = double.PositiveInfinity, sign = 1.0;
            for (int i = 0; i + 1 < pts.Count; ++i) {
                double ax = pts[i].X, ay = pts[i].Y, dx = pts[i + 1].X - ax, dy = pts[i + 1].Y - ay;
                double ll = dx * dx + dy * dy;
                double t = ll > 1e-12 ? Math.Clamp(((x - ax) * dx + (y - ay) * dy) / ll, 0.0, 1.0) : 0.0;
                double qx = ax + t * dx - x, qy = ay + t * dy - y;
                double dd = qx * qx + qy * qy;
                if (dd < best) { best = dd; sign = dx * (y - ay) - dy * (x - ax) >= 0 ? 1.0 : -1.0; }   // + = left of the belt direction
            }
            double side = DumpToRight ? -1.0 : 1.0;   // the dump side is the left normal times this (SyncPoseFromBsw)
            return Math.Sqrt(best) * sign * side;
        }

        /// <summary>
        /// The ceiling the dump plan puts on each cell: nothing behind the belt; up to the planum on the belt and the crawler band (the track may be levelled,
        /// never raised above its planum); beyond the band the ceiling rises at the repose slope, so no skirt reaches the track.
        /// </summary>
        public Func<double, double, double> TrackCap(ConveyorSegment dumpBench, double tanRepose)
        {
            if (dumpBench == null || dumpBench.Points.Count < 2) return null;
            double planum = BenchPlanumZ, edge = BridgeLengthM + TrackHalfWidthM;
            return (x, y) => {
                double d = DumpSideOffset(dumpBench, x, y);
                if (d < 0.0) return double.NegativeInfinity;
                return planum + Math.Max(0.0, d - edge) * tanRepose;
            };
        }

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
            Vector2 crawlerOffset = leftNormal * (sideSign * (float)BridgeLengthM);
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

        bool IsBeltPointTraversable(DgmTileStore store, ConveyorSegment dumpBench, double candidateDistM)
        {
            if (store == null || dumpBench == null || dumpBench.Points.Count < 2) return true;
            double delta = candidateDistM - BswDistanceM;
            if (Math.Abs(delta) < 1e-4) return true;
            // Probe over a real crawler-track lookahead (8 m) so tiny 1 m DGM bumps never stall the spreader,
            // while true steep walls/drop-offs along the Kippstrossenband are strictly blocked.
            double lookSign = Math.Sign(delta);
            double lookD = Math.Clamp(BswDistanceM + lookSign * Math.Max(8.0, Math.Abs(delta)), 0.0, dumpBench.LengthM);
            double lookDist = Math.Max(1.0, Math.Abs(lookD - BswDistanceM));

            Vector2 candBsw = dumpBench.SamplePointAt(lookD);
            double bx = Math.Clamp(candBsw.X, 20.0, store.WidthMetres - 20.0);
            double by = Math.Clamp(candBsw.Y, 20.0, store.HeightMetres - 20.0);
            double candBswZ = store.SampleHeight(bx, by);
            double maxBswTan = Math.Tan((MaxCrawlerSlopeDeg + 1.5) * Math.PI / 180.0);

            bool movingAwayFromPlanum = Math.Abs(candBswZ - BenchPlanumZ) > Math.Abs(BswZ - BenchPlanumZ) + 0.15;
            if (Math.Abs(candBswZ - BswZ) / lookDist > maxBswTan && movingAwayFromPlanum)
                return false;
            if (Math.Abs(candBswZ - BenchPlanumZ) > 6.0 && movingAwayFromPlanum)
                return false;

            // Check relative grade along the spreader's own crawler path (allows Tiefschuettung edge offset without stalling!)
            float sideSign = DumpToRight ? -1f : 1f;
            float dumpNormal = BswHeading + sideSign * MathF.PI * 0.5f;
            Vector2 candSp = candBsw + new Vector2(MathF.Cos(dumpNormal), MathF.Sin(dumpNormal)) * (float)BridgeLengthM;
            double sx = Math.Clamp(candSp.X, 20.0, store.WidthMetres - 20.0);
            double sy = Math.Clamp(candSp.Y, 20.0, store.HeightMetres - 20.0);
            double candSpZ = store.SampleHeight(sx, sy);
            double maxSpTan = Math.Tan(11.5 * Math.PI / 180.0);
            if (Math.Abs(candSpZ - Z) / lookDist > maxSpTan && Math.Abs(candSpZ - BenchPlanumZ) > Math.Abs(Z - BenchPlanumZ) + 0.5)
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
                    } else if (Math.Abs(rem) <= maxStep) {
                        BswDistanceM = _targetBswDistM;
                        State = SpreaderState.DumpingSlew;
                    } else {
                        BswDistanceM = candDist;
                    }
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
                touchedTiles = store.DumpTerrace(tipX, tipY, targetZ, looseVol, tanRepose, KeepClear ? TrackCap(dumpBench, tanRepose) : null, out double placedLoose);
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
                    _failedCooldownS = 600.0;
                    ++_failedAttemptsHere;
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
