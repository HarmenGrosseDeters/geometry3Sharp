using System;
using System.Collections.Generic;
using System.Numerics;

namespace LigniteDesktop
{
    public enum DumpMode
    {
        Tiefschuettung,  // low dump below track level into the pit floor
        Hochschuettung,  // high dump above track level (recultivation / dams)
        Schwenkbetrieb   // continuous slewing arc block dump along BSW rail
    }

    /// <summary>
    /// Simulates a 240,000 m3/d class 3-belt spreader (Absetzer, e.g. RWE 755/756)
    /// coupled to a 4-crawler belt tripper car (Bandschleifenwagen / BSW) on the dump bench conveyor.
    /// </summary>
    public sealed class SpreaderAgent
    {
        public const double SwellFactor = 1.25;
        public const double BoomLengthM = 100.0;
        public const double BridgeLengthM = 45.0;
        public const double CrestSetbackM = 28.0;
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
        public double TargetLiftM { get; set; } = -12.0;
        public float SlewHalfArcRad { get; set; } = 50f * MathF.PI / 180f;
        public float SlewRateRadPerSec { get; set; } = 0.045f;
        public bool DumpToRight { get; set; } = true;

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
        bool _passWrapped;
        double _passDumpedBankM3;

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
            BswDistanceM = 40.0;
            BoomSlew = 0f;
            SlewDirection = 1;
            SyncPoseFromBsw(store, dumpBench);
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
            }

            BoomPitch = Mode == DumpMode.Hochschuettung ? 0.22f : -0.10f;
        }

        public void ReceiveOverburden(int materialClass, double bankVolumeM3)
        {
            if (materialClass == 3 || bankVolumeM3 <= 0) return;
            LastMaterialClass = materialClass;
            PendingBankM3 += bankVolumeM3;
        }

        public void Step(double simDt, DgmTileStore store, ConveyorSegment dumpBench, out List<int> touchedTiles, bool flushAll = false)
        {
            touchedTiles = new List<int>();
            if (store == null || dumpBench == null) return;
            SyncPoseFromBsw(store, dumpBench);

            bool hasWork = PendingBankM3 > 0.01;
            if (hasWork && simDt > 0) {
                if (Mode == DumpMode.Schwenkbetrieb || Mode == DumpMode.Tiefschuettung || Mode == DumpMode.Hochschuettung) {
                    float rate = Mode == DumpMode.Schwenkbetrieb ? SlewRateRadPerSec : SlewRateRadPerSec * 0.55f;
                    BoomSlew += SlewDirection * rate * (float)simDt;
                    if (BoomSlew >= SlewHalfArcRad) {
                        BoomSlew = SlewHalfArcRad;
                        SlewDirection = -1;
                        AdvanceBsw(dumpBench, 18.0);
                    } else if (BoomSlew <= -SlewHalfArcRad) {
                        BoomSlew = -SlewHalfArcRad;
                        SlewDirection = 1;
                        AdvanceBsw(dumpBench, 18.0);
                    }
                }
            }

            double minBatch = flushAll ? 1.0 : 25.0;
            _dumpBudgetM3 = Math.Min(_dumpBudgetM3 + CapacityBankM3PerHour * Math.Max(0.0, simDt) / 3600.0, 4.0 * minBatch);
            if (PendingBankM3 >= minBatch && (flushAll || _dumpBudgetM3 >= minBatch)) {
                double dumpBank = flushAll ? PendingBankM3 : Math.Min(PendingBankM3, _dumpBudgetM3);
                PendingBankM3 -= dumpBank;
                _dumpBudgetM3 = Math.Max(0.0, _dumpBudgetM3 - dumpBank);
                double looseVol = dumpBank * SwellFactor;

                Vector2 tip = DischargeTip;
                double tipX = Math.Clamp(tip.X, 10.0, store.WidthMetres - 10.0);
                double tipY = Math.Clamp(tip.Y, 10.0, store.HeightMetres - 10.0);

                double targetZ = Mode == DumpMode.Hochschuettung
                    ? BswZ + Math.Clamp(Math.Abs(TargetLiftM), 3.0, 12.0)
                    : BswZ + Math.Clamp(TargetLiftM, -18.0, -1.0);

                double tipZ = store.SampleHeight(tipX, tipY);
                if (tipZ >= targetZ - 0.5) {
                    AdvanceBsw(dumpBench, 14.0);
                    SyncPoseFromBsw(store, dumpBench);
                    tip = DischargeTip;
                    tipX = Math.Clamp(tip.X, 10.0, store.WidthMetres - 10.0);
                    tipY = Math.Clamp(tip.Y, 10.0, store.HeightMetres - 10.0);
                }

                double tanRepose = Math.Tan(ReposeAngleForClass(LastMaterialClass) * Math.PI / 180.0);
                touchedTiles = store.DumpTerrace(tipX, tipY, targetZ, looseVol, tanRepose);
                DumpedBankM3 += dumpBank;
                DumpedLooseM3 += looseVol;
                _passDumpedBankM3 += dumpBank;
            }
        }

        void AdvanceBsw(ConveyorSegment dumpBench, double stepM)
        {
            if (dumpBench == null || dumpBench.LengthM <= 40.0) return;
            BswDistanceM += stepM;
            if (BswDistanceM > dumpBench.LengthM - 20.0) {
                BswDistanceM = 20.0;
                if (_passDumpedBankM3 >= 25_000.0) {
                    _passWrapped = true;
                    _passDumpedBankM3 = 0.0;
                }
            }
        }
    }
}
