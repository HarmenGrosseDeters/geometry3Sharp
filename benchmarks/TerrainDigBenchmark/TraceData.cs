// Plain data of the long-run trace (no simulation types): what the recorder (LigniteTrace.cs) writes and what the detectors (AnomalyDetectors.cs) read.
// Keeping it free of the simulation lets the detectors run on synthetic traces (SelfTest.cs) as well as on real runs.
using System;
using System.Collections.Generic;

/// <summary> one excavator at one trace instant </summary>
sealed class ExcSample
{
    public double T;                 // simulated seconds since the start of the run
    public string Id = "", Assigned = "", Phase = "", Label = "", DownReason = "None";
    public double X, Y, Z;
    public bool Down, Blocked, CuttingNow;
    /// <summary> true if the status line the UI shows for this machine carries no stop tag (it reads as "working") </summary>
    public bool LabelActive;
    public double DugBankM3, BlockedS;
    public int Station, Stations;
}

/// <summary> one spreader (Absetzer) at one trace instant </summary>
sealed class SprSample
{
    public double T;
    public string Id = "", Mode = "", State = "";
    public double X, Y, Z, TipX, TipY;
    public bool Down;
    public double Pending, Buffer, ReceivedBank, PlacedLoose, DumpedLoose, StalledS, Planum;
    public int Shifts;
    public double BenchLength, BenchDist, StripCapacity = double.NaN;
    /// <summary> fill room (loose m3) in reach of the bench: AutoMineCoordinator.DumpRoomM3 on the current ground; NaN = not measured at this instant </summary>
    public double RoomLoose = double.NaN;
    /// <summary> ground height at the discharge tip minus the median ground height on a 35 m ring round it (cone or volcano mound: large) </summary>
    public double TipMound;
    /// <summary> stand height below the highest ground within 400 m (a stand on the unmined plateau: small) </summary>
    public double BasinDepth;
    /// <summary> along the bench track: standard deviation of ground minus planum, and runs of deep gaps between filled stretches </summary>
    public double TrackSd; public int TrackGapRuns;
}

/// <summary> one cut of the dig log, with the fin count measured on the ground after it </summary>
sealed class CutEvent
{
    public double T;
    public int Seq;
    public double Px, Py;
    public bool Refused, FellBack;
    public string Reason = "";
    public int FinCells, FinSamples;
    public double ExactM3;
}

/// <summary> run-wide counters at one trace instant </summary>
sealed class GlobalSample
{
    public double T;
    public long Refused, Fallbacks, Unreachable, Cuts;
    public double MinedBank, MinedUnbooked, EnqueuedBank, DumpRequestedLoose, DumpPlacedLoose, RoutingLossBank;
    public bool BalanceCloses;
}

sealed class Trace
{
    public readonly List<ExcSample> Exc = new List<ExcSample>();
    public readonly List<SprSample> Spr = new List<SprSample>();
    public readonly List<CutEvent> Cuts = new List<CutEvent>();
    public readonly List<GlobalSample> Global = new List<GlobalSample>();
    /// <summary> fin cells per sample on the untouched terrain round the machines at the start (the control rate for the fin detector) </summary>
    public double FinBaseline;
    public double IntervalS = 600;
}

sealed class Anomaly
{
    public string Detector = "", Severity = "warn", Machine = "", Detail = "";
    public double T, X = double.NaN, Y = double.NaN;
    public override string ToString() => $"{T / 3600:F1} h {Machine} {Detector}: {Detail}";
}

/// <summary> All thresholds, fixed before any run is judged (docs/internal/design/LIGNITE_ANOMALY_TRACE.md section 2). Changing one after a result is seen is a redefinition. </summary>
static class Thresholds
{
    public const double RoomWarnLoose = 300_000, RoomCritLoose = 50_000;      // fill room within reach of a spreader bench (loose m3)
    public const double DumpStripHeightM = 25, DumpStripWidthM = 60, NoShiftStripFactor = 1.25;   // no shift although more than this factor x the bench's dump strip (FaceAdvanceModel defaults) was placed since the last one
    public const double MoundM = 10;                                          // tip ground above the 35 m ring median
    public const double BasinMinDepthM = 15;                                  // stand below the plateau, else "on unmined rim"
    public const double StripeSdM = 3, StripeGapRuns = 3;                     // track relief after a shift
    public const double BufferFullFrac = 0.98; public const int BufferFullSamples = 3;
    public const double BlockedFrac6h = 0.15;                                 // belt-interlock stop share of one excavator over 6 h
    public const double RoutingDeviation24h = 0.25;                           // |share received - share dug by the assigned excavators|
    public const double CutCollapseFrac = 0.30; public const double CutStopHours = 3;
    public const double VolumeCollapseFrac = 0.30;                            // added after the 240 h run showed cut counts burst (see the design note)
    public const double RefusalFrac6h = 0.25; public const int RefusalMinCuts = 20; public const double UnreachablePerHour = 5;
    public const int FinMinCells = 8; public const double FinDensityVsBaseline = 5;
    public const double SpreaderIdleMinPendingM3 = 100;                       // set after the first 24 h run (8 m3 held between two batches fired it three times); see the design note
    public const double IdleMinutes = 60;                                     // no progress without a stated reason
    public const double TravelStallHours = 3;                                 // Positioning / Advancing for this long
    public const double DumpDeviationFrac = 0.05;                             // placed vs requested loose volume
    public const double DedupeHours = 12;
}
