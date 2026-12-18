// Canaries of the detectors on synthetic traces: a clean run must give no anomaly, and each injected defect must fire its own detector (and the clean run stays quiet for it).
// Synthetic data prove that a detector can see a known defect; they say nothing about how often it fires on a real run (that is the job of the real-data runs).
//   dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- selftest
using System;
using System.Collections.Generic;
using System.Linq;

static class SelfTest
{
    const double Hours = 48, Dt = 600;

    /// <summary> a healthy 48 h run: two spreaders, three excavators, 20 cuts per hour, nothing refused, shifts every 2 h </summary>
    public static Trace Clean()
    {
        var tr = new Trace { IntervalS = Dt, FinBaseline = 0.002 };
        int n = (int)(Hours * 3600 / Dt);
        for (int i = 0; i <= n; ++i) {
            double t = i * Dt;
            for (int k = 0; k < 3; ++k)
                tr.Exc.Add(new ExcSample { T = t, Id = "Bagger_" + (k + 1), Assigned = k < 2 ? "Absetzer_1" : "Absetzer_2", Phase = "Cutting", LabelActive = true, CuttingNow = true, X = 100 * k, Y = 50, Z = 80, DugBankM3 = t / 3600 * 3000 });
            for (int k = 0; k < 2; ++k)
                tr.Spr.Add(new SprSample { T = t, Id = "Absetzer_" + (k + 1), Mode = "Tiefschuettung", State = "DumpingSlew", X = 500 * k, Y = 200, Z = 60, TipX = 500 * k + 90, TipY = 200, Pending = 100, Buffer = 400,
                    ReceivedBank = t / 3600 * (k == 0 ? 6400 : 3200), PlacedLoose = t / 3600 * (k == 0 ? 8000 : 4000), DumpedLoose = t / 3600 * (k == 0 ? 8000 : 4000), Shifts = (int)(t / 7200), Planum = 60, RoomLoose = 2e6, TipMound = 1, BasinDepth = 60, TrackSd = 0.5, BenchLength = 60 });
            tr.Global.Add(new GlobalSample { T = t, BalanceCloses = true, MinedBank = t / 3600 * 9600, EnqueuedBank = t / 3600 * 9600, DumpRequestedLoose = t / 3600 * 12000, DumpPlacedLoose = t / 3600 * 12000, Cuts = (long)(t / 3600 * 20) });
        }
        for (int c = 0; c < Hours * 20; ++c) tr.Cuts.Add(new CutEvent { T = (c + 0.5) * 180, Seq = c, Px = 100, Py = 50, FinCells = 1, FinSamples = 3000, ExactM3 = 150 });
        return tr;
    }

    static IEnumerable<(string detector, Action<Trace> inject)> Injections() => new (string, Action<Trace>)[] {
        ("no-fill-room", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_1")) { s.RoomLoose = 10_000; s.Z = -205; } }),
        ("no-shift-progress", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_2")) s.Shifts = 0; }),
        ("dump-mound", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_2" && s.T > 20 * 3600)) s.TipMound = 18; }),
        ("outside-basin", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_2")) s.BasinDepth = 3; }),
        ("shift-stripes", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_1")) { s.TrackSd = 5; s.TrackGapRuns = 4; } }),
        ("buffer-full", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_2" && s.T > 10 * 3600 && s.T < 20 * 3600)) s.Pending = 400; }),
        ("belt-interlock-stop", t => { foreach (var e in t.Exc.Where(e => e.Id == "Bagger_3")) e.BlockedS = e.T * 0.4; }),
        ("routing-imbalance", t => { foreach (var s in t.Spr.Where(s => s.Id == "Absetzer_1")) s.ReceivedBank = s.T / 3600 * 100; }),
        ("cut-rate-collapse", t => t.Cuts.RemoveAll(c => c.T > 30 * 3600 && c.Seq % 10 != 0)),
        ("volume-collapse", t => { foreach (var c in t.Cuts.Where(c => c.T > 30 * 3600)) c.ExactM3 = 20; }),
        ("digging-stopped", t => t.Cuts.RemoveAll(c => c.T > 30 * 3600 && c.T < 36 * 3600)),
        ("refusal-rate", t => { foreach (var c in t.Cuts.Where(c => c.T > 24 * 3600 && c.Seq % 2 == 0)) { c.Refused = true; c.Reason = "overhang 12.5 m2 over the cut"; } }),
        ("unreachable-strips", t => { foreach (var g in t.Global) g.Unreachable = (long)(g.T / 3600 * 40); }),
        ("face-fins", t => { foreach (var c in t.Cuts.Where(c => c.Seq == 500)) c.FinCells = 60; }),
        ("label-vs-state", t => { foreach (var e in t.Exc.Where(e => e.Id == "Bagger_1" && e.T > 5 * 3600 && e.T < 9 * 3600)) { e.Down = true; e.DownReason = "Failure"; } }),
        ("idle-no-reason", t => { foreach (var e in t.Exc.Where(e => e.Id == "Bagger_2").OrderBy(e => e.T)) e.DugBankM3 = e.T > 8 * 3600 ? Math.Min(e.DugBankM3, 8 * 3000.0) : e.DugBankM3; foreach (var e in t.Exc.Where(e => e.Id == "Bagger_2")) e.LabelActive = false; }),
        ("travel-stall", t => { foreach (var e in t.Exc.Where(e => e.Id == "Bagger_2" && e.T > 8 * 3600 && e.T < 16 * 3600)) e.Phase = "Advancing"; }),
        ("material-vanishing", t => { foreach (var g in t.Global) g.DumpPlacedLoose = g.DumpRequestedLoose * 0.78; }),
        ("material-books", t => { foreach (var g in t.Global.Where(g => g.T > 20 * 3600)) g.BalanceCloses = false; }),
    };

    /// <summary> a belt chain face > drive > distributor > (link A > bridge A > Absetzer_1 | link B > bridge B > Absetzer_2 | coal) with every hop held </summary>
    static Dictionary<string, BeltHop> Chain()
    {
        BeltHop H(string n, string head, string sp, params string[] next) { var h = new BeltHop { Name = n, HeadKind = head, Spreader = sp, Full = true, HeadHeld = true, HeadClass = 1 }; h.Next.AddRange(next); return h; }
        var d = new[] {
            H("face", "FaceDriveStation", "", "drive"), H("drive", "Bandverteiler", "", "linkA", "linkB", "coal"),
            H("linkA", "TripperCarBsw", "Absetzer_1", "bridgeA"), H("bridgeA", "Spreader", "Absetzer_1"),
            H("linkB", "TripperCarBsw", "Absetzer_2", "bridgeB"), H("bridgeB", "Spreader", "Absetzer_2"),
            H("coal", "CoalBunker", "") }.ToDictionary(h => h.Name);
        d["coal"].CoalBranch = true; d["coal"].Full = false; d["coal"].HeadHeld = false;
        d["linkB"].Full = d["linkB"].HeadHeld = d["bridgeB"].Full = d["bridgeB"].HeadHeld = false;
        return d;
    }

    /// <summary> the stall classifier names the known cause of each synthetic chain (the census is only as good as this) </summary>
    static bool StallReasonCanary()
    {
        var reasons = new Dictionary<string, string> { ["Absetzer_1"] = SprReason.NoRoom, ["Absetzer_2"] = SprReason.Dumping };
        var cases = new List<(string name, Dictionary<string, BeltHop> hops, string own, string expect)>();
        cases.Add(("own spreader without room", Chain(), "Absetzer_1", "spreader:no-room-here@Absetzer_1"));
        cases.Add(("distributor head-of-line", Chain(), "Absetzer_2", "distributor-head-of-line(Absetzer_1)/spreader:no-room-here@Absetzer_1"));
        var adm = Chain(); adm["face"].HeadHeld = false;
        cases.Add(("own belt at capacity", adm, "Absetzer_1", "belt-admission"));
        var coal = Chain(); coal["drive"].HeadClass = 3; coal["coal"].Full = coal["coal"].HeadHeld = true;
        cases.Add(("coal bunker full", coal, "Absetzer_1", "bunker-full"));
        bool ok = true;
        foreach (var (name, hops, own, expect) in cases) {
            var (code, chain) = StallClassifier.Classify(hops, "face", own, reasons);
            bool hit = code == expect;
            ok &= hit;
            Console.WriteLine($"stall reason: {name,-28} -> {code} ({chain}){(hit ? "" : "  <-- expected " + expect)}");
        }
        bool g = StallClassifier.Group("distributor-head-of-line(Absetzer_1)/spreader:down@Absetzer_1") == "head-of-line>spreader:down" && StallClassifier.Group("spreader:travel@Absetzer_2") == "spreader:travel";
        Console.WriteLine($"stall reason groups -> {(g ? "OK" : "FAILED")}");
        return ok && g;
    }

    public static int Run()
    {
        var quiet = AnomalyDetectors.Run(Clean());
        bool ok = quiet.Count == 0;
        Console.WriteLine($"clean run: {quiet.Count} anomalies -> {(ok ? "OK" : "FAILED")}");
        foreach (var a in quiet.Take(5)) Console.WriteLine("   " + a);
        foreach (var (det, inject) in Injections()) {
            var tr = Clean(); inject(tr);
            var hits = AnomalyDetectors.Run(tr);
            int mine = hits.Count(a => a.Detector == det), other = hits.Count(a => a.Detector != det);
            bool fired = mine > 0;
            ok &= fired;
            Console.WriteLine($"{det,-22} fires {mine,3}x{(fired ? "" : "  <-- MISSED")}; other detectors {other}{(other > 0 ? " (" + string.Join(",", hits.Where(a => a.Detector != det).Select(a => a.Detector).Distinct()) + ")" : "")}");
        }
        ok &= StallReasonCanary();
        Console.WriteLine(ok ? "selftest OK" : "selftest FAILED");
        return ok ? 0 : 1;
    }
}
