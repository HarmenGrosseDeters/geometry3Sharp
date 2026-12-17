// Detectors over a Trace. Pure functions of the data: no simulation types, so SelfTest.cs can feed them injected defects and a clean run.
// Every detector names the machine, the simulated time and the position. Thresholds: Thresholds in TraceData.cs.
using System;
using System.Collections.Generic;
using System.Linq;
using static Thresholds;

static class AnomalyDetectors
{
    public static List<Anomaly> Run(Trace tr)
    {
        var all = new List<Anomaly>();
        all.AddRange(NoFillRoom(tr)); all.AddRange(SpreaderStuck(tr)); all.AddRange(OutsideBasin(tr)); all.AddRange(Stripes(tr));
        all.AddRange(BufferFull(tr)); all.AddRange(Routing(tr)); all.AddRange(CutRate(tr)); all.AddRange(VolumeCollapse(tr)); all.AddRange(Refusals(tr)); all.AddRange(Fins(tr));
        all.AddRange(StatusMismatch(tr)); all.AddRange(Idle(tr)); all.AddRange(Material(tr));
        return all.OrderBy(a => a.T).ThenBy(a => a.Detector).ToList();
    }

    static Anomaly A(string det, string sev, string machine, double t, double x, double y, string detail) =>
        new Anomaly { Detector = det, Severity = sev, Machine = machine, T = t, X = x, Y = y, Detail = detail };

    /// <summary> reports the first hit and then at most one per DedupeHours and key </summary>
    static IEnumerable<Anomaly> Dedupe(IEnumerable<Anomaly> hits, double hours = DedupeHours)
    {
        var last = new Dictionary<string, double>();
        foreach (var a in hits.OrderBy(h => h.T)) {
            string k = a.Detector + "|" + a.Machine;
            if (last.TryGetValue(k, out double t) && a.T - t < hours * 3600) continue;
            last[k] = a.T; yield return a;
        }
    }

    static IEnumerable<IGrouping<string, SprSample>> BySpr(Trace tr) => tr.Spr.GroupBy(s => s.Id);
    static IEnumerable<IGrouping<string, ExcSample>> ByExc(Trace tr) => tr.Exc.GroupBy(s => s.Id);

    // Absetzer_1 at -205 m: the dump bench has nothing to fill below it
    public static IEnumerable<Anomaly> NoFillRoom(Trace tr) => Dedupe(tr.Spr.Where(s => !double.IsNaN(s.RoomLoose) && s.RoomLoose < RoomWarnLoose)
        .Select(s => A("no-fill-room", s.RoomLoose < RoomCritLoose ? "critical" : "warn", s.Id, s.T, s.X, s.Y, $"fill room {s.RoomLoose:F0} m3 loose in reach (warn < {RoomWarnLoose:F0}), stand z {s.Z:F1}, planum {s.Planum:F1}")));

    // one spot / no shift progress, cone and volcano mounds
    public static IEnumerable<Anomaly> SpreaderStuck(Trace tr)
    {
        var hits = new List<Anomaly>();
        foreach (var g in BySpr(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = 0; i < l.Count; ++i) {
                var s = l[i];
                if (s.TipMound >= MoundM) hits.Add(A("dump-mound", "warn", s.Id, s.T, s.TipX, s.TipY, $"tip ground {s.TipMound:F1} m above its 35 m ring (cone or volcano; limit {MoundM:F0} m), shifts {s.Shifts}"));
                // volume, not time: a spreader that fills blocks by slewing from one stand may go a day without a shift (concept doc 9.13a). The defect is
                // placing more since the last shift than the dump strip along its bench can hold (bench length x 25 m x 60 m loose), with a margin
                int j = l.FindLastIndex(i, p => p.Shifts != s.Shifts);
                double placedSince = s.PlacedLoose - (j >= 0 ? l[j + 1].PlacedLoose : l[0].PlacedLoose);
                // the strip room measured along the bench when the sim has it (concept doc 9.13i); else the 25 m x 60 m model strip
                double strip = !double.IsNaN(s.StripCapacity) && s.StripCapacity > 0.0 ? s.StripCapacity : s.BenchLength * DumpStripHeightM * DumpStripWidthM;
                if (strip > 0.0 && placedSince > NoShiftStripFactor * strip)
                    hits.Add(A("no-shift-progress", "critical", s.Id, s.T, s.X, s.Y, $"shift count {s.Shifts} unchanged while {placedSince:F0} m3 loose were placed, more than {NoShiftStripFactor:F2} x the {strip:F0} m3 strip room along its {s.BenchLength:F0} m bench"));
            }
        }
        return Dedupe(hits);
    }

    // spreader on unmined rim / plateau
    public static IEnumerable<Anomaly> OutsideBasin(Trace tr) => Dedupe(tr.Spr.Where(s => s.BasinDepth < BasinMinDepthM)
        .Select(s => A("outside-basin", "critical", s.Id, s.T, s.X, s.Y, $"stand only {s.BasinDepth:F1} m below the plateau within 400 m (limit {BasinMinDepthM:F0} m): on unmined ground")));

    // retreat shifts that leave stripes or gaps: evaluated at the instants when the shift count rose
    public static IEnumerable<Anomaly> Stripes(Trace tr)
    {
        var hits = new List<Anomaly>();
        foreach (var g in BySpr(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = 1; i < l.Count; ++i)
                if (l[i].Shifts > l[i - 1].Shifts && (l[i].TrackSd > StripeSdM || l[i].TrackGapRuns >= StripeGapRuns))
                    hits.Add(A("shift-stripes", "warn", l[i].Id, l[i].T, l[i].X, l[i].Y, $"after shift {l[i].Shifts}: track relief sd {l[i].TrackSd:F1} m, {l[i].TrackGapRuns} gap runs along the bench (limits {StripeSdM:F0} m, {StripeGapRuns:F0})"));
        }
        return Dedupe(hits, 6);
    }

    // spreader buffer full, and belt-interlock stop time per excavator
    public static IEnumerable<Anomaly> BufferFull(Trace tr)
    {
        var hits = new List<Anomaly>();
        foreach (var g in BySpr(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = BufferFullSamples - 1; i < l.Count; ++i)
                if (Enumerable.Range(i - BufferFullSamples + 1, BufferFullSamples).All(k => l[k].Buffer > 0 && l[k].Pending >= BufferFullFrac * l[k].Buffer && !l[k].Down))
                    hits.Add(A("buffer-full", "warn", l[i].Id, l[i].T, l[i].X, l[i].Y, $"buffer {l[i].Pending:F0}/{l[i].Buffer:F0} m3 full for {BufferFullSamples * tr.IntervalS / 60:F0} min: the belt backs up to the excavators"));
        }
        foreach (var g in ByExc(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = 0; i < l.Count; ++i) {
                int j = l.FindLastIndex(i, p => l[i].T - p.T >= 6 * 3600);
                if (j < 0) continue;
                double frac = (l[i].BlockedS - l[j].BlockedS) / (l[i].T - l[j].T);
                if (frac > BlockedFrac6h) hits.Add(A("belt-interlock-stop", "warn", l[i].Id, l[i].T, l[i].X, l[i].Y, $"stopped by the belt interlock {100 * frac:F0} % of the last 6 h (limit {100 * BlockedFrac6h:F0} %)"));
            }
        }
        return Dedupe(hits, 6);
    }

    // unbalanced routing: the share a spreader receives against the share its assigned excavators dig, over 24 h
    public static IEnumerable<Anomaly> Routing(Trace tr)
    {
        var hits = new List<Anomaly>();
        var ids = tr.Spr.Select(s => s.Id).Distinct().ToList();
        if (ids.Count < 2) return hits;
        var times = tr.Spr.Select(s => s.T).Distinct().OrderBy(t => t).ToList();
        foreach (double t in times) {
            double t0 = t - 24 * 3600;
            if (t0 < times[0]) continue;
            var recv = new Dictionary<string, double>(); var dug = new Dictionary<string, double>();
            foreach (string id in ids) {
                double a = tr.Spr.Where(s => s.Id == id && Math.Abs(s.T - t) < 1).Select(s => s.ReceivedBank).DefaultIfEmpty(0).First();
                double b = tr.Spr.Where(s => s.Id == id && Math.Abs(s.T - t0) < 1).Select(s => s.ReceivedBank).DefaultIfEmpty(0).First();
                recv[id] = a - b;
                double d1 = tr.Exc.Where(e => e.Assigned == id && Math.Abs(e.T - t) < 1).Sum(e => e.DugBankM3), d0 = tr.Exc.Where(e => e.Assigned == id && Math.Abs(e.T - t0) < 1).Sum(e => e.DugBankM3);
                dug[id] = d1 - d0;
            }
            double rs = recv.Values.Sum(), ds = dug.Values.Sum();
            if (rs < 1 || ds < 1) continue;
            foreach (string id in ids) {
                double dev = recv[id] / rs - dug[id] / ds;
                if (Math.Abs(dev) > RoutingDeviation24h)
                    hits.Add(A("routing-imbalance", "warn", id, t, double.NaN, double.NaN, $"receives {100 * recv[id] / rs:F0} % of the overburden but its excavators dig {100 * dug[id] / ds:F0} % (24 h, limit {100 * RoutingDeviation24h:F0} points)"));
            }
        }
        return Dedupe(hits, 24);
    }

    // cut-rate collapse and digging stops (the 96 h stall)
    public static IEnumerable<Anomaly> CutRate(Trace tr)
    {
        var hits = new List<Anomaly>();
        if (tr.Cuts.Count == 0 && tr.Global.Count == 0) return hits;
        double end = Math.Max(tr.Global.Select(g => g.T).DefaultIfEmpty(0).Max(), tr.Cuts.Select(c => c.T).DefaultIfEmpty(0).Max());
        double peak = 0;
        for (double t = 6 * 3600; t <= end + 1; t += 3600) {
            int n6 = tr.Cuts.Count(c => c.T > t - 6 * 3600 && c.T <= t);
            double rate = n6 / 6.0;
            if (t >= 12 * 3600 && peak > 0 && rate < CutCollapseFrac * peak)
                hits.Add(A("cut-rate-collapse", "critical", "all", t, double.NaN, double.NaN, $"{rate:F0} cuts/h over the last 6 h, {100 * rate / peak:F0} % of the earlier peak {peak:F0} cuts/h (limit {100 * CutCollapseFrac:F0} %)"));
            peak = Math.Max(peak, rate);
            if (t >= CutStopHours * 3600 && !tr.Cuts.Any(c => c.T > t - CutStopHours * 3600 && c.T <= t)) {
                // a stop counts only if some excavator could have been cutting
                bool someoneAble = tr.Exc.Any(e => Math.Abs(e.T - t) < tr.IntervalS && !e.Down && !e.Blocked);
                hits.Add(A("digging-stopped", someoneAble ? "critical" : "warn", "all", t, double.NaN, double.NaN, $"no cut for {CutStopHours:F0} h" + (someoneAble ? " although an excavator was up and not blocked" : " (all excavators down or blocked)")));
            }
        }
        return Dedupe(hits, 6);
    }

    // volume companion of the cut-rate detector: cuts come in bursts (a refusal burst is hundreds of cuts an hour), the mined volume does not
    public static IEnumerable<Anomaly> VolumeCollapse(Trace tr)
    {
        var hits = new List<Anomaly>();
        if (tr.Cuts.Count == 0) return hits;
        double end = tr.Cuts.Max(c => c.T), peak = 0;
        for (double t = 12 * 3600; t <= end + 1; t += 3600) {
            double v = tr.Cuts.Where(c => c.T > t - 12 * 3600 && c.T <= t && !c.Refused && !c.FellBack).Sum(c => c.ExactM3) / 12;
            if (t >= 24 * 3600 && peak > 0 && v < VolumeCollapseFrac * peak)
                hits.Add(A("volume-collapse", "critical", "all", t, double.NaN, double.NaN, $"{v:F0} m3/h mined over the last 12 h, {100 * v / peak:F0} % of the earlier peak {peak:F0} m3/h (limit {100 * VolumeCollapseFrac:F0} %)"));
            peak = Math.Max(peak, v);
        }
        return Dedupe(hits, 6);
    }

    // refusal and unreachable-strip rates with the reasons
    public static IEnumerable<Anomaly> Refusals(Trace tr)
    {
        var hits = new List<Anomaly>();
        if (tr.Cuts.Count == 0) return hits;
        double end = tr.Cuts.Max(c => c.T);
        for (double t = 6 * 3600; t <= end + 1; t += 3600) {
            var w = tr.Cuts.Where(c => c.T > t - 6 * 3600 && c.T <= t).ToList();
            int ref_ = w.Count(c => c.Refused || c.FellBack);
            if (w.Count >= RefusalMinCuts && ref_ > RefusalFrac6h * w.Count)
                hits.Add(A("refusal-rate", "warn", "all", t, double.NaN, double.NaN, $"{ref_} of {w.Count} cuts refused or fell back in 6 h ({100.0 * ref_ / w.Count:F0} %, limit {100 * RefusalFrac6h:F0} %); reasons: {ReasonSummary(w)}"));
        }
        var gl = tr.Global.OrderBy(g => g.T).ToList();
        for (int i = 0; i < gl.Count; ++i) {
            int j = gl.FindLastIndex(i, p => gl[i].T - p.T >= 3600);
            if (j >= 0 && gl[i].Unreachable - gl[j].Unreachable > UnreachablePerHour * (gl[i].T - gl[j].T) / 3600)
                hits.Add(A("unreachable-strips", "warn", "all", gl[i].T, double.NaN, double.NaN, $"{gl[i].Unreachable - gl[j].Unreachable} strips skipped (ground above the reach) in {(gl[i].T - gl[j].T) / 3600:F1} h (limit {UnreachablePerHour:F0}/h)"));
        }
        return Dedupe(hits, 6);
    }

    /// <summary> refusal reasons with the numbers removed, most frequent first </summary>
    public static string ReasonSummary(IEnumerable<CutEvent> cuts) =>
        string.Join("; ", cuts.Where(c => c.Refused || c.FellBack).GroupBy(c => System.Text.RegularExpressions.Regex.Replace(c.Reason, @"[-+]?\d+(\.\d+)?", "#")).OrderByDescending(g => g.Count()).Take(3).Select(g => $"{g.Count()}x {Trunc(g.Key)}"));
    static string Trunc(string s) => s.Length > 70 ? s.Substring(0, 70) + "..." : s;

    // uncut noses or fins: thin pillars left on the face (counted after each cut against the terrain's own rate)
    public static IEnumerable<Anomaly> Fins(Trace tr)
    {
        var hits = new List<Anomaly>();
        foreach (var c in tr.Cuts) {
            if (c.FinSamples <= 0 || c.FinCells < FinMinCells) continue;
            double dens = (double)c.FinCells / c.FinSamples;
            if (dens > FinDensityVsBaseline * Math.Max(tr.FinBaseline, 1e-4))
            {
                // the excavator nearest to the cut at the nearest trace instant is the machine that made it
                var ex = tr.Exc.Where(e => Math.Abs(e.T - c.T) <= tr.IntervalS).OrderBy(e => (e.X - c.Px) * (e.X - c.Px) + (e.Y - c.Py) * (e.Y - c.Py)).FirstOrDefault();
                hits.Add(A("face-fins", "warn", ex?.Id ?? "cut " + c.Seq, c.T, c.Px, c.Py, $"cut {c.Seq}: {c.FinCells} fin cells of {c.FinSamples} ({100 * dens:F2} %), terrain control {100 * tr.FinBaseline:F2} % (limit {FinDensityVsBaseline:F0}x)"));
            }
        }
        return Dedupe(hits, 3);
    }

    // status label not matching activity; label "working" while stopped or without progress
    public static IEnumerable<Anomaly> StatusMismatch(Trace tr)
    {
        var hits = new List<Anomaly>();
        foreach (var g in ByExc(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = 0; i < l.Count; ++i) {
                var s = l[i];
                if (s.LabelActive && s.Down)
                    hits.Add(A("label-vs-state", "warn", s.Id, s.T, s.X, s.Y, $"status reads working (phase {s.Phase}) while the machine is down: {s.DownReason}"));
                if (s.LabelActive && s.Phase == "Cutting" && !s.Down && !s.Blocked && i >= 6 && l[i].DugBankM3 - l[i - 6].DugBankM3 < 1)
                    hits.Add(A("label-vs-state", "warn", s.Id, s.T, s.X, s.Y, $"status reads Cutting but nothing was dug for {6 * tr.IntervalS / 60:F0} min and it is neither down nor blocked"));
            }
        }
        return Dedupe(hits, 6);
    }

    // machine idle for no stated reason
    public static IEnumerable<Anomaly> Idle(Trace tr)
    {
        var hits = new List<Anomaly>();
        int n = (int)Math.Ceiling(IdleMinutes * 60 / tr.IntervalS);
        foreach (var g in ByExc(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = n; i < l.Count; ++i) {
                var win = l.Skip(i - n).Take(n + 1).ToList();
                if (win.Any(s => s.Down || s.Blocked)) continue;
                if (l[i].DugBankM3 - l[i - n].DugBankM3 < 1 && l[i].Phase != "Bandruecken")
                    hits.Add(A("idle-no-reason", "warn", l[i].Id, l[i].T, l[i].X, l[i].Y, $"nothing dug for {IdleMinutes:F0} min, not down, not blocked, phase {l[i].Phase}"));
            }
            for (int i = 0; i < l.Count; ++i) {
                int m = (int)Math.Ceiling(TravelStallHours * 3600 / tr.IntervalS);
                if (i < m) continue;
                var win = l.Skip(i - m).Take(m + 1);
                if (win.All(s => s.Phase == "Positioning" || s.Phase == "Advancing") && !win.Any(s => s.Down))
                    hits.Add(A("travel-stall", "critical", l[i].Id, l[i].T, l[i].X, l[i].Y, $"in Positioning/Advancing for {TravelStallHours:F0} h without a cut"));
            }
        }
        foreach (var g in BySpr(tr)) {
            var l = g.OrderBy(s => s.T).ToList();
            for (int i = n; i < l.Count; ++i) {
                var win = l.Skip(i - n).Take(n + 1).ToList();
                if (win.Any(s => s.Down) || win.Any(s => s.Pending < SpreaderIdleMinPendingM3)) continue;
                if (l[i].PlacedLoose - l[i - n].PlacedLoose < 1 && l[i].StalledS - l[i - n].StalledS < 0.5 * IdleMinutes * 60)
                    hits.Add(A("idle-no-reason", "warn", l[i].Id, l[i].T, l[i].X, l[i].Y, $"holds {l[i].Pending:F0} m3 and placed nothing for {IdleMinutes:F0} min without a stall booked (state {l[i].State})"));
            }
        }
        return Dedupe(hits, 6);
    }

    // material vanishing or appearing: the books of the run (what the mass balance panel shows)
    public static IEnumerable<Anomaly> Material(Trace tr)
    {
        var hits = new List<Anomaly>();
        foreach (var g in tr.Global) {
            if (!g.BalanceCloses) hits.Add(A("material-books", "critical", "all", g.T, double.NaN, double.NaN, "belt, spreader or bunker books do not close (residual beyond rounding)"));
            if (g.DumpRequestedLoose > 1e5 && (g.DumpRequestedLoose - g.DumpPlacedLoose) > DumpDeviationFrac * g.DumpRequestedLoose)
                hits.Add(A("material-vanishing", "critical", "all", g.T, double.NaN, double.NaN, $"{100 * (g.DumpRequestedLoose - g.DumpPlacedLoose) / g.DumpRequestedLoose:F1} % of the dumped volume never reached the ground ({g.DumpRequestedLoose - g.DumpPlacedLoose:F0} m3 loose; limit {100 * DumpDeviationFrac:F0} %)"));
            if (g.MinedBank > 1e5 && Math.Abs(g.MinedUnbooked) > 0.01 * g.MinedBank)
                hits.Add(A("material-unbooked", "critical", "all", g.T, double.NaN, double.NaN, $"mined volume not on a belt nor booked as removed without belt: {g.MinedUnbooked:F0} m3 bank"));
        }
        return Dedupe(hits, 24);
    }
}
