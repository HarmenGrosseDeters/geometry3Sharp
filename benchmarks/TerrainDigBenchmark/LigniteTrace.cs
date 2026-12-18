// Recorder: reads the simulation (public properties only, no change to it) into a Trace, and writes the trace files and the anomaly report.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using LigniteDesktop;

static class LigniteTrace
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    /// <summary> the status tag the demo's status line gives an excavator (mirror of MainWindow.SimWorker.cs BuildSimSnapshotOnWorker; a change there needs the same change here) </summary>
    public static string StatusTag(AutoExcavatorUnit e) =>
        e.IsBlockedDownstream ? "[Belt full]"
        : (e.Availability != null && !e.Availability.IsUp) ? "[Maint]"
        : e.Phase == ExcavatorPhase.Bandruecken ? "[Shift]"
        : e.Phase == ExcavatorPhase.Advancing ? "[Move]" : "";

    static double Z(DgmTileStore s, double x, double y) => s.SampleHeight(Math.Clamp(x, 2.0, s.WidthMetres - 2.0), Math.Clamp(y, 2.0, s.HeightMetres - 2.0));

    public static void Snapshot(Trace tr, double t, AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net, bool measureRoom)
    {
        foreach (var e in coord.Excavators)
            tr.Exc.Add(new ExcSample {
                T = t, Id = e.Id, Assigned = e.AssignedSpreaderId, Phase = e.Phase.ToString(), X = e.Pos.X, Y = e.Pos.Y, Z = e.Z,
                Label = StatusTag(e), LabelActive = StatusTag(e).Length == 0, Down = e.IsDown, DownReason = e.CurrentDowntime.ToString(), Blocked = e.IsBlockedDownstream,
                CuttingNow = e.IsCuttingNow, DugBankM3 = e.ExcavatedBankM3, BlockedS = e.BlockedSeconds, Station = e.StationIndex, Stations = e.Stations.Count });
        foreach (var (id, _, a, bench) in coord.Spreaders) {
            var tip = a.DischargeTip;
            var s = new SprSample {
                T = t, Id = id, Mode = a.Mode.ToString(), State = a.State.ToString(), X = a.Pos.X, Y = a.Pos.Y, Z = a.Z, TipX = tip.X, TipY = tip.Y,
                Down = a.Availability != null && !a.Availability.IsUp, Pending = a.PendingBankM3, Buffer = a.BufferBankM3, ReceivedBank = a.ReceivedBankM3,
                PlacedLoose = a.PlacedLooseM3, DumpedLoose = a.DumpedLooseM3, StalledS = a.StalledSeconds, Planum = a.BenchPlanumZ, Shifts = coord.GetSpreaderShiftCount(id),
                BenchLength = bench.LengthM, BenchDist = a.BswDistanceM, StripCapacity = a.MeasuredStripLooseM3 };
            if (measureRoom) s.RoomLoose = DumpRoom(store, bench.Points, a.DumpToRight, a.Mode == DumpMode.Hochschuettung);
            var ring = Enumerable.Range(0, 12).Select(k => Z(store, tip.X + 35 * Math.Cos(k * Math.PI / 6), tip.Y + 35 * Math.Sin(k * Math.PI / 6))).OrderBy(v => v).ToList();
            s.TipMound = Z(store, tip.X, tip.Y) - 0.5 * (ring[5] + ring[6]);
            double rim = double.MinValue;
            for (int k = 0; k < 16; ++k) rim = Math.Max(rim, Z(store, a.Pos.X + 400 * Math.Cos(k * Math.PI / 8), a.Pos.Y + 400 * Math.Sin(k * Math.PI / 8)));
            s.BasinDepth = rim - Z(store, a.Pos.X, a.Pos.Y);
            // the bench track: ground minus planum along the line; runs of deep gaps between filled stretches
            const int n = 40; var dz = new double[n];
            for (int i = 0; i < n; ++i) { Vector2 p = bench.SamplePointAt(bench.LengthM * i / (n - 1)); dz[i] = Z(store, p.X, p.Y) - a.BenchPlanumZ; }
            double mean = dz.Average(); s.TrackSd = Math.Sqrt(dz.Sum(v => (v - mean) * (v - mean)) / n);
            int runs = 0; bool seenFilled = false, inGap = false;
            for (int i = 0; i < n; ++i) {
                if (dz[i] >= -3) { if (inGap && seenFilled) ++runs; inGap = false; seenFilled = true; }
                else if (dz[i] < -8) inGap = true;
            }
            s.TrackGapRuns = runs;
            tr.Spr.Add(s);
        }
        var r = MassBalanceReport.Build(store, net, coord.Spreaders.Select(x => x.agent), coord.RunBaseline);
        tr.Global.Add(new GlobalSample {
            T = t, Refused = store.RefusedCuts, Fallbacks = store.FallbackCuts, Unreachable = store.UnreachableStrips, Cuts = tr.Cuts.Count,
            MinedBank = r.MinedBankM3, MinedUnbooked = r.MinedUnbookedBankM3, EnqueuedBank = r.EnqueuedBankM3, DumpRequestedLoose = r.DumpRequestedLooseM3, DumpPlacedLoose = r.DumpPlacedLooseM3,
            RoutingLossBank = r.SpreaderRoutingLossBankM3, BalanceCloses = r.Closes(1e-6) });
    }

    // own copy of AutoMineCoordinator.DumpRoomM3 (fill room within reach of a dump bench, loose m3): the recorder must also run on builds that do not have it, and on a build whose fix changed it
    public static double DumpRoom(DgmTileStore store, IReadOnlyList<Vector2> line, bool dumpRight, bool highDump)
    {
        if (store == null || line == null || line.Count < 2) return 0;
        Vector2 a = line[0], b = line[line.Count - 1];
        float len = Vector2.Distance(a, b);
        if (len < 1f) return 0;
        Vector2 dir = (b - a) / len, right = new Vector2(dir.Y, -dir.X), n = dumpRight ? right : -right;
        var zs = new double[9];
        for (int i = 0; i < 9; ++i) { Vector2 p = Vector2.Lerp(a, b, i / 8f); zs[i] = store.SampleHeight(Math.Clamp(p.X, 10.0, store.WidthMetres - 10.0), Math.Clamp(p.Y, 10.0, store.HeightMetres - 10.0)); }
        Array.Sort(zs);
        double target = zs[4] + (highDump ? 10.0 : 0.0);
        const float cell = 5f, rTip = 25f;
        var seen = new HashSet<long>();
        double room = 0;
        float yaw = MathF.Atan2(n.Y, n.X);
        for (float d = MathF.Min(20f, len * 0.1f); d <= len - MathF.Min(20f, len * 0.1f) + 1e-3f; d += 20f) {
            Vector2 stand = a + dir * d + n * (float)SpreaderAgent.BridgeLengthM;
            for (int k = -5; k <= 5; ++k) {
                float ang = yaw + k * (10f * MathF.PI / 180f);
                Vector2 tip = stand + new Vector2(MathF.Cos(ang), MathF.Sin(ang)) * (float)SpreaderAgent.BoomLengthM;
                int cx0 = (int)MathF.Floor((tip.X - rTip) / cell), cx1 = (int)MathF.Floor((tip.X + rTip) / cell);
                int cy0 = (int)MathF.Floor((tip.Y - rTip) / cell), cy1 = (int)MathF.Floor((tip.Y + rTip) / cell);
                for (int cy = cy0; cy <= cy1; ++cy)
                    for (int cx = cx0; cx <= cx1; ++cx) {
                        float x = (cx + 0.5f) * cell, y = (cy + 0.5f) * cell;
                        if ((x - tip.X) * (x - tip.X) + (y - tip.Y) * (y - tip.Y) > rTip * rTip) continue;
                        if (x < 1f || y < 1f || x > store.WidthMetres - 1.0 || y > store.HeightMetres - 1.0) continue;
                        if (!seen.Add(((long)cy << 32) | (uint)cx)) continue;
                        double z = store.SampleHeight(x, y);
                        if (z < target) room += (target - z) * cell * cell;
                    }
            }
        }
        return room;
    }

    /// <summary> fin cells over a 2 m lattice: the ground is higher than both neighbours 4 m away along x or along y by more than 4 m (a pillar narrower than 8 m) </summary>
    public static (int cells, int samples) Fins(DgmTileStore s, double cx, double cy, double r)
    {
        int cells = 0, samples = 0;
        for (double x = cx - r; x <= cx + r; x += 2) for (double y = cy - r; y <= cy + r; y += 2) {
            if ((x - cx) * (x - cx) + (y - cy) * (y - cy) > r * r || x < 6 || y < 6 || x > s.WidthMetres - 6 || y > s.HeightMetres - 6) continue;
            ++samples; double z = Z(s, x, y);
            if (z - Math.Max(Z(s, x + 4, y), Z(s, x - 4, y)) > 4 || z - Math.Max(Z(s, x, y + 4), Z(s, x, y - 4)) > 4) ++cells;
        }
        return (cells, samples);
    }

    /// <summary> diagnostic: prints the fin cells of <see cref="Fins"/> with the heights round them </summary>
    public static void DumpFins(DgmTileStore s, double cx, double cy, double r)
    {
        for (double x = cx - r; x <= cx + r; x += 2) for (double y = cy - r; y <= cy + r; y += 2) {
            if ((x - cx) * (x - cx) + (y - cy) * (y - cy) > r * r) continue;
            double z = Z(s, x, y), ex = Math.Max(Z(s, x + 4, y), Z(s, x - 4, y)), ey = Math.Max(Z(s, x, y + 4), Z(s, x, y - 4));
            if (z - ex > 4 || z - ey > 4) Console.WriteLine($"fin at {x:F0},{y:F0}: z {z:F1}; x+-4: {Z(s, x - 4, y):F1}/{Z(s, x + 4, y):F1}; y+-4: {Z(s, x, y - 4):F1}/{Z(s, x, y + 4):F1}");
        }
    }

    public static void Write(Trace tr, string dir, double hours, string commit)
    {
        var sb = new StringBuilder("t_h,machine,kind,x,y,z,phase_or_state,status_tag,down,down_reason,blocked,dug_or_received_bank_m3,blocked_or_stalled_s,pending_m3,buffer_m3,placed_loose_m3,shifts,planum,room_loose_m3,tip_mound_m,basin_depth_m,track_sd_m,track_gap_runs\n");
        string F(double v) => double.IsNaN(v) ? "" : v.ToString("F2", Inv);
        foreach (var e in tr.Exc.OrderBy(e => e.T))
            sb.Append(string.Join(",", F(e.T / 3600), e.Id, "exc", F(e.X), F(e.Y), F(e.Z), e.Phase, e.Label, e.Down ? 1 : 0, e.DownReason, e.Blocked ? 1 : 0, F(e.DugBankM3), F(e.BlockedS), "", "", "", "", "", "", "", "", "", "")).Append('\n');
        foreach (var s in tr.Spr.OrderBy(s => s.T))
            sb.Append(string.Join(",", F(s.T / 3600), s.Id, "spr", F(s.X), F(s.Y), F(s.Z), s.Mode + "/" + s.State, "", s.Down ? 1 : 0, "", "", F(s.ReceivedBank), F(s.StalledS), F(s.Pending), F(s.Buffer), F(s.PlacedLoose), s.Shifts, F(s.Planum), F(s.RoomLoose), F(s.TipMound), F(s.BasinDepth), F(s.TrackSd), s.TrackGapRuns)).Append('\n');
        File.WriteAllText(Path.Combine(dir, "trace-machines.csv"), sb.ToString());
        var cs = new StringBuilder("t_h,seq,px,py,refused,fellback,exact_m3,fin_cells,fin_samples,reason\n");
        foreach (var c in tr.Cuts) cs.Append($"{c.T / 3600:F3},{c.Seq},{c.Px:F1},{c.Py:F1},{(c.Refused ? 1 : 0)},{(c.FellBack ? 1 : 0)},{c.ExactM3:F1},{c.FinCells},{c.FinSamples},\"{c.Reason.Replace('"', '\'')}\"\n");
        File.WriteAllText(Path.Combine(dir, "trace-cuts.csv"), cs.ToString());

        var an = AnomalyDetectors.Run(tr);
        var ac = new StringBuilder("t_h,severity,detector,machine,x,y,detail\n");
        foreach (var a in an) ac.Append($"{a.T / 3600:F2},{a.Severity},{a.Detector},{a.Machine},{F(a.X)},{F(a.Y)},\"{a.Detail.Replace('"', '\'')}\"\n");
        File.WriteAllText(Path.Combine(dir, "anomalies.csv"), ac.ToString());
        File.WriteAllText(Path.Combine(dir, "anomaly-report.md"), Report(tr, an, hours, commit));
    }

    public static string Report(Trace tr, List<Anomaly> an, double hours, string commit)
    {
        var sb = new StringBuilder();
        sb.AppendLine($"# Anomaly report, {hours:F0} h simulated, commit {commit}");
        sb.AppendLine($"Trace interval {tr.IntervalS / 60:F0} min; {tr.Exc.Count} excavator and {tr.Spr.Count} spreader samples, {tr.Cuts.Count} cuts. Thresholds: Thresholds in TraceData.cs.\n");
        sb.AppendLine("## Anomalies per detector\n");
        sb.AppendLine("| detector | count | critical | first (h) | machines | first position |");
        sb.AppendLine("|---|---:|---:|---:|---|---|");
        foreach (var g in an.GroupBy(a => a.Detector).OrderBy(g => g.Key)) {
            var f = g.OrderBy(a => a.T).First();
            sb.AppendLine($"| {g.Key} | {g.Count()} | {g.Count(a => a.Severity == "critical")} | {f.T / 3600:F1} | {string.Join(", ", g.Select(a => a.Machine).Distinct().Take(6))} | {(double.IsNaN(f.X) ? "" : $"{f.X:F0}, {f.Y:F0}")} |");
        }
        if (an.Count == 0) sb.AppendLine("| (none) | 0 | 0 | | | |");
        sb.AppendLine("\n## Per-machine and run summary\n");
        sb.AppendLine("| excavator | dug m3 | blocked by belt h | share blocked | down h |\n|---|---:|---:|---:|---:|");
        foreach (var g in tr.Exc.GroupBy(e => e.Id)) {
            var l = g.OrderBy(e => e.T).ToList(); var last = l.Last();
            double down = l.Count(e => e.Down) * tr.IntervalS / 3600;
            sb.AppendLine($"| {g.Key} | {last.DugBankM3:F0} | {last.BlockedS / 3600:F1} | {100 * last.BlockedS / Math.Max(1, last.T):F0} % | {down:F1} |");
        }
        sb.AppendLine("\n| spreader | received bank m3 | placed loose m3 | stalled h | shifts | min room loose m3 | max tip mound m | min basin depth m | buffer-full samples |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|");
        foreach (var g in tr.Spr.GroupBy(s => s.Id)) {
            var l = g.OrderBy(s => s.T).ToList(); var last = l.Last();
            var rooms = l.Where(s => !double.IsNaN(s.RoomLoose)).Select(s => s.RoomLoose).ToList();
            sb.AppendLine($"| {g.Key} | {last.ReceivedBank:F0} | {last.PlacedLoose:F0} | {last.StalledS / 3600:F1} | {last.Shifts} | {(rooms.Count > 0 ? rooms.Min().ToString("F0", Inv) : "n/a")} | {l.Max(s => s.TipMound):F1} | {l.Min(s => s.BasinDepth):F1} | {l.Count(s => s.Buffer > 0 && s.Pending >= Thresholds.BufferFullFrac * s.Buffer)} |");
        }
        sb.AppendLine("\n## Cuts per 24 h, refusals and their reasons\n");
        sb.AppendLine("| day | cuts | refused or fell back | exact m3 | reasons |\n|---:|---:|---:|---:|---|");
        int days = (int)Math.Ceiling(hours / 24);
        for (int d = 0; d < days; ++d) {
            var w = tr.Cuts.Where(c => c.T > d * 86400.0 && c.T <= (d + 1) * 86400.0).ToList();
            sb.AppendLine($"| {d + 1} | {w.Count} | {w.Count(c => c.Refused || c.FellBack)} | {w.Sum(c => c.ExactM3):F0} | {AnomalyDetectors.ReasonSummary(w)} |");
        }
        var lg = tr.Global.OrderBy(g => g.T).LastOrDefault();
        if (lg != null) sb.AppendLine($"\nRun end: refused {lg.Refused}, fall-backs {lg.Fallbacks}, strips skipped {lg.Unreachable}; mass balance closes: {lg.BalanceCloses}; mined {lg.MinedBank:F0} m3, unbooked {lg.MinedUnbooked:F0} m3; dump requested {lg.DumpRequestedLoose:F0} m3 loose, placed {lg.DumpPlacedLoose:F0} m3.");
        sb.AppendLine("\nInvariants I1-I10 (MineInvariants, PR 2796): not part of this commit; the summary line is added once that code is on the branch.");
        sb.AppendLine("\n## First 40 anomalies (all in anomalies.csv)\n");
        foreach (var a in an.Take(40)) sb.AppendLine($"- {a.T / 3600:F1} h, {a.Machine}, **{a.Detector}** ({a.Severity}){(double.IsNaN(a.X) ? "" : $" at {a.X:F0}, {a.Y:F0}")}: {a.Detail}");
        return sb.ToString();
    }
}
