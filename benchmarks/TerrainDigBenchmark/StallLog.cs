// Belt-full stall log for --trace (docs/internal/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md section 9.6): every stop of an excavator by the belt interlock and every
// stretch of a full spreader buffer becomes one event with its start, end, place and the immediate reason, read off the belt chain at every frame.
// Like LigniteTrace.cs it reads public state only and changes nothing in the simulation. The reason classifier works on plain data (BeltHop), so
// SelfTest.cs can check it on synthetic chains (the stall-reason canary).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using LigniteDesktop;

/// <summary> one belt of the chain at one instant, as plain data </summary>
sealed class BeltHop
{
    public string Name = "";
    /// <summary> kind of the node at the head end: Spreader, Bandverteiler, CoalBunker, or anything else (a transfer: drive station, tripper car) </summary>
    public string HeadKind = "";
    /// <summary> spreader id when <see cref="HeadKind"/> is Spreader; for a belt that leaves the Bandverteiler, the spreader it leads to (else "") </summary>
    public string Spreader = "";
    public bool CoalBranch;
    /// <summary> the queue in front of the belt holds its buffer: the machine feeding it must stop </summary>
    public bool Full;
    /// <summary> the first packet waits at the head end: the next stage did not take it </summary>
    public bool HeadHeld;
    public int HeadClass = -1;
    public List<string> Next = new List<string>();
}

/// <summary> what a spreader did in one frame, inferred from its public counters (see StallTracker.SpreaderReason) </summary>
static class SprReason
{
    public const string Idle = "idle", Down = "down", ShiftHold = "shift-dozer-hold", NoRoom = "no-room-here", Travel = "travel", Partial = "partial-room",
        AtCapacity = "dumping-at-capacity", Dumping = "dumping", Waiting = "waiting-batch";
}

/// <summary> one stall: an excavator stopped by the interlock, or a spreader whose buffer is full </summary>
sealed class StallEvent
{
    public string Kind = "", Machine = "", Spreader = "";
    public double T0, T1, X, Y;
    public int Station = -1;
    public double BenchDist = double.NaN, BenchLength = double.NaN;
    public string ReasonAtStart = "", ChainAtStart = "", BeltFill = "", Pending = "";
    public double RoomTipLoose = double.NaN, RoomBenchLoose = double.NaN;
    public readonly Dictionary<string, double> ReasonSeconds = new Dictionary<string, double>();
    public double Seconds => T1 - T0;
    public string Dominant => ReasonSeconds.Count == 0 ? ReasonAtStart : ReasonSeconds.OrderByDescending(kv => kv.Value).ThenBy(kv => kv.Key, StringComparer.Ordinal).First().Key;
}

static class StallClassifier
{
    /// <summary> immediate reason the belt in front of <paramref name="startHop"/> is full: a code (first token) and the chain walked, eg "spreader:no-room-here@Absetzer_1 | face>link>bridge" </summary>
    public static (string code, string chain) Classify(IReadOnlyDictionary<string, BeltHop> hops, string startHop, string ownSpreader, IReadOnlyDictionary<string, string> spreaderReason)
    {
        var path = new List<string>();
        string cur = startHop;
        string hol = null;
        for (int guard = 0; guard < 12 && cur != null && hops.TryGetValue(cur, out var h); ++guard) {
            path.Add(h.Name);
            if (!h.Full && !h.HeadHeld) return (path.Count == 1 ? "not-full" : "transient", string.Join(">", path));
            if (!h.HeadHeld) return (Prefix(hol) + (path.Count == 1 ? "belt-admission" : "belt-admission-downstream"), string.Join(">", path));   // the belt runs at capacity, nothing holds its head
            switch (h.HeadKind) {
                case "Spreader":
                    string r = spreaderReason != null && spreaderReason.TryGetValue(h.Spreader, out var rr) ? rr : "unknown";
                    return (Prefix(hol) + "spreader:" + r + "@" + h.Spreader, string.Join(">", path));
                case "CoalBunker":
                    return (Prefix(hol) + "bunker-full", string.Join(">", path));
                case "Bandverteiler": {
                    var nexts = h.Next.Where(hops.ContainsKey).Select(n => hops[n]).ToList();
                    var full = nexts.Where(n => n.Full && (h.HeadClass == 3) == n.CoalBranch).ToList();
                    if (full.Count == 0) full = nexts.Where(n => n.Full).ToList();
                    if (full.Count == 0) return (Prefix(hol) + "distributor-held-no-full-outlet", string.Join(">", path));
                    var target = full.OrderBy(n => n.Name, StringComparer.Ordinal).First();
                    // head-of-line: the head packet waits for a full outlet that is not the one this machine's material is meant for, and that one has room
                    if (hol == null && !target.CoalBranch && !string.IsNullOrEmpty(ownSpreader) && target.Spreader != ownSpreader
                        && nexts.Any(n => n.Spreader == ownSpreader && !n.Full)) hol = target.Spreader;
                    cur = target.Name;
                    continue;
                }
                default: {
                    var full = h.Next.Where(hops.ContainsKey).Select(n => hops[n]).Where(n => n.Full || n.HeadHeld).ToList();
                    if (full.Count == 0) return (Prefix(hol) + "transfer-held-no-full-next", string.Join(">", path));
                    cur = full.OrderBy(n => n.Name, StringComparer.Ordinal).First().Name;
                    continue;
                }
            }
        }
        return (Prefix(hol) + "unresolved", string.Join(">", path));
    }

    static string Prefix(string hol) => hol == null ? "" : "distributor-head-of-line(" + hol + ")/";

    /// <summary> the census group of a code: the part a fix would target (spreader id and the head-of-line prefix's target dropped) </summary>
    public static string Group(string code)
    {
        if (string.IsNullOrEmpty(code)) return "";
        string c = code;
        bool hol = c.StartsWith("distributor-head-of-line(", StringComparison.Ordinal);
        if (hol) c = c.Substring(c.IndexOf('/') + 1);
        int at = c.IndexOf('@');
        if (at >= 0) c = c.Substring(0, at);
        return hol ? "head-of-line>" + c : c;
    }
}

/// <summary> follows every machine frame by frame and cuts the stalls into events (an event ends after <see cref="CloseAfterS"/> without the stall) </summary>
sealed class StallTracker
{
    public const double CloseAfterS = 60.0;
    public readonly List<StallEvent> Events = new List<StallEvent>();
    /// <summary> spreader frame reasons summed between two snapshots (for the spreader time series) </summary>
    public readonly Dictionary<string, Dictionary<string, double>> SprReasonSince = new Dictionary<string, Dictionary<string, double>>();
    readonly Dictionary<string, StallEvent> _open = new Dictionary<string, StallEvent>();
    readonly Dictionary<string, double> _lastStalled = new Dictionary<string, double>();
    readonly Dictionary<string, (double placed, double returned, double noRoom)> _prev = new Dictionary<string, (double, double, double)>();
    readonly Dictionary<string, (double t, double room)> _benchRoomCache = new Dictionary<string, (double, double)>();
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    /// <summary> travel per machine: metres moved (spreader: along its belt; excavator: stand position) and seconds spent travelling (spreader state AdvancingAlongBelt, excavator phase Advancing or Positioning) </summary>
    public readonly Dictionary<string, (double metres, double seconds)> Travel = new Dictionary<string, (double, double)>();
    readonly Dictionary<string, Vector2> _lastPos = new Dictionary<string, Vector2>();
    readonly Dictionary<string, double> _lastBsw = new Dictionary<string, double>();

    void AddTravel(string id, double m, double s)
    {
        Travel.TryGetValue(id, out var v); Travel[id] = (v.metres + m, v.seconds + s);
    }

    public static Dictionary<string, BeltHop> Hops(ConveyorNetwork net)
    {
        var d = new Dictionary<string, BeltHop>();
        foreach (var s in net.Segments) {
            if (s.From == s.To) continue;   // the dump bench rail, not a transfer
            string sp = s.To.Kind == ConveyorNodeKind.Spreader ? s.To.Id : "";
            if (s.From == net.Bandverteiler) foreach (var kv in net.BswBySpreaderId) if (kv.Value == s.To) sp = kv.Key;
            var h = new BeltHop {
                Name = s.Name, HeadKind = s.To.Kind.ToString(), Spreader = sp, CoalBranch = s.IsCoalBranch, Full = s.IsBufferFull,
                HeadHeld = s.Packets.Count > 0 && s.Packets[0].DistanceM >= s.LengthM - 1e-6, HeadClass = s.Packets.Count > 0 ? s.Packets[0].MaterialClass : -1 };
            foreach (var n in net.Segments) if (n.From == s.To && n.From != n.To) h.Next.Add(n.Name);
            d[s.Name] = h;
        }
        return d;
    }

    /// <summary> what the spreader did in the frame that just ran, from the change of its public counters </summary>
    string SpreaderReason(string id, SpreaderAgent a)
    {
        _prev.TryGetValue(id, out var p);
        double dPlaced = a.PlacedLooseM3 - p.placed, dRet = a.ReturnedLooseM3 - p.returned, dNoRoom = a.NoRoomStreakSeconds - p.noRoom;
        _prev[id] = (a.PlacedLooseM3, a.ReturnedLooseM3, a.NoRoomStreakSeconds);
        if (a.Availability != null && !a.Availability.IsUp) return SprReason.Down;
        if (a.DozerHoldSeconds > 0.0) return SprReason.ShiftHold;
        if (a.PendingBankM3 <= 0.01) return SprReason.Idle;
        if (dNoRoom > 0.0) return SprReason.NoRoom;
        if (dRet > 1e-6) return SprReason.Partial;
        if (dPlaced > 1e-6) return a.CanReceive ? SprReason.Dumping : SprReason.AtCapacity;
        return a.State == SpreaderState.AdvancingAlongBelt ? SprReason.Travel : SprReason.Waiting;
    }

    public void Step(double t, double dt, AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net)
    {
        var reasons = new Dictionary<string, string>();
        foreach (var (sid, _, a, _) in coord.Spreaders) {
            // a track shift moves the bench, not the spreader along it: only the travel along the belt is counted (a jump over 30 m in one frame is a shift)
            double dBsw = _lastBsw.TryGetValue(sid, out double lb) ? Math.Abs(a.BswDistanceM - lb) : 0.0;
            _lastBsw[sid] = a.BswDistanceM;
            AddTravel(sid, dBsw < 30.0 ? dBsw : 0.0, a.State == SpreaderState.AdvancingAlongBelt ? dt : 0.0);
            string r = SpreaderReason(sid, a);
            reasons[sid] = r;
            if (!SprReasonSince.TryGetValue(sid, out var acc)) SprReasonSince[sid] = acc = new Dictionary<string, double>();
            acc.TryGetValue(r, out double v); acc[r] = v + dt;
        }
        Dictionary<string, BeltHop> hops = null;
        foreach (var e in coord.Excavators) {
            double dPos = _lastPos.TryGetValue(e.Id, out var lp) ? Vector2.Distance(lp, e.Pos) : 0.0;
            _lastPos[e.Id] = e.Pos;
            AddTravel(e.Id, dPos, e.Phase == ExcavatorPhase.Advancing || e.Phase == ExcavatorPhase.Positioning ? dt : 0.0);
            string key = "exc:" + e.Id;
            if (e.IsBlockedDownstream) {
                hops ??= Hops(net);
                var face = net.ResolveFaceSegment(e.Id);
                var (code, chain) = face == null ? ("no-face-belt", "") : StallClassifier.Classify(hops, face.Name, e.AssignedSpreaderId, reasons);
                if (!_open.TryGetValue(key, out var ev)) {
                    ev = new StallEvent { Kind = "excavator-blocked", Machine = e.Id, Spreader = e.AssignedSpreaderId ?? "", T0 = t - dt, X = e.Pos.X, Y = e.Pos.Y, Station = e.StationIndex,
                        ReasonAtStart = code, ChainAtStart = chain, BeltFill = BeltFill(net) };
                    var sp = coord.Spreaders.FirstOrDefault(s => s.id == e.AssignedSpreaderId);
                    if (sp.agent != null) Describe(ev, t, sp.id, sp.agent, sp.dumpBench, store, coord);
                    _open[key] = ev; Events.Add(ev);
                }
                ev.T1 = t; ev.ReasonSeconds.TryGetValue(code, out double s); ev.ReasonSeconds[code] = s + dt;
                _lastStalled[key] = t;
            } else Close(key, t);
        }
        foreach (var (sid, _, a, bench) in coord.Spreaders) {
            string key = "spr:" + sid;
            if (!a.CanReceive) {
                if (!_open.TryGetValue(key, out var ev)) {
                    ev = new StallEvent { Kind = "spreader-full", Machine = sid, Spreader = sid, T0 = t - dt, X = a.Pos.X, Y = a.Pos.Y, ReasonAtStart = reasons[sid], ChainAtStart = a.State.ToString(), BeltFill = BeltFill(net) };
                    Describe(ev, t, sid, a, bench, store, coord);
                    _open[key] = ev; Events.Add(ev);
                }
                ev.T1 = t; ev.ReasonSeconds.TryGetValue(reasons[sid], out double s); ev.ReasonSeconds[reasons[sid]] = s + dt;
                _lastStalled[key] = t;
            } else Close(key, t);
        }
    }

    readonly StringBuilder _series = new StringBuilder("t_h,spreader,x,y,bench_dist_m,bench_len_m,dir,state,mode,pending_m3,placed_loose_m3,travel_m,travel_h,shifts,room_tip_loose_m3,room_ahead_loose_m3,frame_reasons_s\n");

    /// <summary> one row per spreader of the time series (trace-spreaders.csv); <paramref name="measureAhead"/>: also the room ahead (costly) </summary>
    public void SampleSpreaders(double t, AutoMineCoordinator coord, DgmTileStore store, bool measureAhead)
    {
        foreach (var (sid, _, a, bench) in coord.Spreaders) {
            Travel.TryGetValue(sid, out var tv);
            SprReasonSince.TryGetValue(sid, out var acc);
            _series.Append(string.Join(",", (t / 3600).ToString("F3", Inv), sid, a.Pos.X.ToString("F1", Inv), a.Pos.Y.ToString("F1", Inv), a.BswDistanceM.ToString("F1", Inv), bench.LengthM.ToString("F1", Inv),
                a.TravelDirection, a.State, a.Mode, a.PendingBankM3.ToString("F0", Inv), a.PlacedLooseM3.ToString("F0", Inv), tv.metres.ToString("F1", Inv), (tv.seconds / 3600).ToString("F3", Inv),
                coord.GetSpreaderShiftCount(sid), TipRoom(store, a).ToString("F0", Inv), measureAhead ? RoomAhead(store, a, bench).ToString("F0", Inv) : "",
                "\"" + (acc == null ? "" : string.Join(";", acc.OrderByDescending(kv => kv.Value).Select(kv => kv.Key + "=" + kv.Value.ToString("F0", Inv)))) + "\"")).Append('\n');
            acc?.Clear();
        }
    }

    void Close(string key, double t)
    {
        if (_open.TryGetValue(key, out var ev) && t - _lastStalled[key] >= CloseAfterS) _open.Remove(key);
    }

    void Describe(StallEvent ev, double t, string sid, SpreaderAgent a, ConveyorSegment bench, DgmTileStore store, AutoMineCoordinator coord)
    {
        ev.BenchDist = a.BswDistanceM; ev.BenchLength = bench.LengthM;
        ev.RoomTipLoose = TipRoom(store, a);
        // the whole-bench room is the costly part: measured at most every 10 simulated minutes per spreader
        if (!_benchRoomCache.TryGetValue(sid, out var c) || t - c.t > 600.0) {
            c = (t, LigniteTrace.DumpRoom(store, bench.Points, a.DumpToRight, a.Mode == DumpMode.Hochschuettung));
            _benchRoomCache[sid] = c;
        }
        ev.RoomBenchLoose = c.room;
        ev.Pending = string.Format(Inv, "pending {0:F0}/{1:F0} m3; state {2}; dir {3}; loose since shift {4:F0}; stuck streak {5:F0} s (shift at {6:F0}); dozer hold {7:F0} s; shifts {8}",
            a.PendingBankM3, a.BufferBankM3, a.State, a.TravelDirection, a.LooseSinceShiftM3, a.NoRoomStreakSeconds, SpreaderAgent.StuckShiftAfterSeconds, a.DozerHoldSeconds, coord.GetSpreaderShiftCount(sid));
    }

    /// <summary> fill room (loose m3) within 25 m of the discharge tip: cells below the bench target (planum, plus the lift of a high dump) on a 5 m grid </summary>
    public static double TipRoom(DgmTileStore store, SpreaderAgent a)
    {
        var tip = a.DischargeTip;
        double target = a.BenchPlanumZ + (a.Mode == DumpMode.Hochschuettung ? a.TargetLiftM : 0.0), room = 0;
        for (float dx = -25f; dx <= 25f; dx += 5f) for (float dy = -25f; dy <= 25f; dy += 5f) {
            if (dx * dx + dy * dy > 625f) continue;
            double x = Math.Clamp(tip.X + dx, 2.0, store.WidthMetres - 2.0), y = Math.Clamp(tip.Y + dy, 2.0, store.HeightMetres - 2.0);
            double z = store.SampleHeight(x, y);
            if (z < target) room += (target - z) * 25.0;
        }
        return room;
    }

    /// <summary> room (loose m3) on the rest of the bench in the travel direction, from the current stand to the bench end </summary>
    public static double RoomAhead(DgmTileStore store, SpreaderAgent a, ConveyorSegment bench)
    {
        double d0 = a.BswDistanceM, d1 = a.TravelDirection >= 0 ? bench.LengthM : 0.0;
        if (Math.Abs(d1 - d0) < 40.0) return 0.0;
        var line = new List<Vector2> { bench.SamplePointAt(d0), bench.SamplePointAt(d1) };
        return LigniteTrace.DumpRoom(store, line, a.TravelDirection >= 0 ? a.DumpToRight : !a.DumpToRight, a.Mode == DumpMode.Hochschuettung);
    }

    static string BeltFill(ConveyorNetwork net) => string.Join(" ", net.Segments.Where(s => s.From != s.To)
        .Select(s => string.Format(Inv, "{0}={1:F0}/{2:F0}{3}", s.Name, s.QueueBankM3 + s.LoadBankM3, s.BufferBankM3, s.Packets.Count > 0 && s.Packets[0].DistanceM >= s.LengthM - 1e-6 ? "H" : "")));

    public void Write(string dir)
    {
        string F(double v) => double.IsNaN(v) ? "" : v.ToString("F1", Inv);
        string Q(string s) => "\"" + (s ?? "").Replace('"', '\'') + "\"";
        var sb = new StringBuilder("kind,machine,spreader,t0_h,t1_h,seconds,x,y,station,bench_dist_m,bench_len_m,reason_at_start,dominant_reason,reason_seconds,room_tip_loose_m3,room_bench_loose_m3,pending_actions,chain_at_start,belt_fill_at_start\n");
        foreach (var e in Events.OrderBy(e => e.T0))
            sb.Append(string.Join(",", e.Kind, e.Machine, e.Spreader, (e.T0 / 3600).ToString("F4", Inv), (e.T1 / 3600).ToString("F4", Inv), F(e.Seconds), F(e.X), F(e.Y), e.Station,
                F(e.BenchDist), F(e.BenchLength), Q(e.ReasonAtStart), Q(e.Dominant), Q(string.Join(";", e.ReasonSeconds.OrderByDescending(kv => kv.Value).Select(kv => kv.Key + "=" + kv.Value.ToString("F0", Inv)))),
                F(e.RoomTipLoose), F(e.RoomBenchLoose), Q(e.Pending), Q(e.ChainAtStart), Q(e.BeltFill))).Append('\n');
        File.WriteAllText(Path.Combine(dir, "trace-stalls.csv"), sb.ToString());
        File.WriteAllText(Path.Combine(dir, "trace-spreaders.csv"), _series.ToString());
    }

    /// <summary> the census: stall seconds per kind and reason group, from the per-frame reason seconds (not only the reason at the start) </summary>
    public string Census()
    {
        var sb = new StringBuilder();
        sb.AppendLine("## Belt-full stall census\n");
        sb.AppendLine("Seconds of each stall are split by the reason seen in each frame (trace-stalls.csv has every event). Groups drop the spreader id.\n");
        foreach (var kind in Events.Select(e => e.Kind).Distinct().OrderBy(k => k, StringComparer.Ordinal)) {
            var ev = Events.Where(e => e.Kind == kind).ToList();
            sb.AppendLine($"### {kind}: {ev.Count} events, {ev.Sum(e => e.Seconds) / 3600:F2} h\n");
            sb.AppendLine("| reason group | hours | share | events (dominant) | machines |\n|---|---:|---:|---:|---|");
            var groups = new Dictionary<string, double>();
            foreach (var e in ev) foreach (var kv in e.ReasonSeconds) { string g = StallClassifier.Group(kv.Key); groups.TryGetValue(g, out double v); groups[g] = v + kv.Value; }
            double total = Math.Max(1e-9, groups.Values.Sum());
            foreach (var g in groups.OrderByDescending(kv => kv.Value))
                sb.AppendLine(string.Format(Inv, "| {0} | {1:F2} | {2:F0} % | {3} | {4} |", g.Key, g.Value / 3600, 100 * g.Value / total,
                    ev.Count(e => StallClassifier.Group(e.Dominant) == g.Key), string.Join(", ", ev.Where(e => e.ReasonSeconds.Keys.Any(k => StallClassifier.Group(k) == g.Key)).Select(e => e.Machine).Distinct().OrderBy(m => m, StringComparer.Ordinal))));
            sb.AppendLine();
        }
        if (Events.Count == 0) sb.AppendLine("(no stalls)\n");
        sb.AppendLine("## Travel per machine\n");
        sb.AppendLine("| machine | travel m | travel h |\n|---|---:|---:|");
        foreach (var kv in Travel.OrderBy(kv => kv.Key, StringComparer.Ordinal)) sb.AppendLine(string.Format(Inv, "| {0} | {1:F0} | {2:F2} |", kv.Key, kv.Value.metres, kv.Value.seconds / 3600));
        return sb.ToString();
    }
}
