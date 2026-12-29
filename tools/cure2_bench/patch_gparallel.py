#!/usr/bin/env python3
"""Minimal, gated per-thread busy-time logger for core/gParallel.cs (Cure 2 benchmark only).

Activated solely when env var G3_LOG_LOOP_THREADS=1.
Overhead per parallel loop: 2 Stopwatch.GetTimestamp() calls + 1 Interlocked.Increment per participant
and 1 integer add per chunk. Emits [LOOP] lines for loops with wall time >= 50 ms.
"""
import hashlib
import sys
from pathlib import Path


def replace_once(text: str, old: str, new: str, label: str) -> str:
    if old not in text:
        raise RuntimeError(f"Pattern not found: {label}")
    if text.count(old) != 1:
        raise RuntimeError(f"Pattern matched multiple times: {label}")
    return text.replace(old, new, 1)


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: patch_gparallel.py <path-to-gParallel.cs>")
    p = Path(sys.argv[1])
    raw = p.read_bytes()
    crlf = b"\r\n" in raw
    s = raw.decode("utf-8").replace("\r\n", "\n")

    # 1. Add diagnostic fields + LogBegin/LogEnterSlot/LogReport to CallerFirstLoop.
    old_loop_fields = "            public int Active, Closed, Queued, MaxHelpers;\n            public volatile bool Stop;"
    new_loop_fields = """            public int Active, Closed, Queued, MaxHelpers;
            public volatile bool Stop;
            static readonly bool LogLoopThreads = Environment.GetEnvironmentVariable("G3_LOG_LOOP_THREADS") == "1";
            public string LogKind;
            public int LogHeavy, LogNextSlot;
            public long LogStartTicks;
            public long[] LogBusyTicks, LogEndTicks;
            public int[] LogItems;
            public void LogBegin(string kind, int heavy)
            {
                if (!LogLoopThreads) return;
                LogKind = kind;
                LogHeavy = heavy;
                LogStartTicks = System.Diagnostics.Stopwatch.GetTimestamp();
                LogBusyTicks = new long[32];
                LogEndTicks = new long[32];
                LogItems = new int[32];
            }
            public int LogEnterSlot()
            {
                if (!LogLoopThreads) return -1;
                int s = Interlocked.Increment(ref LogNextSlot) - 1;
                return (uint)s < 32u ? s : -1;
            }
            public void LogReport()
            {
                if (!LogLoopThreads || LogBusyTicks == null) return;
                long now = System.Diagnostics.Stopwatch.GetTimestamp();
                double freq = System.Diagnostics.Stopwatch.Frequency;
                double wallMs = (now - LogStartTicks) * 1000.0 / freq;
                if (wallMs < 50.0) return;
                int used = Math.Min(32, Volatile.Read(ref LogNextSlot));
                if (used <= 0) return;
                double sumBusy = 0, maxBusy = 0;
                var busyParts = new string[used];
                var itemParts = new string[used];
                var idleParts = new string[used];
                for (int i = 0; i < used; ++i) {
                    double b = LogBusyTicks[i] * 1000.0 / freq;
                    double idle = LogEndTicks[i] > 0 ? Math.Max(0.0, (now - LogEndTicks[i]) * 1000.0 / freq) : 0.0;
                    sumBusy += b;
                    if (b > maxBusy) maxBusy = b;
                    busyParts[i] = b.ToString("F1", System.Globalization.CultureInfo.InvariantCulture);
                    itemParts[i] = LogItems[i].ToString(System.Globalization.CultureInfo.InvariantCulture);
                    idleParts[i] = idle.ToString("F1", System.Globalization.CultureInfo.InvariantCulture);
                }
                double meanBusy = sumBusy / used;
                double maxOverMean = meanBusy > 0 ? maxBusy / meanBusy : 1.0;
                double util = wallMs > 0 ? sumBusy / (wallMs * Math.Max(1, Parts)) * 100.0 : 0.0;
                Console.WriteLine(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "[LOOP] kind={0} count={1} heavy={2} parts={3} workers={4} wall={5:F1}ms sum_busy={6:F1}ms util={7:F1}% max_over_mean={8:F2} busy_ms=[{9}] items=[{10}] tail_idle_ms=[{11}]",
                    LogKind ?? "?", Count, LogHeavy, Parts, used, wallMs, sumBusy, util, maxOverMean,
                    string.Join(",", busyParts), string.Join(",", itemParts), string.Join(",", idleParts)));
            }"""
    s = replace_once(s, old_loop_fields, new_loop_fields, "CallerFirstLoop fields")

    # 2. Call LogReport() in Close() right after workers finish.
    old_close = """                if (Volatile.Read(ref Active) != 0)
                    Idle.Wait();
                if (Errors != null)"""
    new_close = """                if (Volatile.Read(ref Active) != 0)
                    Idle.Wait();
                LogReport();
                if (Errors != null)"""
    s = replace_once(s, old_close, new_close, "CallerFirstLoop.Close")

    # 3. Instrument CallerFirstRange.Run().
    old_range_run = """            // a participant: chunks until none is left or an item failed
            public void Run()
            {
                try {
                    int i0, i1;
                    while (!Stop && Take(out i0, out i1)) {
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i);
                    }
                } catch (Exception e) {
                    Fail(e);
                }
            }"""
    new_range_run = """            // a participant: chunks until none is left or an item failed
            public void Run()
            {
                int slot = LogEnterSlot();
                long t0 = slot >= 0 ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                int done = 0;
                try {
                    int i0, i1;
                    while (!Stop && Take(out i0, out i1)) {
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i);
                        done += i1 - i0;
                    }
                } catch (Exception e) {
                    Fail(e);
                } finally {
                    if (slot >= 0) {
                        long t1 = System.Diagnostics.Stopwatch.GetTimestamp();
                        LogBusyTicks[slot] = t1 - t0;
                        LogEndTicks[slot] = t1;
                        LogItems[slot] = done;
                    }
                }
            }"""
    s = replace_once(s, old_range_run, new_range_run, "CallerFirstRange.Run")

    # 4. Instrument CallerFirstRange<TLocal>.Run().
    old_rangeloc_run = """            // a participant: its own local, made when it takes its first chunk
            public void Run()
            {
                try {
                    bool haveLocal = false;
                    TLocal local = default(TLocal);
                    int i0, i1;
                    while (!Stop && Take(out i0, out i1)) {
                        if (!haveLocal) {
                            local = LocalInit();
                            haveLocal = true;
                        }
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i, local);
                    }
                } catch (Exception e) {
                    Fail(e);
                }
            }"""
    new_rangeloc_run = """            // a participant: its own local, made when it takes its first chunk
            public void Run()
            {
                int slot = LogEnterSlot();
                long t0 = slot >= 0 ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                int done = 0;
                try {
                    bool haveLocal = false;
                    TLocal local = default(TLocal);
                    int i0, i1;
                    while (!Stop && Take(out i0, out i1)) {
                        if (!haveLocal) {
                            local = LocalInit();
                            haveLocal = true;
                        }
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i, local);
                        done += i1 - i0;
                    }
                } catch (Exception e) {
                    Fail(e);
                } finally {
                    if (slot >= 0) {
                        long t1 = System.Diagnostics.Stopwatch.GetTimestamp();
                        LogBusyTicks[slot] = t1 - t0;
                        LogEndTicks[slot] = t1;
                        LogItems[slot] = done;
                    }
                }
            }"""
    s = replace_once(s, old_rangeloc_run, new_rangeloc_run, "CallerFirstRange<TLocal>.Run")

    # 5. Instrument CallerFirstCappedRange.Run().
    old_capped_run = """                    int i0, i1;
                    while (!Stop && TakeCapped(out i0, out i1)) {
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i);
                    }
                } catch (Exception e) {
                    Fail(e);
                }"""
    new_capped_run = """                    int slot = LogEnterSlot();
                    long t0 = slot >= 0 ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                    int done = 0;
                    try {
                        int i0, i1;
                        while (!Stop && TakeCapped(out i0, out i1)) {
                            for (int i = i0; i < i1 && !Stop; ++i)
                                Body(From + i);
                            done += i1 - i0;
                        }
                    } finally {
                        if (slot >= 0) {
                            long t1 = System.Diagnostics.Stopwatch.GetTimestamp();
                            LogBusyTicks[slot] = t1 - t0;
                            LogEndTicks[slot] = t1;
                            LogItems[slot] = done;
                        }
                    }
                } catch (Exception e) {
                    Fail(e);
                }"""
    s = replace_once(s, old_capped_run, new_capped_run, "CallerFirstCappedRange.Run")

    # 6. Call LogBegin in caller_first_range / caller_first_range_count.
    s = replace_once(s,
        "            loop.Start(n, loop.HelpCallback);\n            loop.Run();\n            loop.Close();\n        }\n\n        /// <summary> body(i, local)",
        "            loop.LogBegin(\"Range\", 0);\n            loop.Start(n, loop.HelpCallback);\n            loop.Run();\n            loop.Close();\n        }\n\n        /// <summary> body(i, local)",
        "caller_first_range LogBegin")
    s = replace_once(s,
        "            var loop = new CallerFirstRange<TLocal>() { From = from, LocalInit = localInit, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.Start(n, loop.HelpCallback);",
        "            var loop = new CallerFirstRange<TLocal>() { From = from, LocalInit = localInit, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.LogBegin(\"RangeLocal\", 0);\n            loop.Start(n, loop.HelpCallback);",
        "caller_first_range<TLocal> LogBegin")
    s = replace_once(s,
        "            var loop = new CallerFirstCappedRange() { From = from, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.StartRange(count, loop.HelpCallback, maxChunk);",
        "            var loop = new CallerFirstCappedRange() { From = from, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.LogBegin(maxChunk == 1 ? \"LargestFirst\" : \"Capped\" + maxChunk, 0);\n            loop.StartRange(count, loop.HelpCallback, maxChunk);",
        "caller_first_range_count LogBegin")

    # 6b. Optional: instrument CallerFirstCappedRange<TLocal> (present in test/4570-cure2-four-runs).
    if "CallerFirstCappedRange<TLocal>" in s:
        s = replace_once(s,
            """                try {
                    bool haveLocal = false;
                    TLocal local = default(TLocal);
                    int i0, i1;
                    while (!Stop && TakeCapped(out i0, out i1)) {
                        if (!haveLocal) {
                            local = LocalInit();
                            haveLocal = true;
                        }
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i, local);
                    }
                } catch (Exception e) {
                    Fail(e);
                }""",
            """                int slot = LogEnterSlot();
                long t0 = slot >= 0 ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                int done = 0;
                try {
                    bool haveLocal = false;
                    TLocal local = default(TLocal);
                    int i0, i1;
                    while (!Stop && TakeCapped(out i0, out i1)) {
                        if (!haveLocal) {
                            local = LocalInit();
                            haveLocal = true;
                        }
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(From + i, local);
                        done += i1 - i0;
                    }
                } catch (Exception e) {
                    Fail(e);
                } finally {
                    if (slot >= 0) {
                        long t1 = System.Diagnostics.Stopwatch.GetTimestamp();
                        LogBusyTicks[slot] = t1 - t0;
                        LogEndTicks[slot] = t1;
                        LogItems[slot] = done;
                    }
                }""",
            "CallerFirstCappedRange<TLocal>.Run")
        s = replace_once(s,
            "            var loop = new CallerFirstCappedRange<TLocal>() { From = from, LocalInit = localInit, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.StartRange(count, loop.HelpCallback, maxChunk);",
            "            var loop = new CallerFirstCappedRange<TLocal>() { From = from, LocalInit = localInit, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.LogBegin(maxChunk == 1 ? \"LargestFirstLocal\" : \"CappedLocal\" + maxChunk, 0);\n            loop.StartRange(count, loop.HelpCallback, maxChunk);",
            "caller_first_range_count<TLocal> LogBegin")

    # 7. Optional: instrument CallerFirstHeavyFirstRange / <TLocal> (present in Cure 2 only).
    if "CallerFirstHeavyFirstRange" in s:
        s = replace_once(s,
            """                try {
                    int i0, i1;
                    while (!Stop && TakeHeavyFirst(out i0, out i1)) {
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(i);
                    }
                } catch (Exception e) {
                    Fail(e);
                }""",
            """                int slot = LogEnterSlot();
                long t0 = slot >= 0 ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                int done = 0;
                try {
                    int i0, i1;
                    while (!Stop && TakeHeavyFirst(out i0, out i1)) {
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(i);
                        done += i1 - i0;
                    }
                } catch (Exception e) {
                    Fail(e);
                } finally {
                    if (slot >= 0) {
                        long t1 = System.Diagnostics.Stopwatch.GetTimestamp();
                        LogBusyTicks[slot] = t1 - t0;
                        LogEndTicks[slot] = t1;
                        LogItems[slot] = done;
                    }
                }""",
            "CallerFirstHeavyFirstRange.Run")
        s = replace_once(s,
            """                try {
                    bool haveLocal = false;
                    TLocal local = default(TLocal);
                    int i0, i1;
                    while (!Stop && TakeHeavyFirst(out i0, out i1)) {
                        if (!haveLocal) {
                            local = LocalInit();
                            haveLocal = true;
                        }
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(i, local);
                    }
                } catch (Exception e) {
                    Fail(e);
                }""",
            """                int slot = LogEnterSlot();
                long t0 = slot >= 0 ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
                int done = 0;
                try {
                    bool haveLocal = false;
                    TLocal local = default(TLocal);
                    int i0, i1;
                    while (!Stop && TakeHeavyFirst(out i0, out i1)) {
                        if (!haveLocal) {
                            local = LocalInit();
                            haveLocal = true;
                        }
                        for (int i = i0; i < i1 && !Stop; ++i)
                            Body(i, local);
                        done += i1 - i0;
                    }
                } catch (Exception e) {
                    Fail(e);
                } finally {
                    if (slot >= 0) {
                        long t1 = System.Diagnostics.Stopwatch.GetTimestamp();
                        LogBusyTicks[slot] = t1 - t0;
                        LogEndTicks[slot] = t1;
                        LogItems[slot] = done;
                    }
                }""",
            "CallerFirstHeavyFirstRange<TLocal>.Run")
        s = replace_once(s,
            "            var loop = new CallerFirstHeavyFirstRange() { HeavyCount = heavyCount, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.Start(count, loop.HelpCallback);",
            "            var loop = new CallerFirstHeavyFirstRange() { HeavyCount = heavyCount, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.LogBegin(\"HeavyFirst\", heavyCount);\n            loop.Start(count, loop.HelpCallback);",
            "caller_first_heavy_range LogBegin")
        s = replace_once(s,
            "            var loop = new CallerFirstHeavyFirstRange<TLocal>() { HeavyCount = heavyCount, LocalInit = localInit, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.Start(count, loop.HelpCallback);",
            "            var loop = new CallerFirstHeavyFirstRange<TLocal>() { HeavyCount = heavyCount, LocalInit = localInit, Body = body };\n            loop.HelpCallback = loop.Help;\n            loop.LogBegin(\"HeavyFirstLocal\", heavyCount);\n            loop.Start(count, loop.HelpCallback);",
            "caller_first_heavy_range<TLocal> LogBegin")

    out = s.replace("\n", "\r\n").encode("utf-8") if crlf else s.encode("utf-8")
    p.write_bytes(out)
    sha = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:16]
    print(f"Patched {p.name} OK (patch_script_sha256={sha})")


if __name__ == "__main__":
    main()
