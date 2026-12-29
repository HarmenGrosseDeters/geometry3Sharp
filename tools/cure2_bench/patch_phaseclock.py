#!/usr/bin/env python3
"""Patch math/PredicateStats.cs in a checked-out repo for par_scaling CPU+wall phase logging.

Only invoked during the par_scaling GitHub Actions job (not the A/B timing jobs).
"""
import sys
from pathlib import Path


def main():
    path = Path(sys.argv[1])
    src = path.read_text(encoding="utf-8")
    old = """    internal sealed class PhaseClock
    {
        readonly Stopwatch sw = Stopwatch.StartNew();
        readonly Dictionary<string, long> ms, bytes;
        long allocated = Allocated();

        public PhaseClock(Dictionary<string, long> ms, Dictionary<string, long> bytes)
        {
            this.ms = ms;
            this.bytes = bytes;
        }

        public void Lap(string name)
        {
            long a = Allocated();
            ms[name] = sw.ElapsedMilliseconds;
            bytes[name] = a - allocated;
            sw.Restart();
            allocated = a;
        }

        /// <summary> Lap in microseconds, stored as name + "_us" (the sub-steps of a phase run for less than a millisecond each) </summary>
        public void LapMicroseconds(string name)
        {
            ms[name + "_us"] = sw.ElapsedTicks * 1000000 / Stopwatch.Frequency;
            sw.Restart();
        }"""
    new = """    internal sealed class PhaseClock
    {
        static readonly Process SelfProc = Process.GetCurrentProcess();
        readonly Stopwatch sw = Stopwatch.StartNew();
        TimeSpan cpu0 = SelfProc.TotalProcessorTime;
        readonly Dictionary<string, long> ms, bytes;
        long allocated = Allocated();

        public PhaseClock(Dictionary<string, long> ms, Dictionary<string, long> bytes)
        {
            this.ms = ms;
            this.bytes = bytes;
        }

        public void Lap(string name)
        {
            long a = Allocated();
            long wallUs = sw.ElapsedTicks * 1000000 / Stopwatch.Frequency;
            long cpuUs = (long)((SelfProc.TotalProcessorTime - cpu0).Ticks / 10);
            ms[name] = sw.ElapsedMilliseconds;
            ms[name + "__wall_us"] = wallUs;
            ms[name + "__cpu_us"] = cpuUs;
            bytes[name] = a - allocated;
            sw.Restart();
            cpu0 = SelfProc.TotalProcessorTime;
            allocated = a;
        }

        /// <summary> Lap in microseconds, stored as name + "_us" (the sub-steps of a phase run for less than a millisecond each) </summary>
        public void LapMicroseconds(string name)
        {
            long wallUs = sw.ElapsedTicks * 1000000 / Stopwatch.Frequency;
            long cpuUs = (long)((SelfProc.TotalProcessorTime - cpu0).Ticks / 10);
            ms[name + "_us"] = wallUs;
            ms[name + "__wall_us"] = wallUs;
            ms[name + "__cpu_us"] = cpuUs;
            sw.Restart();
            cpu0 = SelfProc.TotalProcessorTime;
        }"""
    # Normalize CRLF if present
    crlf = "\r\n" in src
    norm = src.replace("\r\n", "\n")
    if old not in norm:
        raise RuntimeError(f"Expected PhaseClock block not found in {path}")
    out = norm.replace(old, new, 1)
    if crlf:
        out = out.replace("\n", "\r\n")
    path.write_text(out, encoding="utf-8")
    print(f"Patched PhaseClock OK: {path.name}")


if __name__ == "__main__":
    main()
