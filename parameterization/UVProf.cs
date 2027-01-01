// THROWAWAY (#4727 speed measurement): timers and trial switches, never merge
using System;
using System.Collections.Concurrent;
using System.Diagnostics;

namespace g3
{
    public static class UVProf
    {
        public static bool On = Environment.GetEnvironmentVariable("UVP") == "1";
        public static readonly ConcurrentDictionary<string, long> Ticks = new ConcurrentDictionary<string, long>();
        public static readonly ConcurrentDictionary<string, long> Calls = new ConcurrentDictionary<string, long>();
        [ThreadStatic] static string start, stage;
        [ThreadStatic] static long childTicks;

        public static void Reset() { Ticks.Clear(); Calls.Clear(); }
        static void add(string k, long t) { Ticks.AddOrUpdate(k, t, (_, o) => o + t); Calls.AddOrUpdate(k, 1, (_, o) => o + 1); }
        public static void Count(string k, long n = 1) { if (On) Calls.AddOrUpdate((start ?? "") + "#" + k, n, (_, o) => o + n); }

        public static string Start { get { return start; } }
        public static string CurrentStage { get { return stage; } }

        public struct Scope : IDisposable
        {
            internal string pStart, pStage, op;
            internal long t0, pChild;
            internal bool live, wall;
            public void Dispose()
            {
                if (!live) return;
                long t = Stopwatch.GetTimestamp() - t0;
                if (wall) add("wall|" + op, t);
                else add((start ?? "-") + "|" + (stage ?? "-") + "|" + op, t - childTicks);
                childTicks = pChild + t;
                start = pStart; stage = pStage;
            }
        }

        // exclusive time of an operation on this thread (nested operations are subtracted)
        public static Scope Op(string op)
        {
            if (!On) return default(Scope);
            var s = new Scope { live = true, op = op, pStart = start, pStage = stage, pChild = childTicks };
            childTicks = 0; s.t0 = Stopwatch.GetTimestamp();
            return s;
        }
        public static Scope In(string newStage, string newStart = null)
        {
            if (!On) return default(Scope);
            var s = new Scope { live = true, op = "self", pStart = start, pStage = stage, pChild = childTicks };
            stage = newStage; if (newStart != null) start = newStart;
            childTicks = 0; s.t0 = Stopwatch.GetTimestamp();
            return s;
        }
        // inclusive wall time (does not take part in the exclusive accounting)
        public static Wall WallOf(string name) { return new Wall { name = On ? name : null, t0 = On ? Stopwatch.GetTimestamp() : 0 }; }
        public struct Wall : IDisposable
        {
            internal string name; internal long t0;
            public void Dispose() { if (name != null) add("wall|" + name, Stopwatch.GetTimestamp() - t0); }
        }
    }
}
