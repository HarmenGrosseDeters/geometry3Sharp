// Probe of #1806 (never merged): what the questions "which polyhedron covers this point or line" cost, and a run that asks only the right ones
#pragma warning disable
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace g3
{
    internal static class CoverProbe
    {
        internal static int Mode;           // 0 off, 1 count and time, 2 record, 3 replay
        internal const int PtCalls = 0, PtHits = 1, PtPlanes = 2, PtLeft = 3, PtLeftPlanes = 4, PtTicks = 5, LnCalls = 6, LnHits = 7, LnPlanes = 8, LnLeft = 9, LnLeftPlanes = 10, LnTicks = 11,
            FacetTicks = 12, PairTicks = 13, CellTicks = 14, FilterTicks = 15, PtAskTicks = 16, CoreCreate = 17, CoreCull = 18, FindCells = 19, CoreAgree = 20, PairsAll = 21, PairsKept = 22, TrisAll = 23, TrisCore = 24, Missing = 25, N = 26;
        static readonly string[] names = { "pt", "pt_hits", "pt_planes", "pt_left", "pt_left_planes", "pt_find_ms", "ln", "ln_hits", "ln_planes", "ln_left", "ln_left_planes", "ln_interval_ms", "ln_facet_ms", "pair_ms", "cell_ms", "filter_ms", "pt_ask_ms",
            "core_create_ms", "core_cull_ms", "find_cells_ms", "core_agree_ms", "pairs_all", "pairs_kept", "tris_all", "tris_core", "missing" };
        [ThreadStatic] static long[] mine;
        static readonly List<long[]> all = new List<long[]>();
        internal static long[] Mine { get { if (mine == null) { mine = new long[N + 16]; lock (all) all.Add(mine); } return mine; } }
        internal static void Reset() { lock (all) foreach (long[] a in all) Array.Clear(a, 0, a.Length); }
        internal static Dictionary<string, object> Rows()
        {
            var d = new Dictionary<string, object>();
            for (int i = 0; i < N; ++i) {
                long s = 0; lock (all) foreach (long[] a in all) s += a[i];
                d[names[i]] = names[i].EndsWith("_ms") ? s * 1000 / Stopwatch.Frequency : s;
            }
            return d;
        }
        internal static long Now { get { return Mode == 1 ? Stopwatch.GetTimestamp() : 0; } }

        internal static Dictionary<string, object> Phases = new Dictionary<string, object>();
        internal struct LineKey : IEquatable<LineKey>
        {
            public ExactMeshArrangement.PointKey Lo, Hi; public int X, Y, Boolean; public bool Equals(LineKey o) { return X == o.X && Y == o.Y && Boolean == o.Boolean && Lo.Equals(o.Lo) && Hi.Equals(o.Hi); }
            public override bool Equals(object o) { return o is LineKey && Equals((LineKey)o); }
            public override int GetHashCode() { return Lo.GetHashCode() * 31 + Hi.GetHashCode() + X * 7919 + Y * 104729 + Boolean; }
        }
        internal struct PtKey : IEquatable<PtKey>
        {
            public ExactMeshArrangement.PointKey P; public int Boolean; public bool Equals(PtKey o) { return Boolean == o.Boolean && P.Equals(o.P); }
            public override bool Equals(object o) { return o is PtKey && Equals((PtKey)o); }
            public override int GetHashCode() { return P.GetHashCode() + Boolean; }
        }
        // (Boolean: the number of the arrangement within the offset)
        internal static int Arrangement;
        internal static ConcurrentDictionary<PtKey, int[]> Points = new ConcurrentDictionary<PtKey, int[]>();
        internal static ConcurrentDictionary<LineKey, int[]> Lines = new ConcurrentDictionary<LineKey, int[]>();
    }
}
