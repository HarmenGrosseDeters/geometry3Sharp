using System;
using System.Collections.Generic;
using g3;

namespace g3
{
    public sealed partial class PolyhedralGeodesicDistance
    {
        /// <summary>
        /// Opt-in (#3376): where a run would end DegenerateTriangles, WindowLimit or PartiallyReached, repeat it once on a copy of the mesh with short edges merged
        /// (<see cref="MergeShortEdges"/> at 1e-6 of the extent). If that run is Ok with an error bound of at most 1e-4 of the extent, its distances are
        /// returned and Status is Ok; <see cref="MergeShift"/> then is a number and tells the caller that they are approximate. Otherwise the
        /// result is that of a run without this option. A run that ends Ok is not repeated and gives the same bits as without it.
        ///
        /// The repeated distances were off by at most 2e-6 of the extent in the tests (GEODESICS.md, #3376); that is measured, not a bound, so MaxErrorBound is NaN.
        /// TracePath is not available after a repeated run (NotComputed). With this option a run whose windows pile up on few edges is given up early,
        /// often after a second instead of minutes (it might have ended Ok after all; no such case is known). Every Compute merges anew: for many sources call MergeShortEdges once and compute on the copy.
        /// </summary>
        public bool RetryWithShortEdgesMerged = false;

        /// <summary> not NaN: the distances of the last Compute come from the repeated run on the mesh with short edges merged (<see cref="RetryWithShortEdgesMerged"/>), whose surface lies within this distance of the mesh </summary>
        public double MergeShift { get; private set; } = double.NaN;

        internal const double RetryMergeLength = 1e-6;       // of the extent
        // a run is given up early (only with the option) when a new window is compared with more stored ones than this on average: finished runs
        // needed 3 to 12 on marching cubes meshes, one passed 100 on its way; those that ran for minutes passed 200 within seconds and reached 1300 (#3346)
        internal long VisitsPerWindowLimit { get; set; } = 200;      // (set by the tests)
        // (about half a second of work: a smaller run is not worth giving up, and some of those with more visits per window still finish)
        internal long MinVisitsToGiveUp { get; set; } = 10_000_000;
        // (of the extent) a repeated run with a larger error bound of its own is not returned: with a merge length of 1e-8 one was off by 2.4e-3, its bound 0.57
        internal double RetryBoundLimit { get; set; } = BoundLimit;
        bool limitVisits;

        PolyhedralGeodesicStatus RunWithRetry(IEnumerable<int> sourceVertices)
        {
            var src = sourceVertices == null ? new List<int>() : new List<int>(sourceVertices);
            PolyhedralGeodesicStatus status;
            limitVisits = true;
            try { status = Run(src); } finally { limitVisits = false; }
            if (status != PolyhedralGeodesicStatus.DegenerateTriangles && status != PolyhedralGeodesicStatus.WindowLimit && status != PolyhedralGeodesicStatus.PartiallyReached) return status;
            bool gaveUpEarly = status == PolyhedralGeodesicStatus.WindowLimit && Windows <= maxWindows;
            if (TryMerged(out bool cancelled)) return PolyhedralGeodesicStatus.Ok;
            if (cancelled) { ClearResults(); return PolyhedralGeodesicStatus.Cancelled; }
            if (!gaveUpEarly) return status;
            ClearResults();
            return Run(src);
        }

        void ClearResults()
        {
            for (int v = 0; v < Distance.Length; ++v) { Distance[v] = double.NaN; NearestSource[v] = -1; }
            Windows = 0; Merges = 0; UnreachedVertices = 0; FastClassifiedCount = 0; WindowVisits = 0;
        }

        bool TryMerged(out bool cancelled)
        {
            cancelled = false;
            double size = gs.MeshRepairMetrics.TriangleBounds(Mesh).MaxDim;
            DMesh3 copy = MergeShortEdges(Mesh, RetryMergeLength * size, out int[] map, out double shift);
            if (copy.TriangleCount == Mesh.TriangleCount && shift == 0) return false;      // nothing merged or flipped: the same run again
            var merged = new PolyhedralGeodesicDistance(copy) { MaxDistance = MaxDistance, MaxWindows = MaxWindows, CancelRequested = CancelRequested };
            var original = new Dictionary<int, int>();        // a source of the copy: the lowest source of this mesh merged into it
            foreach (int s in sources) if (!original.TryGetValue(map[s], out int o) || s < o) original[map[s]] = s;
            PolyhedralGeodesicStatus status = merged.Compute(original.Keys);
            cancelled = status == PolyhedralGeodesicStatus.Cancelled;
            if (status != PolyhedralGeodesicStatus.Ok || !(merged.MaxErrorBound <= RetryBoundLimit * size)) return false;
            ClearResults();
            foreach (int v in Mesh.VertexIndices()) {
                double d = merged.Distance[map[v]];
                if (double.IsNaN(d)) continue;
                d = Math.Max(d, StraightDistance(v));
                if (d > MaxDistance) continue;
                Distance[v] = d; NearestSource[v] = original[merged.NearestSource[map[v]]];
            }
            foreach (int s in sources) { Distance[s] = 0; NearestSource[s] = s; }
            Windows = merged.Windows; Merges = merged.Merges; WindowVisits = merged.WindowVisits; FastClassifiedCount = merged.FastClassifiedCount;
            MergeShift = shift; vrec = null;      // (no records of this mesh: TracePath says NotComputed)
            return true;
        }

        // the straight distance to the nearest source, which no distance is below (as Report; 0 for more sources than it tests)
        double StraightDistance(int v)
        {
            if (sources.Length > ChordSourceLimit) return 0;
            double d = double.PositiveInfinity;
            Vector3d p = InFrame(Mesh.GetVertex(v));
            foreach (int s in sources) d = Math.Min(d, (p - InFrame(Mesh.GetVertex(s))).Length);
            return Up(d);
        }
    }
}
