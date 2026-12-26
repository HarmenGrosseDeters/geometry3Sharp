// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    public sealed partial class PolyhedralGeodesicDistance
    {
        /// <summary>
        /// Where a run would end with DegenerateTriangles (narrow triangles, not those without area), WindowLimit or PartiallyReached, compute the distances a second time in about 106 bits and
        /// prove them: two bounds of every distance, with outward rounding, that do not depend on how it was computed. If they are within
        /// <see cref="ProvenTolerance"/> of the extent at every vertex the result is Ok and <see cref="Proven"/> is true; otherwise it is that of the first run. On by default, not tried above a million vertices; it needs about 8 kB of memory per vertex. A run
        /// that is Ok without it keeps its bits, unless it is slow around thin parts and pauses for the second attempt; on meshes with a triangle height of at most 1e-9 of the extent it is compared with the proven distances first, and replaced or refused where they contradict it; a run that could state no error within 1e-4 of the extent counts as DegenerateTriangles, on every mesh. The second attempt has a work limit (about 20 seconds, 44 measured on 490 000 vertices; less in proportion where <see cref="MaxWindows"/> is set).
        /// </summary>
        public bool SecondAttempt = true;

        /// <summary>
        /// the distances of the last Compute come from the second attempt (<see cref="SecondAttempt"/>). Each is the length of a path on the surface, rounded up, so never below the true distance, and at most <see cref="MaxErrorBound"/>
        /// above it: here that is a proven bound for the distances at vertices; for points in triangles see <see cref="TracePath(int, Vector3d)"/>. <see cref="TracePath(int)"/> gives that path
        /// </summary>
        public bool Proven { get; private set; }

        /// <summary> of the extent: a second attempt whose bounds are farther apart at some vertex is not returned </summary>
        public const double ProvenTolerance = 1e-6;

        // the work limit of the second attempt in steps (comparisons of intervals, then pairs of intervals in the check; about 0.1 us each): the largest real mesh measured
        // (27 000 vertices) needed 4400 per vertex. Small meshes of long thin triangles need far more per vertex (up to 52 000 on one with 890), so they get at least 50 million, about 4 s (#2659). With MaxWindows set, in proportion to it (the default of 256 windows per vertex is 8000 steps)
        internal long SecondWorkPerVertex { get; set; } = 8000;
        internal long SecondWorkLeast { get; set; } = 50000000;
        internal long SecondWorkMost { get; set; } = 200000000;
        internal int SecondMostVertices { get; set; } = 1000000;                // (fewer than 200 steps per vertex are left there: the least a real mesh needed was 212; and about 8 kB of memory per vertex)
        internal bool WorkFollowsMaxWindows { get; set; } = true;               // (for the tests)
        internal PolyhedralGeodesicCheck LastCheck { get; private set; }        // (for the tests)
        internal Action<PolyhedralGeodesicCheck> BeforeCheck { get; set; }      // (for the tests: changes the candidate)
        internal long SecondWork { get; private set; }

        PolyhedralGeodesicCheck proof;                                          // of a proven result: holds its paths
        internal bool FirstRunReplaced { get; private set; }                    // (for the tests: a finished run contradicted the proven bounds)
        internal double[] FirstValues => dist;                                  // (for the tests: per vertex, in the unit scale)
        bool checking;

        // A finished run on a mesh with a triangle height of at most NarrowHeight of the extent can be far too long with a small bound (#3424): it is compared with the proven
        // distances. Where every one of its values agrees with them within the bounds of both it stays as it is; also where nothing contradicts it but not every distance could be
        // proven. Where a bound contradicts it and there is no proven answer in its place, the mesh is refused

        PolyhedralGeodesicStatus CheckFirst()
        {
            checking = true;
            try { return TrySecond(PolyhedralGeodesicStatus.Ok); } finally { checking = false; }
        }

        bool FirstRunAgrees(PolyhedralGeodesicCheck check, PolyhedralGeodesicFrame frame)
        {
            double own = ExactInterval.Up(Down(MaxErrorBound) + 1e-12 * extent);
            foreach (int v in Mesh.VertexIndices()) {
                if (!frame.InPart[v]) continue;
                bool reported = !double.IsNaN(Distance[v]);
                if (!reported && check.Upper[v] + own < maxDistU) return false;
                // (Upper is infinite where no path was found)
                if (reported && !(dist[v] <= check.Upper[v] + own && dist[v] >= check.Lower[v] - own)) return false;
            }
            return true;
        }

        // Around a thin tongue one more lap makes a path longer by less than the first run can tell in double precision, so it keeps the windows of every lap, thousands on one edge, and compares each
        // new one with all of them (#3930). The second attempt divides the edges into intervals without overlap, in 106 bits, and drops the laps. So a run that has made many comparisons
        // and many per window pauses for it; without a proof it goes on, and asks again after eight times as many. The work allowed takes about as long as ten times the comparisons so far
        internal long PauseVisits { get; set; } = 2000000;
        internal int PauseVisitsPerWindow { get; set; } = 50;
        internal long PauseWorkPerVisit { get; set; } = 2;
        internal int Pauses { get; private set; }                               // (for the tests)
        long nextPause;

        // whether the second attempt has ended the run
        bool PauseForSecond(out PolyhedralGeodesicStatus status)
        {
            status = PolyhedralGeodesicStatus.NotComputed;
            if (WindowVisits < PauseVisitsPerWindow * Windows) { nextPause = WindowVisits + WindowVisits / 4 + 1; return false; }
            nextPause = 8 * WindowVisits + 1; ++Pauses;
            status = TrySecond(status, PauseWorkPerVisit * WindowVisits);
            return status != PolyhedralGeodesicStatus.NotComputed;
        }

        PolyhedralGeodesicStatus TrySecond(PolyhedralGeodesicStatus status, long most = long.MaxValue)
        {
            if (kind == null || flat == null) return status;                    // ended before the vertices were classified
            int n = Mesh.MaxVertexID;
            if (Mesh.VertexCount > SecondMostVertices) return status;
            bool stopped = false;                                               // (a callback that says true only once counts too)
            Func<bool> cancel = CancelRequested == null ? null : () => stopped = stopped || CancelRequested();
            var turns = new bool[n];
            // (a turn at a convex vertex only adds paths: where the double angle sum did not decide, one is allowed)
            foreach (int v in Mesh.VertexIndices()) turns[v] = kind[v] == 1 || flat[v] || !TryFastAngleSumKind(v, Mesh.GetVtxTriangleCount(v), out _);
            var frame = new PolyhedralGeodesicFrame(Mesh, vx, vy, vz, turns, sources, touching);
            long limit = Math.Min(SecondWorkMost, Math.Max(SecondWorkLeast, SecondWorkPerVertex * Mesh.VertexCount));
            if (MaxWindows > 0 && WorkFollowsMaxWindows) limit = Math.Min(limit, MaxWindows > limit / 32 ? limit : 32 * MaxWindows);
            limit = Math.Min(limit, most);
            var mmp = new PolyhedralGeodesicMmp(frame);
            bool ran = mmp.Run(sources, limit, cancel);
            SecondWork = mmp.Work;
            var check = new PolyhedralGeodesicCheck(frame, extent);
            if (ran && check.Take(mmp)) {
                BeforeCheck?.Invoke(check);
                LastCheck = check;
                bool bounded = check.Run(sources, limit - mmp.Work, cancel);
                SecondWork += check.Work;
                if (bounded && checking) NoteProof(check, frame);
                if (bounded && Accept(check, frame)) return PolyhedralGeodesicStatus.Ok;
                if (bounded && checking && !FirstRunAgrees(check, frame)) { ClearResults(); FirstRunReplaced = true; return PolyhedralGeodesicStatus.DegenerateTriangles; }
            }
            if (cancel != null && cancel()) { ClearResults(); return PolyhedralGeodesicStatus.Cancelled; }
            return status;
        }

        // u in units of the mesh, not below it: exact except where the result is subnormal, there the next double up if it was rounded down (rounded: any inexact result)
        double UpOutward(double u, ref bool rounded)
        {
            double x = Up(u), back = Down(x);
            if (back != u) { rounded = true; if (back < u) x = ExactInterval.Up(x); }
            return x;
        }

        bool Accept(PolyhedralGeodesicCheck check, PolyhedralGeodesicFrame frame)
        {
            double worst = 0; bool rounded = false;
            var result = new double[Distance.Length];
            foreach (int v in Mesh.VertexIndices()) {
                if (!frame.InPart[v]) continue;
                double gap = ExactInterval.Up(check.Upper[v] - check.Lower[v]);
                // (NaN and infinity too; a lower bound above the upper one would be a defect of the check)
                if (!(gap <= ProvenTolerance * extent) || check.Lower[v] > check.Upper[v]) return false;
                worst = Math.Max(worst, gap);
                result[v] = UpOutward(check.Upper[v], ref rounded);
                if (double.IsInfinity(result[v])) return false;                 // (a path longer than the largest double)
            }
            if (checking) {
                if (FirstRunAgrees(check, frame)) return true;
                FirstRunReplaced = true;
            }
            double bound = UpOutward(worst, ref rounded);
            if (rounded) bound = ExactInterval.Up(bound);                       // (a distance rounded up is farther from the lower bound by at most one subnormal step)
            ClearResults();
            foreach (int v in Mesh.VertexIndices())
                if (frame.InPart[v] && check.Upper[v] <= maxDistU) { Distance[v] = result[v]; NearestSource[v] = check.Source[v]; }
            MaxErrorBound = bound; Proven = true; proof = check; vrec = null;
            return true;
        }

        void ClearResults()
        {
            for (int v = 0; v < Distance.Length; ++v) { Distance[v] = double.NaN; NearestSource[v] = -1; }
            UnreachedVertices = 0; MaxErrorBound = double.NaN;
        }
    }
}
